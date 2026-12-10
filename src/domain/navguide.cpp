#include "navguide.hpp"
#include "base.hpp"
#include "features.hpp"
#include "i18n.hpp"
#include "orbit.hpp"
#include "sim.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>

using i18n::tr;
using i18n::trf;

namespace navg {

// ------------------------------------------------------------------ Lambert's problem
// universal variables (Bate, Mueller & White; Curtis algorithm 5.2): solve F(z) = 0 for the single-revolution
// conic through r1 and r2 with time of flight dt. F rises with z; the first sign change is bracketed on a
// coarse grid and refined by bisection.
static double stC(double z) {
    if (z > 1e-6) return (1 - std::cos(std::sqrt(z))) / z;
    if (z < -1e-6) return (std::cosh(std::sqrt(-z)) - 1) / (-z);
    return 0.5 - z / 24 + z * z / 720;
}
static double stS(double z) {
    if (z > 1e-6) {
        double s = std::sqrt(z);
        return (s - std::sin(s)) / (s * s * s);
    }
    if (z < -1e-6) {
        double s = std::sqrt(-z);
        return (std::sinh(s) - s) / (s * s * s);
    }
    return 1.0 / 6 - z / 120 + z * z / 5040;
}

bool lambert(const Vec3d& r1, const Vec3d& r2, double dt, double mu, const Vec3d& h, Vec3d& v1, Vec3d& v2) {
    double R1 = len(r1), R2 = len(r2);
    if (dt <= 0 || R1 <= 0 || R2 <= 0 || mu <= 0) return false;
    double cth = clampd(dot(r1, r2) / (R1 * R2), -1, 1);
    double th = std::acos(cth);
    if (dot(cross(r1, r2), h) < 0) th = TAU - th;
    double sth = std::sin(th);
    if (std::fabs(sth) < 1e-5 || 1 - cth < 1e-10) return false; // (0 or 180 degrees: the plane is undefined)
    double A = sth * std::sqrt(R1 * R2 / (1 - cth));
    double smu = std::sqrt(mu);
    auto yOf = [&](double z) { return R1 + R2 + A * (z * stS(z) - 1) / std::sqrt(stC(z)); };
    auto F = [&](double z) {
        double y = yOf(z);
        if (!(y > 0)) return -1e300;
        return std::pow(y / stC(z), 1.5) * stS(z) + A * std::sqrt(y) - smu * dt;
    };
    const double zHi = TAU * TAU - 1e-6;
    double lo = -4 * TAU * TAU, flo = F(lo);
    for (int k = 0; k < 12 && flo > 0; k++) {
        lo *= 3;
        flo = F(lo);
    }
    if (flo > 0) return false;
    // first crossing from below on a grid (F can be -inf near zHi when A < 0)
    const int N = 16;
    double a = lo, b = -1;
    for (int i = 1; i <= N; i++) {
        double z = lo + (zHi - lo) * i / N;
        if (F(z) >= 0) { b = z; break; }
        a = z;
    }
    if (b < a) return false;
    for (int it = 0; it < 44; it++) {
        double m = 0.5 * (a + b);
        if (F(m) < 0) a = m;
        else b = m;
    }
    double z = 0.5 * (a + b), y = yOf(z);
    if (!(y > 0)) return false;
    double f = 1 - y / R1, g = A * std::sqrt(y / mu), gd = 1 - y / R2;
    if (std::fabs(g) < 1e-12) return false;
    v1 = (r2 - r1 * f) / g;
    v2 = (r2 * gd - r1) / g;
    return std::isfinite(v1.x + v1.y + v1.z + v2.x + v2.y + v2.z);
}

bool nearestPorts(const World& W, const Vessel& a, const Vessel& t, int& ia, int& it) {
    double best = 1e300;
    ia = it = -1;
    for (int i = 0; i < (int)a.comps.size(); i++) {
        if (a.comps[i].func != Func::Docking || a.comps[i].dockedTo) continue;
        Vec3d pa, da;
        W.portFrame(a, i, pa, da);
        for (int j = 0; j < (int)t.comps.size(); j++) {
            if (t.comps[j].func != Func::Docking || t.comps[j].dockedTo) continue;
            Vec3d pb, db;
            W.portFrame(t, j, pb, db);
            // the nearest pair, preferring ports that can face each other (the target port toward the chaser)
            double g = len(pb - pa) * (dot(db, pa - pb) < 0 ? 3.0 : 1.0);
            if (g < best) { best = g; ia = i; it = j; }
        }
    }
    return ia >= 0;
}

// ------------------------------------------------------------------ the transfer plan
// The grid search (~1,000 Lambert solutions, ~20 ms) runs on a worker thread on a snapshot of the two
// orbits; the frame only re-evaluates the chosen plan (departure / arrival times) from the current state.
namespace {
struct Snap {
    double GM = 0, R = 0, atm = 0, now = 0; // body, time of the snapshot
    Vec3d ra, va, rt, vt;                   // chaser, target
    double Tc = 0, Tt = 0;                  // their orbit periods
};
struct Found { bool ok = false; double tDep = 0, tArr = 0; };

struct PlanState {
    int aId = -1, tId = -1, ref = -1;
    double tDep = 0, tArr = 0;
    bool valid = false;
    double lastSearch = -1e9;
    std::future<Found> job;
    bool running = false;
    int jobA = -1, jobT = -1, jobRef = -1;
};
PlanState P;

struct Eval {
    bool ok = false;
    Vec3d dv1, dv2;   // departure burn, arrival burn (world)
    Vec3d rDep, vDep; // the chaser at the departure, before the burn
    double cost = 1e300;
};

// the transfer leaving at tDep (now if past) and meeting the target at tArr
Eval evaluate(const Snap& S, double tDep, double tArr) {
    Eval e;
    double now = S.now;
    tDep = std::max(tDep, now);
    if (tArr <= tDep + 1) return e;
    Vec3d r1 = S.ra, v1 = S.va;
    keplerPropagate(r1, v1, S.GM, tDep - now);
    Vec3d r2 = S.rt, v2 = S.vt;
    keplerPropagate(r2, v2, S.GM, tArr - now);
    Vec3d h = cross(S.ra, S.va);
    Vec3d l1, l2;
    if (!lambert(r1, r2, tArr - tDep, S.GM, h, l1, l2)) return e;
    // the transfer must not dip into the atmosphere / the ground on its way
    Conic c = stateToConic(r1, l1, S.GM);
    double safe = S.R + std::max(S.atm > 0 ? S.atm : 0.0, 0.005 * S.R);
    if (c.valid && c.pe < safe) {
        double nu1 = std::atan2(std::sin(c.nu), std::cos(c.nu)); // (-pi, pi]
        double cth = clampd(dot(r1, r2) / (len(r1) * len(r2)), -1, 1), th = std::acos(cth);
        if (dot(cross(r1, r2), h) < 0) th = TAU - th;
        bool passesPe = (nu1 < 0 && nu1 + th > 0) || nu1 + th > TAU;
        if (passesPe) return e;
    }
    e.ok = true;
    e.dv1 = l1 - v1;
    e.dv2 = v2 - l2;
    e.rDep = r1;
    e.vDep = v1;
    e.cost = len(e.dv1) + len(e.dv2);
    return e;
}

double period(const Vessel& v, double mu) {
    Conic c = stateToConic(v.r, v.v, mu);
    return c.valid && c.e < 1 && c.period > 0 ? c.period : 0;
}

// grid search: departure in [now, now + span], flight time over a range of the orbit period. `cur`: the plan
// in use, kept unless the new one is clearly better (the instructions should not jump around)
Found search(Snap S, Found cur) {
    double now = S.now, Tc = S.Tc, Tt = S.Tt;
    double Tm = 0.5 * (Tc + Tt);
    double syn = std::fabs(Tc - Tt) > 1e-6 ? Tc * Tt / std::fabs(Tc - Tt) : 1e30;
    double span = clampd(syn, Tc, 8 * Tc);
    const int NW = 56, NF = 16;
    double best = 1e300, bd = 0, ba = 0;
    for (int i = 0; i < NW; i++) {
        double wait = span * i / NW;
        for (int j = 0; j < NF; j++) {
            double tof = Tm * (0.12 + 0.9 * j / (NF - 1));
            Eval e = evaluate(S, now + wait, now + wait + tof);
            if (!e.ok) continue;
            double cost = e.cost + 0.5 * wait / Tc; // (sooner is better when it costs about the same)
            if (cost < best) { best = cost; bd = now + wait; ba = now + wait + tof; }
        }
    }
    if (best > 1e299) return cur.ok ? cur : Found{};
    // refine around the best point
    double sw = span / NW, sf = Tm * 0.9 / (NF - 1);
    for (int pass = 0; pass < 2; pass++) {
        double cd = bd, ca = ba;
        for (int i = -3; i <= 3; i++)
            for (int j = -3; j <= 3; j++) {
                double d = cd + sw * i / 3, ar = ca + (sw * i + sf * j) / 3;
                if (d < now) continue;
                Eval e = evaluate(S, d, ar);
                if (!e.ok) continue;
                double cost = e.cost + 0.5 * (d - now) / Tc;
                if (cost < best) { best = cost; bd = d; ba = ar; }
            }
        sw /= 3;
        sf /= 3;
    }
    if (cur.ok) {
        Eval ce = evaluate(S, cur.tDep, cur.tArr);
        if (ce.ok && ce.cost + 0.5 * std::max(0.0, cur.tDep - now) / Tc <= best * 1.05 + 0.2) return cur;
    }
    return {true, bd, ba};
}
} // namespace

// ------------------------------------------------------------------ launch window from the ground
// s(t) = (site direction at t) . h: the sine of the site's distance from the plane. Over one turn of the body
// it runs like sin(lat) cos(i) + cos(lat) sin(i) cos(theta): |s| has its first local minimum at the next crossing
// (zero) or, when the plane never comes over the site, where the two are nearest. Sampled over a little more than
// one turn, refined by golden-section search.
bool launchWindow(const World& W, int body, const Vec3d& siteFixed, const Vec3d& h, double now, LaunchWindow& out) {
    const Universe& U = W.U;
    const Body& b = U.bodies[body];
    if (std::fabs(b.rotRate) < 1e-12 || len(h) < 1e-12) return false;
    Vec3d site = norm(siteFixed), hn = norm(h);
    auto s = [&](double tt) { return std::fabs(dot(U.bodyRot(body, tt) * site, hn)); };
    const double P = TAU / std::fabs(b.rotRate);
    const int N = 720;
    const double step = P * 1.05 / N;
    double prev2 = s(now), prev = s(now + step);
    double lo = -1, hi = -1;
    {
        // a plane that keeps the same angle to the site all day (an equatorial orbit): every time is as good
        double mn = 1e9, mx = -1e9;
        for (int k = 0; k <= 24; k++) {
            double x = s(now + P * k / 24.0);
            mn = std::min(mn, x);
            mx = std::max(mx, x);
        }
        if (mx - mn < std::sin(0.2 * DEG)) { lo = now; hi = now; }
    }
    // in the plane right now (just past the crossing): the window is now
    if (prev2 <= prev && prev2 < std::sin(0.3 * DEG)) { lo = now; hi = now + step; }
    for (int k = 2; k <= N && lo < 0; k++) {
        double cur = s(now + k * step);
        if (prev <= prev2 && prev <= cur) { lo = now + (k - 2) * step; hi = now + k * step; }
        prev2 = prev;
        prev = cur;
    }
    if (lo < 0) return false;
    lo = std::max(lo, now);
    const double gr = 0.6180339887498949;
    double x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo), f1 = s(x1), f2 = s(x2);
    for (int it = 0; it < 40 && hi - lo > 0.5; it++) {
        if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - gr * (hi - lo); f1 = s(x1); }
        else { lo = x1; x1 = x2; f1 = f2; x2 = lo + gr * (hi - lo); f2 = s(x2); }
    }
    double tMin = 0.5 * (lo + hi);
    out.offDeg = std::asin(clampd(s(tMin), 0, 1)) / DEG;
    // lift-off a little before the crossing: the rocket keeps the site's speed across the plane until the ascent
    // has taken it out (~1/2 of the way it drifts while that takes; measured with SAS Ascent: ~3 minutes)
    out.t = out.offDeg < 0.5 ? std::max(now, tMin - 180.0) : tMin;
    // the heading along the plane at the site then (the direction the plane moves through it)
    Vec3d up = U.bodyRot(body, tMin) * site;
    Vec3d pole = b.poleFrame.col(2) * (b.rotRate < 0 ? -1.0 : 1.0);
    Vec3d east = cross(pole, up);
    if (len(east) < 1e-9) east = anyPerp(up);
    east = norm(east);
    Vec3d north = cross(up, east);
    Vec3d d = cross(hn, up);
    double az = len(d) > 1e-9 ? std::atan2(dot(d, east), dot(d, north)) / DEG : 90;
    out.azDeg = az < 0 ? az + 360 : az;
    return true;
}

Guidance compute(const World& W, const Vessel& a, const Vessel& t, double realNow, double searchEvery) {
    Guidance g;
    const Universe& U = W.U;
    if (a.landed) {
        g.mode = Mode::Message;
        g.message = trf("Reach orbit first: the rendezvous with {0} is planned from there.", t.name);
        if (t.ref == a.ref && !t.landed) {
            Vec3d h = cross(t.r, t.v);
            LaunchWindow lw;
            if (len(h) > 0 && launchWindow(W, a.ref, a.landPos, h, W.t, lw)) {
                g.mode = Mode::Launch;
                g.tLaunch = lw.t;
                g.launchAzDeg = lw.azDeg;
                g.planeOffDeg = lw.offDeg;
                g.offNowDeg = std::asin(clampd(std::fabs(dot(norm(U.bodyRot(a.ref, W.t) * a.landPos), norm(h))), 0, 1)) / DEG;
                g.message = lw.offDeg < 0.5
                                ? trf("Lift off at the window with SAS Ascent: it flies along the orbital plane of {0}. The rendezvous is planned in orbit.", tr(t.name))
                                : trf("The orbital plane of {0} never passes over the site: at the window it comes nearest. The rest is a plane change in orbit.", tr(t.name));
            }
        }
        return g;
    }
    if (t.landed) {
        g.mode = Mode::Message;
        g.message = trf("{0} is on the ground: docking needs it in flight.", t.name);
        return g;
    }
    if (t.ref != a.ref) {
        g.mode = Mode::Message;
        g.message = trf("{0} is near {1}: travel there first (set {1} as target on the map).", t.name, tr(U.bodies[t.ref].name));
        return g;
    }
    const Body& b = U.bodies[a.ref];
    g.range = len(t.r - a.r);
    Vec3d u = a.v - t.v;
    g.closing = g.range > 1e-6 ? dot(u, (t.r - a.r) / g.range) : 0; // (positive: approaching)
    {
        Vec3d ha = cross(a.r, a.v), ht = cross(t.r, t.v);
        if (len(ha) > 0 && len(ht) > 0) g.relIncDeg = std::acos(clampd(dot(norm(ha), norm(ht)), -1, 1)) / DEG;
    }

    // ---------------- near: proximity operations along the target port's axis
    if (g.range < 2500) {
        P.valid = false;
        g.mode = Mode::Proximity;
        int ia, it;
        bool ports = nearestPorts(W, a, t, ia, it);
        Vec3d PA, dA, PT, n;
        if (ports) {
            W.portFrame(a, ia, PA, dA);
            W.portFrame(t, it, PT, n);
            g.alignDeg = std::acos(clampd(-dot(dA, n), -1, 1)) / DEG;
        } else {
            PA = a.r;
            PT = t.r;
            n = g.range > 1e-3 ? (a.r - t.r) / g.range : Vec3d{0, 0, 1};
        }
        Vec3d d = PA - PT;
        double along = dot(d, n);
        Vec3d lat = d - n * along;
        double latL = len(lat);
        g.along = along;
        g.lateral = latL;
        double Rt = std::max(t.maxR, t.length * 0.5) + 5;
        double S = std::max(30.0, Rt * 1.5);              // stand-off point on the axis
        double corridor = 0.3 + 0.12 * std::max(along, 0.0); // approach cone around the axis
        auto speedFor = [](double dist) { return clampd(0.1 * std::sqrt(std::max(dist, 0.0)), 0.06, 4.0); };
        Vec3d vdes;
        if (!ports) {
            // no free port pair: hold at the stand-off distance
            Vec3d goal = PT + n * S;
            Vec3d to = goal - PA;
            double dist = len(to);
            vdes = dist > 0.5 ? to / dist * std::min(speedFor(dist), dist * 0.2) : Vec3d{};
            g.viaWaypoint = true;
        } else if (latL > corridor || along < 0) {
            // off the axis (beside or behind the target): first onto the axis, out at the stand-off point
            g.viaWaypoint = true;
            Vec3d latDir = latL > 1e-3 ? lat / latL : anyPerp(n);
            Vec3d goal = along >= S * 0.5 ? PT + n * along : PT + n * S + latDir * std::max(latL, Rt);
            Vec3d to = goal - PA;
            double dist = len(to);
            vdes = dist > 1e-3 ? to / dist * std::min(speedFor(dist), dist * 0.2) : Vec3d{};
        } else {
            // final approach down the axis, slowing to ~0.1 m/s at the contact; the drift off the axis is damped
            double sp = clampd(0.1 * std::sqrt(std::max(along, 0.0)), 0.05, 2.5);
            Vec3d side = lat * -0.08;
            if (len(side) > 0.3) side = norm(side) * 0.3;
            vdes = -n * sp + side;
        }
        Vec3d dv = vdes - u;
        g.dvCraft = a.q.conj().rotate(dv);
        g.burn = dv;
        return g;
    }

    // ---------------- far: rendezvous transfer
    double Tc = period(a, b.GM), Tt = period(t, b.GM);
    if (Tc <= 0 || Tt <= 0) {
        P.valid = false;
        g.mode = Mode::Message;
        g.message = tr("Both vessels must be in closed orbits for a rendezvous plan.");
        return g;
    }
    if (P.aId != a.id || P.tId != t.id || P.ref != a.ref) {
        P.aId = a.id;
        P.tId = t.id;
        P.ref = a.ref;
        P.valid = false;
        P.lastSearch = -1e9;
    }
    Snap S;
    S.GM = b.GM;
    S.R = b.radius;
    S.atm = b.atmTop;
    S.now = W.t;
    S.ra = a.r;
    S.va = a.v;
    S.rt = t.r;
    S.vt = t.v;
    S.Tc = Tc;
    S.Tt = Tt;
    // a finished search: adopt its plan (if it was for these two vessels)
    if (P.running && P.job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        Found fd = P.job.get();
        P.running = false;
        if (P.jobA == a.id && P.jobT == t.id && P.jobRef == a.ref) {
            P.valid = fd.ok;
            if (fd.ok) { P.tDep = fd.tDep; P.tArr = fd.tArr; }
        }
    }
    Eval e;
    if (P.valid) e = evaluate(S, P.tDep, P.tArr);
    bool stale = !P.valid || !e.ok || P.tArr - W.t < 0.03 * Tc;
    // (a plan that went stale is replaced at once; without any plan the search is retried at the normal pace)
    if (!P.running && ((stale && P.valid) || realNow - P.lastSearch >= searchEvery)) {
        P.lastSearch = realNow;
        P.jobA = a.id;
        P.jobT = t.id;
        P.jobRef = a.ref;
        Found cur{P.valid && e.ok, P.tDep, P.tArr};
        P.job = std::async(std::launch::async, search, S, cur);
        P.running = true;
    }
    if (stale && P.running) {
        g.mode = Mode::Message;
        g.planning = true;
        g.message = tr("Planning the rendezvous...");
        return g;
    }
    if (!P.valid || !e.ok) {
        g.mode = Mode::Message;
        g.message = tr("No rendezvous transfer found from this orbit yet: match the target's orbit plane and altitude more closely.");
        return g;
    }
    g.tBurn = std::max(P.tDep, W.t);
    g.tArrive = P.tArr;
    g.dvTotal = len(e.dv1);
    g.dvMatch = len(e.dv2);
    // the burn in the orbital frame at the departure point
    Vec3d pro = norm(e.vDep), nrm = norm(cross(e.rDep, e.vDep)), rad = norm(cross(e.vDep, nrm));
    g.dvPro = dot(e.dv1, pro);
    g.dvNrm = dot(e.dv1, nrm);
    g.dvRad = dot(e.dv1, rad);
    // the same direction now (the frame turns with the orbit until the burn): what the navball shows
    Vec3d proN = norm(a.v), nrmN = norm(cross(a.r, a.v)), radN = norm(cross(a.v, nrmN));
    g.burn = proN * g.dvPro + nrmN * g.dvNrm + radN * g.dvRad;
    g.mode = (g.tBurn - W.t < 1.0 && g.dvTotal < 0.3) ? Mode::Coast : Mode::Transfer;
    if (g.mode == Mode::Coast) g.burn = {};
    return g;
}

void invalidate() {
    P.aId = P.tId = P.ref = -1;
    P.jobA = P.jobT = P.jobRef = -1;
    P.valid = false;
    P.lastSearch = -1e9;
}

void shutdown() {
    if (P.running && P.job.valid()) P.job.wait();
    P.running = false;
    invalidate();
}

Vec3d baseLandingDir(const World& W, const SurfaceBase& b) {
    double R = (b.body >= 0 && b.body < W.U.count()) ? W.U.bodies[b.body].radius : 1e6;
    return baseDir(b, R, BASE_LAND_X, BASE_LAND_Y);
}

namespace {
BaseGuidance computeSurfaceTarget(const World& W, const Vessel& a, int B, const Vec3d& uCenter, const Vec3d& uLZ,
                                  const std::string& label, double arriveRadius, bool isBase) {
    BaseGuidance g;
    const Universe& U = W.U;
    if (a.destroyed || B < 0 || B >= U.count()) return g;
    if (a.ref != B) {
        g.mode = BaseMode::EnRouteBody;
        g.transfer = mission::compute(W, a, B);
        g.burn = g.transfer.burn;
        g.tBurn = g.transfer.tBurn;
        g.dv = g.transfer.dv;
        g.distBase = len(U.relPos(W.states, B, a.ref) - a.r);
        g.message = g.transfer.message.empty()
                        ? trf("Follow mission guidance to reach {0}, then descend to {1}.", tr(U.bodies[B].name), label)
                        : tr(g.transfer.message);
        return g;
    }

    const Body& body = U.bodies[B];
    double R = body.radius;
    double hLZ = W.groundHeight(B, uLZ), rLZ = R + hLZ;
    Mat3d Rb = U.bodyRot(B, W.t);
    Vec3d omega = U.angVel(B);
    Vec3d pLZ = Rb * (uLZ * rLZ);
    Vec3d vLZ = cross(omega, pLZ);

    Vec3d uV = norm(Rb.T() * a.r);
    double hV = W.groundHeight(B, uV);
    g.altGround = len(a.r) - (R + hV);
    double distCenter = std::acos(clampd(dot(uV, uCenter), -1.0, 1.0)) * R;
    g.horizDist = std::acos(clampd(dot(uV, uLZ), -1.0, 1.0)) * R;
    g.distBase = len(pLZ - a.r);

    Vec3d vs = W.surfaceVel(a);
    Vec3d up = norm(a.r);
    g.vSpeed = dot(vs, up);
    Vec3d vsH = vs - up * g.vSpeed;
    g.hSpeed = len(vsH);

    Vec3d pole = body.poleFrame.col(2) * (body.rotRate < 0 ? -1.0 : 1.0);
    Vec3d east = cross(pole, up);
    if (len(east) < 1e-6) east = anyPerp(up);
    east = norm(east);
    Vec3d north = cross(up, east);
    Vec3d toLZ = Rb * uLZ - up * dot(Rb * uLZ, up);
    if (len(toLZ) > 1e-9) {
        Vec3d hDir = norm(toLZ);
        double az = std::atan2(dot(hDir, east), dot(hDir, north)) / DEG;
        g.bearingDeg = az < 0 ? az + 360.0 : az;
        g.closingSpeed = dot(vsH, hDir);
        if (g.closingSpeed > 1.0) g.eta = g.horizDist / g.closingSpeed;
    }

    if (a.landed && !a.rolling) {
        g.distBase = distCenter;
        if (distCenter <= arriveRadius) {
            g.mode = BaseMode::LandedNear;
            g.message = isBase ? tr("Within base reach (3 km): ready to unload modules or transfer crew.")
                               : trf("Arrived at {0}.", label);
        } else {
            g.mode = BaseMode::LandedFar;
            g.message = trf("On surface  ·  {0} to {1}", formatDist(distCenter), label);
        }
        return g;
    }

    // Atmospheric aircraft / rotorcraft / rolling surface craft: cruise navigation (bearing, distance, ETA)
    if (a.rolling || ((a.isAircraft || a.rotorcraft) && body.atmTop > 0 && g.altGround < body.atmTop)) {
        g.mode = BaseMode::AirCruise;
        g.burn = len(pLZ - a.r) > 1.0 ? norm(pLZ - a.r) : Vec3d{};
        int hdg = ((int)std::lround(g.bearingDeg) % 360 + 360) % 360;
        g.message = trf("Fly heading {0} toward {1}.", std::to_string(hdg) + "°", label);
        return g;
    }

    double mass = std::max(W.vesselMass(a), 1.0);
    double Fbest = 0;
    {
        double amt[PROP_N], cap[PROP_N], sa, sc, Fv = 0, md;
        stageResources(a, amt, cap, sa, sc, Fv, md);
        Fbest = Fv;
    }
    if (Fbest <= 0) {
        for (size_t i = 0; i < a.comps.size() && i < a.phys.size(); i++) {
            if (a.comps[i].func == Func::Engine || a.comps[i].func == Func::Jet)
                Fbest = std::max(Fbest, a.phys[i].thrustVac);
        }
    }
    double gSurf = surfaceGravity(body);
    double aAvail = Fbest > 0 ? clampd(Fbest / mass, std::max(2.2 * gSurf, 2.5), 35.0) : std::max(3.0 * gSurf, 8.0);

    Conic c = stateToConic(a.r, a.v, body.GM);
    double soi = body.parent >= 0 ? body.soi : 1e300;
    bool closed = c.valid && c.e < 1.0 && c.ap < soi;
    if (c.valid && c.pe < rLZ + 5000.0) {
        double nuHit = 0.0;
        if (c.pe < rLZ && c.e > 1e-6) {
            double cs = clampd((c.p / std::max(rLZ, 1.0) - 1.0) / c.e, -1.0, 1.0);
            double nAbs = std::acos(cs);
            double nuWrapped = std::atan2(std::sin(c.nu), std::cos(c.nu));
            // On a closed orbit above the landing radius, even an ascending craft passes apoapsis and hits rLZ at -nAbs before periapsis (0)
            nuHit = (c.e < 1.0 && len(a.r) > rLZ) ? -nAbs : (nuWrapped <= 0 ? -nAbs : 0.0);
        }
        double dtHit = timeToTrueAnomaly(c, nuHit);
        if (dtHit < 0 || dtHit > 8 * DAY) dtHit = timeToTrueAnomaly(c, 0);
        if (dtHit >= 0 && dtHit < 8 * DAY) {
            Vec3d rH = a.r, vH = a.v;
            keplerPropagate(rH, vH, body.GM, dtHit);
            g.predDirBF = norm(U.bodyRot(B, W.t + dtHit).T() * rH);
            g.predValid = true;
        }
    }

    double gateAlt = body.atmP0 >= 5000.0 ? 0.25 * body.atmTop : clampd(0.0018 * R, 1500.0, 4500.0);
    double gateCeil = std::max(gateAlt * 2.2, body.atmTop > 0 ? body.atmTop : 8000.0);
    if (closed && c.pe > rLZ + gateCeil) {
        Vec3d H = norm(cross(a.r, a.v));
        double rMean = 0.5 * (c.pe + c.ap);
        double tFall = PI * std::sqrt(std::pow(0.5 * (rMean + rLZ + gateAlt), 3) / body.GM);
        double vGate = std::sqrt(body.GM / (rLZ + gateAlt));
        double tBrakeEst = vGate / std::max(0.7 * aAvail, 1.0);
        double leadDeg = body.atmP0 >= 5000.0 ? -10.0 : (body.atmP0 > 1.0 ? 2.5 : 0.0);
        auto aimAt = [&](double tArr) {
            Vec3d uI = norm(U.bodyRot(B, tArr) * uLZ);
            if (std::fabs(leadDeg) > 0.01) {
                Vec3d tang = cross(H, uI);
                if (len(tang) > 1e-6) {
                    tang = norm(tang);
                    double ang = leadDeg * DEG;
                    uI = norm(uI * std::cos(ang) + tang * std::sin(ang));
                }
            }
            return uI;
        };

        double dtDep = 0.5 * c.period;
        Vec3d uAimNow = aimAt(W.t + dtDep + tFall + 0.35 * tBrakeEst);
        for (int it = 0; it < 2; it++) {
            Vec3d uP = uAimNow - H * dot(uAimNow, H);
            if (len(uP) < 1e-6) uP = anyPerp(H);
            uP = norm(uP);
            Vec3d depDir = -uP;
            double nuDep = std::atan2(dot(depDir, c.Q), dot(depDir, c.P));
            double tw = timeToTrueAnomaly(c, nuDep);
            if (tw >= 0) dtDep = tw;
            uAimNow = aimAt(W.t + dtDep + tFall + 0.35 * tBrakeEst);
        }
        g.planeOffDeg = std::asin(clampd(dot(H, uAimNow), -1.0, 1.0)) / DEG;
        if (std::fabs(g.planeOffDeg) > 0.5) {
            double dtNode = 0.25 * c.period;
            Vec3d uAimN = aimAt(W.t + dtNode + 0.25 * c.period + tFall);
            for (int it = 0; it < 2; it++) {
                Vec3d uP = uAimN - H * dot(uAimN, H);
                if (len(uP) < 1e-6) uP = anyPerp(H);
                uP = norm(uP);
                Vec3d nodeDir = norm(cross(uP, H));
                double nu1 = std::atan2(dot(nodeDir, c.Q), dot(nodeDir, c.P));
                double nu2 = std::atan2(dot(-nodeDir, c.Q), dot(-nodeDir, c.P));
                double t1 = timeToTrueAnomaly(c, nu1), t2 = timeToTrueAnomaly(c, nu2);
                dtNode = (t1 >= 0 && (t2 < 0 || t1 <= t2)) ? t1 : t2;
                if (dtNode < 0) dtNode = 0;
                uAimN = aimAt(W.t + dtNode + 0.25 * c.period + tFall);
            }
            Vec3d rn = a.r, vn = a.v;
            keplerPropagate(rn, vn, body.GM, dtNode);
            Vec3d Hdes = cross(norm(rn), uAimN);
            if (len(Hdes) < 1e-6) Hdes = H;
            else {
                Hdes = norm(Hdes);
                if (dot(Hdes, H) < 0) Hdes = -Hdes;
            }
            Vec3d vDes = vn - Hdes * dot(vn, Hdes);
            if (len(vDes) > 1e-6) vDes = norm(vDes) * len(vn);
            Vec3d dvVec = vDes - vn;
            if (len(dvVec) > 1.5) {
                g.mode = BaseMode::PlaneAlign;
                g.tBurn = W.t + dtNode;
                g.dv = len(dvVec);
                Vec3d pro = norm(vn), rad = norm(cross(vn, H));
                g.dvPro = dot(dvVec, pro);
                g.dvNrm = dot(dvVec, H);
                g.dvRad = dot(dvVec, rad);
                Vec3d proNow = norm(a.v), radNow = norm(cross(a.v, H));
                g.burn = proNow * g.dvPro + H * g.dvNrm + radNow * g.dvRad;
                g.message = tr("Align orbital plane along the orange burn marker (SAS Burn) so the track passes over the base.");
                return g;
            }
        }

        Vec3d r1 = a.r, v1 = a.v;
        keplerPropagate(r1, v1, body.GM, dtDep);
        double R1 = len(r1), rPe = rLZ + gateAlt;
        double aDeorbit = 0.5 * (R1 + rPe);
        double vReq = std::sqrt(std::max(0.0, body.GM * (2.0 / R1 - 1.0 / aDeorbit)));
        // Deorbit takes place 180 deg opposite uAimNow (where cross(-r1, uAimNow) is singular); stay in the current plane H
        Vec3d tDir = norm(cross(H, norm(r1)));
        Vec3d dvVec = tDir * vReq - v1;
        g.mode = BaseMode::Deorbit;
        g.tBurn = W.t + dtDep;
        g.dv = len(dvVec);
        Vec3d pro = norm(v1), rad = norm(cross(v1, H));
        g.dvPro = dot(dvVec, pro);
        g.dvNrm = dot(dvVec, H);
        g.dvRad = dot(dvVec, rad);
        Vec3d proNow = norm(a.v), radNow = norm(cross(a.v, H));
        g.burn = proNow * g.dvPro + H * g.dvNrm + radNow * g.dvRad;
        g.message = tr("Burn along the orange marker (SAS Burn) opposite the base to drop periapsis over the landing zone.");
        return g;
    }

    // Sub-orbital / low-periapsis descent & powered landing guidance
    Vec3d p = a.r - pLZ, u = a.v - vLZ, upLZ = norm(pLZ);
    double gLocal = body.GM / len2(a.r);
    Vec3d gVec = -up * gLocal;
    double aHoriz = 0.72 * std::sqrt(std::max(aAvail * aAvail - gLocal * gLocal, 1.5 * 1.5));
    Vec3d pHoriz = p - upLZ * dot(p, upLZ);
    double vClose = g.horizDist > 1.0 ? -dot(u, norm(pHoriz)) : g.hSpeed;
    double dNeed = (g.hSpeed * g.hSpeed) / (2.0 * aHoriz);

    if (g.horizDist <= 55.0 && g.altGround <= 130.0) {
        double vzDes = -clampd(0.35 * std::sqrt(std::max(g.altGround, 0.0)), 0.5, 7.5);
        Vec3d uH = u - up * dot(u, up);
        Vec3d aLat = -(uH * 0.65 + pHoriz * 0.09);
        double maxLat = 0.27 * std::max(gLocal, 0.5);
        if (len(aLat) > maxLat) aLat = norm(aLat) * maxLat;
        Vec3d aCmd = up * std::max(0.05, gLocal + (vzDes - dot(u, up)) / 1.6) + aLat;
        g.mode = BaseMode::Terminal;
        g.tBurn = W.t;
        g.burn = norm(aCmd) * std::max(len(u), 0.5);
        g.dv = len(u);
        g.throttleRec = clampd(len(aCmd) / aAvail, 0.0, 1.0);
        g.tTouchdown = g.altGround / std::max(-vzDes, 0.5);
        g.message = tr("Keep SAS Burn engaged and modulate throttle near the recommended level for a gentle touchdown.");
    } else if (g.horizDist > dNeed * 1.10 + 2500.0 && g.altGround > 2500.0 && vClose > 5.0) {
        double dtBrake = (g.horizDist - dNeed) / std::max(vClose, 10.0);
        g.mode = BaseMode::CoastDescent;
        g.tBurn = W.t + dtBrake;
        g.dv = len(vs);
        g.burn = len(vs) > 0.1 ? -vs : up;
        g.tTouchdown = dtBrake + g.hSpeed / std::max(aHoriz, 1.0);
        g.message = tr("Coast toward the base with SAS Burn armed; ignite engines when the braking countdown reaches zero.");
    } else {
        double hGate = clampd(0.075 * g.horizDist, 35.0, 650.0);
        Vec3d pDes = upLZ * hGate;
        Vec3d uDes = -upLZ * 2.0;
        double aUse = 0.75 * aAvail;
        double T = std::max({len(u) / std::max(aUse, 1.0), std::sqrt(4.0 * len(pDes - p) / std::max(aUse, 1.0)), 2.5});
        Vec3d aCmd = (pDes - p - u * T) * (6.0 / (T * T)) - (uDes - u) * (2.0 / T) - gVec;
        if (g.altGround < std::max(800.0, 0.12 * g.horizDist)) {
            double vFloor = gLocal + std::max(0.0, (-3.0 - g.vSpeed) * 0.6);
            double curUp = dot(aCmd, up);
            if (curUp < vFloor) aCmd += up * (vFloor - curUp);
        }
        g.mode = BaseMode::Braking;
        g.tBurn = W.t;
        g.burn = norm(aCmd) * std::max(len(u), 0.5);
        g.dv = len(u);
        g.throttleRec = clampd(len(aCmd) / aAvail, 0.0, 1.0);
        g.tTouchdown = T;
        g.message = tr("Steer along SAS Burn and match the recommended throttle to brake into the landing zone.");
    }
    return g;
}
} // namespace

BaseGuidance computeBase(const World& W, const Vessel& a, const SurfaceBase& b) {
    return computeSurfaceTarget(W, a, b.body, baseCentreDir(b), baseLandingDir(W, b), b.name, BASE_REACH, true);
}

BaseGuidance computeFeature(const World& W, const Vessel& a, int featureIndex) {
    const features::Feature* f = features::get(featureIndex);
    if (!f) return {};
    int body = W.U.find(f->body);
    if (body < 0) return {};
    Vec3d u = features::dir(*f);
    double arriveR = clampd(f->radiusKm * 1000.0, 3000.0, 50000.0);
    return computeSurfaceTarget(W, a, body, u, u, tr(f->name), arriveR, false);
}

} // namespace navg
