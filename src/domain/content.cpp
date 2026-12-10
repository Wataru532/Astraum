// Built-in content: the template designs of the factory and the example crafts of the CAD designer (game data)
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "content.hpp"
#include "i18n.hpp"

namespace {
struct B {
    Design d;
    B& add(const char* id, double diam = 0, double len = 0, int cluster = 1, double diam2 = 0) {
        int def = CATALOG.find(id);
        if (def < 0) return *this;
        PartInst p = makeInst(def);
        if (diam > 0) { p.diam = diam; p.diam2 = diam; }
        if (diam2 > 0) p.diam2 = diam2;
        if (len > 0) p.length = len;
        p.cluster = cluster;
        d.stack.push_back(p);
        return *this;
    }
    // payload fairing: open() at its stack position, close() after the last part it covers (the skirt
    // length becomes the height of those parts)
    int fairingAt = -1;
    B& fairing(double diam) {
        add("fairing", diam);
        fairingAt = (int)d.stack.size() - 1;
        return *this;
    }
    B& endFairing() {
        if (fairingAt < 0) return *this;
        double h = 0;
        for (size_t i = fairingAt + 1; i < d.stack.size(); i++) h += partGeom(d.stack[i]).height;
        d.stack[fairingAt].length = h;
        fairingAt = -1;
        return *this;
    }
    B& rad(const char* id, int count) {
        int def = CATALOG.find(id);
        if (def >= 0 && !d.stack.empty()) d.stack.back().radial.push_back({def, count});
        return *this;
    }
};
} // namespace

std::vector<Design> builtinTemplates() {
    std::vector<Design> out;
    {
        B b;
        b.d.name = "Kestrel Orbiter";
        // proportions after Falcon 9: 3.7 m core, nine engines on a 36 m first stage, a 5.2 m fairing and a
        // second stage of 6 m + its engine (the real tank is ~9 m; shorter here so a stage flown prograde, as the
        // tutorial teaches, keeps a thrust-to-weight of 1.5 instead of a steeply lofted, lossy climb)
        b.fairing(5.2).add("probe_ring", 3.7).rad("solar_s", 2).rad("bat_s", 1).endFairing();
        b.add("tank_kerolox", 3.7, 6).add("eng_kv981", 3.7);
        b.add("decoupler", 3.7).add("tank_kerolox", 3.7, 36).add("eng_kb845", 3.7, 0, 9);
        out.push_back(b.d);
    }
    {
        B b;
        b.d.name = "Aurora Crew Mission";
        b.fairing(5.2).add("chute_cluster").add("capsule3").add("shield", 3.9);
        b.add("decoupler", 3.9).add("tank_hyper", 3.9, 0.8).rad("solar_m", 2).add("eng_ho27", 3.9, 0, 2).endFairing();
        b.add("decoupler", 3.9).add("tank_kerolox", 3.9, 10).add("eng_kv981", 3.9);
        b.add("decoupler", 3.9).add("tank_kerolox", 3.9, 40).rad("srb_2", 2).add("eng_kb845", 3.9, 0, 9);
        out.push_back(b.d);
    }
    {
        B b;
        b.d.name = "Selene Lander";
        b.fairing(4.4).add("probe_ring", 2.5).rad("solar_s", 3).rad("bat_s", 2);
        b.add("tank_hyper", 2.5, 1.8).rad("legs", 4).add("eng_hl45", 2.5);
        b.add("decoupler", 2.5).add("adapter", 2.5, 0, 1, 3.7).endFairing();
        b.add("tank_hydrolox", 3.7, 10).add("eng_hu110", 3.7, 0, 2); // like the S-IVB: orbit insertion and the burn to the Moon
        b.add("decoupler", 3.7).add("tank_kerolox", 3.7, 34).add("eng_kb845", 3.7, 0, 9);
        out.push_back(b.d);
    }
    {
        B b;
        b.d.name = "Ion Explorer";
        b.fairing(4.0).add("probe_bus").rad("solar_m", 2).rad("bat_s", 2);
        b.add("tank_xenon", 1.25, 1.2).add("eng_ht5", 1.25, 0, 4);
        b.add("decoupler", 1.25).add("adapter", 1.25, 0, 1, 3.7).endFairing();
        b.add("tank_hydrolox", 3.7, 12).add("eng_hu110", 3.7, 0, 2);
        b.add("decoupler", 3.7).add("tank_kerolox", 3.7, 30).add("eng_kb845", 3.7, 0, 7);
        out.push_back(b.d);
    }
    {
        B b;
        b.d.name = "Lightsail Pathfinder";
        b.fairing(2.8).add("sail_m").add("probe_s").rad("solar_s", 2).rad("bat_s", 1);
        b.add("decoupler", 0.8).add("adapter", 0.8, 0, 1, 2.5).endFairing();
        b.add("tank_hydrolox", 2.5, 6).add("eng_hu110", 2.5);
        b.add("decoupler", 2.5).add("tank_kerolox", 2.5, 18).add("eng_kb845", 2.5, 0, 2);
        out.push_back(b.d);
    }
    {
        B b;
        b.d.name = "Nuclear Voyager";
        b.fairing(5.4).add("probe_ring", 3.7).rad("solar_m", 2).rad("rtg", 2);
        b.add("tank_lh2", 3.7, 14).add("eng_nt333", 3.7).endFairing();
        b.add("decoupler", 3.7).add("tank_methalox", 3.7, 16).add("eng_mv2700", 3.7);
        b.add("decoupler", 3.7).add("tank_methalox", 3.7, 42).add("eng_mh2600", 3.7, 0, 4);
        out.push_back(b.d);
    }
    {
        B b;
        b.d.name = "Hyperspace Explorer HX";
        b.fairing(4.6).add("probe_bus").rad("solar_m", 2).rad("rtg", 2).rad("bat_l", 1);
        b.add("hyperdrive").add("tank_hyper", 2.5, 1.5).rad("legs", 4).add("eng_hl45", 2.5, 0, 2);
        b.add("decoupler", 2.5).add("adapter", 2.5, 0, 1, 3.7).endFairing();
        b.add("tank_kerolox", 3.7, 8).add("eng_kv981", 3.7);
        b.add("decoupler", 3.7).add("tank_kerolox", 3.7, 36).add("eng_kb845", 3.7, 0, 9);
        out.push_back(b.d);
    }
    return out;
}

namespace {
// a point of a fuselage's (Shape::Loft) surface and the outward normal there (craft frame, the fuselage unrotated):
// zl = position along it from its centre [m], th = angle around the section (0: +X, 90 degrees: the top)
void loftSurface(const Component& L, double zl, double thDeg, Vec3d& p, Vec3d& n) {
    auto at = [&](double z, double th) {
        double nose = std::clamp(L.noseLen, 0.02, 0.6), tail = std::clamp(L.tailLen, 0.02, 0.7);
        if (nose + tail > 0.98) { double k = 0.98 / (nose + tail); nose *= k; tail *= k; }
        double expo = 2.0 / (2.0 + 2.5 * std::clamp(L.boxy, 0.0, 1.0));
        double s = std::clamp(z / L.dims.z + 0.5, 0.0, 1.0), yc = 0, f = 1;
        if (s > 1 - nose) {
            double t = (1 - s) / nose, e = 1.0 - 0.5 * std::clamp(L.bluff, 0.0, 1.0);
            f = std::pow(std::max(0.0, 1 - (1 - t) * (1 - t)), e);
        } else if (s < tail) {
            double t = s / tail, sm = t * t * (3 - 2 * t);
            yc = L.upsweep * 0.5 * (1 - sm) * (1 - std::clamp(L.tailR, 0.0, 1.0) * 0.5);
            f = L.tailR + (1 - L.tailR) * std::pow(sm, 0.75);
        }
        double c = std::cos(th * DEG), sn = std::sin(th * DEG);
        double x = 0.5 * f * (c < 0 ? -1 : 1) * std::pow(std::fabs(c), expo);
        double y = 0.5 * f * (sn < 0 ? -1 : 1) * std::pow(std::fabs(sn), expo) * (1 - std::fabs(yc)) + yc * 0.5;
        return Vec3d{x * L.dims.x, y * L.dims.y, z} + L.pos;
    };
    p = at(zl, thDeg);
    Vec3d dz = at(zl + 0.02, thDeg) - at(zl - 0.02, thDeg), dt = at(zl, thDeg + 0.5) - at(zl, thDeg - 0.5);
    n = norm(cross(dt, dz));
    if (dot(n, p - Vec3d{L.pos.x, L.pos.y, p.z}) < 0) n = n * -1.0;
}
// exact tail-cone axis centre at the aft end of an unrotated Shape::Loft fuselage
Vec3d loftTailEnd(const Component& L) {
    double yc = L.upsweep * 0.5 * (1.0 - std::clamp(L.tailR, 0.0, 1.0) * 0.5);
    return {L.pos.x, L.pos.y + yc * 0.5 * L.dims.y, L.pos.z - 0.5 * L.dims.z};
}
// exact 3D point on a wing panel (matches render.cpp airfoilMesh): u in [0=root..1=tip], xc in [0=LE..1=TE],
// zSign in [-1=lower surface, 0=mid-plane, +1=upper surface]
Vec3d airfoilPoint(const Component& k, double u, double xc, double zSign = 0.0) {
    double taper = std::clamp(k.taper, 0.1, 1.0);
    double aspect = k.dims.x / std::max(k.dims.y, 1e-4);
    double cr = 2.0 / (1.0 + taper), ct = taper * cr;
    double tl = std::tan(std::clamp(k.sweep, -80.0, 80.0) * DEG) * aspect;
    double num = 0.0, den = 0.0;
    for (int i = 0; i < 64; i++) {
        double uu = (i + 0.5) / 64.0, c = cr + (ct - cr) * uu;
        num += c * (uu * tl + c * 0.5);
        den += c;
    }
    double ys = -num / den;
    int root = airfoilRoot(k);
    double sx = root > 0 ? 0.5 - u : u - 0.5;
    double c = cr + (ct - cr) * u;
    double sy = u * tl + xc * c + ys;
    double x = std::clamp(xc, 0.0, 1.0);
    double thick = 5.0 * (0.2969 * std::sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x);
    double sz = thick * c * zSign;
    return k.pos + k.rot().toMat() * Vec3d{sx * k.dims.x, sy * k.dims.y, sz * k.dims.z};
}
// join a wingtip / winglet / sharklet seamlessly onto the parent panel's tip chord (zero gap or vertical offset)
Component attachWingtip(Component tip, const Component& parent, double overlap = 0.08) {
    Vec3d pTip = airfoilPoint(parent, 1.0, 0.5, 0.0);
    Vec3d inDir = norm(airfoilPoint(parent, 0.95, 0.5, 0.0) - pTip);
    tip.pos = pTip; // ensures airfoilRoot(tip) resolves on the same side as parent
    tip.rootSide = airfoilRoot(tip);
    Vec3d pRoot = airfoilPoint(tip, 0.0, 0.5, 0.0);
    tip.pos = tip.pos + (pTip - pRoot) + inDir * overlap;
    return tip;
}
// extend a landing gear strut top up to topY while preserving the exact wheel axle Y height
void seatGearTop(Component& g, double topY) {
    double axleY = g.pos.y - g.dims.z * 0.5;
    if (topY > axleY + g.dims.z) {
        g.dims.z = topY - axleY;
        g.pos.y = 0.5 * (topY + axleY);
    }
}
// seat a wing panel's root in the parts already placed: extend the panel inward along its leading and trailing
// edges (its tip stays where it is) or, extend = false, move it inward whole, until its whole root chord lies
// 3 cm inside them (no slit between the wing and the fuselage it is joined to)
Component seatRoot(Component k, const std::vector<Component>& body, bool extend) {
    if (k.shape != Shape::Airfoil) return k;
    k.rootSide = airfoilRoot(k);
    const double rs = k.rootSide > 0 ? 1.0 : -1.0, sw = std::clamp(k.sweep, -80.0, 80.0) * DEG;
    auto yShift = [&](double s, double crA, double ctA) {
        double num = 0, den = 0;
        for (int i = 0; i < 32; i++) {
            double u = (i + 0.5) / 32, c = crA + (ctA - crA) * u;
            num += c * (u * std::tan(sw) * s + c / 2);
            den += c;
        }
        return -num / den;
    };
    for (int it = 0; it < 80; it++) {
        std::vector<Vec3d> pts;
        airfoilRootEdge(k, pts, 13);
        bool seated = true;
        for (const Vec3d& p : pts) {
            bool in = false;
            for (const Component& o : body) in = in || pointInShape(o, p, -0.03);
            seated = seated && in;
        }
        if (seated) break;
        const double dl = 0.05;
        Mat3d R = k.rot().toMat();
        if (!extend) {
            k.pos = k.pos + R * Vec3d{rs * dl, 0, 0};
            continue;
        }
        double s = k.dims.x, tp = std::clamp(k.taper, 0.1, 1.0);
        double crA = 2 / (1 + tp) * k.dims.y, ctA = tp * crA;
        double s2 = s + dl, crA2 = crA + dl * (crA - ctA) / s, tp2 = ctA / crA2;
        double y0 = yShift(s, crA, ctA), y1 = yShift(s2, crA2, ctA);
        k.pos = k.pos + R * Vec3d{rs * dl / 2, y0 - std::tan(sw) * dl - y1, 0};
        k.dims.x = s2;
        k.dims.y = crA2 * (1 + tp2) / 2;
        k.taper = tp2;
    }
    return k;
}
// a window lying on the surface at p (normal n): its up edge toward the craft's top (+Y), or forward on a roof
Component windowAt(const char* name, Vec3d p, Vec3d n, double w, double h, double taper, double rim, Rgba8 frame, double mass) {
    Component k = makeComponent(Func::Window);
    k.name = name;
    k.dims = {w, h, 0.02};
    k.taper = taper;
    k.rim = rim;
    k.color = frame;
    k.massOverride = mass;
    Vec3d up = std::fabs(n.y) > 0.9 ? Vec3d{0, 0, 1} : Vec3d{0, 1, 0};
    Vec3d y = norm(up - n * dot(up, n)), x = cross(y, n);
    k.pos = p;
    k.rotDeg = eulerDegOf(Mat3d::fromCols(x, y, n));
    return k;
}
} // namespace

std::vector<Craft> builtinCrafts() {
    std::vector<Craft> out;
    {
        Craft c;
        c.name = "Finned Sounding Rocket";
        auto add = [&](Component k) { c.comps.push_back(k); };
        Component srb = makeComponent(Func::Engine, CATALOG.find("srb_1"));
        srb.dims = {0.65, 0.65, 12};
        srb.pos = {0, 0, 6};
        srb.stage = 0;
        add(srb);
        Component fin = makeComponent(Func::Wing);
        fin.name = "Tail fin";
        fin.dims = {1.4, 2.2, 0.06};
        fin.material = 1;   // titanium: tolerates the Mach 4 heating of the leading edges
        fin.hollow = true;
        fin.wall = 0.003;
        fin.color = MATERIALS[1].color;
        fin.pos = {0.65 + 0.7, 0, 1.4};
        fin.rotDeg = {90, 0, 0};
        fin.symmetry = 4;
        fin.stage = 0;
        add(fin);
        Component dec = makeComponent(Func::Structure);
        dec.name = "Separation ring";
        dec.shape = Shape::Cylinder;
        dec.dims = {0.65, 0.65, 0.25};
        dec.pos = {0, 0, 12.125};
        dec.color = {200, 150, 40, 255};
        dec.massOverride = 40;
        dec.stage = 0;
        add(dec);
        // shallow spherical-cap shield: its centre of curvature lies behind the CoM, so the payload
        // re-enters stably shield-first (a flat disk gives no restoring torque)
        Component shield = makeComponent(Func::HeatShield);
        shield.shape = Shape::Ellipsoid;
        shield.dims = {0.95, 0.95, 0.22};
        shield.pos = {0, 0, 12.4};
        shield.massOverride = 260; // ablator + backshell structure keeps the CoM low
        shield.stage = 1;
        add(shield);
        Component cmd = makeComponent(Func::Command, CATALOG.find("probe_ring"));
        cmd.dims = {0.65, 0.65, 0.5};
        cmd.pos = {0, 0, 12.8};
        cmd.stage = 1;
        add(cmd);
        Component nose = makeComponent(Func::Structure);
        nose.name = "Nose cone";
        nose.shape = Shape::Cylinder;
        nose.dims = {0.65, 0.3, 1.5};
        nose.pos = {0, 0, 13.8};
        nose.material = 3;
        nose.color = {236, 236, 240, 255};
        nose.stage = 1;
        add(nose);
        Component chute = makeComponent(Func::Parachute, CATALOG.find("chute"));
        chute.dims = {0.3, 0.25, 0.5};
        chute.pos = {0, 0, 14.8};
        chute.stage = 1;
        add(chute);
        out.push_back(c);
    }
    // ---------------- aircraft (CAD): +Z up for rotorcraft, +Z forward / +Y up for aeroplanes
    auto part = [](Func f, const char* id) { return makeComponent(f, id ? CATALOG.find(id) : -1); };
    auto box = [](const char* name, Vec3d dims, Vec3d pos, double mass, Rgba8 col) {
        Component k = makeComponent(Func::Structure);
        k.name = name;
        k.dims = dims;
        k.pos = pos;
        k.massOverride = mass;
        k.color = col;
        return k;
    };
    // shape helpers for the aircraft and rovers below
    auto cyl = [](const char* name, double rb, double rt, double L, Vec3d pos, Vec3d rot, double mass, Rgba8 col) {
        Component k = makeComponent(Func::Structure);
        k.name = name;
        k.shape = Shape::Cylinder;
        k.dims = {rb, rt, L};
        k.pos = pos;
        k.rotDeg = rot;
        k.massOverride = mass;
        k.color = col;
        return k;
    };
    auto ell = [](const char* name, Vec3d radii, Vec3d pos, Vec3d rot, double mass, Rgba8 col) {
        Component k = makeComponent(Func::Structure);
        k.name = name;
        k.shape = Shape::Ellipsoid;
        k.dims = radii;
        k.pos = pos;
        k.rotDeg = rot;
        k.massOverride = mass;
        k.color = col;
        return k;
    };
    // a streamlined body (Shape::Loft): width, height, length; nose / tail length, tail end, upsweep, bluntness, squareness
    auto loft = [](const char* name, Vec3d dims, Vec3d pos, Vec3d rot, double nose, double tail, double tailR, double up, double bluff, double boxy,
                   double mass, Rgba8 col) {
        Component k = makeComponent(Func::Structure);
        k.name = name;
        k.shape = Shape::Loft;
        k.dims = dims;
        k.pos = pos;
        k.rotDeg = rot;
        k.noseLen = nose;
        k.tailLen = tail;
        k.tailR = tailR;
        k.upsweep = up;
        k.bluff = bluff;
        k.boxy = boxy;
        k.massOverride = mass;
        k.color = col;
        return k;
    };
    const Vec3d FWD_Y{90, 0, 180}; // a loft lying along +Y (the nose of a rotorcraft), its height up (+Z)
    // a wing panel (Shape::Airfoil): span, mean chord, thickness, taper, leading-edge sweep
    auto panel = [](const char* name, Vec3d dims, double taper, double sweep, Vec3d pos, Vec3d rot, double mass, Rgba8 col) {
        Component k = makeComponent(Func::Wing);
        k.name = name;
        k.shape = Shape::Airfoil;
        k.dims = dims;
        k.taper = taper;
        k.sweep = sweep;
        k.pos = pos;
        k.rotDeg = rot;
        k.massOverride = mass;
        k.color = col;
        k.material = 0; // (painted aluminium: the aircraft's panels; winged spacecraft get their tiles below)
        return k;
    };
    const Rgba8 glass{46, 70, 98, 255}, dark{30, 32, 36, 255}, metal{150, 154, 160, 255};
    {
        // Electric coaxial utility helicopter after Kamov Ka-226T: two-tone rescue orange & white cabin with
        // panoramic glazed nose (visible twin crew seats & instrument console), twin turboshaft intakes/exhausts
        // in upper cowling, coaxial 3-blade rotor with swashplate, tapered twin tail booms with endplate fins,
        // sponsons and quadricycle oleo landing gear. ~1.6 t. +Z up, nose toward +Y.
        Craft c;
        c.name = "Kestrel Helicopter";
        const Rgba8 orange{222, 92, 28, 255}, white{240, 242, 245, 255}, trim{36, 42, 52, 255}, beacon{224, 38, 38, 255};
        // Main fuselage cabin pod & contrasting lower rescue-orange belly band
        c.comps.push_back(loft("Cabin", {1.76, 1.78, 3.65}, {0, 0.30, 1.26}, FWD_Y, 0.40, 0.28, 0.58, 0.10, 0.84, 0.42, 310, white));
        c.comps.push_back(loft("Cabin lower fairing", {1.79, 0.72, 3.45}, {0, 0.32, 0.80}, FWD_Y, 0.40, 0.30, 0.55, 0.08, 0.85, 0.46, 30, orange));
        // Panoramic glazed cockpit nose with frame arches & visible dual seats/instrument console
        {
            Component gl = loft("Glazed nose", {1.66, 1.50, 1.85}, {0, 1.28, 1.34}, FWD_Y, 0.60, 0.06, 0.96, 0.0, 0.88, 0.32, 28, glass);
            gl.material = MAT_GLASS;
            c.comps.push_back(gl);
            // Center windscreen divider & side window frame bars
            c.comps.push_back(box("Windscreen center post", {0.045, 0.95, 0.045}, {0, 1.84, 1.62}, 0.5, trim));
            for (int side = -1; side <= 1; side += 2) {
                Component post = box("Canopy side frame", {0.045, 0.85, 0.045}, {side * 0.72, 1.48, 1.65}, 0.5, trim);
                post.rotDeg = {0, 0, side * 12.0};
                c.comps.push_back(post);
                // Side passenger door windows & boarding step bar with mounting brackets
                Component sw = box("Cabin side window", {0.03, 0.88, 0.54}, {side * 0.88, 0.05, 1.38}, 1, glass);
                sw.material = MAT_GLASS;
                c.comps.push_back(sw);
                c.comps.push_back(cyl("Boarding step", 0.02, 0.02, 1.05, {side * 0.94, 0.25, 0.52}, {90, 0, 0}, 2, metal));
                for (double yb : {-0.10, 0.60})
                    c.comps.push_back(box("Step bracket", {0.42, 0.04, 0.04}, {side * 0.75, yb, 0.54}, 0.2, metal));
                // Crew seats inside glazed nose
                c.comps.push_back(box("Pilot seat", {0.38, 0.40, 0.56}, {side * 0.34, 1.15, 1.18}, 2, trim));
                c.comps.push_back(ell("Pilot helmet", {0.11, 0.12, 0.12}, {side * 0.34, 1.18, 1.56}, {}, 0.2, white));
            }
            c.comps.push_back(box("Instrument panel", {1.10, 0.36, 0.24}, {0, 1.68, 1.14}, 4, trim));
        }
        // Upper twin-turboshaft engine & main gearbox cowling with side intakes and angled exhaust ducts
        c.comps.push_back(loft("Engine and gearbox fairing", {1.12, 0.74, 2.85}, {0, -0.30, 2.12}, FWD_Y, 0.36, 0.42, 0.36, 0.08, 0.72, 0.50, 95, orange));
        for (int side = -1; side <= 1; side += 2) {
            c.comps.push_back(loft("Intake nacelle", {0.34, 0.34, 0.85}, {side * 0.46, 0.48, 2.12}, FWD_Y, 0.15, 0.50, 0.4, 0, 0.9, 0.4, 6, white));
            c.comps.push_back(cyl("Intake grille", 0.14, 0.14, 0.04, {side * 0.46, 0.90, 2.12}, {90, 0, 0}, 0.5, dark));
            c.comps.push_back(cyl("Turbine exhaust", 0.11, 0.13, 0.36, {side * 0.44, -1.35, 2.08}, {90, 0, side * -28.0}, 2, metal));
        }
        c.comps.push_back(cyl("Pitot probe", 0.012, 0.008, 0.45, {0, 2.25, 1.02}, {90, 0, 0}, 0.2, metal));
        c.comps.push_back(ell("Anti-collision beacon", {0.06, 0.06, 0.07}, {0, -1.35, 2.33}, {}, 0.2, beacon));
        // Tapered twin tail booms, horizontal stabilizer with endplate fins (Kamov signature)
        for (int side = -1; side <= 1; side += 2) {
            c.comps.push_back(loft(side > 0 ? "Right tail boom" : "Left tail boom", {0.25, 0.28, 3.95}, {side * 0.52, -2.75, 1.82},
                                   {90, 0, 180 + side * 4.0}, 0.06, 0.55, 0.52, 0.18, 1.0, 0.3, 28, white));
            c.comps.push_back(loft("Tail boom stripe", {0.26, 0.10, 3.55}, {side * 0.52, -2.75, 1.82}, {90, 0, 180 + side * 4.0},
                                   0.06, 0.55, 0.52, 0.18, 1.0, 0.3, 1, orange));
            Component fin = panel(side > 0 ? "Right fin" : "Left fin", {1.25, 0.78, 0.07}, 0.65, -20, {side * 0.70, -4.64, 2.02}, {0, -90, 0}, 6, orange);
            c.comps.push_back(fin);
        }
        c.comps.push_back(panel("Stabiliser", {1.95, 0.64, 0.07}, 1.0, 0, {0, -4.62, 1.80}, {}, 12, white));
        Component cock = part(Func::Command, "capsule1");
        cock.name = "Flight computer";
        cock.dims = {0.4, 0.4, 0.5};
        cock.pos = {0, 0.55, 1.0};
        cock.massOverride = 60;
        c.comps.push_back(cock);
        Component bat = part(Func::Battery, "bat_l");
        for (int k = 0; k < 4; k++) {
            Component b = bat;
            b.pos = {k < 2 ? -0.45 : 0.45, k % 2 ? -0.6 : 0.2, 0.78};
            c.comps.push_back(b);
        }
        Component rot = part(Func::Rotor, "rotor_coax");
        rot.dims = {0.075, 0.075, 0.96};
        rot.pos = {0, 0, 2.22 + rot.dims.z / 2};
        c.comps.push_back(rot);
        // Quadricycle oleo gear with streamlined main wheel sponsons
        Component g = part(Func::Wheel, "wheel");
        g.dims = {0.06, 0.06, 0.44};
        g.massOverride = 24;
        const Vec3d wheels[4] = {{-0.64, 1.18, 0.0}, {0.64, 1.18, 0.0}, {-1.02, -0.55, 0.0}, {1.02, -0.55, 0.0}};
        for (const Vec3d& w : wheels) {
            Component k = g;
            k.pos = {w.x, w.y, 0.35 + 0.22};
            k.name = w.y > 0 ? "Front wheel" : "Main wheel";
            c.comps.push_back(k);
        }
        for (int side = -1; side <= 1; side += 2)
            c.comps.push_back(loft("Main gear sponson", {0.58, 0.22, 0.42}, {side * 0.78, -0.55, 0.78}, FWD_Y, 0.3, 0.3, 0.5, 0, 0.7, 0.4, 6, orange));
        out.push_back(c);
    }
    {
        // NASA Ingenuity Mars Helicopter (1.8 kg): compact gold Kapton MLI insulated fuselage (13.6 x 16.3 x 19.5 cm)
        // with bottom optics plate (navigation camera, RTE color camera, laser altimeter), slender carbon mast,
        // coaxial 1.21 m tapered carbon rotors with swashplate, top rectangular solar array (42.5 x 16.5 cm) &
        // UHF patch antenna, and four slender carbon-composite legs with small foot tips (no oversized pads).
        Craft c;
        c.name = "Mars Helicopter";
        const Rgba8 goldFoil{226, 178, 52, 255}, carbon{38, 40, 46, 255}, whiteTrim{234, 236, 240, 255};
        // Gold Kapton MLI fuselage box + bottom optical sensor deck
        Component fus = box("Fuselage MLI", {0.136, 0.163, 0.195}, {0, 0, 0.225}, 0.42, goldFoil);
        fus.material = MAT_GOLD_MLI;
        c.comps.push_back(fus);
        c.comps.push_back(box("Bottom optics deck", {0.128, 0.152, 0.014}, {0, 0, 0.123}, 0.03, carbon));
        c.comps.push_back(cyl("Navigation camera lens", 0.014, 0.012, 0.012, {0, 0.035, 0.114}, {}, 0.005, dark));
        c.comps.push_back(cyl("Laser altimeter", 0.011, 0.011, 0.012, {0, -0.035, 0.114}, {}, 0.005, metal));
        c.comps.push_back(cyl("Color camera (RTE)", 0.012, 0.010, 0.018, {0, 0.084, 0.155}, {72, 0, 0}, 0.002, dark));
        c.comps.push_back(box("Aft telemetry trim", {0.018, 0.008, 0.014}, {0, -0.084, 0.155}, 0.002, metal));
        // Upper structural collar & flight computer inside MLI box
        c.comps.push_back(cyl("Mast collar", 0.032, 0.024, 0.030, {0, 0, 0.335}, {}, 0.02, metal));
        Component cpu = part(Func::Command, "probe_s");
        cpu.name = "Flight computer";
        cpu.dims = {0.05, 0.05, 0.05};
        cpu.pos = {0, 0, 0.225};
        cpu.massOverride = 0.22;
        c.comps.push_back(cpu);
        // Slender carbon-composite mast carrying coaxial 1.21 m rotors and top solar panel
        Component mast = cyl("Mast", 0.011, 0.009, 0.36, {0, 0, 0.50}, {}, 0.04, carbon);
        mast.material = 3;
        c.comps.push_back(mast);
        Component rot = part(Func::Rotor, "rotor_mars");
        rot.dims = {0.015, 0.015, 0.24};
        rot.pos = {0, 0, 0.47};
        c.comps.push_back(rot);
        // Top rectangular solar array (42.5 x 16.5 cm, real Ingenuity dimensions) + aluminum rim + UHF antenna
        Component sol = part(Func::Solar, "solar_s");
        sol.name = "Solar panel";
        sol.dims = {0.425, 0.008, 0.165};
        sol.rotDeg = {90, 0, 0};
        sol.pos = {0, 0, 0.675};
        sol.massOverride = 0.07;
        c.comps.push_back(sol);
        c.comps.push_back(box("Solar frame", {0.435, 0.175, 0.006}, {0, 0, 0.618}, 0.015, whiteTrim));
        c.comps.push_back(cyl("UHF antenna", 0.004, 0.003, 0.110, {0, 0, 0.732}, {}, 0.005, whiteTrim));
        // Four slender splayed carbon-composite legs (38.4 cm) with hinge brackets at fuselage bottom corners
        for (int k = 0; k < 4; k++) {
            double a = (k * 90.0 + 45.0) * DEG;
            Component br = box("Leg hinge bracket", {0.022, 0.022, 0.018}, {std::cos(a) * 0.082, std::sin(a) * 0.082, 0.145}, 0.005, metal);
            c.comps.push_back(br);
        }
        Component leg = part(Func::Legs, "legs");
        leg.dims = {0.007, 0.007, 0.384};
        leg.pos = {0.122, 0.122, -0.025};
        leg.rotDeg = {0, -28, 45};
        leg.symmetry = 4;
        leg.massOverride = 0.04;
        leg.color = carbon;
        leg.material = 3;
        c.comps.push_back(leg);
        out.push_back(c);
    }
    {
        // NASA Dragonfly Titan Rotorcraft (JHU/APL design, ~550 kg): insulated cream-white & dark-graphite
        // streamlined lander aeroshell, angled forward camera & LED light pod, ventral DrACO drill & air intake,
        // rear inclined finned MMRTG with cooling ducts, deployable top high-gain parabolic dish antenna,
        // four aerodynamic sting arms carrying four coaxial pairs of 3-blade 1.35 m rotors (8 rotors total),
        // and curved dual landing skids with angled damper struts. +Z up, nose toward +Y.
        Craft c;
        c.name = "Titan Rotorcraft";
        const Rgba8 cream{232, 226, 212, 255}, graphite{54, 58, 66, 255}, alu{178, 184, 192, 255}, goldFoil{224, 176, 52, 255};
        // Main insulated lander body (Solimide thermal shell) + lower graphite thermal belly + side instrument bays
        c.comps.push_back(loft("Lander body", {1.48, 0.86, 2.75}, {0, 0.05, 0.92}, FWD_Y, 0.24, 0.18, 0.72, 0.05, 0.85, 0.76, 175, cream));
        c.comps.push_back(loft("Belly thermal shell", {1.38, 0.34, 2.40}, {0, 0.05, 0.56}, FWD_Y, 0.22, 0.18, 0.74, 0, 0.9, 0.82, 25, graphite));
        c.comps.push_back(box("Top deck", {1.36, 2.15, 0.06}, {0, 0.0, 1.34}, 18, alu));
        // Forward angled science camera & LED floodlight visor pod
        c.comps.push_back(box("Forward camera pod", {0.52, 0.30, 0.24}, {0, 1.36, 0.96}, 5, graphite));
        for (int side = -1; side <= 1; side += 2) {
            c.comps.push_back(cyl("Forward camera lens", 0.055, 0.048, 0.06, {side * 0.13, 1.50, 0.98}, {90, 0, 0}, 0.5, dark));
            // Ventral DrACO pneumatic sampling drills beside skids
            c.comps.push_back(cyl("DrACO sampling drill", 0.045, 0.040, 0.38, {side * 0.64, 0.35, 0.44}, {0, side * 12.0, 0}, 3, alu));
        }
        // Rear inclined MMRTG (white 8-fin RTG) + aft radiator shroud & twin gold heat-transfer ducts
        Component rtg = part(Func::RTG, "rtg");
        rtg.name = "MMRTG";
        rtg.dims = {0.26, 0.26, 1.08};
        rtg.pos = {0, -1.52, 1.12};
        rtg.rotDeg = {58, 0, 0};
        c.comps.push_back(rtg);
        c.comps.push_back(box("RTG mounting frame", {0.68, 0.42, 0.34}, {0, -1.18, 0.95}, 10, graphite));
        for (int side = -1; side <= 1; side += 2) {
            Component pipe = cyl("Thermal loop duct", 0.032, 0.032, 0.72, {side * 0.28, -1.16, 1.20}, {65, 0, 0}, 1, goldFoil);
            pipe.material = MAT_GOLD_MLI;
            c.comps.push_back(pipe);
        }
        // Deployable top-deck High-Gain Parabolic Dish Antenna (Direct-to-Earth DSN) + medium-gain antenna
        c.comps.push_back(cyl("Dish gimbal post", 0.045, 0.040, 0.24, {0, 0.18, 1.46}, {}, 2, alu));
        c.comps.push_back(cyl("High-Gain Dish", 0.56, 0.56, 0.32, {0, 0.22, 1.72}, {-26, 0, 0}, 8, cream));
        c.comps.push_back(cyl("Medium-gain antenna", 0.08, 0.06, 0.28, {-0.44, 0.68, 1.48}, {}, 2, alu));
        // Avionics & 134 Ah lithium-ion battery inside body
        Component cpu = part(Func::Command, "probe_ring");
        cpu.name = "Flight computer";
        cpu.dims = {0.42, 0.42, 0.22};
        cpu.pos = {0, 0.35, 0.95};
        cpu.massOverride = 25;
        c.comps.push_back(cpu);
        Component bat = part(Func::Battery, "bat_l");
        bat.pos = {0, 0.10, 0.88};
        c.comps.push_back(bat);
        // Four sleek aerodynamic sting arms carrying four coaxial pairs of 3-blade rotors (8 rotors total)
        const double armAngs[4] = {42, 138, 222, 318};
        for (int aIdx = 0; aIdx < 4; aIdx++) {
            double rad = armAngs[aIdx] * DEG;
            double sx = std::cos(rad), sy = std::sin(rad);
            Component arm = box("Rotor sting arm", {1.15, 0.15, 0.11}, {sx * 0.92, sy * 0.92, 1.24}, 4.5, graphite);
            arm.rotDeg = {0, 0, armAngs[aIdx]};
            arm.material = 3;
            c.comps.push_back(arm);
            Component br = cyl("Arm brace strut", 0.028, 0.026, 0.92, {sx * 0.86, sy * 0.86, 0.98}, {0, 62, armAngs[aIdx]}, 1.5, alu);
            c.comps.push_back(br);
            Component rot = part(Func::Rotor, "rotor_titan");
            rot.dims = {0.075, 0.075, 0.34};
            rot.pos = {sx * 1.46, sy * 1.46, 1.38};
            c.comps.push_back(rot);
        }
        // Dual curved landing skids (upturned ski tips fore & aft seamlessly joined to skid tube + angled damper struts + crossbars)
        for (int side = -1; side <= 1; side += 2) {
            c.comps.push_back(cyl(side > 0 ? "Right skid" : "Left skid", 0.048, 0.048, 2.65, {side * 0.82, 0.0, 0.05}, {90, 0, 0}, 8, alu));
            // Upturned curved skid tips seamlessly joined at y = +-1.325
            c.comps.push_back(cyl("Skid front tip", 0.036, 0.047, 0.34, {side * 0.82, 1.46, 0.125}, {118, 0, 0}, 1, alu));
            c.comps.push_back(cyl("Skid rear tip", 0.047, 0.036, 0.28, {side * 0.82, -1.44, 0.112}, {62, 0, 0}, 1, alu));
            for (int e = -1; e <= 1; e += 2) {
                Component s2 = part(Func::Legs, "legs");
                s2.name = "Skid strut";
                s2.dims = {0.036, 0.036, 0.66};
                s2.pos = {side * 0.72, e * 0.82, 0.36};
                s2.rotDeg = {0, -side * 16.0, 0};
                s2.massOverride = 3;
                s2.color = alu;
                c.comps.push_back(s2);
            }
        }
        for (int e = -1; e <= 1; e += 2)
            c.comps.push_back(cyl("Skid cross brace", 0.028, 0.028, 1.54, {0, e * 0.82, 0.18}, {0, 90, 0}, 2, graphite));
        out.push_back(c);
    }
    {
        // Advanced jet trainer after BAE Hawk T.2 / Red Arrows: 11.6 m long, 9.4 m span, swept low wing with
        // 2 deg dihedral and double-slotted flaps, swept tailplane, tandem bubble canopy with metal frame arches
        // & twin ejection seats/HUD, side intakes with splitter plates, ventral fins, flap track canoes,
        // wingtip navigation lights, pitot probe and oleo tricycle gear.
        Craft c;
        c.name = "Swift Jet Trainer";
        const Rgba8 red{196, 22, 42, 255}, white{240, 242, 246, 255}, navy{24, 42, 82, 255}, navRed{220, 32, 32, 255}, navGrn{32, 210, 82, 255};
        c.comps.push_back(loft("Hawk Fuselage", {1.26, 1.52, 11.5}, {0, 0.02, 0.25}, {}, 0.34, 0.42, 0.40, 0.22, 0.12, 0.30, 1200, red));
        c.comps.push_back(loft("Hawk Radome", {0.52, 0.54, 1.15}, {0, 0.09, 5.47}, {}, 0.60, 0.04, 1.0, 0, 0.10, 0, 38, white));
        c.comps.push_back(cyl("Nose pitot probe", 0.016, 0.006, 0.72, {0, 0.09, 6.22}, {}, 1, metal));
        // Classic Red Arrows white-and-navy side cheatline accent along fuselage
        for (int side = -1; side <= 1; side += 2)
            c.comps.push_back(box("Fuselage stripe", {0.03, 0.10, 6.6}, {side * 0.62, 0.06, 0.3}, 0.5, white));
        {
            Component cn = loft("Canopy", {0.76, 0.68, 3.35}, {0, 0.62, 2.95}, {}, 0.46, 0.44, 0.08, -0.20, 0.55, 0.10, 30, glass);
            cn.material = MAT_GLASS;
            c.comps.push_back(cn);
            // Flush windscreen bow & middle canopy arch frame + front HUD glass
            c.comps.push_back(ell("Windscreen bow", {0.34, 0.28, 0.035}, {0, 0.61, 3.68}, {14, 0, 0}, 2, dark));
            c.comps.push_back(ell("Canopy center arch", {0.38, 0.34, 0.04}, {0, 0.62, 2.86}, {}, 2, red));
            Component hud = box("HUD combiner", {0.15, 0.12, 0.01}, {0, 0.77, 3.64}, 0.1, Rgba8{70, 210, 130, 255});
            hud.rotDeg = {-42, 0, 0};
            hud.material = MAT_GLASS;
            c.comps.push_back(hud);
            const Rgba8 seatC{46, 50, 56, 255}, helmet{238, 238, 234, 255}, visor{26, 28, 34, 255};
            for (int s = 0; s < 2; s++) {
                double z = s ? 2.35 : 3.30, yb = s ? 0.06 : 0.0;
                c.comps.push_back(box("Ejection seat headrest", {0.26, 0.28, 0.09}, {0, 0.69 + yb, z - 0.27}, 0.1, seatC));
                c.comps.push_back(ell("Pilot's shoulders", {0.17, 0.07, 0.11}, {0, 0.66 + yb, z - 0.14}, {}, 0.1, navy));
                c.comps.push_back(ell("Helmet", {0.11, 0.12, 0.13}, {0, 0.77 + yb, z - 0.13}, {}, 0.1, helmet));
                c.comps.push_back(ell("Visor", {0.09, 0.045, 0.045}, {0, 0.76 + yb, z - 0.02}, {}, 0.1, visor));
                c.comps.push_back(box("Instrument coaming", {0.30, 0.08, 0.16}, {0, 0.66 + yb, z + 0.36}, 0.1, seatC));
            }
        }
        c.comps.push_back(loft("Hawk Dorsal spine", {0.42, 0.42, 3.65}, {0, 0.60, -0.40}, {}, 0.25, 0.50, 0.20, -0.30, 0.60, 0.20, 4, red));
        c.comps.push_back(box("UHF blade antenna", {0.025, 0.30, 0.24}, {0, 0.94, 0.35}, 0.5, white));
        for (int side = -1; side <= 1; side += 2) {
            c.comps.push_back(loft(side > 0 ? "Left intake" : "Right intake", {0.54, 0.80, 2.45}, {side * 0.65, 0.02, 1.05}, {},
                                   0.04, 0.60, 0.25, 0, 1.0, 0.45, 24, red));
            c.comps.push_back(loft("Intake face", {0.42, 0.64, 0.06}, {side * 0.65, 0.02, 2.27}, {}, 0.3, 0.3, 1.0, 0, 1.0, 0.45, 1, dark));
            c.comps.push_back(box("Intake splitter plate", {0.025, 0.74, 0.48}, {side * 0.40, 0.02, 2.15}, 1, white));
            Component wg = panel(side < 0 ? "Left wing" : "Right wing", {4.7, 1.78, 0.18}, 0.36, 26, {side * 2.35, -0.38, -0.12},
                                 {-93, 0, side * 2.0}, 300, red);
            wg.flap = 50;
            c.comps.push_back(wg);
            // Under-wing flap track canoes (2 per wing) + wingtip navigation light seated cleanly on the wing
            for (int fc = 0; fc < 2; fc++) {
                double u = 0.36 + fc * 0.23;
                Vec3d fp = airfoilPoint(wg, u, 0.84, -1.0);
                c.comps.push_back(loft("Flap track fairing", {0.14, 0.16, 0.92}, {fp.x, fp.y - 0.04, fp.z - 0.10}, {}, 0.3, 0.5, 0.2, 0, 0.5, 0.2, 1, white));
            }
            {
                Vec3d np = airfoilPoint(wg, 1.0, 0.32, 0.0);
                c.comps.push_back(ell("Wingtip nav light", {0.055, 0.045, 0.14}, {np.x + side * 0.015, np.y, np.z}, {}, 0.2, side > 0 ? navRed : navGrn));
            }
            c.comps.push_back(panel(side < 0 ? "Left tailplane" : "Right tailplane", {2.2, 0.95, 0.08}, 0.45, 30, {side * 1.1, 0.08, -4.75},
                                    {-90, 0, side * 10.0}, 40, white));
            // Twin ventral stability strakes under aft fuselage
            Component vf = box("Ventral fin", {0.04, 0.26, 1.25}, {side * 0.26, -0.48, -3.55}, 2, white);
            vf.rotDeg = {0, 0, side * -18.0};
            c.comps.push_back(vf);
        }
        c.comps.push_back(seatRoot(panel("Fin and rudder", {2.0, 1.45, 0.10}, 0.45, 40, {0, 1.55, -4.5}, {-90, 0, -90}, 50, red), c.comps, true));
        c.comps.push_back(box("Fin tip cap", {0.11, 0.16, 0.72}, {0, 2.58, -5.05}, 1, navy));
        Component cock = part(Func::Command, "capsule1");
        cock.name = "Cockpit";
        cock.dims = {0.55, 0.45, 1.6};
        cock.pos = {0, 0.1, 3.0};
        cock.massOverride = 320;
        cock.color = Rgba8{52, 56, 62, 255};
        c.comps.push_back(cock);
        Component jet = part(Func::Jet, "jet_tf27");
        jet.pos = {0, 0, -3.6};
        c.comps.push_back(jet);
        Component tank = makeComponent(Func::Tank);
        tank.prop = Prop::JetFuel;
        tank.name = "Fuel tank";
        tank.color = propColor(Prop::JetFuel);
        tank.dims = {0.55, 0.55, 2.2};
        tank.pos = {0, 0, 0.6};
        c.comps.push_back(tank);
        Component bat = part(Func::Battery, "bat_s");
        bat.pos = {0, -0.2, 2.0};
        c.comps.push_back(bat);
        Component g = part(Func::Wheel, "wheel");
        g.rotDeg = {-90, 0, 0};
        g.dims = {0.075, 0.075, 0.77};
        g.pos = {0, -0.55 - g.dims.z / 2, 3.6};
        g.name = "Nose gear";
        c.comps.push_back(g);
        for (int side = -1; side <= 1; side += 2) {
            Component m = g;
            m.name = "Main gear";
            m.dims = {0.085, 0.085, 0.85};
            m.pos = {side * 1.55, -0.47 - m.dims.z / 2, -0.9};
            c.comps.push_back(m);
        }
        out.push_back(c);
    }
    {
        // Apollo Lunar Roving Vehicle (LRV, Apollo 15-17): 3.1 m long, 2.3 m wheelbase, 1.8 m track, ~210 kg dry.
        // Tubular aluminum folding truss chassis, gold Kapton MLI forward battery/avionics bay with silver louvers,
        // iconic red-orange curved fiberglass dust fenders, double-wishbone suspension arms, four 81.8 cm zinc-wire
        // mesh wheels with titanium chevron treads and gold hubcaps, twin tubular folding seats with safety belts,
        // central T-handle hand controller & navigation console, umbrella-style gold wire-mesh high-gain dish antenna,
        // pan/tilt TV camera on mast, low-gain whip antenna, and aft scientific pallet with lunar tools.
        Craft c;
        c.name = "Lunar Rover";
        const Rgba8 alu{204, 208, 214, 255}, fenderCol{188, 72, 38, 255}, goldFoil{232, 182, 54, 255},
            silverFoil{224, 230, 238, 255}, seatMesh{92, 98, 108, 255}, cream{226, 224, 214, 255};
        // Tubular aluminum folding truss chassis + center floor deck & footrests
        Component ch = box("Chassis truss", {1.16, 0.14, 2.86}, {0, 0.50, 0.0}, 42, alu);
        ch.shape = Shape::Truss;
        c.comps.push_back(ch);
        c.comps.push_back(box("Floor deck", {1.14, 0.03, 1.32}, {0, 0.58, -0.10}, 10, alu));
        c.comps.push_back(box("Footrest panel", {1.08, 0.03, 0.36}, {0, 0.59, 0.62}, 3, alu));
        // Forward chassis bay wrapped in Gold Kapton MLI + dual silver-zinc batteries & thermal dust covers
        Component fwdBay = box("Forward avionics bay MLI", {1.06, 0.34, 0.72}, {0, 0.74, 1.06}, 16, goldFoil);
        fwdBay.material = MAT_GOLD_MLI;
        c.comps.push_back(fwdBay);
        Component lcru = box("LCRU relay unit MLI", {0.42, 0.26, 0.34}, {-0.30, 0.96, 1.24}, 6, silverFoil);
        lcru.material = MAT_SILVER_MLI;
        c.comps.push_back(lcru);
        Component bat = part(Func::Battery, "bat_s");
        for (int k = 0; k < 2; k++) {
            Component b = bat;
            b.name = "Silver-zinc battery";
            b.dims = {0.34, 0.24, 0.42};
            b.pos = {k ? 0.28 : -0.28, 0.72, 1.18};
            b.massOverride = 27;
            b.color = goldFoil;
            b.material = MAT_GOLD_MLI;
            c.comps.push_back(b);
        }
        // Central control & display console with T-handle hand controller
        c.comps.push_back(cyl("Console pedestal", 0.035, 0.035, 0.44, {0, 0.78, 0.32}, {-90, 0, 0}, 2, alu));
        Component disp = box("Control and display console", {0.32, 0.34, 0.14}, {0, 1.08, 0.36}, 6, dark);
        disp.rotDeg = {-24, 0, 0};
        c.comps.push_back(disp);
        c.comps.push_back(cyl("T-handle stem", 0.014, 0.014, 0.44, {0, 0.80, 0.12}, {-82, 0, 0}, 0.5, metal));
        c.comps.push_back(cyl("T-handle grip", 0.016, 0.016, 0.16, {0, 1.02, 0.12}, {0, 90, 0}, 0.5, dark));
        // Twin tubular-frame folding astronaut seats (mesh cushions, backboards, arm rails, footbars)
        for (int side = -1; side <= 1; side += 2) {
            c.comps.push_back(box("Seat pan", {0.46, 0.04, 0.48}, {side * 0.31, 0.72, -0.26}, 3, seatMesh));
            c.comps.push_back(cyl("Seat frame leg", 0.016, 0.016, 0.16, {side * 0.31, 0.65, -0.26}, {-90, 0, 0}, 0.4, alu));
            c.comps.push_back(box("Seat back", {0.46, 0.52, 0.04}, {side * 0.31, 0.98, -0.52}, 3, seatMesh));
            c.comps.push_back(cyl("Seat outer rail", 0.016, 0.016, 0.56, {side * 0.54, 0.80, -0.28}, {}, 0.8, alu));
            c.comps.push_back(cyl("Seat back post", 0.016, 0.016, 0.68, {side * 0.54, 0.90, -0.52}, {-90, 0, 0}, 0.8, alu));
            c.comps.push_back(box("Seat belt", {0.48, 0.04, 0.05}, {side * 0.31, 0.77, -0.20}, 0.3, cream));
            // Double-wishbone upper & lower suspension arms + red-orange curved fiberglass fenders
            for (int e = -1; e <= 1; e += 2) {
                double zW = e * 1.15;
                c.comps.push_back(cyl("Upper wishbone", 0.018, 0.018, 0.42, {side * 0.72, 0.62, zW}, {0, 90, side * 6.0}, 1.2, alu));
                c.comps.push_back(cyl("Lower wishbone", 0.018, 0.018, 0.44, {side * 0.72, 0.44, zW}, {0, 90, side * -6.0}, 1.2, alu));
                // Curved 3-segment Apollo fiberglass dust fender over each wheel
                c.comps.push_back(box("Fender crown", {0.32, 0.025, 0.46}, {side * 0.92, 0.88, zW}, 0.8, fenderCol));
                Component fFwd = box("Fender front flare", {0.32, 0.025, 0.36}, {side * 0.92, 0.80, zW + 0.35}, 0.5, fenderCol);
                fFwd.rotDeg = {30, 0, 0};
                c.comps.push_back(fFwd);
                Component fAft = box("Fender rear flare", {0.32, 0.025, 0.36}, {side * 0.92, 0.80, zW - 0.35}, 0.5, fenderCol);
                fAft.rotDeg = {-30, 0, 0};
                c.comps.push_back(fAft);
                c.comps.push_back(box("Fender mount", {0.26, 0.03, 0.08}, {side * 0.74, 0.84, zW}, 0.3, alu));
            }
        }
        // Aft scientific equipment pallet (geology tools, sample bags, tool carrier)
        Component pal = box("Aft equipment pallet", {1.12, 0.38, 0.64}, {0, 0.80, -1.12}, 8, alu);
        pal.shape = Shape::Truss;
        c.comps.push_back(pal);
        c.comps.push_back(box("Sample return box", {0.38, 0.24, 0.30}, {0.24, 0.80, -1.14}, 4, silverFoil));
        c.comps.push_back(cyl("Lunar scoop handle", 0.014, 0.014, 0.88, {-0.32, 1.05, -1.18}, {-78, 0, 0}, 1, alu));
        // Iconic front-right umbrella-style gold wire-mesh High-Gain Parabolic Dish Antenna on mast
        c.comps.push_back(cyl("HGA mast", 0.018, 0.016, 0.96, {-0.44, 1.24, 1.12}, {-90, 0, 0}, 2, alu));
        c.comps.push_back(cyl("Mesh Dish HGA", 0.48, 0.48, 0.26, {-0.44, 1.78, 1.12}, {-62, 15, 0}, 4, goldFoil));
        // Front-left Low-Gain Antenna (omnidirectional mast) & GCTA Color TV Camera on pan-tilt post
        c.comps.push_back(cyl("Low-gain antenna", 0.014, 0.010, 0.82, {0.42, 1.26, 1.06}, {-90, 0, 0}, 1, alu));
        c.comps.push_back(cyl("TV camera mast", 0.018, 0.018, 0.44, {0.16, 1.08, 1.34}, {-90, 0, 0}, 1, alu));
        Component tv = box("GCTA TV camera", {0.16, 0.15, 0.30}, {0.16, 1.34, 1.38}, 5, silverFoil);
        tv.material = MAT_SILVER_MLI;
        c.comps.push_back(tv);
        c.comps.push_back(cyl("TV camera lens", 0.045, 0.042, 0.08, {0.16, 1.34, 1.56}, {}, 0.5, dark));
        // Electronics & four 81.8 cm wire-mesh chevron wheels
        Component cpu = part(Func::Command, "probe_s");
        cpu.name = "Drive control electronics";
        cpu.dims = {0.36, 0.14, 0.28};
        cpu.pos = {0, 0.74, 0.96};
        cpu.massOverride = 12;
        c.comps.push_back(cpu);
        Component w = part(Func::Wheel, "wheel_rover");
        w.rotDeg = {-90, 0, 0};
        for (int side = -1; side <= 1; side += 2)
            for (int e = -1; e <= 1; e += 2) {
                Component k = w;
                k.name = "Wheel";
                k.pos = {side * 0.92, 0.405 + 0.25, e * 1.15};
                c.comps.push_back(k);
            }
        out.push_back(c);
    }
    {
        // Mars Rover after NASA Perseverance / Curiosity: 3.0 m long, 2.7 m wide, 2.2 m mast height, ~920 kg.
        // Chamfered white thermal-painted Warm Electronics Box (WEB) with gold MLI belly & instrumentation top deck,
        // angled titanium rocker-bogie 6-wheel suspension with top differential bar, six 52 cm hard-anodized
        // aluminum sinusoidal-cleat wheels with 6 flexure spokes, white Remote Sensing Mast (RSM) with iconic
        // tilted camera head (SuperCam laser eye, stereo Mastcam-Z, Navcams, MEDA weather boom), flat-plate
        // white High-Gain Antenna + UHF helical antenna, rear inclined 8-fin white MMRTG with gold coolant pipes,
        // and folded 5-DOF front robotic arm with bulky multi-instrument coring drill turret.
        Craft c;
        c.name = "Mars Rover";
        const Rgba8 white{234, 232, 224, 255}, deck{194, 190, 180, 255}, ti{174, 178, 186, 255},
            goldFoil{228, 178, 52, 255}, lens{26, 30, 38, 255}, accent{120, 126, 134, 255};
        // Main chamfered Warm Electronics Box (WEB) + lower gold Kapton MLI belly shield + top instrument deck
        c.comps.push_back(loft("Rover WEB chassis", {1.62, 0.62, 2.15}, {0, 0.98, 0.02}, {}, 0.14, 0.14, 0.78, 0.04, 0.92, 0.88, 360, white));
        Component belly = box("Belly thermal MLI", {1.38, 0.08, 1.72}, {0, 0.65, 0.02}, 14, goldFoil);
        belly.material = MAT_GOLD_MLI;
        c.comps.push_back(belly);
        c.comps.push_back(box("Top deck", {1.78, 0.06, 2.22}, {0, 1.31, -0.04}, 42, deck));
        // Rear inclined 8-fin white MMRTG + twin gold heat-exchanger radiator pipes + aft shroud
        Component rtg = part(Func::RTG, "rtg");
        rtg.name = "MMRTG";
        rtg.dims = {0.26, 0.26, 1.12};
        rtg.pos = {0, 1.38, -1.42};
        rtg.rotDeg = {54, 0, 0};
        c.comps.push_back(rtg);
        c.comps.push_back(box("RTG aft radiator housing", {0.72, 0.34, 0.38}, {0, 1.16, -1.12}, 12, white));
        for (int side = -1; side <= 1; side += 2) {
            Component pipe = cyl("Coolant loop pipe", 0.024, 0.024, 0.68, {side * 0.44, 1.24, -1.16}, {50, 0, 0}, 1, goldFoil);
            pipe.material = MAT_GOLD_MLI;
            c.comps.push_back(pipe);
        }
        // Remote Sensing Mast (RSM): white neck column, pan-tilt gimbal, iconic tilted SuperCam / Mastcam-Z head
        c.comps.push_back(cyl("Mast base collar", 0.11, 0.09, 0.18, {-0.54, 1.40, 0.76}, {-90, 0, 0}, 3, ti));
        c.comps.push_back(cyl("Remote sensing mast", 0.068, 0.056, 0.86, {-0.54, 1.88, 0.76}, {-90, 0, 0}, 12, white));
        c.comps.push_back(box("Pan-tilt neck gimbal", {0.16, 0.14, 0.16}, {-0.54, 2.34, 0.78}, 3, ti));
        // Main white head housing + iconic large circular SuperCam laser eye + twin stereo Mastcam-Z + twin Navcams
        c.comps.push_back(box("Mast head (SuperCam)", {0.48, 0.24, 0.30}, {-0.54, 2.48, 0.82}, 10, white));
        c.comps.push_back(cyl("SuperCam laser aperture", 0.075, 0.072, 0.07, {-0.54, 2.50, 0.99}, {}, 1, lens));
        c.comps.push_back(cyl("SuperCam bezel", 0.086, 0.082, 0.025, {-0.54, 2.50, 0.97}, {}, 0.5, ti));
        for (int s = -1; s <= 1; s += 2) {
            c.comps.push_back(box("Mastcam-Z housing", {0.11, 0.09, 0.16}, {-0.54 + s * 0.16, 2.36, 0.90}, 1, white));
            c.comps.push_back(cyl("Mastcam-Z lens", 0.032, 0.030, 0.04, {-0.54 + s * 0.16, 2.36, 0.99}, {}, 0.3, lens));
            c.comps.push_back(cyl("Navcam stereo lens", 0.022, 0.022, 0.03, {-0.54 + s * 0.21, 2.48, 0.98}, {}, 0.2, lens));
        }
        // MEDA weather sensor boom protruding from mast midpoint
        c.comps.push_back(cyl("MEDA wind boom", 0.015, 0.012, 0.34, {-0.72, 1.98, 0.76}, {0, 90, 0}, 0.5, ti));
        // Flat-plate circular High-Gain Antenna (HGA) on 2-axis gimbal + UHF helical antenna
        c.comps.push_back(cyl("HGA gimbal arm", 0.032, 0.028, 0.28, {0.56, 1.44, -0.58}, {-72, 0, 0}, 2, ti));
        c.comps.push_back(cyl("High-gain antenna", 0.30, 0.29, 0.035, {0.56, 1.62, -0.60}, {-56, 18, 0}, 6, white));
        c.comps.push_back(cyl("UHF antenna", 0.028, 0.024, 0.44, {-0.58, 1.54, -0.78}, {-90, 0, 0}, 1.5, accent));
        // Folded 5-DOF Robotic Arm across the front + bulky Perseverance multi-instrument coring turret
        c.comps.push_back(cyl("Arm shoulder joint", 0.075, 0.075, 0.18, {-0.46, 0.96, 1.10}, {}, 4, ti));
        Component uArm = cyl("Upper robotic arm", 0.045, 0.042, 0.94, {-0.02, 0.94, 1.18}, {0, 84, 6}, 9, white);
        c.comps.push_back(uArm);
        c.comps.push_back(cyl("Arm elbow joint", 0.068, 0.068, 0.16, {0.46, 0.90, 1.24}, {-90, 0, 0}, 3, ti));
        Component lArm = cyl("Forearm boom", 0.040, 0.038, 0.80, {0.10, 0.82, 1.34}, {0, 105.2, 12.5}, 7, white);
        c.comps.push_back(lArm);
        // Heavy multi-tool coring turret (drill, SHERLOC/WATSON camera, bit carousel)
        c.comps.push_back(box("Arm turret core", {0.34, 0.32, 0.28}, {-0.26, 0.74, 1.44}, 14, ti));
        c.comps.push_back(cyl("Coring rock drill", 0.052, 0.036, 0.34, {-0.26, 0.56, 1.52}, {-90, 0, 0}, 3, accent));
        c.comps.push_back(cyl("SHERLOC spectrometer", 0.068, 0.062, 0.14, {-0.06, 0.76, 1.54}, {}, 2, goldFoil));
        // Iconic angled titanium Rocker-Bogie suspension + top differential linkage bar
        c.comps.push_back(cyl("Differential balance bar", 0.026, 0.026, 1.72, {0, 1.38, 0.04}, {0, 90, 0}, 4, ti));
        c.comps.push_back(cyl("Differential center pivot", 0.065, 0.065, 0.08, {0, 1.38, 0.04}, {-90, 0, 0}, 2, accent));
        for (int side = -1; side <= 1; side += 2) {
            // Differential axle hub on side of body
            c.comps.push_back(cyl("Differential pivot", 0.055, 0.055, 0.34, {side * 0.94, 0.96, 0.04}, {0, 90, 0}, 3, ti));
            // Angled front rocker tube: from pivot (0.04, 0.96) forward-and-down to front wheel steering pod (1.20, 0.76)
            Component fRock = cyl("Front rocker leg", 0.036, 0.034, 1.24, {side * 1.12, 0.87, 0.62}, {10, 0, 0}, 8, ti);
            c.comps.push_back(fRock);
            // Rear rocker link down to bogie pivot (-0.54, 0.74)
            Component rRock = cyl("Rear rocker link", 0.034, 0.034, 0.66, {side * 1.12, 0.85, -0.26}, {-22, 0, 0}, 5, ti);
            c.comps.push_back(rRock);
            c.comps.push_back(cyl("Bogie pivot hub", 0.052, 0.052, 0.12, {side * 1.12, 0.73, -0.56}, {0, 90, 0}, 2, accent));
            // Bogie A-frame legs to middle wheel (0.0) and rear wheel (-1.20)
            Component bMid = cyl("Bogie front leg", 0.030, 0.030, 0.66, {side * 1.14, 0.63, -0.28}, {20, 0, 0}, 4, ti);
            c.comps.push_back(bMid);
            Component bAft = cyl("Bogie rear leg", 0.030, 0.030, 0.72, {side * 1.14, 0.63, -0.88}, {-18, 0, 0}, 4, ti);
            c.comps.push_back(bAft);
        }
        // Compute element & battery inside WEB
        Component cpu = part(Func::Command, "probe_s");
        cpu.name = "Rover compute element";
        cpu.dims = {0.40, 0.15, 0.30};
        cpu.pos = {0, 0.95, 0.20};
        cpu.massOverride = 15;
        c.comps.push_back(cpu);
        Component bat = part(Func::Battery, "bat_s");
        bat.name = "Battery";
        bat.pos = {0.40, 0.95, -0.40};
        bat.massOverride = 26;
        c.comps.push_back(bat);
        // Six 52 cm hard-anodized sinusoidal-cleat wheels with flexure spokes
        Component w = part(Func::Wheel, "wheel_mars");
        w.rotDeg = {-90, 0, 0};
        const double zs[3] = {1.20, 0.0, -1.20};
        for (int side = -1; side <= 1; side += 2)
            for (double z : zs) {
                Component k = w;
                k.name = "Wheel";
                k.pos = {side * 1.18, 0.25 + 0.275, z};
                c.comps.push_back(k);
            }
        out.push_back(c);
    }
    // ---------------- commercial airliners (Boeing & Airbus): +Z forward, +Y up, start on runway
    {
        // Boeing 787-9 Dreamliner: 62.8 m long, 60.1 m span, 5.77 m wide composite fuselage with dedicated
        // 2048px PBR cabin-window & Dreamliner wave livery skin, iconic 4-pane panoramic cockpit windshield,
        // swept supercritical wings with raked wingtips & double-slotted flaps, twin 330 kN GEnx-class
        // high-bypass turbofans with chevron exhaust cowls, and retractable wide-body 4-wheel main bogie gear.
        Craft c;
        c.name = "Boeing 787-9 Dreamliner";
        const Rgba8 white{244, 246, 250, 255}, wingGrey{214, 218, 224, 255}, boeingBlue{16, 62, 146, 255},
            cowlWhite{238, 241, 246, 255}, navRed{224, 34, 34, 255}, navGrn{34, 212, 84, 255}, frame{28, 34, 44, 255};
        Component fus = loft("B787 Fuselage", {5.77, 5.97, 62.8}, {0, 0, 0}, {}, 0.14, 0.25, 0.13, 0.50, 0.68, 0.06, 74000, white);
        c.comps.push_back(fus);
        // Wing-to-body aerodynamic belly fairing & APU tail exhaust cone seated at exact tail upsweep centre
        c.comps.push_back(loft("Belly fairing", {6.20, 1.55, 19.5}, {0, -2.55, 1.0}, {}, 0.28, 0.34, 0.25, 0, 0.7, 0.45, 2200, wingGrey));
        {
            Vec3d te = loftTailEnd(fus);
            c.comps.push_back(cyl("APU exhaust", 0.24, 0.36, 1.1, {te.x, te.y, te.z - 0.25}, {}, 120, metal));
        }
        // Iconic 4-pane large Dreamliner cockpit windows seated cleanly on the curved nose loft
        {
            Vec3d p, n;
            const double ws[2][4] = {{17.0, 1.18, 0.76, 0.90}, {49.0, 1.04, 0.70, 0.84}};
            for (int s = -1; s <= 1; s += 2)
                for (auto& wv : ws) {
                    loftSurface(fus, 27.65, 90 + s * wv[0], p, n);
                    c.comps.push_back(windowAt("Cockpit windshield", p, n, wv[1], wv[2], wv[3], 0.07, frame, 25));
                }
        }
        // Dorsal VHF antennas & red anti-collision beacons
        c.comps.push_back(box("VHF antenna", {0.06, 0.48, 0.55}, {0, 3.16, 13.5}, 8, white));
        c.comps.push_back(box("Satcom radome", {1.25, 0.46, 3.4}, {0, 3.10, -4.5}, 85, white));
        c.comps.push_back(ell("Upper beacon", {0.14, 0.14, 0.18}, {0, 3.04, 4.5}, {}, 2, navRed));
        c.comps.push_back(ell("Lower beacon", {0.14, 0.14, 0.18}, {0, -3.32, 0.0}, {}, 2, navRed));
        // Swept supercritical main wings (377 m2), raked wingtips, flap track canoes, GEnx engines on pylons, tailplanes
        const std::vector<Component> body{fus};
        double mainGearTopY = -1.75;
        for (int side = -1; side <= 1; side += 2) {
            Component wg = seatRoot(panel(side > 0 ? "Left wing" : "Right wing", {26.6, 7.05, 0.78}, 0.24, 32,
                                          {side * 15.8, -0.55, -1.8}, {-94.2, 0, side * 6.0}, 16500, wingGrey),
                                    body, true);
            wg.flap = 35;
            c.comps.push_back(wg);
            if (side > 0) mainGearTopY = airfoilPoint(wg, 0.10, 0.78, -1.0).y + 0.20;
            // Graceful 787 raked wingtip joined seamlessly to the wingtip chord
            Component tip = attachWingtip(panel(side > 0 ? "Left raked wingtip" : "Right raked wingtip", {3.3, 1.75, 0.24}, 0.28, 54,
                                                {side * 29.8, 0.5, -10.0}, {-92.0, 0, side * 11.0}, 420, boeingBlue),
                                          wg, 0.12);
            tip.func = Func::Structure;
            c.comps.push_back(tip);
            {
                Vec3d np = airfoilPoint(tip, 0.96, 0.22, 0.0);
                c.comps.push_back(ell("Wingtip nav light", {0.12, 0.10, 0.28}, {np.x + side * 0.03, np.y, np.z}, {}, 2, side > 0 ? navRed : navGrn));
            }
            // Four under-wing flap track fairing canoes seated cleanly along the wing trailing-edge underside
            for (int fc = 0; fc < 4; fc++) {
                double u = 0.18 + fc * 0.15;
                Vec3d fp = airfoilPoint(wg, u, 0.86, -1.0);
                c.comps.push_back(loft("Flap track fairing", {0.34, 0.42, 3.2}, {fp.x, fp.y - 0.10, fp.z - 0.35}, {}, 0.28, 0.48, 0.18, 0, 0.5, 0.25, 45, wingGrey));
            }
            // Under-wing engine pylon + 330 kN GEnx-class high-bypass turbofan with chevron exhaust cowl
            c.comps.push_back(loft("Engine pylon", {0.68, 1.55, 6.8}, {side * 9.8, -1.55, 2.2}, {}, 0.24, 0.42, 0.2, 0, 0.4, 0.35, 950, wingGrey));
            Component eng = part(Func::Jet, "jet_tf330");
            eng.name = side > 0 ? "Left GEnx turbofan" : "Right GEnx turbofan";
            eng.pos = {side * 9.8, -2.55, 4.1};
            eng.color = cowlWhite;
            c.comps.push_back(eng);
            // Swept horizontal stabilizer
            c.comps.push_back(seatRoot(panel(side > 0 ? "Left tailplane" : "Right tailplane", {9.8, 3.75, 0.36}, 0.35, 34,
                                             {side * 5.6, 1.65, -26.8}, {-89.5, 0, side * 7.0}, 1850, wingGrey),
                                       body, true));
        }
        // Large swept Boeing-blue vertical stabilizer & rudder
        c.comps.push_back(seatRoot(panel("Vertical stabilizer and rudder", {10.4, 5.4, 0.48}, 0.34, 40, {0, 6.9, -25.4},
                                         {-90, 0, -90}, 2800, boeingBlue),
                                   body, true));
        // Flight deck avionics, battery & Jet-A fuel tanks balanced forward of wing aero centre (~40 t fuel -> ~168 t TOW)
        Component cock = part(Func::Command, "capsule3");
        cock.name = "Flight deck";
        cock.dims = {1.8, 1.6, 4.5};
        cock.pos = {0, 0.6, 25.0};
        cock.massOverride = 6800;
        c.comps.push_back(cock);
        Component bat = part(Func::Battery, "bat_l");
        bat.pos = {0, -0.8, 22.0};
        c.comps.push_back(bat);
        Component ctank = makeComponent(Func::Tank);
        ctank.name = "Center & wing fuel tank";
        ctank.prop = Prop::JetFuel;
        ctank.dims = {1.80, 1.80, 4.9}; // ~40 t Jet-A centered slightly ahead of wings
        ctank.pos = {0, -0.8, 2.2};
        ctank.massOverride = 3200;
        c.comps.push_back(ctank);
        // Retractable wide-body tricycle landing gear (twin nose tires, 4-wheel main bogies, tyres flush at y = -5.75 m)
        Component ng = part(Func::Wheel, "wheel_heavy");
        ng.rotDeg = {-90, 0, 0};
        ng.name = "Twin Nose gear";
        ng.dims = {0.16, 0.16, 2.50};
        ng.pos = {0, -3.925, 24.4};
        ng.massOverride = 950;
        c.comps.push_back(ng);
        for (int side = -1; side <= 1; side += 2) {
            Component mg = ng;
            mg.name = "Main Bogie gear";
            mg.dims = {0.20, 0.20, 2.80};
            mg.pos = {side * 4.9, -3.775, -1.7};
            seatGearTop(mg, mainGearTopY);
            mg.massOverride = 2800;
            c.comps.push_back(mg);
        }
        out.push_back(c);
    }
    {
        // Airbus A350-900: 66.8 m long, 64.75 m span, 5.96 m wide carbon-composite fuselage with dedicated
        // 2048px PBR cabin-window & Airbus navy/teal livery skin, signature 6-pane black "Zorro mask" cockpit
        // windshield, sweeping curved A350 winglets, twin 375 kN Trent XWB-class high-bypass turbofans,
        // and wide-body 4-wheel main bogie landing gear.
        Craft c;
        c.name = "Airbus A350-900";
        const Rgba8 white{245, 247, 250, 255}, wingGrey{216, 220, 226, 255}, airbusNavy{12, 34, 88, 255},
            teal{16, 138, 194, 255}, cowlWhite{238, 241, 246, 255}, navRed{224, 34, 34, 255}, navGrn{34, 212, 84, 255}, zorro{16, 18, 22, 255};
        Component fus = loft("A350 Fuselage", {5.96, 6.08, 66.8}, {0, 0, 0}, {}, 0.13, 0.26, 0.12, 0.48, 0.72, 0.06, 82000, white);
        c.comps.push_back(fus);
        c.comps.push_back(loft("Belly fairing", {6.40, 1.65, 21.0}, {0, -2.62, 1.2}, {}, 0.26, 0.34, 0.24, 0, 0.7, 0.45, 2500, wingGrey));
        {
            Vec3d te = loftTailEnd(fus);
            c.comps.push_back(cyl("APU exhaust", 0.26, 0.38, 1.2, {te.x, te.y, te.z - 0.28}, {}, 130, metal));
        }
        // Iconic 6-pane A350 "Zorro mask" curved cockpit windows
        {
            Vec3d p, n;
            const double ws[3][4] = {{11.5, 0.92, 0.66, 0.92}, {33.5, 0.90, 0.64, 0.88}, {55.5, 0.84, 0.58, 0.82}};
            for (int s = -1; s <= 1; s += 2)
                for (auto& wv : ws) {
                    loftSurface(fus, 29.95, 90 + s * wv[0], p, n);
                    c.comps.push_back(windowAt("Cockpit windshield", p, n, wv[1], wv[2], wv[3], 0.11, zorro, 25));
                }
        }
        c.comps.push_back(box("VHF antenna", {0.06, 0.50, 0.58}, {0, 3.24, 15.0}, 8, white));
        c.comps.push_back(box("Satcom radome", {1.30, 0.48, 3.6}, {0, 3.16, -5.0}, 90, white));
        c.comps.push_back(ell("Upper beacon", {0.14, 0.14, 0.18}, {0, 3.10, 5.0}, {}, 2, navRed));
        c.comps.push_back(ell("Lower beacon", {0.14, 0.14, 0.18}, {0, -3.40, 0.0}, {}, 2, navRed));
        const std::vector<Component> body{fus};
        double mainGearTopY = -1.85;
        for (int side = -1; side <= 1; side += 2) {
            Component wg = seatRoot(panel(side > 0 ? "Left wing" : "Right wing", {29.2, 8.00, 0.84}, 0.23, 32,
                                          {side * 17.2, -0.52, -2.0}, {-94.3, 0, side * 6.0}, 18800, wingGrey),
                                    body, true);
            wg.flap = 35;
            c.comps.push_back(wg);
            if (side > 0) mainGearTopY = airfoilPoint(wg, 0.10, 0.78, -1.0).y + 0.20;
            // Iconic two-segment gracefully upswept A350 curved sharklet winglet joined seamlessly to the wingtip
            Component wl1 = attachWingtip(panel("Winglet transition", {1.6, 2.50, 0.22}, 0.68, 46,
                                                {side * 31.8, 1.0, -10.5}, {-91.0, 0, side * 42.0}, 260, airbusNavy),
                                          wg, 0.12);
            wl1.func = Func::Structure;
            c.comps.push_back(wl1);
            Component wl2 = attachWingtip(panel("Curved sharklet", {2.6, 1.44, 0.16}, 0.42, 42,
                                                {side * 32.8, 2.8, -12.0}, {-90.0, 0, side * 76.0}, 280, teal),
                                          wl1, 0.10);
            wl2.func = Func::Structure;
            c.comps.push_back(wl2);
            {
                Vec3d np = airfoilPoint(wl1, 0.25, 0.12, 0.0);
                c.comps.push_back(ell("Wingtip nav light", {0.12, 0.10, 0.28}, {np.x + side * 0.03, np.y, np.z}, {}, 2, side > 0 ? navRed : navGrn));
            }
            for (int fc = 0; fc < 4; fc++) {
                double u = 0.18 + fc * 0.15;
                Vec3d fp = airfoilPoint(wg, u, 0.86, -1.0);
                c.comps.push_back(loft("Flap track fairing", {0.36, 0.44, 3.4}, {fp.x, fp.y - 0.11, fp.z - 0.38}, {}, 0.28, 0.48, 0.18, 0, 0.5, 0.25, 50, wingGrey));
            }
            c.comps.push_back(loft("Engine pylon", {0.72, 1.62, 7.2}, {side * 10.6, -1.58, 2.3}, {}, 0.24, 0.42, 0.2, 0, 0.4, 0.35, 1100, wingGrey));
            Component eng = part(Func::Jet, "jet_tf375");
            eng.name = side > 0 ? "Left Trent XWB turbofan" : "Right Trent XWB turbofan";
            eng.pos = {side * 10.6, -2.65, 4.3};
            eng.color = cowlWhite;
            c.comps.push_back(eng);
            c.comps.push_back(seatRoot(panel(side > 0 ? "Left tailplane" : "Right tailplane", {10.4, 3.95, 0.38}, 0.34, 34,
                                             {side * 6.0, 1.72, -28.6}, {-89.5, 0, side * 7.0}, 2050, wingGrey),
                                       body, true));
        }
        c.comps.push_back(seatRoot(panel("Vertical stabilizer and rudder", {11.2, 5.8, 0.52}, 0.35, 39, {0, 7.3, -27.2},
                                         {-90, 0, -90}, 3100, airbusNavy),
                                   body, true));
        Component cock = part(Func::Command, "capsule3");
        cock.name = "Flight deck";
        cock.dims = {1.9, 1.6, 4.8};
        cock.pos = {0, 0.6, 26.8};
        cock.massOverride = 7400;
        c.comps.push_back(cock);
        Component bat = part(Func::Battery, "bat_l");
        bat.pos = {0, -0.8, 23.5};
        c.comps.push_back(bat);
        Component ctank = makeComponent(Func::Tank);
        ctank.name = "Center & wing fuel tank";
        ctank.prop = Prop::JetFuel;
        ctank.dims = {1.92, 1.92, 5.1}; // ~47 t Jet-A -> ~190 t TOW
        ctank.pos = {0, -0.8, 2.4};
        ctank.massOverride = 3600;
        c.comps.push_back(ctank);
        // Retractable wide-body landing gear (tyres flush at y = -6.25 m)
        Component ng = part(Func::Wheel, "wheel_heavy");
        ng.rotDeg = {-90, 0, 0};
        ng.name = "Twin Nose gear";
        ng.dims = {0.17, 0.17, 2.90};
        ng.pos = {0, -4.225, 26.4};
        ng.massOverride = 1050;
        c.comps.push_back(ng);
        for (int side = -1; side <= 1; side += 2) {
            Component mg = ng;
            mg.name = "Main Bogie gear";
            mg.dims = {0.21, 0.21, 3.25};
            mg.pos = {side * 5.3, -4.05, -1.9};
            seatGearTop(mg, mainGearTopY);
            mg.massOverride = 3100;
            c.comps.push_back(mg);
        }
        out.push_back(c);
    }
    {
        // Airbus A320neo: 37.6 m long, 35.8 m span, 3.95 m narrow-body fuselage with dedicated 2048px PBR
        // cabin-window, overwing-exit & sky-blue twin-stripe livery skin, 6-pane Airbus cockpit windshield,
        // tall upturned Sharklets, twin 120 kN LEAP-1A class high-bypass turbofans, and twin-wheel tricycle gear.
        Craft c;
        c.name = "Airbus A320neo";
        const Rgba8 white{244, 246, 250, 255}, wingGrey{216, 220, 226, 255}, cobalt{18, 62, 148, 255},
            sky{40, 142, 224, 255}, cowlWhite{238, 241, 246, 255}, navRed{224, 34, 34, 255}, navGrn{34, 212, 84, 255}, frame{28, 34, 44, 255};
        Component fus = loft("A320 Fuselage", {3.95, 4.14, 37.6}, {0, 0, 0}, {}, 0.15, 0.25, 0.14, 0.48, 0.72, 0.08, 26500, white);
        c.comps.push_back(fus);
        c.comps.push_back(loft("Belly fairing", {4.30, 1.05, 11.8}, {0, -1.80, 0.5}, {}, 0.26, 0.34, 0.25, 0, 0.7, 0.45, 780, wingGrey));
        {
            Vec3d te = loftTailEnd(fus);
            c.comps.push_back(cyl("APU exhaust", 0.17, 0.26, 0.85, {te.x, te.y, te.z - 0.18}, {}, 55, metal));
        }
        // Classic 6-pane Airbus A320 cockpit windows
        {
            Vec3d p, n;
            const double ws[3][4] = {{13.0, 0.72, 0.56, 0.90}, {36.0, 0.68, 0.54, 0.86}, {58.0, 0.62, 0.48, 0.80}};
            for (int s = -1; s <= 1; s += 2)
                for (auto& wv : ws) {
                    loftSurface(fus, 16.35, 90 + s * wv[0], p, n);
                    c.comps.push_back(windowAt("Cockpit windshield", p, n, wv[1], wv[2], wv[3], 0.06, frame, 15));
                }
        }
        c.comps.push_back(box("VHF antenna", {0.05, 0.38, 0.44}, {0, 2.24, 7.8}, 4, white));
        c.comps.push_back(ell("Upper beacon", {0.10, 0.10, 0.14}, {0, 2.12, 2.2}, {}, 1, navRed));
        c.comps.push_back(ell("Lower beacon", {0.10, 0.10, 0.14}, {0, -2.30, 0.0}, {}, 1, navRed));
        const std::vector<Component> body{fus};
        double mainGearTopY = -1.10;
        for (int side = -1; side <= 1; side += 2) {
            Component wg = seatRoot(panel(side > 0 ? "Left wing" : "Right wing", {15.8, 4.15, 0.46}, 0.26, 25,
                                          {side * 9.5, -0.58, -0.9}, {-94.2, 0, side * 5.0}, 4900, wingGrey),
                                    body, true);
            wg.flap = 40;
            c.comps.push_back(wg);
            if (side > 0) mainGearTopY = airfoilPoint(wg, 0.15, 0.72, -1.0).y + 0.15;
            // Tall A320neo Sharklet wingtip device joined seamlessly to the wingtip chord
            Component sh = attachWingtip(panel(side > 0 ? "Left Sharklet" : "Right Sharklet", {2.35, 1.18, 0.12}, 0.38, 38,
                                               {side * 17.6, 0.8, -4.5}, {-90.0, 0, side * 74.0}, 120, sky),
                                         wg, 0.08);
            sh.func = Func::Structure;
            c.comps.push_back(sh);
            {
                Vec3d np = airfoilPoint(wg, 1.0, 0.18, 0.0);
                c.comps.push_back(ell("Wingtip nav light", {0.09, 0.08, 0.20}, {np.x + side * 0.02, np.y, np.z}, {}, 1, side > 0 ? navRed : navGrn));
            }
            for (int fc = 0; fc < 3; fc++) {
                double u = 0.20 + fc * 0.19;
                Vec3d fp = airfoilPoint(wg, u, 0.86, -1.0);
                c.comps.push_back(loft("Flap track fairing", {0.24, 0.30, 2.1}, {fp.x, fp.y - 0.07, fp.z - 0.22}, {}, 0.28, 0.48, 0.18, 0, 0.5, 0.25, 22, wingGrey));
            }
            c.comps.push_back(loft("Engine pylon", {0.48, 1.05, 4.6}, {side * 5.75, -1.10, 1.2}, {}, 0.24, 0.42, 0.2, 0, 0.4, 0.35, 340, wingGrey));
            Component eng = part(Func::Jet, "jet_tf120");
            eng.name = side > 0 ? "Left LEAP turbofan" : "Right LEAP turbofan";
            eng.pos = {side * 5.75, -1.78, 2.35};
            eng.color = cowlWhite;
            c.comps.push_back(eng);
            c.comps.push_back(seatRoot(panel(side > 0 ? "Left tailplane" : "Right tailplane", {6.2, 2.35, 0.24}, 0.36, 30,
                                             {side * 3.6, 1.10, -15.8}, {-89.5, 0, side * 6.0}, 580, wingGrey),
                                       body, true));
        }
        c.comps.push_back(seatRoot(panel("Vertical stabilizer and rudder", {6.0, 3.4, 0.32}, 0.34, 36, {0, 4.2, -15.0},
                                         {-90, 0, -90}, 860, cobalt),
                                   body, true));
        Component cock = part(Func::Command, "capsule3");
        cock.name = "Flight deck";
        cock.dims = {1.3, 1.2, 3.2};
        cock.pos = {0, 0.4, 14.5};
        cock.massOverride = 3200;
        c.comps.push_back(cock);
        Component bat = part(Func::Battery, "bat_l");
        bat.pos = {0, -0.5, 12.2};
        c.comps.push_back(bat);
        Component ctank = makeComponent(Func::Tank);
        ctank.name = "Center & wing fuel tank";
        ctank.prop = Prop::JetFuel;
        ctank.dims = {1.28, 1.28, 3.8}; // ~15.7 t Jet-A -> ~61 t TOW
        ctank.pos = {0, -0.5, 1.3};
        ctank.massOverride = 1200;
        c.comps.push_back(ctank);
        // Retractable twin-wheel tricycle landing gear (tyres flush at y = -3.90 m)
        Component ng = part(Func::Wheel, "wheel");
        ng.rotDeg = {-90, 0, 0};
        ng.name = "Twin Nose gear";
        ng.dims = {0.11, 0.11, 1.85};
        ng.pos = {0, -2.625, 13.8};
        ng.massOverride = 360;
        c.comps.push_back(ng);
        for (int side = -1; side <= 1; side += 2) {
            Component mg = ng;
            mg.name = "Twin Main gear";
            mg.dims = {0.12, 0.12, 2.15};
            mg.pos = {side * 3.8, -2.475, -1.0};
            seatGearTop(mg, mainGearTopY);
            mg.massOverride = 880;
            c.comps.push_back(mg);
        }
        out.push_back(c);
    }
    const int MAT_TPS = 7; // Ceramic TPS (craft.cpp MATERIALS)
    auto rcsQuad = [&](const char* id, Vec3d pos, Vec3d rot) {
        Component r = part(Func::RCS, id);
        r.pos = pos;
        r.rotDeg = rot;
        return r;
    };
    // ---------------- space station modules (ISS-style assembly in orbit): +Z along the module. Start them with
    // "Start: in orbit" next to the vessel you fly; dock port to port (Docking Port DP-1, slower than 0.5 m/s)
    auto port = [&](Vec3d pos, Vec3d rot) {
        Component p = part(Func::Docking, "dock_port");
        p.pos = pos;
        p.rotDeg = rot;
        return p;
    };
    auto avionics = [&](Craft& c, Vec3d pos, double torqueKind) {
        Component cpu = part(Func::Command, "probe_ring");
        cpu.name = "Flight computer";
        cpu.dims = {0.6, 0.6, 0.3};
        cpu.pos = pos;
        cpu.massOverride = 300;
        c.comps.push_back(cpu);
        Component cmg = part(Func::CMG, torqueKind > 0 ? "cmg_l" : "cmg_s");
        cmg.pos = pos + Vec3d{0, 0, -1.2};
        c.comps.push_back(cmg);
        Component bat = part(Func::Battery, "bat_l");
        bat.pos = pos + Vec3d{0.8, 0, -0.6};
        c.comps.push_back(bat);
    };
    auto rcsSet = [&](Craft& c, double r, double zf, double za, const char* id) {
        Component mono = makeComponent(Func::Tank);
        mono.name = "RCS propellant";
        mono.prop = Prop::Monoprop;
        mono.dims = {0.45, 0.45, 1.4};
        mono.pos = {0, 0.9, (zf + za) * 0.5};
        mono.massOverride = 120;
        c.comps.push_back(mono);
        // four quads around each end (a quad's nozzles point along its local +-Y and +-Z: turned by 90 degrees
        // around the hull they cover every direction of translation and rotation)
        for (double z : {zf, za})
            for (int k = 0; k < 4; k++) {
                Component q = part(Func::RCS, id);
                double ang = k * 90.0;
                q.pos = {(r + 0.1) * std::cos(ang * DEG), (r + 0.1) * std::sin(ang * DEG), z};
                q.rotDeg = {0, 0, ang};
                c.comps.push_back(q);
            }
    };
    const Rgba8 stw{232, 233, 230, 255}, stg{196, 198, 200, 255};
    {
        // core module after Zarya (FGB): 12.6 m x 4.1 m, ~19 t; ports fore, aft and nadir, two solar wings
        Craft c;
        c.name = "Station Core Module";
        c.comps.push_back(cyl("Pressurised hull", 2.05, 2.05, 9.0, {0, 0, 0}, {}, 9500, stw));
        c.comps.push_back(cyl("Forward compartment", 2.05, 1.2, 2.2, {0, 0, 5.6}, {}, 1200, stw));
        c.comps.push_back(cyl("Aft skirt", 1.95, 2.05, 0.6, {0, 0, -4.8}, {}, 400, stg));
        c.comps.push_back(port({0, 0, 6.95}, {}));                // forward, facing +Z
        c.comps.push_back(port({0, 0, -5.35}, {180, 0, 0}));     // aft, facing -Z
        c.comps.push_back(port({0, -2.3, 2.5}, {90, 0, 0}));     // nadir, facing -Y
        avionics(c, {0, 0.6, 1.5}, 1);
        Component hy = makeComponent(Func::Tank);
        hy.name = "Propellant (reboost)";
        hy.prop = Prop::Hypergolic;
        hy.dims = {0.8, 0.8, 3.0};
        hy.pos = {0, -0.7, -1.8};
        hy.massOverride = 500;
        c.comps.push_back(hy);
        rcsSet(c, 2.05, 3.5, -3.8, "rcs_440");
        for (int side = -1; side <= 1; side += 2) {
            Component s = part(Func::Solar, "solar_m");
            s.name = "Solar wing";
            s.dims = {10.7, 0.03, 3.3};
            s.pos = {side * (2.05 + 5.45), 0, -2.0};
            if (side < 0) s.rotDeg = {0, 180, 0}; // (mirrored: hinged at the hull on both sides)
            c.comps.push_back(s);
        }
        out.push_back(c);
    }
    {
        // node after Unity (Node 1): 5.5 m x 4.6 m, ~11.6 t, six ports (both ends and four around the middle)
        Craft c;
        c.name = "Station Node Module";
        c.comps.push_back(cyl("Node hull", 2.28, 2.28, 4.6, {0, 0, 0}, {}, 7200, stw));
        c.comps.push_back(port({0, 0, 2.55}, {}));
        c.comps.push_back(port({0, 0, -2.55}, {180, 0, 0}));
        c.comps.push_back(port({2.53, 0, 0}, {0, 90, 0}));       // +X
        c.comps.push_back(port({-2.53, 0, 0}, {0, -90, 0}));     // -X
        c.comps.push_back(port({0, 2.53, 0}, {-90, 0, 0}));      // +Y
        c.comps.push_back(port({0, -2.53, 0}, {90, 0, 0}));      // -Y
        avionics(c, {0, 0.8, 0.8}, 0);
        rcsSet(c, 2.28, 1.6, -1.6, "rcs_440");
        out.push_back(c);
    }
    {
        // laboratory after Destiny: 8.5 m x 4.3 m, ~14.5 t; its berthing port forward, a second one aft
        Craft c;
        c.name = "Station Laboratory Module";
        c.comps.push_back(cyl("Laboratory hull", 2.15, 2.15, 7.4, {0, 0, 0}, {}, 9800, stw));
        c.comps.push_back(cyl("Forward cone", 2.15, 1.3, 0.8, {0, 0, 4.1}, {}, 500, stw));
        c.comps.push_back(cyl("Aft cone", 1.3, 2.15, 0.8, {0, 0, -4.1}, {}, 500, stw));
        c.comps.push_back(port({0, 0, 4.75}, {}));
        c.comps.push_back(port({0, 0, -4.75}, {180, 0, 0}));
        {
            Component w = makeComponent(Func::Window);
            w.name = "Window (optical port)";
            w.dims = {0.51, 0.51, 0.02}; // (Destiny's 51 cm science window)
            w.pos = {0, -2.15, -1.0};
            w.rotDeg = {90, 0, 0};       // facing -Y (the Earth)
            w.rim = 0.08;
            w.color = Rgba8{150, 154, 160, 255};
            w.massOverride = 60;
            c.comps.push_back(w);
        }
        avionics(c, {0, 0.8, 1.5}, 0);
        rcsSet(c, 2.15, 3.0, -3.0, "rcs_440");
        out.push_back(c);
    }
    {
        // truss with solar arrays and radiators (after the ISS integrated truss): a 32 m beam, four 30 x 11 m
        // arrays, radiators; the port in its middle faces -Y (docks onto a node's +Y port)
        Craft c;
        c.name = "Station Truss and Solar Arrays";
        Component tr = box("Truss", {32.0, 1.6, 1.6}, {0, 0, 0}, 9000, stg);
        tr.shape = Shape::Truss;
        c.comps.push_back(tr);
        c.comps.push_back(port({0, -1.05, 0}, {90, 0, 0}));
        avionics(c, {0, 0.2, 0}, 0);
        for (int side = -1; side <= 1; side += 2) {
            for (int k = -1; k <= 1; k += 2) {
                Component s = part(Func::Solar, "solar_l");
                s.name = "Solar array";
                s.dims = {11.0, 0.03, 30.0};
                s.pos = {side * 13.0, 0, k * 15.8}; // (the blanket box on the truss)
                c.comps.push_back(s);
            }
            c.comps.push_back(box("Radiator", {0.1, 6.0, 12.0}, {side * 6.0, -3.8, 0}, 600, stw));
        }
        for (int side = -1; side <= 1; side += 2)
            for (int e = -1; e <= 1; e += 2) {
                Component q = part(Func::RCS, "rcs_440");
                q.pos = {side * 15.5, 0.9, e * 0.6};
                c.comps.push_back(q);
            }
        Component mono = makeComponent(Func::Tank);
        mono.name = "RCS propellant";
        mono.prop = Prop::Monoprop;
        mono.dims = {0.45, 0.45, 1.4};
        mono.pos = {2.0, 0, 0};
        mono.rotDeg = {0, 90, 0};
        mono.massOverride = 120;
        c.comps.push_back(mono);
        out.push_back(c);
    }
    {
        // crew ferry after Crew Dragon: a 4 m capsule, the docking port in its nose, the trunk with solar cells;
        // RCS and an orbital engine for the rendezvous
        Craft c;
        c.name = "Crew Ferry";
        Component cap = part(Func::Command, "capsule3");
        cap.name = "Crew capsule";
        cap.pos = {0, 0, 0};
        c.comps.push_back(cap);
        c.comps.push_back(port({0, 0, cap.dims.z / 2 + 0.25}, {})); // (the port's 0.5 m collar on the capsule's top)
        Component hs = makeComponent(Func::HeatShield);
        hs.dims = {1.95, 1.95, 0.3};
        hs.pos = {0, 0, -cap.dims.z / 2 - 0.15};
        c.comps.push_back(hs);
        Component hy = makeComponent(Func::Tank);
        hy.name = "Propellant";
        hy.prop = Prop::Hypergolic;
        hy.dims = {1.2, 1.2, 1.6};
        hy.pos = {0, 0, -cap.dims.z / 2 - 1.2};
        hy.massOverride = 250;
        c.comps.push_back(hy);
        c.comps.push_back(cyl("Trunk", 1.85, 1.85, 2.8, {0, 0, -cap.dims.z / 2 - 1.7}, {}, 800, stw)); // (right under the heat shield)
        Component eng = part(Func::Engine, "eng_ho27");
        eng.pos = {0, 0, -cap.dims.z / 2 - 3.6};
        c.comps.push_back(eng);
        Component mono = makeComponent(Func::Tank);
        mono.name = "RCS propellant";
        mono.prop = Prop::Monoprop;
        mono.dims = {0.4, 0.4, 1.0};
        mono.pos = {0.9, 0, -cap.dims.z / 2 - 1.2};
        mono.massOverride = 60;
        c.comps.push_back(mono);
        for (int k = 0; k < 4; k++)
            for (double z : {cap.dims.z * 0.1, -cap.dims.z / 2 - 2.8}) {
                Component q = part(Func::RCS, "rcs_440");
                double ang = k * 90.0;
                // on the capsule's cone (its radius at that height), or on the trunk
                double rr = z > 0 ? cap.dims.x + (cap.dims.y - cap.dims.x) * (z + cap.dims.z / 2) / cap.dims.z : 1.85;
                rr += 0.06;
                q.pos = {rr * std::cos(ang * DEG), rr * std::sin(ang * DEG), z};
                q.rotDeg = {0, 0, ang};
                c.comps.push_back(q);
            }
        Component sol = part(Func::Solar, "solar_s");
        sol.name = "Trunk solar cells";
        // lengthwise along the trunk (lying close to its curved skin), between the RCS quads at 0 and 90 degrees
        sol.pos = {1.865 * std::cos(45 * DEG), 1.865 * std::sin(45 * DEG), -cap.dims.z / 2 - 1.7};
        sol.rotDeg = {0, 90, -45};
        c.comps.push_back(sol);
        out.push_back(c);
    }
    {
        // Space Shuttle type stack (STS): the winged orbiter (37 m, 23.8 m span, 3 x RS-25 class HM-2279
        // main engines, 2 x OMS, about 100 t at landing) on the side of the external tank (46.9 x 8.4 m,
        // 735 t of LOX / LH2 that feeds the orbiter's main engines) with two solid boosters (45 m, 500 t of
        // propellant, 12.5 MN at lift-off each). Stages: boosters (0), external tank (1), orbiter (2).
        // Stack frame: +Z up (the orbiter's nose), +Y the orbiter's top; it rides on the -Y side of nothing:
        // the tank is below its belly. Start: launch pad. The orbiter glides back to a runway
        Craft c;
        c.name = "Albatross Space Shuttle";
        const Rgba8 white{236, 236, 232, 255}, black{34, 34, 36, 255}, foam{196, 108, 50, 255};
        auto stg = [](Component k, int s) { k.stage = s; return k; };
        // --- external tank (stage 1): hydrolox tank, ogive nose, the attachment struts to the orbiter
        Component et = makeComponent(Func::Tank);
        et.name = "External tank";
        et.shape = Shape::Cylinder;
        et.prop = Prop::Hydrolox;
        et.dims = {4.2, 4.2, 37.0};
        et.pos = {0, 0, 18.5};
        et.massOverride = 23500;
        et.color = foam;
        et.stage = 1;
        c.comps.push_back(et);
        c.comps.push_back(stg(cyl("External tank nose (LOX tank top)", 4.2, 0.35, 9.4, {0, 0, 41.7}, {}, 3000, foam), 1));
        c.comps.push_back(stg(box("Forward bipod", {1.2, 1.0, 0.5}, {0, 4.7, 33.0}, 150, metal), 1));
        c.comps.push_back(stg(box("Aft attach struts", {4.0, 1.0, 0.6}, {0, 4.7, 8.0}, 400, metal), 1));
        // --- solid rocket boosters (stage 0) beside the tank: 45 m with the nose cap, the aft skirt on the pad
        for (int side = -1; side <= 1; side += 2) {
            Component srb = part(Func::Engine, "srb_3");
            srb.name = "Solid rocket booster";
            srb.pos = {side * 6.45, 0, 21.0};
            srb.stage = 0;
            c.comps.push_back(srb);
            // the attachments to the external tank (they go with the boosters): the forward attach at the tank's
            // intertank and the aft attach struts at its lower ring
            double rS = std::max(srb.dims.x, srb.dims.y), gap = 6.45 - rS - 4.2;
            for (double z : {33.0, 6.0}) {
                Component at = box(z > 20 ? "Booster forward attach" : "Booster aft attach struts", {gap + 0.3, z > 20 ? 0.5 : 0.9, z > 20 ? 0.6 : 0.35},
                                   {side * (4.2 + gap / 2), 0, z}, 60, metal);
                at.stage = 0;
                c.comps.push_back(at);
            }
        }
        // --- the orbiter (stage 2)
        const double y0 = 7.9; // its axis: 4.2 m tank radius + 0.9 m struts + 2.8 m half height
        auto orb = [&](Component k) { k.stage = 2; k.material = (k.func == Func::Structure || k.func == Func::Wing) ? MAT_TPS : k.material; return k; };
        // (the payload bay's doors and liner, the drag chute and the windows come out of the fuselage's 40 t)
        Component fus = loft("Orbiter fuselage", {5.2, 5.6, 33.0}, {0, y0, 22.6}, {}, 0.2, 0.02, 0.95, 0, 0.85, 0.7, 40000 - 1200 - 260 - 3 - 200, white);
        c.comps.push_back(orb(fus));
        c.comps.push_back(orb(box("Belly tiles (HRSI)", {4.9, 0.1, 26.5}, {0, y0 - 2.78, 20.5}, 900, black)));
        {
            // eleven windows (as the orbiter's): six windshield panes, two overhead, two aft into the payload bay, one
            // in the side hatch; black frames (the HRSI tiles around them)
            const Rgba8 frame{18, 18, 20, 255};
            Vec3d p, n;
            const double ws[3][4] = {{10.5, 0.92, 0.64, 0.86}, {31.0, 0.88, 0.62, 0.82}, {50.5, 0.78, 0.56, 0.8}}; // angle, width, height, taper
            for (int s = -1; s <= 1; s += 2)
                for (auto& wv : ws) {
                    loftSurface(fus, 12.35, 90 + s * wv[0], p, n);
                    c.comps.push_back(orb(windowAt("Windshield", p, n, wv[1], wv[2], wv[3], 0.09, frame, 7)));
                }
            for (int s = -1; s <= 1; s += 2) {
                loftSurface(fus, 10.3, 90 + s * 9.0, p, n);
                c.comps.push_back(orb(windowAt("Overhead window", p, n, 0.46, 0.44, 1.0, 0.07, frame, 7)));
            }
            loftSurface(fus, 8.9, -8.0, p, n);
            c.comps.push_back(orb(windowAt("Side hatch window", p, n, 0.26, 0.26, 1.0, 0.05, frame, 7)));
        }
        // payload bay: 4.6 m wide, 4 m deep, between the crew module and the OMS pods (the doors open in orbit)
        Component bay = makeComponent(Func::CargoBay);
        bay.name = "Payload bay";
        bay.dims = {4.6, 4.0, 15.7};
        bay.pos = {0, y0 + 0.15, 21.75};
        bay.massOverride = 1200;
        c.comps.push_back(orb(bay));
        for (int s = -1; s <= 1; s += 2) {
            Vec3d n{0, 0, -1};
            c.comps.push_back(orb(windowAt("Aft flight deck window", {s * 0.45, y0 + 1.55, 21.75 + 7.85 - 0.04}, n, 0.42, 0.3, 1.0, 0.05,
                                           Rgba8{18, 18, 20, 255}, 7)));
        }
        {
            // the payload (3 t at the old cargo's centre of mass): a relay satellite with its apogee motor, folded
            // solar wings and an antenna; released in orbit from the open bay
            auto cg = [](Component k) { k.stage = 2; k.cargo = 1; return k; };
            const double py = y0 + 0.6;
            Component bus = part(Func::Command, "probe_s");
            bus.name = "Relay satellite";
            bus.shape = Shape::Box;
            bus.dims = {2.0, 2.0, 2.2};
            bus.pos = {0, py, 23.9};
            bus.massOverride = 1500;
            bus.color = Rgba8{214, 170, 70, 255};
            c.comps.push_back(cg(bus));
            Component dish = makeComponent(Func::Structure);
            dish.name = "Antenna";
            dish.shape = Shape::Cylinder;
            dish.dims = {0.9, 0.05, 0.35};
            dish.pos = {0, py, 25.2};
            dish.massOverride = 40;
            dish.color = Rgba8{236, 236, 232, 255};
            c.comps.push_back(cg(dish));
            Component tk = makeComponent(Func::Tank);
            tk.name = "Apogee motor propellant";
            tk.prop = Prop::Hypergolic;
            tk.dims = {0.6, 0.6, 1.4};
            tk.pos = {0, py, 22.1};
            tk.fill = 0.65;
            tk.massOverride = 120;
            tk.color = Rgba8{200, 200, 196, 255};
            c.comps.push_back(cg(tk));
            Component am = part(Func::Engine, "eng_ho27");
            am.name = "Apogee motor";
            am.pos = {0, py, 20.3};
            c.comps.push_back(cg(am));
            for (int s = -1; s <= 1; s += 2) {
                Component sp = part(Func::Solar, "solar_s");
                sp.name = "Solar wing";
                sp.pos = {s * (1.0 + sp.dims.x / 2), py, 23.9};
                if (s < 0) sp.rotDeg = {0, 180, 0}; // (mirrored: hinged at the bus on both sides)
                c.comps.push_back(cg(sp));
            }
            // its cradle on the bay floor (airborne support equipment: stays in the orbiter)
            const double floorY = y0 + 0.15 - 2.0;
            Component cr1 = box("Payload cradle", {2.2, (py - 1.0) - floorY, 0.5}, {0, (floorY + py - 1.0) / 2, 23.9}, 120, metal);
            Component cr2 = box("Payload cradle", {1.4, (py - 0.6) - floorY, 0.4}, {0, (floorY + py - 0.6) / 2, 22.1}, 80, metal);
            cr1.stage = cr2.stage = 2;
            c.comps.push_back(cr1);
            c.comps.push_back(cr2);
        }
        {
            // drag chute in its compartment at the base of the fin, facing aft (deployed on the runway: P)
            Component dc = part(Func::Parachute, "chute_drag");
            dc.name = "Drag chute";
            dc.pos = {0, y0 + 3.0, 6.4};
            dc.rotDeg = {180, 0, 0};
            c.comps.push_back(orb(dc));
        }
        for (int side = -1; side <= 1; side += 2) {
            // double delta: the fixed glove (strake, 78 degrees) and the main wing (45 degrees) with its elevons
            // (both seated in the fuselage's lower sides: the main wing extended inward, its tip at the real span;
            // the 78-degree glove moved in whole, so that it still starts behind the crew cabin)
            const std::vector<Component> body{fus};
            c.comps.push_back(orb(seatRoot(panel(side < 0 ? "Left wing" : "Right wing", {9.4, 11.0, 0.7}, 0.22, 45, {side * (2.55 + 4.7), y0 - 2.1, 17.6},
                                                 {-91, 0, side * 3.5}, 5200, white), body, true)));
            Component glove = panel("Wing glove", {2.2, 12.0, 0.9}, 0.25, 78, {side * (2.55 + 1.1), y0 - 2.1, 25.8}, {-91, 0, side * 3.5}, 600, white);
            glove.func = Func::Structure; // (its lift is part of the wing's)
            c.comps.push_back(orb(seatRoot(glove, body, false)));
            // OMS pods with their hypergolic tanks and engines
            c.comps.push_back(orb(loft("OMS pod", {2.0, 1.7, 8.0}, {side * 1.75, y0 + 2.45, 9.8}, {}, 0.35, 0.08, 0.6, 0, 0.6, 0.3, 1300, white)));
            Component ot = makeComponent(Func::Tank);
            ot.name = "OMS propellant";
            ot.prop = Prop::Hypergolic;
            ot.dims = {0.62, 0.62, 3.9};
            ot.pos = {side * 1.75, y0 + 2.45, 10.0};
            ot.massOverride = 300;
            ot.color = white;
            c.comps.push_back(orb(ot));
            Component oms = part(Func::Engine, "eng_ho27");
            oms.name = "OMS engine";
            oms.pos = {side * 1.75, y0 + 2.45, 5.0};
            c.comps.push_back(orb(oms));
        }
        c.comps.push_back(orb(panel("Vertical stabilizer and rudder", {7.6, 6.4, 0.7}, 0.42, 45, {0, y0 + 2.8 + 3.8, 9.6}, {-90, 0, -90}, 1500, white)));
        // body flap: a moving surface under the engines that trims the pitch at the high angle of attack of the
        // entry (the belly's lift acts ahead of the centre of mass there) and shields the main engines from below
        for (int side = -1; side <= 1; side += 2)
            c.comps.push_back(orb(panel(side < 0 ? "Body flap (left)" : "Body flap (right)", {3.0, 3.6, 0.45}, 1.0, 0, {side * 1.5, y0 - 2.35, 4.55},
                                        {-90, 0, 0}, 250, black)));
        // three main engines fed from the external tank, canted toward the stack's centre of mass (lit with
        // the boosters: they fire from group 0)
        const Vec3d ssme[3] = {{0, y0 + 1.25, 4.4}, {-1.35, y0 - 1.05, 4.4}, {1.35, y0 - 1.05, 4.4}};
        for (const Vec3d& p : ssme) {
            Component e = part(Func::Engine, "eng_hm2279");
            e.name = "Main engine";
            e.pos = p;
            e.rotDeg = {15.5, 0, 0};
            e.fireFrom = 0;
            c.comps.push_back(orb(e));
        }
        Component cab = part(Func::Command, "capsule3");
        cab.name = "Crew module (flight deck)";
        cab.dims = {1.3, 1.3, 2.6}; // (inside the fuselage's forward section, behind the windows)
        cab.pos = {0, y0 + 0.4, 31.0};
        cab.massOverride = 7000;
        c.comps.push_back(orb(cab));
        Component bat = part(Func::Battery, "bat_l");
        bat.name = "Fuel cells";
        bat.pos = {0, y0 - 1.0, 30.0};
        c.comps.push_back(orb(bat));
        Component mono = makeComponent(Func::Tank);
        mono.name = "RCS propellant";
        mono.prop = Prop::Monoprop;
        mono.dims = {0.7, 0.7, 2.2}; // (3.4 t, as the orbiter's RCS propellant)
        // in the nose ahead of the crew module (the forward RCS module's place): the centre of mass forward
        // enough for the elevons and the body flap to trim the 40-degree entry with room to spare
        mono.pos = {0, y0 + 1.0, 33.5};
        mono.massOverride = 300;
        c.comps.push_back(orb(mono));
        for (int side = -1; side <= 1; side += 2) {
            // forward RCS module in the nose (on its skin), aft RCS in the OMS pods
            {
                Vec3d p, n;
                loftSurface(fus, 36.5 - fus.pos.z, side > 0 ? 28.0 : 152.0, p, n);
                c.comps.push_back(orb(rcsQuad("rcs_3870", p, {})));
            }
            c.comps.push_back(orb(rcsQuad("rcs_3870", {side * 2.75, y0 + 2.45, 7.0}, {})));
        }
        // tricycle landing gear (stowed for the launch)
        Component g = part(Func::Wheel, "wheel");
        g.rotDeg = {-90, 0, 0};
        g.dims.z = 2.3;
        g.name = "Nose gear";
        g.pos = {0, y0 - 2.6 - g.dims.z / 2, 33.0};
        g.massOverride = 400;
        c.comps.push_back(orb(g));
        for (int side = -1; side <= 1; side += 2) {
            Component m = g;
            m.name = "Main gear";
            m.dims.z = 2.6;
            m.pos = {side * 3.45, y0 - 2.4 - m.dims.z / 2, 13.8};
            m.massOverride = 1300;
            c.comps.push_back(orb(m));
        }
        out.push_back(c);
    }
    {
        // single-stage-to-orbit spaceplane after Skylon (Reaction Engines): 83 m, 26.8 m span, 6.3 m fuselage,
        // 325 t at take-off, two precooled combined-cycle engines in wing-tip nacelles (air-breathing on LH2
        // to Mach 5.4 / ~28 km, then rocket mode on LOX / LH2), canards, a ceramic skin. Takes off from the
        // runway ("Start: runway"), flies to orbit on one stage and glides back
        Craft c;
        c.name = "Skylark SSTO Spaceplane";
        const Rgba8 skin{62, 58, 54, 255}, nac{78, 74, 70, 255};
        auto sk = [&](Component k) { if (k.func == Func::Structure || k.func == Func::Wing) k.material = MAT_TPS; return k; };
        c.comps.push_back(sk(loft("Fuselage", {6.3, 6.3, 83.0}, {0, 0, 0}, {}, 0.24, 0.22, 0.3, 0.55, 0.25, 0.05, 7500, skin)));
        // propellant: LOX / LH2 for the rocket mode fore and aft of the centre of mass (2 x 113 t), the air-breathing
        // LH2 in the middle (30 t: Mach 5.4 takes ~25 t; the balance stays put as they drain)
        auto tank = [&](const char* name, Prop p, double L, double z, double mass) {
            Component t = makeComponent(Func::Tank);
            t.name = name;
            t.prop = p;
            t.dims = {3.0, 3.0, L};
            t.pos = {0, 0, z};
            t.massOverride = mass;
            t.color = propColor(p);
            return t;
        };
        c.comps.push_back(tank("Forward LOX / LH2 tank", Prop::Hydrolox, 11.0, 15.9, 6000));
        c.comps.push_back(tank("Aft LOX / LH2 tank", Prop::Hydrolox, 11.0, -16.5, 6000));
        c.comps.push_back(tank("Air-breathing LH2 tank", Prop::LH2, 15.0, -0.3, 3500));
        for (int side = -1; side <= 1; side += 2) {
            const std::vector<Component> body{c.comps[0]}; // (the fuselage)
            c.comps.push_back(sk(seatRoot(panel(side < 0 ? "Left wing" : "Right wing", {9.9, 16.0, 0.6}, 0.35, 35, {side * (3.15 + 4.95), -0.6, -2.4},
                                                {-91, 0, 0}, 3000, skin), body, true)));
            c.comps.push_back(sk(seatRoot(panel(side < 0 ? "Left canard" : "Right canard", {4.0, 3.2, 0.3}, 0.5, 30, {side * (2.45 + 2.0), 0.6, 30.5},
                                                {-90, 0, 0}, 500, skin), body, true)));
            Component e = part(Func::Jet, "jet_pce2000");
            e.name = "Combined-cycle engine";
            e.pos = {side * 13.2, -0.6, -3.6};
            e.massOverride = 8000;
            e.color = nac;
            c.comps.push_back(e);
        }
        c.comps.push_back(sk(seatRoot(panel("Fin and rudder", {7.0, 6.5, 0.5}, 0.4, 40, {0, 2.3 + 3.5, -35.0}, {-90, 0, -90}, 1200, skin),
                                      {c.comps[0]}, true)));
        Component cpu = part(Func::Command, "probe_ring");
        cpu.name = "Flight computer";
        cpu.dims = {0.8, 0.8, 0.4};
        cpu.pos = {0, 0.5, 34.0};
        cpu.massOverride = 500;
        c.comps.push_back(cpu);
        Component cmg = part(Func::CMG, "cmg_l");
        cmg.pos = {0, -1.0, 24.0};
        c.comps.push_back(cmg);
        Component bat = part(Func::Battery, "bat_l");
        bat.pos = {0, 1.0, 24.0};
        c.comps.push_back(bat);
        Component mono = makeComponent(Func::Tank);
        mono.name = "RCS propellant";
        mono.prop = Prop::Monoprop;
        mono.dims = {0.55, 0.55, 2.0};
        mono.pos = {0, 1.2, 28.0};
        mono.massOverride = 120;
        c.comps.push_back(mono);
        for (int side = -1; side <= 1; side += 2) {
            for (double z : {30.0, -30.0}) {
                Vec3d p, n;
                loftSurface(c.comps[0], z, side > 0 ? 15.0 : 165.0, p, n);
                c.comps.push_back(rcsQuad("rcs_440", p, {}));
            }
        }
        Component g = part(Func::Wheel, "wheel");
        g.rotDeg = {-90, 0, 0};
        g.dims.z = 3.4;
        g.name = "Nose gear";
        // (the struts reach up into the hull; the wheels stand where they did)
        {
            Vec3d p, n;
            loftSurface(c.comps[0], 28.0, 270.0, p, n);
            double bottom = -2.95 - 3.4, top = p.y + 0.06;
            g.dims.z = top - bottom;
            g.pos = {0, (top + bottom) / 2, 28.0};
        }
        g.massOverride = 900;
        c.comps.push_back(g);
        for (int side = -1; side <= 1; side += 2) {
            Component m = g;
            m.name = "Main gear";
            Vec3d p, n;
            double x = 2.4;
            loftSurface(c.comps[0], -4.2, side > 0 ? 270.0 + 40.0 : 270.0 - 40.0, p, n);
            x = std::fabs(p.x);
            double bottom = -2.95 - 3.6, top = p.y + 0.06;
            m.dims.z = top - bottom;
            m.pos = {side * x, (top + bottom) / 2, -4.2};
            m.massOverride = 1800;
            c.comps.push_back(m);
        }
        out.push_back(c);
    }
    {
        // a truss segment to extend a station: 12 m of lattice with a docking port at each end and the means to
        // fly to the station on its own (flight computer, battery, RCS around both ends)
        Craft c;
        c.name = "Station Truss Segment";
        Component tr = makeComponent(Func::Structure);
        tr.name = "Truss";
        tr.shape = Shape::Truss;
        tr.dims = {1.6, 1.6, 12.0};
        tr.wall = 0.004;
        tr.material = 0;
        tr.hollow = false;
        tr.color = Rgba8{196, 200, 206, 255};
        c.comps.push_back(tr);
        c.comps.push_back(port({0, 0, 6.25}, {}));
        c.comps.push_back(port({0, 0, -6.25}, {180, 0, 0}));
        avionics(c, {0, 0, 2.0}, 0);
        rcsSet(c, 0.8, 5.2, -5.2, "rcs_440");
        out.push_back(c);
    }
    return out;
}

