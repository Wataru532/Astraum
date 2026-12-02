"""Synthesises an original 4096x2048 equirectangular true-colour surface map of Saturn
(assets/maps/saturn_color.jpg) scientifically modelled on public-domain NASA/JPL-Caltech/SSI
Cassini natural-colour observations.

All pixel data is generated procedurally from scratch (zero copied pixels from third-party
maps), ensuring complete copyright clarity while faithfully reproducing Cassini-observed
features: soft pastel butterscotch/cream zonal bands, bright equatorial zone, subtle
ammonia-cloud eddies and ribbon waves, north polar standing-wave hexagon (~78 deg N) with
polar vortex eye, and south polar cyclone.

Layout matches Astraum's equirectangular convention:
  column 0 = longitude 180 W, east to the right, row 0 = 90 N, row H-1 = 90 S.

Usage:  python tools/make_saturn_map.py [out-path]
"""
import math
import sys
import numpy as np
from PIL import Image, ImageFilter

W, H = 4096, 2048


def smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / np.maximum(edge1 - edge0, 1e-9), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def tileable_fbm(lon, lat_rad, octaves, seed=42, z_stretch=1.0, lon_stretch=1.0):
    """Smooth periodic fBm on the sphere (zero longitude seam, zero polar pinching)."""
    rng = np.random.default_rng(seed)
    cos_lat = np.cos(lat_rad)
    sin_lat = np.sin(lat_rad)
    # 3D unit sphere coordinates (continuous everywhere on the sphere, including poles)
    x = cos_lat * np.cos(lon)
    y = cos_lat * np.sin(lon)
    z = sin_lat
    out = np.zeros_like(lon, dtype=np.float32)
    amp = 1.0
    norm = 0.0
    for o in range(octaves):
        # Mix spherical 3D waves for polar continuity with anisotropic zonal waves
        freq = (2.0 ** o)
        # 4 random wave directions per octave
        acc = np.zeros_like(lon, dtype=np.float32)
        for _ in range(4):
            vx = rng.normal() * lon_stretch
            vy = rng.normal() * lon_stretch
            vz = rng.normal() * z_stretch
            ph = rng.uniform(0.0, 2.0 * math.pi)
            arg = (vx * x + vy * y + vz * z) * (2.2 * freq) + ph
            acc += np.sin(arg, dtype=np.float32)
        out += (acc * 0.25) * amp
        norm += amp
        amp *= 0.54
    return out / max(norm, 1e-6)


def zonal_waves(lon, lat_deg, seed=101):
    """Anisotropic east-west sheared atmospheric filaments, periodic in longitude."""
    rng = np.random.default_rng(seed)
    cos_lat = np.cos(np.deg2rad(lat_deg)).astype(np.float32)
    # Fade out pure cylindrical harmonics near poles to avoid pinching
    eq_mask = smoothstep(0.08, 0.35, cos_lat)
    out = np.zeros_like(lon, dtype=np.float32)
    # Multiple zonal wavenumber + latitude frequency modes
    modes = [
        (1, 0.16, 0.22), (2, 0.24, 0.20), (3, 0.35, 0.16), (5, 0.52, 0.12),
        (8, 0.78, 0.09), (13, 1.15, 0.07), (21, 1.65, 0.05), (34, 2.30, 0.035),
    ]
    for k, lf, w in modes:
        ph1 = rng.uniform(0, 2 * math.pi)
        ph2 = rng.uniform(0, 2 * math.pi)
        ph3 = rng.uniform(0, 2 * math.pi)
        # Sheared wave packet
        band_env = np.sin(lat_deg * lf + ph2).astype(np.float32)
        wave = np.cos(k * lon + ph1 + 1.8 * np.sin(lat_deg * (lf * 0.65) + ph3)).astype(np.float32)
        out += w * band_env * wave
    return out * eq_mask


def saturn_base_profile(lat_deg):
    """Authentic Cassini true-colour latitudinal colour profile (90 N down to 90 S).
    Control points: (lat_deg, R, G, B) in 0..1 sRGB, derived from Cassini ISS natural-colour
    observations (warm creamy-gold equator, muted butterscotch/ochre belts, cooler dusty
    olive/teal north polar collar, warm amber-slate south pole).
    """
    stops = [
        (-90.0, 0.44, 0.40, 0.35),  # South polar hurricane eye
        (-86.0, 0.54, 0.49, 0.41),  # South polar inner collar
        (-80.0, 0.64, 0.58, 0.47),  # South polar outer band
        (-72.0, 0.72, 0.65, 0.52),  # High southern temperate belt
        (-65.0, 0.78, 0.71, 0.57),  # Southern temperate zone
        (-58.0, 0.71, 0.63, 0.49),  # Dark southern belt
        (-52.0, 0.80, 0.72, 0.57),  # Bright southern mid-zone
        (-45.0, 0.74, 0.66, 0.51),  # Southern temperate belt
        (-38.0, 0.83, 0.76, 0.60),  # Southern sub-tropical zone
        (-31.0, 0.76, 0.67, 0.51),  # Southern tropical dark belt
        (-24.0, 0.85, 0.78, 0.62),  # Warm butterscotch zone
        (-17.0, 0.80, 0.71, 0.55),  # South Equatorial Belt (SEB)
        (-12.0, 0.88, 0.82, 0.66),  # SEB inner edge
        ( -6.0, 0.92, 0.87, 0.73),  # Bright Equatorial Zone (south)
        (  0.0, 0.90, 0.85, 0.70),  # Subtle equatorial divider
        (  6.5, 0.93, 0.88, 0.74),  # Bright Equatorial Zone (north)
        ( 13.5, 0.86, 0.79, 0.64),  # North Equatorial Belt (NEB) edge
        ( 19.0, 0.79, 0.71, 0.56),  # NEB muted ochre
        ( 25.0, 0.85, 0.78, 0.63),  # Northern tropical zone
        ( 32.0, 0.77, 0.70, 0.56),  # Northern temperate belt (2010 storm latitude)
        ( 39.0, 0.83, 0.77, 0.63),  # Northern mid-zone
        ( 46.5, 0.74, 0.69, 0.57),  # North polar ribbon latitude
        ( 54.0, 0.78, 0.73, 0.61),  # High northern zone
        ( 62.0, 0.71, 0.68, 0.57),  # Sub-polar muted tan-olive
        ( 69.5, 0.64, 0.64, 0.56),  # Cooler sub-hexagonal collar
        ( 75.5, 0.57, 0.60, 0.56),  # Outer edge of polar hexagon
        ( 78.5, 0.52, 0.56, 0.54),  # Hexagon jet stream boundary
        ( 83.0, 0.62, 0.59, 0.49),  # Golden-ochre summer smog inside hexagon
        ( 87.2, 0.46, 0.52, 0.54),  # Inner blue-teal polar collar
        ( 90.0, 0.35, 0.42, 0.48),  # North polar vortex eye
    ]
    lats = np.array([s[0] for s in stops], dtype=np.float32)
    cols = np.array([[s[1], s[2], s[3]] for s in stops], dtype=np.float32)
    rgb = np.empty(lat_deg.shape + (3,), dtype=np.float32)
    for c in range(3):
        rgb[..., c] = np.interp(lat_deg, lats, cols[:, c])
    return rgb


def generate_saturn(out_path):
    # Coordinate grids (row 0 = +90 N, col 0 = -180 W)
    u = (np.arange(W, dtype=np.float32) + 0.5) / W
    v = (np.arange(H, dtype=np.float32) + 0.5) / H
    lon_1d = (u - 0.5) * (2.0 * math.pi)
    lat_rad_1d = (0.5 - v) * math.pi
    lat_deg_1d = np.rad2deg(lat_rad_1d)

    lon = np.broadcast_to(lon_1d[None, :], (H, W))
    lat_rad = np.broadcast_to(lat_rad_1d[:, None], (H, W))
    lat_deg = np.broadcast_to(lat_deg_1d[:, None], (H, W))

    # 1. Domain warp of latitude to create organic fluid waves & jet undulations
    #    Keep warp gentle so Saturn stays silky and banded (not chaotic like Jupiter)
    warp_macro = tileable_fbm(lon, lat_rad, octaves=4, seed=11, z_stretch=2.4, lon_stretch=0.9)
    warp_mid = zonal_waves(lon, lat_deg, seed=29)
    # Stronger wave amplitude in the famous 46.5 N ribbon jet and tropical shear zones
    ribbon_boost = np.exp(-((lat_deg - 46.5) / 3.8) ** 2).astype(np.float32)
    eq_shear = np.exp(-((np.abs(lat_deg) - 18.0) / 10.0) ** 2).astype(np.float32)
    # Dampen latitude warp near poles so polar features stay crisp
    polar_damp = smoothstep(87.0, 72.0, np.abs(lat_deg))

    lat_warp = (
        0.75 * warp_macro
        + (0.55 + 0.95 * eq_shear) * warp_mid
        + 1.35 * ribbon_boost * np.sin(8.0 * lon + 1.4 * warp_macro).astype(np.float32)
    ) * polar_damp

    # 2. North Polar Hexagon standing wave (centred at ~77.8 N, 6 straight sides)
    #    In polar coordinates, a smoothed hexagon has cos(6*lon) + small cos(12*lon) harmonic
    hex_phase = 0.42
    hex_wave = (
        1.85 * np.cos(6.0 * (lon - hex_phase))
        + 0.24 * np.cos(12.0 * (lon - hex_phase))
        + 0.06 * np.cos(18.0 * (lon - hex_phase))
    ).astype(np.float32)
    # Effective hexagonal latitude inside 66..88 N
    hex_zone = smoothstep(66.0, 74.5, lat_deg) * smoothstep(89.2, 84.5, lat_deg)
    eff_lat = lat_deg + lat_warp - hex_wave * hex_zone

    # Base latitudinal Cassini palette
    rgb = saturn_base_profile(eff_lat)

    # 3. Fine concentric banding (hundreds of subtle zonal micro-jets seen in high-res Cassini)
    fine_bands = (
        0.018 * np.sin(eff_lat * 1.45)
        + 0.012 * np.sin(eff_lat * 3.10 + 0.8)
        + 0.008 * np.sin(eff_lat * 6.40 + 2.1)
        + 0.005 * np.cos(eff_lat * 11.8 + 0.4)
    ).astype(np.float32)
    # Extra crisp nested hexagonal rings along the 77.5 N jet wall
    hex_dist = np.abs((lat_deg - (77.6 + hex_wave)))
    hex_rings = np.exp(-(hex_dist / 1.9) ** 2) * (
        0.045 * np.cos(hex_dist * 4.8) - 0.030 * np.exp(-(hex_dist / 0.55) ** 2)
    )
    # Polar vortex concentric swirl rings (north & south)
    n_eye = smoothstep(82.0, 89.5, lat_deg)
    s_eye = smoothstep(-82.0, -89.5, lat_deg)
    polar_swirl = (
        n_eye * 0.032 * np.sin((90.0 - lat_deg) * 5.2 + 2.0 * lon + 1.6 * warp_macro)
        + s_eye * 0.028 * np.sin((90.0 + lat_deg) * 4.8 - 2.0 * lon + 1.4 * warp_macro)
    ).astype(np.float32)

    band_mod = (fine_bands + hex_rings + polar_swirl)[..., None]
    rgb = rgb + band_mod * np.array([1.0, 0.96, 0.86], dtype=np.float32)

    # 4. Subtle wispy ammonia-cloud turbulence & atmospheric shear filaments
    turb1 = tileable_fbm(lon, lat_rad, octaves=5, seed=73, z_stretch=5.5, lon_stretch=1.1)
    turb2 = zonal_waves(lon, eff_lat, seed=137)
    wisp = (0.022 * turb1 + 0.018 * turb2).astype(np.float32)
    rgb += wisp[..., None] * np.array([1.0, 0.97, 0.88], dtype=np.float32)

    # 5. Subtle authentic Saturnian convective storms & oval vortices (low-contrast, hazy)
    #    Inspired by Cassini's 2010 Great White Spot remnant & Storm Alley (~35 S)
    rng = np.random.default_rng(2017)
    storms = [
        # (lat_deg, lon_deg, rx_deg, ry_deg, brightness, tail_deg, warm_tint)
        ( 33.2, -42.0, 9.5, 2.6,  0.075, 48.0, (1.02, 1.00, 0.96)),  # Northern storm remnant
        (-35.5, 118.0, 6.2, 2.0,  0.055, 24.0, (1.00, 0.96, 0.88)),  # "Storm Alley" convective oval
        (-34.8,  84.0, 4.5, 1.5, -0.042, 14.0, (0.95, 0.86, 0.72)),  # Dark anticyclonic eddy
        ( 18.5, 152.0, 7.0, 1.8,  0.042, 30.0, (1.02, 0.98, 0.90)),  # NEB plume
        (-21.0, -115.0, 5.5, 1.6, 0.038, 20.0, (1.01, 0.97, 0.89)),  # Southern tropical oval
    ]
    # Plus 14 tiny faint anticyclonic ovals scattered across mid-latitudes
    for _ in range(14):
        slat = float(rng.uniform(-58.0, 58.0))
        if abs(slat) < 9.0:
            slat += 12.0 if slat >= 0 else -12.0
        slon = float(rng.uniform(-180.0, 180.0))
        rx = float(rng.uniform(2.2, 5.0))
        ry = float(rng.uniform(0.7, 1.4))
        br = float(rng.uniform(-0.032, 0.036))
        storms.append((slat, slon, rx, ry, br, rx * 2.5, (1.0, 0.96, 0.88)))

    lon_deg = np.rad2deg(lon)
    for slat, slon, rx, ry, br, tail, tint in storms:
        dlon = ((lon_deg - slon + 180.0) % 360.0) - 180.0
        dlat = eff_lat - slat
        # Core oval
        d2 = (dlon / rx) ** 2 + (dlat / ry) ** 2
        oval = np.exp(-d2 * 1.6).astype(np.float32)
        # Sheared trailing cloud tail (eastward/westward wind shear)
        tmask = np.clip(dlon / max(tail, 1.0), 0.0, 1.0)
        shear_lat = dlat - 0.35 * ry * np.sin(tmask * math.pi)
        tail_val = (
            (dlon > 0) * np.exp(-dlon / max(tail * 0.45, 1.0))
            * np.exp(-((shear_lat / (ry * 0.85)) ** 2) * 1.8)
            * (0.65 + 0.35 * turb1)
        ).astype(np.float32)
        feat = (oval + 0.48 * tail_val) * br
        rgb += feat[..., None] * np.array(tint, dtype=np.float32)

    # 6. Soft photochemical aerosol haze veil (gives Saturn its iconic pastel softness)
    #    Lightly pulls extreme saturation toward pale warm cream without erasing the bands
    lum = rgb.mean(axis=2, keepdims=True)
    rgb = lum + (rgb - lum) * 0.88
    # Subtle atmospheric high-latitude darkening (realistic polar aerosol absorption)
    polar_tint = smoothstep(55.0, 88.0, np.abs(lat_deg))[..., None]
    rgb = rgb * (1.0 - 0.07 * polar_tint)

    # Clamp and convert to 8-bit RGB, slight gentle Gaussian soften for natural optical haze
    img_arr = np.clip(np.round(rgb * 255.0), 0, 255).astype(np.uint8)
    im = Image.fromarray(img_arr, "RGB")
    im = im.filter(ImageFilter.GaussianBlur(radius=0.6))
    im.save(out_path, quality=92, optimize=True)
    print(f"Wrote {out_path}: {W}x{H}, mean={img_arr.mean():.1f}, "
          f"min={img_arr.min()}, max={img_arr.max()}")


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "assets/maps/saturn_color.jpg"
    generate_saturn(out)
