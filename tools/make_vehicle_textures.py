"""Generates dedicated 2048x2048 PBR texture sets (Albedo / Normal / ORM) for Astraum's
airliners, planetary rovers, rotorcraft, and aircraft:
  - airliner_b787_{albedo,normal,orm}.jpg   (Boeing 787-9 Dreamliner fuselage 1:1 UV skin)
  - airliner_a350_{albedo,normal,orm}.jpg   (Airbus A350-900 fuselage 1:1 UV skin)
  - airliner_a320_{albedo,normal,orm}.jpg   (Airbus A320neo fuselage 1:1 UV skin)
  - aircraft_wing_{albedo,normal,orm}.jpg   (Airliner/aircraft wing aluminum panels, rivets, spoilers)
  - rover_mesh_wheel_{albedo,normal,orm}.jpg (Apollo LRV woven wire-mesh + titanium chevron tread)
  - mars_rover_wheel_{albedo,normal,orm}.jpg (Perseverance/Curiosity anodized aluminum sinusoidal grouser wheel)
  - rover_tech_{albedo,normal,orm}.jpg       (Mars Rover & Dragonfly spacecraft thermal panels & fasteners)
  - jet_trainer_{albedo,normal,orm}.jpg      (Aircraft glossy enamel with flush rivets & service hatches)

Usage:  python tools/make_vehicle_textures.py [assets/craft]
"""
import math
import os
import sys
import numpy as np
from PIL import Image, ImageFilter

S = 2048


def periodic_noise_2d(h, w, freqs_y, freqs_x, seed):
    rng = np.random.default_rng(seed)
    x = np.linspace(0, 2 * math.pi, w, endpoint=False, dtype=np.float32)
    y = np.linspace(0, 2 * math.pi, h, endpoint=False, dtype=np.float32)
    out = np.zeros((h, w), dtype=np.float32)
    total = 0.0
    for i, (fy, fx) in enumerate(zip(freqs_y, freqs_x)):
        amp = 1.0 / (i + 1)
        px, py = rng.uniform(0, 2 * math.pi), rng.uniform(0, 2 * math.pi)
        px2, py2 = rng.uniform(0, 2 * math.pi), rng.uniform(0, 2 * math.pi)
        wave = (
            np.outer(np.sin(fy * y + py), np.cos(fx * x + px))
            + np.outer(np.cos(fy * y + py2), np.sin(fx * x + px2))
        ) * 0.5
        out += wave.astype(np.float32) * amp
        total += amp
    return out / max(total, 1e-6)


def height_to_normal(height, strength=2.0, wrap_y=True):
    gx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
    if wrap_y:
        gy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5 * strength
    else:
        gy = np.zeros_like(height)
        gy[1:-1, :] = (height[2:, :] - height[:-2, :]) * 0.5 * strength
        gy[0, :] = (height[1, :] - height[0, :]) * strength
        gy[-1, :] = (height[-1, :] - height[-2, :]) * strength
    nx = -gx
    ny = -gy
    nz = np.ones_like(height)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-12)
    nrm = np.dstack([nx * inv * 0.5 + 0.5, ny * inv * 0.5 + 0.5, nz * inv * 0.5 + 0.5])
    return np.clip(np.round(nrm * 255.0), 0, 255).astype(np.uint8)


def save_pbr_set(out_dir, prefix, albedo, height, ao, rough, metal, norm_strength=2.0, wrap_y=True):
    alb_u8 = np.clip(np.round(albedo * 255.0), 0, 255).astype(np.uint8)
    h_im = Image.fromarray(np.clip(height * 255.0, 0, 255).astype(np.uint8), "L")
    h_smooth = np.asarray(h_im.filter(ImageFilter.GaussianBlur(radius=0.7)), np.float32) / 255.0
    nrm_u8 = height_to_normal(h_smooth, strength=norm_strength, wrap_y=wrap_y)
    orm = np.dstack([
        np.clip(ao, 0.0, 1.0),
        np.clip(rough, 0.0, 1.0),
        np.clip(metal, 0.0, 1.0),
    ])
    orm_u8 = np.clip(np.round(orm * 255.0), 0, 255).astype(np.uint8)
    Image.fromarray(alb_u8, "RGB").save(os.path.join(out_dir, f"{prefix}_albedo.jpg"), quality=92, optimize=True)
    Image.fromarray(nrm_u8, "RGB").save(os.path.join(out_dir, f"{prefix}_normal.jpg"), quality=92, optimize=True)
    Image.fromarray(orm_u8, "RGB").save(os.path.join(out_dir, f"{prefix}_orm.jpg"), quality=92, optimize=True)
    print(f"Wrote {prefix} PBR set (2048x2048)")


def smoothstep(edge0, edge1, x):
    diff = edge1 - edge0
    denom = np.where(np.abs(diff) < 1e-7, 1e-7, diff)
    t = np.clip((x - edge0) / denom, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def make_airliner_fuselage(out_dir, prefix, variant):
    """Generates a 1:1 UV fuselage skin for Shape::Loft:
      u in [0..1]: theta = 2*pi*u -> u=0 left (+X), u=0.25 top (+Y), u=0.5 right (-X), u=0.75 bottom (-Y)
      v in [0..1]: 0 = tail end (-Z), 1 = nose tip (+Z)
    """
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]
    th = 2.0 * math.pi * u
    ny = np.sin(th)   # +1 top, -1 bottom, 0 midline
    nx = np.cos(th)   # +1 left, -1 right
    abs_nx = np.abs(nx)
    # Angular height around each side in radians (-pi/2 bottom .. +pi/2 top)
    elev = np.arcsin(np.clip(ny, -1.0, 1.0))

    noise = periodic_noise_2d(S, S, [3, 7, 15, 31], [3, 6, 12, 24], seed=300 + variant * 17)
    fine_n = periodic_noise_2d(S, S, [12, 24, 48], [12, 24, 48], seed=400 + variant * 19)

    # Base glossy white fuselage paint
    white = np.array([0.95, 0.96, 0.97], dtype=np.float32)
    belly_col = np.array([0.74, 0.77, 0.81], dtype=np.float32)
    albedo = np.broadcast_to(white, (S, S, 3)).copy()
    height = np.full((S, S), 0.55, dtype=np.float32)
    ao = np.full((S, S), 0.98, dtype=np.float32)
    rough = np.full((S, S), 0.24, dtype=np.float32)
    metal = np.full((S, S), 0.08, dtype=np.float32)

    # ---- Livery paint schemes ----
    if variant == 0:
        # Boeing 787-9 Dreamliner: Boeing house-inspired deep cobalt + flowing cyan wave + metallic belly
        blue_deep = np.array([0.05, 0.20, 0.52], dtype=np.float32)
        blue_mid = np.array([0.09, 0.42, 0.78], dtype=np.float32)
        blue_cyan = np.array([0.24, 0.68, 0.90], dtype=np.float32)
        silver_line = np.array([0.78, 0.82, 0.87], dtype=np.float32)
        # Belly fairing grey below ny = -0.32
        belly_m = smoothstep(-0.26, -0.36, ny) * smoothstep(0.10, 0.18, v) * (1.0 - smoothstep(0.86, 0.93, v))
        albedo = albedo * (1.0 - belly_m[..., None]) + belly_col * belly_m[..., None]
        metal = metal * (1.0 - belly_m) + 0.34 * belly_m
        rough = rough * (1.0 - belly_m) + 0.30 * belly_m
        # Flowing Dreamliner wave ribbon curving up toward the tail
        wave_y = -0.20 + 0.56 * np.power(np.clip((0.58 - v) / 0.50, 0.0, 1.0), 1.55) - 0.04 * np.sin((v - 0.5) * 9.0)
        # Deep blue tail sweep
        tail_blue = smoothstep(wave_y + 0.06, wave_y - 0.02, ny) * (1.0 - smoothstep(0.46, 0.52, v)) * smoothstep(0.02, 0.06, v)
        # Mid blue forward sweep along lower cabin
        ribbon = np.exp(-((ny - (wave_y + 0.05)) / 0.075) ** 2) * smoothstep(0.05, 0.14, v) * (1.0 - smoothstep(0.86, 0.94, v))
        ribbon_hi = np.exp(-((ny - (wave_y + 0.13)) / 0.028) ** 2) * smoothstep(0.08, 0.22, v) * (1.0 - smoothstep(0.84, 0.92, v))
        # Cheatline under windows
        cheat = np.exp(-((ny - (-0.06)) / 0.020) ** 2) * smoothstep(0.12, 0.22, v) * (1.0 - smoothstep(0.87, 0.94, v))
        albedo = albedo * (1.0 - tail_blue[..., None]) + blue_deep * tail_blue[..., None]
        albedo = albedo * (1.0 - 0.92 * ribbon[..., None]) + blue_mid * (0.92 * ribbon[..., None])
        albedo = albedo * (1.0 - 0.85 * ribbon_hi[..., None]) + blue_cyan * (0.85 * ribbon_hi[..., None])
        albedo = albedo * (1.0 - 0.70 * cheat[..., None]) + silver_line * (0.70 * cheat[..., None])
        # Nose radome subtle off-white seam at v = 0.945
        radome_seam = np.exp(-((v - 0.948) / 0.0014) ** 2)
        height -= 0.10 * radome_seam
        ao *= (1.0 - 0.18 * radome_seam)
    elif variant == 1:
        # Airbus A350-900: clean pearl white, deep Airbus navy & turquoise tail/rear sweep, belly grey, subtle Zorro nose mask area
        navy = np.array([0.04, 0.13, 0.34], dtype=np.float32)
        teal = np.array([0.06, 0.54, 0.76], dtype=np.float32)
        ice_blue = np.array([0.42, 0.76, 0.92], dtype=np.float32)
        belly_m = smoothstep(-0.30, -0.40, ny) * smoothstep(0.12, 0.20, v) * (1.0 - smoothstep(0.87, 0.94, v))
        albedo = albedo * (1.0 - belly_m[..., None]) + np.array([0.82, 0.85, 0.89], dtype=np.float32) * belly_m[..., None]
        # Crisp diagonal rear swoosh
        diag_v = 0.26 + 0.11 * ny
        rear_navy = (1.0 - smoothstep(diag_v - 0.004, diag_v + 0.004, v)) * smoothstep(0.01, 0.03, v)
        stripe1 = np.exp(-((v - (diag_v + 0.022)) / 0.011) ** 2)
        stripe2 = np.exp(-((v - (diag_v + 0.046)) / 0.007) ** 2)
        # Sleek lower cheatline
        cheat = np.exp(-((ny - (-0.09)) / 0.016) ** 2) * smoothstep(0.24, 0.30, v) * (1.0 - smoothstep(0.88, 0.94, v))
        albedo = albedo * (1.0 - rear_navy[..., None]) + navy * rear_navy[..., None]
        albedo = albedo * (1.0 - 0.95 * stripe1[..., None]) + teal * (0.95 * stripe1[..., None])
        albedo = albedo * (1.0 - 0.85 * stripe2[..., None]) + ice_blue * (0.85 * stripe2[..., None])
        albedo = albedo * (1.0 - 0.85 * cheat[..., None]) + teal * (0.85 * cheat[..., None])
        # A350 iconic black Zorro cockpit mask wrap on the upper-forward nose
        mask_v = smoothstep(0.895, 0.903, v) * (1.0 - smoothstep(0.952, 0.960, v))
        mask_y = smoothstep(0.08, 0.15, ny) * (1.0 - smoothstep(0.68, 0.76, ny))
        zorro = mask_v * mask_y
        albedo = albedo * (1.0 - 0.96 * zorro[..., None]) + np.array([0.05, 0.06, 0.08], dtype=np.float32) * (0.96 * zorro[..., None])
        rough = rough * (1.0 - zorro) + 0.16 * zorro
        radome_seam = np.exp(-((v - 0.962) / 0.0014) ** 2)
        height -= 0.10 * radome_seam
        ao *= (1.0 - 0.18 * radome_seam)
    else:
        # Airbus A320neo: classic modern twin-stripe sky-blue & cobalt livery + metallic lower hull
        cobalt = np.array([0.07, 0.24, 0.58], dtype=np.float32)
        sky = np.array([0.16, 0.56, 0.88], dtype=np.float32)
        red_accent = np.array([0.80, 0.14, 0.18], dtype=np.float32)
        belly_m = smoothstep(-0.24, -0.32, ny) * smoothstep(0.10, 0.16, v) * (1.0 - smoothstep(0.87, 0.93, v))
        albedo = albedo * (1.0 - belly_m[..., None]) + np.array([0.78, 0.81, 0.85], dtype=np.float32) * belly_m[..., None]
        metal = metal * (1.0 - belly_m) + 0.36 * belly_m
        # Crisp twin cheatlines just below windows
        s_top = np.exp(-((ny - (-0.07)) / 0.014) ** 2) * smoothstep(0.06, 0.14, v) * (1.0 - smoothstep(0.88, 0.94, v))
        s_mid = np.exp(-((ny - (-0.12)) / 0.022) ** 2) * smoothstep(0.05, 0.12, v) * (1.0 - smoothstep(0.88, 0.94, v))
        s_red = np.exp(-((ny - (-0.04)) / 0.007) ** 2) * smoothstep(0.08, 0.16, v) * (1.0 - smoothstep(0.88, 0.94, v))
        # Tailcone blue accent
        tail_m = (1.0 - smoothstep(0.16, 0.18, v)) * smoothstep(0.01, 0.03, v)
        albedo = albedo * (1.0 - tail_m[..., None]) + cobalt * tail_m[..., None]
        albedo = albedo * (1.0 - 0.92 * s_mid[..., None]) + cobalt * (0.92 * s_mid[..., None])
        albedo = albedo * (1.0 - 0.90 * s_top[..., None]) + sky * (0.90 * s_top[..., None])
        albedo = albedo * (1.0 - 0.85 * s_red[..., None]) + red_accent * (0.85 * s_red[..., None])
        radome_seam = np.exp(-((v - 0.944) / 0.0014) ** 2)
        height -= 0.10 * radome_seam
        ao *= (1.0 - 0.18 * radome_seam)

    # ---- Subtle aircraft fuselage skin panel lines & frames ----
    n_frames = 44 if variant < 2 else 30
    frame_d = np.abs(((v * n_frames) % 1.0) - 0.5)
    frame_line = np.exp(-((frame_d / 0.022) ** 2)) * smoothstep(0.05, 0.12, v) * (1.0 - smoothstep(0.92, 0.96, v))
    long_d = np.abs(((u * 12.0) % 1.0) - 0.5)
    long_line = np.exp(-((long_d / 0.015) ** 2)) * smoothstep(0.05, 0.12, v) * (1.0 - smoothstep(0.92, 0.96, v))
    seams = np.maximum(frame_line, long_line)
    height -= 0.06 * seams
    ao *= (1.0 - 0.10 * seams)
    albedo *= (1.0 - 0.05 * seams[..., None])

    # ---- Passenger cabin windows (both sides, realistic elliptical/rounded-rect frames) ----
    if variant == 0:   # 787-9: tall iconic Dreamliner windows, 4 doors
        v_start, v_end, step_v = 0.215, 0.845, 0.0112
        win_y, win_hy, win_hv = 0.135, 0.055, 0.0029
        door_vs = [0.205, 0.430, 0.655, 0.865]
        overwing_vs = []
    elif variant == 1: # A350-900: sleek modern windows, 4 doors
        v_start, v_end, step_v = 0.210, 0.855, 0.0106
        win_y, win_hy, win_hv = 0.125, 0.045, 0.0028
        door_vs = [0.198, 0.425, 0.655, 0.872]
        overwing_vs = []
    else:              # A320neo: narrowbody windows, 2 main doors + 2 overwing exits
        v_start, v_end, step_v = 0.215, 0.835, 0.0165
        win_y, win_hy, win_hv = 0.145, 0.058, 0.0044
        door_vs = [0.195, 0.862]
        overwing_vs = [0.495, 0.535]

    side_mask = smoothstep(0.75, 0.90, abs_nx)
    win_mask = np.zeros((S, S), dtype=np.float32)
    win_rim = np.zeros((S, S), dtype=np.float32)
    win_shade = np.zeros((S, S), dtype=np.float32)

    rng_w = np.random.default_rng(700 + variant * 31)
    v_pos = v_start
    idx = 0
    while v_pos < v_end:
        # Leave clean gaps around passenger doors and overwing exits
        skip = any(abs(v_pos - dv) < (0.022 if variant < 2 else 0.028) for dv in door_vs)
        skip = skip or any(abs(v_pos - ov) < 0.016 for ov in overwing_vs)
        if not skip:
            dy = (elev - win_y) / win_hy
            dv = (v - v_pos) / win_hv
            # Superellipse rounded window
            r4 = np.power(np.abs(dy), 3.4) + np.power(np.abs(dv), 3.4)
            w_in = (1.0 - smoothstep(0.75, 1.02, r4)) * side_mask
            w_rm = (smoothstep(0.75, 0.98, r4) * (1.0 - smoothstep(1.15, 1.50, r4))) * side_mask
            win_mask = np.maximum(win_mask, w_in)
            win_rim = np.maximum(win_rim, w_rm)
            # Subtle per-window shade variation (some partially drawn)
            sh_lvl = float(rng_w.uniform(0.0, 1.0))
            if sh_lvl > 0.72:
                sh_m = w_in * smoothstep(win_y - win_hy * 0.2, win_y + win_hy * 0.1, elev)
                win_shade = np.maximum(win_shade, sh_m * 0.65)
        v_pos += step_v
        idx += 1

    # Window glass color (deep reflective blue-slate with subtle upper sky reflection)
    sky_refl = smoothstep(win_y - win_hy, win_y + win_hy, elev)
    glass_col = (
        np.array([0.05, 0.09, 0.15], dtype=np.float32) * (1.0 - 0.55 * sky_refl[..., None])
        + np.array([0.16, 0.28, 0.42], dtype=np.float32) * (0.55 * sky_refl[..., None])
    )
    shade_col = np.array([0.74, 0.76, 0.78], dtype=np.float32)
    glass_col = glass_col * (1.0 - win_shade[..., None]) + shade_col * win_shade[..., None]
    rim_col = np.array([0.62, 0.66, 0.71], dtype=np.float32)

    albedo = albedo * (1.0 - win_rim[..., None]) + rim_col * win_rim[..., None]
    albedo = albedo * (1.0 - win_mask[..., None]) + glass_col * win_mask[..., None]
    height = height - 0.18 * win_mask + 0.04 * win_rim
    rough = rough * (1.0 - win_mask) + 0.06 * win_mask
    metal = metal * (1.0 - win_mask) + 0.25 * win_mask
    ao = ao * (1.0 - 0.25 * win_rim)

    # ---- Passenger doors (both sides) & Overwing exits ----
    door_hw = 0.011 if variant < 2 else 0.016
    door_hy_lo, door_hy_hi = -0.18, 0.30
    door_outline = np.zeros((S, S), dtype=np.float32)
    door_win = np.zeros((S, S), dtype=np.float32)
    for dv0 in door_vs:
        dv = np.abs(v - dv0) / door_hw
        dy = (elev - 0.5 * (door_hy_lo + door_hy_hi)) / (0.5 * (door_hy_hi - door_hy_lo))
        r6 = np.power(dv, 6.0) + np.power(np.abs(dy), 6.0)
        outline = smoothstep(0.76, 0.90, r6) * (1.0 - smoothstep(1.05, 1.24, r6)) * side_mask
        door_outline = np.maximum(door_outline, outline)
        # Small rectangular door window
        dw = (1.0 - smoothstep(0.75, 1.05, np.power(np.abs(v - dv0) / (door_hw * 0.26), 3.0) + np.power(np.abs(elev - 0.16) / 0.042, 3.0))) * side_mask
        door_win = np.maximum(door_win, dw)
    for ov0 in overwing_vs:
        dv = np.abs(v - ov0) / 0.011
        dy = (elev - 0.10) / 0.13
        r6 = np.power(dv, 6.0) + np.power(np.abs(dy), 6.0)
        outline = smoothstep(0.74, 0.88, r6) * (1.0 - smoothstep(1.06, 1.26, r6)) * side_mask
        door_outline = np.maximum(door_outline, outline)
        dw = (1.0 - smoothstep(0.75, 1.05, np.power(np.abs(v - ov0) / 0.004, 3.0) + np.power(np.abs(elev - 0.145) / 0.048, 3.0))) * side_mask
        door_win = np.maximum(door_win, dw)

    albedo = albedo * (1.0 - 0.65 * door_outline[..., None]) + np.array([0.28, 0.31, 0.36], dtype=np.float32) * (0.65 * door_outline[..., None])
    albedo = albedo * (1.0 - door_win[..., None]) + np.array([0.07, 0.12, 0.20], dtype=np.float32) * door_win[..., None]
    height -= 0.14 * door_outline + 0.16 * door_win
    ao *= (1.0 - 0.28 * door_outline)
    rough = rough * (1.0 - door_win) + 0.06 * door_win

    # ---- Cargo doors (right side only: nx < 0) ----
    right_mask = smoothstep(-0.75, -0.90, nx)
    for cv0 in ([0.30, 0.74] if variant < 2 else [0.30, 0.72]):
        dv = np.abs(v - cv0) / (0.020 if variant < 2 else 0.024)
        dy = np.abs(elev - (-0.36)) / 0.14
        r8 = np.power(dv, 8.0) + np.power(dy, 8.0)
        cout = smoothstep(0.78, 0.90, r8) * (1.0 - smoothstep(1.05, 1.22, r8)) * right_mask
        height -= 0.12 * cout
        ao *= (1.0 - 0.24 * cout)
        albedo *= (1.0 - 0.22 * cout[..., None])

    # Subtle macro surface variation
    albedo = np.clip(albedo * (1.0 + 0.018 * noise[..., None] + 0.010 * fine_n[..., None]), 0.03, 0.98)
    rough = np.clip(rough + 0.03 * noise, 0.05, 0.65)

    save_pbr_set(out_dir, prefix, albedo, height, ao, rough, metal, norm_strength=2.2, wrap_y=False)


def make_aircraft_wing(out_dir):
    """Airliner / aircraft wing aluminum & composite panels, leading edge de-icing strip,
    control-surface seams, access hatches and NO STEP boundary markings."""
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    patina = periodic_noise_2d(S, S, [3, 6, 13, 25], [3, 6, 13, 25], seed=501)
    streaks = periodic_noise_2d(S, S, [2, 4, 8], [16, 32, 64], seed=507)

    # Panel grid (ribs along u, spars along v)
    rib_d = np.abs(((u * 12.0) % 1.0) - 0.5)
    spar_d = np.abs(((v * 6.0) % 1.0) - 0.5)
    ribs = np.exp(-((rib_d / 0.014) ** 2))
    spars = np.exp(-((spar_d / 0.012) ** 2))
    seams = np.maximum(ribs, spars)

    # Per-panel subtle aluminum tone shift
    cell_u = np.floor(u * 12.0)
    cell_v = np.floor(v * 6.0)
    panel_hash = np.sin(cell_u * 12.9898 + cell_v * 78.233) * 43758.5453
    panel_hash = panel_hash - np.floor(panel_hash)

    # Rivet rows beside panel seams
    riv_u = np.abs(((u * 192.0) % 1.0) - 0.5) * 2.0
    riv_v = np.abs(((v * 96.0) % 1.0) - 0.5) * 2.0
    near_spar = np.exp(-((np.abs(spar_d - 0.035) / 0.010) ** 2))
    near_rib = np.exp(-((np.abs(rib_d - 0.035) / 0.010) ** 2))
    rivets = np.clip(1.0 - (riv_u * 2.4) ** 2, 0.0, 1.0) * near_spar + np.clip(1.0 - (riv_v * 2.4) ** 2, 0.0, 1.0) * near_rib
    rivets = np.clip(rivets, 0.0, 1.0)

    # Inspection hatches (oval panels)
    hu = (((u * 6.0 + 0.5) % 1.0) - 0.5) / 0.08
    hv = (((v * 3.0 + 0.5) % 1.0) - 0.5) / 0.06
    hr = np.sqrt(hu * hu + hv * hv)
    hatch = np.exp(-(((hr - 1.0) / 0.08) ** 2))

    # Base Boeing/Airbus wing grey-white corogard-inspired finish
    base_col = np.array([0.80, 0.82, 0.85], dtype=np.float32)
    albedo = base_col * (0.96 + 0.07 * panel_hash[..., None])
    albedo = albedo * (1.0 - 0.14 * seams[..., None] - 0.12 * hatch[..., None])
    albedo = albedo * (1.0 + 0.035 * patina[..., None] + 0.025 * streaks[..., None])
    # Subtle darker spoiler/walkway zone
    walk = smoothstep(0.28, 0.30, v) * (1.0 - smoothstep(0.68, 0.70, v))
    albedo = albedo * (1.0 - 0.08 * walk[..., None])
    albedo = np.clip(albedo, 0.10, 0.96)

    height = 0.55 - 0.18 * seams - 0.12 * hatch - 0.05 * rivets + 0.02 * patina
    ao = np.clip(0.98 - 0.28 * seams - 0.20 * hatch - 0.06 * rivets, 0.45, 1.0)
    rough = np.clip(0.32 + 0.08 * walk + 0.06 * patina + 0.12 * seams, 0.18, 0.72)
    metal = np.clip(0.28 + 0.12 * panel_hash - 0.10 * walk, 0.12, 0.55)

    save_pbr_set(out_dir, "aircraft_wing", albedo, height, ao, rough, metal, norm_strength=2.4)


def make_rover_mesh_wheel(out_dir):
    """Apollo LRV wire-mesh tire + 50% coverage titanium chevron (V-shaped) tread strips.
    u = wheel circumference, v = wheel width (0..1)."""
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    noise = periodic_noise_2d(S, S, [4, 9, 19], [4, 9, 19], seed=601)

    # Woven piano-wire diamond mesh (two diagonal wire families)
    d1 = 0.5 + 0.5 * np.cos(2.0 * math.pi * (48.0 * u + 20.0 * v))
    d2 = 0.5 + 0.5 * np.cos(2.0 * math.pi * (48.0 * u - 20.0 * v))
    w1 = np.power(d1, 2.2)
    w2 = np.power(d2, 2.2)
    mesh = np.maximum(w1, w2)
    weave_overlap = w1 * w2

    # Titanium V-shaped chevron treads (18 chevrons around circumference, covering ~50% area)
    v_ctr = np.abs(v - 0.5) * 2.0  # 0 at centre, 1 at tyre edges
    phase = (u * 18.0 + 0.38 * v_ctr) % 1.0
    chev_d = np.abs(phase - 0.5) * 2.0
    chevron = (1.0 - smoothstep(0.42, 0.52, chev_d)) * smoothstep(0.04, 0.10, v) * (1.0 - smoothstep(0.90, 0.96, v))
    # Rivet studs along chevron bars
    riv = np.exp(-(((chev_d / 0.15) ** 2) + ((((v * 14.0) % 1.0) - 0.5) / 0.14) ** 2)) * chevron

    # Side bead rims at v near 0 and 1
    rim = np.maximum(1.0 - smoothstep(0.04, 0.08, v), smoothstep(0.92, 0.96, v))

    # Colors: dark interior void behind zinc-plated steel wire mesh, bright brushed titanium chevrons, lunar dust in crevices
    void_col = np.array([0.11, 0.11, 0.12], dtype=np.float32)
    wire_col = np.array([0.62, 0.64, 0.67], dtype=np.float32)
    ti_col = np.array([0.76, 0.74, 0.70], dtype=np.float32)
    dust_col = np.array([0.48, 0.47, 0.45], dtype=np.float32)

    albedo = void_col * (1.0 - mesh[..., None]) + wire_col * mesh[..., None]
    albedo = albedo * (1.0 - chevron[..., None]) + ti_col * chevron[..., None]
    albedo = albedo * (1.0 - rim[..., None]) + np.array([0.68, 0.70, 0.72], dtype=np.float32) * rim[..., None]
    # Light lunar regolith dust patina
    dust = np.clip(0.22 + 0.18 * noise, 0.0, 0.42) * (0.4 + 0.6 * (1.0 - chevron))
    albedo = albedo * (1.0 - dust[..., None]) + dust_col * dust[..., None]
    albedo = np.clip(albedo * (1.0 + 0.08 * riv[..., None]), 0.05, 0.95)

    height = np.clip(0.15 + 0.35 * mesh + 0.10 * weave_overlap + 0.45 * chevron + 0.38 * rim + 0.08 * riv, 0.0, 1.0)
    ao = np.clip(0.35 + 0.50 * mesh + 0.35 * chevron + 0.35 * rim, 0.25, 1.0)
    rough = np.clip(0.75 * (1.0 - mesh) + 0.38 * mesh - 0.10 * chevron + 0.15 * dust, 0.24, 0.88)
    metal = np.clip(0.15 * (1.0 - mesh) + 0.85 * np.maximum(mesh, np.maximum(chevron, rim)) - 0.25 * dust, 0.10, 0.94)

    save_pbr_set(out_dir, "rover_mesh_wheel", albedo, height, ao, rough, metal, norm_strength=3.0, wrap_y=False)


def make_mars_rover_wheel(out_dir):
    """Perseverance / Curiosity machined aluminum wheel: dark hard-anodized gunmetal drum
    with 48 gently curved sinusoidal grouser cleats + fine Martian dust in valleys."""
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    noise = periodic_noise_2d(S, S, [3, 7, 15], [5, 11, 23], seed=651)

    # 48 sinusoidal cleats (Perseverance style) running across width v
    wave = 0.011 * np.sin(2.0 * math.pi * 1.5 * v)
    phase = ((u + wave) * 48.0) % 1.0
    d_cleat = np.abs(phase - 0.5) * 2.0
    cleat = (1.0 - smoothstep(0.18, 0.32, d_cleat)) * smoothstep(0.05, 0.09, v) * (1.0 - smoothstep(0.91, 0.95, v))

    # Machined edge rims with small weight-relief scallops
    rim = np.maximum(1.0 - smoothstep(0.05, 0.085, v), smoothstep(0.915, 0.95, v))
    # Subtle Morse-code / alignment slot cutouts along center band
    slot_u = ((u * 24.0) % 1.0) - 0.5
    slot = (1.0 - smoothstep(0.08, 0.14, np.abs(slot_u))) * (1.0 - smoothstep(0.06, 0.09, np.abs(v - 0.5))) * (1.0 - cleat)

    drum_col = np.array([0.23, 0.24, 0.26], dtype=np.float32)  # dark hard-anodized aluminum
    cleat_col = np.array([0.62, 0.63, 0.65], dtype=np.float32) # worn bright machined aluminum crest
    dust_col = np.array([0.64, 0.38, 0.24], dtype=np.float32)  # Martian iron-oxide dust

    albedo = np.broadcast_to(drum_col, (S, S, 3)).copy()
    albedo = albedo * (1.0 - cleat[..., None]) + cleat_col * cleat[..., None]
    albedo = albedo * (1.0 - rim[..., None]) + np.array([0.52, 0.54, 0.57], dtype=np.float32) * rim[..., None]
    albedo = albedo * (1.0 - 0.65 * slot[..., None])
    # Martian dust settles in crevices between cleats
    dust = np.clip(0.32 + 0.22 * noise, 0.05, 0.55) * (1.0 - 0.78 * cleat) * (1.0 - 0.5 * rim)
    albedo = albedo * (1.0 - dust[..., None]) + dust_col * dust[..., None]
    albedo = np.clip(albedo, 0.04, 0.92)

    height = np.clip(0.32 + 0.56 * cleat + 0.34 * rim - 0.22 * slot + 0.03 * noise, 0.0, 1.0)
    ao = np.clip(0.70 + 0.28 * cleat + 0.22 * rim - 0.45 * slot - 0.14 * (1.0 - cleat), 0.28, 1.0)
    rough = np.clip(0.46 * (1.0 - cleat) + 0.28 * cleat + 0.34 * dust, 0.22, 0.88)
    metal = np.clip(0.76 + 0.16 * cleat - 0.55 * dust, 0.18, 0.94)

    save_pbr_set(out_dir, "mars_rover_wheel", albedo, height, ao, rough, metal, norm_strength=2.8, wrap_y=False)


def make_rover_tech(out_dir):
    """Spacecraft thermal-control white/ceramic panels with precision seams, fasteners,
    gold Kapton tape trim and fine anodized hardware accents (Mars Rover WEB & Dragonfly hull)."""
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    patina = periodic_noise_2d(S, S, [3, 7, 15, 31], [3, 7, 15, 31], seed=701)
    micro = periodic_noise_2d(S, S, [16, 32, 64], [16, 32, 64], seed=709)

    pu = np.abs(((u * 6.0) % 1.0) - 0.5)
    pv = np.abs(((v * 6.0) % 1.0) - 0.5)
    seam = np.maximum(np.exp(-((pu / 0.012) ** 2)), np.exp(-((pv / 0.012) ** 2)))

    # Thermal radiator louver grid in one quadrant of the tile
    lu = (u * 3.0) % 1.0
    lv = (v * 3.0) % 1.0
    louver_box = smoothstep(0.10, 0.14, lu) * (1.0 - smoothstep(0.42, 0.46, lu)) * smoothstep(0.12, 0.16, lv) * (1.0 - smoothstep(0.38, 0.42, lv))
    louvers = (0.5 + 0.5 * np.sin(2.0 * math.pi * 24.0 * lv)) * louver_box

    # Gold Kapton thermal tape edge strips along alternate panel joints
    gold_tape = np.exp(-(((pu - 0.032) / 0.014) ** 2)) * ((np.floor(v * 6.0) % 2) == 0).astype(np.float32)

    # Corner titanium fasteners
    fu = np.abs(((u * 24.0) % 1.0) - 0.5) * 2.0
    fv = np.abs(((v * 24.0) % 1.0) - 0.5) * 2.0
    near_s = np.maximum(np.exp(-(((pu - 0.045) / 0.014) ** 2)), np.exp(-(((pv - 0.045) / 0.014) ** 2)))
    bolts = np.clip(1.0 - (fu * 2.5) ** 2 - (fv * 2.5) ** 2, 0.0, 1.0) * near_s

    cell_h = np.sin(np.floor(u * 6.0) * 17.3 + np.floor(v * 6.0) * 39.7) * 43758.5
    cell_h = cell_h - np.floor(cell_h)

    white_panel = np.array([0.90, 0.89, 0.86], dtype=np.float32) * (0.96 + 0.06 * cell_h[..., None])
    gold_col = np.array([0.86, 0.64, 0.18], dtype=np.float32)
    louver_col = np.array([0.74, 0.75, 0.78], dtype=np.float32)

    albedo = white_panel * (1.0 - 0.22 * seam[..., None])
    albedo = albedo * (1.0 - louver_box[..., None]) + (louver_col * (0.78 + 0.22 * louvers[..., None])) * louver_box[..., None]
    albedo = albedo * (1.0 - 0.85 * gold_tape[..., None]) + gold_col * (0.85 * gold_tape[..., None])
    albedo = albedo * (1.0 - 0.20 * bolts[..., None]) + np.array([0.55, 0.57, 0.60], dtype=np.float32) * (0.20 * bolts[..., None])
    albedo = np.clip(albedo * (1.0 + 0.03 * patina[..., None] + 0.015 * micro[..., None]), 0.10, 0.96)

    height = np.clip(0.55 - 0.24 * seam + 0.14 * louvers + 0.08 * bolts + 0.04 * gold_tape + 0.02 * patina, 0.0, 1.0)
    ao = np.clip(0.96 - 0.34 * seam - 0.18 * (louver_box * (1.0 - louvers)) - 0.10 * bolts, 0.42, 1.0)
    rough = np.clip(0.44 - 0.22 * gold_tape - 0.12 * louver_box + 0.06 * patina, 0.16, 0.70)
    metal = np.clip(0.12 + 0.74 * gold_tape + 0.52 * louver_box + 0.60 * bolts, 0.08, 0.92)

    save_pbr_set(out_dir, "rover_tech", albedo, height, ao, rough, metal, norm_strength=2.3)


def make_jet_trainer(out_dir):
    """High-gloss aerospace enamel skin with crisp flush rivets, access doors, and subtle airflow patina
    (tint-friendly neutral white albedo so component color drives red/orange/white liveries)."""
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    patina = periodic_noise_2d(S, S, [2, 5, 11, 23], [2, 5, 11, 23], seed=801)
    streaks = periodic_noise_2d(S, S, [1, 3, 6], [10, 22, 46], seed=809)

    pu = np.abs(((u * 8.0) % 1.0) - 0.5)
    pv = np.abs(((v * 8.0) % 1.0) - 0.5)
    seam = np.maximum(np.exp(-((pu / 0.011) ** 2)), np.exp(-((pv / 0.011) ** 2)))

    # Flush rivets along panel boundaries
    ru = np.abs(((u * 160.0) % 1.0) - 0.5) * 2.0
    rv = np.abs(((v * 160.0) % 1.0) - 0.5) * 2.0
    near = np.maximum(np.exp(-(((pu - 0.030) / 0.010) ** 2)), np.exp(-(((pv - 0.030) / 0.010) ** 2)))
    rivets = np.clip(1.0 - (ru * 2.2) ** 2, 0.0, 1.0) * np.clip(1.0 - (rv * 2.2) ** 2, 0.0, 1.0) * near

    # Service hatch latches
    hu = (((u * 4.0 + 0.25) % 1.0) - 0.5) / 0.09
    hv = (((v * 4.0 + 0.25) % 1.0) - 0.5) / 0.07
    hr = np.power(np.abs(hu), 4.0) + np.power(np.abs(hv), 4.0)
    hatch = np.exp(-(((hr - 1.0) / 0.14) ** 2))

    # Neutral bright albedo for clean color tinting
    albedo = np.full((S, S, 3), 0.94, dtype=np.float32)
    albedo *= (1.0 - 0.16 * seam[..., None] - 0.14 * hatch[..., None] - 0.06 * rivets[..., None])
    albedo *= (1.0 + 0.025 * patina[..., None] + 0.020 * streaks[..., None])
    albedo = np.clip(albedo, 0.25, 0.99)

    height = np.clip(0.55 - 0.20 * seam - 0.16 * hatch - 0.06 * rivets + 0.015 * patina, 0.0, 1.0)
    ao = np.clip(0.98 - 0.26 * seam - 0.22 * hatch - 0.08 * rivets, 0.50, 1.0)
    rough = np.clip(0.22 + 0.14 * seam + 0.05 * patina + 0.04 * np.abs(streaks), 0.14, 0.52)
    metal = np.clip(0.18 + 0.22 * seam + 0.15 * rivets, 0.10, 0.55)

    save_pbr_set(out_dir, "jet_trainer", albedo, height, ao, rough, metal, norm_strength=2.0)


if __name__ == "__main__":
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "assets/craft"
    os.makedirs(out_dir, exist_ok=True)
    make_airliner_fuselage(out_dir, "airliner_b787", 0)
    make_airliner_fuselage(out_dir, "airliner_a350", 1)
    make_airliner_fuselage(out_dir, "airliner_a320", 2)
    make_aircraft_wing(out_dir)
    make_rover_mesh_wheel(out_dir)
    make_mars_rover_wheel(out_dir)
    make_rover_tech(out_dir)
    make_jet_trainer(out_dir)
