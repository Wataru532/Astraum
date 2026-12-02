"""Generates dedicated 2048x2048 PBR texture sets (Albedo / Normal / ORM) for Astraum's
super-heavy lift booster engines:
  - heavy_kerolox_nozzle_{albedo,normal,orm}.jpg  (Saturn V F-1 class: heat-treated Inconel
    tubular regenerative upper wall, turbine-exhaust manifold seam, corrugated dark lower
    extension skirt, heavy structural hat-bands, and RP-1 thermal soot/oxidation patina)
  - heavy_methalox_nozzle_{albedo,normal,orm}.jpg (Super-Heavy staged-combustion methalox
    class: precision milled regenerative channels, wide machined titanium-alloy reinforcing
    hoops with flush weld beads, crisp clean brushed metallic lower bell, subtle straw-blue
    high-temperature temper gradient)

All maps are seamless horizontally (u wraps around nozzle circumference) and clean against
high-frequency specular aliasing.

Usage:  python tools/make_heavy_engine_textures.py [assets/craft]
"""
import math
import os
import sys
import numpy as np
from PIL import Image, ImageFilter

S = 2048


def periodic_noise_2d(h, w, freqs_y, freqs_x, seed):
    """Smooth tileable multi-frequency 2D noise (exact wrap in X and Y)."""
    rng = np.random.default_rng(seed)
    x = np.linspace(0, 2 * math.pi, w, endpoint=False, dtype=np.float32)
    y = np.linspace(0, 2 * math.pi, h, endpoint=False, dtype=np.float32)
    out = np.zeros((h, w), dtype=np.float32)
    total = 0.0
    for fy, fx, amp in zip(freqs_y, freqs_x, [1.0 / (i + 1) for i in range(len(freqs_x))]):
        px = rng.uniform(0, 2 * math.pi)
        py = rng.uniform(0, 2 * math.pi)
        px2 = rng.uniform(0, 2 * math.pi)
        py2 = rng.uniform(0, 2 * math.pi)
        wave = (
            np.outer(np.sin(fy * y + py), np.cos(fx * x + px))
            + np.outer(np.cos(fy * y + py2), np.sin(fx * x + px2))
        ) * 0.5
        out += wave.astype(np.float32) * amp
        total += amp
    return out / max(total, 1e-6)


def height_to_normal(height, strength=2.2):
    """Sobel-style periodic tangent-space normal map from heightfield [0..1]."""
    # Periodic horizontal derivative, clamped vertical derivative
    gx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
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


def save_pbr_set(out_dir, prefix, albedo, height, ao, rough, metal, norm_strength=2.5):
    alb_u8 = np.clip(np.round(albedo * 255.0), 0, 255).astype(np.uint8)
    # Softly denoise height slightly so normal map has zero 1-px aliasing sparkle
    h_im = Image.fromarray(np.clip(height * 255.0, 0, 255).astype(np.uint8), "L")
    h_smooth = np.asarray(h_im.filter(ImageFilter.GaussianBlur(radius=0.8)), np.float32) / 255.0
    nrm_u8 = height_to_normal(h_smooth, strength=norm_strength)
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


def make_heavy_kerolox(out_dir):
    """Saturn V F-1 inspired super-heavy kerolox nozzle PBR texture set.
    v = 0..1 runs vertically along the nozzle tile:
      - Dense vertical Inconel cooling tubes in upper bands + heavy corrugated shingle ribs
      - Prominent horizontal structural stiffening hat-bands & manifold clamp rings
      - Warm bronze-charcoal heat temper + RP-1 soot streaking
    """
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    # Periodic macro patina and vertical exhaust heat streaks
    patina = periodic_noise_2d(S, S, [2, 4, 7, 13], [3, 6, 11, 19], seed=101)
    streaks = periodic_noise_2d(S, S, [1, 2, 3, 5], [14, 28, 52, 88], seed=109)

    # Vertical regenerative cooling tubes (128 tubes around tile -> clean 16 px period, zero moire)
    tubes = 0.5 + 0.5 * np.cos(2.0 * math.pi * 128.0 * u)
    tubes_shaped = np.power(np.clip(tubes, 0.0, 1.0), 0.55)
    # Coarser structural corrugations on alternate lower shingle sections (64 ribs)
    corrug = 0.5 + 0.5 * np.cos(2.0 * math.pi * 64.0 * u)
    corrug_shaped = np.power(np.clip(corrug, 0.0, 1.0), 0.65)

    # Shingle / lower turbine-exhaust skirt region (v > 0.52)
    lower_mask = np.clip((v - 0.50) / 0.025, 0.0, 1.0)
    ribs = tubes_shaped * (1.0 - lower_mask) + corrug_shaped * lower_mask

    # Heavy circumferential stiffening hat-bands (5 robust horizontal bands)
    band_centers = [0.06, 0.28, 0.50, 0.72, 0.92]
    band_widths = [0.028, 0.024, 0.036, 0.026, 0.030]
    band_mask = np.zeros((S, S), dtype=np.float32)
    band_bevel = np.zeros((S, S), dtype=np.float32)
    band_shadow = np.zeros((S, S), dtype=np.float32)
    for bc, bw in zip(band_centers, band_widths):
        d = np.abs(v - bc)
        m = np.clip(1.0 - np.maximum(0.0, d - bw * 0.78) / (bw * 0.22), 0.0, 1.0)
        # Beveled raised profile
        b = np.clip(1.0 - (d / bw) ** 4, 0.0, 1.0)
        # Ambient occlusion shadow right above/below each hat-band
        sh = np.exp(-((np.maximum(0.0, d - bw) / (bw * 0.45)) ** 2)) * (1.0 - m)
        band_mask = np.maximum(band_mask, m)
        band_bevel = np.maximum(band_bevel, b)
        band_shadow = np.maximum(band_shadow, sh)

    # Rivet / bolt studs along each stiffening band (32 pairs around tile)
    bolt_u = np.abs(((u * 32.0) % 1.0) - 0.5) * 2.0
    bolts = np.zeros((S, S), dtype=np.float32)
    for bc, bw in zip(band_centers, band_widths):
        dv = (v - bc) / (bw * 0.45)
        r2 = (bolt_u * 2.6) ** 2 + dv ** 2
        bolts = np.maximum(bolts, np.clip(1.0 - r2, 0.0, 1.0))

    # Heightfield
    height = 0.22 + 0.34 * ribs * (1.0 - band_mask) + 0.58 * band_bevel + 0.14 * bolts + 0.03 * patina
    height = np.clip(height, 0.0, 1.0)

    # Albedo: F-1 dark heat-treated Inconel-X750 + bronze-slate oxidation + subtle RP-1 soot
    # Upper regenerative tube alloy (cool dark gunmetal-nickel)
    upper_col = np.array([0.46, 0.45, 0.44], dtype=np.float32)
    # Lower turbine-exhaust-cooled extension (darker warm charcoal-bronze)
    lower_col = np.array([0.33, 0.30, 0.28], dtype=np.float32)
    # Hat-band brushed Inconel alloy (slightly brighter metallic)
    band_col = np.array([0.58, 0.56, 0.54], dtype=np.float32)

    base = upper_col * (1.0 - lower_mask[..., None]) + lower_col * lower_mask[..., None]
    # Add longitudinal thermal heat tint (subtle straw/bronze discoloration)
    heat = np.clip(0.5 + 0.5 * patina + 0.35 * streaks, 0.0, 1.0)
    bronze = np.array([0.52, 0.42, 0.33], dtype=np.float32)
    base = base * (1.0 - 0.24 * heat[..., None]) + bronze * (0.24 * heat[..., None])
    # Darken valleys between tubes
    valley_dark = 0.78 + 0.22 * ribs
    base = base * valley_dark[..., None]
    # Apply hat-bands and band drop-shadows
    albedo = base * (1.0 - band_mask[..., None]) + band_col * band_mask[..., None]
    albedo = albedo * (1.0 - 0.28 * band_shadow[..., None])
    # Subtle bolt highlight and micro patina
    albedo = albedo * (1.0 + 0.07 * patina[..., None] + 0.06 * bolts[..., None])
    albedo = np.clip(albedo, 0.06, 0.92)

    # ORM: R=AO, G=Roughness, B=Metalness
    ao = np.clip(0.76 + 0.24 * ribs * (1.0 - band_mask) + 0.24 * band_mask - 0.30 * band_shadow, 0.35, 1.0)
    rough = (
        0.38 * (1.0 - lower_mask)
        + 0.52 * lower_mask
        - 0.10 * band_mask
        + 0.08 * patina
        + 0.06 * streaks * lower_mask
    )
    rough = np.clip(rough, 0.22, 0.76)
    metal = np.clip(0.86 * (1.0 - 0.22 * lower_mask) + 0.08 * band_mask - 0.08 * np.maximum(0.0, streaks) * lower_mask, 0.52, 0.96)

    save_pbr_set(out_dir, "heavy_kerolox_nozzle", albedo, height, ao, rough, metal, norm_strength=2.6)


def make_heavy_methalox(out_dir):
    """Super-Heavy full-flow methalox booster nozzle PBR texture set.
    Precision milled vertical regenerative channels, wide machined titanium-alloy
    reinforcing rings, clean metallic sheen with subtle straw-blue thermal temper.
    """
    u = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[None, :]
    v = np.linspace(0.0, 1.0, S, endpoint=False, dtype=np.float32)[:, None]

    patina = periodic_noise_2d(S, S, [2, 5, 9, 15], [3, 7, 13, 21], seed=211)
    streaks = periodic_noise_2d(S, S, [1, 2, 4, 6], [12, 24, 44, 72], seed=223)

    # Fine precision regenerative channels (160 channels around tile -> 12.8 px period)
    ch = 0.5 + 0.5 * np.cos(2.0 * math.pi * 160.0 * u)
    ch_shaped = np.power(np.clip(ch, 0.0, 1.0), 0.45)

    # Wide machined reinforcing hoops (4 crisp modern CNC-machined structural collars)
    hoop_centers = [0.12, 0.38, 0.65, 0.89]
    hoop_widths = [0.032, 0.026, 0.028, 0.034]
    hoop_mask = np.zeros((S, S), dtype=np.float32)
    hoop_bevel = np.zeros((S, S), dtype=np.float32)
    hoop_shadow = np.zeros((S, S), dtype=np.float32)
    for hc, hw in zip(hoop_centers, hoop_widths):
        d = np.abs(v - hc)
        m = np.clip(1.0 - np.maximum(0.0, d - hw * 0.80) / (hw * 0.20), 0.0, 1.0)
        # Double-stepped machined collar profile with shallow centre groove
        groove = 1.0 - 0.16 * np.exp(-((d / (hw * 0.18)) ** 2))
        b = np.clip(1.0 - (d / hw) ** 6, 0.0, 1.0) * groove
        sh = np.exp(-((np.maximum(0.0, d - hw) / (hw * 0.40)) ** 2)) * (1.0 - m)
        hoop_mask = np.maximum(hoop_mask, m)
        hoop_bevel = np.maximum(hoop_bevel, b)
        hoop_shadow = np.maximum(hoop_shadow, sh)

    # Heightfield
    height = 0.24 + 0.28 * ch_shaped * (1.0 - hoop_mask) + 0.56 * hoop_bevel + 0.02 * patina
    height = np.clip(height, 0.0, 1.0)

    # Albedo: bright precision Inconel-718 / copper-nickel regen channels with clean blue-straw temper
    chan_col = np.array([0.66, 0.67, 0.70], dtype=np.float32)
    hoop_col = np.array([0.76, 0.78, 0.81], dtype=np.float32)
    # Subtle thermal iridescence (warm straw near upper bell, cool steel-blue mid, silver exit)
    temper_warm = np.exp(-((v - 0.24) / 0.22) ** 2)
    temper_blue = np.exp(-((v - 0.54) / 0.22) ** 2)
    base = np.broadcast_to(chan_col, (S, S, 3)).copy()
    base += temper_warm[..., None] * np.array([0.07, 0.03, -0.04], dtype=np.float32)
    base += temper_blue[..., None] * np.array([-0.03, 0.00, 0.06], dtype=np.float32)
    # Valley shading
    base = base * (0.82 + 0.18 * ch_shaped[..., None])
    # Hoops & shadows
    albedo = base * (1.0 - hoop_mask[..., None]) + hoop_col * hoop_mask[..., None]
    albedo = albedo * (1.0 - 0.22 * hoop_shadow[..., None])
    albedo = albedo * (1.0 + 0.045 * patina[..., None] + 0.03 * streaks[..., None])
    albedo = np.clip(albedo, 0.12, 0.94)

    # ORM: clean, sleek metallic finish (methalox burns very cleanly)
    ao = np.clip(0.80 + 0.20 * ch_shaped * (1.0 - hoop_mask) + 0.20 * hoop_mask - 0.26 * hoop_shadow, 0.42, 1.0)
    rough = np.clip(0.28 * (1.0 - hoop_mask) + 0.20 * hoop_mask + 0.05 * patina + 0.03 * np.abs(streaks), 0.15, 0.48)
    metal = np.clip(0.92 + 0.05 * hoop_mask - 0.03 * np.abs(patina), 0.82, 0.98)

    save_pbr_set(out_dir, "heavy_methalox_nozzle", albedo, height, ao, rough, metal, norm_strength=2.2)


if __name__ == "__main__":
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "assets/craft"
    os.makedirs(out_dir, exist_ok=True)
    make_heavy_kerolox(out_dir)
    make_heavy_methalox(out_dir)
