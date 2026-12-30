"""
generate_test_frames.py — Render realistic-looking synthetic PNG frames
for the two-link robot arm.

Each frame shows:
    - A dark gradient background ("lab floor" look)
    - Shadow beneath the arm
    - Two arm links with metallic-look gradient shading and end caps
    - A visible ground-plane line
    - Coloured circular markers at base (RED), elbow (GREEN), tip (BLUE)
    - Frame number and time stamp overlay

The trajectory is a pre-computed swing-down motion that ends with a
ground impact (the event that triggers the off-by-one bug).

Usage::

    python scripts/generate_test_frames.py --out test_data/frames --n 80
"""

from __future__ import annotations

import argparse
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

# ---------------------------------------------------------------------------
# Canvas / scene configuration
# ---------------------------------------------------------------------------
W, H    = 640, 480          # image dimensions (pixels)
CX, CY  = W // 2, H // 2 + 60  # shift base down to allow arm to reach up
SCALE   = 120               # pixels per metre

# Ground-plane y in world coords (metres, +y = up)
GROUND_Y_WORLD = -0.9

# Arm parameters (must match DEFAULT_PARAMS in ctypes_wrapper.py)
L1, L2 = 1.0, 0.8

# Colour palette
COL_BG_TOP    = (18,  22,  35)   # dark blue-grey (top of background)
COL_BG_BOT    = (30,  38,  55)   # slightly lighter (bottom)
COL_GROUND    = (60,  45,  30)   # brown ground strip
COL_LINK1     = (180, 190, 200)  # steel-blue link
COL_LINK2     = (160, 170, 185)  # slightly lighter
COL_LINK_EDGE = (90,  100, 115)  # darker edge for 3-D shading
COL_SHADOW    = (10,  12,  20, 80)  # semi-transparent shadow (RGBA)
COL_BASE      = (220,  40,  40)  # red  — shoulder marker
COL_ELBOW     = ( 50, 200,  60)  # green — elbow marker
COL_TIP       = ( 50,  80, 220)  # blue  — end-effector marker
COL_TEXT      = (200, 210, 220)

LINK_W        = 14   # half-width of link polygon (pixels)
MARKER_R      = 11   # marker circle radius (pixels)
SHADOW_OFFSET = 8    # pixels


def world_to_img(wx: float, wy: float) -> tuple[int, int]:
    """Convert world coordinates (metres, +y up) to image pixels."""
    px = int(CX + wx * SCALE)
    py = int(CY - wy * SCALE)   # flip y
    return px, py


def fk(q1: float, q2: float) -> tuple[tuple, tuple, tuple]:
    """Return (base, elbow, tip) in world coordinates."""
    base  = (0.0, 0.0)
    elbow = (L1 * math.cos(q1),           L1 * math.sin(q1))
    tip   = (elbow[0] + L2 * math.cos(q1 + q2),
             elbow[1] + L2 * math.sin(q1 + q2))
    return base, elbow, tip


def thick_line_polygon(
    p1: tuple[int, int], p2: tuple[int, int], half_w: int
) -> list[tuple[int, int]]:
    """Return a rotated-rectangle polygon for a thick line segment."""
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    length = math.hypot(dx, dy) or 1.0
    nx = -dy / length * half_w
    ny =  dx / length * half_w
    return [
        (int(p1[0] + nx), int(p1[1] + ny)),
        (int(p1[0] - nx), int(p1[1] - ny)),
        (int(p2[0] - nx), int(p2[1] - ny)),
        (int(p2[0] + nx), int(p2[1] + ny)),
    ]


def draw_gradient_background(img: Image.Image) -> None:
    """Fill the background with a vertical gradient."""
    pixels = img.load()
    for y in range(H):
        t = y / H
        r = int(COL_BG_TOP[0] * (1 - t) + COL_BG_BOT[0] * t)
        g = int(COL_BG_TOP[1] * (1 - t) + COL_BG_BOT[1] * t)
        b = int(COL_BG_TOP[2] * (1 - t) + COL_BG_BOT[2] * t)
        for x in range(W):
            pixels[x, y] = (r, g, b)


def draw_ground(draw: ImageDraw.ImageDraw) -> None:
    """Draw a ground strip and horizon line."""
    gy = world_to_img(0, GROUND_Y_WORLD)[1]
    draw.rectangle([0, gy, W, H], fill=COL_GROUND)
    # Horizon line
    draw.line([(0, gy), (W, gy)], fill=(120, 90, 55), width=2)
    # Perspective grid lines on ground
    for i in range(-5, 6):
        draw.line([
            (int(CX + i * 60), gy),
            (int(CX + i * 200), H)
        ], fill=(70, 52, 33), width=1)


def draw_shadow(
    base_px: tuple, elbow_px: tuple, tip_px: tuple
) -> Image.Image:
    """Return a blurred shadow layer."""
    shadow_layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    sd = ImageDraw.Draw(shadow_layer)
    off = SHADOW_OFFSET

    def shift(p):
        return (p[0] + off, p[1] + off)

    poly1 = thick_line_polygon(shift(base_px),  shift(elbow_px), LINK_W)
    poly2 = thick_line_polygon(shift(elbow_px), shift(tip_px),   LINK_W - 3)
    sd.polygon(poly1, fill=(0, 0, 0, 90))
    sd.polygon(poly2, fill=(0, 0, 0, 70))
    return shadow_layer.filter(ImageFilter.GaussianBlur(radius=4))


def draw_link(
    draw: ImageDraw.ImageDraw,
    p1: tuple[int, int],
    p2: tuple[int, int],
    colour: tuple,
    edge_colour: tuple,
    half_w: int,
) -> None:
    """Draw a thick link with 3-D shading (main body + bright edge highlight)."""
    poly = thick_line_polygon(p1, p2, half_w)
    draw.polygon(poly, fill=colour)
    # Edge highlight (lighter strip along one side)
    poly_hi = thick_line_polygon(p1, p2, max(2, half_w // 4))
    draw.polygon(poly_hi, fill=tuple(min(255, c + 50) for c in colour))
    # Dark outline
    draw.polygon(poly, outline=edge_colour)


def draw_marker(
    draw: ImageDraw.ImageDraw,
    px: int, py: int,
    colour: tuple,
    radius: int = MARKER_R,
) -> None:
    """Draw a coloured circle marker with a white highlight dot."""
    bbox = [px - radius, py - radius, px + radius, py + radius]
    draw.ellipse(bbox, fill=colour, outline=(255, 255, 255), width=2)
    # Small white specular highlight
    hr = max(2, radius // 3)
    hx, hy = px - radius // 3, py - radius // 3
    draw.ellipse([hx - hr, hy - hr, hx + hr, hy + hr],
                 fill=(255, 255, 255, 180))


def render_frame(
    q1: float, q2: float,
    frame_idx: int, t: float,
    impact_occurred: bool = False,
) -> Image.Image:
    """Render a single frame to an RGBA PIL Image."""
    img = Image.new("RGB", (W, H))
    draw_gradient_background(img)

    draw = ImageDraw.Draw(img)
    draw_ground(draw)

    base_w, elbow_w, tip_w = fk(q1, q2)
    base_px  = world_to_img(*base_w)
    elbow_px = world_to_img(*elbow_w)
    tip_px   = world_to_img(*tip_w)

    # Composite shadow
    img_rgba = img.convert("RGBA")
    shadow   = draw_shadow(base_px, elbow_px, tip_px)
    img_rgba = Image.alpha_composite(img_rgba, shadow)
    img      = img_rgba.convert("RGB")
    draw     = ImageDraw.Draw(img)

    # Link bodies
    draw_link(draw, base_px,  elbow_px, COL_LINK1, COL_LINK_EDGE, LINK_W)
    draw_link(draw, elbow_px, tip_px,   COL_LINK2, COL_LINK_EDGE, LINK_W - 3)

    # End-caps (circles at link endpoints)
    cap_r = LINK_W - 2
    for px_pt in (base_px, elbow_px, tip_px):
        draw.ellipse([
            px_pt[0] - cap_r, px_pt[1] - cap_r,
            px_pt[0] + cap_r, px_pt[1] + cap_r
        ], fill=(140, 150, 165), outline=(80, 90, 105))

    # Coloured identification markers (on top of caps)
    draw_marker(draw, *base_px,  COL_BASE)
    draw_marker(draw, *elbow_px, COL_ELBOW)
    draw_marker(draw, *tip_px,   COL_TIP)

    # Wall mount bracket at base
    draw.rectangle([
        base_px[0] - 12, base_px[1] - 18,
        base_px[0] + 12, base_px[1] + 18
    ], fill=(80, 85, 95), outline=(50, 55, 65), width=2)
    draw_marker(draw, *base_px, COL_BASE, radius=MARKER_R - 2)

    # Text overlay
    overlay_text = [
        f"Frame {frame_idx:03d}",
        f"t = {t:.3f} s",
        f"q1 = {math.degrees(q1):.1f}°",
        f"q2 = {math.degrees(q2):.1f}°",
    ]
    if impact_occurred:
        overlay_text.append("[IMPACT]")

    try:
        font = ImageFont.truetype("DejaVuSansMono.ttf", 14)
    except (IOError, OSError):
        font = ImageFont.load_default()

    for i, line in enumerate(overlay_text):
        x, y = 10, 10 + i * 18
        # Shadow
        draw.text((x + 1, y + 1), line, fill=(0, 0, 0), font=font)
        col = (255, 80, 80) if "IMPACT" in line else COL_TEXT
        draw.text((x, y), line, fill=col, font=font)

    return img


def build_trajectory(n_frames: int, dt: float = 0.01) -> list[tuple[float, float]]:
    """
    Build a trajectory by integrating the RK4 dynamics model using the C library.
    Returns list of (q1, q2) tuples.
    """
    import numpy as np
    import sys
    import os
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
    
    # We must try to import, if it fails due to missing .so, tell user to build
    try:
        from robotdyn.ctypes_wrapper import run_integration, DEFAULT_PARAMS
    except FileNotFoundError as e:
        print(f"Error: {e}")
        print("Please run `make` first to build the C library.")
        sys.exit(1)

    q0  = np.array([math.pi / 2, math.pi / 6], dtype=np.float64)
    dq0 = np.array([0.0, 0.0], dtype=np.float64)
    
    # Needs to match the expected torque array size
    torques_in = np.zeros((n_frames - 1, 2), dtype=np.float64)
    
    states, _ = run_integration(
        q_init=q0,
        dq_init=dq0,
        torques_in=torques_in,
        dt=dt,
        params_dict=DEFAULT_PARAMS,
        variant="fixed"
    )
    
    return [(float(states[i, 0]), float(states[i, 1])) for i in range(n_frames)][:n_frames]


def generate_frames(
    out_dir: str = "test_data/frames",
    n_frames: int = 80,
    dt: float = 0.01,
) -> None:
    """Generate and save all frames."""
    os.makedirs(out_dir, exist_ok=True)
    trajectory = build_trajectory(n_frames, dt)
    impact_frame = int(n_frames * 0.55)

    print(f"Generating {n_frames} frames in {out_dir!r} ...")
    for idx, (q1, q2) in enumerate(trajectory):
        t = idx * dt
        impact = idx >= impact_frame
        img = render_frame(q1, q2, idx, t, impact_occurred=impact)
        path = os.path.join(out_dir, f"frame_{idx:03d}.png")
        img.save(path, "PNG")

    print(f"Done. Saved {n_frames} frames to {out_dir!r}.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Generate synthetic arm frames")
    parser.add_argument("--out",    default="test_data/frames",  help="Output directory")
    parser.add_argument("--n",      type=int, default=80,         help="Number of frames")
    parser.add_argument("--dt",     type=float, default=0.01,     help="Time step (s)")
    args = parser.parse_args()
    generate_frames(args.out, args.n, args.dt)
