"""
ZAN Tech 10-Sensor PID Line Follower Robot (LFR) - Parametric 3D CAD Generator
Exports support-free 3D-printable STL + Fusion 360 editable STEP files + preview renders.

Coordinate System (all units in mm):
  X = 0   : Left/Right symmetry centerline
  Y = 0   : Rear N20 wheel axle centerline
  Z = 0   : Flat bottom face of chassis (3D print build plate)

Key Competition Dimensions:
  - Total Chassis Length       : 150 mm (Y = -46 to +104)
  - Wheel Track (center-center): ~106 mm (total width w/ 43mm wheels ~126 mm)
  - Wheel Axle -> Sensor Array : 94 mm (golden 8-10 cm range)
  - Deck Thickness             : 3.5 mm (flat bottom, 100% support-free)
  - Ground Clearance (Z=0)     : 26.5 mm (with 43 mm N20 wheels)
  - Sensor Tip Height          : ~8.0 mm (using 10 mm printable spacers)
"""

import os
import math
from build123d import (
    BuildPart,
    BuildSketch,
    BuildLine,
    Polyline,
    Plane,
    Mode,
    Axis,
    Locations,
    Rectangle,
    RectangleRounded,
    Circle,
    SlotOverall,
    CounterSinkHole,
    Hole,
    extrude,
    fillet,
    make_face,
    export_stl,
    export_step,
)

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
DOC_DIR = os.path.join(os.path.dirname(OUT_DIR), "doc")
os.makedirs(OUT_DIR, exist_ok=True)
os.makedirs(DOC_DIR, exist_ok=True)

# -------------------- PARAMETRIC CONSTANTS (mm) --------------------
DECK_T = 3.5          # Main chassis deck thickness
RIB_H = 2.5           # Top retaining rib height
RIB_W = 2.2           # Rib wall thickness

# Chassis Y stations (Y=0 is wheel axle)
Y_REAR = -49.0
Y_WHEEL_CLEAR_FRONT = 22.0
Y_MID_START = 27.0
Y_WING_START = 80.0
Y_WING_FLARE = 85.0
Y_FRONT = 104.0

# Half-widths (symmetric about X=0)
W_REAR_HALF = 40.0    # 80 mm rear/wheel-well width (clears 43mm wheels at X=±43)
W_MID_HALF = 48.0     # 96 mm mid-deck width (holds 82x55 mm breadboard)
W_FRONT_HALF = 53.0   # 106 mm front sensor wing (holds 104 mm TCRT-10RC)

# Motor mount coordinates (coaxial on Y=0)
MOTOR_X_CENTER = 28.0       # Left at -28, Right at +28 (body X = ±17..±39)
MOTOR_HOLE_DX = 6.0         # Holes at ±6 from motor center -> X = ±22, ±34
MOTOR_HOLE_DY = 9.5         # Holes at Y = ±9.5 (19 mm across 12 mm N20 body)
M3_CLEAR = 3.3              # M3 clearance hole diameter

# Sensor array & caster
Y_SENSOR = 94.0             # 94 mm ahead of wheel axle
Y_SENSOR_SLOT = 83.0        # 13-pin wire pass-through slot
Y_CASTER = 64.0             # Front ball caster centerline


def build_chassis():
    with BuildPart() as chassis:
        pts = [
            (-W_REAR_HALF, Y_REAR),
            (W_REAR_HALF, Y_REAR),
            (W_REAR_HALF, Y_WHEEL_CLEAR_FRONT),
            (W_MID_HALF, Y_MID_START),
            (W_MID_HALF, Y_WING_START),
            (W_FRONT_HALF, Y_WING_FLARE),
            (W_FRONT_HALF, Y_FRONT),
            (-W_FRONT_HALF, Y_FRONT),
            (-W_FRONT_HALF, Y_WING_FLARE),
            (-W_MID_HALF, Y_WING_START),
            (-W_MID_HALF, Y_MID_START),
            (-W_REAR_HALF, Y_WHEEL_CLEAR_FRONT),
            (-W_REAR_HALF, Y_REAR),
        ]
        with BuildSketch(Plane.XY) as sk_base:
            with BuildLine():
                Polyline(*pts)
            make_face()
            fillet(sk_base.vertices(), radius=3.5)
        extrude(amount=DECK_T)

        top_plane = Plane.XY.offset(DECK_T)

        # 2. Top stiffening & component alignment ribs (keeps print bottom 100% flat!)
        with BuildSketch(top_plane):
            # Battery bay front & rear retaining walls (Y = -18 to +18, X = -38..+38)
            with Locations((0, -19.2), (0, 19.2)):
                RectangleRounded(74.0, RIB_W, 0.8)
            # Battery side bumps
            with Locations((-38.5, 0.0), (38.5, 0.0)):
                RectangleRounded(RIB_W, 24.0, 0.8)

            # 400-pt Breadboard bay corner alignment stops (83 x 55.5 mm at Y = 24..79.5)
            for sx in (-1, 1):
                with Locations((sx * 43.0, 31.0), (sx * 43.0, 71.0)):
                    RectangleRounded(RIB_W, 12.0, 0.8)
            with Locations((-34.0, 22.8), (34.0, 22.8)):
                RectangleRounded(12.0, RIB_W, 0.8)

            # Front wing stiffening bar along very front edge (acts as subtle bumper)
            with Locations((0, Y_FRONT - 2.0)):
                RectangleRounded(94.0, 2.5, 0.8)
        extrude(amount=RIB_H)

        # 3. Cutouts & Slots (through full deck)
        with BuildSketch(Plane.XY):
            # Front 13-pin TCRT-10RC wire pass-through slot (38 x 6.5 mm)
            with Locations((0, Y_SENSOR_SLOT)):
                SlotOverall(38.0, 6.5)

            # TCRT-10RC M3 slotted mounting holes (spans X = ±24..±36 -> 48..72 mm pitch)
            with Locations((-30.0, Y_SENSOR), (30.0, Y_SENSOR)):
                SlotOverall(12.0, M3_CLEAR)

            # Center motor wire pass-through slot (between the two N20 motors)
            with Locations((0, 0)):
                SlotOverall(14.0, 8.0)

            # Battery Velcro / zip-tie strap slots (2 rear at Y=-22.5, 2 front at Y=+22.5)
            for sx in (-15.0, 15.0):
                for sy in (-22.5, 22.5):
                    with Locations((sx, sy)):
                        SlotOverall(12.0, 3.2)

            # Breadboard side zip-tie slots (vertical along Y)
            for sx in (-45.0, 45.0):
                for sy in (43.0, 60.0):
                    with Locations((sx, sy)):
                        SlotOverall(10.0, 3.2, rotation=90)

            # Front Ball Caster slotted M3 holes (spans 22..34 mm pitch)
            with Locations((-14.0, Y_CASTER), (14.0, Y_CASTER)):
                SlotOverall(8.0, M3_CLEAR)

            # Mini Rocker Switch cutout (KCD11 standard 13.5 x 19.2 mm) at rear-left
            with Locations((-28.5, -36.0)):
                RectangleRounded(13.5, 19.2, 1.0)

            # LM2596S Buck Converter mounting holes (43x21 PCB centered at X=+7, Y=-36)
            # Standard 30 x 15 mm hole pattern (all 4 corners for either diagonal)
            for dx in (-15.0, 15.0):
                for dy in (-7.5, 7.5):
                    with Locations((7.0 + dx, -36.0 + dy)):
                        Circle(M3_CLEAR / 2.0)

            # Weight-saving ventilation slots under breadboard (avoids caster & ribs)
            for sx in (-24.0, 0.0, 24.0):
                with Locations((sx, 41.0)):
                    RectangleRounded(16.0, 18.0, 3.0)
            for sx in (-30.0, 30.0):
                with Locations((sx, 64.0)):
                    RectangleRounded(12.0, 14.0, 2.5)

        extrude(amount=DECK_T + RIB_H + 1.0, mode=Mode.SUBTRACT)

        # 4. Precision M3 Countersunk Holes for N20 Motor Mounts (flush under LiPo!)
        motor_hole_locs = []
        for side in (-1, 1):
            cx = side * MOTOR_X_CENTER
            for dx in (-MOTOR_HOLE_DX, MOTOR_HOLE_DX):
                for dy in (-MOTOR_HOLE_DY, MOTOR_HOLE_DY):
                    motor_hole_locs.append((cx + dx, dy))

        with Locations(top_plane):
            with Locations(*motor_hole_locs):
                CounterSinkHole(
                    radius=M3_CLEAR / 2.0,
                    counter_sink_radius=3.1,
                    depth=DECK_T + 1.0,
                    counter_sink_angle=90,
                )

    return chassis.part


def build_motor_mount():
    """
    Bolt-on N20 Micro Metal Gear Motor Clamp (Print 2x).
    Support-free when printed upright along X (tunnel axis vertical!).
    Motor cross-section: 12.0 x 10.0 mm -> pocket: 12.3 x 10.2 mm.
    """
    length = 20.0      # Along motor axis (X)
    flange_w = 26.0    # Across motor (Y): covers holes at Y = ±9.5
    flange_t = 3.5     # Mounting flange thickness
    pocket_w = 12.3    # Y width for 12 mm N20 gearbox
    pocket_h = 10.2    # Z depth for 10 mm N20 gearbox
    wall_t = 2.4       # Side & bottom strap wall thickness
    total_h = pocket_h + wall_t  # 12.6 mm total height

    with BuildPart() as mount:
        with BuildSketch(Plane.YZ):
            with Locations((0, flange_t / 2.0)):
                RectangleRounded(flange_w, flange_t, 0.8)
            with Locations((0, total_h / 2.0)):
                RectangleRounded(pocket_w + 2 * wall_t, total_h, 1.5)
            with Locations((0, pocket_h / 2.0)):
                Rectangle(pocket_w, pocket_h, mode=Mode.SUBTRACT)
        extrude(amount=length / 2.0, both=True)

        with BuildSketch(Plane.XY):
            for dx in (-MOTOR_HOLE_DX, MOTOR_HOLE_DX):
                for dy in (-MOTOR_HOLE_DY, MOTOR_HOLE_DY):
                    with Locations((dx, dy)):
                        Circle(M3_CLEAR / 2.0)
        extrude(amount=flange_t + 2.0, both=True, mode=Mode.SUBTRACT)

    return mount.part


def build_sensor_spacer(height=10.0):
    """
    Cylindrical M3 standoff spacer for TCRT-10RC sensor array (Print 2x).
    10.0 mm height sets TCRT5000 tips to ~8.0 mm above track with 43 mm wheels.
    """
    with BuildPart() as spacer:
        with BuildSketch(Plane.XY):
            Circle(3.8)
            Circle(M3_CLEAR / 2.0, mode=Mode.SUBTRACT)
        extrude(amount=height)
    return spacer.part


def build_caster_shim(height=6.5):
    """
    Optional 6.5 mm front ball-caster shim (Print 1x if caster is 20 mm tall).
    Levels the chassis at 26.5 mm ground clearance to match 43 mm N20 wheels.
    """
    with BuildPart() as shim:
        with BuildSketch(Plane.XY):
            SlotOverall(42.0, 15.0)
            with Locations((-14.0, 0), (14.0, 0)):
                SlotOverall(8.0, M3_CLEAR, mode=Mode.SUBTRACT)
        extrude(amount=height)
    return shim.part


def render_preview(chassis_part, mount_part, spacer_part, shim_part, out_png):
    """Render crisp 4-view CAD engineering preview PNG using matplotlib."""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    def part_to_tris(part, offset=(0, 0, 0), flip_z=False):
        verts, tris = part.tessellate(tolerance=0.25)
        v = np.array([[p.X, p.Y, p.Z] for p in verts], dtype=float)
        if flip_z:
            v[:, 2] = -v[:, 2]
        v[:, 0] += offset[0]
        v[:, 1] += offset[1]
        v[:, 2] += offset[2]
        return v[np.array(tris)]

    fig = plt.figure(figsize=(14, 10), facecolor="#0f172a")
    fig.suptitle(
        "ZAN Tech 10RC PID LFR — 3D Printable Chassis (Support-Free, PLA/PETG)",
        color="white",
        fontsize=15,
        fontweight="bold",
        y=0.97,
    )

    chassis_tris = part_to_tris(chassis_part)
    m_left = part_to_tris(mount_part, offset=(-MOTOR_X_CENTER, 0, 0), flip_z=True)
    m_right = part_to_tris(mount_part, offset=(MOTOR_X_CENTER, 0, 0), flip_z=True)
    sp_l = part_to_tris(spacer_part, offset=(-30.0, Y_SENSOR, -10.0))
    sp_r = part_to_tris(spacer_part, offset=(30.0, Y_SENSOR, -10.0))
    sh = part_to_tris(shim_part, offset=(0.0, Y_CASTER, -6.5))

    views = [
        ("Isometric Top View", 32, -55),
        ("Isometric Bottom View (N20 Mounts & Spacers)", -28, -50),
        ("Side Profile (Ground Clearance & Sensor Height)", 5, 0),
    ]

    for idx, (title, elev, azim) in [(1, views[0]), (2, views[1]), (4, views[2])]:
        ax = fig.add_subplot(2, 2, idx, projection="3d", facecolor="#1e293b")
        ax.set_title(title, color="#e2e8f0", fontsize=11, pad=8)

        for tris, color, edge in [
            (chassis_tris, "#38bdf8", "#0284c7"),
            (m_left, "#f97316", "#c2410c"),
            (m_right, "#f97316", "#c2410c"),
            (sp_l, "#22c55e", "#15803d"),
            (sp_r, "#22c55e", "#15803d"),
            (sh, "#eab308", "#a16207"),
        ]:
            poly = Poly3DCollection(tris, facecolor=color, edgecolor=edge, linewidths=0.12, alpha=0.92)
            ax.add_collection3d(poly)

        ax.set_xlim(-75, 75)
        ax.set_ylim(-60, 115)
        ax.set_zlim(-25, 25)
        ax.set_box_aspect([150, 175, 50])
        ax.view_init(elev=elev, azim=azim)
        ax.set_xlabel("X (mm)", color="#94a3b8", fontsize=8)
        ax.set_ylabel("Y (mm)", color="#94a3b8", fontsize=8)
        ax.set_zlabel("Z (mm)", color="#94a3b8", fontsize=8)
        ax.tick_params(colors="#94a3b8", labelsize=7)
        ax.xaxis.pane.fill = False
        ax.yaxis.pane.fill = False
        ax.zaxis.pane.fill = False

    # Panel 3: Clean Annotated 2D Top-Down Component Blueprint
    from matplotlib.patches import Rectangle as MplRect, Polygon as MplPoly
    ax2 = fig.add_subplot(2, 2, 3, facecolor="#1e293b")
    ax2.set_title("2D Top Layout & Exact Dimensions (mm)", color="#e2e8f0", fontsize=11, pad=8)
    outline = [
        (-40, -49), (40, -49), (40, 22), (48, 27), (48, 80), (53, 85),
        (53, 104), (-53, 104), (-53, 85), (-48, 80), (-48, 27), (-40, 22),
    ]
    ax2.add_patch(MplPoly(outline, closed=True, facecolor="#0ea5e9", alpha=0.22, edgecolor="#38bdf8", lw=2))
    # Wheels (43 x 19 mm at X=±53)
    for sx in (-1, 1):
        ax2.add_patch(MplRect((sx * 53 - 9.5, -21.5), 19, 43, facecolor="#334155", edgecolor="#94a3b8", lw=1.5))
    # Component footprints
    ax2.add_patch(MplRect((-52, 84), 104, 20, facecolor="#22c55e", alpha=0.28, edgecolor="#22c55e", lw=1.5))
    ax2.text(0, 94, "TCRT-10RC (104x20)", color="#86efac", ha="center", va="center", fontsize=8, fontweight="bold")
    ax2.add_patch(MplRect((-41, 24), 82, 55, facecolor="#a855f7", alpha=0.22, edgecolor="#c084fc", lw=1.5))
    ax2.text(0, 51, "400-pt Breadboard\n(Nano + TB6612FNG)", color="#e9d5ff", ha="center", va="center", fontsize=8, fontweight="bold")
    ax2.add_patch(MplRect((-37, -18), 74, 36, facecolor="#ef4444", alpha=0.25, edgecolor="#f87171", lw=1.5))
    ax2.text(0, 0, "3S 1100mAh LiPo\n(Centered on Axle Y=0)", color="#fecaca", ha="center", va="center", fontsize=8, fontweight="bold")
    ax2.add_patch(MplRect((-14.5, -46.5), 43, 21, facecolor="#f59e0b", alpha=0.25, edgecolor="#fbbf24", lw=1.5))
    ax2.text(7, -36, "LM2596S", color="#fde68a", ha="center", va="center", fontsize=7.5, fontweight="bold")
    ax2.add_patch(MplRect((-35.2, -45.6), 13.5, 19.2, facecolor="#ec4899", alpha=0.3, edgecolor="#f472b6", lw=1.5))
    ax2.text(-28.5, -36, "SW", color="#fbcfe8", ha="center", va="center", fontsize=7.5, fontweight="bold")
    # Dimension annotations
    ax2.axhline(0, color="#fb923c", ls="--", lw=1, alpha=0.7)
    ax2.annotate("", xy=(68, 94), xytext=(68, 0), arrowprops=dict(arrowstyle="<->", color="#22c55e", lw=1.3))
    ax2.text(71, 47, "94 mm\nAxle->IR", color="#86efac", va="center", fontsize=8)
    ax2.annotate("", xy=(-53, -56), xytext=(53, -56), arrowprops=dict(arrowstyle="<->", color="#38bdf8", lw=1.3))
    ax2.text(0, -63, "106 mm Wheel Track (126 mm Total)", color="#7dd3fc", ha="center", fontsize=8)
    ax2.set_xlim(-78, 92)
    ax2.set_ylim(-70, 114)
    ax2.set_aspect("equal")
    ax2.set_xlabel("X (mm)", color="#94a3b8", fontsize=8)
    ax2.set_ylabel("Y (mm)", color="#94a3b8", fontsize=8)
    ax2.tick_params(colors="#94a3b8", labelsize=7)
    ax2.grid(True, color="#334155", alpha=0.4)

    # Legend note at bottom
    fig.text(
        0.5,
        0.015,
        "Blue: Main Chassis (153 x 106 mm, 3.5 mm deck, ~24g PLA) | Orange: N20 Motor Mounts (2x) | Green: 10 mm Sensor Spacers (2x) | Yellow: 6.5 mm Caster Shim (1x)",
        ha="center",
        color="#cbd5e1",
        fontsize=10,
    )

    plt.tight_layout(rect=[0, 0.04, 1, 0.94])
    plt.savefig(out_png, dpi=180, facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    print("Building ZAN Tech LFR Chassis parts...")
    chassis = build_chassis()
    motor_mount = build_motor_mount()
    sensor_spacer = build_sensor_spacer(10.0)
    caster_shim = build_caster_shim(6.5)

    parts = [
        ("zantech_lfr_chassis", chassis),
        ("zantech_lfr_motor_mount", motor_mount),
        ("zantech_lfr_sensor_spacer_10mm", sensor_spacer),
        ("zantech_lfr_caster_shim_6.5mm", caster_shim),
    ]

    for name, part in parts:
        stl_path = os.path.join(OUT_DIR, f"{name}.stl")
        step_path = os.path.join(OUT_DIR, f"{name}.step")
        export_stl(part, stl_path)
        export_step(part, step_path)
        bb = part.bounding_box()
        vol_cm3 = part.volume / 1000.0
        est_pla_g = vol_cm3 * 1.24 * 0.45  # ~25% infill + 3 walls effective density
        print(
            f"  Exported {name}: "
            f"{bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm | "
            f"vol={vol_cm3:.1f} cm3 (~{est_pla_g:.1f} g PLA)"
        )

    preview_path = os.path.join(DOC_DIR, "chassis-3d-preview.png")
    render_preview(chassis, motor_mount, sensor_spacer, caster_shim, preview_path)
    print(f"Rendered 3D preview: {preview_path}")


if __name__ == "__main__":
    main()
