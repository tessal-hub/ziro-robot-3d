# -*- coding: utf-8 -*-
"""
ZIRO Companion Robot - Complete Parametric FreeCAD 1.1 B-Rep CAD Builder
Run with:
  "C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe" E:\p_inovation\cad_3d\build_ziro_cad.py

Coordinate contract (mm):
  +X Forward, +Y Left, +Z Up, Ground plane Z = 0, Total height ~648 mm
"""

import os
import sys
import json
import math
import traceback

import FreeCAD as App
import Part
import Mesh
import MeshPart

# ---------------------------------------------------------------------------
# Output directories
# ---------------------------------------------------------------------------
ROOT_DIR = r"E:\p_inovation\cad_3d"
MESH_ASM_DIR = os.path.join(ROOT_DIR, "meshes", "assembled")
MESH_EXP_DIR = os.path.join(ROOT_DIR, "meshes", "exploded")
FCSTD_PATH = os.path.join(ROOT_DIR, "ZIRO_Complete_Assembly.FCStd")
STEP_PATH = os.path.join(ROOT_DIR, "ZIRO_Complete_Assembly.step")
OFFSETS_JSON = os.path.join(ROOT_DIR, "meshes", "exploded_offsets.json")
REPORT_JSON = os.path.join(ROOT_DIR, "cad_audit_report.json")

os.makedirs(MESH_ASM_DIR, exist_ok=True)
os.makedirs(MESH_EXP_DIR, exist_ok=True)

# ---------------------------------------------------------------------------
# Parametric Design Constants (mm)
# ---------------------------------------------------------------------------
# Wheels & Tires
WHEEL_Y = 158.0            # symmetric ±Y
WHEEL_X = 0.0
WHEEL_Z = 70.0             # OD 140 => bottom Z = 0.000
TIRE_OD = 140.0
TIRE_R = TIRE_OD / 2.0     # 70.0
TIRE_W = 34.0              # Y span ±141..±175
HUBCAP_OD = 98.0
HUBCAP_R = HUBCAP_OD / 2.0 # 49.0

# QDD Motors (coaxial with wheel axle)
QDD_OD = 82.0
QDD_R = QDD_OD / 2.0       # 41.0
QDD_Y_IN = 122.0
QDD_Y_OUT = 164.0          # 42.0 mm total axial stack (122..141 main flange, 141..164 planetary + output)

# V-Link Legs
HIP_X, HIP_Z = 0.0, 365.0
KNEE_X, KNEE_Z = -82.0, 218.0
HIP_DRUM_OD = 76.0         # R=38
KNEE_DRUM_OD = 58.0        # R=29

UPPER_LEG_W = 44.0
UPPER_LEG_T = 22.0
UPPER_LEG_Y_IN = 127.0     # clears body side Y=125 by 2 mm
LOWER_LEG_W = 40.0
LOWER_LEG_T = 20.0
LOWER_LEG_Y_IN = 115.0     # clears tire inner face Y=141 by 6 mm (115..135)

# Main Body Shell
BODY_X_MIN, BODY_X_MAX = -120.0, 120.0   # depth 240 mm
BODY_Y_MIN, BODY_Y_MAX = -125.0, 125.0   # width 250 mm
BODY_Z_MIN, BODY_Z_MAX = 300.0, 605.0    # height 305 mm
BODY_Z_MID = 0.5 * (BODY_Z_MIN + BODY_Z_MAX)  # 452.5 mm
BODY_WALL = 3.5

# Front Bezel & Features
BEZEL_W = 206.0            # Y = -103..+103
BEZEL_H = 246.0            # Z = 329.5..575.5
BEZEL_R = 44.0
CAM_TOP_Z = 548.0
LCD_W = 156.0
LCD_H = 104.0              # Z = 408..512 (center 460)
LCD_Z = 460.0
SLOT_W = 96.0
SLOT_H = 22.0              # Z = 352..374 (center 363)
SLOT_Z = 363.0

# Rear Service Cover & Features
REAR_W = 196.0             # Y = -98..+98
REAR_H = 238.0             # Z = 333.5..571.5
REAR_R = 42.0
GRILL_OD = 92.0
GRILL_Z = 515.0
PWR_OD = 24.0
PWR_Z = 428.0
IO_Z = 374.0

# LiDAR Turret
LIDAR_Z_BASE = 605.0
LIDAR_Z_TOP = 648.0        # height 43 mm
LIDAR_OD = 96.0
LIDAR_R = LIDAR_OD / 2.0   # 48.0
SLIT_Z0, SLIT_Z1 = 618.0, 636.0

# RGB colors for STEP AP214/AP242 (0..1 floats)
COLORS = {
    "shell_red":            (0.85, 0.14, 0.14),
    "bezel_white":          (0.96, 0.96, 0.97),
    "rear_white":           (0.96, 0.96, 0.97),
    "legs_white":           (0.95, 0.96, 0.97),
    "joints_gunmetal":      (0.20, 0.22, 0.25),
    "tires_rubber":         (0.11, 0.12, 0.13),
    "rims_white":           (0.96, 0.96, 0.97),
    "screen_glass":         (0.05, 0.06, 0.08),
    "screen_eyes_emissive": (1.00, 1.00, 1.00),
    "lidar_black":          (0.10, 0.11, 0.13),
    "lidar_rotor":          (0.25, 0.27, 0.30),
    "metal_accents":        (0.76, 0.78, 0.81),
    "killswitch_red":       (0.88, 0.12, 0.12),
    "internal_chassis":     (0.68, 0.71, 0.75),
    "internal_battery":     (0.12, 0.35, 0.66),
    "internal_pcb_stm32":   (0.06, 0.42, 0.28),
    "internal_rpi5":        (0.18, 0.38, 0.30),
    "internal_speaker":     (0.16, 0.17, 0.20),
    "internal_qdd_motors":  (0.18, 0.20, 0.23),
}

# ---------------------------------------------------------------------------
# Geometry Helpers (OpenCASCADE / FreeCAD Part)
# ---------------------------------------------------------------------------
def V(x, y, z):
    return App.Vector(float(x), float(y), float(z))


def rounded_rect_wire_yz(y_half, z_half, radius, x_pos=0.0, z_center=0.0):
    """Create a closed rounded-rectangle Wire lying in the YZ plane at X=x_pos."""
    r = min(radius, y_half - 0.1, z_half - 0.1)
    y0, y1 = -y_half, y_half
    z0, z1 = z_center - z_half, z_center + z_half
    c = r * (1.0 - math.sqrt(0.5))

    p_tr_1 = V(x_pos, y1 - r, z1)
    p_tr_m = V(x_pos, y1 - c, z1 - c)
    p_tr_2 = V(x_pos, y1, z1 - r)

    p_br_1 = V(x_pos, y1, z0 + r)
    p_br_m = V(x_pos, y1 - c, z0 + c)
    p_br_2 = V(x_pos, y1 - r, z0)

    p_bl_1 = V(x_pos, y0 + r, z0)
    p_bl_m = V(x_pos, y0 + c, z0 + c)
    p_bl_2 = V(x_pos, y0, z0 + r)

    p_tl_1 = V(x_pos, y0, z1 - r)
    p_tl_m = V(x_pos, y0 + c, z1 - c)
    p_tl_2 = V(x_pos, y0 + r, z1)

    edges = [
        Part.makeLine(p_tr_2, p_br_1),
        Part.Arc(p_br_1, p_br_m, p_br_2).toShape(),
        Part.makeLine(p_br_2, p_bl_1),
        Part.Arc(p_bl_1, p_bl_m, p_bl_2).toShape(),
        Part.makeLine(p_bl_2, p_tl_1),
        Part.Arc(p_tl_1, p_tl_m, p_tl_2).toShape(),
        Part.makeLine(p_tl_2, p_tr_1),
        Part.Arc(p_tr_1, p_tr_m, p_tr_2).toShape(),
    ]
    return Part.Wire(edges)


def rounded_rect_prism_x(x_min, x_max, width_y, height_z, radius, z_center=0.0):
    """Extrude a rounded rectangle in YZ plane from x_min to x_max."""
    w = rounded_rect_wire_yz(width_y / 2.0, height_z / 2.0, radius, x_pos=x_min, z_center=z_center)
    f = Part.Face(w)
    return f.extrude(V(x_max - x_min, 0.0, 0.0))


def rounded_rect_wire_xy(x_half, y_half, radius, z_pos=0.0, x_center=0.0, y_center=0.0):
    """Create a closed rounded-rectangle Wire in XY plane at Z=z_pos."""
    r = min(radius, x_half - 0.1, y_half - 0.1)
    x0, x1 = x_center - x_half, x_center + x_half
    y0, y1 = y_center - y_half, y_center + y_half
    c = r * (1.0 - math.sqrt(0.5))

    p_tr_1 = V(x1 - r, y1, z_pos)
    p_tr_m = V(x1 - c, y1 - c, z_pos)
    p_tr_2 = V(x1, y1 - r, z_pos)

    p_br_1 = V(x1, y0 + r, z_pos)
    p_br_m = V(x1 - c, y0 + c, z_pos)
    p_br_2 = V(x1 - r, y0, z_pos)

    p_bl_1 = V(x0 + r, y0, z_pos)
    p_bl_m = V(x0 + c, y0 + c, z_pos)
    p_bl_2 = V(x0, y0 + r, z_pos)

    p_tl_1 = V(x0, y1 - r, z_pos)
    p_tl_m = V(x0 + c, y1 - c, z_pos)
    p_tl_2 = V(x0 + r, y1, z_pos)

    edges = [
        Part.makeLine(p_tr_2, p_br_1),
        Part.Arc(p_br_1, p_br_m, p_br_2).toShape(),
        Part.makeLine(p_br_2, p_bl_1),
        Part.Arc(p_bl_1, p_bl_m, p_bl_2).toShape(),
        Part.makeLine(p_bl_2, p_tl_1),
        Part.Arc(p_tl_1, p_tl_m, p_tl_2).toShape(),
        Part.makeLine(p_tl_2, p_tr_1),
        Part.Arc(p_tr_1, p_tr_m, p_tr_2).toShape(),
    ]
    return Part.Wire(edges)


def rounded_rect_prism_z(z_min, z_max, len_x, width_y, radius, x_center=0.0, y_center=0.0):
    w = rounded_rect_wire_xy(len_x / 2.0, width_y / 2.0, radius, z_pos=z_min, x_center=x_center, y_center=y_center)
    return Part.Face(w).extrude(V(0.0, 0.0, z_max - z_min))


def lofted_rounded_body(x_min, x_max, width_y, height_z, r_yz, r_front, r_back, z_center=0.0):
    """Build a friendly pillow-rounded enclosure via multi-section ruled/smooth loft."""
    # Sample quarter-circle transitions along X at front and rear edges for smooth R32..R40 blending
    def make_slice(x, inset):
        wy = max(2.0, width_y / 2.0 - inset)
        hz = max(2.0, height_z / 2.0 - inset)
        rr = max(1.0, min(r_yz - inset * 0.45, wy - 0.5, hz - 0.5))
        return rounded_rect_wire_yz(wy, hz, rr, x_pos=x, z_center=z_center)

    sections = []
    # Rear curve from x_min to x_min + r_back
    n_arc = 7
    for i in range(n_arc + 1):
        ang = (math.pi / 2.0) * (i / n_arc)  # 0 at rear flat face -> pi/2 at side tangent
        x = x_min + r_back * (1.0 - math.cos(ang))
        inset = r_back * (1.0 - math.sin(ang))
        # Clamp tiny lip so pole never collapses
        inset = min(inset, r_back - 0.25)
        sections.append(make_slice(x, inset))

    # Mid straight body span
    mid_x = 0.5 * ((x_min + r_back) + (x_max - r_front))
    sections.append(make_slice(mid_x, 0.0))

    # Front curve from x_max - r_front to x_max
    for i in range(n_arc + 1):
        ang = (math.pi / 2.0) * (1.0 - i / n_arc)  # pi/2 -> 0
        x = x_max - r_front * (1.0 - math.cos(ang))
        inset = r_front * (1.0 - math.sin(ang))
        inset = min(inset, r_front - 0.25)
        sections.append(make_slice(x, inset))

    loft = Part.makeLoft(sections, True, False)
    return loft


def make_cyl_y(x, z, y0, y1, radius):
    """Cylinder aligned along +Y from y0 to y1."""
    if y1 < y0:
        y0, y1 = y1, y0
    return Part.makeCylinder(radius, y1 - y0, V(x, y0, z), V(0, 1, 0))


def make_cyl_x(y, z, x0, x1, radius):
    """Cylinder aligned along +X from x0 to x1."""
    if x1 < x0:
        x0, x1 = x1, x0
    return Part.makeCylinder(radius, x1 - x0, V(x0, y, z), V(1, 0, 0))


def make_cyl_z(x, y, z0, z1, radius):
    """Cylinder aligned along +Z from z0 to z1."""
    if z1 < z0:
        z0, z1 = z1, z0
    return Part.makeCylinder(radius, z1 - z0, V(x, y, z0), V(0, 0, 1))


def make_box_center(cx, cy, cz, sx, sy, sz):
    return Part.makeBox(sx, sy, sz, V(cx - sx / 2.0, cy - sy / 2.0, cz - sz / 2.0))


def make_revolve_y(profile_pts_ry, x_center, z_center, y_offset=0.0):
    """Revolve a closed 2D profile [(r, y), ...] around axis parallel to Y through (x_center, *, z_center)."""
    pts = [V(x_center + r, y_offset + y, z_center) for (r, y) in profile_pts_ry]
    pts.append(pts[0])
    wire = Part.makePolygon(pts)
    face = Part.Face(wire)
    return face.revolve(V(x_center, y_offset, z_center), V(0, 1, 0), 360.0)


def make_stadium_bar_y(x0, z0, x1, z1, w0, w1, y0, y1):
    """Create a tapered rounded-end link bar in XZ plane extruded along Y from y0 to y1."""
    dx = x1 - x0
    dz = z1 - z0
    L = math.hypot(dx, dz)
    ux, uz = dx / L, dz / L
    nx, nz = -uz, ux  # perpendicular in XZ

    r0 = w0 / 2.0
    r1 = w1 / 2.0

    # Tangent offset angle for unequal radii
    sin_a = max(-0.99, min(0.99, (r0 - r1) / L))
    cos_a = math.sqrt(1.0 - sin_a * sin_a)

    # Tangent vectors
    p0_top = V(x0 + r0 * (nx * cos_a + ux * sin_a), y0, z0 + r0 * (nz * cos_a + uz * sin_a))
    p1_top = V(x1 + r1 * (nx * cos_a + ux * sin_a), y0, z1 + r1 * (nz * cos_a + uz * sin_a))
    p1_end = V(x1 + r1 * ux, y0, z1 + r1 * uz)
    p1_bot = V(x1 + r1 * (-nx * cos_a + ux * sin_a), y0, z1 + r1 * (-nz * cos_a + uz * sin_a))
    p0_bot = V(x0 + r0 * (-nx * cos_a + ux * sin_a), y0, z0 + r0 * (-nz * cos_a + uz * sin_a))
    p0_end = V(x0 - r0 * ux, y0, z0 - r0 * uz)

    edges = [
        Part.makeLine(p0_top, p1_top),
        Part.Arc(p1_top, p1_end, p1_bot).toShape(),
        Part.makeLine(p1_bot, p0_bot),
        Part.Arc(p0_bot, p0_end, p0_top).toShape(),
    ]
    face = Part.Face(Part.Wire(edges))
    return face.extrude(V(0.0, y1 - y0, 0.0))


def make_arc_stroke_yz(cy, cz, radius, stroke_w, ang_start_deg, ang_end_deg, x0, x1):
    """Create a crisp curved capsule stroke in YZ plane extruded from x0 to x1."""
    n = 16
    ro = radius + stroke_w / 2.0
    ri = radius - stroke_w / 2.0
    rc = stroke_w / 2.0

    a0 = math.radians(ang_start_deg)
    a1 = math.radians(ang_end_deg)

    def pt(r, a):
        return V(x0, cy + r * math.cos(a), cz + r * math.sin(a))

    # Outer arc edge
    outer_pts = [pt(ro, a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    inner_pts = [pt(ri, a1 + (a0 - a1) * i / n) for i in range(n + 1)]

    # Rounded end caps
    dir_end = 1.0 if a1 > a0 else -1.0
    cap1_mid = V(
        x0,
        cy + radius * math.cos(a1) - rc * dir_end * math.sin(a1),
        cz + radius * math.sin(a1) + rc * dir_end * math.cos(a1),
    )
    cap0_mid = V(
        x0,
        cy + radius * math.cos(a0) + rc * dir_end * math.sin(a0),
        cz + radius * math.sin(a0) - rc * dir_end * math.cos(a0),
    )

    edges = [
        Part.BSplineCurve(outer_pts).toShape(),
        Part.Arc(outer_pts[-1], cap1_mid, inner_pts[0]).toShape(),
        Part.BSplineCurve(inner_pts).toShape(),
        Part.Arc(inner_pts[-1], cap0_mid, outer_pts[0]).toShape(),
    ]
    wire = Part.Wire(edges)
    face = Part.Face(wire)
    return face.extrude(V(x1 - x0, 0.0, 0.0))


def safe_fuse(shapes):
    shapes = [s for s in shapes if s is not None and not s.isNull()]
    if not shapes:
        return None
    if len(shapes) == 1:
        return shapes[0]
    acc = shapes[0]
    for s in shapes[1:]:
        acc = acc.fuse(s)
    try:
        acc = acc.removeSplitter()
    except Exception:
        pass
    return acc


def safe_fillet_all(shape, radius, edge_filter=None):
    try:
        edges = shape.Edges if edge_filter is None else [e for e in shape.Edges if edge_filter(e)]
        if not edges:
            return shape
        return shape.makeFillet(radius, edges)
    except Exception as ex:
        print(f"  [warn] fillet r={radius} skipped: {ex}")
        return shape


def safe_chamfer_all(shape, dist, edge_filter=None):
    try:
        edges = shape.Edges if edge_filter is None else [e for e in shape.Edges if edge_filter(e)]
        if not edges:
            return shape
        return shape.makeChamfer(dist, edges)
    except Exception as ex:
        print(f"  [warn] chamfer d={dist} skipped: {ex}")
        return shape


def make_compound(shapes):
    valid = [s for s in shapes if s is not None and not s.isNull()]
    return Part.makeCompound(valid)


def translate_shape(shape, vec):
    cp = shape.copy()
    cp.translate(V(vec[0], vec[1], vec[2]))
    return cp


# ---------------------------------------------------------------------------
# Sub-Assembly Builders (each returns list of (shape, explode_vec))
# ---------------------------------------------------------------------------
def build_tires_and_rims():
    """Tires (tires_rubber), inner rims (joints_gunmetal), outer white hubcaps (rims_white)."""
    tires = []
    rims_dark = []
    hubcaps_white = []

    for side in (1.0, -1.0):
        yc = side * WHEEL_Y
        y_in = -TIRE_W / 2.0
        y_out = TIRE_W / 2.0

        # Tire revolved profile around Y axis with 5 circumferential tread grooves + crowned shoulders
        # Profile coordinates (r, y_rel)
        prof = [
            (48.0, y_in + 1.5),
            (51.0, y_in + 0.3),
            (57.0, y_in),
            (63.5, y_in + 1.0),
            (67.2, y_in + 3.2),
            (69.3, y_in + 5.2),
        ]
        # Outer tread face from y_in+5.2 to y_out-5.2 with 5 crisp grooves
        tread_y0 = y_in + 5.5
        tread_y1 = y_out - 5.5
        n_grooves = 5
        span = tread_y1 - tread_y0
        for g in range(n_grooves):
            gy = tread_y0 + span * (g + 0.5) / n_grooves
            gw = 1.6
            prof.extend([
                (70.0, gy - gw / 2.0 - 0.3),
                (67.4, gy - gw / 2.0 + 0.15),
                (67.4, gy + gw / 2.0 - 0.15),
                (70.0, gy + gw / 2.0 + 0.3),
            ])
        prof.extend([
            (69.3, y_out - 5.2),
            (67.2, y_out - 3.2),
            (63.5, y_out - 1.0),
            (57.0, y_out),
            (51.0, y_out - 0.3),
            (48.0, y_out - 1.5),
            (47.8, y_out - 4.0),
            (52.0, y_out - 6.0),
            (52.0, y_in + 6.0),
            (47.8, y_in + 4.0),
        ])
        tire = make_revolve_y(prof, WHEEL_X, WHEEL_Z, y_offset=yc)
        # Ensure orientation symmetric: profile is symmetric in y anyway!
        tires.append((tire, (0.0, side * 145.0, 0.0)))

        # Dark grey inner rim barrel + lip + 6-spoke inner flange
        rim_prof = [
            (45.5, -14.5),
            (52.0, -14.5),
            (52.0, -12.0),
            (48.0, -12.0),
            (48.0, 12.0),
            (52.0, 12.0),
            (52.0, 15.2),
            (49.2, 15.8),
            (45.5, 14.0),
        ]
        # Flip rim lip side so recessed lip sits on outer side (+side)
        if side < 0:
            rim_prof = [(r, -yr) for (r, yr) in rim_prof]
            rim_prof.reverse()
        rim = make_revolve_y(rim_prof, WHEEL_X, WHEEL_Z, y_offset=yc)

        # 6 inner spokes tying barrel (R=46) to QDD output flange (R=26..34)
        spoke_y0 = yc + side * (-5.0)
        spoke_y1 = yc + side * (2.0)
        spokes = [make_cyl_y(WHEEL_X, WHEEL_Z, spoke_y0, spoke_y1, 30.0)]
        for k in range(6):
            ang = math.radians(k * 60.0 + 15.0)
            bar = make_box_center(0, 0, 0, 26.0, abs(spoke_y1 - spoke_y0), 9.0)
            bar.translate(V(34.0, 0.5 * (spoke_y0 + spoke_y1), 0.0))
            bar.rotate(V(0, 0, 0), V(0, 1, 0), math.degrees(ang))
            bar.translate(V(WHEEL_X, 0.0, WHEEL_Z))
            spokes.append(bar)
        rim_full = safe_fuse([rim] + spokes)
        # Bore center axle hole R=12
        rim_full = rim_full.cut(make_cyl_y(WHEEL_X, WHEEL_Z, yc - 20.0, yc + 20.0, 11.0))
        rims_dark.append((rim_full, (0.0, side * 125.0, 0.0)))

        # Outer Satin White Hubcap (OD 98 mm, R=49 mm, convex outer dome + recessed ring groove)
        cap_prof = [
            (0.01, 4.0),
            (46.0, 4.0),
            (48.8, 6.2),
            (48.8, 12.2),
            (46.0, 14.8),
            (38.0, 15.6),
            (36.0, 14.2),   # crisp recessed groove separating outer rim ring & inner dome
            (33.8, 14.2),
            (32.5, 16.0),
            (22.0, 17.5),
            (10.0, 18.2),
            (0.01, 18.4),
        ]
        if side < 0:
            cap_prof = [(r, -yr) for (r, yr) in cap_prof]
            cap_prof.reverse()
        hubcap = make_revolve_y(cap_prof, WHEEL_X, WHEEL_Z, y_offset=yc)
        hubcaps_white.append((hubcap, (0.0, side * 195.0, 0.0)))

    return tires, rims_dark, hubcaps_white


def build_qdd_motors():
    """QDD coaxial wheel actuators (OD 82 mm x 42 mm) + M3 fastener bolts."""
    motors = []
    bolts = []

    for side in (1.0, -1.0):
        y0 = side * QDD_Y_IN       # ±122
        y1 = side * (QDD_Y_IN + 19.0)  # ±141 (main motor stator housing OD 82)
        y2 = side * (QDD_Y_IN + 30.0)  # ±152 (planetary step OD 76)
        y3 = side * QDD_Y_OUT      # ±164 (output flange OD 68)

        main_drum = make_cyl_y(WHEEL_X, WHEEL_Z, y0, y1, QDD_R)
        # Cooling / machining groove ring
        groove_y = side * (QDD_Y_IN + 7.5)
        g_cut = make_cyl_y(WHEEL_X, WHEEL_Z, groove_y - 1.2, groove_y + 1.2, QDD_R + 1.0)
        g_in = make_cyl_y(WHEEL_X, WHEEL_Z, groove_y - 1.5, groove_y + 1.5, QDD_R - 2.0)
        main_drum = main_drum.cut(g_cut.cut(g_in))

        step1 = make_cyl_y(WHEEL_X, WHEEL_Z, y1, y2, 37.5)
        step2 = make_cyl_y(WHEEL_X, WHEEL_Z, y2, y3, 33.5)
        inner_pilot = make_cyl_y(WHEEL_X, WHEEL_Z, side * 116.0, y0, 26.0)
        motor = safe_fuse([inner_pilot, main_drum, step1, step2])

        # Center hollow wire bore / encoder recess
        motor = motor.cut(make_cyl_y(WHEEL_X, WHEEL_Z, side * 114.0, side * 166.0, 9.0))

        # 8× M3 fastener counterbore bosses on planetary outer face (BCD 68 mm) & 8 inner face
        for k in range(8):
            ang = math.radians(k * 45.0)
            bx = WHEEL_X + 32.0 * math.cos(ang)
            bz = WHEEL_Z + 32.0 * math.sin(ang)
            motor = motor.cut(make_cyl_y(bx, bz, y1 - side * 4.0, y1 + side * 2.0, 2.2))
            # Silver M3 SHCS cap
            b = make_cyl_y(bx, bz, y1 - side * 0.5, y1 + side * 2.6, 2.0)
            bolts.append((b, (0.0, side * 95.0, 0.0)))

            # 6 outer hub flange bolts
            if k < 6:
                ang2 = math.radians(k * 60.0)
                bx2 = WHEEL_X + 24.0 * math.cos(ang2)
                bz2 = WHEEL_Z + 24.0 * math.sin(ang2)
                b2 = make_cyl_y(bx2, bz2, y3 - side * 0.5, y3 + side * 2.5, 2.2)
                bolts.append((b2, (0.0, side * 105.0, 0.0)))

        motors.append((motor, (0.0, side * 88.0, 0.0)))

    return motors, bolts


def build_legs_and_joints():
    """V-link legs (legs_white), hip & knee joint drums (joints_gunmetal), pivot bolts (metal_accents)."""
    legs = []
    joints = []
    bolts = []

    for side in (1.0, -1.0):
        # --- Hip Joint Drum (OD 76 mm, centered (0, *, 365)) ---
        # Inner body socket + servo flange entering body side wall (Y=±125)
        hip_in = make_cyl_y(HIP_X, HIP_Z, side * 110.0, side * 127.0, 35.0)
        # Sculpted gunmetal teardrop fairing collar blending smoothly into body side
        hip_main = make_cyl_y(HIP_X, HIP_Z, side * 125.0, side * 150.0, HIP_DRUM_OD / 2.0)
        hip_cap = make_cyl_y(HIP_X, HIP_Z, side * 150.0, side * 154.5, 32.0)
        hip_ring = make_cyl_y(HIP_X, HIP_Z, side * 154.5, side * 156.5, 24.0)
        hip_drum = safe_fuse([hip_in, hip_main, hip_cap, hip_ring])
        # Chamfered recessed groove on outer face
        hip_drum = hip_drum.cut(make_cyl_y(HIP_X, HIP_Z, side * 153.5, side * 158.0, 12.0))
        # Subtle circumferential step groove
        hip_drum = hip_drum.cut(
            make_cyl_y(HIP_X, HIP_Z, side * 147.0, side * 149.2, 40.0).cut(
                make_cyl_y(HIP_X, HIP_Z, side * 146.0, side * 150.2, 35.5)
            )
        )
        # Center pivot cap bolt
        bolts.append((make_cyl_y(HIP_X, HIP_Z, side * 151.0, side * 156.0, 8.5), (0.0, side * 52.0, 0.0)))
        for k in range(6):
            a = math.radians(k * 60.0)
            bx = HIP_X + 19.0 * math.cos(a)
            bz = HIP_Z + 19.0 * math.sin(a)
            bolts.append((make_cyl_y(bx, bz, side * 154.5, side * 157.0, 1.8), (0.0, side * 52.0, 0.0)))

        # --- Knee Joint Drum (OD 58 mm, centered (-82, *, 218)) ---
        knee_in_cap = make_cyl_y(KNEE_X, KNEE_Z, side * 111.0, side * 115.5, 24.5)
        knee_main = make_cyl_y(KNEE_X, KNEE_Z, side * 115.0, side * 151.0, KNEE_DRUM_OD / 2.0)
        knee_out_cap = make_cyl_y(KNEE_X, KNEE_Z, side * 151.0, side * 154.5, 24.0)
        knee_drum = safe_fuse([knee_in_cap, knee_main, knee_out_cap])
        # Outer recess for pivot bolt
        knee_drum = knee_drum.cut(make_cyl_y(KNEE_X, KNEE_Z, side * 151.5, side * 156.0, 9.5))
        # M4/M6 pivot cap bolt
        bolts.append((make_cyl_y(KNEE_X, KNEE_Z, side * 150.5, side * 155.0, 7.0), (0.0, side * 58.0, 0.0)))
        # Inner collar ring around wheel axle cuff
        axle_ring = make_cyl_y(WHEEL_X, WHEEL_Z, side * 114.0, side * 124.0, 32.0)
        joints.append((safe_fuse([hip_drum, knee_drum, axle_ring]), (0.0, side * 48.0, 0.0)))

        # --- Upper Leg Link (satin white): Hip (0, 365) -> Knee (-82, 218) ---
        uy0 = side * UPPER_LEG_Y_IN
        uy1 = side * (UPPER_LEG_Y_IN + UPPER_LEG_T)
        upper_bar = make_stadium_bar_y(HIP_X, HIP_Z, KNEE_X, KNEE_Z, 52.0, 44.0, uy0, uy1)
        # Round outer edges with subtle fillet (skip problematic tiny edges gracefully)
        upper_bar = safe_fillet_all(
            upper_bar, 3.2,
            lambda e: abs(e.CenterOfMass.y - uy1) < 0.5 or abs(e.CenterOfMass.y - uy0) < 0.5
        )
        # Sculpted inset oval flange slot on outer face for industrial crispness
        slot_bar = make_stadium_bar_y(
            HIP_X + (-82.0) * 0.25, HIP_Z + (-147.0) * 0.25,
            HIP_X + (-82.0) * 0.76, HIP_Z + (-147.0) * 0.76,
            18.0, 14.0, uy1 - side * 2.0, uy1 + side * 0.5
        )
        upper_bar = upper_bar.cut(slot_bar)
        # Hip and knee boss clearance bores
        upper_bar = upper_bar.cut(make_cyl_y(HIP_X, HIP_Z, uy0 - side * 1.0, uy1 + side * 1.0, 18.0))
        upper_bar = upper_bar.cut(make_cyl_y(KNEE_X, KNEE_Z, uy0 - side * 1.0, uy1 + side * 1.0, 14.5))
        # Collar flange wrapping hip/knee slightly
        hip_collar = make_cyl_y(HIP_X, HIP_Z, side * 126.5, side * 149.5, 27.5).cut(
            make_cyl_y(HIP_X, HIP_Z, side * 125.0, side * 151.0, 20.0)
        )
        upper_bar = safe_fuse([upper_bar, hip_collar])

        # --- Lower Leg Link (satin white): Knee (-82, 218) -> Wheel Axle (0, 70) ---
        ly0 = side * LOWER_LEG_Y_IN       # ±115
        ly1 = side * (LOWER_LEG_Y_IN + LOWER_LEG_T)  # ±135 (clears tire ±141 by 6 mm!)
        lower_bar = make_stadium_bar_y(KNEE_X, KNEE_Z, WHEEL_X, WHEEL_Z, 44.0, 56.0, ly0, ly1)
        lower_bar = safe_fillet_all(
            lower_bar, 2.8,
            lambda e: abs(e.CenterOfMass.y - ly1) < 0.5 or abs(e.CenterOfMass.y - ly0) < 0.5
        )
        # Axle cuff boss mating flush into QDD inner mounting flange (Y=±122)
        axle_cuff = make_cyl_y(WHEEL_X, WHEEL_Z, side * 114.0, side * 136.0, 34.0)
        lower_bar = safe_fuse([lower_bar, axle_cuff])
        # Subtle weight-relief groove on outer face of lower leg
        lslot = make_stadium_bar_y(
            KNEE_X + 82.0 * 0.28, KNEE_Z + (-148.0) * 0.28,
            KNEE_X + 82.0 * 0.72, KNEE_Z + (-148.0) * 0.72,
            16.0, 14.0, ly1 - side * 1.8, ly1 + side * 0.5
        )
        lower_bar = lower_bar.cut(lslot)

        legs.append((safe_fuse([upper_bar, lower_bar]), (0.0, side * 66.0, 0.0)))

    return legs, joints, bolts


def build_body_shell():
    """Main modular 3.5 mm thick red center shell (shell_red)."""
    # Outer pillow-rounded solid: X=-120..+120, Y=-125..+125, Z=300..605
    outer = lofted_rounded_body(
        BODY_X_MIN, BODY_X_MAX,
        BODY_Y_MAX - BODY_Y_MIN,  # 250
        BODY_Z_MAX - BODY_Z_MIN,  # 305
        r_yz=40.0, r_front=30.0, r_back=30.0,
        z_center=BODY_Z_MID
    )
    # Trim BSpline loft poles flush to exact Z=300..605 mm and X=-120..+120 mm
    outer = outer.common(make_box_center(0.0, 0.0, BODY_Z_MID, 240.0, 250.0, 305.0))
    # Inner cavity (TRUE 3.5 mm wall thickness!)
    inner = lofted_rounded_body(
        BODY_X_MIN + BODY_WALL, BODY_X_MAX - BODY_WALL,
        (BODY_Y_MAX - BODY_Y_MIN) - 2.0 * BODY_WALL,
        (BODY_Z_MAX - BODY_Z_MIN) - 2.0 * BODY_WALL,
        r_yz=36.5, r_front=26.5, r_back=26.5,
        z_center=BODY_Z_MID
    )
    inner = inner.common(make_box_center(0.0, 0.0, BODY_Z_MID, 233.0, 243.0, 298.0))
    shell = outer.cut(inner)

    # Cut Front Bezel Opening + Rabbet locating lip step
    front_open = rounded_rect_prism_x(
        BODY_X_MAX - 24.0, BODY_X_MAX + 5.0,
        BEZEL_W - 7.0, BEZEL_H - 7.0, BEZEL_R - 3.5, z_center=BODY_Z_MID
    )
    front_rabbet = rounded_rect_prism_x(
        BODY_X_MAX - 11.0, BODY_X_MAX + 5.0,
        BEZEL_W + 0.8, BEZEL_H + 0.8, BEZEL_R + 0.4, z_center=BODY_Z_MID
    )
    shell = shell.cut(front_open).cut(front_rabbet)

    # Cut Rear Service Cover Opening + Rabbet locating lip step
    rear_open = rounded_rect_prism_x(
        BODY_X_MIN - 5.0, BODY_X_MIN + 24.0,
        REAR_W - 7.0, REAR_H - 7.0, REAR_R - 3.5, z_center=BODY_Z_MID
    )
    rear_rabbet = rounded_rect_prism_x(
        BODY_X_MIN - 5.0, BODY_X_MIN + 11.0,
        REAR_W + 0.8, REAR_H + 0.8, REAR_R + 0.4, z_center=BODY_Z_MID
    )
    shell = shell.cut(rear_open).cut(rear_rabbet)

    # Cut side hip socket bores (centered (0, ±125, 365))
    for side in (1.0, -1.0):
        shell = shell.cut(make_cyl_y(HIP_X, HIP_Z, side * 116.0, side * 130.0, 35.5))

    # Top LiDAR mounting flat seat + cable passthrough bore
    lidar_seat = make_cyl_z(0.0, 0.0, BODY_Z_MAX - 2.0, BODY_Z_MAX + 5.0, LIDAR_R + 2.0)
    shell = shell.cut(lidar_seat.cut(make_cyl_z(0.0, 0.0, BODY_Z_MAX - 2.0, BODY_Z_MAX + 0.2, 50.0)))
    # Build flat raised boss pad for turret so it seats flush across curve
    turret_pad = make_cyl_z(0.0, 0.0, BODY_Z_MAX - 5.0, BODY_Z_MAX, LIDAR_R + 1.0)
    shell = safe_fuse([shell, turret_pad])
    shell = shell.cut(make_cyl_z(0.0, 0.0, BODY_Z_MAX - 10.0, BODY_Z_MAX + 2.0, 12.0))

    # 2x bottom cliff sensor window slots (VL53L1X) at X = ±60, Y = 0, Z = 300
    for cx in (-60.0, 60.0):
        shell = shell.cut(make_box_center(cx, 0.0, BODY_Z_MIN + 2.0, 16.0, 26.0, 8.0))

    # 4 internal M3 standoff bosses inside front opening + 4 inside rear opening,
    # tied with structural gusset ribs into the red inner shell wall (monolithic!)
    standoffs = []
    for sx_end, x_dir in ((BODY_X_MAX - 10.0, -1.0), (BODY_X_MIN + 10.0, 1.0)):
        for sy in (-88.0, 88.0):
            for sz in (BODY_Z_MID - 96.0, BODY_Z_MID + 96.0):
                boss = make_cyl_x(sy, sz, sx_end, sx_end + x_dir * 20.0, 6.0)
                # Gusset web along Y to side wall (±122 mm) and X-rib to front/rear rim
                y_sign = 1.0 if sy > 0 else -1.0
                z_sign = 1.0 if sz > BODY_Z_MID else -1.0
                y_web = make_box_center(
                    sx_end + x_dir * 10.0,
                    sy + y_sign * 17.0,
                    sz,
                    18.0, 34.0, 5.0,
                )
                z_web = make_box_center(
                    sx_end + x_dir * 10.0,
                    sy,
                    sz + z_sign * 19.0,
                    18.0, 5.0, 38.0,
                )
                boss_unit = safe_fuse([boss, y_web, z_web])
                boss_unit = boss_unit.cut(make_cyl_x(sy, sz, sx_end - x_dir * 2.0, sx_end + x_dir * 22.0, 1.6))
                standoffs.append(boss_unit)
    # Clip standoff webs neatly inside outer shell envelope so nothing pokes outside red skin
    outer_clip = outer.copy()
    standoffs_clipped = [s.common(outer_clip) for s in standoffs]
    shell = safe_fuse([shell] + standoffs_clipped)

    # Subtle side hip boss flange rings integrating red body with hip drums
    fairings = []
    for side in (1.0, -1.0):
        f_ring = make_cyl_y(HIP_X, HIP_Z, side * 121.0, side * 128.0, 41.0)
        f_ring = f_ring.cut(make_cyl_y(HIP_X, HIP_Z, side * 118.0, side * 130.0, 35.5))
        fairings.append(f_ring)
    shell = safe_fuse([shell] + fairings)

    # Subtle rounded bottom chin guard curve accent (just cosmetic clean lip)
    return [(shell, (0.0, 0.0, 340.0))]


def build_front_bezel():
    """Modular front white bezel (bezel_white), screen glass (screen_glass), eyes (screen_eyes_emissive), gunmetal sensor/cam bezels."""
    # Outer white face plate (206 x 246 mm), X = 109..120.5 mm
    face_outer = rounded_rect_prism_x(109.0, 120.0, BEZEL_W, BEZEL_H, BEZEL_R, z_center=BODY_Z_MID)
    # Chamfer front outer edge slightly for sleek product look
    face_outer = safe_fillet_all(
        face_outer, 4.5,
        lambda e: abs(e.CenterOfMass.x - 120.0) < 0.25
    )
    # Real 3.5 mm hollow shell behind front face + locating rabbet lip (X=102..109.5)
    lip_outer = rounded_rect_prism_x(102.0, 110.0, BEZEL_W - 8.0, BEZEL_H - 8.0, BEZEL_R - 4.0, z_center=BODY_Z_MID)
    lip_inner = rounded_rect_prism_x(101.0, 116.5, BEZEL_W - 15.0, BEZEL_H - 15.0, BEZEL_R - 7.5, z_center=BODY_Z_MID)
    bezel = safe_fuse([face_outer, lip_outer]).cut(lip_inner)

    # 4 internal rear boss mounting lugs matching shell standoffs
    lugs = []
    for sy in (-88.0, 88.0):
        for sz in (BODY_Z_MID - 96.0, BODY_Z_MID + 96.0):
            lug = make_cyl_x(sy, sz, 102.0, 117.0, 4.5).cut(make_cyl_x(sy, sz, 100.0, 112.0, 1.8))
            lugs.append(lug)
    bezel = safe_fuse([bezel] + lugs)

    # 1) Recessed IPS LCD Pocket (156 x 104 mm, Z=408..512)
    lcd_cut = rounded_rect_prism_x(115.2, 122.0, LCD_W + 1.2, LCD_H + 1.2, 16.5, z_center=LCD_Z)
    bezel = bezel.cut(lcd_cut)

    # Smoked glass IPS LCD panel (slightly domed/chamfered flush look)
    glass = rounded_rect_prism_x(115.5, 120.6, LCD_W, LCD_H, 16.0, z_center=LCD_Z)
    glass = safe_chamfer_all(glass, 1.2, lambda e: abs(e.CenterOfMass.x - 120.6) < 0.25)

    # Smiling Eyes Emissive Geometry (^ ◡ ^) 0.5 mm proud of glass face so zero z-fighting
    eye_l = make_arc_stroke_yz(35.0, LCD_Z + 6.0, 17.5, 5.2, 18.0, 162.0, 120.65, 121.45)
    eye_r = make_arc_stroke_yz(-35.0, LCD_Z + 6.0, 17.5, 5.2, 18.0, 162.0, 120.65, 121.45)
    smile = make_arc_stroke_yz(0.0, LCD_Z - 14.0, 16.5, 4.8, -148.0, -32.0, 120.65, 121.45)
    eyes = safe_fuse([eye_l, eye_r, smile])

    # 2) Upper Camera Housing (+25 deg tilt, OD 24 mm centered Z=548)
    cam_recess = rounded_rect_prism_x(115.0, 122.0, 56.0, 30.0, 11.0, z_center=CAM_TOP_Z)
    bezel = bezel.cut(cam_recess)
    # Trapezoid-ish dark camera surround module
    cam_mod = rounded_rect_prism_x(114.5, 119.5, 55.0, 29.0, 10.5, z_center=CAM_TOP_Z)
    # Tilted (+25 deg upward) camera barrel OD 24 mm — seated sleekly inside dark pocket
    cam_barrel = make_cyl_x(0.0, 0.0, -4.5, 7.2, 11.8)
    cam_lens_cut = make_cyl_x(0.0, 0.0, 2.0, 8.2, 8.0)
    cam_barrel = cam_barrel.cut(cam_lens_cut)
    cam_barrel.rotate(V(0, 0, 0), V(0, 1, 0), -25.0)  # +25° pitch upward toward +Z
    cam_barrel.translate(V(114.8, 0.0, CAM_TOP_Z))
    cam_top_trim = make_cyl_x(0.0, 0.0, 5.9, 7.3, 10.6).cut(make_cyl_x(0.0, 0.0, 4.8, 8.2, 8.6))
    cam_top_trim.rotate(V(0, 0, 0), V(0, 1, 0), -25.0)
    cam_top_trim.translate(V(114.8, 0.0, CAM_TOP_Z))

    # 3) Recessed Lower Sensor Slot (96 x 22 mm, Z=352..374, center 363)
    slot_cut = rounded_rect_prism_x(114.0, 122.0, SLOT_W, SLOT_H, SLOT_H / 2.0 - 0.5, z_center=SLOT_Z)
    bezel = bezel.cut(slot_cut)
    slot_insert = rounded_rect_prism_x(114.0, 118.2, SLOT_W - 0.6, SLOT_H - 0.6, SLOT_H / 2.0 - 0.8, z_center=SLOT_Z)
    # Lower camera barrel (-20 deg tilt downward)
    lcam = make_cyl_x(0.0, 0.0, -4.0, 6.0, 7.0).cut(make_cyl_x(0.0, 0.0, 2.0, 7.0, 4.8))
    lcam.rotate(V(0, 0, 0), V(0, 1, 0), 20.0)  # -20° pitch downward
    lcam.translate(V(115.5, 0.0, SLOT_Z))
    # 2x ToF lens cutouts + 4x mic pinholes
    for ty in (-26.0, 26.0):
        slot_insert = slot_insert.cut(make_cyl_x(ty, SLOT_Z, 116.5, 119.5, 4.2))
    for my in (-38.0, -14.5, 14.5, 38.0):
        slot_insert = slot_insert.cut(make_cyl_x(my, SLOT_Z, 115.0, 119.5, 1.3))
    front_gunmetal = safe_fuse([cam_mod, cam_barrel, slot_insert, lcam])

    return (
        [(bezel, (180.0, 0.0, 0.0))],
        [(glass, (235.0, 0.0, 0.0))],
        [(eyes, (235.0, 0.0, 0.0))],
        [(front_gunmetal, (195.0, 0.0, 0.0))],
        [(cam_top_trim, (205.0, 0.0, 0.0))],
    )


def build_rear_cover():
    """Rear white service cover (rear_white), power button ring (metal_accents), IO bay (joints_gunmetal), kill switch (killswitch_red)."""
    plate = rounded_rect_prism_x(-120.0, -109.0, REAR_W, REAR_H, REAR_R, z_center=BODY_Z_MID)
    plate = safe_fillet_all(plate, 4.2, lambda e: abs(e.CenterOfMass.x + 120.0) < 0.25)

    lip_out = rounded_rect_prism_x(-110.0, -102.0, REAR_W - 8.0, REAR_H - 8.0, REAR_R - 4.0, z_center=BODY_Z_MID)
    lip_in = rounded_rect_prism_x(-116.5, -101.0, REAR_W - 15.0, REAR_H - 15.0, REAR_R - 7.5, z_center=BODY_Z_MID)
    rear = safe_fuse([plate, lip_out]).cut(lip_in)

    # 4 internal M3 standoff lugs
    lugs = []
    for sy in (-88.0, 88.0):
        for sz in (BODY_Z_MID - 96.0, BODY_Z_MID + 96.0):
            lug = make_cyl_x(sy, sz, -117.0, -102.0, 4.5).cut(make_cyl_x(sy, sz, -112.0, -100.0, 1.8))
            lugs.append(lug)
    rear = safe_fuse([rear] + lugs)

    # 1) Circular Dot-Matrix Speaker/Vent Grill (OD 92 mm centered Z=515)
    holes = [make_cyl_x(0.0, GRILL_Z, -122.0, -114.0, 2.2)]
    ring_specs = [
        (9.0, 6, 2.0),
        (18.0, 12, 1.9),
        (27.0, 18, 1.8),
        (36.0, 24, 1.7),
        (43.5, 30, 1.5),
    ]
    for r_ring, count, h_rad in ring_specs:
        for k in range(count):
            a = 2.0 * math.pi * k / count
            hy = r_ring * math.cos(a)
            hz = GRILL_Z + r_ring * math.sin(a)
            holes.append(make_cyl_x(hy, hz, -122.0, -114.0, h_rad))
    rear = rear.cut(make_compound(holes))

    # 2) Metallic Ring Power Button (OD 24 mm centered Z=428)
    rear = rear.cut(make_cyl_x(0.0, PWR_Z, -122.0, -115.0, PWR_OD / 2.0 + 0.5))
    pwr_ring = make_cyl_x(0.0, PWR_Z, -120.8, -115.5, PWR_OD / 2.0).cut(
        make_cyl_x(0.0, PWR_Z, -122.0, -114.0, 8.6)
    )
    pwr_cap = make_cyl_x(0.0, PWR_Z, -120.4, -115.8, 8.2)
    # Recessed power symbol on button cap (vertical bar + open arc)
    pwr_sym = safe_fuse([
        make_arc_stroke_yz(0.0, PWR_Z, 4.2, 1.1, -60.0, 240.0, -121.0, -119.5),
        make_box_center(-120.2, 0.0, PWR_Z + 2.8, 1.5, 1.1, 4.5),
    ])
    pwr_cap = pwr_cap.cut(pwr_sym)
    pwr_metal = safe_fuse([pwr_ring, pwr_cap])

    # 3) Recessed IO Bay (Z=374, 86 x 22 mm pill recess)
    io_cut = rounded_rect_prism_x(-122.0, -114.5, 86.0, 22.0, 10.5, z_center=IO_Z)
    rear = rear.cut(io_cut)
    io_bezel = rounded_rect_prism_x(-118.2, -114.0, 85.4, 21.4, 10.2, z_center=IO_Z)
    # Charging port socket (Y=+26 mm)
    io_bezel = io_bezel.cut(make_cyl_x(26.0, IO_Z, -120.0, -113.5, 5.2))
    chg_pin = make_cyl_x(26.0, IO_Z, -118.8, -114.5, 4.8).cut(make_cyl_x(26.0, IO_Z, -120.0, -114.0, 2.8))
    # USB-C port (Y=0 mm)
    usbc_cut = rounded_rect_prism_x(-120.0, -113.5, 10.5, 4.0, 1.8, z_center=IO_Z)
    io_bezel = io_bezel.cut(usbc_cut)
    usbc_shell = rounded_rect_prism_x(-119.0, -114.5, 9.8, 3.6, 1.6, z_center=IO_Z).cut(
        rounded_rect_prism_x(-120.0, -114.0, 8.2, 2.2, 1.0, z_center=IO_Z)
    )
    # Kill-switch slot (Y=-26 mm)
    io_bezel = io_bezel.cut(make_box_center(-116.5, -26.0, IO_Z, 5.5, 16.0, 8.0))
    # Red physical Camera/Mic privacy kill-switch toggle lever
    ks_base = make_box_center(-118.2, -26.0, IO_Z, 4.0, 14.5, 7.0)
    ks_knob = make_box_center(-121.0, -29.0, IO_Z, 4.5, 6.2, 7.2)
    ks_rib1 = make_box_center(-123.3, -29.0, IO_Z + 1.5, 1.0, 5.6, 0.9)
    ks_rib2 = make_box_center(-123.3, -29.0, IO_Z - 1.5, 1.0, 5.6, 0.9)
    killswitch = safe_fuse([ks_base, ks_knob, ks_rib1, ks_rib2])

    return (
        [(rear, (-175.0, 0.0, 0.0))],
        [(pwr_metal, (-210.0, 0.0, 0.0)), (safe_fuse([chg_pin, usbc_shell]), (-205.0, 0.0, 0.0))],
        [(io_bezel, (-192.0, 0.0, 0.0))],
        [(killswitch, (-228.0, 0.0, 0.0))],
    )


def build_lidar_turret():
    """Top LiDAR turret (lidar_black), internal spinning rotor (lidar_rotor), thin trim ring (metal_accents)."""
    # Base flange + lower cylinder (Z=605..618)
    base_flange = make_cyl_z(0.0, 0.0, LIDAR_Z_BASE, LIDAR_Z_BASE + 3.0, LIDAR_R + 1.8)
    base_cyl = make_cyl_z(0.0, 0.0, LIDAR_Z_BASE + 3.0, SLIT_Z0, LIDAR_R)
    # Center bearing spindle tying base to lid
    spindle = make_cyl_z(0.0, 0.0, SLIT_Z0 - 2.0, SLIT_Z1 + 2.0, 14.0)
    # 3 slim vertical structural pillars near R=38 mm leaving wide 360° scan window open!
    pillars = []
    for k in range(3):
        a = math.radians(k * 120.0 + 30.0)
        px = 39.5 * math.cos(a)
        py = 39.5 * math.sin(a)
        pillars.append(make_cyl_z(px, py, SLIT_Z0 - 1.0, SLIT_Z1 + 1.0, 2.2))

    # Top cap (Z=636..648 mm)
    top_lower = make_cyl_z(0.0, 0.0, SLIT_Z1, LIDAR_Z_TOP - 3.0, LIDAR_R - 1.0)
    top_chamfer = Part.makeCone(LIDAR_R - 1.0, LIDAR_R - 4.0, 3.0, V(0, 0, LIDAR_Z_TOP - 3.0), V(0, 0, 1))
    top_cap = safe_fuse([top_lower, top_chamfer])
    # Subtle top recessed disc detail
    top_cap = top_cap.cut(make_cyl_z(0.0, 0.0, LIDAR_Z_TOP - 0.6, LIDAR_Z_TOP + 1.0, 30.0))

    lidar_black = safe_fuse([base_flange, base_cyl, spindle, top_cap] + pillars)

    # Internal spinning rotor disk inside optical scan slit (Z=619.5..634.5, OD 66 mm)
    rotor_core = make_cyl_z(0.0, 0.0, SLIT_Z0 + 1.8, SLIT_Z1 - 1.8, 33.0)
    rotor_top_step = make_cyl_z(0.0, 0.0, SLIT_Z1 - 3.5, SLIT_Z1 - 1.2, 26.0)
    # Two protruding optical lens barrels at ±X (emitter & detector)
    lens1 = make_cyl_x(0.0, 0.5 * (SLIT_Z0 + SLIT_Z1), 24.0, 37.5, 6.2)
    lens2 = make_cyl_x(0.0, 0.5 * (SLIT_Z0 + SLIT_Z1), -37.5, -24.0, 6.2)
    rotor = safe_fuse([rotor_core, rotor_top_step, lens1, lens2])
    rotor = rotor.cut(make_cyl_z(0.0, 0.0, SLIT_Z0, SLIT_Z1, 14.5))

    # Brushed silver trim ring around top cap (Z=643.5..645.5, matches hero aesthetic)
    trim_ring = make_cyl_z(0.0, 0.0, LIDAR_Z_TOP - 4.2, LIDAR_Z_TOP - 2.6, LIDAR_R - 0.6).cut(
        make_cyl_z(0.0, 0.0, LIDAR_Z_TOP - 5.0, LIDAR_Z_TOP - 1.5, LIDAR_R - 2.6)
    )

    return (
        [(lidar_black, (0.0, 0.0, 405.0))],
        [(rotor, (0.0, 0.0, 470.0))],
        [(trim_ring, (0.0, 0.0, 430.0))],
    )


def build_internals():
    """Full internal electromechanical assembly cleanly nested inside shell_red."""
    # 1) Structural Aluminum Inner Chassis Frame (internal_chassis)
    # Base floor plate Z=306..311 mm (supports 6S2P battery pack lowest CoM)
    floor = rounded_rect_prism_z(306.0, 311.0, 146.0, 222.0, 12.0)
    # Left & Right structural vertical bulkheads tying hip joints together (Y=±107..±112, Z=308..415)
    side_plates = []
    for side in (1.0, -1.0):
        sp = make_box_center(-6.0, side * 109.5, 362.0, 144.0, 5.0, 108.0)
        # Circular hip servo mounting boss
        hb = make_cyl_y(HIP_X, HIP_Z, side * 104.0, side * 114.0, 34.0)
        sp = safe_fuse([sp, hb])
        # Cut central hip servo bore
        sp = sp.cut(make_cyl_y(HIP_X, HIP_Z, side * 100.0, side * 116.0, 18.0))
        # Cut two machined lightening pockets safely below STM32 cross-rails (Z=378..384)
        sp = sp.cut(make_box_center(-50.0, side * 109.5, 342.0, 32.0, 10.0, 34.0))
        sp = sp.cut(make_box_center(42.0, side * 109.5, 342.0, 30.0, 10.0, 34.0))
        # Smart Bus Servo rectangular housing block bolted inside bulkhead
        servo = make_box_center(HIP_X - 10.0, side * 93.0, HIP_Z, 52.0, 26.0, 44.0)
        side_plates.append(safe_fuse([sp, servo]))

    # Crossbars supporting STM32 carrier PCB (Z=378..384), overlapping bulkheads cleanly
    rail_f = make_box_center(40.0, 0.0, 381.0, 10.0, 224.0, 6.0)
    rail_r = make_box_center(-40.0, 0.0, 381.0, 10.0, 224.0, 6.0)
    # 4 corner vertical tie rods up to RPi mount height + upper tray bars
    posts = []
    for px in (-40.0, 40.0):
        for py in (-62.0, 62.0):
            posts.append(make_cyl_z(px, py, 383.0, 422.0, 3.6))
    # Rear speaker mounting bracket bar firmly tied into side bulkheads via gussets
    spk_post_l = make_box_center(-72.0, 42.0, 470.0, 8.0, 8.0, 108.0)
    spk_post_r = make_box_center(-72.0, -42.0, 470.0, 8.0, 8.0, 108.0)
    spk_tie = make_box_center(-72.0, 0.0, 415.0, 14.0, 224.0, 8.0)
    spk_gusset_l = make_box_center(-68.0, 109.5, 404.0, 24.0, 5.0, 32.0)
    spk_gusset_r = make_box_center(-68.0, -109.5, 404.0, 24.0, 5.0, 32.0)
    # RPi 5 carrier tabs connecting chassis rails (Z=420) to RPi 5 lower edge (Z=435)
    rpi_tab_l = make_box_center(-22.0, 28.5, 427.0, 18.0, 6.0, 18.0)
    rpi_tab_r = make_box_center(-22.0, -28.5, 427.0, 18.0, 6.0, 18.0)
    rpi_bridge = make_box_center(-31.0, 0.0, 420.0, 28.0, 72.0, 6.0)
    rpi_side_tie = make_box_center(-50.0, 0.0, 418.0, 44.0, 14.0, 6.0)

    chassis = safe_fuse(
        [floor, rail_f, rail_r, spk_post_l, spk_post_r, spk_tie, spk_gusset_l, spk_gusset_r,
         rpi_tab_l, rpi_tab_r, rpi_bridge, rpi_side_tie]
        + side_plates
        + posts
    )

    # 2) 6S2P 21700 Battery Pack (135 x 74 x 46 mm, Z=311..357 mm) + BMS strip (internal_battery)
    bat_core = rounded_rect_prism_z(311.0, 357.0, 74.0, 135.0, 10.0)
    # Add 6 visible 21700 cylindrical cell contours along Y so it looks unmistakably like a 6S2P pack!
    cells = []
    for i in range(6):
        cy = -55.0 + i * 22.0
        cells.append(make_cyl_x(cy, 322.5, -35.0, 35.0, 10.8))
        cells.append(make_cyl_x(cy, 345.5, -35.0, 35.0, 10.8))
    bat_pack = safe_fuse([bat_core] + cells)
    # Front BMS protection board ridge
    bms = make_box_center(38.5, 0.0, 334.0, 3.2, 118.0, 34.0)
    battery = safe_fuse([bat_pack, bms])

    # 3) STM32 Carrier PCB (140 x 95 mm, Z=384..386.2 mm) + chips/inductors (internal_pcb_stm32)
    pcb = make_box_center(0.0, 0.0, 385.1, 95.0, 140.0, 2.2)
    mcu = make_box_center(0.0, 0.0, 387.8, 16.0, 16.0, 3.2)      # STM32F446RET6
    imu = make_box_center(22.0, 0.0, 387.2, 7.0, 7.0, 2.0)       # ICM-42688-P on iso pad
    ind1 = make_box_center(-28.0, -34.0, 389.0, 11.0, 11.0, 5.6)
    ind2 = make_box_center(-28.0, -16.0, 389.0, 11.0, 11.0, 5.6)
    ind3 = make_box_center(-28.0, 2.0, 389.0, 11.0, 11.0, 5.6)
    hdr1 = make_box_center(38.0, -35.0, 390.2, 8.0, 24.0, 8.0)   # CAN/UART headers
    hdr2 = make_box_center(38.0, 0.0, 390.2, 8.0, 20.0, 8.0)
    hdr3 = make_box_center(38.0, 32.0, 390.2, 8.0, 18.0, 8.0)
    stm_pcb = safe_fuse([pcb, mcu, imu, ind1, ind2, ind3, hdr1, hdr2, hdr3])

    # Metallic Low-ESR capacitor cans on STM32 PCB (metal_accents)
    caps = []
    for cy in (24.0, 39.0, 54.0, -52.0):
        caps.append(make_cyl_z(-24.0, cy, 386.2, 400.2, 5.0))
    # XT60 power plug housing accents on battery front
    xt60_pins = safe_fuse([
        make_cyl_z(39.0, -52.0, 338.0, 344.0, 2.2),
        make_cyl_z(39.0, -45.0, 338.0, 344.0, 2.2),
    ])

    # 4) Raspberry Pi 5 + AI HAT+ + Active Cooler Stack (85 x 56 x 34 mm, Z=435..491, facing rear vent)
    # Mounted vertically so active cooler fan blows straight toward rear dot-matrix grill (-X)
    rpi_pcb = make_box_center(-22.0, 0.0, 463.0, 2.0, 85.0, 56.0)
    hat_pcb = make_box_center(-37.0, 0.0, 463.0, 2.0, 65.0, 56.0)
    # 4 corner brass/silver standoffs between Pi 5 & AI HAT+
    rpi_standoffs = []
    for sy in (-28.5, 28.5):
        for sz in (439.5, 486.5):
            rpi_standoffs.append(make_cyl_x(sy, sz, -38.0, -21.0, 2.6))
    # Heatsink fin stack facing rear (-X)
    fins = [make_box_center(-42.0, 0.0, 463.0, 8.0, 54.0, 48.0)]
    for fi in range(7):
        fy = -22.5 + fi * 7.5
        fins.append(make_box_center(-48.0, fy, 463.0, 6.0, 2.0, 46.0))
    # Cooling fan shroud ring on back side
    fan_shroud = make_cyl_x(12.0, 463.0, -54.0, -44.0, 19.0).cut(
        make_cyl_x(12.0, 463.0, -56.0, -42.0, 15.5)
    )
    fan_hub = make_cyl_x(12.0, 463.0, -53.0, -44.0, 6.0)
    # I/O ports block along side edge (Ethernet + USB)
    rpi_ports = safe_fuse([
        make_box_center(-14.0, -34.0, 449.0, 16.0, 16.0, 14.0),
        make_box_center(-14.0, -34.0, 469.0, 14.0, 14.0, 12.0),
    ])
    rpi_stack = safe_fuse([rpi_pcb, hat_pcb, fan_shroud, fan_hub, rpi_ports] + fins)

    # 5) 10W Acoustic Chamber Speaker behind rear grill (X=-95, Z=515)
    spk_box = rounded_rect_prism_x(-102.0, -78.0, 80.0, 80.0, 14.0, z_center=GRILL_Z)
    # Mounting ears
    ears = [
        make_cyl_x(36.0, GRILL_Z + 36.0, -102.0, -96.0, 6.0),
        make_cyl_x(-36.0, GRILL_Z + 36.0, -102.0, -96.0, 6.0),
        make_cyl_x(36.0, GRILL_Z - 36.0, -102.0, -96.0, 6.0),
        make_cyl_x(-36.0, GRILL_Z - 36.0, -102.0, -96.0, 6.0),
    ]
    speaker = safe_fuse([spk_box] + ears)
    # Circular cone recess facing rear (-X) through dot-matrix grill
    speaker = speaker.cut(make_cyl_x(0.0, GRILL_Z, -104.0, -94.0, 31.0))
    # Inner domed dust cap + outer surround ring
    cone_cap = make_cyl_x(0.0, GRILL_Z, -97.0, -93.0, 14.0)
    cone_ring = make_cyl_x(0.0, GRILL_Z, -101.0, -96.5, 31.0).cut(
        make_cyl_x(0.0, GRILL_Z, -102.0, -95.0, 26.5)
    )
    speaker = safe_fuse([speaker, cone_cap, cone_ring])

    return (
        [(chassis, (0.0, 0.0, 0.0))],
        [(battery, (0.0, 0.0, -75.0))],
        [(stm_pcb, (0.0, 0.0, 48.0))],
        [(rpi_stack, (0.0, 0.0, 108.0))],
        [(speaker, (-118.0, 0.0, 40.0))],
        [(safe_fuse(caps), (0.0, 0.0, 48.0)), (safe_fuse(rpi_standoffs), (0.0, 0.0, 108.0)), (xt60_pins, (0.0, 0.0, -75.0))],
    )


# ---------------------------------------------------------------------------
# Export & Verification
# ---------------------------------------------------------------------------
def export_mesh(shape, filepath, linear_deflection=0.18, angular_deflection=0.14):
    mesh = MeshPart.meshFromShape(
        Shape=shape,
        LinearDeflection=linear_deflection,
        AngularDeflection=angular_deflection,
        Relative=False,
    )
    mesh.write(filepath)
    return {
        "facets": mesh.CountFacets,
        "points": mesh.CountPoints,
        "watertight": bool(mesh.isSolid()),
    }


def main():
    print("=== Building ZIRO Complete Parametric CAD Assembly (FreeCAD 1.1) ===")
    doc = App.newDocument("ZIRO_Complete_Assembly")

    tires, rims_dark, hubcaps_white = build_tires_and_rims()
    qdd_motors, qdd_bolts = build_qdd_motors()
    legs, joints, leg_bolts = build_legs_and_joints()
    shell_red = build_body_shell()
    bezel_white, screen_glass, screen_eyes, front_gunmetal, top_cam_trim = build_front_bezel()
    rear_white, rear_metal, rear_io_gunmetal, killswitch_red = build_rear_cover()
    lidar_black, lidar_rotor, lidar_trim = build_lidar_turret()
    (
        internal_chassis,
        internal_battery,
        internal_pcb_stm32,
        internal_rpi5,
        internal_speaker,
        internal_metal,
    ) = build_internals()

    # Combine shared-material buckets (keeping per-subpart explode vectors!)
    buckets = {
        "shell_red":            shell_red,
        "bezel_white":          bezel_white,
        "rear_white":           rear_white,
        "legs_white":           legs,
        "joints_gunmetal":      joints + rims_dark + front_gunmetal + rear_io_gunmetal,
        "tires_rubber":         tires,
        "rims_white":           hubcaps_white,
        "screen_glass":         screen_glass,
        "screen_eyes_emissive": screen_eyes,
        "lidar_black":          lidar_black,
        "lidar_rotor":          lidar_rotor,
        "metal_accents":        qdd_bolts + leg_bolts + top_cam_trim + rear_metal + lidar_trim + internal_metal,
        "killswitch_red":       killswitch_red,
        "internal_chassis":     internal_chassis,
        "internal_battery":     internal_battery,
        "internal_pcb_stm32":   internal_pcb_stm32,
        "internal_rpi5":        internal_rpi5,
        "internal_speaker":     internal_speaker,
        "internal_qdd_motors":  qdd_motors,
    }

    mesh_inventory = {}
    exploded_offsets = {}
    part_stats = {}
    all_shapes_assembled = []
    step_objects = []

    for name, items in buckets.items():
        asm_compound = make_compound([sh for (sh, _) in items])
        exp_compound = make_compound([translate_shape(sh, vec) for (sh, vec) in items])
        all_shapes_assembled.append(asm_compound)

        # Register into FreeCAD document
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = asm_compound
        step_objects.append((obj, name))

        # Export assembled & exploded STL meshes (mm scale, matching origin)
        asm_path = os.path.join(MESH_ASM_DIR, f"{name}.stl")
        exp_path = os.path.join(MESH_EXP_DIR, f"{name}.stl")

        # Finer tessellation for eyes/small curved parts, standard crisp for body/tires
        lin_def = 0.10 if name in ("screen_eyes_emissive", "killswitch_red", "lidar_rotor") else 0.18
        ang_def = 0.12 if name in ("tires_rubber", "shell_red", "bezel_white", "rear_white", "rims_white") else 0.16

        asm_info = export_mesh(asm_compound, asm_path, lin_def, ang_def)
        exp_info = export_mesh(exp_compound, exp_path, lin_def, ang_def)

        bb = asm_compound.BoundBox
        bb_exp = exp_compound.BoundBox

        unique_vecs = []
        for (_, v) in items:
            lv = [round(v[0], 2), round(v[1], 2), round(v[2], 2)]
            if lv not in unique_vecs:
                unique_vecs.append(lv)

        exploded_offsets[name] = {
            "primary_offset_mm": unique_vecs[0] if len(unique_vecs) == 1 else unique_vecs,
            "per_solid_exploded_mesh": exp_path,
            "note": (
                "Symmetric ±Y or multi-part offsets baked cleanly into meshes/exploded/"
                if len(unique_vecs) > 1
                else "Single rigid translation offset applied in meshes/exploded/"
            ),
        }

        mesh_inventory[name] = {
            "assembled_stl": asm_path,
            "exploded_stl": exp_path,
            "facets": asm_info["facets"],
            "points": asm_info["points"],
            "watertight": asm_info["watertight"],
            "color_rgb": list(COLORS[name]),
        }

        part_stats[name] = {
            "valid": bool(asm_compound.isValid()),
            "solids": len(asm_compound.Solids),
            "volume_cm3": round(asm_compound.Volume / 1000.0, 2),
            "bbox_mm": {
                "xmin": round(bb.XMin, 2), "xmax": round(bb.XMax, 2),
                "ymin": round(bb.YMin, 2), "ymax": round(bb.YMax, 2),
                "zmin": round(bb.ZMin, 2), "zmax": round(bb.ZMax, 2),
            },
            "exploded_bbox_mm": {
                "xmin": round(bb_exp.XMin, 2), "xmax": round(bb_exp.XMax, 2),
                "ymin": round(bb_exp.YMin, 2), "ymax": round(bb_exp.YMax, 2),
                "zmin": round(bb_exp.ZMin, 2), "zmax": round(bb_exp.ZMax, 2),
            },
        }
        print(
            f"  [{name:20s}] valid={part_stats[name]['valid']} "
            f"solids={part_stats[name]['solids']:2d} "
            f"vol={part_stats[name]['volume_cm3']:7.1f} cm3 "
            f"Z=[{bb.ZMin:6.2f},{bb.ZMax:6.2f}] "
            f"facets={asm_info['facets']}"
        )

    doc.recompute()
    doc.saveAs(FCSTD_PATH)
    print(f"Saved FCStd: {FCSTD_PATH}")

    # Export AP214/AP242 STEP with part names & colors (Import.export preserves FreeCAD object labels & colors!)
    try:
        import Import
        # Set STEP export schema to AP214 (colors + part names)
        p = App.ParamGet("User parameter:BaseApp/Preferences/Mod/Import/hSTEP")
        p.SetString("Scheme", "AP214IS")
        p.SetBool("WritePcurves", True)
        # Note: FreeCAD headless Import.export writes colors from ViewObject if available; fallback to Part.export cleanly
        Import.export([obj for obj, _ in step_objects], STEP_PATH)
        print(f"Saved STEP (Import.export AP214): {STEP_PATH}")
    except Exception as ex:
        print(f"[warn] Import.export failed ({ex}), falling back to Part.export")
        Part.export([obj for obj, _ in step_objects], STEP_PATH)
        print(f"Saved STEP (Part.export): {STEP_PATH}")

    # Write exploded_offsets.json
    with open(OFFSETS_JSON, "w", encoding="utf-8") as f:
        json.dump(
            {
                "units": "mm",
                "coordinate_system": "+X Forward, +Y Left, +Z Up, Ground Z=0",
                "assembled_dir": MESH_ASM_DIR,
                "exploded_dir": MESH_EXP_DIR,
                "note": (
                    "For best visual results in Blender, load meshes/exploded/*.stl directly "
                    "(symmetric left/right legs, wheels, QDD motors, and bolts are already individually offset). "
                    "Alternatively apply primary_offset_mm to meshes/assembled/*.stl."
                ),
                "parts": exploded_offsets,
            },
            f,
            indent=2,
        )

    # Full Assembly B-Rep Audit by re-reading exported STEP via genuine OpenCASCADE
    print("=== Re-reading exported STEP with OpenCASCADE for audit ===")
    step_shape = Part.read(STEP_PATH)
    s_bb = step_shape.BoundBox
    invalid_solids = sum(1 for s in step_shape.Solids if not s.isValid())

    # Assemble bounding box directly from all parts
    total_bb = App.BoundBox()
    for s in all_shapes_assembled:
        total_bb.add(s.BoundBox)

    report = {
        "fcstd_path": FCSTD_PATH,
        "step_path": STEP_PATH,
        "step_size_mb": round(os.path.getsize(STEP_PATH) / (1024 * 1024), 2),
        "fcstd_size_mb": round(os.path.getsize(FCSTD_PATH) / (1024 * 1024), 2),
        "step_valid": bool(step_shape.isValid()),
        "step_invalid_solids": invalid_solids,
        "step_total_solids": len(step_shape.Solids),
        "step_bbox_mm": {
            "xmin": round(s_bb.XMin, 3), "xmax": round(s_bb.XMax, 3), "x_span": round(s_bb.XLength, 3),
            "ymin": round(s_bb.YMin, 3), "ymax": round(s_bb.YMax, 3), "y_span": round(s_bb.YLength, 3),
            "zmin": round(s_bb.ZMin, 3), "zmax": round(s_bb.ZMax, 3), "z_span": round(s_bb.ZLength, 3),
        },
        "ground_gap_mm": round(s_bb.ZMin, 4),
        "total_height_mm": round(s_bb.ZMax, 3),
        "total_width_mm": round(s_bb.YLength, 3),
        "total_depth_mm": round(s_bb.XLength, 3),
        "parts": part_stats,
        "mesh_inventory": mesh_inventory,
    }

    with open(REPORT_JSON, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print(
        f"STEP AUDIT: valid={report['step_valid']} solids={report['step_total_solids']} "
        f"invalid={invalid_solids} size={report['step_size_mb']} MB"
    )
    print(
        f"BBOX (mm): X=[{s_bb.XMin:.2f}, {s_bb.XMax:.2f}] ({s_bb.XLength:.2f}) | "
        f"Y=[{s_bb.YMin:.2f}, {s_bb.YMax:.2f}] ({s_bb.YLength:.2f}) | "
        f"Z=[{s_bb.ZMin:.2f}, {s_bb.ZMax:.2f}] ({s_bb.ZLength:.2f})"
    )
    print("=== DONE ===")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
        sys.exit(1)
