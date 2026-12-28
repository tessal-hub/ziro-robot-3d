# -*- coding: utf-8 -*-
"""
ZIRO v2 - Hardware-First Mechatronics Parametric CAD Assembly (FreeCAD 1.1)
1:1 real physical hardware architecture inspired by Ascento / Unitree robotics:
  - Finned GIM4305/CyberGear-class QDD pancake motors + 6-spoke CNC wheel rims
  - Double-shear CNC 6061 V-link legs + 4x Smart Serial Bus Servos + 6802ZZ bearings
  - Real 3D helical coilover gravity-compensation struts (chrome shaft + red springs)
  - 4mm CNC aluminum torso skeleton + 12-cell 6S2P 21700 battery pack + BMS + XT60
  - STM32F446 Carrier PCB + IMU ICM-42688-P centered on wheel axis + blade fuse
  - Raspberry Pi 5 (8GB) + Active Cooler + Hailo-8L AI HAT+ + 10W speaker chamber
  - Chin Sensor Pod (-20° cam + 2x VL53L1X cliff ToF) + chamfered red/white armor fairings
  - Articulated Neck Pitch Servo (STS3215) + Compact Interactive Head (flush eyes ^ ◡ ^)
  - Real LD19 Ø54x35 mm 2D DToF LiDAR inside open 3-post CNC aluminum protective cage

Coordinate contract (mm):
  +X Forward, +Y Left, +Z Up, Ground plane Z = 0, Total height = 642.0 mm

Run with:
  "C:\\Program Files\\FreeCAD 1.1\\bin\\freecadcmd.exe" -c "import sys; sys.path.insert(0, r'E:\\p_inovation\\cad_3d'); import build_ziro_cad; build_ziro_cad.main()"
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
# Output Paths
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
# 1:1 Hardware Parametric Constants (mm)
# ---------------------------------------------------------------------------
# Wheels & Tires
WHEEL_X = 0.0
WHEEL_Z = 70.0
TIRE_OD = 140.0
TIRE_R = TIRE_OD / 2.0        # 70.0 -> bottom touches Z = 0.000
TIRE_W = 36.0
TIRE_Y_IN = 144.0
TIRE_Y_OUT = 180.0
WHEEL_Y_MID = 162.0           # center of tire
RIM_OD = 92.0                 # R=46 mm 6-spoke CNC rim

# QDD Pancake Motors (GIM4305 / RMD-X4 / CyberGear class)
QDD_OD = 96.0                 # R=48 mm
QDD_R = QDD_OD / 2.0
QDD_Y_IN = 102.0
QDD_Y_OUT = 142.0             # 40.0 mm thick

# V-Link Kinematics & Double-Shear Joints
HIP_X, HIP_Z = 0.0, 355.0
KNEE_X, KNEE_Z = -78.0, 208.0
STRUT_CHASSIS = (-65.0, 300.0)
STRUT_THIGH = (-46.0, 266.0)

# Torso CNC 6061 Skeleton (Z=265..455, Y=±102, X=-96..+96)
SIDE_WALL_Y = 84.0            # 4 mm wall: ±82..±86 mm
SIDE_WALL_T = 4.0
DECK_BOT_Z = 272.0            # 270..274
DECK_MID_Z = 342.0            # 340..344
DECK_TOP_Z = 444.0            # 442..446 (clear airflow for RPi5 + AI HAT+ Z=378..438!)

# Head Housing (208 W x 134 D x 116 H mm, Z=472..588)
HEAD_CX = 5.0
HEAD_X_MIN, HEAD_X_MAX = -62.0, 72.0    # 134 mm deep
HEAD_W = 208.0                          # Y = -104..+104
HEAD_Z_MIN, HEAD_Z_MAX = 472.0, 588.0   # 116 mm tall
HEAD_Z_MID = 530.0
HEAD_LCD_W = 174.0
HEAD_LCD_H = 94.0                       # centered Z=525 -> 478..572? wait upper cam above!
HEAD_LCD_Z = 522.0                      # Z=475..569 (Wait: give upper cam nice room -> 174x82 or Z=516, H=88)
HEAD_LCD_H_EFF = 84.0                   # sleek panoramic face leaving clean room for +25° upper cam at Z=574!

# LD19 2D DToF LiDAR Turret (Z=588..642)
LIDAR_Z_BASE = 588.0
LIDAR_Z_TOP = 642.0
LD19_OD = 54.0                # real LD19 Ø54 x 35 mm
CAGE_OD = 68.0                # open 3-post CNC protective cage

# Material RGB Colors for STEP AP214/AP242
COLORS = {
    "shell_red":             (0.85, 0.14, 0.14),
    "fairing_white":         (0.96, 0.96, 0.97),
    "rims_cnc_silver":       (0.80, 0.82, 0.85),
    "aluminum_cnc":          (0.72, 0.75, 0.78),
    "chrome_steel":          (0.88, 0.90, 0.93),
    "servos_dark":           (0.16, 0.17, 0.20),
    "qdd_motors":            (0.20, 0.22, 0.26),
    "tires_rubber":          (0.10, 0.11, 0.12),
    "coil_spring_red":       (0.84, 0.12, 0.12),
    "battery_blue":          (0.11, 0.36, 0.68),
    "battery_holders_black": (0.12, 0.13, 0.15),
    "xt60_yellow":           (0.95, 0.76, 0.06),
    "pcb_green":             (0.06, 0.43, 0.26),
    "rpi_ports_blue":        (0.09, 0.35, 0.78),
    "copper_brass":          (0.82, 0.63, 0.24),
    "screen_glass":          (0.04, 0.05, 0.07),
    "screen_eyes_emissive":  (1.00, 1.00, 1.00),
    "lidar_black":           (0.09, 0.10, 0.12),
    "lidar_rotor":           (0.28, 0.31, 0.35),
    "speaker_chamber":       (0.17, 0.18, 0.21),
    "killswitch_red":        (0.90, 0.11, 0.11),
    "metal_fasteners":       (0.84, 0.86, 0.89),
    "rubber_pads":           (0.11, 0.12, 0.13),
}

# ---------------------------------------------------------------------------
# Geometry Helpers
# ---------------------------------------------------------------------------
def V(x, y, z):
    return App.Vector(float(x), float(y), float(z))


def make_box_center(cx, cy, cz, sx, sy, sz):
    return Part.makeBox(sx, sy, sz, V(cx - sx / 2.0, cy - sy / 2.0, cz - sz / 2.0))


def make_cyl_x(y, z, x0, x1, radius):
    if x1 < x0:
        x0, x1 = x1, x0
    return Part.makeCylinder(radius, x1 - x0, V(x0, y, z), V(1, 0, 0))


def make_cyl_y(x, z, y0, y1, radius):
    if y1 < y0:
        y0, y1 = y1, y0
    return Part.makeCylinder(radius, y1 - y0, V(x, y0, z), V(0, 1, 0))


def make_cyl_z(x, y, z0, z1, radius):
    if z1 < z0:
        z0, z1 = z1, z0
    return Part.makeCylinder(radius, z1 - z0, V(x, y, z0), V(0, 0, 1))


def make_tube_y(x, z, y0, y1, r_out, r_in):
    return make_cyl_y(x, z, y0, y1, r_out).cut(make_cyl_y(x, z, y0 - 0.5, y1 + 0.5, r_in))


def make_tube_z(x, y, z0, z1, r_out, r_in):
    return make_cyl_z(x, y, z0, z1, r_out).cut(make_cyl_z(x, y, z0 - 0.5, z1 + 0.5, r_in))


def make_tube_x(y, z, x0, x1, r_out, r_in):
    return make_cyl_x(y, z, x0, x1, r_out).cut(make_cyl_x(y, z, x0 - 0.5, x1 + 0.5, r_in))


def make_revolve_y(profile_pts_ry, x_center, z_center, y_offset=0.0):
    pts = [V(x_center + r, y_offset + y, z_center) for (r, y) in profile_pts_ry]
    pts.append(pts[0])
    face = Part.Face(Part.makePolygon(pts))
    return face.revolve(V(x_center, y_offset, z_center), V(0, 1, 0), 360.0)


def rounded_rect_wire_yz(y_half, z_half, radius, x_pos=0.0, y_center=0.0, z_center=0.0):
    r = min(radius, y_half - 0.1, z_half - 0.1)
    y0, y1 = y_center - y_half, y_center + y_half
    z0, z1 = z_center - z_half, z_center + z_half
    c = r * (1.0 - math.sqrt(0.5))
    edges = [
        Part.makeLine(V(x_pos, y1, z1 - r), V(x_pos, y1, z0 + r)),
        Part.Arc(V(x_pos, y1, z0 + r), V(x_pos, y1 - c, z0 + c), V(x_pos, y1 - r, z0)).toShape(),
        Part.makeLine(V(x_pos, y1 - r, z0), V(x_pos, y0 + r, z0)),
        Part.Arc(V(x_pos, y0 + r, z0), V(x_pos, y0 + c, z0 + c), V(x_pos, y0, z0 + r)).toShape(),
        Part.makeLine(V(x_pos, y0, z0 + r), V(x_pos, y0, z1 - r)),
        Part.Arc(V(x_pos, y0, z1 - r), V(x_pos, y0 + c, z1 - c), V(x_pos, y0 + r, z1)).toShape(),
        Part.makeLine(V(x_pos, y0 + r, z1), V(x_pos, y1 - r, z1)),
        Part.Arc(V(x_pos, y1 - r, z1), V(x_pos, y1 - c, z1 - c), V(x_pos, y1, z1 - r)).toShape(),
    ]
    return Part.Wire(edges)


def rounded_rect_prism_x(x_min, x_max, width_y, height_z, radius, y_center=0.0, z_center=0.0):
    w = rounded_rect_wire_yz(width_y / 2.0, height_z / 2.0, radius, x_pos=x_min, y_center=y_center, z_center=z_center)
    return Part.Face(w).extrude(V(x_max - x_min, 0.0, 0.0))


def rounded_rect_wire_xy(x_half, y_half, radius, z_pos=0.0, x_center=0.0, y_center=0.0):
    r = min(radius, x_half - 0.1, y_half - 0.1)
    x0, x1 = x_center - x_half, x_center + x_half
    y0, y1 = y_center - y_half, y_center + y_half
    c = r * (1.0 - math.sqrt(0.5))
    edges = [
        Part.makeLine(V(x1, y1 - r, z_pos), V(x1, y0 + r, z_pos)),
        Part.Arc(V(x1, y0 + r, z_pos), V(x1 - c, y0 + c, z_pos), V(x1 - r, y0, z_pos)).toShape(),
        Part.makeLine(V(x1 - r, y0, z_pos), V(x0 + r, y0, z_pos)),
        Part.Arc(V(x0 + r, y0, z_pos), V(x0 + c, y0 + c, z_pos), V(x0, y0 + r, z_pos)).toShape(),
        Part.makeLine(V(x0, y0 + r, z_pos), V(x0, y1 - r, z_pos)),
        Part.Arc(V(x0, y1 - r, z_pos), V(x0 + c, y1 - c, z_pos), V(x0 + r, y1, z_pos)).toShape(),
        Part.makeLine(V(x0 + r, y1, z_pos), V(x1 - r, y1, z_pos)),
        Part.Arc(V(x1 - r, y1, z_pos), V(x1 - c, y1 - c, z_pos), V(x1, y1 - r, z_pos)).toShape(),
    ]
    return Part.Wire(edges)


def rounded_rect_prism_z(z_min, z_max, len_x, width_y, radius, x_center=0.0, y_center=0.0):
    w = rounded_rect_wire_xy(len_x / 2.0, width_y / 2.0, radius, z_pos=z_min, x_center=x_center, y_center=y_center)
    return Part.Face(w).extrude(V(0.0, 0.0, z_max - z_min))


def rounded_rect_wire_xz(x_half, z_half, radius, y_pos=0.0, x_center=0.0, z_center=0.0):
    r = min(radius, x_half - 0.1, z_half - 0.1)
    x0, x1 = x_center - x_half, x_center + x_half
    z0, z1 = z_center - z_half, z_center + z_half
    c = r * (1.0 - math.sqrt(0.5))
    edges = [
        Part.makeLine(V(x1, y_pos, z1 - r), V(x1, y_pos, z0 + r)),
        Part.Arc(V(x1, y_pos, z0 + r), V(x1 - c, y_pos, z0 + c), V(x1 - r, y_pos, z0)).toShape(),
        Part.makeLine(V(x1 - r, y_pos, z0), V(x0 + r, y_pos, z0)),
        Part.Arc(V(x0 + r, y_pos, z0), V(x0 + c, y_pos, z0 + c), V(x0, y_pos, z0 + r)).toShape(),
        Part.makeLine(V(x0, y_pos, z0 + r), V(x0, y_pos, z1 - r)),
        Part.Arc(V(x0, y_pos, z1 - r), V(x0 + c, y_pos, z1 - c), V(x0 + r, y_pos, z1)).toShape(),
        Part.makeLine(V(x0 + r, y_pos, z1), V(x1 - r, y_pos, z1)),
        Part.Arc(V(x1 - r, y_pos, z1), V(x1 - c, y_pos, z1 - c), V(x1, y_pos, z1 - r)).toShape(),
    ]
    return Part.Wire(edges)


def rounded_rect_prism_y(y_min, y_max, len_x, height_z, radius, x_center=0.0, z_center=0.0):
    w = rounded_rect_wire_xz(len_x / 2.0, height_z / 2.0, radius, y_pos=y_min, x_center=x_center, z_center=z_center)
    return Part.Face(w).extrude(V(0.0, y_max - y_min, 0.0))


def make_stadium_bar_y(x0, z0, x1, z1, w0, w1, y0, y1):
    if y1 < y0:
        y0, y1 = y1, y0
    dx, dz = x1 - x0, z1 - z0
    L = math.hypot(dx, dz)
    ux, uz = dx / L, dz / L
    nx, nz = -uz, ux
    r0, r1 = w0 / 2.0, w1 / 2.0
    sin_a = max(-0.98, min(0.98, (r0 - r1) / L))
    cos_a = math.sqrt(1.0 - sin_a * sin_a)
    p0_t = V(x0 + r0 * (nx * cos_a + ux * sin_a), y0, z0 + r0 * (nz * cos_a + uz * sin_a))
    p1_t = V(x1 + r1 * (nx * cos_a + ux * sin_a), y0, z1 + r1 * (nz * cos_a + uz * sin_a))
    p1_e = V(x1 + r1 * ux, y0, z1 + r1 * uz)
    p1_b = V(x1 + r1 * (-nx * cos_a + ux * sin_a), y0, z1 + r1 * (-nz * cos_a + uz * sin_a))
    p0_b = V(x0 + r0 * (-nx * cos_a + ux * sin_a), y0, z0 + r0 * (-nz * cos_a + uz * sin_a))
    p0_e = V(x0 - r0 * ux, y0, z0 - r0 * uz)
    edges = [
        Part.makeLine(p0_t, p1_t),
        Part.Arc(p1_t, p1_e, p1_b).toShape(),
        Part.makeLine(p1_b, p0_b),
        Part.Arc(p0_b, p0_e, p0_t).toShape(),
    ]
    return Part.Face(Part.Wire(edges)).extrude(V(0.0, y1 - y0, 0.0))


def make_arc_stroke_yz(cy, cz, radius, stroke_w, ang_start_deg, ang_end_deg, x0, x1):
    n = 16
    ro = radius + stroke_w / 2.0
    ri = radius - stroke_w / 2.0
    rc = stroke_w / 2.0
    a0, a1 = math.radians(ang_start_deg), math.radians(ang_end_deg)

    def pt(r, a):
        return V(x0, cy + r * math.cos(a), cz + r * math.sin(a))

    outer_pts = [pt(ro, a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    inner_pts = [pt(ri, a1 + (a0 - a1) * i / n) for i in range(n + 1)]
    d = 1.0 if a1 > a0 else -1.0
    c1 = V(x0, cy + radius * math.cos(a1) - rc * d * math.sin(a1), cz + radius * math.sin(a1) + rc * d * math.cos(a1))
    c0 = V(x0, cy + radius * math.cos(a0) + rc * d * math.sin(a0), cz + radius * math.sin(a0) - rc * d * math.cos(a0))
    edges = [
        Part.BSplineCurve(outer_pts).toShape(),
        Part.Arc(outer_pts[-1], c1, inner_pts[0]).toShape(),
        Part.BSplineCurve(inner_pts).toShape(),
        Part.Arc(inner_pts[-1], c0, outer_pts[0]).toShape(),
    ]
    return Part.Face(Part.Wire(edges)).extrude(V(x1 - x0, 0.0, 0.0))


def make_coil_spring_between(p_start, p_end, coil_radius=6.2, wire_radius=1.15, turns=5.5):
    """Build a TRUE 3D helical spring solid swept between p_start and p_end."""
    axis = p_end.sub(p_start)
    length = axis.Length
    direction = App.Vector(axis).normalize()

    pitch = length / turns
    helix = Part.makeHelix(pitch, length, coil_radius)
    # Build circular wire profile perpendicular to helix start tangent
    # Helix starts at (coil_radius, 0, 0) with tangent (0, coil_radius, pitch/(2*pi))
    tan_vec = App.Vector(0.0, coil_radius, pitch / (2.0 * math.pi)).normalize()
    prof_edge = Part.makeCircle(wire_radius, V(coil_radius, 0.0, 0.0), tan_vec)
    prof_wire = Part.Wire([prof_edge])
    spring = Part.Wire(helix).makePipeShell([prof_wire], True, True)

    # Rotate local +Z onto target direction and translate to p_start
    z_vec = V(0, 0, 1)
    rot = App.Rotation(z_vec, direction)
    pl = App.Placement(p_start, rot)
    spring.Placement = pl
    return spring


def make_cyl_between(p0, p1, radius):
    axis = p1.sub(p0)
    length = axis.Length
    return Part.makeCylinder(radius, length, p0, App.Vector(axis).normalize())


def make_hex_bolt(axis_dir, pos, head_r=2.8, head_h=2.4, shank_r=1.5, shank_h=0.0):
    d = App.Vector(axis_dir).normalize()
    pts = []
    # Local along +Z then orient
    for k in range(6):
        a = math.radians(k * 60.0)
        pts.append(V(head_r * math.cos(a), head_r * math.sin(a), 0.0))
    pts.append(pts[0])
    head = Part.Face(Part.makePolygon(pts)).extrude(V(0, 0, head_h))
    if shank_h > 0.1:
        shank = Part.makeCylinder(shank_r, shank_h, V(0, 0, -shank_h), V(0, 0, 1))
        bolt = safe_fuse([head, shank])
    else:
        bolt = head
    bolt.Placement = App.Placement(pos, App.Rotation(V(0, 0, 1), d))
    return bolt


def safe_fuse(shapes):
    valid = [s for s in shapes if s is not None and not s.isNull()]
    if not valid:
        return None
    if len(valid) == 1:
        return valid[0]
    acc = valid[0]
    for s in valid[1:]:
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
    return Part.makeCompound([s for s in shapes if s is not None and not s.isNull()])


def translate_shape(shape, vec):
    cp = shape.copy()
    cp.translate(V(vec[0], vec[1], vec[2]))
    return cp


# Collector dict: bucket_name -> list of (shape, explode_vec)
def add(buckets, name, shape, explode_vec=(0.0, 0.0, 0.0)):
    if shape is not None and not shape.isNull():
        buckets.setdefault(name, []).append((shape, tuple(float(c) for c in explode_vec)))


# ---------------------------------------------------------------------------
# Sub-Assembly Builders
# ---------------------------------------------------------------------------
def build_wheels_and_qdd(buckets):
    """Tires (140x36 with radial+circumferential tread), 6-spoke CNC rims, finned QDD pancake motors."""
    for side in (1.0, -1.0):
        yc = side * WHEEL_Y_MID
        hw = TIRE_W / 2.0  # 18 mm

        # 1) Grooved solid rubber tire (OD 140 x 36 mm, Y=±144..±180, bottom Z=0)
        prof = [
            (46.0, -hw + 2.0),
            (49.5, -hw + 0.5),
            (56.5, -hw),
            (63.0, -hw + 1.2),
            (67.5, -hw + 3.8),
            (69.5, -hw + 5.6),
        ]
        # 4 crisp circumferential grooves across tread
        ty0, ty1 = -hw + 6.0, hw - 6.0
        for g in range(4):
            gy = ty0 + (ty1 - ty0) * (g + 0.5) / 4.0
            prof.extend([
                (70.0, gy - 1.0),
                (67.2, gy - 0.7),
                (67.2, gy + 0.7),
                (70.0, gy + 1.0),
            ])
        prof.extend([
            (69.5, hw - 5.6),
            (67.5, hw - 3.8),
            (63.0, hw - 1.2),
            (56.5, hw),
            (49.5, hw - 0.5),
            (46.0, hw - 2.0),
            (45.5, hw - 5.0),
            (49.5, hw - 7.0),
            (49.5, -hw + 7.0),
            (45.5, -hw + 5.0),
        ])
        tire = make_revolve_y(prof, WHEEL_X, WHEEL_Z, y_offset=yc)

        # Cut 24 crisp radial tread shoulder notches around both shoulders
        notch_cutters = []
        for k in range(24):
            ang = math.radians(k * 15.0)
            for sgn in (-1.0, 1.0):
                nc = make_box_center(0, 0, 0, 5.5, 9.0, 2.4)
                nc.translate(V(69.2, sgn * (hw - 4.0), 0.0))
                nc.rotate(V(0, 0, 0), V(0, 1, 0), math.degrees(ang))
                nc.translate(V(WHEEL_X, yc, WHEEL_Z))
                notch_cutters.append(nc)
        tire = tire.cut(make_compound(notch_cutters))
        add(buckets, "tires_rubber", tire, (0.0, side * 190.0, 0.0))

        # 2) 6-Spoke CNC Aluminum Rim (OD 92 mm) + axle cap + 6x M3 flange bolts
        rim_barrel = make_revolve_y([
            (41.5, -14.0),
            (46.0, -14.0),
            (46.0, 15.0),
            (44.2, 16.0),
            (41.5, 14.5),
            (41.5, -14.0),
        ] if side > 0 else [
            (41.5, 14.0),
            (46.0, 14.0),
            (46.0, -15.0),
            (44.2, -16.0),
            (41.5, -14.5),
            (41.5, 14.0),
        ], WHEEL_X, WHEEL_Z, y_offset=yc)
        hub_y0 = side * (WHEEL_Y_MID - 12.0)
        hub_y1 = side * (WHEEL_Y_MID + 14.0)
        rim_hub = make_cyl_y(WHEEL_X, WHEEL_Z, hub_y0, hub_y1, 21.0)
        # Machined recessed outer face ring
        rim_hub = rim_hub.cut(make_cyl_y(WHEEL_X, WHEEL_Z, side * (WHEEL_Y_MID + 11.0), side * (WHEEL_Y_MID + 15.5), 11.5))

        spokes = []
        for k in range(6):
            ang = k * 60.0
            sp = make_box_center(0, 0, 0, 26.0, 9.0, 9.5)
            sp.translate(V(31.0, 0.0, 0.0))
            sp.rotate(V(0, 0, 0), V(0, 1, 0), ang)
            sp.translate(V(WHEEL_X, side * (WHEEL_Y_MID + 5.0), WHEEL_Z))
            spokes.append(sp)
        rim = safe_fuse([rim_barrel, rim_hub] + spokes)
        add(buckets, "rims_cnc_silver", rim, (0.0, side * 140.0, 0.0))

        # Central machined axle cap (chrome_steel) + 6x M3 flange bolts
        axle_cap = make_cyl_y(WHEEL_X, WHEEL_Z, side * (WHEEL_Y_MID + 10.5), side * (WHEEL_Y_MID + 14.8), 10.8)
        add(buckets, "chrome_steel", axle_cap, (0.0, side * 155.0, 0.0))
        for k in range(6):
            a = math.radians(k * 60.0 + 30.0)
            bx = WHEEL_X + 16.0 * math.cos(a)
            bz = WHEEL_Z + 16.0 * math.sin(a)
            b = make_hex_bolt((0, side, 0), V(bx, side * (WHEEL_Y_MID + 14.0), bz), head_r=2.4, head_h=2.4)
            add(buckets, "metal_fasteners", b, (0.0, side * 165.0, 0.0))

        # 3) Real QDD Pancake Motor (OD 96 x 40 mm, Y=±102..±142 mm) with radial cooling fins!
        y_q0 = side * QDD_Y_IN          # ±102
        y_q1 = side * (QDD_Y_IN + 26.0) # ±128 (main stator housing OD 96)
        y_q2 = side * (QDD_Y_IN + 36.0) # ±138 (planetary shoulder OD 58)
        y_q3 = side * QDD_Y_OUT         # ±142 (output pilot OD 48)
        qdd_core = make_cyl_y(WHEEL_X, WHEEL_Z, y_q0, y_q1, QDD_R - 3.0)
        qdd_ring_in = make_cyl_y(WHEEL_X, WHEEL_Z, y_q0, side * (QDD_Y_IN + 5.0), QDD_R)
        qdd_ring_out = make_cyl_y(WHEEL_X, WHEEL_Z, side * (QDD_Y_IN + 22.0), y_q1, QDD_R)
        fins = []
        for k in range(24):
            a = k * 15.0
            fin = make_box_center(0, 0, 0, 6.0, 17.5, 2.8)
            fin.translate(V(QDD_R - 2.8, 0.0, 0.0))
            fin.rotate(V(0, 0, 0), V(0, 1, 0), a)
            fin.translate(V(WHEEL_X, side * (QDD_Y_IN + 13.5), WHEEL_Z))
            fins.append(fin)
        qdd_step = make_cyl_y(WHEEL_X, WHEEL_Z, y_q1, y_q2, 29.0)  # OD 58 mm planetary shoulder
        qdd_out = make_cyl_y(WHEEL_X, WHEEL_Z, y_q2, side * 146.0, 24.0)  # mates into wheel hub
        # Power / CAN cable exit gland facing inner shin
        gland = make_cyl_z(WHEEL_X - 30.0, side * (QDD_Y_IN + 8.0), WHEEL_Z + 28.0, WHEEL_Z + 48.0, 6.5)
        gland_nut = make_cyl_z(WHEEL_X - 30.0, side * (QDD_Y_IN + 8.0), WHEEL_Z + 44.0, WHEEL_Z + 52.0, 5.2)
        qdd = safe_fuse([qdd_core, qdd_ring_in, qdd_ring_out, qdd_step, qdd_out, gland, gland_nut] + fins)
        add(buckets, "qdd_motors", qdd, (0.0, side * 88.0, 0.0))

        # 8x M3 bolts on QDD planetary shoulder + 8x on outer stator face
        for k in range(8):
            a = math.radians(k * 45.0)
            bx = WHEEL_X + 24.0 * math.cos(a)
            bz = WHEEL_Z + 24.0 * math.sin(a)
            add(
                buckets, "metal_fasteners",
                make_hex_bolt((0, side, 0), V(bx, y_q2, bz), head_r=2.1, head_h=2.0),
                (0.0, side * 98.0, 0.0),
            )
            bx2 = WHEEL_X + 41.0 * math.cos(a)
            bz2 = WHEEL_Z + 41.0 * math.sin(a)
            add(
                buckets, "metal_fasteners",
                make_hex_bolt((0, side, 0), V(bx2, y_q1, bz2), head_r=2.0, head_h=1.8),
                (0.0, side * 95.0, 0.0),
            )


def build_legs_servos_coilovers(buckets):
    """CNC 6061 truss legs, 4x Smart Bus Servos, double-shear U-brackets, 6802ZZ bearings & real coilovers."""
    for side in (1.0, -1.0):
        # --- 1) Hip Smart Bus Servo (55 x 28 x 46 mm at (0, ±94, 355)) ---
        # Positioned with servo shaft coaxial with (HIP_X, *, HIP_Z)
        hip_servo = make_box_center(HIP_X - 12.0, side * 80.0, HIP_Z, 55.0, 28.0, 46.0)
        hip_horn = make_cyl_y(HIP_X, HIP_Z, side * 94.0, side * 102.0, 12.5)
        add(buckets, "servos_dark", safe_fuse([hip_servo, hip_horn]), (0.0, side * 26.0, 0.0))

        # Double-shear CNC aluminum U-bracket hugging hip servo horn + opposite 6802ZZ bearing
        u_inner = make_cyl_y(HIP_X, HIP_Z, side * 86.0, side * 91.0, 24.0)
        u_outer = make_cyl_y(HIP_X, HIP_Z, side * 124.0, side * 129.0, 24.0)
        # Rear bridge strap connecting inner & outer shear plates behind the servo
        u_bridge = make_box_center(HIP_X - 42.0, side * 107.5, HIP_Z, 8.0, 43.0, 32.0)
        u_arm_in = make_box_center(HIP_X - 21.0, side * 88.5, HIP_Z, 42.0, 5.0, 32.0)
        u_arm_out = make_box_center(HIP_X - 21.0, side * 126.5, HIP_Z, 42.0, 5.0, 32.0)
        hip_yoke = safe_fuse([u_inner, u_outer, u_bridge, u_arm_in, u_arm_out])
        hip_yoke = hip_yoke.cut(make_cyl_y(HIP_X, HIP_Z, side * 123.0, side * 131.0, 12.0))
        # Lower chassis coilover clevis ear at (-65, ±96, 300)
        clevis_lo = safe_fuse([
            make_box_center(STRUT_CHASSIS[0], side * 92.0, STRUT_CHASSIS[1], 16.0, 14.0, 14.0),
            make_cyl_y(STRUT_CHASSIS[0], STRUT_CHASSIS[1], side * 85.0, side * 101.0, 7.0),
        ])
        add(buckets, "aluminum_cnc", hip_yoke, (0.0, side * 42.0, 0.0))
        add(buckets, "aluminum_cnc", clevis_lo, (0.0, side * 12.0, 0.0))

        # 6802ZZ outer bearing ring + M4 pivot bolt
        add(buckets, "chrome_steel", make_tube_y(HIP_X, HIP_Z, side * 124.5, side * 129.5, 12.0, 7.5), (0.0, side * 46.0, 0.0))
        add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(HIP_X, side * 129.5, HIP_Z), head_r=4.6, head_h=3.6), (0.0, side * 52.0, 0.0))

        # --- 2) Upper Thigh CNC 6061 Aluminum Truss Link (Hip -> Knee, Y=±108..±126) ---
        ty0, ty1 = side * 108.0, side * 125.0
        thigh = make_stadium_bar_y(HIP_X, HIP_Z, KNEE_X, KNEE_Z, 44.0, 38.0, ty0, ty1)
        # Cut 3 crisp machined weight-relief pockets along thigh centerline!
        pockets = []
        for t0, t1, w in ((0.18, 0.34, 18.0), (0.42, 0.58, 17.0), (0.66, 0.82, 16.0)):
            px0 = HIP_X + (KNEE_X - HIP_X) * t0
            pz0 = HIP_Z + (KNEE_Z - HIP_Z) * t0
            px1 = HIP_X + (KNEE_X - HIP_X) * t1
            pz1 = HIP_Z + (KNEE_Z - HIP_Z) * t1
            pockets.append(make_stadium_bar_y(px0, pz0, px1, pz1, w, w - 1.5, side * 106.0, side * 128.0))
        thigh = thigh.cut(make_compound(pockets))
        # Mid-thigh coilover clevis bracket at (-46, ±98, 266)
        clevis_hi = make_box_center(STRUT_THIGH[0], side * 103.0, STRUT_THIGH[1], 14.0, 14.0, 14.0)
        thigh = safe_fuse([thigh, clevis_hi])
        # Pivot bores
        thigh = thigh.cut(make_cyl_y(HIP_X, HIP_Z, side * 106.0, side * 128.0, 10.5))
        thigh = thigh.cut(make_cyl_y(KNEE_X, KNEE_Z, side * 106.0, side * 128.0, 9.5))
        add(buckets, "aluminum_cnc", thigh, (0.0, side * 56.0, 0.0))

        # Slim satin-white aerodynamic outer fairing plate bolted onto thigh
        fair_p = make_stadium_bar_y(
            HIP_X + (KNEE_X - HIP_X) * 0.14, HIP_Z + (KNEE_Z - HIP_Z) * 0.14,
            HIP_X + (KNEE_X - HIP_X) * 0.86, HIP_Z + (KNEE_Z - HIP_Z) * 0.86,
            26.0, 22.0, side * 125.0, side * 128.5
        )
        add(buckets, "fairing_white", fair_p, (0.0, side * 78.0, 0.0))
        for t in (0.24, 0.76):
            bx = HIP_X + (KNEE_X - HIP_X) * t
            bz = HIP_Z + (KNEE_Z - HIP_Z) * t
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(bx, side * 128.5, bz), head_r=2.4, head_h=1.8), (0.0, side * 86.0, 0.0))

        # --- 3) REAL Coilover Gravity-Compensation Strut (Chassis -> Mid-Thigh) ---
        p_s0 = V(STRUT_CHASSIS[0], side * 96.0, STRUT_CHASSIS[1])
        p_s1 = V(STRUT_THIGH[0], side * 96.0, STRUT_THIGH[1])
        s_dir = p_s1.sub(p_s0).normalize()
        s_len = p_s1.sub(p_s0).Length
        # Chrome damper shaft
        add(buckets, "chrome_steel", make_cyl_between(p_s0, p_s1, 3.0), (0.0, side * 38.0, 0.0))
        # Upper dark damper body sleeve
        add(buckets, "servos_dark", make_cyl_between(p_s0, p_s0 + s_dir * (s_len * 0.48), 5.6), (0.0, side * 38.0, 0.0))
        # Red anodized preload collar + lower spring perch
        collar_top = make_cyl_between(p_s0 + s_dir * (s_len * 0.14), p_s0 + s_dir * (s_len * 0.24), 8.2)
        perch_bot = make_cyl_between(p_s1 - s_dir * (s_len * 0.14), p_s1 - s_dir * (s_len * 0.05), 8.2)
        # REAL 3D helical coil spring!
        spring_p0 = p_s0 + s_dir * (s_len * 0.23)
        spring_p1 = p_s1 - s_dir * (s_len * 0.13)
        coil = make_coil_spring_between(spring_p0, spring_p1, coil_radius=6.6, wire_radius=1.25, turns=5.5)
        add(buckets, "coil_spring_red", safe_fuse([collar_top, perch_bot, coil]), (0.0, side * 44.0, 0.0))

        # --- 4) Knee Smart Bus Servo (STS3215: 45.2 x 24.7 x 35 mm) inside Double-Shear U-Bracket ---
        knee_servo = make_box_center(KNEE_X + 10.0, side * 99.0, KNEE_Z, 45.2, 24.7, 35.0)
        add(buckets, "servos_dark", knee_servo, (0.0, side * 52.0, 0.0))

        # Double-shear CNC aluminum U-bracket at knee tying thigh & shin
        ku_in = make_cyl_y(KNEE_X, KNEE_Z, side * 83.0, side * 87.0, 21.0)
        ku_out = make_cyl_y(KNEE_X, KNEE_Z, side * 112.0, side * 116.5, 21.0)
        ku_br = make_box_center(KNEE_X - 18.0, side * 100.0, KNEE_Z, 7.0, 33.5, 26.0)
        knee_yoke = safe_fuse([ku_in, ku_out, ku_br]).cut(make_cyl_y(KNEE_X, KNEE_Z, side * 111.0, side * 118.0, 10.5))
        add(buckets, "aluminum_cnc", knee_yoke, (0.0, side * 56.0, 0.0))
        add(buckets, "chrome_steel", make_tube_y(KNEE_X, KNEE_Z, side * 112.5, side * 117.0, 10.5, 6.2), (0.0, side * 62.0, 0.0))
        add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(KNEE_X, side * 125.5, KNEE_Z), head_r=4.2, head_h=3.4), (0.0, side * 68.0, 0.0))

        # --- 5) Lower Shin CNC Aluminum Fork (Knee -> Wheel Axle, flares to 4-bolt OD 96 QDD flange) ---
        shin = make_stadium_bar_y(KNEE_X, KNEE_Z, WHEEL_X, WHEEL_Z, 36.0, 44.0, side * 87.0, side * 102.0)
        # 2 machined weight-relief pockets along shin
        spocks = []
        for t0, t1, w in ((0.22, 0.44, 15.0), (0.54, 0.72, 16.0)):
            sx0 = KNEE_X + (WHEEL_X - KNEE_X) * t0
            sz0 = KNEE_Z + (WHEEL_Z - KNEE_Z) * t0
            sx1 = KNEE_X + (WHEEL_X - KNEE_X) * t1
            sz1 = KNEE_Z + (WHEEL_Z - KNEE_Z) * t1
            spocks.append(make_stadium_bar_y(sx0, sz0, sx1, sz1, w, w + 1.0, side * 85.0, side * 104.0))
        shin = shin.cut(make_compound(spocks))
        # Flared OD 96 mm 4-bolt mounting flange mated flush to inner QDD motor face (Y=±102 mm)
        qdd_flange = make_cyl_y(WHEEL_X, WHEEL_Z, side * 95.0, side * 102.0, QDD_R)
        shin = safe_fuse([shin, qdd_flange])
        # Center cable bore through flange
        shin = shin.cut(make_cyl_y(WHEEL_X, WHEEL_Z, side * 93.0, side * 104.0, 14.0))
        add(buckets, "aluminum_cnc", shin, (0.0, side * 62.0, 0.0))

        # 4x M4 flange bolts visible on inner shin flange
        for k in range(4):
            a = math.radians(k * 90.0 + 45.0)
            bx = WHEEL_X + 38.0 * math.cos(a)
            bz = WHEEL_Z + 38.0 * math.sin(a)
            add(buckets, "metal_fasteners", make_hex_bolt((0, -side, 0), V(bx, side * 95.0, bz), head_r=2.8, head_h=2.6), (0.0, side * 60.0, 0.0))

        # 2x black cable-retention clips along inner rear edge of shin
        for t in (0.35, 0.65):
            cx = KNEE_X + (WHEEL_X - KNEE_X) * t - 18.0
            cz = KNEE_Z + (WHEEL_Z - KNEE_Z) * t - 4.0
            clip = make_box_center(cx, side * 94.5, cz, 8.0, 10.0, 9.0)
            add(buckets, "battery_holders_black", clip, (0.0, side * 62.0, 0.0))


def build_torso_and_internals(buckets):
    """CNC 6061 torso skeleton + 12-cell 21700 + STM32/IMU + RPi5/AI HAT+ + speaker + chin pod + armor fairings."""
    # --- 1) CNC 6061 Structural Skeleton (anchor at origin in exploded view!) ---
    side_walls = []
    for side in (1.0, -1.0):
        sw = make_box_center(-2.0, side * SIDE_WALL_Y, 358.0, 160.0, SIDE_WALL_T, 176.0)
        # Lightening windows avoiding hip servo & coilover ear
        sw = sw.cut(make_box_center(46.0, side * SIDE_WALL_Y, 392.0, 34.0, 10.0, 48.0))
        sw = sw.cut(make_box_center(-46.0, side * SIDE_WALL_Y, 392.0, 32.0, 10.0, 48.0))
        sw = sw.cut(make_box_center(42.0, side * SIDE_WALL_Y, 308.0, 38.0, 10.0, 40.0))
        # Hip servo rectangular cutout window
        sw = sw.cut(make_box_center(HIP_X - 12.0, side * SIDE_WALL_Y, HIP_Z, 56.0, 10.0, 47.0))
        side_walls.append(sw)

    deck_bot = rounded_rect_prism_z(DECK_BOT_Z - 2.0, DECK_BOT_Z + 2.0, 164.0, 172.0, 8.0, x_center=-2.0)
    deck_mid = rounded_rect_prism_z(DECK_MID_Z - 2.0, DECK_MID_Z + 2.0, 160.0, 172.0, 8.0, x_center=-2.0)
    deck_top = rounded_rect_prism_z(DECK_TOP_Z - 2.0, DECK_TOP_Z + 2.0, 156.0, 172.0, 8.0, x_center=-2.0)
    # 4x Ø10 mm CNC standoffs tying all 3 decks rigidly together
    standoffs = []
    for px in (-68.0, 64.0):
        for py in (-72.0, 72.0):
            standoffs.append(make_cyl_z(px, py, DECK_BOT_Z + 2.0, DECK_TOP_Z - 2.0, 5.0))
    skeleton = safe_fuse([deck_bot, deck_mid, deck_top] + side_walls + standoffs)
    add(buckets, "aluminum_cnc", skeleton, (0.0, 0.0, 0.0))

    # 2x rubber bumper/rest pads under torso belly (Z=262..270 mm)
    for py in (-52.0, 52.0):
        add(buckets, "rubber_pads", rounded_rect_prism_z(262.0, 270.0, 96.0, 18.0, 5.0, x_center=0.0, y_center=py), (0.0, 0.0, -32.0))

    # --- 2) Real 6S2P 21700 Battery Pack (12 distinct cells, lowest CoM Z=276..326 mm) ---
    bat_exp = (128.0, 0.0, -68.0)
    cells = []
    busbars = []
    for row_z in (289.0, 311.5):
        for col in range(6):
            cx = -57.5 + col * 23.0
            cells.append(make_cyl_y(cx, row_z, -33.5, 33.5, 10.5))
            # Nickel busbar strips spanning paired cells on outer faces
            if col < 5 and col % 2 == 0:
                busbars.append(make_box_center(cx + 11.5, 35.8, row_z, 26.0, 1.0, 8.0))
                busbars.append(make_box_center(cx + 11.5, -35.8, row_z, 26.0, 1.0, 8.0))
    # 2 blue PVC retaining straps around pack
    strap1 = rounded_rect_prism_y(-37.0, 37.0, 138.0, 48.0, 6.0, x_center=0.0, z_center=300.2).cut(
        rounded_rect_prism_y(-38.0, 38.0, 134.5, 44.5, 5.0, x_center=0.0, z_center=300.2)
    )
    add(buckets, "battery_blue", safe_fuse(cells + [strap1.common(make_box_center(-26.0, 0.0, 300.0, 12.0, 80.0, 56.0)),
                                                    strap1.common(make_box_center(26.0, 0.0, 300.0, 12.0, 80.0, 56.0))]), bat_exp)
    add(buckets, "chrome_steel", safe_fuse(busbars), bat_exp)
    # Black honeycomb cell holders clamping both cell ends
    h_l = make_box_center(0.0, 32.5, 300.2, 140.0, 5.5, 47.0)
    h_r = make_box_center(0.0, -32.5, 300.2, 140.0, 5.5, 47.0)
    add(buckets, "battery_holders_black", safe_fuse([h_l, h_r]), bat_exp)
    # Smart BMS PCB on top of 21700 pack
    bms = make_box_center(0.0, 0.0, 325.2, 118.0, 44.0, 2.0)
    add(buckets, "pcb_green", bms, bat_exp)
    # Yellow XT60 power connector plugged on front edge
    xt60 = rounded_rect_prism_x(64.0, 79.0, 16.0, 8.6, 3.0, y_center=-24.0, z_center=300.0)
    add(buckets, "xt60_yellow", xt60, bat_exp)
    add(buckets, "copper_brass", safe_fuse([
        make_cyl_x(-27.2, 300.0, 77.0, 82.0, 2.0),
        make_cyl_x(-20.8, 300.0, 77.0, 82.0, 2.0),
    ]), bat_exp)

    # --- 3) STM32 Carrier & Power PCB (145 x 100 x 1.6 mm, Z=348..368) ---
    stm_exp = (14.0, 0.0, 48.0)
    # 4 brass M3 standoffs
    stm_so = [make_cyl_z(sx, sy, DECK_MID_Z + 2.0, 348.0, 2.8) for sx in (-62.0, 62.0) for sy in (-42.0, 42.0)]
    add(buckets, "copper_brass", safe_fuse(stm_so), stm_exp)
    stm_pcb = make_box_center(0.0, 0.0, 349.0, 145.0, 100.0, 2.0)
    add(buckets, "pcb_green", stm_pcb, stm_exp)
    # LQFP-64 STM32 chip, 2x buck inductors
    mcu = make_box_center(-24.0, 0.0, 351.8, 16.0, 16.0, 3.6)
    ind1 = make_box_center(-50.0, -24.0, 353.5, 13.0, 13.0, 7.0)
    ind2 = make_box_center(-50.0, 0.0, 353.5, 13.0, 13.0, 7.0)
    add(buckets, "servos_dark", safe_fuse([mcu, ind1, ind2]), stm_exp)
    # IMU ICM-42688-P centered RIGHT ON WHEEL AXIS (X=0, Y=0, Z=355) on vibration-damping pad!
    imu_pad = make_box_center(0.0, 0.0, 352.0, 18.0, 18.0, 4.0)
    imu_pcb = make_box_center(0.0, 0.0, 354.8, 14.0, 14.0, 1.6)
    imu_ic = make_box_center(0.0, 0.0, 356.2, 5.0, 5.0, 1.2)
    add(buckets, "rubber_pads", imu_pad, stm_exp)
    add(buckets, "pcb_green", imu_pcb, stm_exp)
    add(buckets, "servos_dark", imu_ic, stm_exp)
    # 4 electrolytic capacitor cans (chrome_steel) + 25A blade fuse (coil_spring_red) + white CAN/Servo headers
    caps = [make_cyl_z(-50.0, cy, 350.0, 365.0, 5.0) for cy in (20.0, 34.0)] + \
           [make_cyl_z(34.0, cy, 350.0, 365.0, 5.0) for cy in (20.0, 34.0)]
    add(buckets, "chrome_steel", safe_fuse(caps), stm_exp)
    add(buckets, "coil_spring_red", make_box_center(52.0, -28.0, 357.5, 19.0, 6.0, 15.0), stm_exp)  # 25A blade fuse
    hdrs = [
        make_box_center(62.0, 0.0, 354.5, 8.0, 22.0, 9.0),
        make_box_center(62.0, 26.0, 354.5, 8.0, 18.0, 9.0),
        make_box_center(22.0, -39.0, 354.5, 28.0, 8.0, 9.0),
    ]
    add(buckets, "fairing_white", safe_fuse(hdrs), stm_exp)

    # --- 4) Raspberry Pi 5 (8GB) + Active Cooler + AI HAT+ (Hailo-8L) (85x56x38 mm, Z=378..438) ---
    rpi_exp = (26.0, 0.0, 128.0)
    rpi_pcb = make_box_center(8.0, 0.0, 383.0, 56.0, 85.0, 1.8)
    hat_pcb = make_box_center(8.0, 0.0, 412.0, 56.0, 65.0, 1.8)
    add(buckets, "pcb_green", safe_fuse([rpi_pcb, hat_pcb]), rpi_exp)
    # Blue USB 3.0, black USB 2.0, silver Ethernet ports along side (-Y)
    add(buckets, "rpi_ports_blue", make_box_center(14.0, -35.0, 391.5, 14.0, 17.0, 15.5), rpi_exp)
    add(buckets, "servos_dark", make_box_center(-3.0, -35.0, 391.5, 14.0, 17.0, 15.5), rpi_exp)
    add(buckets, "chrome_steel", make_box_center(29.0, -34.0, 391.0, 15.5, 20.0, 14.0), rpi_exp)
    # 40-pin GPIO strip + PCIe FFC ribbon
    add(buckets, "servos_dark", make_box_center(-15.0, 0.0, 388.5, 5.2, 51.0, 9.0), rpi_exp)
    add(buckets, "copper_brass", make_box_center(37.0, 12.0, 397.5, 1.5, 12.0, 29.0), rpi_exp)
    # Finned aluminum Active Cooler + blower fan shroud
    cooler_base = make_box_center(8.0, 8.0, 388.5, 42.0, 42.0, 9.0)
    c_fins = [make_box_center(-11.0 + i * 6.0, 8.0, 396.5, 2.0, 40.0, 7.0) for i in range(7)]
    add(buckets, "aluminum_cnc", safe_fuse([cooler_base] + c_fins), rpi_exp)
    fan_shroud = make_tube_z(8.0, -4.0, 392.0, 402.0, 16.0, 13.0)
    hailo_m2 = make_box_center(8.0, 2.0, 415.5, 22.0, 42.0, 4.5)
    add(buckets, "servos_dark", safe_fuse([fan_shroud, hailo_m2]), rpi_exp)
    # 4 brass M2.5 standoffs between Pi 5 & AI HAT+
    rpi_so = [make_cyl_z(sx, sy, 384.0, 411.0, 2.3) for sx in (-16.0, 32.0) for sy in (-28.0, 28.0)]
    add(buckets, "copper_brass", safe_fuse(rpi_so), rpi_exp)

    # --- 5) 10W Acoustic Speaker Chamber (X=-68 mm, Z=385..438 mm) ---
    spk_exp = (-118.0, 0.0, 24.0)
    spk = rounded_rect_prism_x(-81.0, -55.0, 74.0, 54.0, 9.0, z_center=411.5)
    spk = spk.cut(make_cyl_x(0.0, 411.5, -83.0, -73.0, 21.0))
    spk = safe_fuse([spk, make_cyl_x(0.0, 411.5, -76.0, -72.0, 9.5)])
    add(buckets, "speaker_chamber", spk, spk_exp)

    # --- 6) Chin Sensor Pod (X=+90..+102 mm, Z=285..318 mm, -20° cam + 2x VL53L1X) ---
    chin_exp = (218.0, 0.0, -28.0)
    pod = rounded_rect_prism_x(86.0, 100.0, 122.0, 31.0, 11.0, z_center=301.5)
    lcam = make_cyl_x(0.0, 0.0, -4.0, 7.5, 9.5).cut(make_cyl_x(0.0, 0.0, 2.5, 8.5, 6.2))
    lcam.rotate(V(0, 0, 0), V(0, 1, 0), 20.0)  # -20° downward tilt
    lcam.translate(V(96.0, 0.0, 301.5))
    pod = pod.cut(make_cyl_x(48.0, 300.0, 94.0, 102.0, 5.2)).cut(make_cyl_x(-48.0, 300.0, 94.0, 102.0, 5.2))
    add(buckets, "servos_dark", safe_fuse([pod, lcam]), chin_exp)
    add(buckets, "metal_fasteners", make_tube_x(0.0, 0.0, 6.2, 7.6, 8.4, 6.6), chin_exp)  # rotated below
    # Fix rotation for lower cam trim ring:
    buckets["metal_fasteners"].pop()
    lcam_trim = make_tube_x(0.0, 0.0, 6.2, 7.6, 8.4, 6.6)
    lcam_trim.rotate(V(0, 0, 0), V(0, 1, 0), 20.0)
    lcam_trim.translate(V(96.0, 0.0, 301.5))
    add(buckets, "metal_fasteners", lcam_trim, chin_exp)

    # --- 7) Modular Armor Fairings (3.0 mm crisp industrial paneling + seams & bolts!) ---
    # 2x ZIRO Red Side Fairings (Y=±95..±102 -> clean hip cutout + diagonal vents!)
    for side in (1.0, -1.0):
        sf_exp = (-108.0, side * 148.0, 0.0)
        sf = rounded_rect_prism_y(side * 96.0, side * 101.0, 174.0, 176.0, 18.0, x_center=-2.0, z_center=358.0)
        # Sculpted circular hip cutout opening revealing double-shear CNC hip yoke + servo!
        sf = sf.cut(make_cyl_y(HIP_X, HIP_Z, side * 93.0, side * 104.0, 36.0))
        # Lower cutout notch for coilover gravity-compensation strut
        sf = sf.cut(make_box_center(-56.0, side * 98.5, 290.0, 48.0, 12.0, 46.0))
        # 4 diagonal cooling vent slots across upper rear quadrant
        vents = []
        for vi in range(4):
            vb = make_box_center(0, 0, 0, 32.0, 12.0, 4.2)
            vb.rotate(V(0, 0, 0), V(0, 1, 0), -32.0)
            vb.translate(V(44.0, side * 98.5, 412.0 - vi * 11.0))
            vents.append(vb)
        sf = sf.cut(make_compound(vents))
        add(buckets, "shell_red", sf, sf_exp)
        # 4 visible M3 hex bolts per side fairing
        for bx, bz in ((-68.0, 424.0), (62.0, 424.0), (62.0, 294.0), (-22.0, 294.0)):
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(bx, side * 101.0, bz), head_r=2.5, head_h=2.0), sf_exp)

    # Satin White Front Belly Fairing (frames Chin Sensor Pod cleanly)
    ff_exp = (210.0, 0.0, -28.0)
    ff = rounded_rect_prism_x(82.0, 95.0, 192.0, 174.0, 20.0, z_center=358.0)
    ff = safe_chamfer_all(ff, 3.0, lambda e: abs(e.CenterOfMass.x - 95.0) < 0.25)
    # Hollow behind face (3 mm wall)
    ff = ff.cut(rounded_rect_prism_x(80.0, 91.5, 182.0, 164.0, 16.0, z_center=358.0))
    # Cutout for Chin Sensor Pod
    ff = ff.cut(rounded_rect_prism_x(88.0, 99.0, 124.0, 33.0, 12.0, z_center=301.5))
    # Clean diagonal vent accent near top front chest
    chest_vents = [make_box_center(94.0, -40.0 + i * 16.0, 416.0, 8.0, 5.0, 22.0) for i in range(6)]
    ff = ff.cut(make_compound(chest_vents))
    add(buckets, "fairing_white", ff, ff_exp)

    # Satin White Rear Service Hatch (with speaker grill, fan vents, power ring, IO bay & red kill-switch!)
    rh_exp = (-205.0, 0.0, 0.0)
    rh = rounded_rect_prism_x(-95.0, -84.0, 184.0, 172.0, 18.0, z_center=358.0)
    rh = safe_chamfer_all(rh, 2.8, lambda e: abs(e.CenterOfMass.x + 95.0) < 0.25)
    rh = rh.cut(rounded_rect_prism_x(-91.5, -82.0, 174.0, 162.0, 15.0, z_center=358.0))
    # Circular dot-matrix speaker grill centered behind 10W acoustic chamber (Z=411.5)
    sholes = [make_cyl_x(0.0, 411.5, -97.0, -90.0, 1.9)]
    for rr, cnt, hr in ((8.0, 6, 1.8), (16.0, 12, 1.7), (24.0, 18, 1.5)):
        for k in range(cnt):
            a = 2.0 * math.pi * k / cnt
            sholes.append(make_cyl_x(rr * math.cos(a), 411.5 + rr * math.sin(a), -97.0, -90.0, hr))
    # RPi5 fan exhaust vertical slots on left/right sides of speaker
    for sy in (-56.0, -48.0, 48.0, 56.0):
        sholes.append(rounded_rect_prism_x(-97.0, -90.0, 4.2, 42.0, 2.0, y_center=sy, z_center=406.0))
    rh = rh.cut(make_compound(sholes))
    # Power ring hole (Ø19 mm at Z=350) + IO bay slot (Z=306)
    rh = rh.cut(make_cyl_x(0.0, 350.0, -97.0, -90.0, 10.2))
    rh = rh.cut(rounded_rect_prism_x(-97.0, -90.0, 82.0, 21.0, 10.0, z_center=306.0))
    add(buckets, "fairing_white", rh, rh_exp)
    # 4 corner M3 hatch bolts
    for by, bz in ((-74.0, 426.0), (74.0, 426.0), (-74.0, 290.0), (74.0, 290.0)):
        add(buckets, "metal_fasteners", make_hex_bolt((-1, 0, 0), V(-95.0, by, bz), head_r=2.5, head_h=2.0), (-218.0, 0.0, 0.0))
    # Stainless LED power ring (Ø19 mm)
    add(buckets, "chrome_steel", make_tube_x(0.0, 350.0, -95.8, -91.2, 9.8, 7.0), (-220.0, 0.0, 0.0))
    add(buckets, "fairing_white", make_cyl_x(0.0, 350.0, -95.2, -91.8, 6.5), (-220.0, 0.0, 0.0))
    # IO Bay dark insert + DC 25.2V port + USB-C + red physical privacy kill-switch
    io_b = rounded_rect_prism_x(-93.8, -89.8, 81.2, 20.2, 9.6, z_center=306.0)
    io_b = io_b.cut(make_cyl_x(24.0, 306.0, -95.0, -88.0, 4.8))
    io_b = io_b.cut(rounded_rect_prism_x(-95.0, -88.0, 10.2, 3.8, 1.6, z_center=306.0))
    io_b = io_b.cut(make_box_center(-92.0, -24.0, 306.0, 5.5, 16.0, 8.2))
    add(buckets, "servos_dark", io_b, (-216.0, 0.0, 0.0))
    add(buckets, "chrome_steel", make_tube_x(24.0, 306.0, -94.4, -90.5, 4.5, 2.4), (-224.0, 0.0, 0.0))
    ks = safe_fuse([
        make_box_center(-93.8, -24.0, 306.0, 4.0, 14.5, 7.2),
        make_box_center(-96.8, -27.0, 306.0, 4.8, 6.2, 7.4),
    ])
    add(buckets, "killswitch_red", ks, (-236.0, 0.0, 0.0))


def build_neck_head_lidar(buckets):
    """Articulated STS3215 Neck Servo, Compact Interactive Head (flush eyes), and open 3-post LD19 LiDAR cage."""
    # --- 1) Neck Pitch Servo (STS3215: 45.2 x 24.7 x 35 mm) + CNC Aluminum U-Bracket ---
    neck_exp = (0.0, 0.0, 195.0)
    neck_servo = make_box_center(HEAD_CX - 5.0, 0.0, 464.0, 45.2, 24.7, 35.0)
    add(buckets, "servos_dark", neck_servo, neck_exp)
    nu_base = make_box_center(HEAD_CX - 5.0, 0.0, 449.0, 56.0, 48.0, 6.0)
    nu_l = make_box_center(HEAD_CX - 5.0, 22.0, 465.0, 34.0, 5.0, 36.0)
    nu_r = make_box_center(HEAD_CX - 5.0, -22.0, 465.0, 34.0, 5.0, 36.0)
    nu_top = make_box_center(HEAD_CX - 5.0, 0.0, 474.5, 64.0, 62.0, 5.0)
    add(buckets, "aluminum_cnc", safe_fuse([nu_base, nu_l, nu_r, nu_top]), neck_exp)

    # --- 2) Compact Interactive Head (208 W x 134 D x 116 H mm, Z=472..588) ---
    head_exp = (0.0, 0.0, 238.0)
    bezel_exp = (145.0, 0.0, 238.0)
    glass_exp = (198.0, 0.0, 238.0)  # EXACT match for screen_eyes_emissive (0.05 mm flush gap!)

    # ZIRO Red outer head shell (hollow 3.0 mm wall!)
    h_out = rounded_rect_prism_x(HEAD_X_MIN, HEAD_X_MAX, HEAD_W, 116.0, 26.0, z_center=HEAD_Z_MID)
    h_out = safe_fillet_all(h_out, 8.0, lambda e: abs(e.CenterOfMass.x - HEAD_X_MIN) < 0.3 or abs(e.CenterOfMass.x - HEAD_X_MAX) < 0.3)
    h_in = rounded_rect_prism_x(HEAD_X_MIN + 3.5, HEAD_X_MAX + 4.0, HEAD_W - 7.0, 109.0, 22.5, z_center=HEAD_Z_MID)
    h_shell = h_out.cut(h_in)
    # Rear cooling slits
    hvents = [rounded_rect_prism_x(HEAD_X_MIN - 2.0, HEAD_X_MIN + 8.0, 56.0, 3.6, 1.6, z_center=518.0 + i * 9.0) for i in range(4)]
    h_shell = h_shell.cut(make_compound(hvents))
    # 4-MEMS Mic Array pinholes ring (Ø76 mm) on crown (Z=588)
    mics = [make_cyl_z(HEAD_CX + 38.0 * math.cos(math.radians(k * 90 + 45)), 38.0 * math.sin(math.radians(k * 90 + 45)), 582.0, 591.0, 1.8) for k in range(4)]
    h_shell = h_shell.cut(make_compound(mics))
    add(buckets, "shell_red", h_shell, head_exp)
    # Subtle silver capacitive touch / mic array ring on crown
    add(buckets, "chrome_steel", make_tube_z(HEAD_CX, 0.0, 586.5, 588.6, 40.5, 36.0), head_exp)

    # Rear LCD driver PCB inside head shell
    add(buckets, "pcb_green", make_box_center(42.0, 0.0, HEAD_LCD_Z, 2.0, 128.0, 68.0), (78.0, 0.0, 238.0))

    # Satin White Front Head Bezel
    hb = rounded_rect_prism_x(63.0, 72.0, HEAD_W - 10.0, 106.0, 22.0, z_center=HEAD_Z_MID)
    hb = hb.cut(rounded_rect_prism_x(60.0, 68.5, HEAD_W - 18.0, 98.0, 18.0, z_center=HEAD_Z_MID))
    # Recessed LCD opening (174 x 84 mm)
    hb = hb.cut(rounded_rect_prism_x(66.5, 75.0, HEAD_LCD_W + 1.0, HEAD_LCD_H_EFF + 1.0, 13.5, z_center=HEAD_LCD_Z))
    # Upper Sony IMX708 camera recess (+25° tilt, centered Z=574)
    hb = hb.cut(rounded_rect_prism_x(66.0, 75.0, 46.0, 20.0, 8.0, z_center=574.0))
    add(buckets, "fairing_white", hb, bezel_exp)

    # Upper camera dark pod + tilted (+25°) lens barrel
    cam_pod = rounded_rect_prism_x(66.0, 71.0, 44.5, 19.0, 7.5, z_center=574.0)
    ucam = make_cyl_x(0.0, 0.0, -3.5, 6.5, 8.5).cut(make_cyl_x(0.0, 0.0, 2.0, 7.5, 5.6))
    ucam.rotate(V(0, 0, 0), V(0, 1, 0), -25.0)
    ucam.translate(V(68.0, 0.0, 574.0))
    add(buckets, "servos_dark", safe_fuse([cam_pod, ucam]), (155.0, 0.0, 238.0))
    ucam_trim = make_tube_x(0.0, 0.0, 5.3, 6.6, 7.8, 5.9)
    ucam_trim.rotate(V(0, 0, 0), V(0, 1, 0), -25.0)
    ucam_trim.translate(V(68.0, 0.0, 574.0))
    add(buckets, "metal_fasteners", ucam_trim, (162.0, 0.0, 238.0))

    # Glossy smoked glass (174 x 84 mm) + EXACT FLUSH glowing white smiling eyes (^ ◡ ^)
    glass = rounded_rect_prism_x(67.2, 72.4, HEAD_LCD_W, HEAD_LCD_H_EFF, 13.0, z_center=HEAD_LCD_Z)
    glass = safe_chamfer_all(glass, 1.0, lambda e: abs(e.CenterOfMass.x - 72.4) < 0.25)
    add(buckets, "screen_glass", glass, glass_exp)

    eye_l = make_arc_stroke_yz(36.0, HEAD_LCD_Z + 5.0, 16.5, 5.0, 18.0, 162.0, 72.45, 73.15)
    eye_r = make_arc_stroke_yz(-36.0, HEAD_LCD_Z + 5.0, 16.5, 5.0, 18.0, 162.0, 72.45, 73.15)
    smile = make_arc_stroke_yz(0.0, HEAD_LCD_Z - 12.0, 15.0, 4.6, -148.0, -32.0, 72.45, 73.15)
    add(buckets, "screen_eyes_emissive", safe_fuse([eye_l, eye_r, smile]), glass_exp)

    # --- 3) Real LD19 2D DToF LiDAR (Ø54 x 35 mm) inside Open 3-Post CNC Aluminum Cage (Ø68 mm, Z=588..642) ---
    ld_base = make_cyl_z(0.0, 0.0, LIDAR_Z_BASE, 600.0, LD19_OD / 2.0)
    ld_spindle = make_cyl_z(0.0, 0.0, 599.0, 617.0, 8.5)
    ld_lid = make_cyl_z(0.0, 0.0, 616.0, 623.0, 26.0)
    add(buckets, "lidar_black", safe_fuse([ld_base, ld_spindle, ld_lid]), (0.0, 0.0, 325.0))

    # Spinning optical rotor disk + dual lenses visibly exposed in 360° scan window
    rotor = safe_fuse([
        make_cyl_z(0.0, 0.0, 601.5, 614.5, 20.0),
        make_cyl_x(0.0, 608.0, 15.0, 23.0, 4.8),
        make_cyl_x(0.0, 608.0, -23.0, -15.0, 4.8),
    ]).cut(make_cyl_z(0.0, 0.0, 600.0, 616.0, 9.0))
    add(buckets, "lidar_rotor", rotor, (0.0, 0.0, 378.0))

    # Open 3-post CNC protective cage (Ø68 mm)
    c_bot = make_tube_z(0.0, 0.0, LIDAR_Z_BASE, 593.0, CAGE_OD / 2.0, 27.5)
    c_top = make_tube_z(0.0, 0.0, 634.0, 637.5, CAGE_OD / 2.0, 27.5)
    posts = []
    for deg in (60.0, 180.0, 300.0):
        a = math.radians(deg)
        posts.append(make_cyl_z(30.8 * math.cos(a), 30.8 * math.sin(a), 591.0, 636.0, 2.75))
    add(buckets, "aluminum_cnc", safe_fuse([c_bot, c_top] + posts), (0.0, 0.0, 315.0))

    # Matte black anodized top dust cap (Z=636..642.0 mm!)
    cap_lo = make_cyl_z(0.0, 0.0, 636.0, 640.0, 33.0)
    cap_top = Part.makeCone(33.0, 30.5, 2.0, V(0, 0, 640.0), V(0, 0, 1))
    add(buckets, "lidar_black", safe_fuse([cap_lo, cap_top]), (0.0, 0.0, 422.0))


# ---------------------------------------------------------------------------
# Mesh Export & Main Pipeline
# ---------------------------------------------------------------------------
def export_mesh(shape, filepath, linear_deflection=0.16, angular_deflection=0.14):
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
    print("=== Building ZIRO v2 Hardware-First Mechatronics Assembly (FreeCAD 1.1) ===")
    doc = App.newDocument("ZIRO_Complete_Assembly")

    buckets = {}
    build_wheels_and_qdd(buckets)
    build_legs_servos_coilovers(buckets)
    build_torso_and_internals(buckets)
    build_neck_head_lidar(buckets)

    mesh_inventory = {}
    exploded_offsets = {}
    part_stats = {}
    step_objects = []
    all_exp_bb = App.BoundBox()

    for name, items in buckets.items():
        asm_comp = make_compound([sh for (sh, _) in items])
        exp_comp = make_compound([translate_shape(sh, vec) for (sh, vec) in items])
        all_exp_bb.add(exp_comp.BoundBox)

        obj = doc.addObject("Part::Feature", name)
        obj.Shape = asm_comp
        step_objects.append(obj)

        asm_path = os.path.join(MESH_ASM_DIR, f"{name}.stl")
        exp_path = os.path.join(MESH_EXP_DIR, f"{name}.stl")
        lin_def = 0.08 if name in ("coil_spring_red", "screen_eyes_emissive", "killswitch_red", "lidar_rotor") else 0.16
        ang_def = 0.12 if name in ("tires_rubber", "shell_red", "fairing_white", "rims_cnc_silver", "coil_spring_red") else 0.16

        asm_info = export_mesh(asm_comp, asm_path, lin_def, ang_def)
        export_mesh(exp_comp, exp_path, lin_def, ang_def)

        bb = asm_comp.BoundBox
        bbe = exp_comp.BoundBox
        u_vecs = []
        for (_, v) in items:
            lv = [round(v[0], 2), round(v[1], 2), round(v[2], 2)]
            if lv not in u_vecs:
                u_vecs.append(lv)

        exploded_offsets[name] = {
            "primary_offset_mm": u_vecs[0] if len(u_vecs) == 1 else u_vecs,
            "per_solid_exploded_mesh": exp_path,
            "exploded_bbox_mm": {
                "xmin": round(bbe.XMin, 1), "xmax": round(bbe.XMax, 1),
                "ymin": round(bbe.YMin, 1), "ymax": round(bbe.YMax, 1),
                "zmin": round(bbe.ZMin, 1), "zmax": round(bbe.ZMax, 1),
            },
        }
        mesh_inventory[name] = {
            "assembled_stl": asm_path,
            "exploded_stl": exp_path,
            "facets": asm_info["facets"],
            "points": asm_info["points"],
            "watertight": asm_info["watertight"],
            "color_rgb": list(COLORS.get(name, (0.7, 0.7, 0.7))),
        }
        part_stats[name] = {
            "valid": bool(asm_comp.isValid()),
            "solids": len(asm_comp.Solids),
            "volume_cm3": round(asm_comp.Volume / 1000.0, 2),
            "bbox_mm": {
                "xmin": round(bb.XMin, 2), "xmax": round(bb.XMax, 2),
                "ymin": round(bb.YMin, 2), "ymax": round(bb.YMax, 2),
                "zmin": round(bb.ZMin, 2), "zmax": round(bb.ZMax, 2),
            },
        }
        print(
            f"  [{name:22s}] valid={part_stats[name]['valid']} "
            f"wt={str(asm_info['watertight']):5s} "
            f"solids={part_stats[name]['solids']:2d} "
            f"Z=[{bb.ZMin:6.2f},{bb.ZMax:6.2f}] facets={asm_info['facets']:6d}"
        )

    doc.recompute()
    doc.saveAs(FCSTD_PATH)
    print(f"Saved FCStd: {FCSTD_PATH}")

    try:
        import Import
        p = App.ParamGet("User parameter:BaseApp/Preferences/Mod/Import/hSTEP")
        p.SetString("Scheme", "AP214IS")
        p.SetBool("WritePcurves", True)
        Import.export(step_objects, STEP_PATH)
    except Exception as ex:
        print(f"[warn] Import.export failed ({ex}), falling back to Part.export")
        Part.export(step_objects, STEP_PATH)

    with open(OFFSETS_JSON, "w", encoding="utf-8") as f:
        json.dump({
            "version": "v2_hardware_first",
            "units": "mm",
            "coordinate_system": "+X Forward, +Y Left, +Z Up, Ground Z=0",
            "assembled_dir": MESH_ASM_DIR,
            "exploded_dir": MESH_EXP_DIR,
            "full_exploded_bbox_mm": {
                "xmin": round(all_exp_bb.XMin, 1), "xmax": round(all_exp_bb.XMax, 1),
                "ymin": round(all_exp_bb.YMin, 1), "ymax": round(all_exp_bb.YMax, 1),
                "zmin": round(all_exp_bb.ZMin, 1), "zmax": round(all_exp_bb.ZMax, 1),
            },
            "parts": exploded_offsets,
        }, f, indent=2)

    # Audit exported STEP via genuine OpenCASCADE Part.read()
    step_shape = Part.read(STEP_PATH)
    s_bb = step_shape.BoundBox
    invalid_solids = sum(1 for s in step_shape.Solids if not s.isValid())

    report = {
        "version": "v2_hardware_first",
        "fcstd_path": FCSTD_PATH,
        "step_path": STEP_PATH,
        "step_size_mb": round(os.path.getsize(STEP_PATH) / (1024 * 1024), 2),
        "fcstd_size_mb": round(os.path.getsize(FCSTD_PATH) / (1024 * 1024), 2),
        "step_valid": bool(step_shape.isValid()),
        "step_total_solids": len(step_shape.Solids),
        "step_invalid_solids": invalid_solids,
        "step_bbox_mm": {
            "xmin": round(s_bb.XMin, 3), "xmax": round(s_bb.XMax, 3), "x_span": round(s_bb.XLength, 3),
            "ymin": round(s_bb.YMin, 3), "ymax": round(s_bb.YMax, 3), "y_span": round(s_bb.YLength, 3),
            "zmin": round(s_bb.ZMin, 3), "zmax": round(s_bb.ZMax, 3), "z_span": round(s_bb.ZLength, 3),
        },
        "exploded_bbox_mm": {
            "xmin": round(all_exp_bb.XMin, 1), "xmax": round(all_exp_bb.XMax, 1),
            "ymin": round(all_exp_bb.YMin, 1), "ymax": round(all_exp_bb.YMax, 1),
            "zmin": round(all_exp_bb.ZMin, 1), "zmax": round(all_exp_bb.ZMax, 1),
        },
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
        f"ASSEMBLED BBOX (mm): X=[{s_bb.XMin:.2f},{s_bb.XMax:.2f}] ({s_bb.XLength:.2f}) | "
        f"Y=[{s_bb.YMin:.2f},{s_bb.YMax:.2f}] ({s_bb.YLength:.2f}) | "
        f"Z=[{s_bb.ZMin:.2f},{s_bb.ZMax:.2f}] ({s_bb.ZLength:.2f})"
    )
    print(
        f"EXPLODED BBOX (mm): X=[{all_exp_bb.XMin:.1f},{all_exp_bb.XMax:.1f}] | "
        f"Y=[{all_exp_bb.YMin:.1f},{all_exp_bb.YMax:.1f}] | "
        f"Z=[{all_exp_bb.ZMin:.1f},{all_exp_bb.ZMax:.1f}]"
    )
    print("=== DONE ===")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
        sys.exit(1)
