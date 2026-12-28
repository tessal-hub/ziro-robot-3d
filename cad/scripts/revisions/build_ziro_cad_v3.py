# -*- coding: utf-8 -*-
"""
ZIRO v3 - Unified Upper Body + Heavy-Duty Actuators + Layered 7" Glass LCD (FreeCAD 1.1)
Matches the compact, chunky, real-prototype proportions of image2.png:
  - Kept v2 Wheels (OD 140x36 grooved + radial notches), 6-spoke CNC rims, finned QDD motors (OD 96x40)
  - Enlarged Beefy Hip Actuator (OD 92x46) & Knee Actuator (OD 82x44) + double-shear CNC U-brackets
  - Wide CNC 6061 Thigh (52x28) & Shin (46x24) forks + red helical coilovers + black cable conduit
  - Unified Single-Block Upper Body (240D x 252W x 270H, Z=275..545, 3.5mm wall, 3 modular shells)
  - REAL 7" Layered Glass LCD Face: screen_bezel_dark + screen_cover_glass + flat screen_lcd_panel
    (NO 3D white plastic eye bars! Exact lcd_panel_bbox exported for 2K PIL emissive texture!)
  - Low-profile LD19 (Ø54x35) inside open 3-post CNC cage + glowing status LED ring (Z=545..598)
  - Full 1:1 internals: 5mm CNC skeleton, 12-cell 6S2P 21700 + XT60, STM32+IMU, RPi5+AI HAT+, speaker, LCD PCB

Coordinate contract (mm):
  +X Forward, +Y Left, +Z Up, Ground plane Z = 0, Total height = 598.0 mm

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
# v3 Parametric Hardware Constants (mm)
# ---------------------------------------------------------------------------
# Wheels & Tires (v2 proven geometry, shifted outward to clear beefy hip/knee stack)
WHEEL_X, WHEEL_Z = 0.0, 70.0
TIRE_OD, TIRE_W = 140.0, 36.0
TIRE_Y_IN, TIRE_Y_OUT = 148.0, 184.0
WHEEL_Y_MID = 166.0
RIM_OD = 92.0

# QDD Wheel Pancake Motors (OD 96 x 40 mm, Y=±106..±146)
QDD_OD = 96.0
QDD_R = QDD_OD / 2.0
QDD_Y_IN, QDD_Y_OUT = 106.0, 146.0

# Heavy-Duty Hip & Knee Rotary Actuators
HIP_X, HIP_Z = -16.0, 345.0
HIP_OD, HIP_W = 92.0, 46.0          # Y=±105..±151 (center ±128)
HIP_Y_IN, HIP_Y_OUT = 105.0, 151.0

KNEE_X, KNEE_Z = -112.0, 216.0
KNEE_OD, KNEE_W = 82.0, 44.0        # Y=±114..±158 (center ±136)
KNEE_Y_IN, KNEE_Y_OUT = 114.0, 158.0

# Coilover Gravity-Compensation Strut
STRUT_CHASSIS = (-88.0, 304.0)
STRUT_THIGH = (-58.0, 250.0)

# Unified Single-Block Upper Body (X=-120..+120, Y=-126..+126, Z=275..545)
BODY_X_MIN, BODY_X_MAX = -120.0, 120.0   # 240 mm deep
BODY_Y_MIN, BODY_Y_MAX = -126.0, 126.0   # 252 mm wide
BODY_Z_MIN, BODY_Z_MAX = 275.0, 545.0    # 270 mm tall
BODY_Z_MID = 0.5 * (BODY_Z_MIN + BODY_Z_MAX)  # 410.0 mm
BODY_WALL = 3.5

# Front / Rear Modular Plates
FRONT_BEZ_W, FRONT_BEZ_H, FRONT_BEZ_R = 214.0, 236.0, 28.0
REAR_HATCH_W, REAR_HATCH_H, REAR_HATCH_R = 204.0, 226.0, 26.0

# REAL 7" Layered Glass LCD Display (centered Y=0, Z=408 mm)
LCD_Z = 408.0
LCD_ACTIVE_W, LCD_ACTIVE_H = 176.0, 106.0
LCD_GLASS_W, LCD_GLASS_H, LCD_GLASS_R = 194.0, 124.0, 12.0
LCD_FRAME_W, LCD_FRAME_H, LCD_FRAME_R = 200.0, 130.0, 14.0

# Upper Cam & Lower Sensor Bar
CAM_TOP_Z = 502.0
SENSOR_BAR_W, SENSOR_BAR_H, SENSOR_BAR_Z = 134.0, 24.0, 316.0  # Z=304..328

# Rear Hatch Features
REAR_GRILL_Z = 448.0
REAR_PWR_Z = 374.0
REAR_IO_Z = 324.0

# Top Low-Profile LD19 LiDAR Turret (Z=545..598)
LIDAR_Z_BASE = 545.0
LIDAR_Z_TOP = 598.0
LD19_OD = 54.0
CAGE_OD = 68.0

# Inner Aluminum Chassis (5 mm walls at Y=±100)
SIDE_WALL_Y = 100.0
SIDE_WALL_T = 5.0
DECK_BOT_Z = 280.0
DECK_MID_Z = 346.0
DECK_TOP_Z = 474.0

# Material RGB Colors (STEP AP214)
COLORS = {
    "shell_red":             (0.85, 0.14, 0.14),
    "fairing_white":         (0.96, 0.96, 0.97),
    "rims_cnc_silver":       (0.80, 0.82, 0.85),
    "aluminum_cnc":          (0.72, 0.75, 0.78),
    "chrome_steel":          (0.88, 0.90, 0.93),
    "servos_dark":           (0.16, 0.17, 0.20),
    "qdd_motors":            (0.18, 0.20, 0.24),
    "tires_rubber":          (0.10, 0.11, 0.12),
    "coil_spring_red":       (0.85, 0.12, 0.12),
    "battery_blue":          (0.11, 0.36, 0.68),
    "battery_holders_black": (0.12, 0.13, 0.15),
    "xt60_yellow":           (0.95, 0.76, 0.06),
    "pcb_green":             (0.06, 0.43, 0.26),
    "rpi_ports_blue":        (0.09, 0.35, 0.78),
    "copper_brass":          (0.82, 0.63, 0.24),
    "screen_bezel_dark":     (0.08, 0.09, 0.11),
    "screen_cover_glass":    (0.82, 0.90, 0.94),
    "screen_lcd_panel":      (0.06, 0.08, 0.12),
    "lidar_black":           (0.09, 0.10, 0.12),
    "lidar_rotor":           (0.28, 0.31, 0.35),
    "lidar_led_ring":        (0.10, 0.92, 0.62),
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


def make_tube_x(y, z, x0, x1, r_out, r_in):
    return make_cyl_x(y, z, x0, x1, r_out).cut(make_cyl_x(y, z, x0 - 0.5, x1 + 0.5, r_in))


def make_tube_y(x, z, y0, y1, r_out, r_in):
    return make_cyl_y(x, z, y0, y1, r_out).cut(make_cyl_y(x, z, y0 - 0.5, y1 + 0.5, r_in))


def make_tube_z(x, y, z0, z1, r_out, r_in):
    return make_cyl_z(x, y, z0, z1, r_out).cut(make_cyl_z(x, y, z0 - 0.5, z1 + 0.5, r_in))


def make_revolve_y(profile_pts_ry, x_center, z_center, y_offset=0.0):
    pts = [V(x_center + r, y_offset + y, z_center) for (r, y) in profile_pts_ry]
    pts.append(pts[0])
    return Part.Face(Part.makePolygon(pts)).revolve(V(x_center, y_offset, z_center), V(0, 1, 0), 360.0)


def rounded_rect_wire_yz(y_half, z_half, radius, x_pos=0.0, y_center=0.0, z_center=0.0):
    r = min(radius, y_half - 0.1, z_half - 0.1)
    y0, y1 = y_center - y_half, y_center + y_half
    z0, z1 = z_center - z_half, z_center + z_half
    c = r * (1.0 - math.sqrt(0.5))
    return Part.Wire([
        Part.makeLine(V(x_pos, y1, z1 - r), V(x_pos, y1, z0 + r)),
        Part.Arc(V(x_pos, y1, z0 + r), V(x_pos, y1 - c, z0 + c), V(x_pos, y1 - r, z0)).toShape(),
        Part.makeLine(V(x_pos, y1 - r, z0), V(x_pos, y0 + r, z0)),
        Part.Arc(V(x_pos, y0 + r, z0), V(x_pos, y0 + c, z0 + c), V(x_pos, y0, z0 + r)).toShape(),
        Part.makeLine(V(x_pos, y0, z0 + r), V(x_pos, y0, z1 - r)),
        Part.Arc(V(x_pos, y0, z1 - r), V(x_pos, y0 + c, z1 - c), V(x_pos, y0 + r, z1)).toShape(),
        Part.makeLine(V(x_pos, y0 + r, z1), V(x_pos, y1 - r, z1)),
        Part.Arc(V(x_pos, y1 - r, z1), V(x_pos, y1 - c, z1 - c), V(x_pos, y1, z1 - r)).toShape(),
    ])


def rounded_rect_prism_x(x_min, x_max, width_y, height_z, radius, y_center=0.0, z_center=0.0):
    w = rounded_rect_wire_yz(width_y / 2.0, height_z / 2.0, radius, x_pos=x_min, y_center=y_center, z_center=z_center)
    return Part.Face(w).extrude(V(x_max - x_min, 0.0, 0.0))


def rounded_rect_wire_xy(x_half, y_half, radius, z_pos=0.0, x_center=0.0, y_center=0.0):
    r = min(radius, x_half - 0.1, y_half - 0.1)
    x0, x1 = x_center - x_half, x_center + x_half
    y0, y1 = y_center - y_half, y_center + y_half
    c = r * (1.0 - math.sqrt(0.5))
    return Part.Wire([
        Part.makeLine(V(x1, y1 - r, z_pos), V(x1, y0 + r, z_pos)),
        Part.Arc(V(x1, y0 + r, z_pos), V(x1 - c, y0 + c, z_pos), V(x1 - r, y0, z_pos)).toShape(),
        Part.makeLine(V(x1 - r, y0, z_pos), V(x0 + r, y0, z_pos)),
        Part.Arc(V(x0 + r, y0, z_pos), V(x0 + c, y0 + c, z_pos), V(x0, y0 + r, z_pos)).toShape(),
        Part.makeLine(V(x0, y0 + r, z_pos), V(x0, y1 - r, z_pos)),
        Part.Arc(V(x0, y1 - r, z_pos), V(x0 + c, y1 - c, z_pos), V(x0 + r, y1, z_pos)).toShape(),
        Part.makeLine(V(x0 + r, y1, z_pos), V(x1 - r, y1, z_pos)),
        Part.Arc(V(x1 - r, y1, z_pos), V(x1 - c, y1 - c, z_pos), V(x1, y1 - r, z_pos)).toShape(),
    ])


def rounded_rect_prism_z(z_min, z_max, len_x, width_y, radius, x_center=0.0, y_center=0.0):
    w = rounded_rect_wire_xy(len_x / 2.0, width_y / 2.0, radius, z_pos=z_min, x_center=x_center, y_center=y_center)
    return Part.Face(w).extrude(V(0.0, 0.0, z_max - z_min))


def lofted_rounded_body(x_min, x_max, width_y, height_z, r_yz, r_front, r_back, z_center=0.0):
    def make_slice(x, inset):
        wy = max(2.0, width_y / 2.0 - inset)
        hz = max(2.0, height_z / 2.0 - inset)
        rr = max(1.0, min(r_yz - inset * 0.45, wy - 0.5, hz - 0.5))
        return rounded_rect_wire_yz(wy, hz, rr, x_pos=x, z_center=z_center)

    sections = []
    n_arc = 7
    for i in range(n_arc + 1):
        ang = (math.pi / 2.0) * (i / n_arc)
        x = x_min + r_back * (1.0 - math.cos(ang))
        inset = min(r_back * (1.0 - math.sin(ang)), r_back - 0.25)
        sections.append(make_slice(x, inset))
    sections.append(make_slice(0.5 * ((x_min + r_back) + (x_max - r_front)), 0.0))
    for i in range(n_arc + 1):
        ang = (math.pi / 2.0) * (1.0 - i / n_arc)
        x = x_max - r_front * (1.0 - math.cos(ang))
        inset = min(r_front * (1.0 - math.sin(ang)), r_front - 0.25)
        sections.append(make_slice(x, inset))
    return Part.makeLoft(sections, True, False)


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


def make_coil_spring_between(p_start, p_end, coil_radius=6.8, wire_radius=1.3, turns=5.5):
    axis = p_end.sub(p_start)
    length = axis.Length
    direction = App.Vector(axis).normalize()
    pitch = length / turns
    helix = Part.makeHelix(pitch, length, coil_radius)
    tan_vec = App.Vector(0.0, coil_radius, pitch / (2.0 * math.pi)).normalize()
    prof_wire = Part.Wire([Part.makeCircle(wire_radius, V(coil_radius, 0.0, 0.0), tan_vec)])
    spring = Part.Wire(helix).makePipeShell([prof_wire], True, True)
    spring.Placement = App.Placement(p_start, App.Rotation(V(0, 0, 1), direction))
    return spring


def make_cable_conduit(pts, radius=4.6):
    curve = Part.BSplineCurve()
    curve.interpolate([V(*p) for p in pts])
    edge = curve.toShape()
    start_p = V(*pts[0])
    tan = edge.tangentAt(edge.FirstParameter).normalize()
    prof = Part.Wire([Part.makeCircle(radius, start_p, tan)])
    return Part.Wire([edge]).makePipeShell([prof], True, True)


def make_cyl_between(p0, p1, radius):
    axis = p1.sub(p0)
    return Part.makeCylinder(radius, axis.Length, p0, App.Vector(axis).normalize())


def make_hex_bolt(axis_dir, pos, head_r=2.8, head_h=2.4):
    d = App.Vector(axis_dir).normalize()
    pts = [V(head_r * math.cos(math.radians(k * 60.0)), head_r * math.sin(math.radians(k * 60.0)), 0.0) for k in range(6)]
    pts.append(pts[0])
    bolt = Part.Face(Part.makePolygon(pts)).extrude(V(0, 0, head_h))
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
        return shape.makeFillet(radius, edges) if edges else shape
    except Exception as ex:
        print(f"  [warn] fillet r={radius} skipped: {ex}")
        return shape


def safe_chamfer_all(shape, dist, edge_filter=None):
    try:
        edges = shape.Edges if edge_filter is None else [e for e in shape.Edges if edge_filter(e)]
        return shape.makeChamfer(dist, edges) if edges else shape
    except Exception as ex:
        print(f"  [warn] chamfer d={dist} skipped: {ex}")
        return shape


def make_compound(shapes):
    return Part.makeCompound([s for s in shapes if s is not None and not s.isNull()])


def translate_shape(shape, vec):
    cp = shape.copy()
    cp.translate(V(vec[0], vec[1], vec[2]))
    return cp


def add(buckets, name, shape, explode_vec=(0.0, 0.0, 0.0)):
    if shape is not None and not shape.isNull():
        buckets.setdefault(name, []).append((shape, tuple(float(c) for c in explode_vec)))


# ---------------------------------------------------------------------------
# Sub-Assembly Builders
# ---------------------------------------------------------------------------
def build_wheels_and_qdd(buckets):
    """KEPT v2 wheels (OD 140x36), 6-spoke CNC rims (OD 92), and finned QDD pancake motors (OD 96x40)."""
    for side in (1.0, -1.0):
        yc = side * WHEEL_Y_MID
        hw = TIRE_W / 2.0

        prof = [
            (46.0, -hw + 2.0), (49.5, -hw + 0.5), (56.5, -hw),
            (63.0, -hw + 1.2), (67.5, -hw + 3.8), (69.5, -hw + 5.6),
        ]
        ty0, ty1 = -hw + 6.0, hw - 6.0
        for g in range(4):
            gy = ty0 + (ty1 - ty0) * (g + 0.5) / 4.0
            prof.extend([(70.0, gy - 1.0), (67.2, gy - 0.7), (67.2, gy + 0.7), (70.0, gy + 1.0)])
        prof.extend([
            (69.5, hw - 5.6), (67.5, hw - 3.8), (63.0, hw - 1.2),
            (56.5, hw), (49.5, hw - 0.5), (46.0, hw - 2.0),
            (45.5, hw - 5.0), (49.5, hw - 7.0), (49.5, -hw + 7.0), (45.5, -hw + 5.0),
        ])
        tire = make_revolve_y(prof, WHEEL_X, WHEEL_Z, y_offset=yc)
        notch_cutters = []
        for k in range(24):
            ang = k * 15.0
            for sgn in (-1.0, 1.0):
                nc = make_box_center(0, 0, 0, 5.5, 9.0, 2.4)
                nc.translate(V(69.2, sgn * (hw - 4.0), 0.0))
                nc.rotate(V(0, 0, 0), V(0, 1, 0), ang)
                nc.translate(V(WHEEL_X, yc, WHEEL_Z))
                notch_cutters.append(nc)
        tire = tire.cut(make_compound(notch_cutters))
        add(buckets, "tires_rubber", tire, (0.0, side * 195.0, 0.0))

        # 6-spoke CNC aluminum rim (OD 92 mm)
        rim_prof = [
            (41.5, -14.0), (46.0, -14.0), (46.0, 15.0),
            (44.2, 16.0), (41.5, 14.5), (41.5, -14.0),
        ]
        if side < 0:
            rim_prof = [(r, -y) for (r, y) in rim_prof]
            rim_prof.reverse()
        rim_barrel = make_revolve_y(rim_prof, WHEEL_X, WHEEL_Z, y_offset=yc)
        rim_hub = make_cyl_y(WHEEL_X, WHEEL_Z, side * (WHEEL_Y_MID - 12.0), side * (WHEEL_Y_MID + 14.0), 21.0)
        rim_hub = rim_hub.cut(make_cyl_y(WHEEL_X, WHEEL_Z, side * (WHEEL_Y_MID + 11.0), side * (WHEEL_Y_MID + 15.5), 11.5))
        spokes = []
        for k in range(6):
            sp = make_box_center(0, 0, 0, 26.0, 9.0, 9.5)
            sp.translate(V(31.0, 0.0, 0.0))
            sp.rotate(V(0, 0, 0), V(0, 1, 0), k * 60.0)
            sp.translate(V(WHEEL_X, side * (WHEEL_Y_MID + 5.0), WHEEL_Z))
            spokes.append(sp)
        add(buckets, "rims_cnc_silver", safe_fuse([rim_barrel, rim_hub] + spokes), (0.0, side * 145.0, 0.0))

        add(buckets, "chrome_steel", make_cyl_y(WHEEL_X, WHEEL_Z, side * (WHEEL_Y_MID + 10.5), side * (WHEEL_Y_MID + 14.8), 10.8), (0.0, side * 160.0, 0.0))
        for k in range(6):
            a = math.radians(k * 60.0 + 30.0)
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(WHEEL_X + 16.0 * math.cos(a), side * (WHEEL_Y_MID + 14.0), WHEEL_Z + 16.0 * math.sin(a)), 2.4, 2.4), (0.0, side * 170.0, 0.0))

        # Finned QDD Pancake Motor (OD 96 x 40 mm, Y=±106..±146)
        yq0, yq1, yq2, yq3 = side * QDD_Y_IN, side * (QDD_Y_IN + 26.0), side * (QDD_Y_IN + 36.0), side * QDD_Y_OUT
        q_core = make_cyl_y(WHEEL_X, WHEEL_Z, yq0, yq1, QDD_R - 3.0)
        q_rin = make_cyl_y(WHEEL_X, WHEEL_Z, yq0, side * (QDD_Y_IN + 5.0), QDD_R)
        q_rout = make_cyl_y(WHEEL_X, WHEEL_Z, side * (QDD_Y_IN + 22.0), yq1, QDD_R)
        fins = []
        for k in range(24):
            fin = make_box_center(0, 0, 0, 6.0, 17.5, 2.8)
            fin.translate(V(QDD_R - 2.8, 0.0, 0.0))
            fin.rotate(V(0, 0, 0), V(0, 1, 0), k * 15.0)
            fin.translate(V(WHEEL_X, side * (QDD_Y_IN + 13.5), WHEEL_Z))
            fins.append(fin)
        q_step = make_cyl_y(WHEEL_X, WHEEL_Z, yq1, yq2, 29.0)
        q_out = make_cyl_y(WHEEL_X, WHEEL_Z, yq2, side * 152.0, 24.0)
        gland = make_cyl_z(WHEEL_X - 30.0, side * (QDD_Y_IN + 8.0), WHEEL_Z + 28.0, WHEEL_Z + 48.0, 6.5)
        gland_nut = make_cyl_z(WHEEL_X - 30.0, side * (QDD_Y_IN + 8.0), WHEEL_Z + 44.0, WHEEL_Z + 52.0, 5.2)
        add(buckets, "qdd_motors", safe_fuse([q_core, q_rin, q_rout, q_step, q_out, gland, gland_nut] + fins), (0.0, side * 90.0, 0.0))

        for k in range(8):
            a = math.radians(k * 45.0)
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(WHEEL_X + 24.0 * math.cos(a), yq2, WHEEL_Z + 24.0 * math.sin(a)), 2.1, 2.0), (0.0, side * 100.0, 0.0))
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(WHEEL_X + 41.0 * math.cos(a), yq1, WHEEL_Z + 41.0 * math.sin(a)), 2.0, 1.8), (0.0, side * 96.0, 0.0))


def build_heavy_actuators_and_legs(buckets):
    """UPGRADED heavy-duty Hip (OD 92x46) & Knee (OD 82x44) rotary actuators + wide CNC legs + coilovers + conduit."""
    for side in (1.0, -1.0):
        # --- 1) Hip Rotary Actuator (OD 92 x 46 mm at (-16, ±128, 345)) ---
        hy0, hy1 = side * HIP_Y_IN, side * HIP_Y_OUT
        h_core = make_cyl_y(HIP_X, HIP_Z, hy0, hy1, HIP_OD / 2.0 - 2.6)
        h_rin = make_cyl_y(HIP_X, HIP_Z, hy0, side * (HIP_Y_IN + 7.0), HIP_OD / 2.0)
        h_rout = make_cyl_y(HIP_X, HIP_Z, side * (HIP_Y_OUT - 7.0), hy1, HIP_OD / 2.0)
        h_ribs = []
        for k in range(24):
            rib = make_box_center(0, 0, 0, 5.5, 32.0, 2.8)
            rib.translate(V(HIP_OD / 2.0 - 2.6, 0.0, 0.0))
            rib.rotate(V(0, 0, 0), V(0, 1, 0), k * 15.0)
            rib.translate(V(HIP_X, side * 128.0, HIP_Z))
            h_ribs.append(rib)
        h_flange_in = make_cyl_y(HIP_X, HIP_Z, side * 102.0, hy0, 38.0)
        add(buckets, "qdd_motors", safe_fuse([h_core, h_rin, h_rout, h_flange_in] + h_ribs), (0.0, side * 42.0, 0.0))

        # Brushed silver outer flange hub (OD 52 mm) + 8x M4 bolts
        add(buckets, "rims_cnc_silver", make_cyl_y(HIP_X, HIP_Z, hy1, side * (HIP_Y_OUT + 4.0), 26.0), (0.0, side * 52.0, 0.0))
        for k in range(8):
            a = math.radians(k * 45.0)
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(HIP_X + 20.0 * math.cos(a), side * (HIP_Y_OUT + 4.0), HIP_Z + 20.0 * math.sin(a)), 2.8, 2.6), (0.0, side * 60.0, 0.0))

        # Double-shear CNC U-bracket clamping hip actuator cleanly into 5 mm side wall (Y=±100)
        hu_in = make_cyl_y(HIP_X, HIP_Z, side * 102.5, side * 107.0, 36.0)
        hu_out = make_tube_y(HIP_X, HIP_Z, side * 150.5, side * 155.5, 34.0, 26.5)
        hu_bridge = make_box_center(HIP_X - 49.0, side * 129.0, HIP_Z, 8.0, 53.0, 36.0)
        add(buckets, "aluminum_cnc", safe_fuse([hu_in, hu_out, hu_bridge]), (0.0, side * 50.0, 0.0))

        # --- 2) Upper Thigh Link (52 x 28 mm, Hip (-16,345) -> Knee (-112,216)) ---
        thigh = make_stadium_bar_y(HIP_X, HIP_Z, KNEE_X, KNEE_Z, 56.0, 52.0, side * 122.0, side * 150.0)
        # 3 machined weight-relief pockets
        pocks = []
        for t0, t1, w in ((0.20, 0.36, 26.0), (0.44, 0.60, 24.0), (0.68, 0.82, 22.0)):
            pocks.append(make_stadium_bar_y(
                HIP_X + (KNEE_X - HIP_X) * t0, HIP_Z + (KNEE_Z - HIP_Z) * t0,
                HIP_X + (KNEE_X - HIP_X) * t1, HIP_Z + (KNEE_Z - HIP_Z) * t1,
                w, w - 2.0, side * 120.0, side * 152.0
            ))
        thigh = thigh.cut(make_compound(pocks))
        # Mid-thigh coilover clevis bracket
        clevis_hi = make_box_center(STRUT_THIGH[0], side * 116.0, STRUT_THIGH[1], 16.0, 16.0, 16.0)
        thigh = safe_fuse([thigh, clevis_hi])
        thigh = thigh.cut(make_cyl_y(HIP_X, HIP_Z, side * 120.0, side * 152.0, 22.0))
        thigh = thigh.cut(make_cyl_y(KNEE_X, KNEE_Z, side * 120.0, side * 152.0, 19.0))
        add(buckets, "aluminum_cnc", thigh, (0.0, side * 66.0, 0.0))

        # Slim satin-white aerodynamic outer thigh fairing plate
        tfair = make_stadium_bar_y(
            HIP_X + (KNEE_X - HIP_X) * 0.14, HIP_Z + (KNEE_Z - HIP_Z) * 0.14,
            HIP_X + (KNEE_X - HIP_X) * 0.86, HIP_Z + (KNEE_Z - HIP_Z) * 0.86,
            34.0, 30.0, side * 150.0, side * 154.5
        )
        add(buckets, "fairing_white", tfair, (0.0, side * 88.0, 0.0))
        for t in (0.22, 0.50, 0.78):
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(HIP_X + (KNEE_X - HIP_X) * t, side * 154.5, HIP_Z + (KNEE_Z - HIP_Z) * t), 2.6, 2.0), (0.0, side * 96.0, 0.0))

        # --- 3) Red Helical Coilover Gravity-Compensation Strut ---
        clevis_lo = safe_fuse([
            make_box_center(STRUT_CHASSIS[0], side * 107.0, STRUT_CHASSIS[1], 18.0, 16.0, 16.0),
            make_cyl_y(STRUT_CHASSIS[0], STRUT_CHASSIS[1], side * 100.0, side * 116.0, 7.5),
        ])
        add(buckets, "aluminum_cnc", clevis_lo, (0.0, side * 12.0, 0.0))
        p_s0 = V(STRUT_CHASSIS[0], side * 112.0, STRUT_CHASSIS[1])
        p_s1 = V(STRUT_THIGH[0], side * 112.0, STRUT_THIGH[1])
        s_dir = p_s1.sub(p_s0).normalize()
        s_len = p_s1.sub(p_s0).Length
        add(buckets, "chrome_steel", make_cyl_between(p_s0, p_s1, 3.4), (0.0, side * 46.0, 0.0))
        add(buckets, "servos_dark", make_cyl_between(p_s0, p_s0 + s_dir * (s_len * 0.44), 6.2), (0.0, side * 46.0, 0.0))
        col_top = make_cyl_between(p_s0 + s_dir * (s_len * 0.14), p_s0 + s_dir * (s_len * 0.24), 9.0)
        per_bot = make_cyl_between(p_s1 - s_dir * (s_len * 0.14), p_s1 - s_dir * (s_len * 0.05), 9.0)
        coil = make_coil_spring_between(p_s0 + s_dir * (s_len * 0.23), p_s1 - s_dir * (s_len * 0.13), coil_radius=7.4, wire_radius=1.35, turns=6.0)
        add(buckets, "coil_spring_red", safe_fuse([col_top, per_bot, coil]), (0.0, side * 52.0, 0.0))

        # --- 4) Knee Rotary Actuator (LARGE OD 82 x 44 mm at (-112, ±136, 216)) ---
        ky0, ky1 = side * KNEE_Y_IN, side * KNEE_Y_OUT
        k_core = make_cyl_y(KNEE_X, KNEE_Z, ky0, ky1, KNEE_OD / 2.0 - 2.4)
        k_rin = make_cyl_y(KNEE_X, KNEE_Z, ky0, side * (KNEE_Y_IN + 6.5), KNEE_OD / 2.0)
        k_rout = make_cyl_y(KNEE_X, KNEE_Z, side * (KNEE_Y_OUT - 6.5), ky1, KNEE_OD / 2.0)
        k_ribs = []
        for k in range(20):
            rib = make_box_center(0, 0, 0, 5.0, 30.0, 2.6)
            rib.translate(V(KNEE_OD / 2.0 - 2.4, 0.0, 0.0))
            rib.rotate(V(0, 0, 0), V(0, 1, 0), k * 18.0)
            rib.translate(V(KNEE_X, side * 136.0, KNEE_Z))
            k_ribs.append(rib)
        add(buckets, "qdd_motors", safe_fuse([k_core, k_rin, k_rout] + k_ribs), (0.0, side * 66.0, 0.0))

        # Silver bearing cap (OD 46 mm) + 8x M4 bolts
        add(buckets, "rims_cnc_silver", make_cyl_y(KNEE_X, KNEE_Z, ky1, side * (KNEE_Y_OUT + 4.0), 23.0), (0.0, side * 76.0, 0.0))
        for k in range(8):
            a = math.radians(k * 45.0)
            add(buckets, "metal_fasteners", make_hex_bolt((0, side, 0), V(KNEE_X + 17.5 * math.cos(a), side * (KNEE_Y_OUT + 4.0), KNEE_Z + 17.5 * math.sin(a)), 2.5, 2.4), (0.0, side * 84.0, 0.0))

        # Double-shear CNC U-bracket linking knee cleanly into lower shin
        ku_in = make_cyl_y(KNEE_X, KNEE_Z, side * 107.0, side * 114.5, 32.0)
        ku_out = make_tube_y(KNEE_X, KNEE_Z, side * 157.5, side * 162.0, 30.0, 23.5)
        ku_br = make_box_center(KNEE_X - 42.0, side * 134.5, KNEE_Z, 7.5, 55.0, 32.0)
        add(buckets, "aluminum_cnc", safe_fuse([ku_in, ku_out, ku_br]), (0.0, side * 72.0, 0.0))

        # --- 5) Lower Shin CNC Aluminum Fork (46 x 24 mm, Knee -> Axle, OD 96 QDD flange) ---
        shin = make_stadium_bar_y(KNEE_X, KNEE_Z, WHEEL_X, WHEEL_Z, 46.0, 48.0, side * 94.0, side * 118.0)
        spocks = []
        for t0, t1, w in ((0.22, 0.44, 20.0), (0.54, 0.72, 20.0)):
            spocks.append(make_stadium_bar_y(
                KNEE_X + (WHEEL_X - KNEE_X) * t0, KNEE_Z + (WHEEL_Z - KNEE_Z) * t0,
                KNEE_X + (WHEEL_X - KNEE_X) * t1, KNEE_Z + (WHEEL_Z - KNEE_Z) * t1,
                w, w, side * 92.0, side * 120.0
            ))
        shin = shin.cut(make_compound(spocks))
        qdd_flange = make_cyl_y(WHEEL_X, WHEEL_Z, side * 96.0, side * 106.0, QDD_R)
        shin = safe_fuse([shin, qdd_flange]).cut(make_cyl_y(WHEEL_X, WHEEL_Z, side * 94.0, side * 108.0, 14.0))
        add(buckets, "aluminum_cnc", shin, (0.0, side * 74.0, 0.0))

        for k in range(4):
            a = math.radians(k * 90.0 + 45.0)
            add(buckets, "metal_fasteners", make_hex_bolt((0, -side, 0), V(WHEEL_X + 38.0 * math.cos(a), side * 96.0, WHEEL_Z + 38.0 * math.sin(a)), 2.8, 2.6), (0.0, side * 72.0, 0.0))

        # --- 6) Sleek Black Swept Cable Conduit (hip -> arc over knee -> QDD gland, like image2.png!) ---
        conduit_pts = [
            (-36.0, side * 144.0, 366.0),
            (-118.0, side * 168.0, 318.0),
            (-164.0, side * 172.0, 232.0),
            (-118.0, side * 144.0, 152.0),
            (-30.0, side * 114.0, 118.0),
        ]
        conduit = make_cable_conduit(conduit_pts, radius=4.8)
        add(buckets, "battery_holders_black", conduit, (0.0, side * 82.0, 0.0))


def build_unified_body_and_display(buckets):
    """Unified Single-Block Upper Body (240D x 252W x 270H, Z=275..545) + REAL 7" Layered Glass LCD."""
    # --- 1) ZIRO Red Center Shell (real 3.5 mm hollow wall!) ---
    outer = lofted_rounded_body(
        BODY_X_MIN, BODY_X_MAX,
        BODY_Y_MAX - BODY_Y_MIN,  # 252
        BODY_Z_MAX - BODY_Z_MIN,  # 270
        r_yz=32.0, r_front=24.0, r_back=24.0,
        z_center=BODY_Z_MID
    ).common(make_box_center(0.0, 0.0, BODY_Z_MID, 240.0, 252.0, 270.0))
    inner = lofted_rounded_body(
        BODY_X_MIN + BODY_WALL, BODY_X_MAX - BODY_WALL,
        (BODY_Y_MAX - BODY_Y_MIN) - 2.0 * BODY_WALL,
        (BODY_Z_MAX - BODY_Z_MIN) - 2.0 * BODY_WALL,
        r_yz=28.5, r_front=20.5, r_back=20.5,
        z_center=BODY_Z_MID
    ).common(make_box_center(0.0, 0.0, BODY_Z_MID, 233.0, 245.0, 263.0))
    shell = outer.cut(inner)

    # Front Bezel & Rear Hatch Openings + locating rabbets
    shell = shell.cut(rounded_rect_prism_x(BODY_X_MAX - 20.0, BODY_X_MAX + 5.0, FRONT_BEZ_W - 8.0, FRONT_BEZ_H - 8.0, FRONT_BEZ_R - 4.0, z_center=BODY_Z_MID))
    shell = shell.cut(rounded_rect_prism_x(BODY_X_MAX - 10.5, BODY_X_MAX + 5.0, FRONT_BEZ_W + 0.8, FRONT_BEZ_H + 0.8, FRONT_BEZ_R + 0.4, z_center=BODY_Z_MID))
    shell = shell.cut(rounded_rect_prism_x(BODY_X_MIN - 5.0, BODY_X_MIN + 20.0, REAR_HATCH_W - 8.0, REAR_HATCH_H - 8.0, REAR_HATCH_R - 4.0, z_center=BODY_Z_MID))
    shell = shell.cut(rounded_rect_prism_x(BODY_X_MIN - 5.0, BODY_X_MIN + 10.5, REAR_HATCH_W + 0.8, REAR_HATCH_H + 0.8, REAR_HATCH_R + 0.4, z_center=BODY_Z_MID))

    # Clean circular hip actuator cutouts (OD 96 mm at (-16, ±126, 345)) + diagonal cooling vents
    for side in (1.0, -1.0):
        shell = shell.cut(make_cyl_y(HIP_X, HIP_Z, side * 116.0, side * 132.0, 48.0))
        vents = []
        for vi in range(4):
            vb = make_box_center(0, 0, 0, 38.0, 14.0, 4.6)
            vb.rotate(V(0, 0, 0), V(0, 1, 0), -28.0)
            vb.translate(V(44.0, side * 124.0, 486.0 - vi * 12.0))
            vents.append(vb)
        shell = shell.cut(make_compound(vents))

    # Top LiDAR flat pad & cable bore
    shell = safe_fuse([shell, make_cyl_z(0.0, 0.0, BODY_Z_MAX - 4.0, BODY_Z_MAX, 36.0)])
    shell = shell.cut(make_cyl_z(0.0, 0.0, BODY_Z_MAX - 8.0, BODY_Z_MAX + 2.0, 10.0))

    # 4 internal M3 standoff bosses on front + 4 on rear gusseted to shell wall
    standoffs = []
    for sx_end, x_dir in ((BODY_X_MAX - 10.0, -1.0), (BODY_X_MIN + 10.0, 1.0)):
        for sy in (-92.0, 92.0):
            for sz in (BODY_Z_MID - 96.0, BODY_Z_MID + 96.0):
                boss = make_cyl_x(sy, sz, sx_end, sx_end + x_dir * 18.0, 5.5)
                y_sgn = 1.0 if sy > 0 else -1.0
                z_sgn = 1.0 if sz > BODY_Z_MID else -1.0
                y_web = make_box_center(sx_end + x_dir * 9.0, sy + y_sgn * 16.0, sz, 16.0, 32.0, 5.0)
                z_web = make_box_center(sx_end + x_dir * 9.0, sy, sz + z_sgn * 16.0, 16.0, 5.0, 32.0)
                bu = safe_fuse([boss, y_web, z_web]).cut(make_cyl_x(sy, sz, sx_end - x_dir * 2.0, sx_end + x_dir * 20.0, 1.6))
                standoffs.append(bu.common(outer))
    shell = safe_fuse([shell] + standoffs)
    add(buckets, "shell_red", shell, (0.0, 0.0, 310.0))

    # --- 2) Satin-White Front Face Bezel (X=+109..+120) ---
    fb_exp = (190.0, 0.0, 0.0)
    fb = rounded_rect_prism_x(109.0, 120.0, FRONT_BEZ_W, FRONT_BEZ_H, FRONT_BEZ_R, z_center=BODY_Z_MID)
    fb = safe_fillet_all(fb, 4.0, lambda e: abs(e.CenterOfMass.x - 120.0) < 0.25)
    fb_lip = rounded_rect_prism_x(102.5, 110.0, FRONT_BEZ_W - 8.5, FRONT_BEZ_H - 8.5, FRONT_BEZ_R - 4.2, z_center=BODY_Z_MID)
    fb_in = rounded_rect_prism_x(101.0, 116.5, FRONT_BEZ_W - 15.5, FRONT_BEZ_H - 15.5, FRONT_BEZ_R - 7.8, z_center=BODY_Z_MID)
    fb = safe_fuse([fb, fb_lip]).cut(fb_in)
    # Recessed display opening (200 x 130 mm)
    fb = fb.cut(rounded_rect_prism_x(115.0, 122.0, LCD_FRAME_W + 0.8, LCD_FRAME_H + 0.8, LCD_FRAME_R + 0.4, z_center=LCD_Z))
    # Upper camera opening (Z=502) & Lower sensor bar slot (Z=316, 134x24 mm)
    fb = fb.cut(rounded_rect_prism_x(114.0, 122.0, 48.0, 26.0, 10.0, z_center=CAM_TOP_Z))
    fb = fb.cut(rounded_rect_prism_x(114.0, 122.0, SENSOR_BAR_W, SENSOR_BAR_H, 11.0, z_center=SENSOR_BAR_Z))
    add(buckets, "fairing_white", fb, fb_exp)

    # Upper Camera (+25° tilt, OD 22 mm centered Z=502)
    uc_pod = rounded_rect_prism_x(114.2, 119.5, 46.8, 24.8, 9.5, z_center=CAM_TOP_Z)
    uc_bar = make_cyl_x(0.0, 0.0, -4.0, 7.0, 11.0).cut(make_cyl_x(0.0, 0.0, 2.2, 8.0, 7.4))
    uc_bar.rotate(V(0, 0, 0), V(0, 1, 0), -25.0)
    uc_bar.translate(V(115.0, 0.0, CAM_TOP_Z))
    add(buckets, "servos_dark", safe_fuse([uc_pod, uc_bar]), (202.0, 0.0, 0.0))
    uc_trim = make_tube_x(0.0, 0.0, 5.8, 7.1, 9.8, 7.6)
    uc_trim.rotate(V(0, 0, 0), V(0, 1, 0), -25.0)
    uc_trim.translate(V(115.0, 0.0, CAM_TOP_Z))
    add(buckets, "metal_fasteners", uc_trim, (210.0, 0.0, 0.0))

    # Lower Sensor Bar (134 x 24 mm, Z=304..328, -20° lower cam + 2x VL53L1X + 4 mic holes)
    sb = rounded_rect_prism_x(114.0, 119.0, SENSOR_BAR_W - 0.8, SENSOR_BAR_H - 0.8, 10.6, z_center=SENSOR_BAR_Z)
    lc = make_cyl_x(0.0, 0.0, -3.5, 6.2, 7.8).cut(make_cyl_x(0.0, 0.0, 2.0, 7.0, 5.0))
    lc.rotate(V(0, 0, 0), V(0, 1, 0), 20.0)
    lc.translate(V(115.8, 0.0, SENSOR_BAR_Z))
    for ty in (-42.0, 42.0):
        sb = sb.cut(make_cyl_x(ty, SENSOR_BAR_Z, 116.8, 120.0, 4.8))
    for my in (-56.0, -22.0, 22.0, 56.0):
        sb = sb.cut(make_cyl_x(my, SENSOR_BAR_Z, 115.5, 120.0, 1.5))
    add(buckets, "servos_dark", safe_fuse([sb, lc]), (202.0, 0.0, 0.0))

    # --- 3) REAL 7-INCH LAYERED GLASS LCD FACE (NO 3D white plastic eye bars!) ---
    # 3a) Slim matte-black display frame/gasket (200 x 130 mm)
    s_bezel = rounded_rect_prism_x(116.5, 120.8, LCD_FRAME_W, LCD_FRAME_H, LCD_FRAME_R, z_center=LCD_Z)
    s_bezel = s_bezel.cut(rounded_rect_prism_x(115.5, 122.0, LCD_ACTIVE_W, LCD_ACTIVE_H, 8.0, z_center=LCD_Z))
    add(buckets, "screen_bezel_dark", s_bezel, (245.0, 0.0, 0.0))

    # 3b) Flat active LCD panel plane (176 x 106 mm, front face EXACT X=+118.400 mm)
    lcd_panel = make_box_center(118.0, 0.0, LCD_Z, 0.8, LCD_ACTIVE_W, LCD_ACTIVE_H)
    add(buckets, "screen_lcd_panel", lcd_panel, (290.0, 0.0, 0.0))

    # 3c) Glossy tempered cover glass (194 x 124 x 1.8 mm, X=+119.5..+121.3 mm)
    c_glass = rounded_rect_prism_x(119.5, 121.3, LCD_GLASS_W, LCD_GLASS_H, LCD_GLASS_R, z_center=LCD_Z)
    c_glass = safe_chamfer_all(c_glass, 0.6, lambda e: abs(e.CenterOfMass.x - 121.3) < 0.2)
    add(buckets, "screen_cover_glass", c_glass, (335.0, 0.0, 0.0))

    # 3d) Rear LCD driver PCB behind LCD panel
    add(buckets, "pcb_green", make_box_center(99.0, 0.0, LCD_Z, 2.0, 140.0, 84.0), (122.0, 0.0, 0.0))

    # --- 4) Satin-White Rear Service Hatch (X=-120..-109) ---
    rh_exp = (-215.0, 0.0, 0.0)
    rh = rounded_rect_prism_x(-120.0, -109.0, REAR_HATCH_W, REAR_HATCH_H, REAR_HATCH_R, z_center=BODY_Z_MID)
    rh = safe_fillet_all(rh, 3.8, lambda e: abs(e.CenterOfMass.x + 120.0) < 0.25)
    rh_lip = rounded_rect_prism_x(-110.0, -102.5, REAR_HATCH_W - 8.5, REAR_HATCH_H - 8.5, REAR_HATCH_R - 4.2, z_center=BODY_Z_MID)
    rh_in = rounded_rect_prism_x(-116.5, -101.0, REAR_HATCH_W - 15.5, REAR_HATCH_H - 15.5, REAR_HATCH_R - 7.8, z_center=BODY_Z_MID)
    rh = safe_fuse([rh, rh_lip]).cut(rh_in)

    # Speaker dot-matrix grill (OD 84 mm, Z=448) + RPi5 vertical exhaust slots
    holes = [make_cyl_x(0.0, REAR_GRILL_Z, -122.0, -114.0, 2.0)]
    for rr, cnt, hr in ((8.5, 6, 1.9), (17.0, 12, 1.8), (25.5, 18, 1.7), (34.0, 24, 1.6), (41.0, 30, 1.4)):
        for k in range(cnt):
            a = 2.0 * math.pi * k / cnt
            holes.append(make_cyl_x(rr * math.cos(a), REAR_GRILL_Z + rr * math.sin(a), -122.0, -114.0, hr))
    for sy in (-66.0, -56.0, 56.0, 66.0):
        holes.append(rounded_rect_prism_x(-122.0, -114.0, 4.6, 54.0, 2.0, y_center=sy, z_center=436.0))
    rh = rh.cut(make_compound(holes))
    rh = rh.cut(make_cyl_x(0.0, REAR_PWR_Z, -122.0, -114.0, 10.6))
    rh = rh.cut(rounded_rect_prism_x(-122.0, -114.0, 86.0, 22.0, 10.2, z_center=REAR_IO_Z))
    add(buckets, "fairing_white", rh, rh_exp)

    for by, bz in ((-82.0, 496.0), (82.0, 496.0), (-82.0, 322.0), (82.0, 322.0)):
        add(buckets, "metal_fasteners", make_hex_bolt((-1, 0, 0), V(-120.0, by, bz), 2.6, 2.2), (-230.0, 0.0, 0.0))
    add(buckets, "chrome_steel", make_tube_x(0.0, REAR_PWR_Z, -120.8, -116.2, 10.2, 7.2), (-232.0, 0.0, 0.0))
    add(buckets, "fairing_white", make_cyl_x(0.0, REAR_PWR_Z, -120.2, -116.8, 6.8), (-232.0, 0.0, 0.0))
    io_b = rounded_rect_prism_x(-118.8, -114.8, 85.2, 21.2, 9.8, z_center=REAR_IO_Z)
    io_b = io_b.cut(make_cyl_x(26.0, REAR_IO_Z, -120.0, -113.0, 4.9))
    io_b = io_b.cut(rounded_rect_prism_x(-120.0, -113.0, 10.4, 3.8, 1.6, z_center=REAR_IO_Z))
    io_b = io_b.cut(make_box_center(-117.0, -26.0, REAR_IO_Z, 5.5, 16.0, 8.2))
    add(buckets, "servos_dark", io_b, (-228.0, 0.0, 0.0))
    add(buckets, "chrome_steel", make_tube_x(26.0, REAR_IO_Z, -119.4, -115.5, 4.5, 2.5), (-236.0, 0.0, 0.0))
    ks = safe_fuse([make_box_center(-118.8, -26.0, REAR_IO_Z, 4.0, 14.5, 7.2), make_box_center(-121.8, -29.0, REAR_IO_Z, 4.8, 6.2, 7.4)])
    add(buckets, "killswitch_red", ks, (-248.0, 0.0, 0.0))


def build_internals(buckets):
    """5 mm CNC skeleton, 12-cell 6S2P 21700, STM32+IMU, RPi5+AI HAT+, and 10W acoustic speaker."""
    # 1) CNC 6061 Aluminum Skeleton (anchor at origin!)
    side_walls = []
    for side in (1.0, -1.0):
        sw = make_box_center(-8.0, side * SIDE_WALL_Y, 377.0, 168.0, SIDE_WALL_T, 198.0)
        # Circular hip actuator mounting bore
        sw = sw.cut(make_cyl_y(HIP_X, HIP_Z, side * 95.0, side * 106.0, 26.0))
        # Lightening windows
        sw = sw.cut(make_box_center(46.0, side * SIDE_WALL_Y, 422.0, 36.0, 12.0, 52.0))
        sw = sw.cut(make_box_center(-54.0, side * SIDE_WALL_Y, 422.0, 34.0, 12.0, 52.0))
        sw = sw.cut(make_box_center(44.0, side * SIDE_WALL_Y, 314.0, 38.0, 12.0, 42.0))
        side_walls.append(sw)

    deck_bot = rounded_rect_prism_z(DECK_BOT_Z - 2.0, DECK_BOT_Z + 2.0, 168.0, 204.0, 8.0, x_center=-8.0)
    deck_mid = rounded_rect_prism_z(DECK_MID_Z - 2.0, DECK_MID_Z + 2.0, 164.0, 204.0, 8.0, x_center=-8.0)
    deck_top = rounded_rect_prism_z(DECK_TOP_Z - 2.0, DECK_TOP_Z + 2.0, 160.0, 204.0, 8.0, x_center=-8.0)
    standoffs = [make_cyl_z(px, py, DECK_BOT_Z + 2.0, DECK_TOP_Z - 2.0, 5.0) for px in (-76.0, 60.0) for py in (-86.0, 86.0)]
    add(buckets, "aluminum_cnc", safe_fuse([deck_bot, deck_mid, deck_top] + side_walls + standoffs), (0.0, 0.0, 0.0))

    # 2) 6S2P 21700 Battery Pack (12 distinct cylindrical cells, Z=282..334)
    bat_exp = (118.0, 0.0, -90.0)
    cells, busbars = [], []
    for row_z in (295.0, 317.5):
        for col in range(6):
            cx = -62.5 + col * 23.0
            cells.append(make_cyl_y(cx, row_z, -33.5, 33.5, 10.5))
            if col < 5 and col % 2 == 0:
                busbars.append(make_box_center(cx + 11.5, 35.8, row_z, 26.0, 1.0, 8.0))
                busbars.append(make_box_center(cx + 11.5, -35.8, row_z, 26.0, 1.0, 8.0))
    strap = Part.Face(Part.makePolygon([V(-80, -37, 282), V(68, -37, 282), V(68, -37, 331), V(-80, -37, 331), V(-80, -37, 282)])).extrude(V(0, 74, 0))
    strap = strap.cut(make_box_center(-6.0, 0.0, 306.5, 144.0, 78.0, 45.0))
    add(buckets, "battery_blue", safe_fuse(cells + [strap.common(make_box_center(-32.0, 0.0, 306.5, 12.0, 80.0, 56.0)),
                                                    strap.common(make_box_center(20.0, 0.0, 306.5, 12.0, 80.0, 56.0))]), bat_exp)
    add(buckets, "chrome_steel", safe_fuse(busbars), bat_exp)
    add(buckets, "battery_holders_black", safe_fuse([make_box_center(-5.0, 32.5, 306.2, 140.0, 5.5, 47.0), make_box_center(-5.0, -32.5, 306.2, 140.0, 5.5, 47.0)]), bat_exp)
    add(buckets, "pcb_green", make_box_center(-5.0, 0.0, 331.2, 118.0, 44.0, 2.0), bat_exp)
    add(buckets, "xt60_yellow", rounded_rect_prism_x(58.0, 73.0, 16.0, 8.6, 3.0, y_center=-24.0, z_center=306.0), bat_exp)
    add(buckets, "copper_brass", safe_fuse([make_cyl_x(-27.2, 306.0, 71.0, 76.0, 2.0), make_cyl_x(-20.8, 306.0, 71.0, 76.0, 2.0)]), bat_exp)

    # 3) STM32 Carrier PCB (Z=352..374) + Centered IMU + 25A Blade Fuse
    stm_exp = (0.0, 0.0, 52.0)
    add(buckets, "copper_brass", safe_fuse([make_cyl_z(sx, sy, DECK_MID_Z + 2.0, 353.0, 2.8) for sx in (-64.0, 56.0) for sy in (-42.0, 42.0)]), stm_exp)
    add(buckets, "pcb_green", make_box_center(-4.0, 0.0, 354.0, 145.0, 100.0, 2.0), stm_exp)
    add(buckets, "servos_dark", safe_fuse([
        make_box_center(-28.0, 0.0, 356.8, 16.0, 16.0, 3.6),
        make_box_center(-54.0, -24.0, 358.5, 13.0, 13.0, 7.0),
        make_box_center(-54.0, 0.0, 358.5, 13.0, 13.0, 7.0),
    ]), stm_exp)
    add(buckets, "rubber_pads", make_box_center(0.0, 0.0, 357.0, 18.0, 18.0, 4.0), stm_exp)
    add(buckets, "pcb_green", make_box_center(0.0, 0.0, 359.8, 14.0, 14.0, 1.6), stm_exp)
    add(buckets, "servos_dark", make_box_center(0.0, 0.0, 361.2, 5.0, 5.0, 1.2), stm_exp)
    add(buckets, "chrome_steel", safe_fuse([make_cyl_z(-54.0, cy, 355.0, 370.0, 5.0) for cy in (20.0, 34.0)] + [make_cyl_z(30.0, cy, 355.0, 370.0, 5.0) for cy in (20.0, 34.0)]), stm_exp)
    add(buckets, "coil_spring_red", make_box_center(48.0, -28.0, 362.5, 19.0, 6.0, 15.0), stm_exp)
    add(buckets, "fairing_white", safe_fuse([make_box_center(58.0, 0.0, 359.5, 8.0, 22.0, 9.0), make_box_center(58.0, 26.0, 359.5, 8.0, 18.0, 9.0), make_box_center(18.0, -39.0, 359.5, 28.0, 8.0, 9.0)]), stm_exp)

    # 4) Raspberry Pi 5 + Active Cooler + AI HAT+ (Hailo-8L) (Z=395..465)
    rpi_exp = (0.0, 0.0, 114.0)
    add(buckets, "pcb_green", safe_fuse([make_box_center(8.0, 0.0, 398.0, 56.0, 85.0, 1.8), make_box_center(8.0, 0.0, 428.0, 56.0, 65.0, 1.8)]), rpi_exp)
    add(buckets, "rpi_ports_blue", make_box_center(14.0, -35.0, 406.5, 14.0, 17.0, 15.5), rpi_exp)
    add(buckets, "servos_dark", make_box_center(-3.0, -35.0, 406.5, 14.0, 17.0, 15.5), rpi_exp)
    add(buckets, "chrome_steel", make_box_center(29.0, -34.0, 406.0, 15.5, 20.0, 14.0), rpi_exp)
    add(buckets, "servos_dark", make_box_center(-15.0, 0.0, 403.5, 5.2, 51.0, 9.0), rpi_exp)
    add(buckets, "copper_brass", make_box_center(37.0, 12.0, 413.0, 1.5, 12.0, 30.0), rpi_exp)
    c_fins = [make_box_center(-11.0 + i * 6.0, 8.0, 411.5, 2.0, 40.0, 7.0) for i in range(7)]
    add(buckets, "aluminum_cnc", safe_fuse([make_box_center(8.0, 8.0, 403.5, 42.0, 42.0, 9.0)] + c_fins), rpi_exp)
    add(buckets, "servos_dark", safe_fuse([make_tube_z(8.0, -4.0, 407.0, 417.0, 16.0, 13.0), make_box_center(8.0, 2.0, 431.5, 22.0, 42.0, 4.5)]), rpi_exp)
    add(buckets, "copper_brass", safe_fuse([make_cyl_z(sx, sy, 399.0, 427.0, 2.3) for sx in (-16.0, 32.0) for sy in (-28.0, 28.0)]), rpi_exp)

    # 5) 10W Acoustic Speaker Chamber (behind rear dot-matrix grill Z=448)
    spk = rounded_rect_prism_x(-84.0, -56.0, 78.0, 62.0, 10.0, z_center=REAR_GRILL_Z)
    spk = spk.cut(make_cyl_x(0.0, REAR_GRILL_Z, -86.0, -75.0, 24.0))
    spk = safe_fuse([spk, make_cyl_x(0.0, REAR_GRILL_Z, -78.0, -74.0, 10.5)])
    add(buckets, "speaker_chamber", spk, (-125.0, 0.0, 18.0))


def build_lidar_turret(buckets):
    """Low-profile LD19 (Ø54 x 35) inside open 3-post CNC cage + glowing status LED ring (Z=545..598)."""
    ld_base = make_cyl_z(0.0, 0.0, LIDAR_Z_BASE, 556.0, LD19_OD / 2.0)
    ld_spindle = make_cyl_z(0.0, 0.0, 555.0, 574.0, 8.5)
    ld_lid = make_cyl_z(0.0, 0.0, 573.0, 580.0, 26.0)
    add(buckets, "lidar_black", safe_fuse([ld_base, ld_spindle, ld_lid]), (0.0, 0.0, 342.0))

    # Glowing green/cyan status LED ring (nod to image2.png prototype video!)
    add(buckets, "lidar_led_ring", make_tube_z(0.0, 0.0, 546.5, 549.5, 29.0, 26.2), (0.0, 0.0, 336.0))

    rotor = safe_fuse([
        make_cyl_z(0.0, 0.0, 558.0, 571.0, 20.0),
        make_cyl_x(0.0, 564.5, 15.0, 23.0, 4.8),
        make_cyl_x(0.0, 564.5, -23.0, -15.0, 4.8),
    ]).cut(make_cyl_z(0.0, 0.0, 556.0, 573.0, 9.0))
    add(buckets, "lidar_rotor", rotor, (0.0, 0.0, 392.0))

    # Open 3-post CNC aluminum cage (Ø68 mm)
    c_bot = make_tube_z(0.0, 0.0, LIDAR_Z_BASE, 550.0, CAGE_OD / 2.0, 28.0)
    c_top = make_tube_z(0.0, 0.0, 589.5, 593.0, CAGE_OD / 2.0, 28.0)
    posts = [make_cyl_z(30.8 * math.cos(math.radians(d)), 30.8 * math.sin(math.radians(d)), 548.0, 591.5, 2.75) for d in (60.0, 180.0, 300.0)]
    add(buckets, "aluminum_cnc", safe_fuse([c_bot, c_top] + posts), (0.0, 0.0, 330.0))

    # Matte black top dust cap (Z=592..598.0 mm!)
    cap_lo = make_cyl_z(0.0, 0.0, 592.0, 596.0, 33.0)
    cap_top = Part.makeCone(33.0, 30.5, 2.0, V(0, 0, 596.0), V(0, 0, 1))
    add(buckets, "lidar_black", safe_fuse([cap_lo, cap_top]), (0.0, 0.0, 426.0))


# ---------------------------------------------------------------------------
# Export & Audit Pipeline
# ---------------------------------------------------------------------------
def export_mesh(shape, filepath, linear_deflection=0.16, angular_deflection=0.14):
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=linear_deflection, AngularDeflection=angular_deflection, Relative=False)
    mesh.write(filepath)
    return {"facets": mesh.CountFacets, "points": mesh.CountPoints, "watertight": bool(mesh.isSolid())}


def bb_dict(bb):
    return {
        "xmin": round(bb.XMin, 3), "xmax": round(bb.XMax, 3), "x_span": round(bb.XLength, 3),
        "ymin": round(bb.YMin, 3), "ymax": round(bb.YMax, 3), "y_span": round(bb.YLength, 3),
        "zmin": round(bb.ZMin, 3), "zmax": round(bb.ZMax, 3), "z_span": round(bb.ZLength, 3),
    }


def main():
    print("=== Building ZIRO v3 Unified Upper Body + Heavy Actuators + Layered LCD (FreeCAD 1.1) ===")
    doc = App.newDocument("ZIRO_Complete_Assembly")

    buckets = {}
    build_wheels_and_qdd(buckets)
    build_heavy_actuators_and_legs(buckets)
    build_unified_body_and_display(buckets)
    build_internals(buckets)
    build_lidar_turret(buckets)

    mesh_inventory, exploded_offsets, part_stats, step_objects = {}, {}, {}, []
    all_exp_bb = App.BoundBox()
    lcd_asm_bb = None
    lcd_exp_bb = None

    for name, items in buckets.items():
        asm_comp = make_compound([sh for (sh, _) in items])
        exp_comp = make_compound([translate_shape(sh, vec) for (sh, vec) in items])
        all_exp_bb.add(exp_comp.BoundBox)

        if name == "screen_lcd_panel":
            lcd_asm_bb = bb_dict(asm_comp.BoundBox)
            lcd_exp_bb = bb_dict(exp_comp.BoundBox)

        obj = doc.addObject("Part::Feature", name)
        obj.Shape = asm_comp
        step_objects.append(obj)

        asm_path = os.path.join(MESH_ASM_DIR, f"{name}.stl")
        exp_path = os.path.join(MESH_EXP_DIR, f"{name}.stl")
        lin_def = 0.08 if name in ("coil_spring_red", "killswitch_red", "lidar_rotor", "lidar_led_ring") else 0.16
        ang_def = 0.12 if name in ("tires_rubber", "shell_red", "fairing_white", "rims_cnc_silver", "coil_spring_red") else 0.16

        asm_info = export_mesh(asm_comp, asm_path, lin_def, ang_def)
        export_mesh(exp_comp, exp_path, lin_def, ang_def)

        bb, bbe = asm_comp.BoundBox, exp_comp.BoundBox
        u_vecs = []
        for (_, v) in items:
            lv = [round(v[0], 2), round(v[1], 2), round(v[2], 2)]
            if lv not in u_vecs:
                u_vecs.append(lv)
        exploded_offsets[name] = {
            "primary_offset_mm": u_vecs[0] if len(u_vecs) == 1 else u_vecs,
            "per_solid_exploded_mesh": exp_path,
            "exploded_bbox_mm": bb_dict(bbe),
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
            "bbox_mm": bb_dict(bb),
        }
        print(
            f"  [{name:22s}] valid={part_stats[name]['valid']} "
            f"wt={str(asm_info['watertight']):5s} "
            f"solids={part_stats[name]['solids']:2d} "
            f"Z=[{bb.ZMin:6.2f},{bb.ZMax:6.2f}] facets={asm_info['facets']:6d}"
        )

    doc.recompute()
    doc.saveAs(FCSTD_PATH)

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
            "version": "v3_unified_heavy_lcd",
            "units": "mm",
            "coordinate_system": "+X Forward, +Y Left, +Z Up, Ground Z=0",
            "assembled_dir": MESH_ASM_DIR,
            "exploded_dir": MESH_EXP_DIR,
            "lcd_panel_bbox": {"assembled_mm": lcd_asm_bb, "exploded_mm": lcd_exp_bb},
            "full_exploded_bbox_mm": bb_dict(all_exp_bb),
            "parts": exploded_offsets,
        }, f, indent=2)

    step_shape = Part.read(STEP_PATH)
    s_bb = step_shape.BoundBox
    invalid_solids = sum(1 for s in step_shape.Solids if not s.isValid())

    report = {
        "version": "v3_unified_heavy_lcd",
        "fcstd_path": FCSTD_PATH,
        "step_path": STEP_PATH,
        "step_size_mb": round(os.path.getsize(STEP_PATH) / (1024 * 1024), 2),
        "fcstd_size_mb": round(os.path.getsize(FCSTD_PATH) / (1024 * 1024), 2),
        "step_valid": bool(step_shape.isValid()),
        "step_total_solids": len(step_shape.Solids),
        "step_invalid_solids": invalid_solids,
        "step_bbox_mm": bb_dict(s_bb),
        "exploded_bbox_mm": bb_dict(all_exp_bb),
        "lcd_panel_bbox": {
            "assembled_mm": lcd_asm_bb,
            "exploded_mm": lcd_exp_bb,
            "front_face_x_assembled_mm": lcd_asm_bb["xmax"] if lcd_asm_bb else None,
            "front_face_x_exploded_mm": lcd_exp_bb["xmax"] if lcd_exp_bb else None,
        },
        "parts": part_stats,
        "mesh_inventory": mesh_inventory,
    }
    with open(REPORT_JSON, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print(f"STEP AUDIT: valid={report['step_valid']} solids={report['step_total_solids']} invalid={invalid_solids} size={report['step_size_mb']} MB")
    print(f"ASSEMBLED BBOX (mm): X=[{s_bb.XMin:.2f},{s_bb.XMax:.2f}] | Y=[{s_bb.YMin:.2f},{s_bb.YMax:.2f}] | Z=[{s_bb.ZMin:.2f},{s_bb.ZMax:.2f}]")
    print(f"EXPLODED BBOX (mm): X=[{all_exp_bb.XMin:.1f},{all_exp_bb.XMax:.1f}] | Y=[{all_exp_bb.YMin:.1f},{all_exp_bb.YMax:.1f}] | Z=[{all_exp_bb.ZMin:.1f},{all_exp_bb.ZMax:.1f}]")
    print(f"LCD PANEL ASM: {lcd_asm_bb}")
    print(f"LCD PANEL EXP: {lcd_exp_bb}")
    print("=== DONE ===")


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
        sys.exit(1)
