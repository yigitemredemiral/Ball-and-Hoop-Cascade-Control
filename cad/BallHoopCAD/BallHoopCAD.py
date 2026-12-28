# EE407 Group 15 - Ball and Hoop setup, Fusion 360 script.
# Builds all printed parts in a new design and exports one STL per part to ../stl.
# Coordinates in mm: X right, Y toward the camera, Z up. Hoop axis is parallel to Y.
import adsk.core, adsk.fusion, traceback, math, os

# ---------------- parameters (mm) ----------------
H = 128.0            # hoop axis height above the table
# hoop
R_OUT = 99.0         # outer radius (198 mm OD: every part fits a 200 mm cube)
RC = 89.0            # O-ring centre radius (ring length 2*pi*89 = 559 mm)
RF = 88.2            # rim inner face (O-ring snaps into a 2.5 mm wide slot)
RREC = 91.3          # recess between the O-rings, clears the ball
Y_DISK0, T_DISK = 10.0, 3.0
Y_OR1, OR_GAP, OR_R = 22.0, 14.7, 1.45   # first O-ring plane, spacing, groove radius (3 mm cord)
LIP = 2.5
Y_RIM1 = Y_OR1 + OR_GAP + LIP            # front edge of the rim
REC_HALF = 5.8
POST_R, Y_POST1 = 7.0, 30.0              # magnet post
MAG_R, MAG_D = 2.1, 1.6                  # 4 x 1.5 mm diametric magnet (measured A8, A9)
HUB_BOLT_R = 12.0
# hub
SHAFT_R, FLAT = 3.0, 2.3                 # measured: shaft 5.8 mm, 5.1 mm across the flat
# motor (JGB37-520) - CHECK ON THE REAL MOTOR
UP_T = 5.0                               # upright thickness
SHAFT_OFF = 7.0                          # shaft offset from gearbox centre (measured (22-8.3)/2 = 6.85)
# enclosure parts (measured 2026-12-12):
#   FT232 board 36.1 x 18.2 mm, 42.5 mm long with the right-angle pins; mini-USB at one end
#   DC jack (female, push terminals): round barrel 9.6 mm dia, square body 15 x 15 mm
# measured: boss 11.8 mm dia x 6.3 mm, shaft 21.3 mm from the motor face, flat 12.2 mm from the tip
MOT_PCD = 31.0                           # 6 x M3 on 31 mm circle
MOT_R = 18.5
# camera (Piranha 9635, clip removed; measured standing on the lens barrel):
#   barrel 20 dia x 13.2, body 80 (x) x 33 (z), oval boss top 31.1 from the barrel end,
#   hinge knuckle on the lens axis: pin centre 41.1 from the barrel end, knuckle r 9.1, 14.8 long, pin 3.6
CAM_Y0 = 330.0     # barrel end face (lens), about 290 mm in front of the hoop

M3 = 1.6
tbm = adsk.fusion.TemporaryBRepManager.get()


def P(x, y, z):
    return adsk.core.Point3D.create(x / 10, y / 10, z / 10)


def box(x0, x1, y0, y1, z0, z1):
    c = P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    obb = adsk.core.OrientedBoundingBox3D.create(
        c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
        (x1 - x0) / 10, (y1 - y0) / 10, (z1 - z0) / 10)
    return tbm.createBox(obb)


def cyl(p1, p2, r, r2=None):
    return tbm.createCylinderOrCone(P(*p1), r / 10, P(*p2), (r if r2 is None else r2) / 10)


def ycyl(r, y0, y1, x=0.0, z=H):
    return cyl((x, y0, z), (x, y1, z), r)


def torus_y(y, R, r):
    return tbm.createTorus(P(0, y, H), adsk.core.Vector3D.create(0, 1, 0), R / 10, r / 10)


def U(a, b):
    tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
    return a


def D(a, b):
    tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return a


def I(a, b):
    tbm.booleanOperation(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)
    return a


# webcam USB cable channel: U section, 7 x 7 inside, 3.2 mm slot on top (cable 3.4 clips in)
# USB plug 15.5 x 7.9: every hole it passes through is at least 18 x 10
def channel(b, y0, y1, zb, bolts=()):
    for sx in (-1, 1):
        U(b, box(min(sx * 3.5, sx * 5.5), max(sx * 3.5, sx * 5.5), y0, y1, zb - 0.1, zb + 9))
        U(b, box(min(sx * 1.6, sx * 3.5), max(sx * 1.6, sx * 3.5), y0, y1, zb + 7, zb + 9))
    for y in bolts:                                   # open the lips over the bolt heads
        D(b, box(-3.6, 3.6, y - 4, y + 4, zb + 6.9, zb + 9.5))
    return b


# channel cover: inverted U pressed over the channel walls (outer +-5.5), 0.15 mm per side
def channel_cover(y0, y1, zb):
    b = box(-6.9, 6.9, y0, y1, zb + 9, zb + 10.5)
    for sx in (-1, 1):
        U(b, box(min(sx * 5.65, sx * 6.9), max(sx * 5.65, sx * 6.9), y0, y1, zb + 4.5, zb + 9.05))
    return b


# ---------------- parts ----------------
def hoop():
    b = ycyl(R_OUT, Y_DISK0, Y_RIM1)
    D(b, ycyl(RF, Y_DISK0 + T_DISK, Y_RIM1 + 1))
    yc = Y_OR1 + OR_GAP / 2
    D(b, ycyl(RREC, yc - REC_HALF, yc + REC_HALF))
    D(b, torus_y(Y_OR1, RC, OR_R))
    D(b, torus_y(Y_OR1 + OR_GAP, RC, OR_R))
    U(b, ycyl(POST_R, Y_DISK0 + 1, Y_POST1))
    D(b, ycyl(MAG_R, Y_POST1 - MAG_D, Y_POST1 + 1))
    D(b, ycyl(3.4, Y_DISK0 - 1, 17.5))                # clearance for the shaft tip (reaches y=16.3)
    for a in (90, 210, 330):
        x, z = HUB_BOLT_R * math.cos(math.radians(a)), H + HUB_BOLT_R * math.sin(math.radians(a))
        D(b, ycyl(M3, Y_DISK0 - 1, Y_DISK0 + T_DISK + 1, x, z))
    return b


def hub():
    b = ycyl(18.0, 7.0, Y_DISK0)
    U(b, ycyl(9.0, 2.0, 7.5))                          # starts at y=2: the 6.3 mm boss ends at y=1.3
    bore = ycyl(SHAFT_R, 0, Y_DISK0 + 1)
    I(bore, box(-SHAFT_R - 1, FLAT, 0, Y_DISK0 + 1, H - 5, H + 5))
    D(b, bore)
    # two M3 set-screw bolts (headless) at 90 deg, each with a captive M3 nut (5.5 mm AF, 2.4 mm thick).
    # screw 1 (+x) presses on the D flat, screw 2 (+z) on the round side.
    # The nut slots open toward the motor (y = 0): drop the nuts in before mounting.
    # screws at y=6: the shaft flat starts at y=4.1 (21.3 - 12.2 - 5)
    D(b, cyl((0, 6.0, H), (12, 6.0, H), M3))                         # screw 1 clearance
    D(b, box(4.6, 7.3, 0, 9.1, H - 3.3, H + 3.3))                    # nut 1 slot
    D(b, cyl((0, 6.0, H), (0, 6.0, H + 12), M3))                     # screw 2 clearance
    D(b, box(-3.3, 3.3, 0, 9.1, H + 4.6, H + 7.3))                   # nut 2 slot
    for a in (90, 210, 330):
        x, z = HUB_BOLT_R * math.cos(math.radians(a)), H + HUB_BOLT_R * math.sin(math.radians(a))
        D(b, ycyl(M3, 6, Y_DISK0 + 1, x, z))
    return b


# ---- electronics box: the stand is a closed box behind the hoop ----
# Inside: motor (bolted to the inner face of the front wall), full-size breadboard
# (165 x 55) flat on the floor behind the motor, Blue Pill and TB6612 on the breadboard,
# buck taped to the left wall, FT232 on a ledge at the back wall with its mini-USB
# through the wall, DC jack in the back wall. Top lid with 4 M3 x 12 bolts into captive nuts.
BX = 95.0           # half width (190 mm)
BY0 = -118.0        # back face of the box
BZ = 157.0          # top of the walls, lid 3 mm on top
WT = 3.0            # side and back wall thickness
FT = 5.0            # floor thickness
POSTS = [(-88, -111), (88, -111), (-60, -9), (60, -9)]    # lid bolt posts (8 x 8) with captive nuts
COL = (-12, 12, -19, -5)                                   # AS5600 arm column (x0, x1, y0, y1)
ARM_BOLTS = [(-8, 148), (8, 154)]                          # M3 x 20 from inside, nuts in the front face


def stand():
    b = box(-BX, BX, BY0, 40, 0, FT)                        # floor, extends 40 mm in front of the hoop
    U(b, box(-12, 12, 39.9, 70, 2, FT))                     # tongue for the camera boom
    U(b, box(-BX, BX, -UP_T, 0, 0, BZ))                     # front wall (motor plate)
    U(b, box(-BX, BX, BY0, BY0 + WT, 0, BZ))                # back wall
    for s_ in (-1, 1):                                      # side walls
        U(b, box(s_ * BX - (WT if s_ > 0 else 0), s_ * BX + (0 if s_ > 0 else WT), BY0, 0, 0, BZ))
    for x, y in POSTS:
        U(b, box(x - 4, x + 4, y - 4, y + 4, 0, BZ))
        D(b, cyl((x, y, BZ - 14), (x, y, BZ + 1), M3))      # M3 x 12 bolt from the lid
        yo = (y, y + 4.1) if y < -50 else (y - 4.1, y)      # nut slot opens into the box
        D(b, box(x - 2.85, x + 2.85, yo[0], yo[1], BZ - 8, BZ - 5.4))   # captive M3 nut
    # FT232 ledge on the back wall: top at z 58, 45 deg stepped underside, x = +45
    for k in range(5):
        U(b, box(34, 56, BY0 + WT - 0.1, BY0 + WT + 20 - 4 * k, 54 - 4 * k, 58))
    D(b, box(38.5, 51.5, BY0 - 1, BY0 + WT + 0.5, 56.6, 66.6))   # mini-USB plug opening
    # DC jack, x = -45, z = 60: barrel through a 10 mm hole, square body in a 15.4 mm sleeve
    U(b, box(-45 - 9.7, -45 + 9.7, BY0 + WT - 0.1, BY0 + WT + 10, 60 - 9.7, 60 + 9.7))
    D(b, box(-45 - 7.7, -45 + 7.7, BY0 + WT, BY0 + WT + 11, 60 - 7.7, 60 + 7.7))
    D(b, cyl((-45, BY0 - 1, 60), (-45, BY0 + WT + 1, 60), 5.0))
    for x in range(-60, 61, 20):                            # vent slots high in the back wall
        D(b, box(x - 1.5, x + 1.5, BY0 - 1, BY0 + WT + 1, 95, 140))
    channel(b, 0, 70, FT, bolts=(50, 62))                   # cable channel on the base, under the hoop
    D(b, box(-11, 11, -UP_T - 1, 1, FT, FT + 12))           # webcam cable into the box (USB plug passes)
    D(b, box(-82, -62, BY0 - 1, BY0 + WT + 1, 20, 32))      # all cables out at the back
    for y in (50, 62):                                      # boom bolts
        D(b, cyl((0, y, -1), (0, y, 7), M3))
    for x in (-85, 85):                                     # M4 holes to fix the front edge to a board
        D(b, cyl((x, 30, -1), (x, 30, 7), 2.25))
    gz = H - SHAFT_OFF                                      # gearbox centre
    D(b, ycyl(6.5, -UP_T - 1, 1))                           # gearbox boss / shaft
    for k in range(6):
        a = math.radians(30 + 60 * k)
        x, z = MOT_PCD / 2 * math.cos(a), gz + MOT_PCD / 2 * math.sin(a)
        D(b, ycyl(M3, -UP_T - 1, 1, x, z))
        D(b, cyl((x, 0.01, z), (x, -1.7, z), 3.1, 1.4))     # countersink, flat-head M3
    for x, z in ARM_BOLTS:
        D(b, ycyl(M3, -UP_T - 1, 1, x, z))
        D(b, box(x - 2.85, x + 2.85, -2.5, 0.1, z - 2.85, z + 2.85))   # captive nut, put in before the hoop
    return b


# The box is printed in two parts split at z = SPLIT (below the FT232 ledge, above the back
# cable exit). Outer size is unchanged. 8 joints: a pillar from the floor in the bottom part,
# a tab in the top part, one M3 x 20 bolt from above, nut in a slot of the pillar.
SPLIT = 36.0
JOINTS = [(-25, -115, 0, 1), (25, -115, 0, 1),            # (x, y on the wall's inner face, inward direction)
          (-45, -UP_T, 0, -1), (45, -UP_T, 0, -1),
          (-BX + WT, -40, 1, 0), (-BX + WT, -85, 1, 0), (BX - WT, -40, -1, 0), (BX - WT, -85, -1, 0)]


def _jbox(x, y, dx, dy, d0, d1, w, z0, z1):
    """box from depth d0 to d1 off the wall (along the inward direction), width w along the wall"""
    if dx == 0:
        ya, yb = sorted((y + dy * d0, y + dy * d1))
        return box(x - w / 2, x + w / 2, ya, yb, z0, z1)
    xa, xb = sorted((x + dx * d0, x + dx * d1))
    return box(xa, xb, y - w / 2, y + w / 2, z0, z1)


def stand_split(part):
    b = stand()
    for x, y, dx, dy in JOINTS:
        U(b, _jbox(x, y, dx, dy, -0.1, 8, 12, FT - 0.1, SPLIT + 10))          # pillar + tab, cut below
        bx, by = x + dx * 4.5, y + dy * 4.5
        D(b, cyl((bx, by, 20), (bx, by, SPLIT + 11), M3))                     # M3 x 20 from above
        D(b, _jbox(x, y, dx, dy, 4.5 - 2.85, 8.2, 5.7, 29, 31.6))             # captive nut, slides in from the box side
    keep = box(-200, 200, -200, 200, -1, SPLIT) if part == 'bottom' else box(-200, 200, -200, 200, SPLIT, 300)
    return I(b, keep)


def lid():
    b = box(-BX, BX, BY0, 0, BZ, BZ + 3)
    ix0, ix1, iy0, iy1 = -BX + WT + 0.3, BX - WT - 0.3, BY0 + WT + 0.3, -UP_T - 0.3
    U(b, box(ix0, ix1, iy0, iy1, BZ - 4, BZ + 0.1))        # locating lip
    D(b, box(ix0 + 1.6, ix1 - 1.6, iy0 + 1.6, iy1 - 1.6, BZ - 5, BZ))
    for x, y in POSTS:                                      # clear the posts
        D(b, box(x - 4.4, x + 4.4, y - 4.4, y + 4.4, BZ - 5, BZ))
        D(b, cyl((x, y, BZ - 1), (x, y, BZ + 4), M3))
        D(b, cyl((x, y, BZ + 3.01), (x, y, BZ + 1.3), 3.1, 1.4))   # countersink
    D(b, box(COL[0] - 0.5, COL[1] + 0.5, COL[2] - 0.5, 1, BZ - 5, BZ + 4))   # notch for the arm column
    return b


def as5600_arm():
    # Hollow arm: 7 x 7 mm wire channel from the sensor cap, up the drop, over the hoop,
    # down the column into the box. HW-993 board (23 x 23) in a pocket at the cap's back,
    # chip toward the magnet (-y); wires soldered straight to the pads, no header.
    x0, x1, y0, y1 = COL
    b = box(x0, x1, y0, y1, 143, 246)                       # column, inside the box at the bottom
    U(b, box(-7, 7, y0, 56.5, 232, 246))                      # beam over the hoop (hoop top at z 227)
    U(b, box(-7, 7, 42.5, 56.5, H, 246))                    # drop in front of the hoop (3.3 mm from the rim)
    U(b, ycyl(17.5, 33.5, 56.5))                              # round cap over the sensor
    D(b, box(-11.75, 11.75, 33.4, 35.4, H - 11.75, H + 11.75))   # board pocket
    D(b, box(-10, 10, 35.3, 47.5, H - 10, H + 10))            # room for the soldered wires
    D(b, box(-3.5, 3.5, 46, 53, H, 242.5))              # channel in the drop
    D(b, box(-3.5, 3.5, -15.5, 53, 235.5, 242.5))         # channel in the beam
    D(b, box(-3.5, 3.5, -15.5, -8.5, 142, 242.5))           # channel in the column, opens at the bottom
    for x, z in ARM_BOLTS:
        D(b, ycyl(M3, y0 - 1, y1 + 1, x, z))
    for yc in ARM_WIN:                                      # tweezer holes over the two 90 deg corners, on the
        D(b, box(-3.5, 3.5, yc - 3.5, yc + 3.5, 242, 247))  # top face (out of the camera's view); outer size unchanged
    return b


# wires are pushed in from the sensor end and turned at each corner with tweezers through these holes
ARM_WIN = (49.5, -12.0)


def arm_plugs():
    # two flush press-fit plugs (6.7 x 6.7 x 3.4) that close the holes afterwards
    b = None
    for yc in ARM_WIN:
        p = box(-3.35, 3.35, yc - 3.35, yc + 3.35, 242.6, 246)
        b = p if b is None else U(b, p)
    return b


def boom1():
    b = box(-12, 12, 40, 230, 0, 8)
    D(b, box(-13, 13, 39, 70, 2, 9))                   # under the base tongue
    D(b, box(-13, 13, 200, 231, -1, 4))                # over boom 2
    for y in (50, 62, 208, 222):
        D(b, cyl((0, y, -1), (0, y, 9), M3))
    channel(b, 70, 230, 8, bolts=(208, 222))
    return b


# camera box: split at the lens axis (z = H). The barrel sits in a 20.3 mm bore made of
# two halves (box + lid), the hinge knuckle sits between two cheeks with an M3 bolt
# through the pin hole. Lid: 4 x M3 x 20 bolts + nuts through the ears.
CY1 = CAM_Y0 + 56.0                                    # back face of the camera box
CAM_EARS = [(sx * 51.5, y) for sx in (-1, 1) for y in (CAM_Y0 + 5, CY1 - 5)]


def cam_shell(z0, z1):
    b = box(-45, 45, CAM_Y0, CY1, z0, z1)
    D(b, box(-42, 42, CAM_Y0 + 13.2, CY1 - 3, H - 17.5, H + 17.5))   # room for the body (80 x 33)
    D(b, ycyl(10.15, CAM_Y0 - 1, CAM_Y0 + 14))                        # barrel bore
    for sx in (-1, 1):                                                 # cable slot, both ends
        x0 = 41 if sx > 0 else -46
        D(b, box(x0, x0 + 5, CAM_Y0 + 18, CAM_Y0 + 44, H - 8, H + 8))
    for x, y in CAM_EARS:
        sx = 1 if x > 0 else -1
        ez = (H - 8, H) if z1 <= H + 0.1 else (H, H + 8)
        U(b, box(min(sx * 45, sx * 56), max(sx * 45, sx * 56), y - 4, y + 4, ez[0], ez[1]))
        if z1 <= H + 0.1:                                              # 45 deg steps under the ear
            U(b, box(min(sx * 45, sx * 48), max(sx * 45, sx * 48), y - 4, y + 4, H - 11, H))
            U(b, box(min(sx * 45, sx * 46.5), max(sx * 45, sx * 46.5), y - 4, y + 4, H - 14, H))
        D(b, cyl((x, y, H - 20), (x, y, H + 20), 1.7))
    return b


def boom2():
    b = box(-12, 12, 200, CAM_Y0 + 1, 0, 8)
    D(b, box(-13, 13, 199, 230, 4, 9))
    for y in (208, 222):
        D(b, cyl((0, y, -1), (0, y, 9), M3))
    U(b, cam_shell(0, H))                                              # tower + lower half of the box
    D(b, box(-42, 42, CAM_Y0 + 3, CY1 - 3, -1, H - 20.5))              # hollow tower under the floor
    U(b, box(-1.5, 1.5, CAM_Y0 + 3, CY1 - 3, 26, H - 20.5))            # rib under the floor (cable passes below)
    channel(b, 230, CAM_Y0 + 0.1, 8)
    D(b, box(-9.5, 9.5, CAM_Y0 - 1, CAM_Y0 + 4, 8, 20))                # cable into the tower (plug passes)
    for sx in (-1, 1):                                                 # cable down through the floor, behind the body
        D(b, box(min(sx * 15, sx * 35), max(sx * 15, sx * 35), CY1 - 16, CY1 - 4, H - 22, H - 17))
    for sx in (-1, 1):                                                 # knuckle cheeks, 15.2 mm apart
        U(b, box(min(sx * 7.6, sx * 11.1), max(sx * 7.6, sx * 11.1), CAM_Y0 + 32, CY1 - 3.2, H - 11, H + 11))
        U(b, box(min(sx * 7.6, sx * 11.1), max(sx * 7.6, sx * 11.1), CAM_Y0 + 32, CY1 - 2.9, H - 17.6, H - 0.1))  # tie to floor and back wall
    D(b, cyl((-12, CAM_Y0 + 41.1, H), (12, CAM_Y0 + 41.1, H), 1.9))   # pin hole (pin 3.6 or M3 bolt)
    return b


def cam_lid():
    return cam_shell(H, H + 20.5)


PARTS = [('Hoop', hoop), ('Hub', hub), ('Stand_Bottom', lambda: stand_split('bottom')), ('Stand_Top', lambda: stand_split('top')), ('Lid', lid), ('AS5600_Arm', as5600_arm),
         ('Boom1', boom1), ('Boom2_Camera', boom2), ('Camera_Lid', cam_lid), ('Arm_Plugs', arm_plugs),
         ('Cover_Base', lambda: channel_cover(0.5, 70, FT)), ('Cover_Boom1', lambda: channel_cover(70.2, 230, 8)),
         ('Cover_Boom2', lambda: channel_cover(230.2, CAM_Y0 - 0.5, 8))]


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
        root = design.rootComponent
        out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'stl')
        os.makedirs(out, exist_ok=True)
        log = []
        for name, fn in PARTS:
            occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
            comp = occ.component
            comp.name = name
            body = comp.bRepBodies.add(fn())
            body.name = name
            bb = body.boundingBox
            dims = [(bb.maxPoint.x - bb.minPoint.x) * 10, (bb.maxPoint.y - bb.minPoint.y) * 10,
                    (bb.maxPoint.z - bb.minPoint.z) * 10]
            vol = body.volume  # cm^3
            log.append('%-14s %6.1f x %6.1f x %6.1f mm  %6.1f cm3' % (name, dims[0], dims[1], dims[2], vol))
            opt = design.exportManager.createSTLExportOptions(body, os.path.join(out, name + '.stl'))
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            design.exportManager.execute(opt)
        with open(os.path.join(out, 'parts.txt'), 'w') as f:
            f.write('\n'.join(log))
        app.activeViewport.fit()
        ui.messageBox('Ball and Hoop parts built.\n\n' + '\n'.join(log) + '\n\nSTL files: ' + out)
    except Exception:
        if ui:
            ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))
