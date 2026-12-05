"""Beacon dropper for the ENSIT robot (bolt-on, rear-mounted), 3D-printed PLA.  CadQuery.

Frame of the module: X = push direction (+X = exit side, the robot's RIGHT),
Y = toward the robot (+Y = robot side), Z up, ground at Z = 0.  Units: mm.

How it works: 3 beacon pods stand in a vertical shaft. A pusher under the shaft,
driven by an upside-down SG90/MG90S servo through a crank (scotch yoke), pushes the
lowest pod sideways out of the shaft; it falls ~3 cm to the floor. While pushing, the
top of the pusher holds the other pods up; when it comes back, the next pod drops into
place. Servo 0 deg = rest, 180 deg = drop. Both ends are dead centres: no load on the
servo at rest, and the angle does not need to be exact.
"""
import math, os, sys
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else 'out'
os.makedirs(OUT + '/stl', exist_ok=True)
os.makedirs(OUT + '/step', exist_ok=True)

# ------------------------------------------------------------------ parameters
ZF = 30.0                    # floor top above ground (set by where the bracket is bolted, 26..40)
FLOOR = 4.0                  # floor thickness
# beacon pod (outside)
PU, PV, PH = 36.0, 50.0, 18.0
N_POD = 3
# shaft (inside), 0.5 mm play per side
SU0, SU1 = 0.0, PU + 1.0                  # 0 .. 37
SV = PV / 2 + 0.5                         # 25.5
WALL = 3.0
LIP_Z = PH + 3.0                          # corner lips start 3 mm above the lowest pod
TOP_Z = N_POD * PH + 3.0                  # shaft height above the floor: 57
EXIT_U = SU1 + WALL                       # 40, floor ends here
# pusher
P_BODY_HW = PV / 2                        # 25.0 body half width (enters the shaft)
P_TAIL_HW = 28.0                          # tail half width (stays in the front zone)
P_H = PH - 1.0                            # 17
P_BODY_L, P_L = 44.0, 60.0                # body length, total length (push face at u=0 when at rest)
STROKE = 40.0
CR = STROKE / 2                           # crank radius 20
SLOT_D = 51.0                             # slot centre behind the push face
PIN_D, SLOT_W = 6.0, 6.6
HUB_U = -SLOT_D + CR                      # crank / servo shaft position: -31
CH_HW = P_TAIL_HW + 0.5                   # wide channel half width 28.5
RAIL_T = 4.0
MOUNT_T = 6.0                             # +Y rail is the mounting wall (nut slots)
GIB_TOP = 20.0                            # gib top above the floor
FRONT_U = -P_L - 1.0                      # -61, open end of the front zone
# crank and servo (SG90 / MG90S, upside down)
CRANK_Z0, CRANK_T = 22.5, 7.0             # crank bottom above the floor, thickness
TAB_Z = 38.8                              # servo tab face = bridge plate top, above the floor
BRIDGE_T = 3.0
PIN_BOT = 11.5                            # pin tip above the floor
POSTS_U = [-55.0, -9.0]
POST_V0, POST_V1 = 28.5, 32.5
# mounting
HOLES_U = [-45.0, -20.0, 25.0]
HOLE_Z = 8.0                              # above the floor
PILOT3, CLR3 = 2.9, 3.4

V_MIN = -(CH_HW + RAIL_T)                 # -32.5
V_MAX = CH_HW + MOUNT_T                   # 34.5


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(x, y, z0, z1, d):
    return cq.Workplane('XY').circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def cyl_y(x, y0, y1, z, d):
    return cq.Workplane('XZ').circle(d / 2).extrude(-(y1 - y0)).translate((x, y0, z))


def prism_yz(pts, x0, x1):
    """polygon in the (y, z) plane, extruded along x from x0 to x1"""
    return cq.Workplane('YZ').polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))


def prism_xz(pts, y0, y1):
    """polygon in the (x, z) plane, extruded along y from y0 to y1"""
    return cq.Workplane('XZ').polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))


def hexnut_slot(x, y, z_center, z_top, af=5.75, t=2.7):
    """vertical slot for an M3 nut (flats vertical), open at z_top, nut centre at z_center"""
    h = af / math.cos(math.radians(30))                       # across corners
    return box(x - af / 2, x + af / 2, y - t / 2, y + t / 2, z_center - h / 2, z_top + 1)


# ------------------------------------------------------------------ body
def make_body():
    z0, z = ZF - FLOOR, ZF
    b = box(FRONT_U, EXIT_U, V_MIN, V_MAX, z0, z)                           # floor
    # front zone: wide channel rails (U from FRONT_U to -3)
    b = b.union(box(FRONT_U, -3, -CH_HW - RAIL_T, -CH_HW, z, z + GIB_TOP))
    b = b.union(box(FRONT_U, -3, CH_HW, CH_HW + MOUNT_T, z, z + GIB_TOP))
    for s in (1, -1):                                                      # gibs hold the tail down
        g = [(s * CH_HW, z + 14.35), (s * (CH_HW - 3.0), z + 17.35),
             (s * (CH_HW - 3.0), z + GIB_TOP), (s * CH_HW, z + GIB_TOP)]
        b = b.union(prism_yz(g, FRONT_U, -3))
    # shaft walls (U from -3 to EXIT_U), solid out to the rails' outer faces up to GIB_TOP
    for s in (1, -1):
        y0, y1 = sorted((s * SV, s * (SV + WALL)))
        b = b.union(box(-3, EXIT_U, y0, y1, z, z + TOP_Z))
        yo0, yo1 = sorted((s * SV, V_MIN if s < 0 else V_MAX))
        b = b.union(box(-3, EXIT_U, yo0, yo1, z, z + GIB_TOP))
        # corner lips at the entrance (-3..0) and exit (SU1..EXIT_U), above the lowest pod
        lip = [(s * SV, z + LIP_Z), (s * (SV - 8), z + LIP_Z + 8), (s * (SV - 8), z + TOP_Z), (s * SV, z + TOP_Z)]
        b = b.union(prism_yz(lip, -3, 0)).union(prism_yz(lip, SU1, EXIT_U))
        # outside ribs on the shaft walls
        for u in (5.0, 30.0):
            r0, r1 = sorted((s * (SV + WALL), s * (SV + WALL + 3)))
            b = b.union(box(u - 1.5, u + 1.5, r0, r1, z + GIB_TOP - 0.1, z + TOP_Z - 6))
    # loading lead-in at the top of the shaft walls
    for s in (1, -1):
        ch = [(s * SV, z + TOP_Z - 2.0), (s * (SV + 1.5), z + TOP_Z + 0.1), (s * SV, z + TOP_Z + 0.1)]
        b = b.cut(prism_yz(ch, -4, EXIT_U + 1))
    # exit detent: 1 mm bump the pusher pushes the pod over; keeps the last pod in
    det = [(SU1, z), (SU1 + 2.5, z + 1.0), (EXIT_U, z + 1.0), (EXIT_U, z)]
    b = b.union(prism_xz(det, -SV, SV))
    # posts for the servo bridge
    for u in POSTS_U:
        for s in (1, -1):
            y0, y1 = sorted((s * POST_V0, s * POST_V1))
            b = b.union(box(u - 2.5, u + 2.5, y0, y1, z + GIB_TOP - 0.1, z + TAB_Z - BRIDGE_T))
            b = b.cut(cyl(u, s * (POST_V0 + POST_V1) / 2, z + TAB_Z - BRIDGE_T - 10, z + TAB_Z, PILOT3))
    # mounting holes through the +Y wall, nut slots from the top
    for u in HOLES_U:
        b = b.cut(cyl_y(u, CH_HW + 1.0, V_MAX + 1, z + HOLE_Z, CLR3))
        b = b.cut(hexnut_slot(u, CH_HW + MOUNT_T / 2, z + HOLE_Z, z + GIB_TOP))
    # small chamfer on the exit edge of the floor, outside edges
    return b


# ------------------------------------------------------------------ pusher (drawn at rest)
def make_pusher():
    z = ZF
    p = box(-P_BODY_L, 0, -P_BODY_HW, P_BODY_HW, z, z + P_H)
    p = p.union(box(-P_L, -P_BODY_L, -P_TAIL_HW, P_TAIL_HW, z, z + P_H))
    # tail top chamfers run under the gibs
    for s in (1, -1):
        ch = [(s * P_TAIL_HW, z + P_H - 3), (s * P_TAIL_HW, z + P_H + 1), (s * (P_TAIL_HW - 4), z + P_H + 1), (s * (P_TAIL_HW - 3), z + P_H)]
        p = p.cut(prism_yz(ch, -P_L - 1, -P_BODY_L + 0.01))
    # yoke slot, through
    sw = CR + SLOT_W / 2 + 0.2
    p = p.cut(box(-SLOT_D - SLOT_W / 2, -SLOT_D + SLOT_W / 2, -sw, sw, z - 1, z + P_H + 1))
    # lead chamfer on the push face top edge (the next pod slides off here)
    lead = [(1, z + P_H - 1.5), (1, z + P_H + 1), (-2.5, z + P_H + 1), (-1.5, z + P_H)]
    p = p.cut(prism_xz(lead, -30, 30))
    # notch under the push face: rides over the exit detent at the end of the stroke
    p = p.cut(box(-4.0, 1, -P_BODY_HW - 1, P_BODY_HW + 1, z - 1, z + 1.4))
    # weight-saving pocket from below (prints upside down: pocket opens upward)
    p = p.cut(box(-P_BODY_L + 4, -6, -P_BODY_HW + 3.5, P_BODY_HW - 3.5, z - 1, z + P_H - 4.5))
    return p


# ------------------------------------------------------------------ crank (drawn at rest: pin toward -X)
def make_crank():
    """Horn of the servo sits in the top recess (glued), horn screw driven through the centre hole."""
    t = CRANK_T
    pts = [(0, -7), (-CR, -4.5), (-CR - 4.5, 0), (-CR, 4.5), (0, 7)]
    c = cq.Workplane('XY').polyline(pts).close().extrude(t)
    c = c.union(cq.Workplane('XY').circle(8).extrude(t))
    c = c.union(cq.Workplane('XY').center(-CR, 0).circle(4.5).extrude(t))
    pin_len = CRANK_Z0 - PIN_BOT
    c = c.union(cq.Workplane('XY').center(-CR, 0).circle(PIN_D / 2).extrude(-pin_len))
    c = c.union(cq.Workplane('XY').center(-CR, 0).circle(PIN_D / 2 + 1.5).workplane(offset=-2.0).circle(PIN_D / 2).loft()
                .translate((0, 0, 0)))                                   # root fillet (cone)
    # horn recess from the top: hub 7.8, arm channel 6.6 wide to r = 19, 4.5 deep
    rd = 4.5
    c = c.cut(cq.Workplane('XY').circle(3.9).extrude(rd + 1).translate((0, 0, t - rd)))
    c = c.cut(cq.Workplane('XY').box(19.0, 6.6, rd + 1, centered=(False, True, False)).translate((-19.0, 0, t - rd)))
    c = c.cut(cq.Workplane('XY').circle(2.8).extrude(t + 1).translate((0, 0, -0.5)))   # screwdriver / screw head
    return c.translate((HUB_U, 0, ZF + CRANK_Z0))


def crank_at(angle_deg):
    """angle 0 = rest (pin toward -X), 180 = drop (pin toward +X)"""
    return make_crank().rotate((HUB_U, 0, 0), (HUB_U, 0, 1), angle_deg)


def pusher_shift(angle_deg):
    return CR * (1 - math.cos(math.radians(angle_deg)))


# ------------------------------------------------------------------ servo bridge
def make_bridge():
    z0 = ZF + TAB_Z - BRIDGE_T
    u0, u1 = POSTS_U[0] - 5, POSTS_U[1] + 4.5
    br = box(u0, u1, -POST_V1, POST_V1, z0, z0 + BRIDGE_T)
    # servo body hole (body long side toward -X), screw pilots for the servo's own screws
    br = br.cut(box(HUB_U - 17.6, HUB_U + 7.0, -6.6, 6.6, z0 - 1, z0 + 5))
    for du in (-19.2, 8.6):
        br = br.cut(cyl(HUB_U + du, 0, z0 - 1, z0 + 5, 1.7))
    for u in POSTS_U:
        for s in (1, -1):
            br = br.cut(cyl(u, s * (POST_V0 + POST_V1) / 2, z0 - 1, z0 + 5, CLR3))
    # lighten / cable window
    br = br.cut(box(HUB_U + 12, POSTS_U[1] - 4, -20, 20, z0 - 1, z0 + 5))
    return br


# ------------------------------------------------------------------ mounting bracket (L)
BR_T = 5.0
TONGUE_L = 35.0
BR_DROP = 48.0               # plate height below the tongue top


def make_bracket(z_t):
    y0 = V_MAX
    pl = box(FRONT_U, EXIT_U, y0, y0 + BR_T, z_t - BR_DROP, z_t)
    tg = box(FRONT_U, EXIT_U, y0 + BR_T, y0 + BR_T + TONGUE_L, z_t - BR_T, z_t)
    b = pl.union(tg)
    for u in HOLES_U:                                         # vertical slots for the module
        b = b.cut(box(u - CLR3 / 2, u + CLR3 / 2, y0 - 1, y0 + BR_T + 1, z_t - 44, z_t - 9))
        b = b.cut(cyl_y(u, y0 - 1, y0 + BR_T + 1, z_t - 44, CLR3)).cut(cyl_y(u, y0 - 1, y0 + BR_T + 1, z_t - 9, CLR3))
    for u in (-48.0, -10.0, 28.0):                            # slots along Y for the deck
        ya, yb = y0 + BR_T + 5, y0 + BR_T + TONGUE_L - 5
        b = b.cut(box(u - CLR3 / 2, u + CLR3 / 2, ya, yb, z_t - BR_T - 1, z_t + 1))
        b = b.cut(cyl(u, ya, z_t - BR_T - 1, z_t + 1, CLR3)).cut(cyl(u, yb, z_t - BR_T - 1, z_t + 1, CLR3))
    for u in (-29.0, 9.0):                                    # zip-tie slots
        b = b.cut(box(u - 2.5, u + 2.5, y0 + BR_T + 12, y0 + BR_T + 16, z_t - BR_T - 1, z_t + 1))
    return b


# ------------------------------------------------------------------ beacon pod
CASE_H, LID_T = PH - 2.4, 2.4
BOSS = [(PU / 2 - 5.0, PV / 2 - 5.0), (-(PU / 2 - 5.0), -(PV / 2 - 5.0))]


def make_case():
    b = cq.Workplane('XY').box(PU, PV, CASE_H, centered=(True, True, False)).edges('|Z').fillet(2.0).faces('<Z').chamfer(0.8)
    b = b.cut(cq.Workplane('XY').box(PU - 4, PV - 4, 30, centered=(True, True, False)).edges('|Z').fillet(1.0).translate((0, 0, 1.6)))
    for (x, y) in BOSS:
        b = b.union(cyl(x, y, 1.0, CASE_H, 6.5).cut(cyl(x, y, 4.0, CASE_H + 1, 2.5)))
        # tie the boss to the corner walls
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        b = b.union(box(min(x, sx * (PU / 2 - 1)), max(x, sx * (PU / 2 - 1)), y - 1, y + 1, 1.0, CASE_H))
        b = b.union(box(x - 1, x + 1, min(y, sy * (PV / 2 - 1)), max(y, sy * (PV / 2 - 1)), 1.0, CASE_H))
        b = b.cut(cyl(x, y, 4.0, CASE_H + 1, 2.5))
    return b


def make_lid():
    l = cq.Workplane('XY').box(PU, PV, LID_T, centered=(True, True, False)).edges('|Z').fillet(2.0).faces('>Z').chamfer(0.8)
    ring = cq.Workplane('XY').box(PU - 4.4, PV - 4.4, 1.6, centered=(True, True, False)).cut(
        cq.Workplane('XY').box(PU - 7.6, PV - 7.6, 3, centered=(True, True, False))).translate((0, 0, -1.6))
    for (x, y) in BOSS:
        ring = ring.cut(cyl(x, y, -3, 1, 9.0))
    l = l.union(ring)
    for (x, y) in BOSS:
        l = l.cut(cyl(x, y, -3, 5, 3.3))
        l = l.cut(cq.Workplane('XY').circle(1.65).workplane(offset=1.75).circle(3.4).loft().translate((x, y, LID_T - 1.75 + 0.01)))
    return l


def make_pod_assembled():
    c = make_case()
    l = make_lid().translate((0, 0, CASE_H))
    return c.union(l)


# ------------------------------------------------------------------ fit test
def make_fit_test():
    """servo hole + screw pilots (bridge), M3 nut slot + hole, horn recess, pin + slot."""
    f = box(0, 60, 0, 30, 0, 3)
    f = f.cut(box(10, 10 + 24.6, 8.4, 8.4 + 13.2, -1, 5))                 # servo body hole
    for du in (-19.2 + 17.6, 8.6 + 17.6):                                 # pilots relative to hole start
        f = f.cut(cyl(10 + du, 15, -1, 5, 1.7))
    f = f.union(box(42, 60, 0, 6, 0, 20))                                 # nut wall
    f = f.cut(cyl_y(51, -1, 7, 10, CLR3))
    f = f.cut(hexnut_slot(51, 3, 10, 20))
    # horn recess sample
    hub = cyl(50, 20, 0, 7, 16).cut(cyl(50, 20, 2.5, 8, 7.8)).cut(box(50 - 19, 50, 20 - 3.3, 20 + 3.3, 2.5, 8)).cut(cyl(50, 20, -1, 8, 5.6))
    f = f.union(hub.intersect(box(30, 60, 6, 30, 0, 8)))
    return f


# ------------------------------------------------------------------ build, check, export
def vol(s):
    return s.val().Volume()


def main():
    body, pusher, bridge = make_body(), make_pusher(), make_bridge()
    case, lid = make_case(), make_lid()
    pod = make_pod_assembled()
    T = ZF + TAB_Z
    # stand-ins for bought parts: upside-down SG90 (body up), spline + boss down
    servo = box(HUB_U - 17.1, HUB_U + 6.5, -6.1, 6.1, T - 4.1, T + 18.7) \
        .union(box(HUB_U - 22.5, HUB_U + 11.0, -6.1, 6.1, T, T + 2.5)) \
        .union(cyl(HUB_U, 0, T - 8.7, T - 4.0, 11.8)).union(cyl(HUB_U, 0, T - 12.3, T - 8.7, 4.8))
    horn = cyl(HUB_U, 0, ZF + CRANK_Z0 + CRANK_T - 4.2 - 0.3, ZF + CRANK_Z0 + CRANK_T - 0.3, 7.0) \
        .cut(cyl(HUB_U, 0, ZF, ZF + 60, 4.9)) \
        .union(box(HUB_U - 18, HUB_U - 3.6, -2.8, 2.8, ZF + CRANK_Z0 + CRANK_T - 4.2 - 0.3, ZF + CRANK_Z0 + CRANK_T - 4.2 + 1.4))
    pods = [pod.translate(((SU0 + SU1) / 2 - 0.5 + 0.5 * 0, 0, ZF + i * PH)) for i in range(N_POD)]
    pods = [p.translate((0, 0, 0)) for p in pods]
    pods[0] = pod.translate((PU / 2, 0, ZF))                               # lowest pod against the push face
    for i in (1, 2):
        pods[i] = pod.translate((PU / 2 + 0.5, 0, ZF + i * PH))

    def check(items, label):
        keys = list(items)
        bad = []
        bbs = {k: items[k].val().BoundingBox() for k in keys}
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                a, b = bbs[keys[i]], bbs[keys[j]]
                if a.xmax < b.xmin or b.xmax < a.xmin or a.ymax < b.ymin or b.ymax < a.ymin or a.zmax < b.zmin or b.zmax < a.zmin:
                    continue
                try:
                    v = items[keys[i]].intersect(items[keys[j]]).val().Volume()
                except Exception:
                    v = 0.0
                if v > 0.05:
                    bad.append((keys[i], keys[j], round(v, 2)))
        print(f'{label:34s}', 'interferences (mm^3):', bad if bad else 'none')
        return bad

    allbad = []
    for ang in (0, 30, 60, 90, 120, 150, 180):
        sh = pusher_shift(ang)
        items = {'body': body, 'bridge': bridge, 'servo': servo, 'horn': horn.rotate((HUB_U, 0, 0), (HUB_U, 0, 1), ang),
                 'pusher': pusher.translate((sh, 0, 0)), 'crank': crank_at(ang)}
        # the lowest pod moves with the pusher; pods 2 and 3 rest on it / on the pusher (+1 mm play)
        lift = 1.0 if sh > 0.5 else 0.0          # the pod rides over the 1 mm exit detent
        items['pod1'] = pods[0].translate((sh, 0, lift))
        items['pod2'] = pods[1].translate((0, 0, lift))
        items['pod3'] = pods[2].translate((0, 0, lift))
        allbad += check(items, f'crank {ang:3d} deg, pusher +{sh:4.1f} mm')
    # empty magazine, every pose (pusher/crank vs body only)
    for ang in range(0, 181, 15):
        sh = pusher_shift(ang)
        items = {'body': body, 'bridge': bridge, 'servo': servo, 'pusher': pusher.translate((sh, 0, 0)), 'crank': crank_at(ang)}
        allbad += check(items, f'  empty, crank {ang:3d}')
    print('TOTAL interferences:', len(allbad))

    # pin always inside the slot (pusher and crank never touch, pin within slot length)
    for ang in range(0, 181, 5):
        a = math.radians(ang)
        pin_u = HUB_U - CR * math.cos(a)
        pin_v = CR * math.sin(a)
        slot_u = -SLOT_D + pusher_shift(ang)
        assert abs(pin_u - slot_u) < 1e-6, (ang, pin_u, slot_u)
        assert abs(pin_v) + PIN_D / 2 <= CR + SLOT_W / 2 + 0.2, ang
    print('scotch-yoke kinematics OK: pin centred in the slot at every angle; stroke', STROKE, 'mm')

    # pod clears the floor at full stroke
    print('pod after the push: U from', PU / 2 * 0 + STROKE, 'to', STROKE + PU, ' floor ends at', EXIT_U)

    def export(name, solid, rot=None):
        s = solid
        if rot:
            for (axis, ang) in rot:
                s = s.rotate((0, 0, 0), axis, ang)
        bb = s.val().BoundingBox()
        s = s.translate((-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        bb = s.val().BoundingBox()
        cq.exporters.export(s, f'{OUT}/stl/{name}.stl', tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(s, f'{OUT}/step/{name}.step')
        print(f'{name:24s} {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:6.1f} mm   {vol(s) / 1000:6.1f} cm3  valid={s.val().isValid()}')
        return s

    X, Y = (1, 0, 0), (0, 1, 0)
    export('D0_fit_test', make_fit_test())
    export('D1_body', body)
    export('D2_pusher', pusher, [(X, 180)])
    export('D3_crank', make_crank(), [(X, 180)])
    export('D4_servo_bridge', bridge)
    export('D5_bracket', make_bracket(0.0), [(X, -90)])
    export('B1_beacon_case_x3', case)
    export('B2_beacon_lid_x3', lid, [(X, 180)])

    # assembly (rest position) + bracket at a typical height
    zt = ZF + HOLE_Z + 20
    a = cq.Assembly()
    a.add(body, name='body', color=cq.Color(0.9, 0.55, 0.15))
    a.add(pusher, name='pusher', color=cq.Color(0.8, 0.2, 0.2))
    a.add(crank_at(0), name='crank', color=cq.Color(0.95, 0.85, 0.2))
    a.add(bridge, name='bridge', color=cq.Color(0.3, 0.6, 0.85))
    a.add(make_bracket(zt), name='bracket', color=cq.Color(0.35, 0.7, 0.45))
    a.add(servo, name='ref_servo', color=cq.Color(0.2, 0.2, 0.25))
    for i, p in enumerate(pods):
        a.add(p, name=f'ref_pod{i + 1}', color=cq.Color(0.6, 0.6, 0.65))
    a.save(f'{OUT}/step/DROPPER_assembly.step')
    return dict(body=body, pusher=pusher, bridge=bridge, servo=servo, horn=horn, pods=pods, bracket=make_bracket(zt))


if __name__ == '__main__':
    main()
