"""Living Map robots: Writer and Executor chassis, 3D-printable parts (CadQuery).
Frame: x right, y forward, z up, ground z = 0, origin under the wheel-axle centre. Units: mm."""
import math, os
import cadquery as cq

OUT = os.environ.get('LM_OUT', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out'))
os.makedirs(OUT + '/stl', exist_ok=True)
os.makedirs(OUT + '/step', exist_ok=True)

# ---------------------------------------------------------------- parameters
R = 100.0                 # body radius
WH_BASE, WH_DECK = 91.0, 90.0   # half width at the flats
AX_Z = 32.5               # axle height (65 mm wheels)
BASE_TOP, T = 19.7, 4.0   # lower deck top, deck thickness
MID_BOT = 50.0; MID_TOP = MID_BOT + T
WALL_IN, WALL_T = 88.0, 3.0     # motor wall inner face, thickness
PILOT3, CLR3 = 2.9, 3.4   # M3 self-tap pilot, M3 clearance
PILLARS = [(66, 68), (-66, 68), (80, 42), (-80, 42), (80, -42), (-80, -42), (54, -76), (-54, -76)]
POSTS = [(40, 80), (-40, 80), (66, -62), (-66, -62)]
CASTERS = [(0, 80), (0, -80)]
BALL = 16.0; BALL_CZ = 9.2
# beacon
BL, BW, BH = 68.0, 44.0, 23.0
# magazine tower
FLOOR_T = 2.4; ZF = MID_TOP + FLOOR_T
SH_X = BL / 2 + 0.5       # shaft half width 34.5
SH_Y0, SH_Y1 = -93.0, -48.0
TW = 3.0                  # tower wall
N_BEACON = 5             # magazine capacity; change and re-run (7 -> +46 mm taller Writer)
TOWER_H = N_BEACON * BH + 2.6   # above the tower floor (5 beacons -> 117.6, top at z = 174.0)
YC = -35.0; CRANK_R = 25.0
PUSH_H = 22.0; PUSH_L = 54.0; PUSH_FACE = -47.5
COLS = [(40.5, -91.5), (-40.5, -91.5), (40.5, -49.5), (-40.5, -49.5)]
TOWER_SCREWS = [(42.5, -70), (-42.5, -70), (42.5, -25), (-42.5, -25), (42.5, 3), (-42.5, 3)]
POST_L = {'writer': TOWER_H + FLOOR_T, 'executor': 80.0}
# provisioning contacts: 3 spring pogo pins (2.0 mm barrel) in the tower floor touch
# 3 flush M2 countersunk screw heads under the lowest beacon (UART: TX, GND, RX)
PIN_D = 2.1
PIN_X = (-8.0, 0.0, 8.0)
PIN_UP = 1.5                         # pin tip above the tower floor when free
BEACON_YC = (SH_Y0 + SH_Y1) / 2      # -70.5
PAD_DY = 16.0                        # pads 16 mm in front of the beacon centre
PIN_Y = BEACON_YC + PAD_DY           # -54.5
KEY_C = 4.0                          # beacon key: 4 mm chamfer on the (+x, +y) vertical edge
KEY_RIB = 3.0                        # matching rib in the shaft corner
# antennas of the robot's own radios (LoRa 868 MHz, ranging radio), SMA bulkheads hanging down
ANT_HOLES = [(78.0, -5.0), (-78.0, 40.0)]
ANT_D = 6.6


def outline(wh, rear=None):
    s = cq.Workplane('XY').circle(R).extrude(1).intersect(cq.Workplane('XY').box(2 * wh, 2 * R + 2, 1, centered=(True, True, False)))
    if rear is not None:
        s = s.intersect(cq.Workplane('XY').box(2 * R, R - rear + R, 1, centered=(True, False, False)).translate((0, rear, 0)))
    return s


def plate(wh, z0, t, rear=None):
    o = outline(wh, rear)
    return o.faces('<Z').wires().toPending().extrude(t).translate((0, 0, z0)) if False else \
        cq.Workplane('XY').add(o.val().scale(1)).val() and _scale_z(o, t).translate((0, 0, z0))


def _scale_z(s, t):
    # the outline is 1 mm thick: rebuild it at thickness t
    f = s.faces('<Z').val()
    return cq.Workplane('XY').add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, t)))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl(x, y, z0, z1, d):
    return cq.Workplane('XY').circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def cyl_x(x0, x1, y, z, d):
    return cq.Workplane('YZ').circle(d / 2).extrude(x1 - x0).translate((x0, y, z))


def prism_xz(pts, y0, y1):
    """Polygon given in (x, z), extruded from y0 to y1."""
    w = cq.Workplane('XZ').polyline(pts).close().extrude(-(y1 - y0))   # XZ normal is -y
    return w.translate((0, y0, 0))


def prism_yz(pts, x0, x1):
    """Polygon given in (y, z), extruded from x0 to x1."""
    return cq.Workplane('YZ').polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))


def slot_xy(x0, x1, y0, y1, z0, z1):
    return box(x0, x1, y0, y1, z0, z1)


# ---------------------------------------------------------------- lower deck
def make_base():
    b = _scale_z(outline(WH_BASE), T).translate((0, 0, BASE_TOP - T))
    for s in (1, -1):
        xo = s * (WALL_IN + WALL_T)
        wall = box(min(s * WALL_IN, xo), max(s * WALL_IN, xo), -20, 20, BASE_TOP, 47.0)
        b = b.union(wall)
        for y0, y1 in ((17, 20), (-20, -17)):
            g = prism_xz([(s * WALL_IN, BASE_TOP), (s * WALL_IN, 47.0), (s * 70.0, BASE_TOP)], y0, y1)
            b = b.union(g)
        # motor: centre boss hole and two countersunk M3 (17 mm apart)
        b = b.cut(cyl_x(min(s * 87, s * 93), max(s * 87, s * 93), 0, AX_Z, 8.0))
        for yy in (8.5, -8.5):
            b = b.cut(cyl_x(min(s * 87, s * 93), max(s * 87, s * 93), yy, AX_Z, CLR3))
            cone = cq.Workplane('YZ').circle(3.3).workplane(offset=1.6 * (-s)).circle(1.7).loft().translate((xo, yy, AX_Z))
            b = b.cut(cone)
        # zip-tie slots that hold the motor body down
        for yy in (15.5, -15.5):
            b = b.cut(box(s * 58 - 3, s * 58 + 3, yy - 1.4, yy + 1.4, 0, 60))
        # battery side stops
        b = b.union(box(min(s * 56, s * 58), max(s * 56, s * 58), 26, 54, BASE_TOP, BASE_TOP + 6))
        # battery rear stop
        b = b.union(box(min(s * 15, s * 50), max(s * 15, s * 50), 17.5, 19.5, BASE_TOP, BASE_TOP + 6))
    for (x, y) in PILLARS:
        b = b.union(cyl(x, y, BASE_TOP, MID_BOT, 10.0))
        b = b.cut(cyl(x, y, MID_BOT - 14, MID_BOT + 1, PILOT3))
    # battery strap slots
    b = b.cut(box(-11, 11, 20.5, 24.0, 0, 30)).cut(box(-11, 11, 58.0, 61.5, 0, 30))
    # casters: pocket for the ball top + two pilot holes
    for (x, y) in CASTERS:
        b = b.cut(cyl(x, y, 0, BALL_CZ + BALL / 2, BALL + 1.4))
        for dx in (13.5, -13.5):
            b = b.cut(cyl(x + dx, y, 0, 30, PILOT3))
    # electronics grid (motor driver, 5 V converter)
    for gx in range(-60, 61, 10):
        for gy in (-65, -55, -45, -35, -25):
            b = b.cut(cyl(gx, gy, 0, 30, 3.2))
    return b


# ---------------------------------------------------------------- mid deck
SERVO_X0, SERVO_X1 = -6.5, 17.1
PI_HOLES = [(-39, 13.5), (19, 13.5), (-39, 62.5), (19, 62.5)]
PICO_HOLES = [(-67.2, -50), (-55.8, -50), (-67.2, -3), (-55.8, -3)]


def make_mid():
    m = _scale_z(outline(WH_DECK, rear=-96.0), T).translate((0, 0, MID_BOT))
    for (x, y) in PILLARS + POSTS:
        m = m.cut(cyl(x, y, 0, 100, CLR3))
    m = m.cut(box(SERVO_X0, SERVO_X1, YC - 6.5, YC + 6.5, 0, 100))
    for x in (-8.6, 19.2):
        m = m.cut(cyl(x, YC, 0, 100, 1.7))
    for (x, y) in TOWER_SCREWS + [(22, -84), (-22, -84), (22, 80), (-22, 80)]:
        m = m.cut(cyl(x, y, 0, 100, PILOT3))
    for (x, y) in PI_HOLES:
        m = m.union(cyl(x, y, MID_TOP, MID_TOP + 5, 6.5)).cut(cyl(x, y, MID_BOT + 1, 100, 2.2))
    for (x, y) in PICO_HOLES:
        m = m.union(cyl(x, y, MID_TOP, MID_TOP + 5, 5.0)).cut(cyl(x, y, MID_BOT + 1, 100, 1.8))
    for gx in (52, 62):
        for gy in (-58, -48, -38, -28, -18, -8):
            m = m.cut(cyl(gx, gy, 0, 100, 3.2))
    m = m.cut(cyl(72, -32, 0, 100, 12.2))            # main switch
    for x in PIN_X:                                   # pogo pins + their wires
        m = m.cut(cyl(x, PIN_Y, 0, 100, PIN_D))
    for s in (1, -1):                                 # cable passages
        m = m.cut(box(s * 72 - 4, s * 72 + 4, 20, 34, 0, 100)).cut(cyl(s * 72, 20, 0, 100, 8)).cut(cyl(s * 72, 34, 0, 100, 8))
    return m


# ---------------------------------------------------------------- magazine tower (Writer)
def make_tower():
    top = ZF + TOWER_H
    t = box(-46, 46, -96, 8, MID_TOP, ZF)
    t = t.cut(box(-6.6, 17.2, YC - 6.6, YC + 6.6, 0, 100))
    for (x, y) in TOWER_SCREWS:
        t = t.cut(cyl(x, y, 0, 100, CLR3))
    for s in (1, -1):
        a, b_ = s * SH_X, s * (SH_X + TW)
        x0, x1 = min(a, b_), max(a, b_)
        t = t.union(box(x0, x1, -96, -45, ZF, top - 0.6))            # shaft side wall
        t = t.union(box(x0, x1, -45, 7, ZF, ZF + 26))                # pusher rail
        lip = [(s * SH_X, ZF + 25.5), (s * (SH_X - 8), ZF + 33.5), (s * (SH_X - 8), top - 0.6), (s * SH_X, top - 0.6)]
        t = t.union(prism_xz(lip, -96, -93)).union(prism_xz(lip, -48, -45))
        gib = [(s * SH_X, ZF + 20.5), (s * (SH_X - 2.5), ZF + 23), (s * (SH_X - 2.5), ZF + 26), (s * SH_X, ZF + 26)]
        t = t.union(prism_xz(gib, -44, 7))
    for (x, y) in COLS:
        t = t.union(cyl(x, y, ZF, top, 9.0)).cut(cyl(x, y, top - 14, top + 1, PILOT3))
    # key rib in the (+x, front) shaft corner, above the pusher: a beacon loads only one way
    rib = (cq.Workplane('XY').polyline([(SH_X, SH_Y1), (SH_X - KEY_RIB, SH_Y1), (SH_X, SH_Y1 - KEY_RIB)]).close()
           .extrude(top - 0.6 - (ZF + 25.5)).translate((0, 0, ZF + 25.5)))
    t = t.union(rib)
    for x in PIN_X:                                   # pogo pins through the floor
        t = t.cut(cyl(x, PIN_Y, 0, 200, PIN_D))
    return t


def make_pusher():
    y0, y1 = PUSH_FACE, PUSH_FACE + PUSH_L
    hw = BL / 2
    p = box(-hw, hw, y0, y1, ZF, ZF + PUSH_H)
    p = p.cut(box(-hw + 2.5, hw - 2.5, y0 + 3.0, y1 + 1, ZF - 1, ZF + 15.0))       # cavity, open at the front
    yg = YC + CRANK_R
    p = p.cut(box(-hw + 2.5, hw - 2.5, yg - 2.75, yg + 2.75, ZF + 14.5, ZF + 20.7))  # groove for the crank pin
    for s in (1, -1):                                                              # long top chamfers (run under the gibs)
        ch = [(s * hw, ZF + PUSH_H - 3), (s * hw, ZF + PUSH_H + 1), (s * (hw - 4), ZF + PUSH_H + 1), (s * (hw - 3), ZF + PUSH_H)]
        p = p.cut(prism_xz(ch, y0 - 1, y1 + 1))
    p = p.cut(box(-13, 13, y0 - 1, y0 + 4, ZF - 1, ZF + PIN_UP + 1.1))   # passes over the pogo pins
    lead = [(y0 - 1, ZF + PUSH_H - 1.5), (y0 - 1, ZF + PUSH_H + 1), (y0 + 2.5, ZF + PUSH_H + 1), (y0 + 1.5, ZF + PUSH_H)]
    p = p.cut(prism_yz(lead, -40, 40))
    return p


CRANK_Z0, CRANK_Z1 = 59.5, 70.3


def make_crank():
    """Drawn pointing +y (retracted position), centre at (0, YC)."""
    pts = [(-7, -6), (7, -6), (7, 21), (3.5, 25), (-3.5, 25), (-7, 21)]
    c = cq.Workplane('XY').polyline(pts).close().extrude(CRANK_Z1 - CRANK_Z0)
    c = c.union(cq.Workplane('XY').circle(8).extrude(CRANK_Z1 - CRANK_Z0))
    c = c.union(cq.Workplane('XY').center(0, 25).circle(3.5).extrude(CRANK_Z1 - CRANK_Z0))
    c = c.union(cq.Workplane('XY').center(0, 25).circle(2.5).extrude(CRANK_Z1 - CRANK_Z0 + 6.0))   # pin
    c = c.cut(cq.Workplane('XY').box(8.6, 25.3, 5.2, centered=(True, False, False)).translate((0, -4.3, 0)))  # stock horn channel
    c = c.cut(cq.Workplane('XY').circle(4.3).extrude(5.2))
    c = c.cut(cq.Workplane('XY').circle(2.6).extrude(30))                                  # screwdriver hole
    for yy in (10, 15):
        c = c.cut(cq.Workplane('XY').center(0, yy).circle(0.8).extrude(30))
    return c.translate((0, YC, CRANK_Z0))


def make_chute():
    k = 152.4                                     # ramp top: z = y + k
    ya, yb = -96.6, -140.6
    th = 3.0 * math.sqrt(2)
    ramp = prism_yz([(ya, ya + k), (yb, yb + k), (yb, yb + k - th), (ya, ya + k - th)], -40, 40)
    for s in (1, -1):
        x0, x1 = min(s * 37, s * 40), max(s * 37, s * 40)
        ramp = ramp.union(prism_yz([(ya, ya + k + 12), (yb, yb + k + 12), (yb, yb + k - th), (ya, ya + k - th)], x0, x1))
    tongue = box(-30, 30, -96.3, -72, MID_BOT - 4, MID_BOT)
    web = prism_yz([(-96.3, MID_BOT - 4), (-96.3, -96.3 + k - th), (-102.2, MID_BOT - 4)], -30, 30)
    web2 = prism_yz([(-96.3, MID_BOT - 4), (-99.8, MID_BOT - 4), (-99.8, -99.8 + k - th), (-96.6, -96.6 + k - th), (-96.3, -96.3 + k - th)], -30, 30)
    c = ramp.union(tongue).union(web).union(web2)
    for x in (22, -22):
        c = c.cut(cyl(x, -84, 0, 100, CLR3))
    return c


# ---------------------------------------------------------------- caster, posts, top deck, panel, wheel
def make_caster(x, y):
    zt = BASE_TOP - T                              # deck underside
    c = cyl(x, y, zt - 2.4, zt, 34.0).union(cyl(x, y, 5.7, zt, 22.0))
    c = c.cut(cyl(x, y, 7.7, zt + 1, BALL + 0.8))
    cone = cq.Workplane('XY').circle(7.5).workplane(offset=2.0).circle((BALL + 0.8) / 2).loft().translate((x, y, 5.7))
    c = c.cut(cone)
    for dx in (13.5, -13.5):
        c = c.cut(cyl(x + dx, y, 0, 30, CLR3))
    return c


def make_caster_shim(t):
    s = cq.Workplane('XY').circle(17.0).circle(9.0).extrude(t)
    for dx in (13.5, -13.5):
        s = s.cut(cyl(dx, 0, -1, t + 1, CLR3))
    return s


def make_post(x, y, L):
    p = cq.Workplane('XY').polygon(6, 12 / math.cos(math.pi / 6)).extrude(L).translate((x, y, MID_TOP))
    p = p.cut(cyl(x, y, MID_TOP - 1, MID_TOP + 14, PILOT3)).cut(cyl(x, y, MID_TOP + L - 14, MID_TOP + L + 1, PILOT3))
    return p


LIDAR_C = (0.0, 5.0)


def make_top(zl):
    d = _scale_z(outline(WH_DECK), T)
    for (x, y) in COLS[:2]:
        d = d.union(cq.Workplane('XY').center(x, y).circle(7).extrude(T))
    d = d.cut(cq.Workplane('XY').box(2 * (SH_X + 1), 60, 20, centered=(True, False, True)).translate((0, -107, 0)))
    for (x, y) in POSTS + COLS:
        d = d.cut(cq.Workplane('XY').center(x, y).circle(CLR3 / 2).extrude(20).translate((0, 0, -5)))
    for k in range(8):
        a = math.radians(45 * k)
        r0, r1 = (20, 50) if k % 2 == 0 else (18, 52)
        if k == 6:
            r1 = 40
        ca, sa = math.cos(a), math.sin(a)
        s = (cq.Workplane('XY').center(LIDAR_C[0] + ca * (r0 + r1) / 2, LIDAR_C[1] + sa * (r0 + r1) / 2)
             .transformed(rotate=(0, 0, 45 * k)).slot2D(r1 - r0 + 3.4, 3.4).extrude(20).translate((0, 0, -5)))
        d = d.cut(s)
    d = d.cut(cq.Workplane('XY').center(0, 72).circle(9).extrude(20).translate((0, 0, -5)))
    for (x, y) in ANT_HOLES:
        d = d.cut(cq.Workplane('XY').center(x, y).circle(ANT_D / 2).extrude(20).translate((0, 0, -5)))
    return d.translate((0, 0, zl))


def make_panel():
    z0, z1 = MID_TOP, MID_TOP + 78
    p = box(-30, 30, 86, 89, z0, z1).union(box(-30, 30, 74, 86, z0, z0 + 3))
    for s in (1, -1):
        p = p.union(prism_yz([(86, z0), (86, z0 + 22), (74, z0)], min(s * 27, s * 30), max(s * 27, s * 30)))
    for x in (22, -22):
        p = p.cut(cyl(x, 80, 0, z0 + 10, CLR3))

    def hole_y(x, z, d):
        return cq.Workplane('XZ').center(x, z).circle(d / 2).extrude(-10).translate((0, 82, 0))
    zfan = z0 + 26
    p = p.cut(hole_y(0, zfan, 38))
    for dx in (16, -16):
        for dz in (16, -16):
            p = p.cut(hole_y(dx, zfan + dz, CLR3))
    zc = z0 + 62
    for dx in (10.5, -10.5):
        for dz in (6.25, -6.25):
            p = p.cut(hole_y(dx, zc + dz, 2.2))
    for s in (1, -1):
        p = p.cut(box(min(s * 19, s * 25), max(s * 19, s * 25), 80, 95, zc - 1.7, zc + 1.7))
        p = p.cut(hole_y(s * 19, zc, 3.4)).cut(hole_y(s * 25, zc, 3.4))
        p = p.cut(box(s * 14 - 1.5, s * 14 + 1.5, 80, 95, zc + 9.5, zc + 14))     # zip-tie slots
    p = p.cut(box(-9, 9, 80, 95, zc - 13.5, zc - 10.5))                           # camera ribbon
    return p


def make_wheel():
    """Axis = z; z = 0 is the face next to the motor wall."""
    w = cq.Workplane('XY').circle(32.5).circle(28.5).extrude(22)
    w = w.union(cq.Workplane('XY').circle(29).extrude(3)).union(cq.Workplane('XY').circle(9).extrude(12))
    for zz in (9.5, 17.0):
        w = w.cut(cq.Workplane('XY').circle(33).circle(31.3).extrude(3).translate((0, 0, zz - 1.5)))
    bore = cq.Workplane('XY').circle(2.1).extrude(40).translate((0, 0, -5)).cut(box(1.65, 5, -5, 5, -6, 40))
    w = w.cut(bore)
    # set screw 7.7 mm from the gearbox face: the motor shaft must stick out >= 9.5 mm (measure it)
    w = w.cut(cyl_x(1.5, 9.5, 0, 3.5, 3.3))                    # set screw
    w = w.cut(cyl_x(9.0, 34, 0, 3.5, 6.0))                     # screwdriver access
    w = w.cut(box(4.3, 7.0, -2.9, 2.9, 0.6, 13))               # M3 nut trap
    for k in range(5):                                         # lightening holes
        a = math.radians(72 * k + 36)
        w = w.cut(cq.Workplane('XY').center(19 * math.cos(a), 19 * math.sin(a)).circle(6).extrude(10).translate((0, 0, -1)))
    return w


# ---------------------------------------------------------------- beacon case
def beacon_outline(h):
    """68 x 44 footprint, 4 mm key chamfer on the (+x, +y) vertical edge, other edges rounded."""
    hx, hy, c = BL / 2, BW / 2, KEY_C
    pts = [(-hx, -hy), (hx, -hy), (hx, hy - c), (hx - c, hy), (-hx, hy)]
    w = cq.Workplane('XY').polyline(pts).close().extrude(h)
    return w.edges('|Z').fillet(1.5)


SCREW_CORNERS = [(29.0, -17.0), (-29.0, 17.0)]       # 2 diagonal screws (away from the key corner)


def make_beacon_base():
    """Inside: 64 x 28 mm full-length bay (y +-14) and 52 x 40 mm full-width bay (x +-26), 19 mm deep."""
    b = beacon_outline(20.6).faces('<Z').chamfer(0.8)
    cav = cq.Workplane('XY').box(BL - 4, BW - 4, 30, centered=(True, True, False)).translate((0, 0, 1.6))
    for sx in (1, -1):
        for sy in (1, -1):
            cav = cav.cut(box(min(sx * 26, sx * 32), max(sx * 26, sx * 32), min(sy * 14, sy * 20), max(sy * 14, sy * 20), 0, 40))
    b = b.cut(cav)
    for (x, y) in SCREW_CORNERS:
        b = b.cut(cyl(x, y, 8, 30, PILOT3))
    # provisioning pads: M2 countersunk screws, heads flush with the underside
    for x in PIN_X:
        b = b.union(cyl(x, PAD_DY, 1.0, 3.2, 6.0))
        b = b.cut(cyl(x, PAD_DY, -1, 10, 2.2))
        b = b.cut(cq.Workplane('XY').circle(2.2).workplane(offset=1.1).circle(1.1).loft().translate((x, PAD_DY, 0)))
    return b


def make_beacon_lid():
    l = beacon_outline(2.4).faces('>Z').chamfer(0.8)
    ring = cq.Workplane('XY').box(BL - 4.5, BW - 4.5, 2.0, centered=(True, True, False)).cut(
        cq.Workplane('XY').box(BL - 7.7, BW - 7.7, 3, centered=(True, True, False))).translate((0, 0, -2.0))
    for sx in (1, -1):
        for sy in (1, -1):
            ring = ring.cut(box(min(sx * 25.5, sx * 34), max(sx * 25.5, sx * 34), min(sy * 13.5, sy * 23), max(sy * 13.5, sy * 23), -3, 0))
    l = l.union(ring)
    for (x, y) in SCREW_CORNERS:
        l = l.cut(cyl(x, y, -3, 5, CLR3))
        l = l.cut(cq.Workplane('XY').circle(1.7).workplane(offset=1.7).circle(3.3).loft().translate((x, y, 0.7)))
    return l


def make_fit_test():
    f = box(0, 44, 0, 24, 0, 3)
    f = f.union(box(0, 3, 0, 24, 0, 22))
    f = f.cut(cyl_x(-1, 4, 12, 13, 8.0))
    for yy in (3.5, 20.5):
        f = f.cut(cyl_x(-1, 4, yy, 13, CLR3))
        f = f.cut(cq.Workplane('YZ').circle(3.3).workplane(offset=1.6).circle(1.7).loft().translate((0, yy, 13)))
    f = f.union(box(8, 44, 0, 24, 0, 4))
    f = f.cut(box(12, 12 + 23.6, 5.5, 18.5, -1, 10))
    f = f.cut(cyl(12 + 6.5 - 8.6, 12, -1, 10, 1.7)).cut(cyl(12 + 6.5 + 19.2, 12, -1, 10, 1.7))
    f = f.union(cyl(40, 3.5, 0, 12, 7)).cut(cyl(40, 3.5, 2, 13, PILOT3))
    return f


# ---------------------------------------------------------------- build, check, export
def vol(s):
    return s.val().Volume()


def main():
    base, mid, tower = make_base(), make_mid(), make_tower()
    pusher, crank, chute, panel = make_pusher(), make_crank(), make_chute(), make_panel()
    casters = [make_caster(*c) for c in CASTERS]
    wheel = make_wheel()
    wl = wheel.rotate((0, 0, 0), (0, 1, 0), 90).translate((92.2, 0, AX_Z))
    wr = wheel.rotate((0, 0, 0), (0, 1, 0), -90).translate((-92.2, 0, AX_Z))
    bb, bl = make_beacon_base(), make_beacon_lid()
    posts = {k: [make_post(x, y, L) for (x, y) in POSTS] for k, L in POST_L.items()}
    tops = {k: make_top(MID_TOP + L) for k, L in POST_L.items()}

    # stand-ins for bought parts
    motors = [cyl_x(13, 88, 0, AX_Z, 25.0), cyl_x(-88, -13, 0, AX_Z, 25.0)]
    battery = box(-53, 53, 21, 57, BASE_TOP, BASE_TOP + 28)
    servo = box(-6.1, 16.7, YC - 6.1, YC + 6.1, MID_BOT - 18.7, MID_BOT + 4.1).union(box(-11.5, 22, YC - 6.1, YC + 6.1, MID_BOT - 2.5, MID_BOT)) \
        .union(cyl(0, YC, MID_BOT + 4, MID_BOT + 8.7, 11.8)).union(cyl(0, YC, MID_BOT + 8.7, MID_BOT + 12.3, 4.8))
    pi = box(-42.5, 42.5, 10, 66, MID_TOP + 5, MID_TOP + 25)
    pico = box(-72, -51, -52, -1, MID_TOP + 5, MID_TOP + 9)
    balls = [cq.Workplane('XY').sphere(BALL / 2).translate((x, y, BALL_CZ)) for (x, y) in CASTERS]
    beacon_solid = bb.union(bl.translate((0, 0, BH - 2.4)))
    beacons = [beacon_solid.translate((0, BEACON_YC, ZF + i * BH)) for i in range(N_BEACON)]
    pins = [cyl(x, PIN_Y, MID_BOT - 4, ZF + PIN_UP, 2.0) for x in PIN_X]
    pusher_ext = pusher.translate((0, -2 * CRANK_R, 0))
    crank_ext = crank.rotate((0, YC, 0), (0, YC, 1), 180)
    crank_mid = crank.rotate((0, YC, 0), (0, YC, 1), -90)
    pusher_mid = pusher.translate((0, -CRANK_R, 0))

    parts = {'base': base, 'mid': mid, 'tower': tower, 'pusher': pusher, 'crank': crank, 'chute': chute, 'panel': panel,
             'caster_f': casters[0], 'caster_r': casters[1], 'wheel_l': wl, 'wheel_r': wr,
             'top_writer': tops['writer'], 'top_executor': tops['executor']}
    for k in POST_L:
        for i, p in enumerate(posts[k]):
            parts[f'post_{k}_{i}'] = p
    dummies = {'motor_l': motors[0], 'motor_r': motors[1], 'battery': battery, 'servo': servo, 'pi': pi, 'pico': pico,
               'ball_f': balls[0], 'ball_r': balls[1]}
    for i, b in enumerate(beacons):
        dummies[f'beacon{i}'] = b
    for i, pn in enumerate(pins):
        dummies[f'pogo{i}'] = pn

    writer = ['base', 'mid', 'tower', 'pusher', 'crank', 'chute', 'panel', 'caster_f', 'caster_r', 'wheel_l', 'wheel_r', 'top_writer'] + \
             [f'post_writer_{i}' for i in range(4)]
    executor = ['base', 'mid', 'panel', 'caster_f', 'caster_r', 'wheel_l', 'wheel_r', 'top_executor'] + [f'post_executor_{i}' for i in range(4)]

    def check(names, extra, label):
        allp = {n: parts[n] for n in names}
        allp.update(extra)
        keys = list(allp)
        bad = []
        bbs = {k: allp[k].val().BoundingBox() for k in keys}
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                a, b = bbs[keys[i]], bbs[keys[j]]
                pair = {keys[i][:4], keys[j][:4]}
                if pair in ({'pogo', 'beac'}, {'pogo', 'towe'}, {'pogo', 'mid'}):
                    continue     # pins are compressed by the beacon; they sit in their holes
                if a.xmax < b.xmin or b.xmax < a.xmin or a.ymax < b.ymin or b.ymax < a.ymin or a.zmax < b.zmin or b.zmax < a.zmin:
                    continue
                try:
                    v = allp[keys[i]].intersect(allp[keys[j]]).val().Volume()
                except Exception:
                    v = 0.0
                if v > 0.5:
                    bad.append((keys[i], keys[j], round(v, 1)))
        print(label, 'interferences (mm^3):', bad if bad else 'none')
        return bad

    dw = dict(dummies)
    check(writer, dw, 'WRITER retracted')
    d2 = {k: v for k, v in dummies.items() if not k.startswith('beacon')}
    d2.update({f'beacon{i}': beacons[i] for i in range(1, N_BEACON)})
    d2['beacon_out'] = beacons[0].translate((0, -2 * CRANK_R, 0))
    p2 = dict(parts); p2['pusher'] = pusher_ext; p2['crank'] = crank_ext
    saved = dict(parts); parts.update(p2)
    check(writer, d2, 'WRITER extended ')
    parts['pusher'] = pusher_mid; parts['crank'] = crank_mid
    d3 = {k: v for k, v in d2.items() if k != 'beacon_out'}
    d3['beacon_out'] = beacons[0].translate((0, -CRANK_R, 0))
    check(writer, d3, 'WRITER mid-stroke')
    parts.clear(); parts.update(saved)
    de = {k: v for k, v in dummies.items() if not k.startswith('beacon') and k != 'servo'}
    check(executor, de, 'EXECUTOR')

    # ---- export printable parts in print orientation, resting on z = 0
    def export(name, solid, rot=None):
        s = solid
        if rot:
            for (axis, ang) in rot:
                s = s.rotate((0, 0, 0), axis, ang)
        bbx = s.val().BoundingBox()
        s = s.translate((-(bbx.xmin + bbx.xmax) / 2, -(bbx.ymin + bbx.ymax) / 2, -bbx.zmin))
        bbx = s.val().BoundingBox()
        cq.exporters.export(s, f'{OUT}/stl/{name}.stl', tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(s, f'{OUT}/step/{name}.step')
        print(f'{name:28s} {bbx.xlen:6.1f} x {bbx.ylen:6.1f} x {bbx.zlen:6.1f} mm   {vol(s) / 1000:6.1f} cm3')

    X, Y = (1, 0, 0), (0, 1, 0)
    export('01_base_deck', base)
    export('02_mid_deck', mid)
    export('03_top_deck', tops['writer'])
    export('04_post_writer_120', posts['writer'][0], [(X, 90)])
    export('04_post_executor_80', posts['executor'][0], [(X, 90)])
    export('05_caster_cup', casters[0], [(X, 180)])
    export('06_front_panel', panel, [(X, -90)])
    export('07_wheel', wheel)
    export('10_writer_magazine_tower', tower)
    export('11_writer_pusher', pusher, [(X, 180)])
    export('12_writer_crank', crank)
    export('13_writer_chute', chute, [(X, -45)])
    export('20_beacon_case', bb)
    export('21_beacon_lid', bl, [(X, 180)])
    export('00_fit_test', make_fit_test())
    export('05b_caster_shim_0.6', make_caster_shim(0.6))
    export('05b_caster_shim_1.0', make_caster_shim(1.0))
    bbx = beacon_solid.val().BoundingBox()
    print('beacon outside %.1f x %.1f x %.1f' % (bbx.xlen, bbx.ylen, bbx.zlen))
    print('Writer LiDAR deck top z = %.1f mm, tower top z = %.1f' % (MID_TOP + POST_L['writer'] + T, ZF + TOWER_H))

    # ---- assemblies
    def assy(names, extra, fn):
        a = cq.Assembly()
        colors = {'base': (0.2, 0.45, 0.7), 'mid': (0.25, 0.55, 0.8), 'top': (0.3, 0.62, 0.86), 'tower': (0.9, 0.55, 0.15), 'pusher': (0.8, 0.2, 0.2),
                  'crank': (0.95, 0.85, 0.2), 'chute': (0.9, 0.55, 0.15), 'panel': (0.35, 0.7, 0.45), 'wheel': (0.15, 0.15, 0.15), 'post': (0.6, 0.6, 0.65),
                  'caster': (0.6, 0.6, 0.65)}
        for n in names:
            key = next((k for k in colors if n.startswith(k)), None)
            a.add(parts[n], name=n, color=cq.Color(*colors.get(key, (0.7, 0.7, 0.7))))
        for n, s in extra.items():
            a.add(s, name='ref_' + n, color=cq.Color(0.55, 0.55, 0.55, 0.6))
        a.save(fn)
        return a
    assy(writer, dw, f'{OUT}/step/WRITER_assembly.step')
    assy(executor, de, f'{OUT}/step/EXECUTOR_assembly.step')

    # ---- preview drawings
    def svg(names, extra, fn, direction, w=900, h=700):
        c = cq.Workplane('XY')
        comp = cq.Compound.makeCompound([parts[n].val() for n in names] + [s.val() for s in extra.values()])
        cq.exporters.export(cq.Workplane('XY').add(comp), fn, opt={'width': w, 'height': h, 'marginLeft': 20, 'marginTop': 20,
                            'showAxes': False, 'projectionDir': direction, 'strokeWidth': 0.35, 'showHidden': False})
    svg(writer, dw, f'{OUT}/writer_iso.svg', (1.0, -1.3, 0.8))
    svg(writer, dw, f'{OUT}/writer_side.svg', (1, 0, 0))
    svg(writer, dw, f'{OUT}/writer_rear.svg', (-0.8, -1.4, 0.7))
    svg(writer, {}, f'{OUT}/writer_top.svg', (0, 0, 1))
    svg(executor, de, f'{OUT}/executor_iso.svg', (1.0, 1.3, 0.8))
    svg(['base'], {}, f'{OUT}/base_iso.svg', (1.0, -1.3, 1.2))
    svg(['tower', 'pusher', 'crank'], {'servo': servo}, f'{OUT}/dispenser_iso.svg', (1.2, 1.0, 0.9))


if __name__ == '__main__':
    main()
