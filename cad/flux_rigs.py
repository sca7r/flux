# Flux work cells. FreeCAD macro, all mm. Needs flux_arm_v4.py in the same folder.
#   mobile   : rolling table, the arm slides along its back edge
#   overhead : arm hung from an X-Y bridge on a floor frame, like a 3D printer; a rolling table docks underneath
# World frame: floor at z = 0, table centre at x = y = 0, the operator stands on the +Y side.
import math
import os
import sys
try:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
except NameError:
    pass
import FreeCAD as App
import Part
try:
    import flux_arm_v4 as arm
except ImportError:
    import flux_arm as arm
V, X, Y, Z, R = App.Vector, arm.X, arm.Y, arm.Z, math.radians

# ---- main dimensions -------------------------------------------------------------------------------------
TL, TW, TT, TH = 1200.0, 750.0, 10.0, 850.0                             # table length, width, plate thickness, top height
ARM_Y = -180.0                                                          # arm axis, behind the table centre line
TABLE_TRAVEL = 430.0                                                    # table rig: the arm slides along the table, each way
HANG = 550.0                                                            # overhead: shoulder axis above the table top
TRAVEL_X, TRAVEL_Y = 420.0, 200.0                                       # overhead slides, each way
LEG, LT = 80.0, 4.0                                                     # overhead frame tube
FX, FY = 1580.0, 1000.0                                                 # overhead frame, outside
RAIL_Y = 120.0                                                          # slide rails, either side of centre
FRAME, TOP, BLUE, STEEL, ALU, DARK, RUBBER, GAS = ((.20, .22, .25), (.62, .64, .67), (.10, .36, .80), (.52, .54, .57), (.78, .80, .83),
                                                   (.17, .17, .19), (.07, .07, .07), (.35, .40, .38))
FE, AL = 7.85e-6, 2.7e-6


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def rod(r, p, d, h):
    return Part.makeCylinder(r, h, V(*p), d)


def tube(axis, length, a, t, x, y, z):
    """Square tube starting at corner (x, y, z)."""
    d = {"x": (length, a, a), "y": (a, length, a), "z": (a, a, length)}[axis]
    i = {"x": (length, a - 2 * t, a - 2 * t), "y": (a - 2 * t, length, a - 2 * t), "z": (a - 2 * t, a - 2 * t, length)}[axis]
    o = {"x": (0, t, t), "y": (t, 0, t), "z": (t, t, 0)}[axis]
    return box(x, x + d[0], y, y + d[1], z, z + d[2]).cut(box(x + o[0], x + o[0] + i[0], y + o[1], y + o[1] + i[1], z + o[2], z + o[2] + i[2]))


class Rig:
    def __init__(self):
        self.parts = {}

    def add(self, name, shape, colour, how, mass=None, dens=FE, group="table"):
        assert name not in self.parts, name
        assert shape.isValid(), name
        self.parts[name] = dict(shape=shape, colour=colour, how=how, mass=shape.Volume * dens if mass is None else mass, group=group)


GROMMET = (100.0, -346.0, 300.0)                                         # where the hose / cable enters the table, behind the welding machine
SLOT = -45.0                                                            # table rig: the top stops here, the slide runs behind it


def slide_pair(rig, axis, along, across, gap, z, blocks, length, g_rail, g_block, tag):
    """Two HGR20 rails with two HGH20 blocks each. axis: rail direction. along: carriage position. z: underside of the rails."""
    up = blocks > 0
    for s in (-1, 1):
        c = across + s * gap
        r = (-length / 2, length / 2, c - 10, c + 10, z, z + 18) if up else (-length / 2, length / 2, c - 10, c + 10, z - 18, z)
        bl = []
        for e in (-1, 1):
            x = along + e * abs(blocks)
            zz = (z + 4.6, z + 30) if up else (z - 30, z - 4.6)
            cz = (z, z + 18.2) if up else (z - 18.2, z)
            bl.append(((x - 37, x + 37, c - 22, c + 22) + zz, (x - 37, x + 37, c - 10.2, c + 10.2) + cz))
        sw = lambda q: q if axis == "x" else (q[2], q[3], q[0], q[1], q[4], q[5])
        rig.add("%s_rail%+d" % (tag, s), box(*sw(r)), STEEL, "buy HGR20 rail, %d mm" % length, length * 2.21e-3, group=g_rail)
        for i, (o, c_) in enumerate(bl):
            rig.add("%s_block%+d_%d" % (tag, s, i), box(*sw(o)).cut(box(*sw(c_))), STEEL, "buy HGH20CA block", .31, group=g_block)


def arm_feet(place):
    """Arm bolt holes in the cell, for the drawing pose `place`."""
    out = []
    for a, b in arm.feet:
        c = place(arm.at1(arm.cyl(1, 118, 119, a, b))).CenterOfGravity
        out.append((c.x, c.y))
    return out


def table(rig, slide=None):
    """Rolling table. slide=None: full top. Otherwise the arm rides behind a shorter top, its base flush with it."""
    hx, hy, z = TL / 2, TW / 2, TH - TT
    back = -hy if slide is None else SLOT
    grid = [(-550 + 100 * i, -300 + 100 * j) for i in range(12) for j in range(7) if -300 + 100 * j > back + 20]
    rig.add("Table_top", box(-hx, hx, back, hy, z, TH).cut([rod(8, (a, b, z), Z, TT) for a, b in grid]), TOP, "laser 10 mm steel, 16 mm holes on 100 mm grid")
    a, t = 40.0, 3.0
    zb = 190.0                                                          # underside of the lower frame
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        px, py = (hx - 30 - a if sx > 0 else -hx + 30), (hy - 30 - a if sy > 0 else -hy + 30)
        lt = TH - 42 - 50 if slide is not None and sy < 0 else z          # back legs stop under the slide
        rig.add("Leg_%d" % i, tube("z", lt - zb - 8, a, t, px, py, zb + 8), FRAME, "cut 40x40x3 steel tube, %d mm" % (lt - zb - 8))
        cx, cy = px + a / 2, py + a / 2
        bx = cx - sx * 75                                               # castor sits inboard of the jack foot
        rig.add("Castor_%d" % i, rod(62.5, (bx, cy - 18, 67.5), Y, 36).fuse([box(bx - 45, bx + 45, cy - 45, cy + 45, zb - 10, zb),
                box(bx - 25, bx + 25, cy - 25, cy - 19, 60, zb - 10), box(bx - 25, bx + 25, cy + 19, cy + 25, 60, zb - 10)]), RUBBER, "buy, 125 mm swivel with brake", 1.1)
        rig.add("Jack_foot_%d" % i, rod(40, (cx, cy, 0), Z, 14).fuse([rod(10, (cx, cy, 14), Z, zb + 20), rod(17, (cx, cy, 130), Z, 14)]),
                STEEL, "buy M20 levelling foot, lifts the castors 5 mm", .9)
        rig.add("Foot_plate_%d" % i, box(min(cx, bx) - 45, max(cx, bx) + 45, cy - 45, cy + 45, zb, zb + 8).cut(rod(10.5, (cx, cy, zb), Z, 8)),
                FRAME, "laser 8 mm steel, M20 nut welded on")
    for nm, zz in (("Lower", zb + 8), ("Upper", z - a)):
        for s in (-1, 1):
            y = hy - 30 - a if s > 0 else -hy + 30
            if nm == "Upper" and s < 0 and slide is not None:
                y = SLOT                                                 # carries the back edge of the shorter top
            rig.add("%s_rail_X%+d" % (nm, s), tube("x", TL - 60 - 2 * a, a, t, -hx + 30 + a, y, zz), FRAME, "cut 40x40x3 steel tube, %d mm" % (TL - 60 - 2 * a))
            if nm == "Lower" or slide is None:
                rig.add("%s_rail_Y%+d" % (nm, s), tube("y", TW - 60 - 2 * a, a, t, hx - 30 - a if s > 0 else -hx + 30, -hy + 30 + a, zz), FRAME, "cut 40x40x3 steel tube, %d mm" % (TW - 60 - 2 * a))
    if slide is None:
        for k in (-300, 0, 300):
            rig.add("Rib_%d" % k, tube("y", TW - 60 - 2 * a, a, t, k - a / 2, -hy + 30 + a, z - a), FRAME, "cut 40x40x3 steel tube, %d mm" % (TW - 60 - 2 * a))
    else:
        y0, zr, B = SLOT + a, TH - 42, 50.0                              # rail seat: plate 12 + block 30 below the table top
        for k in (-300, 0, 300):
            rig.add("Rib_%d" % k, tube("y", hy - 30 - a - y0, a, t, k - a / 2, y0, z - a), FRAME, "cut 40x40x3 steel tube, %d mm" % (hy - 30 - a - y0))
        for s in (-1, 1):                                                # sides: one tube under the rail beams, one under the top
            x = hx - 30 - a if s > 0 else -hx + 30
            rig.add("Side_low%+d" % s, tube("y", TW - 60 - 2 * a, a, t, x, -hy + 30 + a, zr - B - a), FRAME, "cut 40x40x3 steel tube, %d mm" % (TW - 60 - 2 * a))
            rig.add("Side_top%+d" % s, tube("y", hy - 30 - a - y0, a, t, x, y0, z - a), FRAME, "cut 40x40x3 steel tube, %d mm" % (hy - 30 - a - y0))
            rig.add("Slide_beam%+d" % s, tube("x", TL - 60, B, 4, -hx + 30, ARM_Y + s * 85 - B / 2, zr - B), FRAME, "cut 50x50x4 steel tube, %d mm, top face milled for the rail" % (TL - 60))
        slide_pair(rig, "x", slide, ARM_Y, 85, zr, 88, TL - 60, "table", "carriage", "Slide")
        fw = arm_feet(lambda q: mount_table(q, slide))
        pl = box(slide - 135, slide + 135, -hy + 1, SLOT - 4, TH - 12, TH).cut([rod(4.2, (p, q, TH - 12), Z, 12) for p, q in fw])
        rig.add("Carriage_plate", pl, ALU, "laser 12 mm aluminium, M10 taps", dens=AL, group="carriage")
        rig.add("Slide_motor_RS00", rod(28.5, (slide, ARM_Y, TH - 12 - 51), Z, 51), DARK, "buy", .31, group="carriage")
        rig.add("Slide_clamp", box(slide - 28, slide + 28, ARM_Y + 66, ARM_Y + 104, zr + 5, zr + 30).cut(box(slide - 28, slide + 28, ARM_Y + 74.5, ARM_Y + 95.5, zr, zr + 18.5)), (.80, .12, .10), "buy, HGR20 rail clamp, spring closed: locked before any weld", .5, group="carriage")
        o = V(slide, ARM_Y - 34, 773.5)                                   # belt line under the carriage; the motor hangs down, its pulley below it
        omega_drive(rig, "Slide", (o, X, Y, Z), 32, "carriage", "slide_x", lambda c: rod(3, (c.x, c.y, c.z - 9), Z, TH - 12 - c.z + 9))
        belt_run(rig, "Slide", (-hx + 45 - slide, hx - 45 - slide), (o, X, Y, Z), 32, "table", "slide_x")
        for e in (-1, 1):
            rig.add("Slide_belt_end%+d" % e, box(e * (hx - 45) - 6, e * (hx - 45) + 6, o.y - 6, o.y + 6, zr - B, o.z + 9), STEEL, "laser 6 mm belt clamp, bolted to the cross tube")
    zf = zb + 8 + a
    rig.add("Shelf", box(-hx + 30 + a, hx - 30 - a, -hy + 30, hy - 30, zf, zf + 3), FRAME, "laser 3 mm steel")
    for s in (-1, 1):                                                    # side panels also stop the frame racking
        sp = box(*sorted((s * (hx - 30), s * (hx - 28.5))), -hy + 34, hy - 34, zb + 14, z - 4)
        rig.add("Side_panel%+d" % s, sp.cut([box(-hx, -hx + 40, e * 200 - 6, e * 200 + 6, z - 76, z - 38) for e in (-1, 1)]), BLUE, "laser 1.5 mm steel, M5 screws")
    rig.add("Rear_panel", box(-hx + 34, hx - 34, -hy + 28.5, -hy + 30, zb + 14, z - 4 if slide is None else z - 8).cut([rod(16, (GROMMET[0], -hy + 20, GROMMET[2]), Y, 15)]), BLUE, "laser 1.5 mm steel, M5 screws, rubber grommet for the feeder cable")
    rig.add("Push_handle", rod(14, (-hx - 70, -220, z - 60), Y, 440).fuse([box(-hx - 78, -hx + 30, s * 200 - 4, s * 200 + 4, z - 74, z - 40) for s in (-1, 1)]), FRAME, "28 mm tube + laser 8 mm", 1.6)
    return zf + 3


def machines(rig, z):
    """Things that ride on the lower shelf."""
    rig.add("Welding_machine", box(60, 290, -260, 240, z, z + 400), DARK, "buy, MIG power source with data port; the wire feeder is separate and rides on the robot", 25, group="machine")
    rig.add("Control_box", box(330, 520, -240, 200, z, z + 300), ALU, "48 V supply, E-stop relay, computer", 12, group="machine")
    rig.add("Gas_bottle", rod(70, (-400, 0, z), Z, 480).fuse(rod(22, (-400, 0, z + 480), Z, 70)), GAS, "hire, small argon/CO2 bottle", 16, group="machine")
    rig.add("Bottle_strap", rod(76, (-400, 0, z + 300), Z, 30).cut(rod(70.5, (-400, 0, z + 300), Z, 30)).fuse(box(-405, -395, -305, -75, z + 300, z + 330)), STEEL, "bent 3 mm strip, bolted to the rear rail", .8, group="machine")


def hose_path(pts, r=9.0):
    return Part.makeCompound([rod(r, a, V(*(q - p for p, q in zip(a, b))), math.dist(a, b)) for a, b in zip(pts, pts[1:])])


def guide(x, z, up):
    """Hose guide on the hose's line: a ring with a wide mouth. up: direction away from the arm (+1 or -1 in the arm's own Z)."""
    g = rod(24, (x, 0, z - 10), Z, 20)
    return g.fuse(Part.makeCone(30, 24, 14, V(x, 0, z - up * 24), V(0, 0, up))).cut([rod(12, (x, 0, z - 30), Z, 60), Part.makeCone(27, 12, 14.5, V(x, 0, z - up * 24.2), V(0, 0, up))])


MAST_WHEEL, DANCER_LOW, FEEDER_TOP = 2780.0, 2045.0, 2380.0                # overhead: hose wheel centre, dancer centre at its lowest, top of the wire feeder (world z)
RING_R, RING_Z, BEND, RUN, ENTRY = 209.0, -228.0, 100.0, 70.0, 149.0      # hose line round the roller ring, its height, bend radius of the two elbows, straight run before them, angle where it comes in. J1 may turn +-148 degrees


def disc(r, p, n):
    """Round face of radius r at p, facing n."""
    u = V(0, 0, 1).cross(n) if abs(n.z) < .9 else V(1, 0, 0)
    q = lambda k: p + (u if abs(k) == 1 else n.cross(u)) * (r if k > 0 else -r)
    return Part.Face(Part.Wire([Part.Arc(q(1), q(2), q(-1)).toShape(), Part.Arc(q(-1), q(-2), q(1)).toShape()]))


def elbow(ro, ri, ang, sense, up):
    """Quarter bend that leaves the hose line at angle `ang` (sense +1: onwards, -1: backwards) and turns to up*Z. Returns the shape and its end point."""
    a = math.radians(ang)
    t = V(RING_R * math.cos(a), RING_R * math.sin(a), RING_Z)
    d = V(math.sin(a) * sense, -math.cos(a) * sense, 0)
    u = V(0, 0, up)
    s = t
    t = t + d * RUN                                                       # clear of the rollers before the tube starts
    make = lambda r: disc(r, t, d).revolve(t + u * BEND, d.cross(u), 90)
    return (make(ro).cut(make(ri)) if ri else Part.makeCompound([make(ro), Part.makeCylinder(ro, RUN, s, d)])), t + d * BEND + u * BEND


def bell(p, r0, rad, ang, wall):
    """Trumpet mouth opening towards +Z from p: the hose rolls off a round edge of radius `rad` and never kinks."""
    out = []
    for w in (wall, 0):
        pts = [(r0 + w + rad * (1 - math.cos(q)), rad * math.sin(q)) for q in [math.radians(ang) * k / 8 for k in range(9)]]
        out.append([Part.makeCone(a, b, h - g, V(p.x, p.y, p.z + g), Z) for (a, g), (b, h) in zip(pts, pts[1:])])
    return out[0][0].fuse(out[0][1:]).cut(out[1])


HOSE_R = 100.0                                                           # one hose wheel everywhere (guide pulleys, take-up pulleys, saddles): hose centre radius


def hose_wheel(c, a):
    """The one hose wheel both rigs use: 175 mm with a hose groove, 22 mm wide, 12 mm bore, four lightening holes. c: centre, a: axis."""
    a = a * (1 / a.Length)
    u = a.cross(Z) if abs(a.dot(Z)) < .9 else a.cross(X)
    u = u * (1 / u.Length); v = a.cross(u)
    w = rod(HOSE_R - 9, c - a * 11, a, 22).cut(rod(6.2, c - a * 12, a, 24))
    return w.cut([rod(24, c + u * (52 * math.cos(q)) + v * (52 * math.sin(q)) - a * 12, a, 24) for q in [k * math.pi / 2 for k in range(4)]])


WEIGHT = "same hose wheel with a 2 kg weight hung from its axle: 10 N hose pull"


def hose_ring(rig, place, j1):
    """Overhead rig: the hose comes down beside the carriage, winds round a ring of rollers as the arm turns, and leaves through a bent tube on the turning shoulder."""
    def turn(s):
        return place(arm.posed(s, "shoulder", dict(J1=j1)))
    G, T = "carriage", "shoulder"
    base = [(a, b) for a, b in arm.feet]
    cover = arm.at1(arm.capsule(90, 128, 0, 106, 92, 80))                 # room for the base cover
    ring = rod(197, (0, 0, -312), Z, 4).cut([cover] + [rod(10, (arm.at1(arm.cyl(1, 118, 119, a, b)).CenterOfGravity.x, arm.at1(arm.cyl(1, 118, 119, a, b)).CenterOfGravity.y, -313), Z, 6) for a, b in base])
    rig.add("Hose_ring", place(ring), FRAME, "laser 4 mm steel, screwed under the arm's ground plate", group=G)
    spots = [(188 * math.cos(math.radians(a)), 188 * math.sin(math.radians(a))) for a in range(15, 375, 30)]
    rig.add("Hose_roller_pins", place(Part.makeCompound([rod(3, (a, b, -308), Z, 101) for a, b in spots])), STEEL, "12 pieces, 6 mm pin, M5 thread", group=G)
    roll = [rod(11.5, (a, b, RING_Z - 12), Z, 28).fuse(rod(26, (a, b, RING_Z + 16), Z, 3)).cut(rod(3, (a, b, RING_Z - 14), Z, 40)) for a, b in spots]
    rig.add("Hose_rollers", place(Part.makeCompound(roll)), DARK, "12 pieces, turned plastic, 24 mm with a lower rim, on 6 mm pins", sum(r.Volume for r in roll) * 1.4e-6, group=G)
    inn, p = elbow(14, 12, ENTRY, -1, -1)
    rig.add("Hose_entry", place(inn.fuse(rod(14, (p.x, p.y, p.z), V(0, 0, -1), 60).cut(rod(12, (p.x, p.y, p.z), V(0, 0, -1), 60)))), FRAME, "bent 28x2 tube, 100 mm radius, fixed to the carriage plate", .25, group=G)
    rig.add("Hose_entry_strap", place(box(p.x - 24, -170, p.y - 14, p.y + 14, -336, -332).cut(rod(14.1, (p.x, p.y, -340), Z, 12))), FRAME, "laser 4 mm strap on top of the carriage plate", group=G)
    # Mast on the carriage plate (arm frame: z points down, lz turns a height above the floor into it).
    # Hose path: entry tube -> up over the wheel -> down round the weighted dancer -> up over the saddle -> down into the wire feeder.
    # The ring winds up to 1.1 m of hose as the arm turns; the dancer rises half of that. Its weight sets the hose pull.
    lz = lambda h: TH + HANG - h
    y, R, rd, rs = p.y, HOSE_R, HOSE_R, HOSE_R                           # every bend round the same wheel: the torch hose never bends tighter than 100 mm                                 # plane of the hose loop, wheel / dancer / saddle radius
    wx = p.x + R                                                          # wheel centre x: the up leg is the entry tube's line
    dx = wx + R + rd                                                      # dancer centre x
    sx = dx + rd + rs                                                     # saddle centre x
    fx = sx + rs                                                          # down leg into the feeder
    top = lz(MAST_WHEEL + 100)
    m = (-70, -30, y + 24, y + 64)                                       # 40x40x3: the table's tube, stiff enough for the feeder without stays (34 Hz)
    rig.add("Hose_mast", place(box(*m, top, -332).cut(box(m[0] + 3, m[1] - 3, m[2] + 3, m[3] - 3, top, -332))), FRAME, "cut 40x40x3 steel tube, %d mm (same tube as the table frame), welded to the carriage plate" % (-332 - top), 3.4, group=G)
    W, B = V(wx, y, lz(MAST_WHEEL)), V(sx, y, lz(MAST_WHEEL))
    spoke = lambda c, r, t: rod(r, (c.x, y - t / 2, c.z), Y, t)
    rig.add("Hose_wheel", place(hose_wheel(V(W.x, y, W.z), Y)), (.85, .55, .10), "hose wheel (the one used everywhere): 175 mm, 3D print or turned", .35, group=G)
    rig.parts["Hose_wheel"]["moving"] = dict(type="spin", centre=list(place(V(W.x, W.y, W.z))), axis=[0, 1, 0], drive="hose", ratio=1000 / R)
    arms = Part.makeCompound([rod(6, (c.x, y - 14, c.z), Y, 44) for c in (W, B)] + [box(*sorted((c.x, -70 if c.x < -70 else -30)), y + 24, y + 30, c.z - 8, c.z + 8) for c in (W, B)])
    rig.add("Hose_axles", place(arms), STEEL, "12 mm axles on laser 6 mm arms off the mast", .2, group=G)
    rig.add("Hose_saddle", place(hose_wheel(V(B.x, y, B.z), Y)), (.85, .55, .10), "same hose wheel, the hose turns down to the feeder over it", .35, group=G)
    d0 = lz(DANCER_LOW)
    D = V(dx, y, d0 - RING_R * math.radians(ENTRY - j1) / 2)              # this pose: up by half the hose wound on the ring
    dancer = hose_wheel(V(D.x, y, D.z), Y).fuse([box(D.x - 8, D.x + 8, *sorted((y + e * 14, y + e * 18)), D.z - 8, D.z + 150) for e in (-1, 1)] + [box(D.x - 30, D.x + 30, y - 22, y + 22, D.z + 120, D.z + 150), rod(6, (D.x, y - 18, D.z), Y, 36)])
    rig.add("Hose_dancer", place(dancer), (.85, .55, .10), WEIGHT, 2.35, group=G)
    rig.parts["Hose_dancer"]["moving"] = dict(type="dancer", centre=list(place(V(dx, y, d0))), at=list(place(V(D.x, D.y, D.z))), axis=[0, 1, 0], drive="hose", ratio=1000 / rd, rise=0.5)
    feeder = V(fx, y, lz(FEEDER_TOP))
    half = lambda c, r, a0, a1: [(c.x + r * math.cos(t), c.z - r * math.sin(t)) for t in [a0 + (a1 - a0) * k / 12 for k in range(13)]]
    fixed = [[(p.x, p.z)] + half(W, R, math.pi, 0), half(B, rs, math.pi, 0) + [(feeder.x, feeder.z)]]
    rig.add("Hose_loop", place(Part.makeCompound([hose_path([(a, y, c) for a, c in f]) for f in fixed])), RUBBER, "the torch hose, 5 m in all: entry tube, wheel, dancer, saddle, feeder", .6, group=G)
    rig.add("Hose_dancer_loop", place(hose_path([(a, y, c) for a, c in [(dx - rd, W.z)] + half(D, rd, math.pi, 2 * math.pi) + [(dx + rd, B.z)]])), RUBBER, "same hose, down round the dancer and up", .05, group=G)
    rig.parts["Hose_dancer_loop"]["moving"] = dict(type="hose_loop", a=list(place(V(dx - rd, y, W.z))), b=list(place(V(dx + rd, y, B.z))), dancer=list(place(V(dx, y, d0))), rd=rd, u=[1, 0, 0], drive="hose", rise=0.5)
    rig.add("Wire_feeder", place(box(fx - 15, fx + 165, y - 70, y + 70, feeder.z, feeder.z + 260)), (.12, .45, .30), "buy, separate wire feeder with 5 kg spool", 9, group=G)
    rig.add("Wire_feeder_bracket", place(box(fx - 21, fx + 171, y - 76, y + 76, feeder.z + 260, feeder.z + 266).fuse(box(-30, fx - 21, y + 40, y + 54, feeder.z + 230, feeder.z + 266))),
            FRAME, "laser 6 mm plate under the feeder, on an arm off the mast that clears the dancer", .9, group=G)
    n = max(int((ENTRY - j1) / 10), 1)
    wind = [(RING_R * math.cos(q), RING_R * math.sin(q), RING_Z) for q in [math.radians(ENTRY + (j1 - ENTRY) * k / n) for k in range(n + 1)]]
    rig.add("Hose_in_entry", place(elbow(9, 0, ENTRY, -1, -1)[0]), RUBBER, "the same hose, inside the entry tube", .05, group=G)
    rig.add("Hose_wind", place(hose_path(wind)), RUBBER, "the same hose, part that winds round the ring", .1, group=G)
    out, e = elbow(14, 12, 0, 1, 1)
    neck = rod(14, (e.x, e.y, e.z), Z, 4).cut(rod(12, (e.x, e.y, e.z), Z, 4))
    rig.add("Hose_exit_tube", turn(out.fuse(neck)), FRAME, "bent 28x2 aluminium tube, 100 mm radius", .09, group=T)
    top = V(e.x, e.y, e.z + 4)
    rig.add("Hose_bell", turn(bell(top, 12, 80, 70, 3)), DARK, "3D print, smooth inside, 80 mm edge radius", .07, group=T)
    far, tilt = math.hypot(e.x, e.y), math.degrees(math.atan2(e.y, e.x))
    z0 = e.z + 4
    br = box(60, far + 24, -22, 22, z0 - 6, z0).fuse([box(62, far - 34, -3, 3, z0, z0 + 26), rod(64, (0, 0, z0 - 14), Z, 46)])
    br = br.cut([rod(57.1, (0, 0, z0 - 20), Z, 60), rod(14.1, (far, 0, z0 - 10), Z, 12), box(-70, 70, -1, 1, z0 - 20, z0 + 40).common(box(-70, 0, -2, 2, z0 - 20, z0 + 40))])
    br.rotate(V(0, 0, 0), Z, tilt)
    rig.add("Hose_shoulder_bracket", turn(br), FRAME, "weld: 6 mm aluminium arm on a clamp ring round the shoulder pipe", br.Volume * AL, group=T)


# ---- moving parts the simulation animates. Each carries a "moving" note: how it moves, in its link's frame (= world at slide 0) ----
P_PITCH, P_OUT, I_PITCH = 15.9, 15.3, 9.4                                  # HTD 5M 20T pulley pitch / outside radius; idler + belt back


def lines(pts2, plane, w, t):
    """Flat strip (belt) along a 2D polyline. plane = (origin, u, v, n): u, v span the plane, the strip's width w lies along n."""
    o, u, v, n = plane
    out = []
    for a, b in zip(pts2, pts2[1:]):
        A, B = o + u * a[0] + v * a[1], o + u * b[0] + v * b[1]
        d = B - A
        L = d.Length
        if L < 1e-6:
            continue
        e = d * (1 / L)
        sd = e.cross(n)
        c = A + sd * (-t / 2) + n * (-w / 2)
        pts = [c, c + d, c + d + sd * t, c + sd * t]
        out.append(Part.Face(Part.makePolygon(pts + pts[:1])).extrude(n * w))
    return out[0].fuse(out[1:]) if len(out) > 1 else out[0]


def arc(c, r, a0, a1, n=8):
    return [(c[0] + r * math.cos(a0 + (a1 - a0) * k / n), c[1] + r * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)]


def omega_2d(a, h):
    """Belt round two idlers at (+-a, I_PITCH) and a pulley at (0, h), the belt line on v = 0. Returns the loop from (-a, 0) to (a, 0):
    round the first idler (its back face), across to the pulley, over the pulley (tooth face), back down round the second idler."""
    c1, c2 = (-a, I_PITCH), (0.0, h)
    q = math.atan2(c2[1] - c1[1], c2[0] - c1[0]) - math.acos((I_PITCH + P_PITCH) / math.dist(c1, c2))   # cross tangent
    half = arc(c1, I_PITCH, -math.pi / 2, q)
    return half + arc(c2, P_PITCH, math.pi + q, -q, 16) + [(-x, y) for x, y in reversed(half)]


def omega_drive(rig, tag, plane, a, link, drive, mount):
    """Motor pulley (on the motor shaft), two idlers and the belt loop between them, all riding with `link`.
    plane: origin on the belt line at the carriage, u along the axis, v towards the pulley, n along the pulley axis."""
    o, u, v, n = plane
    h = 34.0
    pc = o + v * h
    p = rod(P_OUT, pc - n * 10.5, n, 21)
    teeth = []
    for k in range(20):                                                   # tooth gaps, so you can see it turn
        g = box(-1.2, 1.2, P_OUT - 1.9, P_OUT + 1, -11, 11)
        g.rotate(V(0, 0, 0), Z, k * 18)
        teeth.append(g)
    g = Part.makeCompound(teeth)
    ax = Z.cross(n)
    if ax.Length > 1e-9:
        g.rotate(V(0, 0, 0), ax, math.degrees(math.acos(max(-1, min(1, Z.dot(n))))))
    g.translate(pc)
    p = p.cut(g).fuse([rod(18, pc - n * 11.5, n, 1), rod(18, pc + n * 10.5, n, 1)])
    rig.add(tag + "_pulley", p, STEEL, "buy HTD 5M 20T pulley, 15 mm belt, on the motor shaft", .06, group=link)
    rig.parts[tag + "_pulley"]["moving"] = dict(type="spin", centre=list(pc), axis=list(n), drive=drive, ratio=1000 / P_PITCH)
    for e in (-1, 1):
        ic = o + u * (e * a) + v * I_PITCH
        rig.add("%s_idler%+d" % (tag, e), rod(8, ic - n * 7.5, n, 15).fuse([rod(10, ic - n * 8.5, n, 1), rod(10, ic + n * 7.5, n, 1)]).cut(rod(2.5, ic - n * 9, n, 18)),
                STEEL, "buy 16 mm flanged smooth idler (bearing inside)", .02, group=link)
        rig.parts["%s_idler%+d" % (tag, e)]["moving"] = dict(type="spin", centre=list(ic), axis=list(n), drive=drive, ratio=-1000 / I_PITCH)
        rig.add("%s_idler_mount%+d" % (tag, e), mount(ic), STEEL, "M5 shoulder bolt and spacers / laser 3 mm cheeks", .03, group=link)
    rig.add(tag + "_belt_loop", lines(omega_2d(a, h), plane, 15, 2.8), RUBBER, "same belt as the straight run", .01, group=link)


def belt_run(rig, tag, ends, plane, a, link, drive):
    """The straight belt between its two fixed ends, with the gap where the moving omega loop takes it round the pulley."""
    o, u, v, n = plane
    s0, s1 = ends
    shape = lines([(s0, 0), (-a, 0)], plane, 15, 2.8).fuse(lines([(a, 0), (s1, 0)], plane, 15, 2.8))
    rig.add(tag + "_belt", shape, RUBBER, "buy HTD 5M-15 open belt, fixed at both ends", .2, group=link)
    rig.parts[tag + "_belt"]["moving"] = dict(type="belt", origin=list(o), u=list(u), v=list(v), n=list(n), ends=[s0, s1], gap=a, drive=drive, width=15, thick=2.8)


def chain(rig, tag, fixed, moving, u, down, r, length, link_fixed, link_moving, drive):
    """Cable chain: fixed end on the lower run, moving end on the upper run, the bend rolls along at half speed. u: travel direction, down: from upper to lower run."""
    def path(F, M):
        xm, xf = (M - F).dot(u), 0.0
        b = (length - math.pi * r + xm + xf) / 2
        top = M + u * (b - xm)
        pts = [M, top] + [top + u * (r * math.sin(t)) + down * (r - r * math.cos(t)) for t in [k * math.pi / 10 for k in range(1, 10)]] + [F + u * b + down * 0, F]
        return pts
    P = path(fixed, moving)
    rig.add(tag, hose_path([(p.x, p.y, p.z) for p in P], 13), DARK, "buy cable chain 25x38, bend radius %d mm, %d mm" % (r, length), length * 1e-3 * .4, group=link_fixed)
    rig.parts[tag]["moving"] = dict(type="chain", fixed=list(fixed), moving=list(moving), u=list(u), down=list(down), r=r, length=length, fixed_link=link_fixed, moving_link=link_moving, drive=drive)
    return P


def mobile(slide=0.0):
    rig = Rig()
    machines(rig, table(rig, slide))
    hx, hy = TL / 2, TW / 2
    px, py = hx - 70, hy - 70                                           # front-right leg (40 mm tube), the screen post bolts to its end face
    rig.add("Screen_post", tube("z", 1200 - 198, 40.0, 3.0, hx + 4, py, 198), FRAME, "cut 40x40x3 steel tube, 1002 mm", 3.0, group="sensor")
    plates = Part.makeCompound([box(hx - 30, hx + 4, py, py + 40, h, h + 6) for h in (260, 640)])
    rig.parts["Side_panel+1"]["shape"] = rig.parts["Side_panel+1"]["shape"].cut(plates)          # two slots for the plates
    rig.add("Screen_post_plates", plates, FRAME, "2 pieces laser 6 mm, welded to the post, U-bolted to the leg", .4, group="sensor")
    def onscreen(sh):                                                    # screen frame: centre, tilted 25 degrees back, facing the operator at the table end
        sh.rotate(V(0, 0, 0), Y, -25); sh.translate(V(hx + 75, py + 20, 1235)); return sh
    rig.add("Tablet", onscreen(box(-8, 8, -136, 136, -92, 92).cut(box(6, 9, -124, 124, -78, 78))), (.20, .21, .23), "buy, 13 inch rugged touch screen, IP65", .9, group="sensor")
    rig.add("Tablet_glass", onscreen(box(6, 7, -124, 124, -78, 78)), (.04, .07, .11), "screen glass", 0, group="sensor")
    c25, s25 = math.cos(math.radians(25)), math.sin(math.radians(25))
    rig.parts["Tablet_glass"]["moving"] = dict(type="screen", centre=list(V(hx + 75 + 7.5 * c25, py + 20, 1235 + 7.5 * s25)), normal=[c25, 0, s25], up=[-s25, 0, c25], right=[0, 1, 0], size=[248, 156])   # the page draws the live screen here
    rig.add("Tablet_mount", box(hx + 4, hx + 72, py + 10, py + 30, 1200, 1206).fuse(onscreen(box(-16, -8.5, -38, 38, -38, 38))).fuse(box(hx + 58, hx + 72, py + 10, py + 30, 1206, 1222)),
            FRAME, "laser 6 mm tilt bracket with a VESA 75 plate", .3, group="sensor")
    rig.add("E_stop", box(hx + 44, hx + 104, py - 10, py + 50, 980, 1040).fuse(rod(18, (hx + 104, py + 20, 1010), X, 22)), (.80, .12, .10), "buy, latching, wired to cut motors and arc", .3, group="sensor")
    place = lambda s: mount_table(s, slide)                               # hose boom: rides on the arm's carriage, so the hose always comes from above the arm
    G = "carriage"
    rig.add("Hose_post", place(box(-415, -385, 30, 60, -319.9, 900).cut(box(-413, -387, 32, 58, -320, 900)).fuse([box(-415, -172, 10, 80, -319.9, -310), box(-385, -200, 42, 48, -310, -230).cut(rod(120, (-385, 30, -190), Y, 30))])), FRAME, "cut 30x30x2 steel tube, 1220 mm, weld foot", 1.9, group=G)
    rig.add("Hose_boom", place(box(-385, 262, 30, 60, 870, 900).cut(box(-385, 262, 32, 58, 872, 898)).fuse(box(236, 262, 24.5, 34, 838, 900))), FRAME, "cut 30x30x2 steel tube, 647 mm (same tube as the post)", .75, group=G)
    rig.add("Hose_guide", place(guide(250, 850, 1)), DARK, "turned plastic ring, wide mouth", .06, group=G)
    wheel = hose_wheel(V(-330, 0, 862), Y)
    rig.add("Hose_pulley", place(wheel), (.85, .55, .10), "hose wheel (the one used everywhere): 175 mm, 3D print or turned, 12 mm axle", .35, group=G)
    pt = lambda x, y, z: V(slide - y, ARM_Y + x, TH + arm.SHOULDER_H + z)  # a point in the boom's frame, as place() moves shapes
    rig.parts["Hose_pulley"]["moving"] = dict(type="spin", centre=list(pt(-330, 0, 862)), axis=[-1, 0, 0], drive="hose", ratio=10.0)
    rig.add("Hose_pulley_axle", place(rod(6, (-330, -14, 862), Y, 59).fuse(box(-345, -315, 33, 45, 850, 870))), STEEL, "12 mm axle in a laser 6 mm bracket under the boom", .12, group=G)
    arc = [(250 - 100 * (1 - math.cos(t * math.pi / 12)), 0, 862 + 100 * math.sin(t * math.pi / 12)) for t in range(7)]
    back = [(-330 - 100 * math.sin(t * math.pi / 12), 0, 862 + 100 * math.cos(t * math.pi / 12)) for t in range(7)]
    # Hose: guide -> top wheel -> down to the weighted take-up wheel -> up into the wire feeder, which rides on the carriage, outlet down.
    # As the arm reaches out the physics pulls up to 0.8 m of hose through the guide; the take-up wheel rises half that and gives it.
    zl, zf, rd = -80.0, 470.0, HOSE_R                                    # take-up wheel centre at its lowest, underside of the feeder (boom frame)
    rig.add("Hose_feed", hose_path([(q.x, q.y, q.z) for q in [pt(*q) for q in arc + back]]), RUBBER, "torch hose, 3 m in all: feeder, take-up wheel, top wheel, guide, torch", .6, group=G)
    dl = [pt(-430, rd - rd * math.cos(t * math.pi / 12), zl - rd * math.sin(t * math.pi / 12)) for t in range(13)]
    dl = [pt(-430, 0, 862)] + dl + [pt(-430, 2 * rd, zf)]
    rig.add("Hose_dancer_loop", hose_path([(q.x, q.y, q.z) for q in dl]), RUBBER, "same hose, down round the take-up wheel and up into the feeder", .05, group=G)
    rig.parts["Hose_dancer_loop"]["moving"] = dict(type="hose_loop", a=list(pt(-430, 0, 862)), b=list(pt(-430, 2 * rd, zf)), dancer=list(pt(-430, rd, zl)), rd=rd, u=[-1, 0, 0], drive="hose", rise=0.5)
    dancer = hose_wheel(V(-430, rd, zl), X).fuse([box(*sorted((-430 + e * 14, -430 + e * 18)), rd - 8, rd + 8, zl - 150, zl + 8) for e in (-1, 1)] + [box(-452, -408, rd - 30, rd + 30, zl - 150, zl - 120), rod(6, (-448, rd, zl), X, 36)])
    rig.add("Hose_dancer", place(dancer), (.85, .55, .10), WEIGHT, 2.35, group=G)
    rig.parts["Hose_dancer"]["moving"] = dict(type="dancer", centre=list(pt(-430, rd, zl)), at=list(pt(-430, rd, zl)), axis=[0, 1, 0], drive="hose", ratio=1000 / rd, rise=0.5)
    rig.add("Wire_feeder", place(box(-500, -360, 2 * rd - 90, 2 * rd + 90, zf, zf + 260)), (.12, .45, .30), "buy, separate wire feeder with 5 kg spool (same as the overhead rig), outlet down", 9, group=G)
    rig.add("Wire_feeder_bracket", place(box(-506, -354, 2 * rd - 96, 2 * rd + 96, zf - 6, zf).cut(rod(14, (-430, 2 * rd, zf - 7), Z, 8))
            .fuse(box(-415, -385, 60, 2 * rd - 96, zf - 36, zf - 6).cut(box(-413, -387, 60, 2 * rd - 96, zf - 34, zf - 8)))), FRAME,
            "laser 6 mm plate on a 30x30x2 arm welded to the post (same tube), hole for the hose", .9, group=G)
    # power, gas and feeder control: down the post, through a cable chain behind the table, into the machine underneath
    yc = 2 * rd + 106                                                   # clear of the feeder plate
    foot = [(-430, yc - 75 * (1 - math.cos(t * math.pi / 12)), -265 - 75 * math.sin(t * math.pi / 12)) for t in range(7)]
    down = [pt(-430, 2 * rd + 90, zf + 130), pt(-430, yc, zf + 130)] + [pt(*q) for q in foot]
    rig.add("Feeder_cable", hose_path([(q.x, q.y, q.z) for q in down], 8), RUBBER, "power, gas and control to the feeder, clipped down the post", .3, group=G)
    M = down[-1]
    F = V(GROMMET[0] + 50, M.y, M.z - 150)
    chain(rig, "Cable_chain", F, M, X, -Z, 75, 770, "table", G, "slide_x")
    rig.add("Cable_chain_tray", box(-560, 620, F.y - 20, F.y + 20, F.z - 22, F.z - 15).fuse([box(e * 550 - 15, e * 550 + 15, F.y - 20, -TW / 2 + 28.5, F.z - 35, F.z - 15) for e in (-1, 1)])
            .cut(box(GROMMET[0] - 25, F.x - 25, F.y - 18, F.y + 18, F.z - 40, F.z - 10)), FRAME, "bent 1.5 mm steel tray on two laser brackets, a slot where the cable drops out")
    G0 = V(*GROMMET)
    rig.add("Cable_to_machine", hose_path([(F.x, F.y, F.z), (F.x - 40, F.y, F.z), (G0.x, F.y, F.z - 40), (G0.x, F.y, G0.z + 40), (G0.x, F.y + 40, G0.z), (G0.x, G0.y, G0.z), (G0.x, G0.y + 84, G0.z)], 8), RUBBER, "same cable, into the machine", .3)
    return rig, place


def mount_table(s, slide):
    s.rotate(V(0, 0, 0), Z, 90)
    s.translate(V(slide, ARM_Y, TH + arm.SHOULDER_H))
    return s


def overhead(slide=(0.0, 0.0), j1=0.0):
    rig = Rig()
    machines(rig, table(rig))
    sx0, sy0 = slide
    hx, hy, L, G = FX / 2, FY / 2, LEG, "frame"
    face = TH + HANG + arm.SHOULDER_H                                    # underside of the carriage plate
    plate, block, B = 12.0, 30.0, 60.0
    zb = face + plate + block                                            # underside of the bridge beams
    zx = zb - block                                                      # top of the long beams, X rails sit on it
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        px, py = (hx - L if sx > 0 else -hx), (hy - L if sy > 0 else -hy)
        rig.add("Post_%d" % i, tube("z", zx - L - 40, L, LT, px, py, 40), FRAME, "cut 80x80x4 steel tube, %d mm" % (zx - L - 40), group=G)
        rig.add("Post_foot_%d" % i, rod(55, (px + L / 2, py + L / 2, 0), Z, 14).fuse([rod(12, (px + L / 2, py + L / 2, 14), Z, 60), box(px, px + L, py, py + L, 32, 40)]), STEEL, "buy M24 levelling foot, bolt to floor", 1.4, group=G)
    g = 260.0                                                            # corner plates turn the posts into a stiff portal
    for s in (-1, 1):
        rig.add("Long_beam%+d" % s, tube("x", FX, L, LT, -hx, hy - L if s > 0 else -hy, zx - L), FRAME, "cut 80x80x4 steel tube, %d mm, top face milled for the rail" % FX, group=G)
        rig.add("End_beam%+d" % s, tube("y", FY - 2 * L, L, LT, hx - L if s > 0 else -hx, -hy + L, zx - L), FRAME, "cut 80x80x4 steel tube, %d mm" % (FY - 2 * L), group=G)
        rig.add("X_belt_end%+d" % s, Part.makeCompound([box(e * (hx - 14) - 6, e * (hx - 14) + 6, s * (hy - 68) - 10, s * (hy - 68) + 10, zx, zx + 108) for e in (-1, 1)]), STEEL, "laser 6 mm belt clamps, welded to the long beam", .6, group=G)
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (1, 1), (-1, 1))):
        ox, y0, zt = sx * (hx - L), (sy * hy if sy > 0 else sy * hy - 6), zx - L
        for tag, pts, d, strip in (("front", [V(ox, y0, zt), V(ox - sx * g, y0, zt), V(ox, y0, zt - g)], V(0, 6, 0), [box(*sorted((ox, ox + sx * 60)), y0, y0 + 6, zt - g, zt), box(*sorted((ox, ox - sx * g)), y0, y0 + 6, zt, zt + 60)]),
                                   ("side", [V(sx * hx if sx > 0 else sx * hx - 6, sy * (hy - L), zt)] + [V(sx * hx if sx > 0 else sx * hx - 6, sy * (hy - L) - sy * p, zt - q) for p, q in ((g, 0), (0, g))], V(6, 0, 0),
                                    [box(sx * hx if sx > 0 else sx * hx - 6, (sx * hx if sx > 0 else sx * hx - 6) + 6, *sorted((sy * (hy - L), sy * hy)), zt - g, zt), box(sx * hx if sx > 0 else sx * hx - 6, (sx * hx if sx > 0 else sx * hx - 6) + 6, *sorted((sy * (hy - L), sy * (hy - L - g))), zt, zt + 60)])):
            rig.add("Corner_plate_%s%d" % (tag, i), Part.Face(Part.makePolygon(pts + pts[:1])).extrude(d).fuse(strip), FRAME, "laser 6 mm steel", group=G)
    slide_pair(rig, "x", sx0, 0, hy - L / 2, zx, 110, 1440, G, "bridge", "X")
    W = FY - 2 * 20                                                      # bridge: two beams across, joined by end plates on the X blocks
    for s in (-1, 1):
        rig.add("Bridge_beam%+d" % s, tube("y", W, B, 4, sx0 + s * 115 - B / 2, -W / 2, zb), FRAME, "cut 60x60x4 steel tube, %d mm" % W, group="bridge")
        rig.add("Bridge_end%+d" % s, box(sx0 - 150, sx0 + 150, *sorted((s * (W / 2 - 100), s * W / 2)), zb + B, zb + B + 8), FRAME, "laser 8 mm steel", group="bridge")
        rig.add("X_clamp%+d" % s, box(sx0 - 28, sx0 + 28, s * (hy - L / 2) - 19, s * (hy - L / 2) + 19, zx + 5, zx + 29).cut(box(sx0 - 28, sx0 + 28, s * (hy - L / 2) - 10.5, s * (hy - L / 2) + 10.5, zx, zx + 18.5)), (.80, .12, .10), "buy, HGR20 rail clamp, spring closed", .5, group="bridge")
    zs = zb + B + 47.5                                                    # shaft height: pulleys 34 mm above the belt line
    rig.add("X_motor_RS00", rod(28.5, (sx0, -W / 2 + 130, zs), Y, 51), DARK, "buy", .31, group="bridge")
    rig.add("X_shaft", rod(8, (sx0, -W / 2 + 25, zs), Y, 105).fuse(rod(8, (sx0, -W / 2 + 181, zs), Y, W - 206)), STEEL, "16 mm shaft: one motor drives both sides, so the bridge stays square", group="bridge")
    for s in (-1, 1):
        o = V(sx0, s * (hy - 68), zs - 34)
        cheek = lambda c: Part.makeCompound([box(c.x - 10, c.x + 10, *sorted((c.y + e * 9.5, c.y + e * 12.5)), zb + B + 8, c.z + 10) for e in (-1, 1)] + [rod(2.5, (c.x, c.y - 12.5, c.z), Y, 25)])
        omega_drive(rig, "X%+d" % s, (o, X, Z, Y), 32, "bridge", "slide_x", cheek)
        belt_run(rig, "X%+d" % s, (-hx + 20 - sx0, hx - 20 - sx0), (o, X, Z, Y), 32, G, "slide_x")
    slide_pair(rig, "y", sy0, sx0, 115, zb, -100, 720, "bridge", "carriage", "Y")
    place = lambda q: mount_overhead(q, slide)
    pl = box(sx0 - 190, sx0 + 190, sy0 - 165, sy0 + 165, face, face + plate).cut([rod(4.2, (p, q, face), Z, plate) for p, q in arm_feet(place)])
    rig.add("Carriage_plate", pl, ALU, "laser 12 mm aluminium, M10 taps", dens=AL, group="carriage")
    rig.add("Y_motor_RS00", rod(28.5, (sx0, sy0, face + plate), Z, 51), DARK, "buy", .31, group="carriage")
    o = V(sx0 + 34, sy0, face + plate + 64.5)                            # Y belt: fixed to the bridge, pulley on top of the Y motor
    omega_drive(rig, "Y", (o, Y, -X, Z), 32, "carriage", "slide_y", lambda c: rod(3, (c.x, c.y, face + plate), Z, c.z + 9 - face - plate))
    belt_run(rig, "Y", (-372 - sy0, 372 - sy0), (o, Y, -X, Z), 32, "bridge", "slide_y")
    for e in (-1, 1):
        rig.add("Y_belt_end%+d" % e, box(sx0 + 26, sx0 + 42, *sorted((e * 372, e * 392)), o.z - 10, zb + B), STEEL, "laser 6 mm belt clamp under the bridge end plate", .2, group="bridge")
    rig.add("Y_clamp", box(sx0 + 96, sx0 + 134, sy0 - 28, sy0 + 28, zb - 29, zb - 5).cut(box(sx0 + 104.5, sx0 + 125.5, sy0 - 28, sy0 + 28, zb - 18.5, zb)), (.80, .12, .10), "buy, HGR20 rail clamp, spring closed", .5, group="carriage")
    hose_ring(rig, place, j1)
    # power, gas and wire-feed control cable: wire feeder on the mast -> chain on the bridge -> chain along the frame -> post -> floor -> machine
    # chain on the bridge beam away from the hose loop; the feeder cable runs under the feeder arm and down the mast into it
    y, fx, lz = elbow(14, 12, ENTRY, -1, -1)[1].y, elbow(14, 12, ENTRY, -1, -1)[1].x + 4 * HOSE_R + HOSE_R, lambda h: TH + HANG - h
    My = V(sx0 - 115, sy0 - (y + 73), zb + B + 160)
    Fy = V(sx0 - 115, -60, zb + B + 20)
    chain(rig, "Cable_chain_Y", Fy, My, Y, -Z, 75, 560, "bridge", "carriage", "slide_y")
    rig.add("Cable_chain_Y_tray", box(sx0 - 135, sx0 - 95, -370, 300, zb + B, zb + B + 5), FRAME, "bent 1.5 mm steel tray on the bridge beam", .9, group="bridge")
    under = lz(FEEDER_TOP - 290)
    drop = [(fx + 75, y + 85, lz(FEEDER_TOP - 240)), (fx + 75, y + 85, under), (-20, y + 85, under), (-50, y + 73, under), (-50, y + 73, lz(My.z + 60)), (-115, y + 73, lz(My.z + 30)), (-115, y + 73, lz(My.z))]
    rig.add("Cable_feeder_drop", place(hose_path(drop, 8)), RUBBER, "feeder cable: under the feeder arm, down the mast, into the chain", .15, group="carriage")
    Mx = V(sx0, -hy - 30, zx + 60)
    Fx = V(0, -hy - 30, zx - 90)
    chain(rig, "Cable_chain_X", Fx, Mx, X, -Z, 75, 680, G, "bridge", "slide_x")
    rig.add("Cable_bridge_run", hose_path([(Fy.x, Fy.y, Fy.z), (Fy.x, -380, Fy.z + 25), (Fy.x, -hy + 10, zb + B + 45), (Mx.x + 40, Mx.y, Mx.z + 30), (Mx.x, Mx.y, Mx.z)], 8), RUBBER, "cable along the bridge to the frame chain", .3, group="bridge")
    rig.add("Cable_chain_X_tray", box(-hx + L, hx - L, Fx.y - 22, Fx.y + 22, Fx.z - 20, Fx.z - 14).fuse([box(e * 400 - 10, e * 400 + 10, Fx.y - 22, -hy, Fx.z - 34, Fx.z - 14) for e in (-1, 1)] + [box(e * 400 - 10, e * 400 + 10, -hy - 6, -hy, Fx.z - 34, Fx.z + 30) for e in (-1, 1)]), FRAME, "bent 1.5 mm steel tray on two brackets off the long beam, clear of the corner plates", 1.6, group=G)
    g = V(*GROMMET)
    cy = -hy - 22                                                        # clipped outside the corner plates and the post's floor foot
    rig.add("Cable_to_machine", hose_path([(Fx.x, Fx.y, Fx.z), (Fx.x - 60, cy, zx - 40), (-hx + L / 2, cy, zx - 40), (-hx + L / 2, cy, 40), (-hx + L + 60, cy, 12), (g.x, cy, 12), (g.x, -TW / 2 - 20, 12), (g.x, -TW / 2 - 20, g.z - 40), (g.x, g.y, g.z), (g.x, g.y + 84, g.z)], 8), RUBBER, "power, gas and control, clipped along the beam and down the post, under a floor cover, into the machine", 1.5, group=G)
    rig.add("Cable_floor_cover", box(-hx + 100, g.x + 30, cy - 25, cy + 25, 0, 22).fuse(box(g.x - 25, g.x + 25, cy - 25, -TW / 2 - 5, 0, 22)), (.85, .75, .10), "buy, rubber floor cable cover", 1.2, group=G)
    return rig, place


def mount_overhead(s, slide):
    if isinstance(s, V):                                                  # a point
        return V(s.x + slide[0], -s.y + slide[1], -s.z + TH + HANG)
    s.rotate(V(0, 0, 0), X, 180)
    s.translate(V(slide[0], slide[1], TH + HANG))
    return s


def arm_parts(place, pose):
    for n, p in arm.parts.items():
        yield n, place(arm.posed(p["shape"], p["link"], pose)), p


POSES = dict(mobile=arm.POSE, overhead=dict(arm.POSE, J4=30, J5=135, J6=45))


def build(kind):
    rig, place = mobile() if kind == "mobile" else overhead()
    doc = App.newDocument("Flux_%s_rig" % kind)
    groups = {}
    def put(name, shape, colour, group):
        o = doc.addObject("Part::Feature", name)
        o.Shape = shape
        if App.GuiUp:
            if group not in groups:
                groups[group] = doc.addObject("App::DocumentObjectGroup", "Group_" + group)
            o.ViewObject.ShapeColor = colour
            groups[group].addObject(o)
    for n, p in rig.parts.items():
        put(n, p["shape"], p["colour"], p["group"])
    for n, s, p in arm_parts(place, POSES[kind]):
        put(n, s, p["colour"], "arm_" + p["link"])
    doc.recompute()
    return doc


def save_all(folder):
    """Build both rigs, check every solid, save FreeCAD and STEP files and the parts list."""
    import csv
    import Import
    rows, report = [], []
    for k in ("mobile", "overhead"):
        d = build(k)
        bad = [o.Name for o in d.Objects if hasattr(o, "Shape") and not o.Shape.isNull() and not o.Shape.isValid()]
        d.saveAs(os.path.join(folder, "Flux_%s_rig.FCStd" % k))
        Import.export([o for o in d.Objects if o.TypeId == "Part::Feature"], os.path.join(folder, "Flux_%s_rig.step" % k))
        rig = (mobile() if k == "mobile" else overhead())[0]
        rows += [[k, n, p["how"], "%.2f" % p["mass"]] for n, p in rig.parts.items()]
        report.append("%s: %d parts, invalid shapes: %s" % (k, sum(o.TypeId == "Part::Feature" for o in d.Objects), bad or "none"))
    with open(os.path.join(folder, "rig_parts_list.csv"), "w", newline="") as f:
        csv.writer(f).writerows([["Rig", "Part", "How it is made", "Mass (kg)"]] + rows)
    with open(os.path.join(folder, "check.txt"), "w") as f:
        f.write("\n".join(report))
    print("\n".join(report))


if __name__ == "__main__":
    for k in ("mobile", "overhead"):
        d = build(k)
        if App.GuiUp:
            import FreeCADGui as Gui
            Gui.ActiveDocument.ActiveView.viewIsometric()
            Gui.SendMsgToActiveView("ViewFit")
        print("Built", k, "rig,", len(d.Objects), "objects")
