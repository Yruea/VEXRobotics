"""Draws the Override robot in Autodesk Fusion: 6-wheel tank drive, side-roller intake, chain-bar lift, full wiring.

update(design) edits the design that is already open: it draws the parts that are missing or named, then moves every
part to its place in layout.py. An empty design gets the whole robot. Units: inches, X right, Y forward, Z up.
"""
import math
import os
import sys
from types import SimpleNamespace
import adsk.core, adsk.fusion

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.modules.pop("layout", None)         # Fusion keeps modules between runs
import layout as L
from layout import *

IN = 2.54
F = adsk.fusion.FeatureOperations
P3 = adsk.core.Point3D.create
V3 = adsk.core.Vector3D.create
val = adsk.core.ValueInput.createByReal
HOLE = 0.182                            # square hole in the metal
GEAR, WHEEL = (6.125, 6.625), (6.8, 7.8)    # |x| of the gear line and of the wheels
HEX = [(0.1443 * math.cos(math.radians(60 * k + 30)), 0.1443 * math.sin(math.radians(60 * k + 30))) for k in range(6)]


def matrix(o, x, y, z):
    """Transform that puts a part at o with its own x, y, z axes along the given directions."""
    m = adsk.core.Matrix3D.create()
    m.setWithCoordinateSystem(P3(*(v * IN for v in o)), V3(*x), V3(*y), V3(*z))
    return m


def canonical(name):
    """Fusion adds " (1)" when a deleted part still holds the name."""
    return name[:-4] if name.endswith(" (1)") else name


def helpers(app, design):
    root = design.rootComponent
    lib = next(l for l in app.materialLibraries if l.name == "Fusion Appearance Library")
    look = {k: lib.appearances.itemByName(n) for k, n in dict(
        alu="Aluminum - Satin", steel="Stainless Steel - Satin", black="Plastic - Matte (Black)", gloss="Plastic - Glossy (Black)",
        blue="Plastic - Matte (Blue)", gray="Plastic - Matte (Gray)", green="Plastic - Glossy (Green)", white="Plastic - Matte (White)",
        yellow="Plastic - Glossy (Yellow)", red="Plastic - Glossy (Red)", redalu="Aluminum - Anodized Glossy (Red)", brass="Brass - Polished",
        screen="Glass - Heavy Color (Blue)", led="LED (Red)", rubber="Rubber - Hard").items()}
    comps = {canonical(o.component.name): o.component for o in root.occurrences}

    def comp(name):
        """An empty part of this name. An older one steps aside for update() to remove: clearing its features takes minutes."""
        if name in comps:
            comps[name].name = "old " + name
        c = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
        c.name = name
        comps[name] = c
        return c

    def extrude(c, prof, z0, z1, op=F.NewBodyFeatureOperation, body=None):
        e = c.features.extrudeFeatures.createInput(prof, op)
        e.startExtent = adsk.fusion.OffsetStartDefinition.create(val(z0 * IN))
        e.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(val((z1 - z0) * IN)), adsk.fusion.ExtentDirections.PositiveExtentDirection)
        if body:
            e.participantBodies = [body]
        return c.features.extrudeFeatures.add(e)

    def solid(c, name, colour, z0, z1, pts=None, circles=(), op=F.NewBodyFeatureOperation, body=None):
        """Extrude a polygon, or circles (x, y, r), drawn in the part's XY plane."""
        s = c.sketches.add(c.xYConstructionPlane)
        s.isComputeDeferred = True
        if pts:
            p = [P3(a * IN, b * IN, 0) for a, b in pts]
            first = prev = s.sketchCurves.sketchLines.addByTwoPoints(p[0], p[1])
            for q in p[2:]:
                prev = s.sketchCurves.sketchLines.addByTwoPoints(prev.endSketchPoint, q)
            s.sketchCurves.sketchLines.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
        for a, b, r in circles:
            s.sketchCurves.sketchCircles.addByCenterRadius(P3(a * IN, b * IN, 0), r * IN)
        s.isComputeDeferred = False
        profs = adsk.core.ObjectCollection.create()
        # polygon with circles = plate with holes: only the profile that owns the inner loops
        items = list(s.profiles)
        for q in ([max(items, key=lambda q: q.profileLoops.count)] if pts and circles else items):
            profs.add(q)
        f = extrude(c, profs, z0, z1, op, body)
        if op == F.NewBodyFeatureOperation:
            for b in f.bodies:
                b.name, b.appearance = name, look[colour]
        return f

    def box(c, name, colour, x0, x1, y0, y1, z0, z1, **k):
        return solid(c, name, colour, z0, z1, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], **k)

    def ring(c, name, colour, r1, r0, z0, z1, x=0, y=0):
        body = solid(c, name, colour, z0, z1, circles=[(x, y, r1)]).bodies.item(0)
        solid(c, name, colour, z0, z1, circles=[(x, y, r0)], op=F.CutFeatureOperation, body=body)
        return body

    def rects(c, colour, z0, z1, boxes, name="", op=F.NewBodyFeatureOperation, body=None):
        """Many rectangles (x0, x1, y0, y1) in one extrude."""
        s = c.sketches.add(c.xYConstructionPlane)
        for x0, x1, y0, y1 in boxes:
            s.sketchCurves.sketchLines.addTwoPointRectangle(P3(x0 * IN, y0 * IN, 0), P3(x1 * IN, y1 * IN, 0))
        profs = adsk.core.ObjectCollection.create()
        for q in s.profiles:
            profs.add(q)
        f = extrude(c, profs, z0, z1, op, body)
        if op == F.NewBodyFeatureOperation:
            for b in f.bodies:
                b.name, b.appearance = name, look[colour]
        return f

    def polys(c, colour, z0, z1, shapes, name):
        """Many separate closed polygons in one extrude."""
        s = c.sketches.add(c.xYConstructionPlane)
        s.isComputeDeferred = True
        for pts in shapes:
            p = [P3(a * IN, b * IN, 0) for a, b in pts]
            first = prev = s.sketchCurves.sketchLines.addByTwoPoints(p[0], p[1])
            for q in p[2:]:
                prev = s.sketchCurves.sketchLines.addByTwoPoints(prev.endSketchPoint, q)
            s.sketchCurves.sketchLines.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
        s.isComputeDeferred = False
        profs = adsk.core.ObjectCollection.create()
        for q in s.profiles:
            profs.add(q)
        for b in extrude(c, profs, z0, z1).bodies:
            b.name, b.appearance = name, look[colour]

    def rbox(c, name, colour, x0, x1, y0, y1, z0, z1, r, top=0.0):
        """Box with rounded upright edges, and a chamfer round its top face if asked."""
        b = box(c, name, colour, x0, x1, y0, y1, z0, z1).bodies.item(0)
        col = adsk.core.ObjectCollection.create()
        for e in b.edges:
            if abs(e.startVertex.geometry.z - e.endVertex.geometry.z) > 1e-4:
                col.add(e)
        i = c.features.filletFeatures.createInput()
        i.addConstantRadiusEdgeSet(col, val(r * IN), False)
        c.features.filletFeatures.add(i)
        if top:
            face = max(b.faces, key=lambda f: f.pointOnFace.z if abs(f.boundingBox.maxPoint.z - f.boundingBox.minPoint.z) < 1e-4 else -1e9)
            col = adsk.core.ObjectCollection.create()
            for e in face.edges:
                col.add(e)
            i = c.features.chamferFeatures.createInput2()
            i.chamferEdgeSets.addEqualDistanceChamferEdgeSet(col, val(top * IN), False)
            c.features.chamferFeatures.add(i)
        return b

    def pipe(c, name, colour, pts, dia):
        """Round cable or tube along a smooth curve through the points."""
        s = c.sketches.add(c.xYConstructionPlane)
        col = adsk.core.ObjectCollection.create()
        for x, y, z in pts:
            col.add(P3(x * IN, y * IN, z * IN))
        curve = s.sketchCurves.sketchFittedSplines.add(col)
        i = c.features.pipeFeatures.createInput(c.features.createPath(curve, False), F.NewBodyFeatureOperation)
        i.sectionSize = val(dia * IN)
        b = c.features.pipeFeatures.add(i).bodies.item(0)
        b.name, b.appearance = name, look[colour]
        return curve.length / IN

    def pattern(c, feats, axes):
        col = adsk.core.ObjectCollection.create()
        for f in feats:
            col.add(f)
        # Fusion picks its own second direction when none is given, so always set one
        (a1, n1, d1), (a2, n2, d2) = (axes + [(c.xConstructionAxis, 1, PITCH)])[:2]
        i = c.features.rectangularPatternFeatures.createInput(col, a1, val(n1), val(d1 * IN), adsk.fusion.PatternDistanceType.SpacingPatternDistanceType)
        i.setDirectionTwo(a2, val(n2), val(d2 * IN))
        i.patternComputeOption = adsk.fusion.PatternComputeOptions.AdjustPatternCompute
        c.features.rectangularPatternFeatures.add(i)

    def channel(name, n, angle=False, drilled=()):
        """Perforated bar along local Y: web on Z 0..T, flanges up to 0.5. angle = 1x1 L, else 1x2x1 C."""
        c = comp(name)
        half, w = n * PITCH / 2, 0.25 if angle else 0.5
        body = box(c, "Bar", "alu", -w, w, -half, half, 0, 0.5).bodies.item(0)
        box(c, "", "alu", -w + T, w if angle else w - T, -half, half, T, 0.5, op=F.CutFeatureOperation, body=body)
        h, y0, x0 = HOLE / 2, -half + PITCH / 2, 0.0 if angle else -0.25
        web = box(c, "", "alu", x0 - h, x0 + h, y0 - h, y0 + h, 0, T, op=F.CutFeatureOperation, body=body)
        axes = [(c.yConstructionAxis, n, PITCH)]
        pattern(c, [web], axes if angle else axes + [(c.xConstructionAxis, 2, PITCH)])
        s = c.sketches.add(c.yZConstructionPlane)
        a, b = (s.modelToSketchSpace(P3(0, (y0 + k) * IN, (0.25 + k) * IN)) for k in (-h, h))
        s.sketchCurves.sketchLines.addTwoPointRectangle(a, b)
        e = c.features.extrudeFeatures.createInput(s.profiles.item(0), F.CutFeatureOperation)
        e.setSymmetricExtent(val(2 * IN), True)
        e.participantBodies = [body]
        pattern(c, [c.features.extrudeFeatures.add(e)], axes)
        if drilled:     # (x, y, r)
            solid(c, "", "alu", 0, T, circles=drilled, op=F.CutFeatureOperation, body=body)

    def gear(name, n, tooth_at_0, bore, z=GEAR, holes=()):
        """holes = (count, radius of their circle, hole radius)"""
        c, m = comp(name), 1 / 24
        r, pts = n * m / 2, []
        flank = math.tan(math.radians(20))
        for i in range(n):
            a = 2 * math.pi * (i + (0 if tooth_at_0 else 0.5)) / n
            tip, foot = (0.7854 * 0.93 - flank) * m, (0.7854 * 0.93 + 1.25 * flank) * m
            for rad, off in ((r - 1.25 * m, -foot), (r + m, -tip), (r + m, tip), (r - 1.25 * m, foot)):
                t = a + off / rad
                pts.append((rad * math.cos(t), rad * math.sin(t)))
        body = solid(c, f"{n}T gear", "green", *z, pts=pts).bodies.item(0)
        cuts = [(0, 0, bore)]
        if holes:
            k, rc, rh = holes
            cuts += [(rc * math.cos(2 * math.pi * i / k), rc * math.sin(2 * math.pi * i / k), rh) for i in range(k)]
        solid(c, "", "green", *z, circles=cuts, op=F.CutFeatureOperation, body=body)

    return SimpleNamespace(**{k: v for k, v in locals().items() if k not in ("app", "design")})


PARTS = {}


def part(*names):
    def keep(fn):
        for n in names:
            PARTS[n] = fn
        return fn
    return keep


# ---- structure. Anything on an axle is drawn with local Z = distance from the robot's centre plane.
@part(RAIL)
def _(h, name):
    # 36T gears sit 1.75 in from the 48T, half way between holes: shaft and motor screws
    h.channel(name, 33, drilled=[(-0.25, sg * g + o, r) for sg in (1, -1) for g in (1.75, 5.25) for o, r in ((0, 0.095), (0.5, 0.085), (-0.5, 0.085))])


@part(CROSS, REAR, BRIDGE)
def _(h, name):
    h.channel(name, {CROSS: 34, REAR: 24, BRIDGE: 6}[name])


@part(MID, "Angle 1x1x12 (pocket guide)", "Angle 1x1x8 (guide support)")
def _(h, name):
    h.channel(name, {MID: 24}.get(name) or (12 if "12" in name else 8), angle=True)


@part(BEAM[1], BEAM[-1])
def _(h, name):
    s = 1 if "right" in name else -1
    h.channel(name, 13, drilled=[(0.25, s * (ROLL_X - 5.25), 0.1875)])


@part(ARM_R, ARM_L)
def _(h, name):
    x = -0.25 if "right" in name else 0.25
    h.channel(name, 16, drilled=[(x, -3.75, 0.1875), (x, -3.75 + ARM, 0.1875)])


@part(TOGGLE_BAR[1], TOGGLE_BAR[-1])
def _(h, name):
    """Bolted across the open side of the arm. The rubber face drags the Toggle round as the robot backs away."""
    h.channel(name, 9)
    c, out = h.comps[name], 1 if "right" in name else -1       # local Y towards the bar's far end
    h.box(c, "Anti-slip mat", "rubber", -0.56, -0.5, *sorted((out * (TOGGLE_NEAR - 2), out * (TOGGLE_FAR - 2))), 0, 0.5)
    for x in (-0.25, 0.25):
        h.ring(c, "Nylon spacer", "white", 0.17, 0.085, -0.4375, 0, x, -2 * out)
        h.solid(c, "Screw 8-32", "steel", -0.64, T, circles=[(x, -2 * out, 0.08)])
        h.solid(c, "Screw head 8-32", "steel", T, T + 0.1, circles=[(x, -2 * out, 0.15)])
        h.ring(c, "Nut", "steel", 0.17, 0.082, -0.62, -0.5, x, -2 * out)


@part(TOWER)
def _(h, name):
    h.channel(name, 16)
    c = h.comps[name]
    s = c.sketches.add(c.yZConstructionPlane)
    s.sketchCurves.sketchCircles.addByCenterRadius(s.modelToSketchSpace(P3(0, 3.25 * IN, 0.25 * IN)), 0.1875 * IN)
    e = c.features.extrudeFeatures.createInput(s.profiles.item(0), F.CutFeatureOperation)
    e.setSymmetricExtent(val(2 * IN), True)
    c.features.extrudeFeatures.add(e)


@part(BRACE)
def _(h, name):
    h.solid(h.comp(name), "Bar", "alu", 0, T, [(-0.25, -3.9), (-0.1, -4.13), (0.1, -4.13), (0.25, -3.9), (0.25, 3.9), (0.1, 4.13), (-0.1, 4.13), (-0.25, 3.9)],
            [(0, -4 + 0.5 * i, 0.085) for i in range(17)])


@part(GUSSET)
def _(h, name):
    c = h.comp(name)
    h.box(c, "Foot", "alu", 6.625, 7.125, -0.25, 0.25, 0, T)
    h.box(c, "Upright", "alu", 6.625, 6.6875, -0.25, 0.25, T, 0.65)


@part("Deck plate 5x17")
def _(h, name):
    holes = [(-1 + 0.5 * i, -4 + 0.5 * j, 0.09) for i in range(5) for j in (0, 1, 15, 16)]
    h.solid(h.comp(name), "Plate", "alu", 0, T, [(-1.25, -4.25), (1.25, -4.25), (1.25, 4.25), (-1.25, 4.25)], holes)


@part("Boost motor plate")
def _(h, name):
    holes = [(0, 0, 0.095), (0, 2, 0.095), (-0.5, 2, 0.085), (0.5, 2, 0.085)] + [(x, z, 0.085) for x in (-1.25, 1.25) for z in (0, 0.5)]
    h.solid(h.comp(name), "Plate", "alu", BOOST_FACE, BOOST_FACE + T, [(-1.5, -0.2), (1.5, -0.2), (1.5, 0.75), (0.75, 1.5), (0.75, 2.4), (-0.75, 2.4), (-0.75, 1.5), (-1.5, 0.75)], holes)


@part("Standoff 1.0", "Standoff 1.5", "Standoff 2.5", "Standoff 4.0 (arm stop)")
def _(h, name):
    c = h.comp(name)
    n = float(name.split()[1])
    h.solid(c, "Standoff", "steel", 0, n, HEX)
    if n == 1.5:
        h.solid(c, "Screw head 8-32", "steel", -T - 0.08, -T, circles=[(0, 0, 0.155)])


@part("Screw head 8-32")
def _(h, name):
    c = h.comp(name)
    b = h.solid(c, "Button head", "steel", 0, 0.08, circles=[(0, 0, 0.155)]).bodies.item(0)
    h.solid(c, "", "steel", 0.03, 0.08, [(0.5 * x, 0.5 * y) for x, y in HEX], op=F.CutFeatureOperation, body=b)


# ---- drive
@part("HS gear 48T")
def _(h, name):
    h.gear(name, 48, True, 0.09, holes=(6, 0.58, 0.19))


@part("HS gear 36T")
def _(h, name):
    h.gear(name, 36, False, 0.09)


@part("HS gear 24T (boost)")
def _(h, name):
    h.gear(name, 24, False, 0.09, (4.98, 5.44))


@part("HS gear 72T (boost)")
def _(h, name):
    h.gear(name, 72, True, 0.09, (4.98, 5.44), holes=(8, 0.95, 0.24))


@part("Omni wheel 3.25")
def _(h, name):
    c = h.comp(name)
    z0, z1 = WHEEL
    mid = (z0 + z1) / 2
    b = h.ring(c, "Hub", "gray", 1.15, 0.09, z0 + 0.02, z1 - 0.02)
    h.solid(c, "", "gray", z0, z1, circles=[(0.72 * math.cos(math.radians(60 * k)), 0.72 * math.sin(math.radians(60 * k)), 0.25) for k in range(6)], op=F.CutFeatureOperation, body=b)
    h.ring(c, "Roller carrier", "gray", 1.45, 1.15, mid - 0.02, mid + 0.02)
    for row, (zc, turn) in enumerate(((mid - 0.25, 0), (mid + 0.25, 18))):
        pl = c.constructionPlanes.createInput()
        pl.setByOffset(c.xYConstructionPlane, val(zc * IN))
        s = c.sketches.add(c.constructionPlanes.add(pl))
        lines, ax = s.sketchCurves.sketchLines, 1.4
        a, t = math.radians(14), math.radians(turn)
        hx = WHEEL_R * math.sin(a)
        at = lambda x, y: P3((x * math.cos(t) - y * math.sin(t)) * IN, (x * math.sin(t) + y * math.cos(t)) * IN, 0)
        e0, e1 = at(-hx, WHEEL_R * math.cos(a)), at(hx, WHEEL_R * math.cos(a))
        s.sketchCurves.sketchArcs.addByThreePoints(e0, at(0, WHEEL_R), e1)
        axis = lines.addByTwoPoints(at(-hx, ax), at(hx, ax))
        lines.addByTwoPoints(e0, at(-hx, ax))
        lines.addByTwoPoints(e1, at(hx, ax))
        rv = c.features.revolveFeatures.createInput(s.profiles.item(0), axis, F.NewBodyFeatureOperation)
        rv.setAngleExtent(False, val(2 * math.pi))
        b = c.features.revolveFeatures.add(rv).bodies.item(0)
        b.name, b.appearance = "Roller", h.look["black"]
        col = adsk.core.ObjectCollection.create()
        col.add(b)
        cp = c.features.circularPatternFeatures.createInput(col, c.zConstructionAxis)
        cp.quantity = val(10)
        c.features.circularPatternFeatures.add(cp)


@part("Traction wheel 3.25")
def _(h, name):
    c = h.comp(name)
    z0, z1 = WHEEL
    b = h.ring(c, "Hub", "gray", 1.4, 0.09, z0 + 0.02, z1 - 0.02)
    h.solid(c, "", "gray", z0, z1, circles=[(0.85 * math.cos(math.radians(60 * k)), 0.85 * math.sin(math.radians(60 * k)), 0.32) for k in range(6)], op=F.CutFeatureOperation, body=b)
    tread = h.ring(c, "Tread", "rubber", WHEEL_R, 1.4, z0, z1)
    grooves = [(1.68 * math.cos(math.radians(10 * k)), 1.68 * math.sin(math.radians(10 * k)), 0.09) for k in range(36)]
    h.solid(c, "", "rubber", z0, z1, circles=grooves, op=F.CutFeatureOperation, body=tread)


@part("Wheel axle", "Idler axle 48T", "Idler axle 36T")
def _(h, name):
    spacers = {"Wheel axle": [(0.1875, INNER, GEAR[0]), (0.1875, GEAR[1], WHEEL[0]), (0.1875, WHEEL[1], OUTER)],
               "Idler axle 48T": [(0.1875, INNER, GEAR[0]), (0.1875, GEAR[1], OUTER)],
               "Idler axle 36T": [(0.1875, INNER, GEAR[0]), (0.17, GEAR[1], GEAR[1] + 0.1)]}[name]     # jam nut, clear of the wheel
    c = h.comp(name)
    h.solid(c, "Head", "steel", INNER - T - 0.1, INNER - T, circles=[(0, 0, 0.16)])
    h.solid(c, "Screw 8-32", "steel", INNER - T, OUTER + T + 0.16, circles=[(0, 0, 0.082)])
    h.solid(c, "Nut", "steel", OUTER + T, OUTER + T + 0.14, [(1.3 * x, 1.3 * y) for x, y in HEX], [(0, 0, 0.083)])
    for r, a, b in spacers:
        h.ring(c, "Spacer", "white", r, 0.085, a, b)


def shaft(h, name, z0, z1, half=0.0625, collars=(), spacers=(), bearing=None, rings=()):
    """Square shaft along local Z with collars (z0), motor spacers (z0, z1) and a bearing flat (z0)."""
    c = h.comp(name)
    h.box(c, "Shaft", "steel", -half, half, -half, half, z0, z1)
    for z in collars:
        h.ring(c, "Shaft collar", "steel", 0.22, half * 1.45, z, z + 0.2)
    for a, b in rings:                  # thin enough to pass between the rail's lips
        h.ring(c, "Shaft spacer", "white", 0.17, half * 1.45, a, b)
    for a, b in spacers:
        for x in (-0.5, 0.5):
            h.ring(c, "Motor spacer", "white", 0.18, 0.085, a, b, x=x)
    for z in ([] if bearing is None else [bearing]):
        h.solid(c, "Bearing flat", "black", z, z + 0.1, [(-0.75, -0.25), (0.75, -0.25), (0.75, 0.25), (-0.75, 0.25)], [(0, 0, 0.095), (-0.5, 0, 0.08), (0.5, 0, 0.08)])


@part("Motor shaft (drive)", "Boost shaft", "Motor shaft (boost)", "Motor shaft (intake)", "Motor shaft (lift)")
def _(h, name):
    f = BEAM_HI + T
    shaft(h, name, **{
        "Motor shaft (drive)": dict(z0=MOTOR_FACE, z1=GEAR[1] + 0.1, spacers=[(MOTOR_FACE, INNER - T)], bearing=INNER),
        "Boost shaft": dict(z0=BOOST_FACE - 0.12, z1=GEAR[1] + 0.1, rings=[(5.45, INNER - T), (GEAR[1], GEAR[1] + 0.09)], bearing=INNER),
        "Motor shaft (boost)": dict(z0=BOOST_FACE, z1=5.7, collars=[5.47]),
        "Motor shaft (intake)": dict(z0=5.8, z1=f + 0.5, spacers=[(f, f + 0.5)]),
        "Motor shaft (lift)": dict(z0=5.96, z1=7.5),
    }[name])


@part("Lift pivot shaft")
def _(h, name):
    shaft(h, name, 5.15, 7.8, 0.125, collars=(5.2, 7.55))


@part("Wrist shaft")
def _(h, name):
    shaft(h, name, -6.5, 6.3, 0.125, collars=(5.97,))


# ---- V5 electronics. Sizes from the VEX Library, except where marked.
@part(BLUE, GREEN, HALF)
def _(h, name):
    """Shaft along +Z from the mounting face at Z 0, case behind it, Smart Port at +Y with a cable plugged in."""
    c = h.comp(name)
    w, long, short, deep, colour = {BLUE: (1.13, 1.69, 1.13, 1.30, "blue"), GREEN: (1.13, 1.69, 1.13, 1.30, "green"), HALF: (1.125, 1.375, 1.125, 1.0, "black")}[name]
    lid = 0.35 * deep
    h.rbox(c, "Case", "black", -w, w, -short, long, -lid, 0, 0.18)
    h.rbox(c, "Case seam", "gray", -w + 0.04, w - 0.04, -short + 0.04, long - 0.04, -lid - 0.04, -lid, 0.15)
    h.rbox(c, "Cap", "black", -w, w, -short, long, -deep + (0.08 if colour != "black" else 0), -lid - 0.04, 0.18)
    if colour != "black":
        h.solid(c, "Cartridge cap", colour, -deep, -deep + 0.08, circles=[(0, 0, 0.82)])
        h.ring(c, "Cap ring", "black", 0.9, 0.82, -deep + 0.02, -deep + 0.08)
    z = -0.5 * deep
    h.box(c, "Plug", "gloss", -0.16, 0.16, long, long + 0.14, z - 0.13, z + 0.13)
    h.box(c, "Port light", "led", 0.24, 0.34, long, long + 0.01, z - 0.05, z + 0.05)


@part("V5 Brain")
def _(h, name):
    c = h.comp(name)
    used = [v[0] for v in CABLES.values()]
    body = h.rbox(c, "Case", "black", -2.75, 2.75, -2, 2, 0, 0.95, 0.45, top=0.12)
    ports = [(port_x(n) - 0.15, port_x(n) + 0.15, *((1.6, 2.0) if n <= 10 else (-2.0, -1.6))) for n in range(1, 21)]
    h.rects(c, "black", 0.4, 0.7, ports, op=F.CutFeatureOperation, body=body)
    h.rects(c, "black", 0.28, 0.5, [(-2.75, -2.5, 0.96 - 0.24 * k - 0.09, 0.96 - 0.24 * k + 0.09) for k in range(8)], op=F.CutFeatureOperation, body=body)
    h.rects(c, "black", 0.3, 0.6, [(2.4, 2.75, -1.45, -1.15), (2.4, 2.75, 0.75, 1.45)], op=F.CutFeatureOperation, body=body)
    h.rbox(c, "Bezel", "gray", -2.6, 2.6, -1.55, 1.55, 0.95, 1.28, 0.3, top=0.08)
    h.box(c, "Screen", "gloss", -2.1, 1.6, -1.05, 1.05, 1.28, 1.3)
    h.box(c, "Status bar", "blue", -2.1, 1.6, 0.82, 1.05, 1.3, 1.305)
    h.rects(c, "gray", 1.3, 1.305, [(-1.95 + 0.9 * i, -1.2 + 0.9 * i, y, y + 0.65) for i in range(4) for y in (-0.9, -0.05)], "Program tile")
    h.rbox(c, "Power button", "gloss", 2.0, 2.42, -0.21, 0.21, 1.28, 1.3, 0.05)
    h.ring(c, "Power mark", "red", 0.12, 0.085, 1.3, 1.305, x=2.21)
    h.rects(c, "gloss", 0.44, 0.66, [(port_x(n) - 0.13, port_x(n) + 0.13, *((1.62, 2.14) if n <= 10 else (-2.14, -1.62))) for n in range(1, 21) if n in used], "Smart Cable plug")
    h.rects(c, "gloss", 0.3, 0.48, [(-2.88, -2.52, 0.88, 1.04)], "3-wire plug")
    h.rects(c, "gloss", 0.32, 0.58, [(2.42, 2.88, -1.43, -1.17), (2.42, 2.88, 0.78, 1.42)], "Port 21 and battery plugs")


@part("V5 Battery")
def _(h, name):
    c = h.comp(name)
    h.rbox(c, "Pack", "black", -3.155, 3.155, -0.91, 0.91, -1.18, 0, 0.12)
    for x in (-2.0, 2.0):
        h.box(c, "Battery clip", "gray", x - 0.25, x + 0.25, 0.91, 0.99, -1.18, 0)
        h.box(c, "Battery clip", "gray", x - 0.25, x + 0.25, -0.99, -0.91, -1.18, 0)
    h.box(c, "Plug", "gloss", 3.155, 3.28, -0.3, 0.3, -0.75, -0.42)


@part("V5 Inertial Sensor")
def _(h, name):     # shortcut: size read off VEX's photo, not published; measure one before relying on the clearance round it
    c = h.comp(name)
    h.solid(c, "Base", "black", 0, 0.2, [(-0.4, -0.65), (0.4, -0.65), (0.4, 0.5), (-0.4, 0.5)], [(0, 0, 0.09)])
    h.rbox(c, "Port housing", "black", -0.4, 0.4, -0.65, -0.2, 0.2, 0.5, 0.05)
    h.box(c, "Plug", "gloss", -0.13, 0.13, -0.79, -0.65, 0.12, 0.38)
    h.solid(c, "Screw head 8-32", "steel", 0.2, 0.28, circles=[(0, 0, 0.155)])


@part("V5 Rotation Sensor")
def _(h, name):     # shortcut: size estimated, as above
    c = h.comp(name)
    h.solid(c, "Case", "black", 0, 0.55, [(-0.45, -1.1), (0.45, -1.1), (0.45, 0.45), (-0.45, 0.45)], [(0, 0, 0.19)])
    h.box(c, "Plug", "gloss", -0.15, 0.15, -1.24, -1.1, 0.17, 0.43)


@part("V5 Radio")
def _(h, name):     # shortcut: size estimated, as above. Stands on nylon, clear of the metal round it (R14)
    c = h.comp(name)
    for x in (-0.5, 0.5):
        h.solid(c, "Nylon standoff", "white", 0, 1.0, circles=[(x, 0, 0.12)])
    h.rbox(c, "Case", "black", -0.66, 0.75, -0.45, 0.45, 1.0, 1.4, 0.1, top=0.05)
    h.box(c, "Plug", "gloss", -0.79, -0.66, -0.13, 0.13, 1.07, 1.33)
    h.box(c, "Status light", "led", 0.45, 0.6, -0.05, 0.05, 1.4, 1.41)


# ---- air
@part("Air tank 200 mL")
def _(h, name):     # length follows from 200 mL inside a 1.46 in bore (the bore is an estimate)
    c = h.comp(name)
    h.solid(c, "Tube", "redalu", -3.6, 3.6, circles=[(0, 0, 0.78)])
    for z in (-3.95, 3.6):
        h.solid(c, "End cap", "alu", z, z + 0.35, circles=[(0, 0, 0.8)])
    h.solid(c, "Fitting", "red", -4.1, -3.95, circles=[(0, 0, 0.16)])
    h.solid(c, "Valve stem", "brass", 3.95, 4.3, circles=[(0, 0, 0.13)])


@part("Air regulator and gauge")
def _(h, name):
    c = h.comp(name)
    h.box(c, "Bracket", "steel", -0.4, 0.4, -0.25, 0.25, 0, T)
    h.rbox(c, "Body", "white", -0.35, 0.35, -0.35, 0.35, T, 1.0, 0.06)
    h.solid(c, "Knob", "black", 1.0, 1.65, circles=[(0, 0, 0.32)])
    h.box(c, "Inlet fitting", "red", 0.35, 0.48, -0.12, 0.12, 0.68, 0.94)
    h.box(c, "Outlet fitting", "red", -0.12, 0.12, 0.35, 0.53, 0.68, 0.94)
    g = c.sketches.add(c.yZConstructionPlane)
    for r, x0, x1, colour, n in ((0.42, -0.62, -0.35, "gloss", "Gauge"), (0.36, -0.64, -0.62, "white", "Gauge face")):
        s = c.sketches.add(c.yZConstructionPlane)
        s.sketchCurves.sketchCircles.addByCenterRadius(s.modelToSketchSpace(P3(0, 0, 0.55 * IN)), r * IN)
        e = c.features.extrudeFeatures.createInput(s.profiles.item(0), F.NewBodyFeatureOperation)
        e.startExtent = adsk.fusion.OffsetStartDefinition.create(val(x0 * IN))
        e.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(val((x1 - x0) * IN)), adsk.fusion.ExtentDirections.PositiveExtentDirection)
        b = c.features.extrudeFeatures.add(e).bodies.item(0)
        b.name, b.appearance = n, h.look[colour]
    g.deleteMe()


@part("Double-acting solenoid")
def _(h, name):
    c = h.comp(name)
    h.rbox(c, "Manifold", "black", -0.35, 0.35, -0.6, 0.6, 0, 0.65, 0.05)
    h.rbox(c, "Valve", "white", -0.33, 0.33, -0.5, 0.5, 0.65, 1.4, 0.05)
    h.rbox(c, "Coil cover", "gloss", -0.33, 0.33, -0.3, 0.5, 1.4, 1.85, 0.05)
    h.box(c, "Plug", "red", -0.1, 0.1, -0.1, 0.1, 1.85, 1.98)
    h.box(c, "P fitting", "red", -0.12, 0.12, -0.72, -0.6, 0.28, 0.52)
    h.rects(c, "red", 0.34, 0.58, [(0.17, 0.39, 0.6, 0.73), (-0.06, 0.16, 0.6, 0.73)], "A and B fittings")


@part("Air lines on the arm")
def _(h, name):
    c = h.comp(name)
    for z in ARM_LINE_X:
        wrap = [(-0.28 * math.cos(t), ARM + 0.28 * math.sin(t), z) for t in (2 * math.pi * 0.8 * k / 10 for k in range(11))]
        h.pipe(c, "4 mm tube", "gloss", [(-0.28, 0, z)] + ([(-0.2, 1.0, z), (0.45, 2.7, z), (0.45, 4.6, z), (-0.2, 5.8, z)] if z > 4.9 else [(-0.28, ARM / 2, z)]) + wrap, 0.157)


@part("Air lines on the claw")
def _(h, name):
    c = h.comp(name)
    h.pipe(c, "4 mm tube A", "gloss", [(-4.38, 0, -0.28), (-3.6, 0.2, -0.42), (-2.75, 0.9, -0.35), (-2.68, 1.2, 0.1), (-2.75, 1.31, 0.75), (-2.45, 1.325, 1.2), (-1.8, 1.325, 1.25), (-1.45, 1.325, 0.95)], 0.157)
    h.pipe(c, "4 mm tube B", "gloss", [(-4.95, 0, 0.3), (-4.6, 0.05, 0.62), (-4.1, 0.45, 0.45), (-3.5, 0.6, -0.1), (-2.95, 1.0, -0.35), (-2.95, 1.35, 0.1), (-3.02, 1.49, 0.8), (-2.6, 1.49, 1.5), (-1.5, 1.39, 1.55), (0.4, 1.34, 1.4), (0.85, 1.325, 0.95)], 0.157)


@part(*("Air: " + k for k in AIR))
def _(h, name):
    h.pipe(h.comp(name), "4 mm tube", "gloss", AIR[name[5:]], 0.157)


@part(*("Cable: " + k for k in CABLES))
def _(h, name):
    port, _, _, pts = CABLES[name[7:]]
    h.pipe(h.comp(name), "3-wire cable" if port == "A" else "V5 Power Cable" if port == "BAT" else "Smart Cable", "rubber", pts, {"A": 0.1, "BAT": 0.2}.get(port, 0.13))


# ---- intake
@part("Intake roller")
def _(h, name):
    c = h.comp(name)
    h.box(c, "HS shaft 1/4 in", "steel", -0.125, 0.125, -0.125, 0.125, FLEX[0], 6.95)
    for z in FLEX:
        b = h.ring(c, "Flex wheel 3 in", "blue", 1.5, 0.18, z, z + 1)
        h.solid(c, "", "blue", z, z + 1, circles=[(0.83 * math.cos(math.radians(60 * k)), 0.83 * math.sin(math.radians(60 * k)), 0.3) for k in range(6)], op=F.CutFeatureOperation, body=b)
    for z in (BEAM_LO + 0.5, BEAM_LO - 0.35):    # above and below the lower beam: a collar does not fit between its flanges
        h.ring(c, "Shaft collar", "steel", 0.25, 0.18, z, z + 0.25)
    for z in (BEAM_LO, BEAM_HI):
        h.solid(c, "HS bearing flat", "black", z - 0.1, z, [(-0.75, -0.25), (0.75, -0.25), (0.75, 0.25), (-0.75, 0.25)], [(0, 0, 0.18), (-0.5, 0, 0.08), (0.5, 0, 0.08)])


@part("HS gear 48T (intake)")
def _(h, name):
    h.gear(name, 48, True, 0.09, (5.85, 6.35), holes=(6, 0.58, 0.19))


@part("HS gear 24T (intake)")
def _(h, name):
    h.gear(name, 24, False, 0.18, (5.85, 6.35))


# ---- lift
@part("HS gear 12T (lift)")
def _(h, name):
    h.gear(name, 12, False, 0.09, (5.96, 6.44))


@part("HS gear 60T (lift)")
def _(h, name):
    h.gear(name, 60, True, 0.18, (5.96, 6.44), holes=(6, 0.72, 0.24))


CHAIN = 0.385                           # high-strength chain pitch
SPROCKET_R = CHAIN / 2 / math.sin(math.pi / 12)


@part(SPROCKET)
def _(h, name):
    c, pts = h.comp(name), []
    for k in range(12):
        for d, r in ((-11, 0.62), (-4, 0.84), (4, 0.84), (11, 0.62)):
            a = math.radians(30 * k + d)
            pts.append((r * math.cos(a), r * math.sin(a)))
    b = h.solid(c, "Sprocket 12T", "gray", 6.1, 6.3, pts).bodies.item(0)
    h.solid(c, "", "gray", 6.1, 6.3, circles=[(0, 0, 0.18)], op=F.CutFeatureOperation, body=b)
    for z0, z1 in ((5.96, 6.02), (6.38, 6.44)):
        h.ring(c, "Spacer", "white", 0.3, 0.18, z0, z1)


@part("Chain (chain bar)")
def _(h, name):
    """46 links round two 12T sprockets 6.5 in apart: 17.7 in of chain. Plates and pin ends only, so it can move past the teeth."""
    c, r, n = h.comp(name), SPROCKET_R, 46
    total = 2 * ARM + 2 * math.pi * r

    def at(s):
        s %= total
        if s < ARM:
            return r, s
        s -= ARM
        if s < math.pi * r:
            return r * math.cos(s / r), ARM + r * math.sin(s / r)
        s -= math.pi * r
        if s < ARM:
            return -r, ARM - s
        s -= ARM
        return -r * math.cos(s / r), -r * math.sin(s / r)

    pins = [at(total * k / n) for k in range(n)]
    plates = {0: [], 1: []}
    for k in range(n):
        (x0, y0), (x1, y1) = pins[k], pins[(k + 1) % n]
        a = math.atan2(y1 - y0, x1 - x0)
        shape = [(x + 0.11 * math.cos(a + math.radians(t)), y + 0.11 * math.sin(a + math.radians(t))) for x, y, ts in ((x0, y0, (90, 135, 180, 225, 270)), (x1, y1, (-90, -45, 0, 45, 90))) for t in ts]
        plates[k % 2].append(shape)
    for side in (1, -1):
        for layer, (a, b) in enumerate(((0.12, 0.155), (0.16, 0.195))):
            z0, z1 = sorted((6.2 + side * a, 6.2 + side * b))
            for some in (plates[layer][::2], plates[layer][1::2]):
                h.polys(c, "steel", z0, z1, some, "Chain plate")


@part("Arm tie rod")
def _(h, name):
    c = h.comp(name)
    h.solid(c, "Rod 8-32", "steel", -6.1, 6.1, circles=[(0, 0, 0.08)])
    for z in (-6.09, 5.95):
        h.ring(c, "Nut", "steel", 0.17, 0.082, z, z + 0.14)


# ---- claw, drawn open. The cylinder pushes the jaw tails apart to close the pads.
@part("Claw side plate", "Claw side plate, left")
def _(h, name):
    h.solid(h.comp(name), "Plate", "alu", 0, 0.125, [(-0.3, 0.3), (0.55, 0.3), (0.55, -0.2), (1.58, -0.2), (1.58, -0.66), (-0.3, -0.66)], [(0, 0, 0.18)])


@part("Claw jaws")
def _(h, name):
    """Pads close just under the Pin's middle rim, which is also the Cup's waist, so both hang on their shape."""
    c = h.comp(name)
    top = 2.9 - 7.304
    y0, y1 = -1.5, -1.15                # kept thin in front of the object's centre: this is the robot's reach (SG2)
    for k in (1, -1):
        pts = [(1.72, top - 0.6), (1.97, top - 0.6), (1.97, -0.1), (2.45, 0.3), (2.45, 0.85), (2.22, 0.85), (2.22, 0.38), (1.72, 0.0)]
        h.solid(c, "Jaw", "alu", y0, y1, [(k * x, z) for x, z in pts])
        h.box(c, "Pad", "rubber", *sorted((k * 1.63, k * 1.72)), top - 0.6, top, y0, y1)
        h.solid(c, "Hinge screw", "steel", y0 - 0.16, y0 - 0.08, circles=[(k * 1.845, -0.43, 0.15)])
    for z in (-1.58, -1.13):
        h.box(c, "Hinge plate", "alu", -2.1875, 2.1875, -0.66, -0.2, z, z + 0.06)


@part("Claw cylinder")
def _(h, name):
    """25 mm stroke, 10 mm bore. 4.41 in closed: VEX lists 137 and 162 mm for the 50 and 75 mm sizes, so 112 mm by extrapolation."""
    c, y, z = h.comp(name), 1.325, 0.62
    for part_, colour, a, b, r in (("Rear cap", "alu", -2.2, -1.25, 0.24), ("Barrel", "redalu", -1.25, 0.65, 0.23), ("Front cap", "alu", 0.65, 1.15, 0.24), ("Rod 8-32", "steel", 1.15, 2.2, 0.08)):
        h.solid(c, part_, colour, a, b, circles=[(y, z, r)])
    h.solid(c, "Rod nut", "steel", 1.95, 2.1, [(y + 1.2 * p, z + 1.2 * q) for p, q in HEX], [(y, z, 0.082)])
    for x in (-1.45, 0.85):
        h.box(c, "Fitting", "red", y - 0.1, y + 0.1, z + 0.24, z + 0.32, x - 0.1, x + 0.1)


@part("Claw backstop")
def _(h, name):
    h.box(h.comp(name), "Plate", "alu", -2.1875, 2.1875, -0.25, -0.19, -2.5, -0.3)


# (radius, height) outlines from the VEX drawings, Override manual v2.2 Appendix A (released 2026-04-27), drawn round
@part(CUP, PIN)
def _(h, name):
    colour, outline = {
        CUP: ("gray", [(0, 0), (1.58, 0), (1.58, 0.1), (1.41, 0.36), (1.16, 3.24), (1.41, 6.12), (1.58, 6.38), (1.58, 6.48), (0, 6.48)]),
        PIN: ("yellow", [(0, 0), (0.7, 0), (0.7, 0.64), (1.175, 2.93), (1.58, 2.93), (1.58, 3.57), (1.175, 3.57), (0.7, 5.86), (0.7, 6.5), (0, 6.5)])}[name]
    c = h.comp(name)
    s = c.sketches.add(c.xZConstructionPlane)
    p = [s.modelToSketchSpace(P3(a * IN, 0, b * IN)) for a, b in outline]
    lines = [s.sketchCurves.sketchLines.addByTwoPoints(p[k], p[(k + 1) % len(p)]) for k in range(len(p))]
    rv = c.features.revolveFeatures.createInput(s.profiles.item(0), lines[-1], F.NewBodyFeatureOperation)
    rv.setAngleExtent(False, val(2 * math.pi))
    b = c.features.revolveFeatures.add(rv).bodies.item(0)
    b.name, b.appearance = name, h.look[colour]


# ---- assembly
def frames(deg=LOADED):
    lines = [(p + k, (0, 0, 0), X, Y, Z) for p, group in (("Cable: ", CABLES), ("Air: ", AIR)) for k in group]
    return fixed() + moving(deg) + lines


def update(design, redraw=()):
    """Draw missing parts and the named ones, then make the design match layout.py. Nothing else is rebuilt."""
    h = helpers(adsk.core.Application.get(), design)
    root, want = design.rootComponent, {}
    for name, *f in frames():
        want.setdefault(name, []).append(f)
    missing = set(want) - set(PARTS)
    assert not missing, missing
    for name in want:
        if name not in h.comps or name in redraw:
            PARTS[name](h, name)
    have = {}
    for o in root.occurrences:
        have.setdefault(canonical(o.component.name), []).append(o)
    spare = [o for name, occs in have.items() for o in occs[len(want.get(name, [])):]]
    if spare:
        design.deleteEntities(adsk.core.ObjectCollection.createWithArray(spare))
    moves = []
    for name, fs in want.items():
        for i, f in enumerate(fs):
            if i < len(have[name]):
                moves.append((have[name][i], matrix(*f)))
            else:
                root.occurrences.addExistingComponent(h.comps[name], matrix(*f))
    root.transformOccurrences([o for o, _ in moves], [m for _, m in moves], False)
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()
    for c in design.allComponents:
        c.isSketchFolderLightBulbOn = c.isConstructionFolderLightBulbOn = c.isOriginFolderLightBulbOn = False
    assert root.occurrences.count == sum(map(len, want.values())), root.occurrences.count


def pose(design, deg):
    """Swing the lift to an arm angle. The last copy of a part is the moving one (the first sprocket is fixed)."""
    last = {canonical(o.component.name): o for o in design.rootComponent.occurrences}
    swing = moving(deg)
    design.rootComponent.transformOccurrences([last[n] for n, *_ in swing], [matrix(*f) for _, *f in swing], False)


def check(design, limit=18, quiet=False):
    """Fails on a broken feature or an illegal size. Returns {pair: [count, largest overlap in mm3]}."""
    bad = [t.name for t in design.timeline if t.healthState == adsk.fusion.FeatureHealthStates.ErrorFeatureHealthState]
    assert not bad, bad
    root = design.rootComponent
    b = None
    for o in root.allOccurrences:
        if not canonical(o.component.name).startswith("Game object"):
            for x in o.bRepBodies:
                b = b or x.boundingBox.copy()
                b.combine(x.boundingBox)
    size = [(getattr(b.maxPoint, k) - getattr(b.minPoint, k)) / IN for k in "xyz"]
    r = design.analyzeInterference(design.createInterferenceInput(adsk.core.ObjectCollection.createWithArray(list(root.occurrences))))
    hits = {}
    for i in r:
        k = " x ".join(sorted(canonical(e.assemblyContext.component.name) + "/" + e.name if e.assemblyContext else e.parentComponent.name + "/" + e.name for e in (i.entityOne, i.entityTwo)))
        v = hits.setdefault(k, [0, 0.0])
        v[0] += 1
        v[1] = max(v[1], i.interferenceBody.volume * 1000)
    if not quiet:
        print("size in", [round(v, 2) for v in size], "floor", round(b.minPoint.z / IN, 3), "parts", root.occurrences.count)
        for k, (n, v) in sorted(hits.items(), key=lambda t: -t[1][1]):
            print(f"  overlap x{n} max {v:.3f} mm3: {k}")
    assert max(size[:2]) <= limit and (limit > 18 or size[2] <= 18), size
    return hits
