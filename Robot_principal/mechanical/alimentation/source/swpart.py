"""Build a SolidWorks part from Python over COM (pywin32), feature by feature.

Every sketch is fully dimensioned from the part origin, every feature is checked by the
volume it adds or removes (computed by the caller), and a feature that does not match is
deleted and retried the other way, so a wrong extrusion direction never goes unnoticed.
Lengths are in mm in this module, SolidWorks works in m.
"""
import math
import os
import win32com.client
import pythoncom
from win32com.client import gencache, VARIANT

mod = gencache.GetModuleForTypelib('{83A33D31-27C5-11CE-BFD4-00400513BB57}', 0, 34, 0)
MECH = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
ARR = pythoncom.VT_ARRAY | pythoncom.VT_R8
BASE = {0: "Right Plane", 1: "Top Plane", 2: "Front Plane"}   # normal X, Y, Z


def typed(o, cls):
    return None if o is None else cls(getattr(o, '_oleobj_', o))


def app():
    return typed(win32com.client.GetActiveObject("SldWorks.Application"), mod.ISldWorks)


def last_feature(doc):
    return typed(doc.FeatureByPositionReverse(0), mod.IFeature)


def volume(doc):
    bodies = typed(doc, mod.IPartDoc).GetBodies2(0, True) or []
    return sum(typed(b, mod.IBody2).GetMassProperties(1.0)[3] for b in bodies) * 1e9, len(bodies)


def bbox(doc):
    bodies = typed(doc, mod.IPartDoc).GetBodies2(0, True) or []
    bs = [[v * 1000 for v in typed(b, mod.IBody2).GetBodyBox()] for b in bodies]
    return [min(b[k] for b in bs) for k in range(3)] + [max(b[k] for b in bs) for k in range(3, 6)]


class Part:
    def __init__(self, sw, template):
        self.sw = sw
        self.doc = typed(sw.NewDocument(template, 0, 0, 0), mod.IModelDoc2)
        self.ext = typed(self.doc.Extension, mod.IModelDocExtension)
        self.fm = typed(self.doc.FeatureManager, mod.IFeatureManager)
        self.skm = typed(self.doc.SketchManager, mod.ISketchManager)
        self.origin = "Point1@" + [f.Name for f in self.features() if f.GetTypeName2() == "OriginProfileFeature"][0]
        self.log = []

    def features(self):
        out, f = [], typed(self.doc.FirstFeature(), mod.IFeature)
        while f is not None:
            out.append(f)
            f = typed(f.GetNextFeature(), mod.IFeature)
        return out

    def select(self, name, kind, append=False):
        assert self.ext.SelectByID2(name, kind, 0, 0, 0, append, 0, None, 0), name

    def delete(self, f):
        self.doc.ClearSelection2(True)
        f.Select2(False, 0)
        self.ext.DeleteSelection2(0)

    # ------------------------------------------------------------------ planes
    def plane(self, axis, at, name):
        """Plane normal to axis (0 X, 1 Y, 2 Z) at coordinate `at` mm, checked by its origin."""
        if abs(at) < 1e-9:
            return BASE[axis]
        for opt in (8, 8 | 256):
            self.doc.ClearSelection2(True)
            self.select(BASE[axis], "PLANE")
            self.fm.InsertRefPlane(opt, abs(at) / 1000.0, 0, 0, 0, 0)
            f = last_feature(self.doc)
            org = list(typed(typed(f.GetSpecificFeature2(), mod.IRefPlane).Transform, mod.IMathTransform).ArrayData)[9:12]
            if abs(org[axis] * 1000 - at) < 1e-6:
                f.Name = name
                return f.Name
            self.delete(f)
        raise RuntimeError("plan " + name)

    # ------------------------------------------------------------- extrusions
    def _feature(self, sketch, name, make, dv, tol):
        """make(flip) creates the feature; keep it only if the volume changes by dv mm3."""
        v0, _ = volume(self.doc)
        last = None
        for flip in (False, True):
            self.doc.ClearSelection2(True)
            self.select(sketch, "SKETCH")
            f = typed(make(flip), mod.IFeature)
            if f is None:
                continue
            v, n = volume(self.doc)
            last = (v - v0, n)
            if abs((v - v0) - dv) <= tol + abs(dv) * 1e-4 and n == 1:
                f.Name = name
                self.log.append((name, round(v - v0, 2)))
                return f
            self.delete(f)
        raise RuntimeError("%s : volume %+.2f attendu, obtenu %s" % (name, dv, last))

    def boss(self, sketch, name, depth, dv, tol=0.5):
        d = depth / 1000.0
        return self._feature(sketch, name, lambda flip: self.fm.FeatureExtrusion3(
            True, False, flip, 0, 0, d, 0, False, False, False, False, 0, 0, False, False, False, False,
            True, True, True, 0, 0, False), dv, tol)

    def cut(self, sketch, name, depth, dv, tol=0.5):
        d = depth / 1000.0
        return self._feature(sketch, name, lambda flip: self.fm.FeatureCut4(
            True, False, flip, 0, 0, d, 0, False, False, False, False, 0, 0, False, False, False, False,
            False, True, True, True, True, False, 0, 0, False, False), -dv, tol)

    def cut_through(self, sketch, name, dv, tol=0.5):
        return self._feature(sketch, name, lambda flip: self.fm.FeatureCut4(
            False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0, False, False, False, False,
            False, True, True, True, True, False, 0, 0, False, False), -dv, tol)

    def color(self, f, rgb):
        vals = [rgb[0] / 255.0, rgb[1] / 255.0, rgb[2] / 255.0, 1.0, 1.0, 0.3, 0.3, 0.0, 0.0]
        f.SetMaterialPropertyValues2(VARIANT(ARR, vals), 2, None)

    def body_color(self, rgb):
        vals = list(self.doc.MaterialPropertyValues)
        vals[0:3] = [c / 255.0 for c in rgb]
        self.doc.MaterialPropertyValues = VARIANT(ARR, vals)

    def hide_planes(self):
        for f in self.features():
            if f.GetTypeName2() == "RefPlane":
                self.doc.ClearSelection2(True)
                f.Select2(False, 0)
                self.doc.BlankRefGeom()
        self.doc.ClearSelection2(True)

    def props(self, d):
        cp = typed(self.ext.CustomPropertyManager(""), mod.ICustomPropertyManager)
        for k, v in d.items():
            cp.Add3(k, 30, v, 2)

    def save(self, rel):
        path = os.path.join(MECH, rel)
        err = self.doc.SaveAs3(path, 0, 1)
        if err != 0:
            raise RuntimeError("enregistrement %s : %s" % (rel, err))
        return path


class Sketch:
    """Sketch on a plane; points are given in model mm and mapped into the sketch."""

    def __init__(self, part, plane):
        self.p, self.doc, self.skm = part, part.doc, part.skm
        self.doc.ClearSelection2(True)
        part.select(plane, "PLANE")
        self.skm.InsertSketch(True)
        self.sk = typed(self.skm.ActiveSketch, mod.ISketch)
        self.n = 0
        mu = typed(part.sw.GetMathUtility(), mod.IMathUtility)
        self.xf = typed(self.sk.ModelToSketchTransform, mod.IMathTransform)
        self.mu = mu

    def s(self, p):
        pt = typed(self.mu.CreatePoint(VARIANT(ARR, [v / 1000.0 for v in p])), mod.IMathPoint)
        q = list(typed(pt.MultiplyTransform(self.xf), mod.IMathPoint).ArrayData)
        return q

    def _sel(self, ents):
        self.doc.ClearSelection2(True)
        for k, e in enumerate(ents):
            if e == "origin":
                self.p.select(self.p.origin, "EXTSKETCHPOINT", k > 0)
            else:
                e.Select4(k > 0, None)

    def rel(self, ents, r):
        self._sel(ents)
        self.doc.SketchAddConstraints(r)
        self.doc.ClearSelection2(True)

    def dim(self, ents, kind, at, base):
        self._sel(ents)
        f = {"free": self.doc.AddDimension2, "h": self.doc.AddHorizontalDimension2, "v": self.doc.AddVerticalDimension2}[kind]
        dd = f(at[0], at[1], 0)
        if dd is None:
            raise RuntimeError("cote refusee : " + base)
        self.n += 1
        typed(typed(dd, mod.IDisplayDimension).GetDimension2(0), mod.IDimension).Name = "%s %d" % (base, self.n)
        self.doc.ClearSelection2(True)

    def _pin(self, seg, coord, at, base):
        if abs(coord) < 1e-9:
            self.rel([seg, "origin"], "sgCOINCIDENT")
        else:
            self.dim([seg, "origin"], "free", at, base)

    def lines_of(self, segs):
        out = []
        for g in segs:
            ln = typed(g, mod.ISketchLine)
            a, b = typed(ln.GetStartPoint2(), mod.ISketchPoint), typed(ln.GetEndPoint2(), mod.ISketchPoint)
            out.append((g, a.X, a.Y, b.X, b.Y))
        return out

    def rect(self, p, q, r=0.0):
        """Rectangle between model points p and q (on the plane), corners filleted at r mm."""
        a, b = self.s(p), self.s(q)
        self.skm.AddToDB = True
        segs = [typed(x, mod.ISketchSegment) for x in self.skm.CreateCornerRectangle(a[0], a[1], 0, b[0], b[1], 0)]
        self.skm.AddToDB = False
        L = self.lines_of(segs)
        horiz = [l for l in L if abs(l[2] - l[4]) < 1e-9]
        vert = [l for l in L if abs(l[1] - l[3]) < 1e-9]
        for l in horiz:
            self.rel([l[0]], "sgHORIZONTAL2D")
        for l in vert:
            self.rel([l[0]], "sgVERTICAL2D")
        cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
        self.dim([vert[0][0], vert[1][0]], "free", (cx, max(a[1], b[1]) + 0.006), "Largeur")
        self.dim([horiz[0][0], horiz[1][0]], "free", (max(a[0], b[0]) + 0.006, cy), "Hauteur")
        v = min(vert, key=lambda l: abs(l[1]))
        h = min(horiz, key=lambda l: abs(l[2]))
        self._pin(v[0], v[1], (v[1] / 2, min(a[1], b[1]) - 0.006), "Position horizontale")
        self._pin(h[0], h[2], (min(a[0], b[0]) - 0.006, h[2] / 2), "Position verticale")
        if r > 0:
            for hv in [(hh, vv) for hh in horiz for vv in vert]:
                self._sel([hv[0][0], hv[1][0]])
                arc = typed(self.skm.CreateFillet(r / 1000.0, 1), mod.ISketchSegment)
                if arc is None:
                    raise RuntimeError("conge d'esquisse")
                c = typed(typed(arc, mod.ISketchArc).GetCenterPoint2(), mod.ISketchPoint)
                self.dim([arc], "free", (c.X + r / 1000.0, c.Y + r / 1000.0), "Rayon")

    def circle(self, c, dia):
        """Circle of diameter dia mm centred on model point c, centre dimensioned from the origin."""
        a = self.s(c)
        self.skm.AddToDB = True
        seg = typed(self.skm.CreateCircleByRadius(a[0], a[1], 0, dia / 2000.0), mod.ISketchSegment)
        self.skm.AddToDB = False
        cp = typed(typed(seg, mod.ISketchArc).GetCenterPoint2(), mod.ISketchPoint)
        self.dim([seg], "free", (a[0] + dia / 1000.0, a[1] + dia / 1000.0), "Diametre")
        if abs(a[0]) < 1e-9:
            self.rel([cp, "origin"], "sgVERTICALPOINTS2D")
        else:
            self.dim([cp, "origin"], "h", (a[0] / 2, a[1] - dia / 1000.0), "X")
        if abs(a[1]) < 1e-9:
            self.rel([cp, "origin"], "sgHORIZONTALPOINTS2D")
        else:
            self.dim([cp, "origin"], "v", (a[0] - dia / 1000.0, a[1] / 2), "Y")

    def poly(self, pts):
        """Closed polygon through model points; every vertex dimensioned from the origin."""
        S = [self.s(p) for p in pts]
        self.skm.AddToDB = True
        segs = [typed(self.skm.CreateLine(S[i][0], S[i][1], 0, S[(i + 1) % len(S)][0], S[(i + 1) % len(S)][1], 0), mod.ISketchSegment)
                for i in range(len(S))]
        self.skm.AddToDB = False
        ends = []
        for g in segs:
            ln = typed(g, mod.ISketchLine)
            ends.append((typed(ln.GetStartPoint2(), mod.ISketchPoint), typed(ln.GetEndPoint2(), mod.ISketchPoint)))
        for i in range(len(segs)):
            self.rel([ends[i][1], ends[(i + 1) % len(segs)][0]], "sgMERGEPOINTS")
        for i, (x, y, _) in enumerate(S):
            pt = typed(typed(segs[i], mod.ISketchLine).GetStartPoint2(), mod.ISketchPoint)
            if abs(x) < 1e-9:
                self.rel([pt, "origin"], "sgVERTICALPOINTS2D")
            else:
                self.dim([pt, "origin"], "h", (x / 2, y + 0.004), "X")
            if abs(y) < 1e-9:
                self.rel([pt, "origin"], "sgHORIZONTALPOINTS2D")
            else:
                self.dim([pt, "origin"], "v", (x + 0.004, y / 2), "Y")

    def right_triangle(self, corner, along_1, along_2):
        """Right angle at corner; the two other vertices lie along the sketch axes."""
        A, B, C = self.s(corner), self.s(along_1), self.s(along_2)
        self.skm.AddToDB = True
        l1 = typed(self.skm.CreateLine(A[0], A[1], 0, B[0], B[1], 0), mod.ISketchSegment)
        l2 = typed(self.skm.CreateLine(B[0], B[1], 0, C[0], C[1], 0), mod.ISketchSegment)
        l3 = typed(self.skm.CreateLine(C[0], C[1], 0, A[0], A[1], 0), mod.ISketchSegment)
        self.skm.AddToDB = False

        def pts(l):
            ln = typed(l, mod.ISketchLine)
            return typed(ln.GetStartPoint2(), mod.ISketchPoint), typed(ln.GetEndPoint2(), mod.ISketchPoint)

        (a1, b1), (b2, c2), (c3, a3) = pts(l1), pts(l2), pts(l3)
        for u, w in ((b1, b2), (c2, c3), (a3, a1)):
            self.rel([u, w], "sgMERGEPOINTS")
        for l, P, Q in ((l1, A, B), (l3, C, A)):
            self.rel([l], "sgHORIZONTAL2D" if abs(P[1] - Q[1]) < 1e-9 else "sgVERTICAL2D")
        self.dim([l1], "free", ((A[0] + B[0]) / 2, (A[1] + B[1]) / 2 - 0.006), "Longueur")
        self.dim([l3], "free", ((A[0] + C[0]) / 2 - 0.006, (A[1] + C[1]) / 2), "Longueur")
        for l, P, Q in ((l1, A, B), (l3, C, A)):
            if abs(P[1] - Q[1]) < 1e-9:
                self._pin(l, P[1], (P[0] - 0.008, P[1] / 2), "Position verticale")
            else:
                self._pin(l, P[0], (P[0] / 2, P[1] - 0.008), "Position horizontale")

    def end(self, name):
        self.doc.ClearSelection2(True)
        status = self.sk.GetConstrainedStatus()
        self.skm.InsertSketch(True)
        f = last_feature(self.doc)
        f.Name = name
        if status != 3:
            raise RuntimeError("esquisse %s : statut %s (3 = entierement contrainte)" % (name, status))
        return f.Name


def rounded_area(a, b, r):
    return a * b - (4 - math.pi) * r * r
