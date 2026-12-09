"""Assemblages SolidWorks par COM : insertion à une transformation donnée, plans et axes de
référence, contraintes (coïncidence, coaxialité, limites de distance et d'angle).

Toutes les cotes en mm et en degrés ; les sous-assemblages ont leur origine sur celle du repère
ROBOT, à la pose de référence (voir geo.py), de sorte qu'une pièce dessinée dans ce repère s'insère
avec la transformation identité.
"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fab import typed, mod, MECH, app  # noqa: E402,F401
from win32com.client import VARIANT  # noqa: E402
import pythoncom  # noqa: E402

ARR = pythoncom.VT_ARRAY | pythoncom.VT_R8
TEMPLATE = os.path.join(MECH, "_templates", "Assemblage.ASMDOT")
OUT = os.path.join(MECH, "prehenseur")
BASE = {0: "Right Plane", 1: "Top Plane", 2: "Front Plane"}
COINCIDENT, CONCENTRIC, PARALLEL, DISTANCE, ANGLE = 0, 1, 3, 5, 6

I3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def rot(axis, deg):
    """Rows = images of the local X, Y, Z axes for a rotation of deg about a ROBOT axis."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    if axis == 0:
        return ((1, 0, 0), (0, c, s), (0, -s, c))
    if axis == 1:
        return ((c, 0, -s), (0, 1, 0), (s, 0, c))
    return ((c, s, 0), (-s, c, 0), (0, 0, 1))


def apply(R, t, p):
    return tuple(p[0] * R[0][k] + p[1] * R[1][k] + p[2] * R[2][k] + t[k] for k in range(3))


def about(R, centre):
    """Translation that keeps `centre` fixed under R."""
    q = apply(R, (0, 0, 0), centre)
    return tuple(centre[k] - q[k] for k in range(3))


def compose(R2, t2, R1, t1):
    """(R2, t2) after (R1, t1)."""
    R = tuple(tuple(sum(R1[i][k] * R2[k][j] for k in range(3)) for j in range(3)) for i in range(3))
    return R, apply(R2, t2, t1)


class Asm:
    def __init__(self, sw, name):
        self.sw, self.name = sw, name
        self.doc = typed(sw.NewDocument(TEMPLATE, 0, 0, 0), mod.IModelDoc2)
        self.adoc = typed(self.doc, mod.IAssemblyDoc)
        self.ext = typed(self.doc.Extension, mod.IModelDocExtension)
        self.fm = typed(self.doc.FeatureManager, mod.IFeatureManager)
        self.mu = typed(sw.GetMathUtility(), mod.IMathUtility)
        self.feats = {}
        self.comps = {}
        self.opened = []

    # -------------------------------------------------------------- components
    def add(self, rel, key=None, R=I3, t=(0, 0, 0), config="", fix=False):
        path = os.path.normpath(rel if os.path.isabs(rel) else os.path.join(MECH, rel))
        kind = 2 if path.upper().endswith("SLDASM") else 1
        d, err, warn = self.sw.OpenDoc6(path, kind, 1, config, 0, 0)
        if d is None:
            raise RuntimeError("ouverture %s : %s" % (rel, err))
        self.opened.append(typed(d, mod.IModelDoc2).GetTitle())
        self.sw.ActivateDoc3(self.doc.GetTitle(), False, 0, 0)
        c = None
        for opt in (0, 1):
            c = typed(self.adoc.AddComponent5(path, opt, "", False, config, 0, 0, 0), mod.IComponent2)
            if c is not None:
                break
        if c is None:
            raise RuntimeError("insertion %s" % rel)
        data = [v for row in R for v in row] + [t[0] / 1000, t[1] / 1000, t[2] / 1000, 1.0, 0, 0, 0]
        c.Transform2 = typed(self.mu.CreateTransform(VARIANT(ARR, data)), mod.IMathTransform)
        if fix:
            self.doc.ClearSelection2(True)
            c.Select4(False, None, False)
            self.adoc.FixComponent()
        self.comps[key or c.Name2] = c
        return c

    def check(self, key, expect, tol=0.05):
        """Compare the component's box (mm, assembly frame) with the expected one."""
        b = [v * 1000 for v in self.comps[key].GetBox(False, False)]
        bad = max(abs(b[k] - expect[k]) for k in range(6))
        if bad > tol + 0.6:   # GetBox is a loose box (tessellation), only a gross misplacement is caught
            raise RuntimeError("%s mal placé : %s au lieu de %s" % (key, [round(v, 2) for v in b], expect))

    # ------------------------------------------------------- reference geometry
    def top(self, name):
        f = typed(self.adoc.FeatureByName(name), mod.IFeature)
        if f is None:
            raise RuntimeError("fonction %s absente de %s" % (name, self.name))
        return f

    def last(self, kind):
        """Last feature of a type (the Mates folder always comes last in an assembly)."""
        for k in range(100000):
            f = typed(self.doc.FeatureByPositionReverse(k), mod.IFeature)
            if f is None:
                break
            if f.GetTypeName2() == kind:
                return f
        return None

    def names(self, kind):
        out, f = set(), typed(self.doc.FirstFeature(), mod.IFeature)
        while f is not None:
            if f.GetTypeName2() == kind:
                out.add(f.Name)
            f = typed(f.GetNextFeature(), mod.IFeature)
        return out

    def new_feature(self, kind, before):
        new = self.names(kind) - before
        return typed(self.adoc.FeatureByName(new.pop()), mod.IFeature) if len(new) == 1 else None

    def plane(self, axis, at, name=None):
        at = round(at, 4)
        if abs(at) < 1e-9:
            return BASE[axis]
        name = name or "Plan %s %s" % ("XYZ"[axis], ("%g" % at).replace(".", ",").replace("-", "moins "))
        if name in self.feats:
            return name
        for opt in (8, 8 | 256):
            self.doc.ClearSelection2(True)
            self.top(BASE[axis]).Select2(False, 0)
            before = self.names("RefPlane")
            self.fm.InsertRefPlane(opt, abs(at) / 1000.0, 0, 0, 0, 0)
            f = self.new_feature("RefPlane", before)
            if f is not None:
                org = list(typed(typed(f.GetSpecificFeature2(), mod.IRefPlane).Transform, mod.IMathTransform).ArrayData)[9:12]
                if abs(org[axis] * 1000 - at) < 1e-6:
                    f.Name = name
                    self.feats[name] = f
                    return name
                self.doc.ClearSelection2(True)
                f.Select2(False, 0)
                self.ext.DeleteSelection2(0)
        raise RuntimeError("plan %s" % name)

    def axis(self, name, a, b):
        """Axis at the intersection of two assembly planes a, b = (axis, at)."""
        na, nb = self.plane(*a), self.plane(*b)
        self.doc.ClearSelection2(True)
        self.top(na).Select2(False, 0)
        self.top(nb).Select2(True, 0)
        before = self.names("RefAxis")
        self.doc.InsertAxis2(True)
        f = self.new_feature("RefAxis", before)
        assert f is not None, name
        f.Name = name
        self.doc.ClearSelection2(True)
        return name

    def angled_plane(self, name, axis_name, base, deg, want):
        """Plane through a reference axis at deg from a base plane; its normal must be parallel to want."""
        for opt in (16, 16 | 256):
            before = self.names("RefPlane")
            self.doc.ClearSelection2(True)
            self.top(axis_name).Select2(False, 0)
            self.top(base).Select2(True, 1)
            self.fm.InsertRefPlane(4, 0, opt, math.radians(deg), 0, 0)
            f = self.new_feature("RefPlane", before)
            if f is None:
                continue
            d = list(typed(typed(f.GetSpecificFeature2(), mod.IRefPlane).Transform, mod.IMathTransform).ArrayData)
            n = d[6:9]
            cross = [n[1] * want[2] - n[2] * want[1], n[2] * want[0] - n[0] * want[2], n[0] * want[1] - n[1] * want[0]]
            if max(abs(v) for v in cross) < 1e-6:
                f.Name = name
                self.feats[name] = f
                return name
            self.doc.ClearSelection2(True)
            f.Select2(False, 0)
            self.ext.DeleteSelection2(0)
        raise RuntimeError("plan incliné %s" % name)

    # ------------------------------------------------------------------- mates
    def ent(self, ref):
        """ref = feature name of the assembly, or (component key, feature name)."""
        if isinstance(ref, str):
            return self.top(ref)
        c = self.comps[ref[0]]
        f = typed(c.FeatureByName(ref[1]), mod.IFeature)
        if f is None:
            raise RuntimeError("%s absent de %s" % (ref[1], ref[0]))
        return f

    def poses(self):
        return {k: list(c.Transform2.ArrayData) for k, c in self.comps.items()}

    def last_mate(self):
        g = self.last("MateGroup")
        last, sub = None, typed(g.GetFirstSubFeature(), mod.IFeature) if g is not None else None
        while sub is not None:
            last = sub
            sub = typed(sub.GetNextSubFeature(), mod.IFeature)
        return last

    def mate(self, kind, a, b, name, dist=0.0, dmin=0.0, dmax=0.0, ang=0.0, amin=0.0, amax=0.0, keep=True, combos=None):
        """Add a mate that holds the current pose: every (alignment, flip) is tried and a mate that
        moves any component, or does not solve, is deleted."""
        before = self.poses() if keep else {}
        tried = []
        for al, fl in combos or [(al, fl) for al in (0, 1, 2) for fl in (False, True)]:
            if True:
                self.doc.ClearSelection2(True)
                assert self.ent(a).Select2(False, 1), (name, a)
                assert self.ent(b).Select2(True, 1), (name, b)
                r = self.adoc.AddMate5(kind, al, fl, dist / 1000, dmax / 1000, dmin / 1000, 1, 1,
                                       math.radians(ang), math.radians(amax), math.radians(amin), False, False, 0, 0)
                m, err = (r if isinstance(r, tuple) else (r, None))
                if m is None:
                    tried.append((al, fl, "refus %s" % err))
                    continue
                self.doc.EditRebuild3()
                f = self.last_mate()
                code = f.GetErrorCode2()[0] if f is not None else -1
                after = self.poses() if keep else {}
                moved = max([abs(x - y) for k in before for x, y in zip(before[k], after[k])] or [0.0])
                if code == 0 and (moved < 1e-7 or not keep):
                    f.Name = name
                    self.doc.ClearSelection2(True)
                    return f
                tried.append((al, fl, "erreur %s, déplacement %.3g" % (code, moved)))
                self.doc.ClearSelection2(True)
                f.Select2(False, 0)
                self.ext.DeleteSelection2(0)
                for k, c in (self.comps.items() if keep else []):
                    if not c.IsFixed():
                        c.Transform2 = typed(self.mu.CreateTransform(VARIANT(ARR, before[k])), mod.IMathTransform)
                self.doc.EditRebuild3()
        raise RuntimeError("contrainte %s impossible : %s" % (name, tried))

    def coincident(self, a, b, name):
        return self.mate(COINCIDENT, a, b, name)

    def concentric(self, a, b, name):
        """Pivot between two reference axes (SolidWorks mates two axes by coincidence)."""
        return self.mate(COINCIDENT, a, b, name)

    def same_frame(self, key, name):
        """Fully constrain a component drawn in the ROBOT frame: its three base planes on the assembly's."""
        for ax in range(3):
            self.coincident((key, BASE[ax]), BASE[ax], "%s %s" % (name, "XYZ"[ax]))

    # ------------------------------------------------------------- save, close
    def finish(self, folder=""):
        for f in [f for f in self.feats.values()]:
            self.doc.ClearSelection2(True)
            f.Select2(False, 0)
            self.doc.BlankRefGeom()
        self.doc.ClearSelection2(True)
        self.doc.ForceRebuild3(False)
        path = os.path.join(OUT, folder, self.name + ".SLDASM")
        err = self.doc.SaveAs3(path, 0, 1)
        if err != 0:
            raise RuntimeError("enregistrement %s : %s" % (path, err))
        return path

    def close(self):
        self.sw.CloseDoc(self.doc.GetTitle())
