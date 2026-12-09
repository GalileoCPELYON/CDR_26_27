"""Pièces du préhenseur, modélisées directement dans le repère ROBOT (X gauche, Y haut, Z avant, mm).

Chaque prisme est esquissé (esquisse entièrement contrainte, cotée depuis l'origine : swpart.Sketch)
sur un plan perpendiculaire à son axe, placé à mi-épaisseur, puis extrudé « plan milieu » : le sens
d'extrusion ne peut pas être faux. Chaque fonction vérifie le volume ajouté ou enlevé et le nombre
de corps (1). Les pièces mobiles sont modélisées dans leur position de référence (voir JOURNAL.md).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "alimentation", "source")))
import swpart  # noqa: E402
from swpart import Part, Sketch, typed, mod, volume, bbox, last_feature, MECH  # noqa: E402,F401

OUT = os.path.join(MECH, "prehenseur")
TEMPLATE = os.path.join(MECH, "_templates", "Piece.PRTDOT")
COL = dict(alu=(196, 200, 205), petg=(28, 28, 30), eva=(63, 138, 143), inox=(150, 155, 160),
           acier=(120, 124, 130), servo=(20, 20, 24), courroie=(14, 14, 15), pcb=(30, 90, 160))
AUTHOR = "Galileo CPE Lyon (préhenseur mécanique, Claude Code)"
# règle du README mécanique : pièce imprimée = plastique texturé teinté RGB (28, 28, 30), au niveau de la pièce
TEXTURE = os.path.join(r"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\data\graphics\Materials", "plastic", "textured",
                       "white-pw-mt11050.p2m")


def textured(doc, rgb=COL["petg"]):
    """Remplace les apparences de la pièce par le plastique texturé teinté, dans tous les états d'affichage."""
    ext = typed(doc.Extension, mod.IModelDocExtension)
    for m in ext.GetRenderMaterials2(2, None) or []:
        ids = typed(m, mod.IRenderMaterial).GetMaterialIds()
        ext.DeleteDisplayStateSpecificRenderMaterial(ids[0], ids[1])
    rm = typed(ext.CreateRenderMaterial(TEXTURE), mod.IRenderMaterial)
    if rm is None:
        raise RuntimeError("apparence " + TEXTURE)
    rm.ColorForm = 2                      # sans lui la teinte est ignorée à l'ajout (texture blanche)
    rm.PrimaryColor = rgb[0] | rgb[1] << 8 | rgb[2] << 16
    rm.AddEntity(doc)
    r = ext.AddDisplayStateSpecificRenderMaterial(rm, 2, None)
    if not (r[0] if isinstance(r, tuple) else r):
        raise RuntimeError("apparence non appliquée")
    files = [typed(m, mod.IRenderMaterial).FileName.lower() for m in ext.GetRenderMaterials2(2, None) or []]
    return files


def app():
    sw = swpart.app()
    sw.SetUserPreferenceToggle(10, False)   # swInputDimValOnCreate : pas de boîte « Modifier »
    return sw


def _mid_and_depth(a0, a1):
    return (a0 + a1) / 2.0, abs(a1 - a0)


class Fab(Part):
    def __init__(self, sw, name, color, props):
        super().__init__(sw, TEMPLATE)
        self.name = name
        self.color = color
        self.planes = {}
        self.body_color(COL[color])
        p = {"Auteur": AUTHOR, "Description": name}
        p.update(props)
        self.props(p)

    # ----------------------------------------------------------- planes, sketches
    def pl(self, axis, at):
        at = round(at, 4)
        if abs(at) < 1e-9:
            return swpart.BASE[axis]
        k = (axis, at)
        if k not in self.planes:
            nm = "Plan %s %s" % ("XYZ"[axis], ("%g" % at).replace(".", ",").replace("-", "moins "))
            self.planes[k] = self.plane(axis, at, nm)
        return self.planes[k]

    def sk(self, axis, at):
        return Sketch(self, self.pl(axis, at))

    @staticmethod
    def pt(axis, at, u, v):
        """Model point on the plane normal to `axis` at `at`; (u, v) are the two other coordinates in X, Y, Z order."""
        p = [u, v]
        p.insert(axis, at)
        return tuple(p)

    # ------------------------------------------------------------------ features
    def _check(self, name, f, v0, dv, tol, cut):
        v, n = volume(self.doc)
        got = v - v0
        ok = f is not None and n == 1 and (abs(got - dv) <= tol + abs(dv) * 1e-3 if dv is not None else (got < 0 if cut else got > 0))
        if not ok:
            if f is not None:
                self.delete(f)
            raise RuntimeError("%s : %s %s attendu, obtenu %+.2f mm3 (%d corps)" % (self.name, name, dv, got, n))
        f.Name = name
        self.log.append((name, round(got, 2)))
        return f

    def extrude(self, sketch, name, depth, dv=None, tol=1.0, cut=False):
        """Mid-plane extrusion (boss or cut) of a sketch of `depth` mm."""
        v0, _ = volume(self.doc)
        self.doc.ClearSelection2(True)
        self.select(sketch, "SKETCH")
        d = depth / 1000.0
        if cut:
            f = self.fm.FeatureCut4(True, False, False, 6, 0, d, 0, False, False, False, False, 0, 0, False, False, False,
                                    False, False, True, True, True, True, False, 0, 0, False, False)
            dv = -dv if dv is not None else None
        else:
            f = self.fm.FeatureExtrusion3(True, False, False, 6, 0, d, 0, False, False, False, False, 0, 0, False, False,
                                          False, False, True, True, True, 0, 0, False)
        return self._check(name, typed(f, mod.IFeature), v0, dv, tol, cut)

    def through(self, sketch, name, dv=None, tol=1.0):
        """Cut through all, both directions."""
        v0, _ = volume(self.doc)
        self.doc.ClearSelection2(True)
        self.select(sketch, "SKETCH")
        f = self.fm.FeatureCut4(False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0, False, False,
                                False, False, False, True, True, True, True, False, 0, 0, False, False)
        return self._check(name, typed(f, mod.IFeature), v0, -dv if dv is not None else None, tol, True)

    # ---------------------------------------------------------- shape helpers
    def box(self, name, x0, x1, y0, y1, z0, z1, axis=2, r=0.0, dv="auto", cut=False, holes=()):
        """Rectangular prism (corners filleted r around `axis`); holes = list of (u0, v0, u1, v1, r) or (cu, cv, dia)."""
        lo = [x0, y0, z0]
        hi = [x1, y1, z1]
        at, depth = _mid_and_depth(lo[axis], hi[axis])
        o = [k for k in range(3) if k != axis]
        s = self.sk(axis, at)
        s.rect(self.pt(axis, at, lo[o[0]], lo[o[1]]), self.pt(axis, at, hi[o[0]], hi[o[1]]), r)
        area = swpart.rounded_area(abs(hi[o[0]] - lo[o[0]]), abs(hi[o[1]] - lo[o[1]]), r)
        for h in holes:
            if len(h) == 3:
                s.circle(self.pt(axis, at, h[0], h[1]), h[2])
                area -= math.pi * h[2] ** 2 / 4
            else:
                s.rect(self.pt(axis, at, h[0], h[1]), self.pt(axis, at, h[2], h[3]), h[4])
                area -= swpart.rounded_area(abs(h[2] - h[0]), abs(h[3] - h[1]), h[4])
        sk = s.end("Esquisse " + name)
        return self.extrude(sk, name, depth, area * depth if dv == "auto" else dv, cut=cut)

    def cyl(self, name, axis, c, dia, length, dv="auto", cut=False, bore=None):
        """Cylinder of axis `axis` centred on model point c (3 coords), optional bore."""
        at = c[axis]
        o = [k for k in range(3) if k != axis]
        s = self.sk(axis, at)
        s.circle(self.pt(axis, at, c[o[0]], c[o[1]]), dia)
        area = math.pi * dia ** 2 / 4
        if bore:
            s.circle(self.pt(axis, at, c[o[0]], c[o[1]]), bore)
            area -= math.pi * bore ** 2 / 4
        sk = s.end("Esquisse " + name)
        return self.extrude(sk, name, length, area * length if dv == "auto" else dv, cut=cut)

    def poly(self, name, axis, a0, a1, pts, dv="auto", cut=False, holes=()):
        """Prism of a polygon (2D points in the plane, other coordinates in X, Y, Z order)."""
        at, depth = _mid_and_depth(a0, a1)
        s = self.sk(axis, at)
        s.poly([self.pt(axis, at, u, v) for u, v in pts])
        area = abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))) / 2
        for h in holes:
            if len(h) == 3:
                s.circle(self.pt(axis, at, h[0], h[1]), h[2])
                area -= math.pi * h[2] ** 2 / 4
            else:
                s.rect(self.pt(axis, at, h[0], h[1]), self.pt(axis, at, h[2], h[3]), h[4])
                area -= swpart.rounded_area(abs(h[2] - h[0]), abs(h[3] - h[1]), h[4])
        sk = s.end("Esquisse " + name)
        return self.extrude(sk, name, depth, area * depth if dv == "auto" else dv, cut=cut)

    def holes(self, name, axis, pts, dia):
        """Through holes of diameter dia along `axis` at points (u, v)."""
        hp = self._hole_plane(axis)
        s = self.sk(axis, hp)
        for u, v in pts:
            s.circle(self.pt(axis, hp, u, v), dia)
        sk = s.end("Esquisse " + name)
        return self.through(sk, name)

    def _hole_plane(self, axis):
        b = bbox(self.doc)
        return round((b[axis] + b[axis + 3]) / 2.0, 3)

    def axis2(self, name, a, b):
        """Reference axis at the intersection of two planes a, b = (axis, at)."""
        na, nb = self.pl(*a), self.pl(*b)      # create both planes before selecting
        self.doc.ClearSelection2(True)
        self.select(na, "PLANE")
        self.select(nb, "PLANE", True)
        self.doc.InsertAxis2(True)
        ax = last_feature(self.doc)
        assert ax.GetTypeName2() == "RefAxis", name
        ax.Name = name
        self.doc.ClearSelection2(True)
        return ax

    def axis_ref(self, name, p0, p1):
        """Reference axis through two model points (a 3D sketch line, then an axis on it)."""
        self.doc.ClearSelection2(True)
        self.skm.Insert3DSketch(True)
        self.skm.AddToDB = True
        ln = self.skm.CreateLine(p0[0] / 1000, p0[1] / 1000, p0[2] / 1000, p1[0] / 1000, p1[1] / 1000, p1[2] / 1000)
        self.skm.AddToDB = False
        typed(ln, mod.ISketchSegment).ConstructionGeometry = True
        self.skm.Insert3DSketch(True)
        sk = last_feature(self.doc)
        sk.Name = "Esquisse " + name
        self.doc.ClearSelection2(True)
        typed(ln, mod.ISketchSegment).Select4(False, None)
        self.doc.InsertAxis2(True)
        ax = last_feature(self.doc)
        ax.Name = name
        self.doc.ClearSelection2(True)
        return ax

    def finish(self, folder=""):
        if self.color == "petg":
            textured(self.doc)
        self.hide_planes()
        self.doc.ForceRebuild3(False)
        path = self.save(os.path.join("prehenseur", folder, self.name + ".SLDPRT"))
        b = bbox(self.doc)
        v, n = volume(self.doc)
        self.sw.CloseDoc(self.doc.GetTitle())
        return path, [round(x, 2) for x in b], round(v / 1000, 2), n
