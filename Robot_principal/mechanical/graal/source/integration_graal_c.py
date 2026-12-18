"""Intégration du monte-Graal variante C dans le robot (décembre 2026).

Une étape par appel, SolidWorks ouvert, sans `ROBOT` ni la pièce visée ouverts :
    python -u integration_graal_c.py --plaque     # chassis_base : trou fraisé de la colonne
    python -u integration_graal_c.py --toit       # enveloppe_toit : trou fraisé du haut de la colonne
    python -u integration_graal_c.py --dos        # enveloppe_dos : passage du Graal, tirette à X -90
    python -u integration_graal_c.py --dxf        # les trois DXF de découpe
    python -u integration_graal_c.py --robot      # ROBOT : monte_graal supprimé (gardé), monte_graal_c inséré
Cotes et raisons : `mechanical/README.md`, « Monte-Graal, variante C », et `ascenseur_graal.md` § 14.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import monte_graal_c as M  # noqa: E402
from monte_graal_c import S, Part, Sketch, typed, mod, MECH, volume, bbox, X_AX, COL_Z  # noqa: E402

FR = {0: "Plan de droite", 1: "Plan de dessus", 2: "Plan de face"}

# ------------------------------------------------------------------ cotes (repère ROBOT, mm)
COLONNE = (X_AX, COL_Z)                  # axe de la colonne 2020 : (98 ; -95)
D_M5, CSK_PLAQUE, CSK_TOIT = 5.5, 10.4, 10.5   # mêmes fraisures que les montants
PASSAGE_X, PASSAGE_Y, PASSAGE_R = 73.0, 172.0, 6.0   # dos : bouche de l'entonnoir, Graal posé (coupe à 170)
TIRETTE_Y, TIRETTE_D = 300.0, 6.2
TIRETTE_X_AVANT, TIRETTE_X = 90.0, -90.0     # X ROBOT : la colonne occupe X 88 à 108 derrière le dos


class Existing(Part):
    """Pièce déjà enregistrée, ouverte pour y ajouter des fonctions (plans de base en français)."""

    def __init__(self, sw, rel):
        self.sw = sw
        self.rel = rel
        path = os.path.join(MECH, rel)
        if typed(sw.GetOpenDocumentByName(path), mod.IModelDoc2) is not None:
            raise SystemExit("Fermer d'abord dans SolidWorks : " + path)
        r = sw.OpenDoc6(path, 1, 1, "", 0, 0)
        self.doc = typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)
        self.ext = typed(self.doc.Extension, mod.IModelDocExtension)
        self.fm = typed(self.doc.FeatureManager, mod.IFeatureManager)
        self.skm = typed(self.doc.SketchManager, mod.ISketchManager)
        self.origin = "Point1@" + [f.Name for f in self.features() if f.GetTypeName2() == "OriginProfileFeature"][0]
        self.log = []
        S.BASE.clear()
        S.BASE.update(FR)

    def has(self, name):
        return any(f.Name == name for f in self.features())


def csk_volume(d, D):
    h = (D - d) / 2.0
    R, r = D / 2.0, d / 2.0
    return math.pi * h / 3.0 * (R * R + R * r + r * r) - math.pi * r * r * h


def finish_edit(sw, p, names):
    for n in names:
        if not p.has(n):
            raise RuntimeError("fonction absente : " + n)
    p.doc.ForceRebuild3(False)
    print(p.rel, p.log, "volume %.1f" % volume(p.doc)[0], [round(v, 2) for v in bbox(p.doc)], flush=True)
    if "--no-save" not in sys.argv:
        p.save(p.rel)
    sw.CloseDoc(p.doc.GetTitle())


def plaque(sw):
    """chassis_base : x = X, y = Z - 0,67, z = 7,5 - Y (dessus z 0, dessous z 5)."""
    p = Existing(sw, os.path.join("chassis", "chassis_base.SLDPRT"))
    if p.has("Fixation colonne du Graal"):
        raise SystemExit("déjà fait")
    c = (COLONNE[0], COLONNE[1] - 0.67)
    sk = Sketch(p, "Plan de face")
    sk.circle((c[0], c[1], 0.0), D_M5)
    M.cut_through(p, sk.end("Esquisse Fixation colonne du Graal"), "Fixation colonne du Graal",
                  math.pi * (D_M5 / 2) ** 2 * 5.0)
    pl = p.plane(2, 5.0, "Plan dessous colonne du Graal")
    sk = Sketch(p, pl)
    sk.circle((c[0], c[1], 5.0), CSK_PLAQUE)
    M.csk_cut(p, sk.end("Esquisse Fraisure colonne du Graal"), "Fraisure colonne du Graal", D_M5, CSK_PLAQUE, 1)
    p.hide_planes()
    finish_edit(sw, p, ["Fixation colonne du Graal", "Fraisure colonne du Graal"])


def toit(sw):
    """enveloppe_toit : x = X, y = -Z, z = Y - 337,5 (dessus z 3)."""
    p = Existing(sw, os.path.join("enveloppe", "enveloppe_toit.SLDPRT"))
    if p.has("Fixation colonne du Graal"):
        raise SystemExit("déjà fait")
    c = (COLONNE[0], -COLONNE[1])
    sk = Sketch(p, "Plan de face")
    sk.circle((c[0], c[1], 0.0), D_M5)
    M.cut_through(p, sk.end("Esquisse Fixation colonne du Graal"), "Fixation colonne du Graal",
                  math.pi * (D_M5 / 2) ** 2 * 3.0)
    pl = p.plane(2, 3.0, "Plan dessus colonne du Graal")
    sk = Sketch(p, pl)
    sk.circle((c[0], c[1], 3.0), CSK_TOIT)
    M.csk_cut(p, sk.end("Esquisse Fraisure colonne du Graal"), "Fraisure colonne du Graal", D_M5, CSK_TOIT, 1)
    p.hide_planes()
    finish_edit(sw, p, ["Fixation colonne du Graal", "Fraisure colonne du Graal"])


def dos(sw):
    """enveloppe_dos : x = -X (u), y = Y, z de 0 (face intérieure, Z -106,35) à 3 (extérieure) ; deux corps."""
    p = Existing(sw, os.path.join("enveloppe", "enveloppe_dos.SLDPRT"))
    if p.has("Passage du Graal"):
        raise SystemExit("déjà fait")
    M.BODIES = 2
    # surface retirée : rectangle u ±73 de v 7,5 (bas du panneau) à 172, moins la fente x -40 à 42
    # déjà ouverte (u -42 à 40) et moins les deux congés R6 du haut
    A = (2 * PASSAGE_X - 82.0) * (PASSAGE_Y - 7.5) - 2 * (1 - math.pi / 4) * PASSAGE_R ** 2
    sk = Sketch(p, "Plan de face")
    sk.rect((-PASSAGE_X, 0.0, 0.0), (PASSAGE_X, PASSAGE_Y, 0.0), PASSAGE_R)
    M.cut_through(p, sk.end("Esquisse Passage du Graal"), "Passage du Graal", A * 3.0, tol=1.0)
    a = math.pi * (TIRETTE_D / 2) ** 2 * 3.0
    sk = Sketch(p, "Plan de face")             # Ø7 : un cylindre de même diamètre que le trou ne fusionne pas
    sk.circle((-TIRETTE_X_AVANT, TIRETTE_Y, 0.0), TIRETTE_D + 0.8)
    M.boss(p, sk.end("Esquisse Comblement de l'ancien trou de la tirette"), "Comblement de l'ancien trou de la tirette",
           3.0, a, check=lambda b: b[2] > -0.5 and M.near(b[5], 3.0))   # boîte du corps : approchée à 0,05
    sk = Sketch(p, "Plan de face")
    sk.circle((-TIRETTE_X, TIRETTE_Y, 0.0), TIRETTE_D)
    M.cut_through(p, sk.end("Esquisse Trou de la tirette"), "Trou de la tirette", a)
    finish_edit(sw, p, ["Passage du Graal", "Comblement de l'ancien trou de la tirette", "Trou de la tirette"])


def dxf():
    import ezdxf
    a = {"layer": "DECOUPE"}

    def save(doc, rel):
        if "--no-save" not in sys.argv:
            doc.saveas(os.path.join(MECH, rel))

    def circles(msp):
        return [(round(e.dxf.center.x, 3), round(e.dxf.center.y, 3), round(2 * e.dxf.radius, 3))
                for e in msp if e.dxftype() == "CIRCLE"]

    # plaque : u = -X, v = Z ; perçage Ø5,5 (fraisure à la main par le dessous)
    rel = os.path.join("chassis", "dxf", "chassis_base.dxf")
    d = ezdxf.readfile(os.path.join(MECH, rel))
    msp = d.modelspace()
    c = (-COLONNE[0], COLONNE[1], D_M5)
    if c not in circles(msp):
        msp.add_circle(c[:2], D_M5 / 2, dxfattribs=a)
    save(d, rel)
    # toit : u = X, v = -Z
    rel = os.path.join("enveloppe", "dxf", "enveloppe_toit.dxf")
    d = ezdxf.readfile(os.path.join(MECH, rel))
    msp = d.modelspace()
    c = (COLONNE[0], -COLONNE[1], D_M5)
    if c not in circles(msp):
        msp.add_circle(c[:2], D_M5 / 2, dxfattribs=a)
    save(d, rel)
    # dos : u = -X, v = Y ; fente u -42 à 40 sur toute la hauteur -> passage u ±73 jusqu'à v 172
    rel = os.path.join("enveloppe", "dxf", "enveloppe_dos.dxf")
    d = ezdxf.readfile(os.path.join(MECH, rel))
    msp = d.modelspace()
    X, Y, R, YB, YH = PASSAGE_X, PASSAGE_Y, PASSAGE_R, 7.5, 337.5

    def line_is(e, p, q):
        s, t = (e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)
        close = lambda u, w: abs(u[0] - w[0]) < 1e-3 and abs(u[1] - w[1]) < 1e-3
        return (close(s, p) and close(t, q)) or (close(s, q) and close(t, p))

    old = [((40.0, YB), (127.0, YB)), ((40.0, YH), (40.0, YB)), ((-42.0, YB), (-42.0, YH)), ((-127.0, YB), (-42.0, YB))]
    lines = [e for e in msp if e.dxftype() == "LINE"]
    found = [[e for e in lines if line_is(e, p, q)] for p, q in old]
    if all(len(f) == 1 for f in found):
        for f in found:
            msp.delete_entity(f[0])
        for p, q in (((X, YB), (127.0, YB)), ((40.0, YH), (40.0, Y)), ((40.0, Y), (X - R, Y)), ((X, Y - R), (X, YB)),
                     ((-42.0, Y), (-42.0, YH)), ((-127.0, YB), (-X, YB)), ((-X, YB), (-X, Y - R)), ((-(X - R), Y), (-42.0, Y))):
            msp.add_line(p, q, dxfattribs=a)
        msp.add_arc((X - R, Y - R), R, 0.0, 90.0, dxfattribs=a)
        msp.add_arc((-(X - R), Y - R), R, 90.0, 180.0, dxfattribs=a)
    elif not any(line_is(e, (X, YB), (127.0, YB)) for e in lines):
        raise RuntimeError("DXF du dos : contour inattendu")
    for e in [e for e in msp if e.dxftype() == "CIRCLE"]:
        if abs(e.dxf.center.x - (-TIRETTE_X_AVANT)) < 1e-3 and abs(e.dxf.center.y - TIRETTE_Y) < 1e-3:
            e.dxf.center = (-TIRETTE_X, TIRETTE_Y)
    save(d, rel)
    print("DXF à jour", flush=True)


def robot(sw):
    path = os.path.join(MECH, "ROBOT.SLDASM")
    if typed(sw.GetOpenDocumentByName(path), mod.IModelDoc2) is not None:
        raise SystemExit("Fermer d'abord ROBOT dans SolidWorks")
    r = sw.OpenDoc6(path, 2, 1, "", 0, 0)
    doc = typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)
    try:
        asm = typed(doc, mod.IAssemblyDoc)
        A = M.Asm(doc)
        names = [typed(c, mod.IComponent2).Name2 for c in asm.GetComponents(True)]
        if "monte_graal_c-1" in names:
            raise SystemExit("déjà fait")
        old = A.comp("monte_graal")
        doc.ClearSelection2(True)
        old.Select4(False, None, False)
        if not doc.EditSuppress2():
            raise RuntimeError("suppression de monte_graal-1")
        doc.ClearSelection2(True)
        c = M.add(sw, doc, os.path.join(M.G, "monte_graal_c.SLDASM"))
        doc.ClearSelection2(True)
        c.Select4(False, None, False)
        asm.FixComponent()
        doc.ClearSelection2(True)
        doc.ForceRebuild3(False)
        print("monte_graal_c :", c.Name2, [round(v * 1000, 2) for v in c.GetBox(False, False)],
              "fixe", c.IsFixed(), "rigide", c.Solving == 0, "ancien supprimé", A.comp("monte_graal").IsSuppressed(),
              flush=True)
        if not c.IsFixed() or c.Solving != 0:
            raise RuntimeError("monte_graal_c doit être fixe et rigide, comme monte_graal-1")
        if "--no-save" not in sys.argv:
            err = doc.SaveAs3(path, 0, 1)
            if err != 0:
                raise RuntimeError("enregistrement ROBOT : %s" % err)
    finally:
        sw.CloseDoc(doc.GetTitle())


def main():
    sw = S.app()
    for o in (sw.GetDocuments() or []):
        n = typed(o, mod.IModelDoc2).GetPathName()
        if n:
            M.PRE_OPEN.add(M.norm(n))
    saisie = sw.GetUserPreferenceToggle(10)
    sw.SetUserPreferenceToggle(10, False)
    avant = M.titles(sw)
    try:
        if "--plaque" in sys.argv:
            plaque(sw)
        if "--toit" in sys.argv:
            toit(sw)
        if "--dos" in sys.argv:
            dos(sw)
        if "--robot" in sys.argv:
            robot(sw)
    except BaseException:
        for t in M.titles(sw) - avant:       # pièce ouverte ici et ratée : fermée sans enregistrer
            sw.CloseDoc(t)
        raise
    finally:
        sw.SetUserPreferenceToggle(10, saisie)
    if "--dxf" in sys.argv:
        dxf()


if __name__ == "__main__":
    main()
