"""Perçages que le préhenseur demande au châssis et à l'enveloppe (voir JOURNAL.md, étape 10).

Usage (SolidWorks ouvert, ROBOT et enveloppe fermés) : py -I percages.py [--no-save]
Ajoute à des pièces existantes une fonction d'enlèvement de matière par usage, vérifiée par son
volume, puis complète les DXF de découpe (cercles sur le calque DECOUPE). Rejouable : une fonction
déjà présente est supprimée et refaite, un cercle déjà dans le DXF n'est pas ajouté deux fois.

- chassis_base : 2 × M4 (Ø3,3 à tarauder) sous la semelle de tete_pied ;
- flancs plexi (gauche et droit) : rail MGN7 (10 × M2, Ø2,4), axe de la poulie folle (M3, Ø3,4),
  arbre (Ø5) et 2 vis (M1,6, Ø1,8) du N20, fin de course de la tenaille (2 × M2, Ø2,4) et ses fils (Ø6) ;
- coins avant (PETG) : la vis de la poulie folle et la dernière vis du rail traversent la lèvre collée
  derrière le flanc (Ø3,4, Ø2,4) ;
- coins arrière (PETG) : encoche de la lèvre pour la face du N20 ;
- toit plexi : fente avant (X ±64, de Z 72 au bord) où la platine, le servo de roulis et le berceau
  passent quand la tête monte au-delà de L ≈ 325 mm (L_MAX 334).
Mêmes cotes dans enveloppe/source/enveloppe.py (source CadQuery de l'enveloppe).
"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fab import app, MECH  # noqa: E402
from swpart import Part, Sketch, typed, mod, volume, bbox  # noqa: E402
from geo import *  # noqa: E402,F401,F403

SAVE = "--no-save" not in sys.argv
RAIL_Z = [R7_Z0 + 7.5 + 15 * k for k in range(round((R7_Z1 - R7_Z0) / 15))]
RAIL_Z = [z for z in RAIL_Z if z <= 100.7 - 3.0]          # le dernier trou du rail est au-delà du flanc
RAIL_HOLE_Y = 110.0                                       # trous du rail MGN7 (pièce commerce/mgn7_rail)
N20_VIS_DY = 4.5                                          # M1,6 de la face du réducteur, entraxe 9


def existing(sw, rel):
    r = sw.OpenDoc6(os.path.join(MECH, rel), 1, 1, "", 0, 0)
    doc = typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)
    if doc is None:
        raise RuntimeError("ouverture " + rel)
    p = Part.__new__(Part)
    p.sw, p.doc = sw, doc
    p.ext = typed(doc.Extension, mod.IModelDocExtension)
    p.fm = typed(doc.FeatureManager, mod.IFeatureManager)
    p.skm = typed(doc.SketchManager, mod.ISketchManager)
    org = [f.Name for f in p.features() if f.GetTypeName2() == "OriginProfileFeature"][0]
    p.origin = "Point1@" + org
    p.log = []
    return p


def drop(p, name):
    for n in (name, "Esquisse " + name):
        for f in p.features():
            if f.Name == n:
                p.delete(f)
                break


def holes(p, name, pts, plane="Plan de face", depth=None):
    """Trous traversants de diamètres d aux points (x, y) de la pièce, sur le plan z = 0."""
    drop(p, name)
    s = Sketch(p, plane)
    for x, y, d in pts:
        s.circle((x, y, 0.0), d)
    sk = s.end("Esquisse " + name)
    dv = sum(math.pi * d * d / 4 for _, _, d in pts) * depth
    return p.cut_through(sk, name, dv, tol=0.5 + 0.02 * dv)


def box_cut(p, name, x0, x1, y0, y1, dv, plane="Plan de face"):
    drop(p, name)
    s = Sketch(p, plane)
    s.rect((x0, y0, 0.0), (x1, y1, 0.0))
    sk = s.end("Esquisse " + name)
    return p.cut_through(sk, name, dv, tol=1.0 + 0.05 * dv)


def cut_multi(p, sk, name, dv, tol):
    """Coupe traversante dans une pièce multicorps (coins importés : tube + lèvres) : volume vérifié,
    nombre de corps inchangé."""
    v0, n0 = volume(p.doc)
    p.doc.ClearSelection2(True)
    p.select(sk, "SKETCH")
    f = typed(p.fm.FeatureCut4(False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0, False, False,
                               False, False, False, True, True, True, True, False, 0, 0, False, False), mod.IFeature)
    v, n = volume(p.doc)
    if f is None or n != n0 or abs((v0 - v) - dv) > tol:
        if f is not None:
            p.delete(f)
        raise RuntimeError("%s : %.2f mm3 enlevés (%.2f attendus), %d corps au lieu de %d" % (name, v0 - v, dv, n, n0))
    f.Name = name
    p.log.append((name, round(v - v0, 2)))
    return f


def done(p, rel):
    p.doc.ForceRebuild3(False)
    if SAVE:
        err = p.doc.Save3(1, 0, 0)
        if not (err is True or err == 0 or (isinstance(err, tuple) and err[0])):
            raise RuntimeError("enregistrement %s : %s" % (rel, err))
    print("OK", rel, p.log, [round(v, 2) for v in bbox(p.doc)], flush=True)
    p.sw.CloseDoc(p.doc.GetTitle())


def chassis(sw):
    rel = "chassis/chassis_base.SLDPRT"
    p = existing(sw, rel)
    holes(p, "Fixation pied tete", [(sx * 8.0, CL_Z0 - 12.0 - 0.67, 3.3) for sx in (1, -1)], depth=5.0)
    done(p, rel)


def flanc_pts(u):
    """u(z) = coordonnée x de la pièce du flanc pour la cote Z du robot."""
    pts = [(u(z), RAIL_HOLE_Y, 2.4) for z in RAIL_Z]
    pts += [(u(PULLEY_Z_FRONT), PULLEY_Y, 3.4), (u(PULLEY_Z_REAR), PULLEY_Y, 5.0)]
    pts += [(u(PULLEY_Z_REAR), PULLEY_Y + dy, 1.8) for dy in (-N20_VIS_DY, N20_VIS_DY)]
    pts += [(u(z), y, 2.4) for y, z in LS_HOLES] + [(u(LS_WIRE[1]), LS_WIRE[0], LS_WIRE[2])]
    return pts


def flancs(sw):
    for side, u in (("gauche", lambda z: -z), ("droit", lambda z: z)):
        rel = "enveloppe/enveloppe_flanc_%s.SLDPRT" % side
        p = existing(sw, rel)
        holes(p, "Fixations prehenseur", flanc_pts(u), depth=3.0)
        done(p, rel)


COIN_T = {"avant": (7.5, 100.7), "arriere": (7.5, -99.3)}   # coins : pièce = ROBOT − (±155, 7,5, z0), sans rotation (enveloppe.SLDASM)


def coins(sw):
    """Coupes suivant X (plan de droite de la pièce), cotes du robot ramenées au repère de la pièce."""
    for side in ("gauche", "droit"):
        dy, dz = COIN_T["avant"]
        rel = "enveloppe/coin_avant_%s.SLDPRT" % side
        p = existing(sw, rel)
        drop(p, "Vis tenaille")
        lip = [(PULLEY_Y, PULLEY_Z_FRONT, 3.4)] + [(RAIL_HOLE_Y, z, 2.4) for z in RAIL_Z if z > 92.7]
        s = Sketch(p, "Plan de droite")
        for y, z, d in lip:
            s.circle((0.0, y - dy, z - dz), d)
        sk = s.end("Esquisse Vis tenaille")
        cut_multi(p, sk, "Vis tenaille", sum(math.pi * d * d / 4 for _, _, d in lip) * 2.0, tol=1.5)
        done(p, rel)
        dy, dz = COIN_T["arriere"]
        rel = "enveloppe/coin_arriere_%s.SLDPRT" % side
        p = existing(sw, rel)
        drop(p, "Passage N20")
        s = Sketch(p, "Plan de droite")
        s.rect((0.0, PULLEY_Y - 6.5 - dy, PULLEY_Z_REAR - 5.5 - dz), (0.0, PULLEY_Y + 6.5 - dy, PULLEY_Z_REAR + 6.0 - dz))
        sk = s.end("Esquisse Passage N20")
        cut_multi(p, sk, "Passage N20", 13.0 * 2.0 * (-91.3 - (PULLEY_Z_REAR - 5.5)), tol=8.0)
        done(p, rel)


TOIT_X, TOIT_Z, TOIT_R = 64.0, 72.0, 3.0     # fente de la tête dans le toit (repère de la pièce : x = X, y = −Z)


def toit(sw):
    rel = "enveloppe/enveloppe_toit.SLDPRT"
    p = existing(sw, rel)
    drop(p, "Fente de la tete")
    s = Sketch(p, "Plan de face")
    s.rect((-TOIT_X, -111.0, 0.0), (TOIT_X, -TOIT_Z, 0.0), TOIT_R)
    sk = s.end("Esquisse Fente de la tete")
    area = 2 * TOIT_X * (107.7 - TOIT_Z) - 2 * (1 - math.pi / 4) * TOIT_R ** 2
    p.cut_through(sk, "Fente de la tete", area * 3.0, tol=2.0)
    done(p, rel)


def toit_dxf(msp, save_path, doc):
    """Bord avant du toit (v = −107,7 entre u ±126) coupé par la fente, coins intérieurs R3."""
    a = {"layer": "DECOUPE"}
    old = [e for e in msp if e.dxftype() == "LINE" and abs(e.dxf.start.y + 107.7) < 1e-6 and abs(e.dxf.end.y + 107.7) < 1e-6
           and abs(abs(e.dxf.start.x) - 126.0) < 1e-6 and abs(abs(e.dxf.end.x) - 126.0) < 1e-6]
    if not old:
        return 0
    for e in old:
        msp.delete_entity(e)
    x, z, r = TOIT_X, TOIT_Z, TOIT_R
    msp.add_line((-126.0, -107.7), (-x, -107.7), dxfattribs=a)
    msp.add_line((-x, -107.7), (-x, -z - r), dxfattribs=a)
    msp.add_arc((-x + r, -z - r), r, 90, 180, dxfattribs=a)
    msp.add_line((-x + r, -z), (x - r, -z), dxfattribs=a)
    msp.add_arc((x - r, -z - r), r, 0, 90, dxfattribs=a)
    msp.add_line((x, -z - r), (x, -107.7), dxfattribs=a)
    msp.add_line((x, -107.7), (126.0, -107.7), dxfattribs=a)
    return 7


def dxf():
    import ezdxf
    jobs = [("chassis/dxf/chassis_base.dxf", [(-sx * 8.0, CL_Z0 - 12.0, 3.3) for sx in (1, -1)]),
            ("enveloppe/dxf/enveloppe_flanc_gauche.dxf", flanc_pts(lambda z: -z)),
            ("enveloppe/dxf/enveloppe_flanc_droit.dxf", flanc_pts(lambda z: z))]
    for rel, pts in jobs:
        path = os.path.join(MECH, rel)
        doc = ezdxf.readfile(path)
        msp = doc.modelspace()
        have = {(round(e.dxf.center.x, 2), round(e.dxf.center.y, 2), round(e.dxf.radius, 3)) for e in msp if e.dxftype() == "CIRCLE"}
        n = 0
        for x, y, d in pts:
            k = (round(x, 2), round(y, 2), round(d / 2, 3))
            if k not in have:
                msp.add_circle((x, y), d / 2, dxfattribs={"layer": "DECOUPE"})
                n += 1
        if SAVE:
            doc.saveas(path)
        print("DXF", rel, "+%d cercles" % n, flush=True)
    path = os.path.join(MECH, "enveloppe", "dxf", "enveloppe_toit.dxf")
    doc = ezdxf.readfile(path)
    n = toit_dxf(doc.modelspace(), path, doc)
    if SAVE:
        doc.saveas(path)
    print("DXF enveloppe/dxf/enveloppe_toit.dxf : fente de la tête, %d entités" % n, flush=True)


if __name__ == "__main__":
    sw = app()
    only = [a for a in sys.argv[1:] if not a.startswith("--")]
    for f in (chassis, flancs, coins, toit):
        if not only or f.__name__ in only:
            f(sw)
    if not only or "dxf" in only:
        dxf()
