"""Volet de la trappe de la batterie (flanc gauche) : volet, montant de charnière, aimants.

Lancer avec SolidWorks 2026 ouvert :  python trappe_batterie.py [--no-save]
Construit `enveloppe/trappe_volet.SLDPRT` et `enveloppe/trappe_montant.SLDPRT` (pièces natives
dans le repère ROBOT, comme `cache_trappe_batterie`) ; ajoute au cache les logements des aimants
(`--cache`, une seule fois) ; élargit la trappe du flanc gauche et perce les trous du montant
(`--flanc`, une seule fois). README « Volet de la trappe ».

Repère ROBOT : X gauche (face extérieure du flanc à x 165), Y haut, Z avant. Unités : mm.

Principe :
- le volet (PETG 3 mm) bouche la trappe au ras du flanc, de z -51,1 à 50,8 ;
- il tourne autour d'un axe vertical côté avant (x 163, z 54,5), une tige acier Ø2 qui traverse
  les nœuds alternés du volet et du montant ; les nœuds sont rabotés à x 165 : rien ne dépasse
  du flanc ; ouverture vers l'extérieur jusqu'à ~120° (butée sur le montant) ;
- le montant remplit le bord avant de la trappe (élargie de z 53 à 62), sa semelle s'appuie
  derrière le flanc et y est vissée (2 vis M3, inserts) ; l'ensemble volet + montant + tige
  descend par le haut de la trappe avant la pose du toit, qui retient la tige ;
- fermé, l'arrière du volet repose sur le cache (butée vers l'intérieur) et y est tenu par
  2 paires d'aimants Ø6 × 2 (sous l'étiquette du cache) ; on l'ouvre par la lumière de prise.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "alimentation", "source"))
import swpart as S  # noqa: E402
from swpart import Part, Sketch, mod, typed, volume, bbox, MECH  # noqa: E402

# ------------------------------------------------------------------ cotes
X_IN, X_OUT = 162.0, 165.0            # faces du flanc (plexi 3)
TRAPPE_Z0, TRAPPE_Y = -51.6, 256.0     # bord arrière et bas de la trappe (inchangés)
TRAPPE_Z1 = 62.0                       # bord avant de la trappe, élargie (53 avant le volet)
Y_TOIT = 337.4                         # dessous du toit
JEU = 0.5                              # jeu du volet dans la trappe

AX_X, AX_Z = 163.0, 54.5               # axe de la charnière
R_NOEUD = 3.2                          # nœuds Ø6,4, rabotés à X_OUT
R_DEGAGE = 3.7                         # dégagement autour des nœuds de l'autre pièce
D_TIGE_FIXE, D_TIGE_VOLET = 2.0, 2.2   # tige acier Ø2 : serrée dans le montant, libre dans le volet
Y_BAS, Y_HAUT = 256.2, 337.0           # montant et nœuds
# nœuds, de bas en haut : (pièce, y0, y1) ; F2 couvre la bague et le liseré du vinyle (y 274-291)
NOEUDS = [("F", 256.2, 265.5), ("V", 266.0, 273.5), ("F", 274.0, 291.5),
          ("V", 292.0, 314.5), ("F", 315.0, 326.0), ("V", 326.5, 337.0)]

VOLET_Z0, VOLET_Z1 = TRAPPE_Z0 + JEU, AX_Z - R_DEGAGE     # -51,1 .. 50,8
VOLET_Y0, VOLET_Y1, VOLET_R = TRAPPE_Y + JEU, Y_HAUT, 2.5
AIMANT_D, AIMANT_P = 6.2, 2.1          # aimants Ø6 × 2 N52, collés
AIMANTS = [(272.0, -41.0), (321.0, -41.0)]                 # (y, z), sous l'étiquette du cache
PRISE = (294.0, 306.0, -29.0, -7.0, 5.5)                   # lumière de prise y0 y1 z0 z1 R

MONT_Z0, MONT_Z1 = AX_Z, TRAPPE_Z1 - 0.2                   # corps du montant dans le flanc
MONT_CHANFREIN = 3.0                                       # coin bas avant (congé R3 du flanc)
SEM_X0, SEM_Z0, SEM_Z1, SEM_Y0 = X_IN - 7.0, 58.5, 76.0, 256.5   # semelle derrière le flanc
VIS_Z, VIS_Y = 70.0, (268.0, 326.0)    # vis M3 du montant (inserts M3 × 5,7)
INSERT_D, INSERT_P = 4.0, 6.5

BLACK = (30, 30, 32)


# ------------------------------------------------------------ aires utiles
def area(inside, x0, x1, z0, z1, n=1200):
    """Aire (mm2) de la région inside(x, z) dans la boîte, sur une grille fine."""
    xs = np.linspace(x0, x1, n, endpoint=False) + (x1 - x0) / (2 * n)
    zs = np.linspace(z0, z1, n, endpoint=False) + (z1 - z0) / (2 * n)
    X, Z = np.meshgrid(xs, zs)
    return float(inside(X, Z).sum()) * (x1 - x0) * (z1 - z0) / (n * n)


def disc(r):
    return lambda X, Z: (X - AX_X) ** 2 + (Z - AX_Z) ** 2 <= r * r


def segment(r, d):
    return r * r * math.acos(d / r) - d * math.sqrt(r * r - d * d)


def lengths(kind):
    return sum(y1 - y0 for k, y0, y1 in NOEUDS if k == kind)


# ------------------------------------------------------------ fonctions
def feature(p, sketch, name, make, dv, tol, check=None):
    """Comme swpart.Part._feature, plus un contrôle de boîte englobante (sens de la 1re fonction)."""
    print("  ...", name, flush=True)
    v0, _ = volume(p.doc)
    last = None
    for flip in (False, True):
        p.doc.ClearSelection2(True)
        p.select(sketch, "SKETCH")
        f = typed(make(flip), mod.IFeature)
        if f is None:
            continue
        v, n = volume(p.doc)
        last = (v - v0, n, bbox(p.doc) if n else None)
        if abs((v - v0) - dv) <= tol + abs(dv) * 1e-4 and n == 1 and (check is None or check(bbox(p.doc))):
            f.Name = name
            p.log.append((name, round(v - v0, 2)))
            return f
        p.delete(f)
    raise RuntimeError("%s : volume %+.2f attendu, obtenu %s" % (name, dv, last))


def boss(p, sk, name, depth, dv, tol=0.5, check=None):
    d = depth / 1000.0
    return feature(p, sk, name, lambda flip: p.fm.FeatureExtrusion3(
        True, False, flip, 0, 0, d, 0, False, False, False, False, 0, 0, False, False, False, False,
        True, True, True, 0, 0, False), dv, tol, check)


def cut(p, sk, name, depth, dv, tol=0.5, check=None):
    d = depth / 1000.0
    return feature(p, sk, name, lambda flip: p.fm.FeatureCut4(
        True, False, flip, 0, 0, d, 0, False, False, False, False, 0, 0, False, False, False, False,
        False, True, True, True, True, False, 0, 0, False, False), -dv, tol, check)


def near(a, b):
    return abs(a - b) < 0.01


def noeuds(p, kind, r, label, dv_area):
    """Un cylindre d'axe Y par nœud de `kind`, de rayon r ; dv_area = aire ajoutée par mm."""
    for i, (k, y0, y1) in enumerate([n for n in NOEUDS if n[0] == kind]):
        pl = p.plane(1, y0, "Plan %s %d" % (label, i + 1))
        s = Sketch(p, pl)
        s.circle((AX_X, y0, AX_Z), 2 * r)
        boss(p, s.end("Esquisse %s %d" % (label, i + 1)), "%s %d" % (label, i + 1), y1 - y0,
             dv_area * (y1 - y0), tol=2)


def rabot(p, kind):
    """Rabote les nœuds au ras de la face extérieure du flanc."""
    pl = p.plane(0, X_OUT, "Plan face exterieure")
    s = Sketch(p, pl)
    s.rect((X_OUT, Y_BAS - 1, AX_Z - R_NOEUD - 1), (X_OUT, Y_HAUT + 1, AX_Z + R_NOEUD + 1))
    cut(p, s.end("Esquisse Rabot des noeuds"), "Rabot des noeuds", 2 * R_NOEUD,
        segment(R_NOEUD, X_OUT - AX_X) * lengths(kind), tol=1)


def tige(p, d, kind):
    s = Sketch(p, p.plane(1, Y_BAS, "Plan bas des noeuds"))
    s.circle((AX_X, Y_BAS, AX_Z), d)
    cut(p, s.end("Esquisse Passage de la tige"), "Passage de la tige", Y_HAUT - Y_BAS,
        math.pi * d * d / 4 * lengths(kind), tol=1)


def finish(p, props):
    p.body_color(BLACK)
    p.hide_planes()
    p.props(props)
    p.doc.ForceRebuild3(False)


# ------------------------------------------------------------------ volet
def volet(sw):
    p = Part(sw, os.path.join(MECH, "_templates", "Piece.PRTDOT"))
    pl = p.plane(0, X_IN, "Plan face interieure")

    s = Sketch(p, pl)
    s.rect((X_IN, VOLET_Y0, VOLET_Z0), (X_IN, VOLET_Y1, VOLET_Z1), VOLET_R)
    a = S.rounded_area(VOLET_Z1 - VOLET_Z0, VOLET_Y1 - VOLET_Y0, VOLET_R)
    boss(p, s.end("Esquisse Panneau"), "Panneau", X_OUT - X_IN, a * 3, tol=1,
         check=lambda b: near(b[0], X_IN) and near(b[3], X_OUT))

    # pattes qui relient le panneau aux nœuds du volet
    for i, (k, y0, y1) in enumerate([n for n in NOEUDS if n[0] == "V"]):
        s = Sketch(p, p.plane(1, y0, "Plan patte %d" % (i + 1)))
        s.rect((X_IN, y0, VOLET_Z1), (X_OUT, y0, AX_Z))
        boss(p, s.end("Esquisse Patte %d" % (i + 1)), "Patte %d" % (i + 1), y1 - y0,
             3 * (AX_Z - VOLET_Z1) * (y1 - y0), tol=1)

    bridge = lambda X, Z: (X >= X_IN) & (X <= X_OUT) & (Z >= VOLET_Z1) & (Z <= AX_Z)
    add = math.pi * R_NOEUD ** 2 - area(lambda X, Z: disc(R_NOEUD)(X, Z) & bridge(X, Z),
                                        AX_X - 4, AX_X + 4, AX_Z - 4, AX_Z + 4)
    noeuds(p, "V", R_NOEUD, "Noeud", add)
    rabot(p, "V")
    tige(p, D_TIGE_VOLET, "V")

    s = Sketch(p, pl)
    for y, z in AIMANTS:
        s.circle((X_IN, y, z), AIMANT_D)
    cut(p, s.end("Esquisse Logements aimants"), "Logements aimants", AIMANT_P,
        2 * math.pi * AIMANT_D ** 2 / 4 * AIMANT_P, tol=1)

    y0, y1, z0, z1, r = PRISE
    s = Sketch(p, pl)
    s.rect((X_IN, y0, z0), (X_IN, y1, z1), r)
    cut(p, s.end("Esquisse Lumiere de prise"), "Lumiere de prise", X_OUT - X_IN,
        S.rounded_area(z1 - z0, y1 - y0, r) * 3, tol=1)

    finish(p, {"Description": "Volet de la trappe batterie (flanc gauche), charniere avant, aimants",
               "Matiere": "PETG noir", "Procede": "impression 3D, face exterieure sur le plateau"})
    return p


# ---------------------------------------------------------------- montant
def montant(sw):
    p = Part(sw, os.path.join(MECH, "_templates", "Piece.PRTDOT"))
    pl = p.plane(0, X_IN, "Plan face interieure")

    s = Sketch(p, pl)
    s.rect((X_IN, Y_BAS, MONT_Z0), (X_IN, Y_HAUT, MONT_Z1))
    boss(p, s.end("Esquisse Corps"), "Corps", X_OUT - X_IN, (MONT_Z1 - MONT_Z0) * (Y_HAUT - Y_BAS) * 3, tol=1,
         check=lambda b: near(b[0], X_IN) and near(b[3], X_OUT))

    c = MONT_CHANFREIN
    s = Sketch(p, pl)
    s.poly([(X_IN, Y_BAS, MONT_Z1), (X_IN, Y_BAS, MONT_Z1 - c), (X_IN, Y_BAS + c, MONT_Z1)])
    cut(p, s.end("Esquisse Chanfrein bas avant"), "Chanfrein bas avant", X_OUT - X_IN, c * c / 2 * 3, tol=0.5)

    s = Sketch(p, pl)
    s.rect((X_IN, SEM_Y0, SEM_Z0), (X_IN, Y_HAUT, SEM_Z1))
    boss(p, s.end("Esquisse Semelle"), "Semelle", X_IN - SEM_X0, (SEM_Z1 - SEM_Z0) * (Y_HAUT - SEM_Y0) * 7, tol=1)

    body = lambda X, Z: (X >= X_IN) & (X <= X_OUT) & (Z >= MONT_Z0)
    add = math.pi * R_NOEUD ** 2 - area(lambda X, Z: disc(R_NOEUD)(X, Z) & body(X, Z),
                                        AX_X - 4, AX_X + 4, AX_Z - 4, AX_Z + 4)
    noeuds(p, "F", R_NOEUD, "Noeud", add)

    # dégagement des nœuds du volet (avec 0,5 mm de jeu en bout)
    rem = area(lambda X, Z: disc(R_DEGAGE)(X, Z) & body(X, Z), AX_X - 4, AX_X + 4, AX_Z - 4, AX_Z + 4)
    for i, (k, y0, y1) in enumerate([n for n in NOEUDS if n[0] == "V"]):
        y0, y1 = y0 - JEU, min(y1 + JEU, Y_HAUT)
        s = Sketch(p, p.plane(1, y0, "Plan degagement %d" % (i + 1)))
        s.circle((AX_X, y0, AX_Z), 2 * R_DEGAGE)
        cut(p, s.end("Esquisse Degagement %d" % (i + 1)), "Degagement %d" % (i + 1), y1 - y0, rem * (y1 - y0), tol=2)

    rabot(p, "F")
    tige(p, D_TIGE_FIXE, "F")

    s = Sketch(p, pl)
    for y in VIS_Y:
        s.circle((X_IN, y, VIS_Z), INSERT_D)
    cut(p, s.end("Esquisse Logements des inserts M3"), "Logements des inserts M3", INSERT_P,
        2 * math.pi * INSERT_D ** 2 / 4 * INSERT_P, tol=1)

    finish(p, {"Description": "Montant de charniere du volet de la trappe batterie, visse au flanc gauche",
               "Matiere": "PETG noir", "Procede": "impression 3D, semelle sur le plateau ; 2 inserts M3 x 5,7"})
    return p


# ------------------------------------------------- pièces existantes
def existing(sw, rel):
    r = sw.OpenDoc6(os.path.join(MECH, rel), 1, 1, "", 0, 0)
    doc = typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)
    p = Part.__new__(Part)
    p.sw, p.doc = sw, doc
    p.ext = typed(doc.Extension, mod.IModelDocExtension)
    p.fm = typed(doc.FeatureManager, mod.IFeatureManager)
    p.skm = typed(doc.SketchManager, mod.ISketchManager)
    org = [f.Name for f in p.features() if f.GetTypeName2() == "OriginProfileFeature"][0]
    p.origin = "Point1@" + org
    p.log = []
    return p


def cache(sw):
    """Logements des aimants sous l'étiquette du cache, et bossages au dos de la plaque."""
    p = existing(sw, os.path.join("enveloppe", "cache_trappe_batterie.SLDPRT"))
    s = Sketch(p, p.plane(0, 159.0, "Plan dos plaque"))
    for y, z in AIMANTS:
        s.circle((159.0, y, z), 10.0)
    boss(p, s.end("Esquisse Bossages aimants"), "Bossages aimants", 2.0, 2 * math.pi * 25 * 2.0, tol=1,
         check=lambda b: near(b[0], 151.0))
    s = Sketch(p, p.plane(0, 161.6, "Plan fond etiquette"))
    for y, z in AIMANTS:
        s.circle((161.6, y, z), AIMANT_D)
    cut(p, s.end("Esquisse Logements aimants"), "Logements aimants", AIMANT_P,
        2 * math.pi * AIMANT_D ** 2 / 4 * AIMANT_P, tol=1)
    p.hide_planes()
    p.doc.ForceRebuild3(False)
    return p


def flanc(sw):
    """Trappe élargie jusqu'à z 62 et trous des vis du montant (repère de la pièce : u = -z)."""
    p = existing(sw, os.path.join("enveloppe", "enveloppe_flanc_gauche.SLDPRT"))
    v0, _ = volume(p.doc)
    f = [f for f in p.features() if f.Name == "Esquisse Trappe batterie"][0]
    d = f.GetFirstDisplayDimension()
    while d is not None:
        dim = typed(typed(d, mod.IDisplayDimension).GetDimension2(0), mod.IDimension)
        if dim.Name == "Largeur 1":
            dim.SetSystemValue3((TRAPPE_Z1 - TRAPPE_Z0) / 1000.0, 1, None)
        d = f.GetNextDisplayDimension(d)
    p.doc.ForceRebuild3(False)
    v1, _ = volume(p.doc)
    b = bbox(p.doc)
    expect = (TRAPPE_Z1 - 53.0) * (337.5 - TRAPPE_Y) * 3
    if abs((v0 - v1) - expect) > 30:
        raise RuntimeError("trappe elargie : %.1f retires, %.1f attendus" % (v0 - v1, expect))
    p.log.append(("Trappe batterie elargie", round(v1 - v0, 2)))
    s = Sketch(p, "Plan de face")
    for y in VIS_Y:
        s.circle((-VIS_Z, y, 0), 3.4)
    cut(p, s.end("Esquisse Trous montant trappe"), "Trous montant trappe", 3.0, 2 * math.pi * 1.7 ** 2 * 3, tol=0.5)
    return p


def main():
    sw = S.app()
    saisie = sw.GetUserPreferenceToggle(10)     # « Saisir la valeur de cote » : une boîte par cote
    sw.SetUserPreferenceToggle(10, False)
    try:
        build(sw)
    finally:
        sw.SetUserPreferenceToggle(10, saisie)


def build(sw):
    save = "--no-save" not in sys.argv
    out = []
    if "--cache" in sys.argv:
        out.append(("cache", cache(sw), None))
    if "--flanc" in sys.argv:
        out.append(("flanc", flanc(sw), None))
    out.append(("volet", volet(sw), os.path.join("enveloppe", "trappe_volet.SLDPRT")))
    out.append(("montant", montant(sw), os.path.join("enveloppe", "trappe_montant.SLDPRT")))
    for name, p, rel in out:
        print(name, p.log, "volume %.1f" % volume(p.doc)[0], [round(v, 2) for v in bbox(p.doc)])
        if save:
            if rel:
                print(p.save(rel))
            else:
                r = p.doc.Save3(1, 0, 0)
                assert (r[0] if isinstance(r, tuple) else r), name


if __name__ == "__main__":
    main()
