"""Volet de la trappe de la batterie (flanc gauche) : pièces, liaisons, découpes.

Lancer avec SolidWorks 2026 ouvert, **sans** `ROBOT` ni `enveloppe` ouverts (le script refuse
sinon) :  python trappe_batterie.py [--no-save] [--flanc] [--only=nom,...]
Construit, dans `enveloppe/` (pièces natives dans le repère ROBOT) :
- `trappe_volet` (plexi fumé 3, laser, le même que le flanc), `trappe_charniere` (PETG, collée
  derrière le volet, porte ses nœuds et les aimants du volet), `vinyle_trappe_orange` et
  `_jaune` (la bague et le liseré continuent sur le volet), `aimant_8x3`, `trappe_tige` (axe
  Ø2), `trappe_montant` (PETG : charnière fixe, semelle vissée au flanc, butée aimantée) ;
- `volet_trappe.SLDASM` (volet, charnière, vinyles, 2 aimants : un seul solide qui tourne) et
  `trappe_batterie.SLDASM` (montant, tige et 2 aimants fixes, volet lié par un **pivot** :
  coaxiale sur la tige + coïncidence des faces hautes, et une **butée** : angle limite 0 à
  OUVERTURE_MAX) ;
- dans `enveloppe.SLDASM` : `trappe_batterie` **flexible** (on fait tourner le volet à la souris,
  jusque dans ROBOT), sans le cache ni ses aimants (supprimés), écran et cadre à `ECR_Y` ;
- `dxf/enveloppe_trappe_volet.dxf`, `vinyle/vinyle_trappe.svg`, STL du montant et de la charnière.
`--flanc` : règle le flanc gauche (trappe z ±54, trous du montant à l'arrière, fenêtre et trous
de l'écran à `ECR_Y`) et réexporte son DXF. README « Volet de la trappe ».

Repère ROBOT : X gauche (face extérieure du flanc à x 165), Y haut, Z avant. Unités : mm.
**Toutes les cotes en travers du flanc sont données en u = -z** (u croît vers l'arrière, vers la
charnière) ; `SketchU` les remet en z. C'est aussi le u des DXF du flanc (vus de l'extérieur).

Principe :
- le volet est une pièce du flanc : même plexi fumé, au ras, 0,5 mm de jeu, la bague orange et
  le liseré jaune passent dessus ; seuls se voient deux traits de 0,5 mm, la lumière de prise et
  la ligne noire des nœuds, dans l'esprit des coins noirs ;
- la trappe (z -54 à 54) est centrée sur l'axe des roues et a la largeur de la fenêtre de
  l'écran ; le volet tourne autour d'un axe vertical **côté arrière** (x 163, z -46,5), une tige
  acier Ø2 qui traverse les nœuds alternés de la charnière du volet et du montant ; les nœuds sont
  rabotés à x 165 : rien ne dépasse du flanc ; ouverture vers l'extérieur jusqu'à OUVERTURE_MAX,
  le volet ouvert reste derrière la batterie, qui sort devant lui ;
- le montant remplit le bord arrière de la trappe (z -54 à -46,7), sa semelle s'appuie derrière
  le flanc et y est vissée (2 vis M3, inserts) ; l'ensemble descend par le haut de la trappe
  avant la pose du toit, qui retient la tige ;
- fermé, la charnière du volet repose sur la **butée** du montant (vers l'intérieur) ; 2 aimants
  Ø8 × 3 collés sur le volet, dans la charnière, font face à 2 aimants noyés dans la butée, à
  0,3 mm : le volet est tenu ; on l'ouvre par la lumière de prise, près du bord libre (avant).
  Les aimants sont à 9,6 mm de l'axe : la place libre est là (derrière la batterie, z < -28).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "alimentation", "source"))
import swpart as S  # noqa: E402
from swpart import Part, Sketch, mod, typed, volume, bbox, MECH  # noqa: E402

# ------------------------------------------------------------------ cotes (u = -z)
X_IN, X_OUT = 162.0, 165.0            # faces du flanc (plexi 3)
TRAPPE_U0, TRAPPE_U1 = -54.0, 54.0     # bords avant (libre) et arrière (charnière) de la trappe
TRAPPE_Y = 256.0                       # bas de la trappe
Y_TOIT = 337.4                         # dessous du toit
JEU = 0.5                              # jeu du volet dans la trappe
BATTERIE_U = 28.0                      # la batterie occupe u -50 à 28 (z -28 à 50), x 28,5 à 149,5
MARGE = 3.0                            # marge aux volumes balayés

AX_X, AX_U = 163.0, 46.5               # axe de la charnière (z -46,5)
R_NOEUD = 3.2                          # nœuds Ø6,4, rabotés à X_OUT
R_DEGAGE = 3.7                         # dégagement autour des nœuds de l'autre pièce
D_TIGE_FIXE, D_TIGE_VOLET = 2.0, 2.2   # tige acier Ø2 : serrée dans le montant, libre dans le volet
Y_BAS, Y_HAUT = 256.2, 337.0           # montant et nœuds
# nœuds, de bas en haut : (pièce, y0, y1) ; F2 couvre la bague et le liseré du vinyle (y 274-291)
NOEUDS = [("F", 256.2, 265.5), ("V", 266.0, 273.5), ("F", 274.0, 291.5),
          ("V", 292.0, 314.5), ("F", 315.0, 326.0), ("V", 326.5, 337.0)]

VOLET_U0, VOLET_U1 = TRAPPE_U0 + JEU, AX_U - R_DEGAGE     # -53,5 .. 42,8 (z 53,5 .. -42,8)
VOLET_Y0, VOLET_Y1, VOLET_R = TRAPPE_Y + JEU, Y_HAUT, 2.5
PRISE = (296.0, 306.0, -48.0, -26.0, 4.5)                  # lumière de prise y0 y1 u0 u1 R (z 26 à 48)
CHARN_U0 = 20.0                        # charnière collée derrière le volet de u 20 au bord du volet
T_CHARN = 3.0
BAGUE_Y, LISERE_Y = (280.0, 290.0), (275.0, 277.5)         # livrée (README « Livrée »)
T_VINYLE = 0.1
OUVERTURE_MAX = 90.0                   # butée de la liaison : vers l'extérieur seulement

MONT_U0, MONT_U1 = AX_U, TRAPPE_U1 - 0.2                   # corps du montant dans le flanc
MONT_CHANFREIN = 3.0                                       # coin bas (congé R3 du flanc)
SEM_X0, SEM_U1, SEM_Y0 = X_IN - 7.0, 76.0, 256.5   # semelle derrière le flanc, jusqu'à z -76
SEM_U0 = MONT_U1 - 3.3                 # 50,5 : la semelle prend le corps sur 3,3 mm (un seul solide)
VIS_U, VIS_Y = 70.0, (268.0, 326.0)    # vis M3 du montant (inserts M3 × 5,7)
INSERT_D, INSERT_P = 4.0, 6.5
X_BUTEE = X_IN - T_CHARN               # 159 : face de la butée = dos de la charnière du volet
BUTEE_X0 = X_BUTEE - 7.0               # 152
BUTEE_U0 = BATTERIE_U + MARGE          # 31 : la butée reste à 3 mm du passage de la batterie
BUTEE_U1 = SEM_U0 + 1.5                # recouvre la semelle de 1,5 mm (fusion des corps)

AIMANT_D, AIMANT_H = 8.0, 3.0          # aimants disque Ø8 × 3 N52
AIMANT_JEU = 0.3                       # entre les deux aimants, volet fermé
AIMANT_U = (BUTEE_U0 + VOLET_U1) / 2   # 36,9 : milieu de la butée sous la charnière
AIMANT_Y = (268.0, 325.0)
X_AIMANT_VOLET = X_IN - AIMANT_H       # 159 : collé sur le volet, dans un trou de la charnière
X_AIMANT_BUTEE = X_BUTEE - AIMANT_JEU - AIMANT_H           # 155,7 : noyé dans la butée
LOGE_D = AIMANT_D + 0.2

BLACK = (30, 30, 32)
FUME = [0.298, 0.31, 0.337, 1.0, 1.0, 0.5, 0.312, 0.0, 0.0]     # couleur du flanc
ORANGE, JAUNE, ACIER = (232, 80, 30), (246, 198, 25), (170, 172, 178)

# flanc gauche et écran (enveloppe.py : mêmes valeurs)
ECR_Y = 173.5                          # centre de l'écran ; fenêtre 108 × 65, trous du cadre à ±66, ±30
ECR_Y_AVANT = 211.0
# bague et liseré du flanc (vinyle_orange, vinyle_jaune) : coupés de u -54 (bord libre de la trappe)
# à u 45 (1,5 mm avant l'axe) ; le morceau arrière couvre le montant et son nœud fixe, comme avant
VINYLE_COUPE_U0, VINYLE_COUPE_U1 = TRAPPE_U0, AX_U - 1.5

assert BUTEE_U0 >= BATTERIE_U + MARGE and AIMANT_U - LOGE_D / 2 >= BUTEE_U0
assert AIMANT_U + LOGE_D / 2 <= VOLET_U1 and AIMANT_U - LOGE_D / 2 >= CHARN_U0
assert PRISE[3] + PRISE[4] < CHARN_U0                      # la prise reste hors de la charnière


class SketchU(Sketch):
    """Esquisse dont les points sont donnés en (x, y, u) : z = -u."""

    def s(self, p):
        return Sketch.s(self, (p[0], p[1], -p[2]))


# ------------------------------------------------------------ aires utiles
def area(inside, x0, x1, u0, u1, n=1200):
    """Aire (mm2) de la région inside(x, u) dans la boîte, sur une grille fine."""
    xs = np.linspace(x0, x1, n, endpoint=False) + (x1 - x0) / (2 * n)
    us = np.linspace(u0, u1, n, endpoint=False) + (u1 - u0) / (2 * n)
    X, U = np.meshgrid(xs, us)
    return float(inside(X, U).sum()) * (x1 - x0) * (u1 - u0) / (n * n)


def disc(r):
    return lambda X, U: (X - AX_X) ** 2 + (U - AX_U) ** 2 <= r * r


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
        s = SketchU(p, pl)
        s.circle((AX_X, y0, AX_U), 2 * r)
        boss(p, s.end("Esquisse %s %d" % (label, i + 1)), "%s %d" % (label, i + 1), y1 - y0,
             dv_area * (y1 - y0), tol=2)


def rabot(p, kind):
    """Rabote les nœuds au ras de la face extérieure du flanc."""
    pl = p.plane(0, X_OUT, "Plan face exterieure")
    s = SketchU(p, pl)
    s.rect((X_OUT, Y_BAS - 1, AX_U - R_NOEUD - 1), (X_OUT, Y_HAUT + 1, AX_U + R_NOEUD + 1))
    cut(p, s.end("Esquisse Rabot des noeuds"), "Rabot des noeuds", 2 * R_NOEUD,
        segment(R_NOEUD, X_OUT - AX_X) * lengths(kind), tol=1)


def tige(p, d, kind):
    s = SketchU(p, p.plane(1, Y_BAS, "Plan bas des noeuds"))
    s.circle((AX_X, Y_BAS, AX_U), d)
    cut(p, s.end("Esquisse Passage de la tige"), "Passage de la tige", Y_HAUT - Y_BAS,
        math.pi * d * d / 4 * lengths(kind), tol=1)


def finish(p, color, props):
    if len(color) == 3:
        p.body_color(color)
    else:
        p.doc.MaterialPropertyValues = S.VARIANT(S.ARR, color)
    p.hide_planes()
    p.props(props)
    p.doc.ForceRebuild3(False)


# ------------------------------------------------------------------ volet
def new_part(sw):
    return Part(sw, os.path.join(MECH, "_templates", "Piece.PRTDOT"))


def volet(sw):
    """Panneau de plexi fumé du volet, au ras du flanc ; la lumière de prise au-dessus de la bague."""
    p = new_part(sw)
    pl = p.plane(0, X_IN, "Plan face interieure")
    s = SketchU(p, pl)
    s.rect((X_IN, VOLET_Y0, VOLET_U0), (X_IN, VOLET_Y1, VOLET_U1), VOLET_R)
    a = S.rounded_area(VOLET_U1 - VOLET_U0, VOLET_Y1 - VOLET_Y0, VOLET_R)
    boss(p, s.end("Esquisse Panneau"), "Panneau", X_OUT - X_IN, a * 3, tol=1,
         check=lambda b: near(b[0], X_IN) and near(b[3], X_OUT))
    y0, y1, u0, u1, r = PRISE
    s = SketchU(p, pl)
    s.rect((X_IN, y0, u0), (X_IN, y1, u1), r)
    cut(p, s.end("Esquisse Lumiere de prise"), "Lumiere de prise", X_OUT - X_IN,
        S.rounded_area(u1 - u0, y1 - y0, r) * 3, tol=1)
    finish(p, FUME, {"Description": "Volet de la trappe batterie (flanc gauche) : panneau",
                     "Matiere": "PMMA coule fume gris 3 mm (plaque des flancs)", "Procede": "decoupe laser (dxf/enveloppe_trappe_volet.dxf)"})
    return p


def charniere(sw):
    """Charnière du volet : semelle collée derrière le bord arrière du volet, pattes, nœuds, trous des aimants."""
    p = new_part(sw)
    pl = p.plane(0, X_IN, "Plan face interieure")
    s = SketchU(p, pl)
    s.rect((X_IN, VOLET_Y0, CHARN_U0), (X_IN, VOLET_Y1, VOLET_U1))
    boss(p, s.end("Esquisse Semelle collee"), "Semelle collee", T_CHARN,
         (VOLET_U1 - CHARN_U0) * (VOLET_Y1 - VOLET_Y0) * T_CHARN, tol=1,
         check=lambda b: near(b[0], X_IN - T_CHARN) and near(b[3], X_IN))
    x0 = X_IN - T_CHARN
    for i, (k, y0, y1) in enumerate([n for n in NOEUDS if n[0] == "V"]):
        s = SketchU(p, p.plane(1, y0, "Plan patte %d" % (i + 1)))
        s.rect((x0, y0, VOLET_U1), (X_OUT, y0, AX_U))
        boss(p, s.end("Esquisse Patte %d" % (i + 1)), "Patte %d" % (i + 1), y1 - y0,
             (X_OUT - x0) * (AX_U - VOLET_U1) * (y1 - y0), tol=1)
    bridge = lambda X, U: (X >= x0) & (X <= X_OUT) & (U >= VOLET_U1) & (U <= AX_U)
    add = math.pi * R_NOEUD ** 2 - area(lambda X, U: disc(R_NOEUD)(X, U) & bridge(X, U),
                                        AX_X - 4, AX_X + 4, AX_U - 4, AX_U + 4)
    noeuds(p, "V", R_NOEUD, "Noeud", add)
    rabot(p, "V")
    tige(p, D_TIGE_VOLET, "V")
    s = SketchU(p, pl)
    for y in AIMANT_Y:
        s.circle((X_IN, y, AIMANT_U), LOGE_D)
    cut(p, s.end("Esquisse Trous des aimants"), "Trous des aimants", T_CHARN,
        2 * math.pi * LOGE_D ** 2 / 4 * T_CHARN, tol=1)
    finish(p, BLACK, {"Description": "Charniere du volet de la trappe batterie, collee derriere le panneau",
                      "Matiere": "PETG noir", "Procede": "impression 3D, face collee sur le plateau ; colle epoxy sur le plexi"})
    return p


def plaque_mince(sw, y0, y1, color, desc):
    """Vinyle de la livrée posé sur le volet (0,1 mm), toute la largeur du panneau."""
    p = new_part(sw)
    s = SketchU(p, p.plane(0, X_OUT, "Plan face exterieure"))
    s.rect((X_OUT, y0, VOLET_U0), (X_OUT, y1, VOLET_U1))
    boss(p, s.end("Esquisse Vinyle"), "Vinyle", T_VINYLE, (VOLET_U1 - VOLET_U0) * (y1 - y0) * T_VINYLE, tol=0.05,
         check=lambda b: near(b[0], X_OUT) and near(b[3], X_OUT + T_VINYLE))
    finish(p, color, {"Description": desc, "Matiere": "vinyle adhesif", "Procede": "plotter (vinyle/vinyle_trappe.svg)"})
    return p


def aimant(sw):
    """Aimant disque Ø8 × 3, axe X, de x 0 à 3 (placé dans les assemblages)."""
    p = new_part(sw)
    s = Sketch(p, "Right Plane")
    s.circle((0, 0, 0), AIMANT_D)
    boss(p, s.end("Esquisse Aimant"), "Aimant", AIMANT_H, math.pi * AIMANT_D ** 2 / 4 * AIMANT_H, tol=0.1,
         check=lambda b: near(b[0], 0) and near(b[3], AIMANT_H))
    finish(p, ACIER, {"Description": "Aimant neodyme disque 8 x 3 mm N52", "Matiere": "NdFeB", "Procede": "achat"})
    return p


def tige_piece(sw):
    p = new_part(sw)
    s = SketchU(p, p.plane(1, TRAPPE_Y, "Plan bas"))
    s.circle((AX_X, TRAPPE_Y, AX_U), D_TIGE_FIXE)
    boss(p, s.end("Esquisse Tige"), "Tige", Y_HAUT - TRAPPE_Y, math.pi * Y_HAUT - math.pi * TRAPPE_Y, tol=0.2,
         check=lambda b: near(b[1], TRAPPE_Y) and near(b[4], Y_HAUT))
    finish(p, ACIER, {"Description": "Axe de la charniere du volet de la trappe batterie",
                      "Matiere": "acier Ø2 (corde a piano)", "Procede": "achat, coupe a 81 mm"})
    return p

# ---------------------------------------------------------------- montant
def montant(sw):
    p = new_part(sw)
    pl = p.plane(0, X_IN, "Plan face interieure")

    s = SketchU(p, pl)
    s.rect((X_IN, Y_BAS, MONT_U0), (X_IN, Y_HAUT, MONT_U1))
    boss(p, s.end("Esquisse Corps"), "Corps", X_OUT - X_IN, (MONT_U1 - MONT_U0) * (Y_HAUT - Y_BAS) * 3, tol=1,
         check=lambda b: near(b[0], X_IN) and near(b[3], X_OUT))

    c = MONT_CHANFREIN
    s = SketchU(p, pl)
    s.poly([(X_IN, Y_BAS, MONT_U1), (X_IN, Y_BAS, MONT_U1 - c), (X_IN, Y_BAS + c, MONT_U1)])
    cut(p, s.end("Esquisse Chanfrein bas"), "Chanfrein bas", X_OUT - X_IN, c * c / 2 * 3, tol=0.5)

    s = SketchU(p, pl)
    s.rect((X_IN, SEM_Y0, SEM_U0), (X_IN, Y_HAUT, SEM_U1))
    boss(p, s.end("Esquisse Semelle"), "Semelle", X_IN - SEM_X0, (SEM_U1 - SEM_U0) * (Y_HAUT - SEM_Y0) * 7, tol=1)

    # butée : derrière la charnière du volet, de 3 mm du passage de la batterie jusqu'à la semelle
    s = SketchU(p, p.plane(0, X_BUTEE, "Plan face butee"))
    s.rect((X_BUTEE, SEM_Y0, BUTEE_U0), (X_BUTEE, Y_HAUT, BUTEE_U1))
    recouvrement = (BUTEE_U1 - SEM_U0) * (X_BUTEE - SEM_X0) * (Y_HAUT - SEM_Y0)
    boss(p, s.end("Esquisse Butee"), "Butee", X_BUTEE - BUTEE_X0,
         (BUTEE_U1 - BUTEE_U0) * (Y_HAUT - SEM_Y0) * (X_BUTEE - BUTEE_X0) - recouvrement, tol=2,
         check=lambda b: near(b[0], BUTEE_X0))

    body = lambda X, U: (X >= X_IN) & (X <= X_OUT) & (U >= MONT_U0)
    add = math.pi * R_NOEUD ** 2 - area(lambda X, U: disc(R_NOEUD)(X, U) & body(X, U),
                                        AX_X - 4, AX_X + 4, AX_U - 4, AX_U + 4)
    noeuds(p, "F", R_NOEUD, "Noeud", add)

    # dégagement des nœuds du volet (avec 0,5 mm de jeu en bout) ; la butée (x ≤ 159) est hors de portée
    rem = area(lambda X, U: disc(R_DEGAGE)(X, U) & body(X, U), AX_X - 4, AX_X + 4, AX_U - 4, AX_U + 4)
    for i, (k, y0, y1) in enumerate([n for n in NOEUDS if n[0] == "V"]):
        y0, y1 = y0 - JEU, min(y1 + JEU, Y_HAUT)
        s = SketchU(p, p.plane(1, y0, "Plan degagement %d" % (i + 1)))
        s.circle((AX_X, y0, AX_U), 2 * R_DEGAGE)
        cut(p, s.end("Esquisse Degagement %d" % (i + 1)), "Degagement %d" % (i + 1), y1 - y0, rem * (y1 - y0), tol=2)

    rabot(p, "F")
    tige(p, D_TIGE_FIXE, "F")

    s = SketchU(p, pl)
    for y in VIS_Y:
        s.circle((X_IN, y, VIS_U), INSERT_D)
    cut(p, s.end("Esquisse Logements des inserts M3"), "Logements des inserts M3", INSERT_P,
        2 * math.pi * INSERT_D ** 2 / 4 * INSERT_P, tol=1)

    s = SketchU(p, "Plan face butee")
    for y in AIMANT_Y:
        s.circle((X_BUTEE, y, AIMANT_U), LOGE_D)
    prof = X_BUTEE - X_AIMANT_BUTEE
    cut(p, s.end("Esquisse Logements des aimants"), "Logements des aimants", prof,
        2 * math.pi * LOGE_D ** 2 / 4 * prof, tol=1)

    finish(p, BLACK, {"Description": "Montant de charniere du volet de la trappe batterie, visse au flanc gauche, butee aimantee",
               "Matiere": "PETG noir", "Procede": "impression 3D, semelle sur le plateau ; 2 inserts M3 x 5,7 ; 2 aimants 8 x 3 colles"})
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


def set_dims(p, feature, values):
    """Change des cotes d'une fonction, chacune vérifiée après reconstruction."""
    f = [f for f in p.features() if f.Name == feature][0]
    d = f.GetFirstDisplayDimension()
    dims = {}
    while d is not None:
        dim = typed(typed(d, mod.IDisplayDimension).GetDimension2(0), mod.IDimension)
        if dim.Name in values:
            dim.SetSystemValue3(values[dim.Name] / 1000.0, 1, None)
            dims[dim.Name] = dim
        d = f.GetNextDisplayDimension(d)
    p.doc.ForceRebuild3(False)
    missing = set(values) - set(dims)
    if missing:
        raise RuntimeError("%s : cotes absentes %s" % (feature, sorted(missing)))
    for n, dim in dims.items():
        got = dim.GetSystemValue3(1, None)[0] * 1000
        if abs(got - values[n]) > 1e-6:
            raise RuntimeError("%s : %s = %.3f au lieu de %.3f" % (feature, n, got, values[n]))


def delete_feature(p, name, missing_ok=False):
    for f in p.features():
        if f.Name == name:
            p.delete(f)
            return
    if not missing_ok:
        raise KeyError(name)


def flanc(sw):
    """Flanc gauche : trappe z ±54, trous du montant à l'arrière, fenêtre et trous de l'écran à ECR_Y.

    Repère de la pièce : x = -z du robot (= u), y = y. Chaque changement est vérifié par le
    volume et par la boîte de la découpe concernée."""
    p = existing(sw, os.path.join("enveloppe", "enveloppe_flanc_gauche.SLDPRT"))
    v0, _ = volume(p.doc)
    # trappe : bord arrière (cote depuis l'origine) de u 51,6 à 54, largeur 113,6 → 108
    set_dims(p, "Esquisse Trappe batterie", {"Largeur 1": TRAPPE_U1 - TRAPPE_U0, "Position horizontale 3": TRAPPE_U1})
    v1, _ = volume(p.doc)
    d_aire = (113.6 - (TRAPPE_U1 - TRAPPE_U0)) * (337.5 - TRAPPE_Y) * 3     # 113,6 → 108 de large
    if abs((v1 - v0) - d_aire) > 30:
        raise RuntimeError("trappe : %+.1f mm3, %+.1f attendus" % (v1 - v0, d_aire))
    lines = sketch_lines(p, "Esquisse Trappe batterie")
    us = [u for (u0, v0_, u1, v1_) in lines for u in (u0, u1) if abs(u0 - u1) < 1e-6]
    if abs(min(us) - TRAPPE_U0) > 1e-3 or abs(max(us) - TRAPPE_U1) > 1e-3:
        raise RuntimeError("trappe : bords a %.2f et %.2f" % (min(us), max(us)))
    p.log.append(("Trappe batterie z ±54", round(v1 - v0, 2)))
    # trous : ceux du cache (u 58) deviennent ceux du montant (u 70) ; ceux de l'ancien montant (u -70) disparaissent
    delete_feature(p, "Trous montant trappe")
    delete_feature(p, "Esquisse Trous montant trappe", missing_ok=True)   # parfois supprimée avec la fonction
    v2, _ = volume(p.doc)
    set_dims(p, "Esquisse Trous cache trappe", {"X 2": VIS_U, "Y 3": VIS_Y[0], "X 5": VIS_U, "Y 6": VIS_Y[1]})
    for f in p.features():
        if f.Name == "Trous cache trappe":
            f.Name = "Trous montant trappe"
        elif f.Name == "Esquisse Trous cache trappe":
            f.Name = "Esquisse Trous montant trappe"
    v3, _ = volume(p.doc)
    trou = 2 * math.pi * 1.7 ** 2 * 3
    if abs((v2 - v1) - trou) > 1 or abs(v3 - v2) > 1:
        raise RuntimeError("trous du montant : %+.1f puis %+.1f mm3" % (v2 - v1, v3 - v2))
    # écran : fenêtre et trous du cadre descendus
    dy = ECR_Y - ECR_Y_AVANT
    set_dims(p, "Esquisse Fenetre ecran", {"Position verticale 4": 178.5 + dy})
    set_dims(p, "Esquisse Trous ecran", {"Y 3": 181.0 + dy, "Y 6": 241.0 + dy, "Y 9": 181.0 + dy, "Y 12": 241.0 + dy})
    v4, _ = volume(p.doc)
    if abs(v4 - v3) > 1:
        raise RuntimeError("ecran : %+.1f mm3" % (v4 - v3))
    vs = [v for (u0, v0_, u1, v1_) in sketch_lines(p, "Esquisse Fenetre ecran") for v in (v0_, v1_)]
    if abs(min(vs) - (ECR_Y - 32.5)) > 1e-3 or abs(max(vs) - (ECR_Y + 32.5)) > 1e-3:
        raise RuntimeError("fenetre : y %.2f a %.2f" % (min(vs), max(vs)))
    p.log.append(("Ecran descendu de %.1f" % -dy, round(v4 - v3, 2)))
    p.doc.ForceRebuild3(False)
    return p


def sketch_lines(p, name):
    """Segments droits d'une esquisse de la pièce, en mm dans le repère de l'esquisse."""
    f = [f for f in p.features() if f.Name == name][0]
    sk = typed(f.GetSpecificFeature2(), mod.ISketch)
    out = []
    for g in sk.GetSketchSegments() or []:
        g = typed(g, mod.ISketchSegment)
        if g.GetType() != 0:           # 0 = droite
            continue
        ln = typed(g, mod.ISketchLine)
        a, b = typed(ln.GetStartPoint2(), mod.ISketchPoint), typed(ln.GetEndPoint2(), mod.ISketchPoint)
        out.append((a.X * 1000, a.Y * 1000, b.X * 1000, b.Y * 1000))
    return out


def vinyle_flanc(sw, name):
    """Coupe de la bague (ou du liseré) du flanc gauche sur la trappe, vérifiée par les corps."""
    p = existing(sw, os.path.join(E, name + ".SLDPRT"))
    set_dims(p, "Esquisse Trappe batterie", {"Largeur 1": VINYLE_COUPE_U1 - VINYLE_COUPE_U0,
                                             "Position horizontale 3": VINYLE_COUPE_U1})
    pieces = []
    for b in typed(p.doc, mod.IPartDoc).GetBodies2(0, True):
        bx = [v * 1000 for v in typed(b, mod.IBody2).GetBodyBox()]
        if bx[0] > 164 and bx[1] >= 274.9 and bx[4] <= 290.1:
            pieces.append(bx)
    zs = sorted((round(bx[2], 2), round(bx[5], 2)) for bx in pieces)
    want = [(-99.3, -VINYLE_COUPE_U1), (-VINYLE_COUPE_U0, 100.7)]
    if len(zs) != 2 or any(abs(a - b) > 0.01 for za, zb in zip(zs, want) for a, b in zip(za, zb)):
        raise RuntimeError("%s : morceaux du flanc gauche %s au lieu de %s" % (name, zs, want))
    p.log.append(("Bague du flanc gauche z", zs))
    return p


def flanc_dxf():
    """Retouche le DXF du flanc gauche (vu de l'extérieur : u = -z, v = y, calque DECOUPE) :
    trappe, fenêtre et trous de l'écran, trous du montant ; le reste (contour, passage de roue,
    trous des entretoises) est gardé tel quel. Mêmes cotes que la pièce et qu'`enveloppe.py`."""
    import ezdxf
    path = os.path.join(MECH, E, "dxf", "enveloppe_flanc_gauche.dxf")
    doc = ezdxf.readfile(path)
    msp = doc.modelspace()
    entretoises = {(-85.0, 80.0), (83.6, 80.0), (-85.0, 300.0), (83.6, 300.0)}
    cotes = (99.3, -100.7)

    def garde(e):
        t = e.dxftype()
        if t == "CIRCLE":
            c = e.dxf.center
            return (round(c.x, 1), round(c.y, 1)) in entretoises
        if t == "ARC":
            return e.dxf.radius in (6.0, 43.0)
        if t == "LINE":
            s, f = e.dxf.start, e.dxf.end
            if round(s.x, 1) == round(f.x, 1) and round(s.x, 1) in cotes:
                return True                                      # bords du flanc
            return max(s.y, f.y) < 100                           # bas du flanc et passage de roue
        return False

    vieux = [e for e in msp if not garde(e)]
    for e in vieux:
        msp.delete_entity(e)
    a = {"layer": "DECOUPE"}
    u0, u1, v0, r, top = TRAPPE_U0, TRAPPE_U1, TRAPPE_Y, 3.0, 337.5
    msp.add_line((93.3, top), (u1, top), dxfattribs=a)
    msp.add_line((u1, top), (u1, v0 + r), dxfattribs=a)
    msp.add_arc((u1 - r, v0 + r), r, 270, 360, dxfattribs=a)
    msp.add_line((u1 - r, v0), (u0 + r, v0), dxfattribs=a)
    msp.add_arc((u0 + r, v0 + r), r, 180, 270, dxfattribs=a)
    msp.add_line((u0, v0 + r), (u0, top), dxfattribs=a)
    msp.add_line((u0, top), (-94.7, top), dxfattribs=a)
    w0, w1 = ECR_Y - 32.5, ECR_Y + 32.5
    for (pa, pb) in (((54, w0), (54, w1)), ((54, w1), (-54, w1)), ((-54, w1), (-54, w0)), ((-54, w0), (54, w0))):
        msp.add_line(pa, pb, dxfattribs=a)
    for du in (-66, 66):
        for dv in (-30, 30):
            msp.add_circle((du, ECR_Y + dv), 1.7, dxfattribs=a)
    for y in VIS_Y:
        msp.add_circle((VIS_U, y), 1.7, dxfattribs=a)
    doc.saveas(path)
    n = sum(1 for _ in msp)
    print("DXF flanc gauche : %d entites retirees, %d au total" % (len(vieux), n), flush=True)
    return path


# ------------------------------------------------------------ assemblages
E = "enveloppe"


def transform(sw, t):
    mu = typed(sw.GetMathUtility(), mod.IMathUtility)
    data = [1, 0, 0, 0, 1, 0, 0, 0, 1] + [v / 1000.0 for v in t] + [1, 0, 0, 0]
    return typed(mu.CreateTransform(S.VARIANT(S.ARR, data)), mod.IMathTransform)


def open_doc(sw, rel):
    path = os.path.join(MECH, rel)
    r = sw.OpenDoc6(path, 2 if rel.upper().endswith("SLDASM") else 1, 1, "", 0, 0)
    return typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)


def close(sw, doc):
    """Ferme ce document seulement (jamais CloseAllDocuments : il jetterait le travail des autres)."""
    sw.CloseDoc(doc.GetTitle())


def place(sw, doc, rel, t=(0, 0, 0), fix=True):
    """Insère `rel` dans l'assemblage doc avec la translation t (mm, repère ROBOT), axes confondus."""
    path = os.path.join(MECH, rel)
    opened = open_doc(sw, rel)
    sw.ActivateDoc3(doc.GetTitle(), False, 0, 0)
    asm = typed(doc, mod.IAssemblyDoc)
    c = typed(asm.AddComponent5(path, 0, "", False, "", 0, 0, 0), mod.IComponent2)
    doc.ClearSelection2(True)
    c.Select4(False, None, False)
    asm.UnfixComponent()
    c.Transform2 = transform(sw, t)
    if fix:
        doc.ClearSelection2(True)
        c.Select4(False, None, False)
        asm.FixComponent()
    doc.ClearSelection2(True)
    if opened is not None and opened.GetTitle() != doc.GetTitle():
        close(sw, opened)              # le composant reste chargé par l'assemblage
        sw.ActivateDoc3(doc.GetTitle(), False, 0, 0)
    return c


def new_asm(sw):
    return typed(sw.NewDocument(os.path.join(MECH, "_templates", "Assemblage.ASMDOT"), 0, 0, 0), mod.IModelDoc2)


def save_as(doc, rel):
    err = doc.SaveAs3(os.path.join(MECH, rel), 0, 1)
    if err != 0:
        raise RuntimeError("enregistrement %s : %s" % (rel, err))


def leaf(asm, prefix):
    for c in asm.GetComponents(False):
        c = typed(c, mod.IComponent2)
        if c.Name2.split("/")[-1].startswith(prefix + "-"):
            return c
    raise KeyError(prefix)


def faces(c):
    for b in c.GetBodies2(0) or []:
        for f in typed(b, mod.IBody2).GetFaces() or []:
            yield typed(f, mod.IFace2)


def plane_face(c, normal, at, axis):
    """Plus grande face plane de normale extérieure `normal`, à la coordonnée `at` (mm) sur `axis`."""
    best = None
    for f in faces(c):
        s = typed(f.GetSurface(), mod.ISurface)
        if not s.IsPlane():
            continue
        q = list(s.PlaneParams)
        n = [-v if f.FaceInSurfaceSense() else v for v in q[0:3]]
        if all(abs(n[k] - normal[k]) < 1e-6 for k in range(3)) and abs(q[3 + axis] * 1000 - at) < 1e-3:
            if best is None or f.GetArea() > best.GetArea():
                best = f
    if best is None:
        raise RuntimeError("face plane %s a %s" % (normal, at))
    return best


def cylinder_face(c, radius):
    for f in faces(c):
        s = typed(f.GetSurface(), mod.ISurface)
        if s.IsCylinder():
            q = list(s.CylinderParams)
            if abs(q[6] * 1000 - radius) < 1e-3 and abs(q[0] * 1000 - AX_X) < 1e-3 and abs(q[2] * 1000 + AX_U) < 1e-3:
                return f
    raise RuntimeError("cylindre R%s" % radius)


def mate(doc, a, b, kind, align=2, angle=0.0, hi=0.0, lo=0.0, name=None):
    """kind : 0 coïncidence, 1 coaxiale, 6 angle (limite si hi != lo)."""
    asm = typed(doc, mod.IAssemblyDoc)
    doc.ClearSelection2(True)
    typed(a, mod.IEntity).Select4(False, None)
    typed(b, mod.IEntity).Select4(True, None)
    r = asm.AddMate5(kind, align, False, 0, 0, 0, 1, 1, angle, hi, lo, False, False, 0)
    m, err = (r if isinstance(r, tuple) else (r, None))
    if m is None:
        raise RuntimeError("liaison %s : erreur %s" % (name, err))
    f = last_mate(doc)
    if name:
        f.Name = name
    doc.ClearSelection2(True)
    return f


def last_mate(doc):
    """Dernière liaison du dossier des contraintes (AddMate5 rend un IMate2, pas la fonction)."""
    f = typed(doc.FirstFeature(), mod.IFeature)
    while f is not None and f.GetTypeName2() != "MateGroup":
        f = typed(f.GetNextFeature(), mod.IFeature)
    last, sub = None, typed(f.GetFirstSubFeature(), mod.IFeature)
    while sub is not None:
        last, sub = sub, typed(sub.GetNextSubFeature(), mod.IFeature)
    return last


def volet_asm(sw):
    doc = new_asm(sw)
    for n in ("trappe_volet", "trappe_charniere", "vinyle_trappe_orange", "vinyle_trappe_jaune"):
        place(sw, doc, os.path.join(E, n + ".SLDPRT"))
    for y in AIMANT_Y:
        place(sw, doc, os.path.join(E, "aimant_8x3.SLDPRT"), (X_AIMANT_VOLET, y, -AIMANT_U))
    doc.ForceRebuild3(False)
    save_as(doc, os.path.join(E, "volet_trappe.SLDASM"))
    close(sw, doc)


def trappe_asm(sw):
    doc = new_asm(sw)
    asm = typed(doc, mod.IAssemblyDoc)
    place(sw, doc, os.path.join(E, "trappe_montant.SLDPRT"))
    place(sw, doc, os.path.join(E, "trappe_tige.SLDPRT"))
    for y in AIMANT_Y:
        place(sw, doc, os.path.join(E, "aimant_8x3.SLDPRT"), (X_AIMANT_BUTEE, y, -AIMANT_U))
    place(sw, doc, os.path.join(E, "volet_trappe.SLDASM"), fix=False)
    montant_c, tige_c = leaf(asm, "trappe_montant"), leaf(asm, "trappe_tige")
    charn_c, panneau_c = leaf(asm, "trappe_charniere"), leaf(asm, "trappe_volet")
    mate(doc, cylinder_face(tige_c, D_TIGE_FIXE / 2), cylinder_face(charn_c, D_TIGE_VOLET / 2), 1,
         name="Pivot sur la tige")
    mate(doc, plane_face(montant_c, (0, 1, 0), Y_HAUT, 1), plane_face(charn_c, (0, 1, 0), Y_HAUT, 1), 0, 0,
         name="Hauteur du volet")
    # angle entre la face extérieure du volet (+x fermé) et la face arrière du montant (-z, côté
    # flanc) : 90° fermé, 90° - ouverture en s'ouvrant ; vers l'intérieur il dépasserait 90° : interdit
    mate(doc, plane_face(panneau_c, (1, 0, 0), X_OUT, 0), plane_face(montant_c, (0, 0, -1), -MONT_U1, 2), 6, 2,
         angle=math.radians(90.0), hi=math.radians(90.0), lo=math.radians(90.0 - OUVERTURE_MAX),
         name="Butee d'ouverture")
    doc.ForceRebuild3(False)
    b = [round(v * 1000, 2) for v in panneau_c.GetBox(False, False)]
    print("volet dans trappe_batterie :", b, flush=True)
    want = [X_IN, VOLET_Y0, -VOLET_U1, X_OUT, VOLET_Y1, -VOLET_U0]
    if any(abs(b[k] - want[k]) > 1.0 for k in range(6)):           # boîte de composant : approchée
        raise RuntimeError("volet hors de sa place fermee : %s au lieu de %s" % (b, want))
    save_as(doc, os.path.join(E, "trappe_batterie.SLDASM"))
    close(sw, doc)


def enveloppe_asm(sw):
    doc = open_doc(sw, os.path.join(E, "enveloppe.SLDASM"))
    asm = typed(doc, mod.IAssemblyDoc)
    for c in [typed(c, mod.IComponent2) for c in asm.GetComponents(True)]:
        if c.Name2.startswith(("trappe_volet-", "trappe_montant-", "cache_trappe_batterie-", "aimant_6x2-")):
            doc.ClearSelection2(True)
            c.Select4(False, None, False)
            doc.EditDelete()
            print("enveloppe : %s retire" % c.Name2, flush=True)
    names = [typed(c, mod.IComponent2).Name2 for c in asm.GetComponents(True)]
    if not any(n.startswith("trappe_batterie-") for n in names):
        place(sw, doc, os.path.join(E, "trappe_batterie.SLDASM"))
    for c in [typed(c, mod.IComponent2) for c in asm.GetComponents(True)]:
        if c.Name2.startswith("trappe_batterie-"):
            reflex(doc, c)                         # le volet tourne dans l'enveloppe
    # écran et cadre : même rotation, centre à ECR_Y
    mu = typed(sw.GetMathUtility(), mod.IMathUtility)
    for c in [typed(c, mod.IComponent2) for c in asm.GetComponents(True)]:
        if c.Name2.startswith(("ecran_5p_hdmi-", "cadre_ecran-")):
            t = list(typed(c.Transform2, mod.IMathTransform).ArrayData)
            t[10] = ECR_Y / 1000.0
            doc.ClearSelection2(True)
            c.Select4(False, None, False)
            asm.UnfixComponent()
            c.Transform2 = typed(mu.CreateTransform(S.VARIANT(S.ARR, t)), mod.IMathTransform)
            doc.ClearSelection2(True)
            c.Select4(False, None, False)
            asm.FixComponent()
            doc.ClearSelection2(True)
            got = list(typed(c.Transform2, mod.IMathTransform).ArrayData)[9:12]
            if abs(got[1] * 1000 - ECR_Y) > 1e-6:
                raise RuntimeError("%s pas deplace : %s" % (c.Name2, got))
            print("enveloppe : %s a y %.1f" % (c.Name2, ECR_Y), flush=True)
    doc.ForceRebuild3(False)
    r = doc.Save3(1, 0, 0)
    assert (r[0] if isinstance(r, tuple) else r), "enveloppe"
    close(sw, doc)


def flexible(doc, c):
    """Sous-assemblage résolu en flexible : ses liaisons jouent dans l'assemblage parent."""
    asm = typed(doc, mod.IAssemblyDoc)
    doc.ClearSelection2(True)
    c.Select4(False, None, False)
    ok = asm.CompConfigProperties6(2, 1, True, True, c.ReferencedConfiguration, False, False, 0)
    doc.ClearSelection2(True)
    if not ok or c.Solving != 1:
        raise RuntimeError("flexible %s : %s %s" % (c.Name2, ok, c.Solving))


def reflex(doc, c):
    """Rigide puis flexible : le parent garde ses propres positions des pièces d'un sous-assemblage
    flexible ; repasser par rigide lui fait relire celles du fichier (pièces neuves ou déplacées)."""
    asm = typed(doc, mod.IAssemblyDoc)
    doc.ClearSelection2(True)
    c.Select4(False, None, False)
    ok = asm.CompConfigProperties6(2, 0, True, True, c.ReferencedConfiguration, False, False, 0)
    doc.ClearSelection2(True)
    doc.ForceRebuild3(False)
    if not ok or c.Solving != 0:
        raise RuntimeError("rigide %s : %s %s" % (c.Name2, ok, c.Solving))
    flexible(doc, c)
    doc.ForceRebuild3(False)


def robot_flexible(sw):
    doc = open_doc(sw, "ROBOT.SLDASM")
    asm = typed(doc, mod.IAssemblyDoc)
    for c in asm.GetComponents(True):
        c = typed(c, mod.IComponent2)
        if c.Name2.startswith("enveloppe-"):
            reflex(doc, c)
            r = doc.Save3(1, 0, 0)
            assert (r[0] if isinstance(r, tuple) else r), "ROBOT"
            print("ROBOT : enveloppe relue, flexible", flush=True)
    close(sw, doc)


# ------------------------------------------------------------- découpes
def dxf_volet():
    """Panneau vu de l'extérieur (u = -z, v = y, comme le DXF du flanc), calque DECOUPE."""
    import ezdxf
    doc = ezdxf.new("R2010", setup=True)
    doc.units = ezdxf.units.MM
    doc.layers.add("DECOUPE", color=1)
    msp = doc.modelspace()
    a = {"layer": "DECOUPE"}

    def rounded(u0, u1, v0, v1, r):
        msp.add_line((u0 + r, v0), (u1 - r, v0), dxfattribs=a)
        msp.add_line((u1, v0 + r), (u1, v1 - r), dxfattribs=a)
        msp.add_line((u1 - r, v1), (u0 + r, v1), dxfattribs=a)
        msp.add_line((u0, v1 - r), (u0, v0 + r), dxfattribs=a)
        msp.add_arc((u1 - r, v0 + r), r, 270, 360, dxfattribs=a)
        msp.add_arc((u1 - r, v1 - r), r, 0, 90, dxfattribs=a)
        msp.add_arc((u0 + r, v1 - r), r, 90, 180, dxfattribs=a)
        msp.add_arc((u0 + r, v0 + r), r, 180, 270, dxfattribs=a)

    rounded(VOLET_U0, VOLET_U1, VOLET_Y0, VOLET_Y1, VOLET_R)
    y0, y1, u0, u1, r = PRISE
    rounded(u0, u1, y0, y1, r)
    out = os.path.join(MECH, E, "dxf", "enveloppe_trappe_volet.dxf")
    doc.saveas(out)
    return out


SVG = """<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}mm" height="40mm" viewBox="0 0 {W:.0f} 40">
  <title>vinyle_trappe</title>
  <desc>Livree Lanceur sur le volet de la trappe batterie (flanc gauche) : bague orange y 280-290 et lisere jaune y 275-277,5, toute la largeur du volet (z {Z0:.1f} a {Z1:.1f}), dans le prolongement des morceaux du flanc. Deux couleurs : chaque groupe dans son vinyle. Genere par source/trappe_batterie.py.</desc>
  <g fill="#E8501E">
  <rect x="10.00" y="10.00" width="{w:.2f}" height="{hb:.2f}"/>
  </g>
  <g fill="#F6C619">
  <rect x="10.00" y="27.50" width="{w:.2f}" height="{hl:.2f}"/>
  </g>
</svg>
"""


def svg_vinyle():
    w = VOLET_U1 - VOLET_U0
    txt = SVG.format(W=w + 20, w=w, Z0=-VOLET_U1, Z1=-VOLET_U0, hb=BAGUE_Y[1] - BAGUE_Y[0], hl=LISERE_Y[1] - LISERE_Y[0])
    out = os.path.join(MECH, E, "vinyle", "vinyle_trappe.svg")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(txt)
    return out


def stl(sw, p, name):
    """STL d'impression, dans le repère de la pièce (repère ROBOT)."""
    out = os.path.join(MECH, E, "stl", name + ".stl")
    err = p.doc.SaveAs3(out, 0, 1)
    if err != 0 or not os.path.exists(out):
        raise RuntimeError("STL %s : %s" % (name, err))
    return out


# ------------------------------------------------------------------ main
GARDE = ("ROBOT.SLDASM", "enveloppe.SLDASM", "trappe_batterie.SLDASM", "volet_trappe.SLDASM")


def main():
    sw = S.app()
    ouverts = [typed(d, mod.IModelDoc2).GetPathName() for d in (sw.GetDocuments() or [])]
    pris = [o for o in ouverts if os.path.basename(o) in GARDE
            or os.path.normcase(os.path.dirname(o)) == os.path.normcase(os.path.join(MECH, E))]
    if pris:
        raise SystemExit("Fermer d'abord dans SolidWorks (après les avoir enregistrés si besoin) :\n  "
                         + "\n  ".join(sorted(set(pris))))
    saisie = sw.GetUserPreferenceToggle(10)     # « Saisir la valeur de cote » : une boîte par cote
    sw.SetUserPreferenceToggle(10, False)
    try:
        build(sw)
    finally:
        sw.SetUserPreferenceToggle(10, saisie)


def build(sw):
    save = "--no-save" not in sys.argv
    only = [n for a in sys.argv if a.startswith("--only=") for n in a[7:].split(",")]
    parts = [("trappe_volet", volet), ("trappe_charniere", charniere),
             ("vinyle_trappe_orange", lambda s: plaque_mince(s, *BAGUE_Y, ORANGE, "Bague orange sur le volet de la trappe")),
             ("vinyle_trappe_jaune", lambda s: plaque_mince(s, *LISERE_Y, JAUNE, "Lisere jaune sur le volet de la trappe")),
             ("aimant_8x3", aimant), ("trappe_tige", tige_piece), ("trappe_montant", montant)]
    steps = [(n, "part", m) for n, m in parts]
    if "--flanc" in sys.argv:
        steps += [("flanc", "edit", flanc),
                  ("vinyle_orange", "edit", lambda s: vinyle_flanc(s, "vinyle_orange")),
                  ("vinyle_jaune", "edit", lambda s: vinyle_flanc(s, "vinyle_jaune"))]
    steps += [("volet_trappe", "asm", volet_asm), ("trappe_batterie", "asm", trappe_asm),
              ("enveloppe", "asm", enveloppe_asm), ("robot", "asm", robot_flexible)]
    for name, kind, make in steps:
        if only and name not in only:
            continue
        if kind == "asm":
            if save:
                make(sw)
            continue
        p = make(sw)
        print(name, p.log, "volume %.1f" % volume(p.doc)[0], [round(v, 2) for v in bbox(p.doc)], flush=True)
        if save:
            if kind == "part":
                p.save(os.path.join(E, name + ".SLDPRT"))
                if name in ("trappe_montant", "trappe_charniere"):
                    print(stl(sw, p, name), flush=True)
            else:
                r = p.doc.Save3(1, 0, 0)
                assert (r[0] if isinstance(r, tuple) else r), name
        close(sw, p.doc)
    if save and (not only or "dxf" in only):
        print(dxf_volet())
        print(svg_vinyle())
        if "--flanc" in sys.argv:
            print(flanc_dxf())


if __name__ == "__main__":
    main()
