"""Monte-Graal, variante C (décembre 2026) : Graal ouvert en C, une seule tablette, colonne 2020.

Lancer avec SolidWorks 2026 ouvert, sans `ROBOT` ni `graal/monte_graal_c.SLDASM` ouverts :
    python -u monte_graal_c.py [--no-save] [--only=nom,...]
Une pièce par appel est le plus sûr (SolidWorks a déjà gelé sur une longue série) :
    python -u monte_graal_c.py --only=graal_c_socle
Après une pièce régénérée seule, `--resave` reconstruit, contrôle et réenregistre l'assemblage.

Pièces dessinées dans le repère ROBOT (X gauche, Y haut, Z avant, origine base_footprint, mm),
porte-tablette et Graal en position basse, sauf le roulement et la vis (repère propre, axe Z).
`graal/monte_graal_c.SLDASM` les pose par des coïncidences de plans, sans pièce fixée.
Choix, calculs et carte de capture : `mechanical/ascenseur_graal.md` § 14 ; pièces, montage et
contrôles : `mechanical/README.md`, « Monte-Graal, variante C ».

Chaque fonction est contrôlée par le volume qu'elle ajoute ou retire (calculé ici) et, quand le
sens d'extrusion est ambigu, par la boîte englobante de la pièce. Les esquisses sont entièrement
cotées depuis l'origine (statut 3), sinon le script s'arrête.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "alimentation", "source"))
sys.path.insert(0, HERE)
import swpart as S  # noqa: E402
from swpart import Part, Sketch, typed, mod, MECH, volume, bbox, rounded_area  # noqa: E402
from win32com.client import VARIANT  # noqa: E402
import pythoncom  # noqa: E402

G = "graal"

# ======================================================================= cotes
from cotes_graal_c import *  # noqa: E402,F401,F403  (source unique, partagée avec capture_graal_c.py)

NOIR = (28, 28, 30)
OR = (212, 175, 55)
ACIER = (170, 172, 176)
GRIS = (90, 90, 95)
P2M = r"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\data\graphics\Materials"
PLASTIQUE = os.path.join(P2M, r"plastic\textured\white-pw-mt11050.p2m")
DORE = os.path.join(P2M, r"metal\gold\satin finish gold.p2m")
METAL = os.path.join(P2M, r"metal\steel\brushed steel.p2m")
AUTEUR = "Galileo CPE Lyon"


# ======================================================================= aides
BODIES = 1           # nombre de corps attendu après chaque fonction (le dos en a deux)


def near(a, b, tol=0.02):
    return abs(a - b) <= tol


def box_is(want):
    """Contrôle de boîte englobante ; None dans `want` = coordonnée non contrôlée."""
    return lambda b: all(w is None or near(b[k], w) for k, w in enumerate(want))


def feature(p, sketch, name, make, dv, tol=0.5, check=None, variants=(False, True)):
    """Comme swpart.Part._feature, plus un contrôle de boîte (sens d'une extrusion ambiguë)."""
    print("  ...", name, flush=True)
    v0, _ = volume(p.doc)
    last = None
    for var in variants:
        p.doc.ClearSelection2(True)
        if sketch:
            p.select(sketch, "SKETCH")
        f = typed(make(var), mod.IFeature)
        if f is None:
            continue
        v, n = volume(p.doc)
        last = (round(v - v0, 3), n, [round(c, 3) for c in bbox(p.doc)] if n else None)
        if os.environ.get("GRAAL_DEBUG"):
            print("     essai", var, last, flush=True)
        if abs((v - v0) - dv) <= tol + abs(dv) * 1e-4 and n == BODIES and (check is None or check(bbox(p.doc))):
            f.Name = name
            p.log.append((name, round(v - v0, 2)))
            return f
        p.delete(f)
    raise RuntimeError("%s : volume %+.3f attendu, obtenu %s" % (name, dv, last))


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


def cut_through(p, sk, name, dv, tol=0.5):
    return feature(p, sk, name, lambda _: p.fm.FeatureCut4(
        False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0, False, False, False,
        False, False, True, True, True, True, False, 0, 0, False, False), -dv, tol, variants=(0,))


def csk_cut(p, sk, name, d_hole, d_csk, n, tol=0.3):
    """Fraisure à 90° : enlèvement de dépouille 45° vers l'intérieur, profondeur (D - d) / 2."""
    h = (d_csk - d_hole) / 2.0
    R, r = d_csk / 2.0, d_hole / 2.0
    dv = n * (math.pi * h / 3.0 * (R * R + R * r + r * r) - math.pi * r * r * h)
    combos = [(flip, out) for flip in (False, True) for out in (False, True)]
    return feature(p, sk, name, lambda c: p.fm.FeatureCut4(
        True, False, c[0], 0, 0, h / 1000.0, 0, True, False, c[1], False, math.radians(45.0), 0,
        False, False, False, False, False, True, True, True, True, False, 0, 0, False, False),
        -dv, tol, variants=combos)


def revolve(p, sk, name, dv, tol=1.0):
    return feature(p, sk, name, lambda _: p.fm.FeatureRevolve2(
        True, True, False, False, False, False, 0, 0, 2 * math.pi, 0, False, False, 0, 0, 0, 0, 0,
        True, True, True), dv, tol, variants=(0,))


def hexagon(c, af, plane_axis):
    """Sommets d'un hexagone de cote sur plats `af` centré en c, dans le plan normal à plane_axis."""
    rc = af / SQ3
    u, v = [k for k in range(3) if k != plane_axis]
    pts = []
    for i in range(6):
        a = math.radians(60.0 * i)
        q = list(c)
        q[u] += rc * math.cos(a)
        q[v] += rc * math.sin(a)
        pts.append(tuple(q))
    return pts


def hex_area(af):
    return SQ3 / 2.0 * af * af


def lens(R, r, d):
    """Aire commune de deux disques de rayons R et r, centres à d."""
    a1 = r * r * math.acos((d * d + r * r - R * R) / (2 * d * r))
    a2 = R * R * math.acos((d * d + R * R - r * r) / (2 * d * R))
    a3 = 0.5 * math.sqrt((-d + r + R) * (d + r - R) * (d - r + R) * (d + r + R))
    return a1 + a2 - a3


def revolve_volume(prof):
    """Volume engendré par un polygone (r, h) tournant autour de l'axe h (Pappus)."""
    s = 0.0
    for i in range(len(prof)):
        r0, h0 = prof[i]
        r1, h1 = prof[(i + 1) % len(prof)]
        s += (r0 + r1) * (r0 * h1 - r1 * h0)
    return abs(math.pi / 3.0 * s)


def centerline(sk, a, b):
    """Axe de révolution entre les points modèle a et b, extrémités cotées depuis l'origine."""
    A, B = sk.s(a), sk.s(b)
    sk.skm.AddToDB = True
    seg = typed(sk.skm.CreateCenterLine(A[0], A[1], 0, B[0], B[1], 0), mod.ISketchSegment)
    sk.skm.AddToDB = False
    ln = typed(seg, mod.ISketchLine)
    for pt, P in ((typed(ln.GetStartPoint2(), mod.ISketchPoint), A), (typed(ln.GetEndPoint2(), mod.ISketchPoint), B)):
        if abs(P[0]) < 1e-9:
            sk.rel([pt, "origin"], "sgVERTICALPOINTS2D")
        else:
            sk.dim([pt, "origin"], "h", (P[0] / 2, P[1] + 0.004), "Axe X")
        if abs(P[1]) < 1e-9:
            sk.rel([pt, "origin"], "sgHORIZONTALPOINTS2D")
        else:
            sk.dim([pt, "origin"], "v", (P[0] + 0.004, P[1] / 2), "Axe Y")


def axis(p, planes, name):
    """Axe de référence à l'intersection de deux plans (noms de fonctions)."""
    p.doc.ClearSelection2(True)
    for k, pl in enumerate(planes):
        p.select(pl, "PLANE", k > 0)
    before = {f.Name for f in p.features()}
    p.doc.InsertAxis2(True)
    new = [f for f in p.features() if f.Name not in before and f.GetTypeName2() == "RefAxis"]
    if not new:
        raise RuntimeError("axe " + name)
    new[0].Name = name
    p.doc.ClearSelection2(True)
    return name


def circ_pattern(p, feat, ax, n, dv, tol=1.0):
    """Répétition circulaire de `feat` autour de l'axe `ax`, n occurrences sur 360°."""
    def make(_):
        p.doc.ClearSelection2(True)
        assert p.ext.SelectByID2(feat, "BODYFEATURE", 0, 0, 0, False, 4, None, 0), feat
        assert p.ext.SelectByID2(ax, "AXIS", 0, 0, 0, True, 1, None, 0), ax
        return p.fm.FeatureCircularPattern5(n, 2 * math.pi, False, "NULL", False, True, False, False,
                                            False, False, 1, 0, "NULL", False)
    return feature(p, None, "Repetition " + feat, make, dv, tol, variants=(0,))


def appearance(p, rgb, p2m=PLASTIQUE):
    """Une apparence au niveau de la pièce (README « Couleurs »), toutes configurations."""
    ext = p.ext
    ext.RemoveMaterialProperty(2, None)
    m = typed(ext.CreateRenderMaterial(p2m), mod.IRenderMaterial)
    m.LinkToFile = False
    m.PrimaryColor = rgb[0] | (rgb[1] << 8) | (rgb[2] << 16)
    m.AddEntity(p.doc)
    ext.AddDisplayStateSpecificRenderMaterial(m, 2, None)
    vals = list(p.doc.MaterialPropertyValues)
    vals[0:3] = [c / 255.0 for c in rgb]
    p.doc.MaterialPropertyValues = VARIANT(S.ARR, vals)


def finish(p, rgb, props, p2m=PLASTIQUE):
    appearance(p, rgb, p2m)
    p.hide_planes()
    base = {"Auteur": AUTEUR}
    base.update(props)
    p.props(base)
    p.doc.ForceRebuild3(False)


def new_part(sw):
    return Part(sw, os.path.join(MECH, "_templates", "Piece.PRTDOT"))


def rect_sk(p, plane, axis_n, at, a, b, name, r=0.0):
    """Rectangle (u0, u1) x (v0, v1) dans le plan normal à axis_n en `at` ; a, b = (u, v) mini/maxi."""
    sk = Sketch(p, plane)
    u, v = [k for k in range(3) if k != axis_n]
    P, Q = [0.0] * 3, [0.0] * 3
    P[axis_n] = Q[axis_n] = at
    P[u], P[v] = a
    Q[u], Q[v] = b
    sk.rect(tuple(P), tuple(Q), r)
    return sk.end(name)


# ======================================================================= Graal
def graal_c_socle(sw):
    """Socle du Graal C : pied, cube, paroi arrière, chapiteau ; imprimé couché sur le dos."""
    p = new_part(sw)
    z0, z1 = Z_DOS, Z_DOS + PIED_B
    sk = rect_sk(p, "Top Plane", 1, 0.0, (-GR_X, z0), (GR_X, z1), "Esquisse Pied", GR_R)
    boss(p, sk, "Pied", PIED_H, rounded_area(2 * GR_X, PIED_B, GR_R) * PIED_H,
         check=box_is([-GR_X, 0.0, z0, GR_X, PIED_H, z1]))
    pl = p.plane(1, PIED_H, "Plan dessus du pied")
    sk = rect_sk(p, pl, 1, PIED_H, (-GR_X, Z_DOS), (GR_X, Z_DOS + SOCLE_B), "Esquisse Socle", GR_R)
    boss(p, sk, "Socle", FEN_H0 - PIED_H, rounded_area(2 * GR_X, SOCLE_B, GR_R) * (FEN_H0 - PIED_H),
         check=box_is([None, 0.0, None, None, FEN_H0, Z_DOS + SOCLE_B]))
    pl = p.plane(1, FEN_H0, "Plan bas de la fenetre")
    sk = rect_sk(p, pl, 1, FEN_H0, (-PAROI_X, Z_DOS), (PAROI_X, Z_DOS + PAROI_B), "Esquisse Paroi arriere")
    boss(p, sk, "Paroi arriere", FEN_H1 - FEN_H0, 2 * PAROI_X * PAROI_B * (FEN_H1 - FEN_H0),
         check=box_is([None, 0.0, None, None, FEN_H1, None]))
    pl = p.plane(1, FEN_H1, "Plan plafond de la fenetre")
    sk = rect_sk(p, pl, 1, FEN_H1, (-GR_X, Z_DOS), (GR_X, Z_DOS + SOCLE_B), "Esquisse Chapiteau", GR_R)
    boss(p, sk, "Chapiteau", CHAP_H1 - FEN_H1, rounded_area(2 * GR_X, SOCLE_B, GR_R) * (CHAP_H1 - FEN_H1),
         check=box_is([None, 0.0, None, None, CHAP_H1, None]))
    pl = p.plane(1, CHAP_H1, "Plan dessus du chapiteau")
    sk = Sketch(p, pl)
    sk.poly(hexagon((0.0, CHAP_H1, COUPE_Z), POCHE_AF, 1))
    cut(p, sk.end("Esquisse Logement de la coupe"), "Logement de la coupe", POCHE_P, hex_area(POCHE_AF) * POCHE_P)
    sk = Sketch(p, "Plan plafond de la fenetre")
    sk.circle((0.0, FEN_H1, COUPE_Z), VIS_D)
    h = CHAP_H1 - POCHE_P - FEN_H1
    cut(p, sk.end("Esquisse Passage de la vis de la coupe"), "Passage de la vis de la coupe", h,
        math.pi * (VIS_D / 2) ** 2 * h)
    sk = Sketch(p, "Plan plafond de la fenetre")
    sk.circle((0.0, FEN_H1, COUPE_Z), LAM_D)
    cut(p, sk.end("Esquisse Lamage de la vis de la coupe"), "Lamage de la vis de la coupe", LAM_P,
        math.pi * ((LAM_D / 2) ** 2 - (VIS_D / 2) ** 2) * LAM_P)
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D couché sur le dos (face Z -109,35 sur le plateau), sans support ; "
                   "3 périmètres, 10 % gyroïde (≈ 105 g) ; ruban PTFE sur le dos et les flancs du pied",
        "Description": "Graal variante C : pied 64 x 47 x 21, cube 64 x 61 (h 21-85), fenêtre h 85-115 "
                       "ouverte devant et sur les côtés (paroi arrière X ±20 x 6), chapiteau h 115-135 ; "
                       "exclu de la nomenclature du robot (élément de jeu)",
    })
    return p


def graal_c_coupe(sw):
    """Coupe du Graal : vasque tournée, tenon hexagonal vissé dans le chapiteau."""
    p = new_part(sw)
    sk = Sketch(p, "Right Plane")
    sk.poly([(0.0, h, COUPE_Z + r) for r, h in COUPE])
    centerline(sk, (0.0, 130.0, COUPE_Z), (0.0, 175.0, COUPE_Z))
    revolve(p, sk.end("Esquisse Coupe"), "Coupe", revolve_volume(COUPE))
    sk = Sketch(p, p.plane(1, CHAP_H1, "Plan dessous de la coupe"))
    sk.poly(hexagon((0.0, CHAP_H1, COUPE_Z), TENON_AF, 1))
    boss(p, sk.end("Esquisse Tenon hexagonal"), "Tenon hexagonal", TENON_H, hex_area(TENON_AF) * TENON_H,
         check=box_is([None, CHAP_H1 - TENON_H, None, None, 170.0, None]))
    y0 = CHAP_H1 - TENON_H
    sk = Sketch(p, p.plane(1, y0, "Plan dessous du tenon"))
    sk.circle((0.0, y0, COUPE_Z), INSERT_D)
    cut(p, sk.end("Esquisse Trou de l'insert"), "Trou de l'insert", INSERT_P, math.pi * (INSERT_D / 2) ** 2 * INSERT_P)
    finish(p, OR, {
        "Matériau": "PLA soie or",
        "Procédé": "Impression 3D à l'envers (bord de la vasque sur le plateau), sans support ; insert M3 x 4 à chaud",
        "Description": "Coupe du Graal C : Ø36, h 135-170, vissée M3 x 18 par le plafond de la fenêtre ; "
                       "exclue de la nomenclature du robot",
    }, DORE)
    return p


# ======================================================================= porte-tablette
def porte_tablette_graal(sw):
    p = new_part(sw)
    x0, x1, y0, y1, z0, z1 = SEMELLE
    pl = p.plane(0, x0, "Plan face des vis du chariot")
    sk = rect_sk(p, pl, 0, x0, (y0, z0), (y1, z1), "Esquisse Semelle")
    boss(p, sk, "Semelle", x1 - x0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([x0, y0, z0, x1, y1, z1]))
    x0, x1, y0, y1, z0, z1 = AILE
    pl = p.plane(0, x0, "Plan dessus du chariot")
    sk = rect_sk(p, pl, 0, x0, (y0, z0), (y1, z1), "Esquisse Aile")
    boss(p, sk, "Aile", x1 - x0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([74.0, None, None, x1, None, None]))
    x0, x1, y0, y1, z0, z1 = OREILLE
    pl = p.plane(0, x0, "Plan face des vis de serrage")
    sk = rect_sk(p, pl, 0, x0, (y0, z0), (y1, z1), "Esquisse Oreille")
    boss(p, sk, "Oreille", x1 - x0, (x1 - x0) * (y1 - y0) * (z1 - z0) - 0.0,
         check=box_is([74.0, None, None, x1, None, z1]))
    top = p.plane(1, 112.0, "Plan dessus de la tablette")
    for nm, (x0, x1, y0, y1, z0, z1) in (("Bras", BRAS), ("Tablette", TABLETTE)):
        sk = rect_sk(p, top, 1, y1, (x0, z0), (x1, z1), "Esquisse " + nm)
        boss(p, sk, nm, y1 - y0, (x1 - x0) * (y1 - y0) * (z1 - z0),
             check=box_is([None, 72.0, None, None, 112.0, None]))
    p.plane(1, 104.0, "Plan dessous tablette")
    p.plane(1, YC_BAS, "Plan centre chariot")
    sk = Sketch(p, "Plan face des vis du chariot")
    for y, z in TROUS_CHARIOT:
        sk.circle((74.0, y, z), D3)
    cut(p, sk.end("Esquisse Trous du chariot"), "Trous du chariot", 4.0, 4 * math.pi * (D3 / 2) ** 2 * 4.0)
    x0, x1, y0, y1, z0, z1 = PLAQUETTE
    sk = rect_sk(p, "Plan face des vis du chariot", 0, x0, (y0, z0), (y1, z1), "Esquisse Logement de la plaquette")
    bas = [(y, z) for y, z in TROUS_CHARIOT if y0 < y < y1 and z0 < z < z1]
    assert len(bas) == 2, bas
    cut(p, sk, "Logement de la plaquette", x1 - x0,
        (x1 - x0) * ((y1 - y0) * (z1 - z0) - len(bas) * math.pi * (D3 / 2) ** 2))
    w = OREILLE[1] - OREILLE[0]
    sk = Sketch(p, "Plan face des vis de serrage")
    for y, z in TROUS_SERRAGE:
        sk.circle((80.0, y, z), D3)
    cut(p, sk.end("Esquisse Trous de serrage"), "Trous de serrage", w, 2 * math.pi * (D3 / 2) ** 2 * w)
    sk = Sketch(p, "Plan face des vis de serrage")
    for y, z in TROUS_SERRAGE:
        sk.circle((80.0, y, z), CSK3)
    csk_cut(p, sk.end("Esquisse Fraisures de serrage"), "Fraisures de serrage", D3, CSK3, 2)
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D à l'envers, dessus de la tablette (Y 112) sur le plateau, sans support ; "
                   "100 % ou 6 périmètres",
        "Description": "Porte-tablette du Graal (position basse) : semelle sur le MGN9H (4 x M3 x 6 DIN 7984 à tête "
                       "basse, pointe à 1,5 mm du rail, serrées à 0,3 N·m ; une fraisure déborderait du bord Z -105) ; "
                       "les deux vis basses passent par la plaquette d'appui acier logée de 1 mm dans la semelle "
                       "(0,8 mm de matière entre ces trous et le bord) ; "
                       "bras, tablette X ±20 x Z -95 à -62 x 8, oreille de la courroie ; butées sur l'aile et l'oreille",
    })
    return p


def machoire_graal(sw):
    p = new_part(sw)
    x0, x1, y0, y1, z0, z1 = MACHOIRE
    pl = p.plane(0, x0, "Plan face de serrage")
    sk = rect_sk(p, pl, 0, x0, (y0, z0), (y1, z1), "Esquisse Machoire")
    boss(p, sk, "Machoire", x1 - x0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([x0, y0, z0, x1, y1, z1]))
    sk = Sketch(p, pl)
    for y, z in TROUS_SERRAGE:
        sk.circle((x0, y, z), D3)
    cut(p, sk.end("Esquisse Trous de serrage"), "Trous de serrage", x1 - x0, 2 * math.pi * (D3 / 2) ** 2 * (x1 - x0))
    pl2 = p.plane(0, x1, "Plan face des ecrous")
    sk = Sketch(p, pl2)
    for y, z in TROUS_SERRAGE:
        sk.poly(hexagon((x1, y, z), ECROU_AF, 0))
    cut(p, sk.end("Esquisse Logements des ecrous"), "Logements des ecrous", ECROU_P,
        2 * (hex_area(ECROU_AF) - math.pi * (D3 / 2) ** 2) * ECROU_P)
    sk = Sketch(p, pl)
    for y in RAINURES_Y:
        sk.rect((x0, y - 0.6, z0), (x0, y + 0.6, z1))
    cut(p, sk.end("Esquisse Rainures GT2"), "Rainures GT2", 0.8, len(RAINURES_Y) * 1.2 * (z1 - z0) * 0.8)
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D posée sur la face des écrous (X 94,34), rainures vers le haut, sans support",
        "Description": "Mâchoire de la courroie du monte-Graal : serre les deux bouts contre l'oreille "
                       "(2 x M3 x 14 ISO 10642 + écrous M3), 8 rainures GT2",
    })
    return p


def plaquette_appui_graal(sw):
    p = new_part(sw)
    x0, x1, y0, y1, z0, z1 = PLAQUETTE
    pl = p.plane(0, x0, "Plan face des tetes de vis")
    sk = rect_sk(p, pl, 0, x0, (y0, z0), (y1, z1), "Esquisse Plaquette")
    boss(p, sk, "Plaquette", x1 - x0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([x0, y0, z0, x1, y1, z1]))
    bas = [(y, z) for y, z in TROUS_CHARIOT if y0 < y < y1 and z0 < z < z1]
    sk = Sketch(p, pl)
    for y, z in bas:
        sk.circle((x0, y, z), D3)
    cut(p, sk.end("Esquisse Trous des vis basses"), "Trous des vis basses", x1 - x0,
        len(bas) * math.pi * (D3 / 2) ** 2 * (x1 - x0))
    finish(p, ACIER, {
        "Matériau": "Acier inoxydable, tôle ou feuillard de 1 mm",
        "Procédé": "Débit 24 x 6 à la cisaille ou à la scie, ébavurer ; percer Ø3,4 à travers les trous de la "
                   "semelle imprimée, plaquette serrée dans son logement (gabarit de perçage)",
        "Référence fournisseur": "à faire (pas de pièce du commerce)",
        "Description": "Plaquette d'appui des deux vis basses du MGN9H sous le porte-tablette du Graal (audit G15) : "
                       "logée de 1 mm dans la semelle, à fleur, elle reprend la tête des deux M3 x 6 ; la semelle "
                       "n'a que 0,8 mm de matière entre ces trous et son bord (le dos empêche de l'élargir) ; "
                       "position basse, repère ROBOT",
    }, METAL)
    return p


# ======================================================================= poulies
def _poulie(p, y_axe):
    c = (X_AX, y_axe)
    for nm, (za, zb), d in (("Flasque cote servo", Z_FS, FLASQUE_D), ("Denture", Z_DENT, 2 * R_EXT),
                             ("Flasque cote colonne", Z_FC, FLASQUE_D)):
        pl = p.plane(2, zb, "Plan " + nm.lower())
        sk = Sketch(p, pl)
        sk.circle((c[0], c[1], zb), d)
        boss(p, sk.end("Esquisse " + nm), nm, zb - za, math.pi * (d / 2) ** 2 * (zb - za),
             check=box_is([None, None, za, None, None, None]))
    return c


def _gorges(p, y_axe):
    zb = Z_DENT[1]
    sk = Sketch(p, "Plan denture")
    sk.circle((X_AX, y_axe + GORGE_R, zb), GORGE_D)
    one = lens(R_EXT, GORGE_D / 2, GORGE_R) * (Z_DENT[1] - Z_DENT[0])
    cut(p, sk.end("Esquisse Gorge GT2"), "Gorge GT2", Z_DENT[1] - Z_DENT[0], one, tol=0.05)
    px = p.plane(0, X_AX, "Plan axe X")
    py = p.plane(1, y_axe, "Plan axe Y")
    ax = axis(p, (px, py), "Axe de la poulie")
    circ_pattern(p, "Gorge GT2", ax, DENTS, -(DENTS - 1) * one, tol=0.5)


def poulie_motrice_graal(sw):
    p = new_part(sw)
    pl = p.plane(2, Z_PALONNIER, "Plan face du palonnier")
    sk = Sketch(p, pl)
    sk.circle((X_AX, Y_P, Z_PALONNIER), MOYEU_D)
    boss(p, sk.end("Esquisse Moyeu"), "Moyeu", Z_PALONNIER - Z_FS[1],
         math.pi * (MOYEU_D / 2) ** 2 * (Z_PALONNIER - Z_FS[1]),
         check=box_is([None, None, Z_FS[1], None, None, Z_PALONNIER]))
    _poulie(p, Y_P)
    sk = Sketch(p, pl)
    for dx, dy in ((TETON_R, 0.0), (-TETON_R, 0.0), (0.0, TETON_R), (0.0, -TETON_R)):
        sk.circle((X_AX + dx, Y_P + dy, Z_PALONNIER), TETON_D)
    boss(p, sk.end("Esquisse Tetons du palonnier"), "Tetons du palonnier", TETON_L,
         4 * math.pi * (TETON_D / 2) ** 2 * TETON_L, check=box_is([None, None, None, None, None, Z_PALONNIER + TETON_L]))
    # le plan « flasque côté colonne » est à Z_FC[1] (-79,7) : la face extérieure est à Z_FC[0]
    pl0 = p.plane(2, Z_FC[0], "Plan face cote colonne")
    sk = Sketch(p, pl0)
    sk.circle((X_AX, Y_P, Z_FC[0]), D3)
    L = Z_PALONNIER - Z_FC[0]
    cut(p, sk.end("Esquisse Alesage de la vis"), "Alesage de la vis", L, math.pi * (D3 / 2) ** 2 * L)
    sk = Sketch(p, pl0)
    sk.circle((X_AX, Y_P, Z_FC[0]), LAM_POULIE_D)
    cut(p, sk.end("Esquisse Lamage de la vis"), "Lamage de la vis", LAM_POULIE_P,
        math.pi * ((LAM_POULIE_D / 2) ** 2 - (D3 / 2) ** 2) * LAM_POULIE_P)
    sk = Sketch(p, pl)
    sk.circle((X_AX, Y_P, Z_PALONNIER), EVID_D)
    cut(p, sk.end("Esquisse Degagement de la tete"), "Degagement de la tete", EVID_P,
        math.pi * ((EVID_D / 2) ** 2 - (D3 / 2) ** 2) * EVID_P)
    _gorges(p, Y_P)
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D sur la face côté colonne (Z -80,7), sans support ; 100 % ; buse 0,4, couches 0,12",
        "Description": "Poulie motrice GT2 28 dents du monte-Graal, sur le palonnier du ST3215 : 4 tétons Ø2,3 "
                       "dans les trous du palonnier (couple), vis M3 x 10 DIN 912 à la place de la vis du palonnier "
                       "(dégagement Ø6,2 pour la tête que montre le modèle du servo)",
    })
    return p


def poulie_folle_graal(sw):
    p = new_part(sw)
    _poulie(p, Y_I)
    sk = Sketch(p, "Plan flasque cote colonne")
    sk.circle((X_AX, Y_I, Z_FC[1]), ROULEMENT[1])
    L = Z_FS[1] - Z_FC[0]
    cut_through(p, sk.end("Esquisse Logement des roulements"), "Logement des roulements",
                math.pi * (ROULEMENT[1] / 2) ** 2 * L)
    _gorges(p, Y_I)
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D sur une face de flasque, sans support ; 100 % ; 2 x MR105ZZ chassés",
        "Description": "Poulie folle GT2 28 dents du monte-Graal, sur 2 roulements MR105ZZ et la vis-axe M5",
    })
    return p


# ======================================================================= courroie
def courroie_graal_c(sw):
    p = new_part(sw)
    z0, z1 = COURROIE_Z
    r0, r1 = R_COURROIE
    pl = p.plane(2, z0, "Plan bord de la courroie")
    sk = rect_sk(p, pl, 2, z0, (X_AX - r1, Y_P), (X_AX + r1, Y_I), "Esquisse Brins")
    boss(p, sk, "Brins", z1 - z0, 2 * r1 * (Y_I - Y_P) * (z1 - z0), check=box_is([None, None, z0, None, None, z1]))
    sk = Sketch(p, pl)
    for y in (Y_P, Y_I):
        sk.circle((X_AX, y, z0), 2 * r1)
        sk.circle((X_AX, y, z0), 2 * r0)
    half = math.pi * (r1 * r1 - r0 * r0) / 2
    boss(p, sk.end("Esquisse Enroulements"), "Enroulements", z1 - z0, 2 * half * (z1 - z0),
         check=box_is([None, Y_P - r1, z0, None, Y_I + r1, z1]))
    sk = rect_sk(p, pl, 2, z0, (X_AX - r0, Y_P), (X_AX + r0, Y_I), "Esquisse Interieur")
    cut(p, sk, "Interieur", z1 - z0, 2 * r0 * (Y_I - Y_P) * (z1 - z0))
    sk = rect_sk(p, pl, 2, z0, (X_AX - r1 - 0.06, COUPURE_Y[0]), (X_AX - r0 + 0.06, COUPURE_Y[1]), "Esquisse Coupure")
    cut(p, sk, "Coupure", z1 - z0, (r1 - r0) * (COUPURE_Y[1] - COUPURE_Y[0]) * (z1 - z0))
    finish(p, GRIS, {
        "Matériau": "Courroie GT2 6 mm, caoutchouc et fibre de verre",
        "Procédé": "Commerce, coupée à la longueur",
        "Référence fournisseur": "GT2 6 mm ouverte (au mètre)",
        "Description": "Courroie du monte-Graal (modèle lisse de 1,38, dessinée en position basse) : "
                       "pas primitif ≈ 568 mm moins la coupure, deux bouts serrés dans l'oreille",
    })
    return p


# ======================================================================= supports
def support_moteur_graal(sw):
    p = new_part(sw)
    x0, x1, y0, y1, z0, z1 = PLAQUE_SERVO
    za, zf = z0, z1                       # face arrière de la plaque, face d'appui du servo
    pl = p.plane(2, za, "Plan arriere de la plaque")
    sk = rect_sk(p, pl, 2, za, (x0, y0), (x1, y1), "Esquisse Plaque du servo")
    boss(p, sk, "Plaque du servo", z1 - z0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([x0, y0, z0, x1, y1, z1]))
    x0, x1, y0, y1, z0, z1 = BLOC_COLONNE
    sk = rect_sk(p, pl, 2, z1, (x0, y0), (x1, y1), "Esquisse Bloc de la colonne")
    boss(p, sk, "Bloc de la colonne", z1 - z0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([None, None, z0, None, None, zf]))
    pc = p.plane(2, z0, "Plan face de la colonne")
    sk = rect_sk(p, pc, 2, z0, (TENON_X[0], y0), (TENON_X[1], y1), "Esquisse Tenon")
    boss(p, sk, "Tenon", 1.5, (TENON_X[1] - TENON_X[0]) * (y1 - y0) * 1.5, check=box_is([None, None, z0 - 1.5, None, None, None]))
    x0, x1, y0, y1, z0, z1 = BUTEE_BAS
    sk = rect_sk(p, pl, 2, z1, (x0, y0), (x1, y1), "Esquisse Butee basse")
    boss(p, sk, "Butee basse", z1 - z0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([None, None, -86.5, None, None, zf]))
    pf = p.plane(2, zf, "Plan appui du servo")
    sk = Sketch(p, pf)
    sk.circle((X_AX, Y_P, zf), PASSAGE_PALONNIER)
    cut(p, sk.end("Esquisse Passage du palonnier"), "Passage du palonnier", 3.0, math.pi * (PASSAGE_PALONNIER / 2) ** 2 * 3.0)
    x0, x1, y0, y1, d = PLATEAU
    r = PASSAGE_PALONNIER / 2
    dv = (x1 - x0) * (y1 - y0) * d - d * (r * r * math.acos((y0 - Y_P) / r) - (y0 - Y_P) * math.sqrt(r * r - (y0 - Y_P) ** 2))
    sk = rect_sk(p, pf, 2, zf, (x0, y0), (x1, y1), "Esquisse Degagement du plateau du servo")
    cut(p, sk, "Degagement du plateau du servo", d, dv)
    sk = Sketch(p, pf)
    for x, y in VIS_BOITIER:
        sk.circle((x, y, zf), VIS_BOITIER_D)
    cut(p, sk.end("Esquisse Degagements des vis du boitier"), "Degagements des vis du boitier", VIS_BOITIER_P,
        2 * math.pi * (VIS_BOITIER_D / 2) ** 2 * VIS_BOITIER_P)
    sk = Sketch(p, pl)
    for x, y in TROUS_M2:
        sk.circle((x, y, za), M2_D)
    cut(p, sk.end("Esquisse Trous du servo"), "Trous du servo", 3.0, 4 * math.pi * (M2_D / 2) ** 2 * 3.0)
    sk = Sketch(p, pl)
    for x, y in TROUS_M2:
        sk.circle((x, y, za), M2_CSK)
    csk_cut(p, sk.end("Esquisse Fraisures du servo"), "Fraisures du servo", M2_D, M2_CSK, 4)
    L = zf - (-86.5)
    sk = Sketch(p, pf)
    for y in TROUS_M5:
        sk.circle((X_AX, y, zf), D5)
    cut(p, sk.end("Esquisse Trous de la colonne"), "Trous de la colonne", L, 2 * math.pi * (D5 / 2) ** 2 * L)
    sk = Sketch(p, pf)
    for y in TROUS_M5:
        sk.circle((X_AX, y, zf), LAM5_D)
    h = zf - LAM5_FOND
    cut(p, sk.end("Esquisse Lamages de la colonne"), "Lamages de la colonne", h,
        2 * math.pi * ((LAM5_D / 2) ** 2 - (D5 / 2) ** 2) * h)
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D sur la face d'appui du servo (Z -67,33), tenon et bloc vers le haut, sans support ; "
                   "100 % ou 6 périmètres",
        "Description": "Support du ST3215 du monte-Graal : plaque sur les deux bandes d'appui du servo (4 x vis "
                   "autotaraudeuses ST2,2 x 9,5 DIN 7982 fraisées, dégagement du plateau central et du palonnier), "
                   "bloc sur la face avant de la colonne (2 x M5 x 12 DIN 912 + écrous marteau, tenon dans la "
                   "rainure), butée basse de l'aile ; tension de la courroie : faire glisser le support vers le bas "
                   "(0 à 5 mm : au-delà, le MGN9H quitte le rail en bas) puis serrer les deux M5",
    })
    return p


def support_poulie_haute_graal(sw):
    p = new_part(sw)
    x0, x1, y0, y1, z0, z1 = PLAQUE_HAUTE
    pl = p.plane(2, z0, "Plan face de la colonne")
    sk = rect_sk(p, pl, 2, z0, (x0, y0), (x1, y1), "Esquisse Plaque")
    boss(p, sk, "Plaque", z1 - z0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([x0, y0, z0, x1, y1, z1]))
    x0, x1, y0, y1, z0, z1 = PLAQUE_INT
    pl2 = p.plane(2, z0, "Plan arriere du retour")
    sk = rect_sk(p, pl2, 2, z0, (x0, y0), (x1, y1), "Esquisse Retour")
    boss(p, sk, "Retour", z1 - z0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([x0, None, -85.0, None, None, -82.0]))
    x0, x1, y0, y1, z0, z1 = BUTEE_HAUT
    pl3 = p.plane(2, z0, "Plan avant de la plaque")
    sk = rect_sk(p, pl3, 2, z0, (x0, y0), (x1, y1), "Esquisse Butee haute")
    boss(p, sk, "Butee haute", z1 - z0, (x1 - x0) * (y1 - y0) * (z1 - z0), check=box_is([None, None, -85.0, None, None, z1]))
    sk = rect_sk(p, pl, 2, -85.0, (TENON_X[0], y0), (TENON_X[1], y1), "Esquisse Tenon")
    boss(p, sk, "Tenon", 1.5, (TENON_X[1] - TENON_X[0]) * (y1 - y0) * 1.5, check=box_is([None, None, -86.5, None, None, None]))
    sk = Sketch(p, pl3)
    sk.circle((X_AX, Y_I, BOSSE_Z[0]), BOSSE_D)
    h = BOSSE_Z[1] - BOSSE_Z[0]
    boss(p, sk.end("Esquisse Appui du roulement"), "Appui du roulement", h, math.pi * (BOSSE_D / 2) ** 2 * h,
         check=box_is([None, None, -86.5, None, None, -72.5]))
    sk = Sketch(p, pl3)
    sk.circle((X_AX, Y_I, -82.0), AXE_D)
    cut_through(p, sk.end("Esquisse Passage de l'axe"), "Passage de l'axe", math.pi * (AXE_D / 2) ** 2 * (4.5 + h))
    finish(p, NOIR, {
        "Matériau": "PETG noir",
        "Procédé": "Impression 3D couchée sur la face X 76 (retour et butée), sans support ; 100 % ou 6 périmètres",
        "Description": "Support de la poulie haute du monte-Graal : serré sur la face avant de la colonne par la "
                       "vis-axe M5 x 20 DIN 7984 et un écrou marteau, tenon dans la rainure, butée haute ; contre le toit "
                       "(Y 337 pour 337,5) : la tension se règle au support du servo ; vis-axe à 0,5 N·m "
                       "(appui imprimé de la bague intérieure)",
    })
    return p


# ======================================================================= commerce
def roulement_mr105zz(sw):
    p = new_part(sw)
    d, D, B = ROULEMENT
    pl = p.plane(2, -B / 2, "Plan face du roulement")
    sk = Sketch(p, pl)
    sk.circle((0.0, 0.0, -B / 2), D)
    sk.circle((0.0, 0.0, -B / 2), d)
    boss(p, sk.end("Esquisse Bagues"), "Bagues", B, math.pi * (D * D - d * d) / 4 * B,
         check=box_is([-D / 2, -D / 2, -B / 2, D / 2, D / 2, B / 2]))
    finish(p, ACIER, {
        "Matériau": "Acier 52100",
        "Procédé": "Commerce",
        "Référence fournisseur": "MR105ZZ (5 x 10 x 4)",
        "Description": "Roulement à billes MR105ZZ, modèle simplifié (axe Z, centré sur l'origine)",
    }, METAL)
    return p


def vis_m5x20_din7984(sw):
    """Même repère que `ascenseur/vis_m5x25_din7984` : appui de la tête en z 0, tête vers -z, tige vers +z."""
    p = new_part(sw)
    sk = Sketch(p, "Front Plane")
    sk.circle((0.0, 0.0, 0.0), 8.5)
    boss(p, sk.end("Esquisse Tete"), "Tete", 3.5, math.pi * 4.25 ** 2 * 3.5,
         check=box_is([-4.25, -4.25, -3.5, 4.25, 4.25, 0.0]))
    sk = Sketch(p, "Front Plane")
    sk.circle((0.0, 0.0, 0.0), 5.0)
    boss(p, sk.end("Esquisse Tige"), "Tige", 20.0, math.pi * 2.5 ** 2 * 20.0,
         check=box_is([None, None, -3.5, None, None, 20.0]))
    sk = Sketch(p, p.plane(2, -3.5, "Plan dessus de la tete"))
    sk.poly(hexagon((0.0, 0.0, -3.5), 3.0, 2))
    cut(p, sk.end("Esquisse Six pans creux"), "Six pans creux", 2.0, hex_area(3.0) * 2.0)
    finish(p, ACIER, {
        "Matériau": "Acier 8.8 zingué",
        "Procédé": "Commerce",
        "Référence fournisseur": "DIN 7984 M5 x 20",
        "Description": "Vis CHC tête basse M5 x 20 : axe de la poulie haute du monte-Graal, dans un écrou marteau",
    }, METAL)
    return p


def cale_m5_5x8x1(sw):
    p = new_part(sw)
    d, D, e = CALE
    sk = Sketch(p, "Front Plane")
    sk.circle((0.0, 0.0, 0.0), D)
    sk.circle((0.0, 0.0, 0.0), d)
    boss(p, sk.end("Esquisse Cale"), "Cale", e, math.pi * (D * D - d * d) / 4 * e,
         check=box_is([-D / 2, -D / 2, 0.0, D / 2, D / 2, e]))
    finish(p, ACIER, {
        "Matériau": "Acier inoxydable",
        "Procédé": "Commerce",
        "Référence fournisseur": "Rondelle de calage 5 x 8 x 1 (cale de modélisme / DIN 988 hors série)",
        "Description": "Cale de la poulie haute du monte-Graal : appuie sur la bague intérieure du roulement "
                       "seulement (Ø8 sous le flasque du roulement) ; axe Z, face en z 0",
    }, METAL)
    return p


PARTS = [
    ("graal_c_socle", graal_c_socle), ("graal_c_coupe", graal_c_coupe),
    ("porte_tablette_graal", porte_tablette_graal), ("machoire_graal", machoire_graal),
    ("plaquette_appui_graal", plaquette_appui_graal),
    ("poulie_motrice_graal", poulie_motrice_graal), ("poulie_folle_graal", poulie_folle_graal),
    ("courroie_graal_c", courroie_graal_c), ("support_moteur_graal", support_moteur_graal),
    ("support_poulie_haute_graal", support_poulie_haute_graal),
    ("roulement_mr105zz", roulement_mr105zz), ("vis_m5x20_din7984", vis_m5x20_din7984),
    ("cale_m5_5x8x1", cale_m5_5x8x1),
]
STL = ("graal_c_socle", "graal_c_coupe", "porte_tablette_graal", "machoire_graal", "poulie_motrice_graal",
       "poulie_folle_graal", "support_moteur_graal", "support_poulie_haute_graal")


def stl(p, name):
    out = os.path.join(MECH, G, "stl", name + ".stl")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    err = p.doc.SaveAs3(out, 0, 1)
    if err != 0 or not os.path.exists(out):
        raise RuntimeError("STL %s : %s" % (name, err))
    return out


# ======================================================================= assemblage
PRE_OPEN = set()     # documents ouverts avant le script : jamais fermés par lui


def norm(path):
    return os.path.normcase(os.path.normpath(path))


def open_doc(sw, rel):
    """Ouvre une pièce si besoin (AddComponent5 l'exige) ; rend (document, ouvert ici)."""
    path = os.path.join(MECH, rel)
    d = typed(sw.GetOpenDocumentByName(path), mod.IModelDoc2)
    if d is not None:
        return d, False
    r = sw.OpenDoc6(path, 2 if rel.upper().endswith("SLDASM") else 1, 1, "", 0, 0)
    d = typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)
    if d is None:
        raise RuntimeError("ouverture " + rel)
    return d, norm(path) not in PRE_OPEN


def math_transform(sw, rows, t):
    mu = typed(sw.GetMathUtility(), mod.IMathUtility)
    data = [v for r in rows for v in r] + [v / 1000.0 for v in t] + [1, 0, 0, 0]
    return typed(mu.CreateTransform(VARIANT(S.ARR, data)), mod.IMathTransform)


IDENT = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
ROT_RAIL = ((0, 0, -1), (-1, 0, 0), (0, 1, 0))       # x -> -Z, y -> -X, z -> +Y
ROT_SERVO = ((0, 1, 0), (0, 0, -1), (-1, 0, 0))      # x -> +Y, y -> -Z, z -> -X
ROT_VIS = ((-1, 0, 0), (0, 1, 0), (0, 0, -1))        # demi-tour autour de Y : tige vers -Z


def add(sw, doc, rel, rows=IDENT, t=(0, 0, 0), config=""):
    path = os.path.join(MECH, rel)
    part, mine = open_doc(sw, rel)
    sw.ActivateDoc3(doc.GetTitle(), False, 0, 0)
    asm = typed(doc, mod.IAssemblyDoc)
    c = typed(asm.AddComponent5(path, 0, "", False, config, 0, 0, 0), mod.IComponent2)
    if c is None:
        raise RuntimeError("insertion " + rel)
    if config and c.ReferencedConfiguration != config:
        c.ReferencedConfiguration = config
    doc.ClearSelection2(True)
    c.Select4(False, None, False)
    asm.UnfixComponent()
    doc.ClearSelection2(True)
    c.Transform2 = math_transform(sw, rows, t)
    if mine:
        sw.CloseDoc(part.GetTitle())
        sw.ActivateDoc3(doc.GetTitle(), False, 0, 0)
    return c


def features_of(doc):
    out, f = [], typed(doc.FirstFeature(), mod.IFeature)
    while f is not None:
        out.append(f)
        f = typed(f.GetNextFeature(), mod.IFeature)
    return out


def asm_plane(doc, base, dist, name):
    """Plan de référence de l'assemblage à `dist` mm du plan de base, vérifié par son origine."""
    axis_n = {"Right Plane": 0, "Top Plane": 1, "Front Plane": 2}[base]
    fm = typed(doc.FeatureManager, mod.IFeatureManager)
    ext = typed(doc.Extension, mod.IModelDocExtension)
    for opt in (8, 8 | 256):
        before = {f.Name for f in features_of(doc)}
        doc.ClearSelection2(True)
        assert ext.SelectByID2(base, "PLANE", 0, 0, 0, False, 0, None, 0), base
        fm.InsertRefPlane(opt, abs(dist) / 1000.0, 0, 0, 0, 0)
        new = [f for f in features_of(doc) if f.Name not in before and f.GetTypeName2() == "RefPlane"]
        if not new:
            raise RuntimeError("plan " + name)
        f = new[0]
        org = list(typed(typed(f.GetSpecificFeature2(), mod.IRefPlane).Transform, mod.IMathTransform).ArrayData)[9:12]
        doc.ClearSelection2(True)
        if abs(org[axis_n] * 1000 - dist) < 1e-6:
            f.Name = name
            f.Select2(False, 0)
            doc.BlankRefGeom()
            doc.ClearSelection2(True)
            return name
        f.Select2(False, 0)
        ext.DeleteSelection2(0)
    raise RuntimeError("plan " + name)


def last_mate(doc):
    f = typed(doc.FirstFeature(), mod.IFeature)
    while f is not None and f.GetTypeName2() != "MateGroup":
        f = typed(f.GetNextFeature(), mod.IFeature)
    last, sub = None, typed(f.GetFirstSubFeature(), mod.IFeature)
    while sub is not None:
        last, sub = sub, typed(sub.GetNextSubFeature(), mod.IFeature)
    return last


class Asm:
    """Sélection par nom : « plan@composant@assemblage » ou plan de l'assemblage."""

    def __init__(self, doc):
        self.doc = doc
        self.asm = typed(doc, mod.IAssemblyDoc)
        self.ext = typed(doc.Extension, mod.IModelDocExtension)
        t = doc.GetTitle()
        self.name = t[:-7] if t.upper().endswith(".SLDASM") else t

    def comp(self, prefix, k=1):
        for c in self.asm.GetComponents(True):
            c = typed(c, mod.IComponent2)
            if c.Name2 == "%s-%d" % (prefix, k):
                return c
        raise KeyError("%s-%d" % (prefix, k))

    def ref(self, comp, plane):
        return "%s@%s@%s" % (plane, comp, self.name) if comp else plane

    def select(self, refs):
        self.doc.ClearSelection2(True)
        for k, r in enumerate(refs):
            if not self.ext.SelectByID2(r, "PLANE", 0, 0, 0, k > 0, 1, None, 0):
                raise RuntimeError("sélection " + r)

    def coinc(self, a, b, name):
        self.select((a, b))
        r = self.asm.AddMate5(0, 2, False, 0, 0, 0, 1, 1, 0, 0, 0, False, False, 0)
        m, err = (r if isinstance(r, tuple) else (r, None))
        if m is None:
            raise RuntimeError("liaison %s : erreur %s" % (name, err))
        last_mate(self.doc).Name = name
        self.doc.ClearSelection2(True)

    def limit(self, a, b, d, lo, hi, name, comp, sw, want):
        """Distance limite : CreateMateData + CreateMate (une limite par AddMate5 fige la pièce).
        Une distance a deux solutions : la liaison est refaite retournée tant que la boîte de `comp`
        ne vaut pas `want` (pièce dessinée dans le repère, remise en place avant chaque essai)."""
        c = self.comp(*comp.rsplit("-", 1)[:1], int(comp.rsplit("-", 1)[1]))
        for flip in (False, True):
            c.Transform2 = math_transform(sw, IDENT, (0, 0, 0))
            self.doc.ForceRebuild3(False)
            self.select((a, b))
            sm = typed(self.doc.SelectionManager, mod.ISelectionMgr)
            ents = [sm.GetSelectedObject6(i, -1) for i in (1, 2)]
            md = typed(self.asm.CreateMateData(5), mod.IDistanceMateFeatureData)
            md._oleobj_.Invoke(1, 0, 4, False, VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH,
                                                      [e._oleobj_ for e in ents]))
            md.MateAlignment = 2
            md.FlipDimension = flip
            md.Distance = d / 1000.0
            md.MaximumDistance = hi / 1000.0
            md.MinimumDistance = lo / 1000.0
            self.doc.ClearSelection2(True)
            if self.asm.CreateMate(md) is None:
                raise RuntimeError("liaison " + name)
            f = last_mate(self.doc)
            f.Name = name
            self.doc.ForceRebuild3(False)
            box = [v * 1000 for v in c.GetBox(False, False)]
            if all(abs(box[k] - want[k]) <= 1.0 for k in range(6)):
                return f
            print("   %s retournée : %s" % (name, [round(v, 2) for v in box]), flush=True)
            self.doc.ClearSelection2(True)
            f.Select2(False, 0)
            self.ext.DeleteSelection2(0)
        raise RuntimeError("liaison %s : aucune solution à sa place" % name)

    def place3(self, comp, pairs, name):
        """Trois coïncidences plan de la pièce / plan de l'assemblage."""
        for k, (pl, target) in enumerate(pairs):
            self.coinc(self.ref(comp, pl), target, "%s %s" % (name, "XYZ"[k] if len(pairs) == 3 else k + 1))


# pièces dessinées dans le repère ROBOT : leurs plans de base sur ceux de l'assemblage
EN_PLACE = ["support_moteur_graal", "support_poulie_haute_graal", "poulie_motrice_graal", "poulie_folle_graal",
            "courroie_graal_c"]
BASE3 = (("Right Plane", "Right Plane"), ("Top Plane", "Top Plane"), ("Front Plane", "Front Plane"))
PLANS = [  # nom, plan de base, cote (mm)
    ("Plan X 98 axes", "Right Plane", X_AX), ("Plan X 83,3 rail", "Right Plane", RAIL_X),
    ("Plan Z -95 colonne", "Front Plane", COL_Z), ("Plan Z -51,33 servo", "Front Plane", SERVO_Z0),
    ("Plan Y 7,5 plaque", "Top Plane", Y_PLAQUE), ("Plan Y 191 rail", "Top Plane", RAIL_Y),
    ("Plan Y 68 poulie motrice", "Top Plane", Y_P), ("Plan Y 324 poulie haute", "Top Plane", Y_I),
    ("Plan Z -78,4 roulement bas", "Front Plane", Z_ROULEMENTS[0]),
    ("Plan Z -74,4 roulement haut", "Front Plane", Z_ROULEMENTS[1]),
    ("Plan Z -72,4 cale", "Front Plane", Z_CALE), ("Plan Z -71,4 rondelle", "Front Plane", Z_RONDELLE),
    ("Plan Z -70,4 vis-axe", "Front Plane", Z_TETE_VIS),
]
# boîtes attendues (mm) des composants, position basse ; None = non contrôlé
ATTENDU = {
    "profile_2020_330-1": (88.0, 7.5, -105.0, 108.0, 337.5, -85.0),
    "mgn9_rail-1": (81.5, 66.0, -99.5, 88.0, 316.0, -90.5),
    "mgn9h_chariot-1": (78.0, 71.68, -105.0, 86.0, 112.32, -85.0),
    "porte_tablette_graal-1": (-20.0, 72.0, -105.0, 87.96, 112.0, -62.0),
    "plaquette_appui_graal-1": PLAQUETTE[0::2] + PLAQUETTE[1::2],
    "graal_c_socle-1": (-32.0, 0.0, Z_DOS, 32.0, 135.0, Z_DOS + SOCLE_B),
    "roulement_mr105zz-1": (93.0, 319.0, -80.4, 103.0, 329.0, -76.4),
    "roulement_mr105zz-2": (93.0, 319.0, -76.4, 103.0, 329.0, -72.4),
    "vis_m5x20_din7984-1": (93.75, 319.75, -90.4, 102.25, 328.25, -66.9),
}


def monte_graal_c(sw):
    doc = typed(sw.NewDocument(os.path.join(MECH, "_templates", "Assemblage.ASMDOT"), 0, 0, 0), mod.IModelDoc2)
    A = Asm(doc)
    for nm, base, d in PLANS:
        asm_plane(doc, base, d, nm)
    for n in EN_PLACE + ["porte_tablette_graal", "machoire_graal", "plaquette_appui_graal", "graal_c_socle",
                         "graal_c_coupe"]:
        add(sw, doc, os.path.join(G, n + ".SLDPRT"))
    add(sw, doc, os.path.join("chassis", "profile_2020_330.SLDPRT"), IDENT, (X_AX, Y_PLAQUE, COL_Z))
    add(sw, doc, os.path.join("ascenseur", "mgn9_rail.SLDPRT"), ROT_RAIL, (RAIL_X, RAIL_Y, COL_Z), "250 mm")
    add(sw, doc, os.path.join("ascenseur", "mgn9h_chariot.SLDPRT"), ROT_RAIL, (RAIL_X, YC_BAS, COL_Z), "9H")
    add(sw, doc, os.path.join("actionneurs", "feetech_sts3215.SLDPRT"), ROT_SERVO, (X_AX, Y_P, SERVO_Z0))
    for z in Z_ROULEMENTS:
        add(sw, doc, os.path.join(G, "roulement_mr105zz.SLDPRT"), IDENT, (X_AX, Y_I, z))
    add(sw, doc, os.path.join(G, "cale_m5_5x8x1.SLDPRT"), IDENT, (X_AX, Y_I, Z_CALE))
    add(sw, doc, os.path.join("ascenseur", "rondelle_m5_iso7089.SLDPRT"), IDENT, (X_AX, Y_I, Z_RONDELLE))
    add(sw, doc, os.path.join(G, "vis_m5x20_din7984.SLDPRT"), ROT_VIS, (X_AX, Y_I, Z_TETE_VIS))
    doc.ForceRebuild3(False)

    for n in EN_PLACE:
        A.place3(n + "-1", BASE3, n)
    A.place3("profile_2020_330-1", (("Right Plane", "Plan X 98 axes"), ("Top Plane", "Plan Y 7,5 plaque"),
                                    ("Front Plane", "Plan Z -95 colonne")), "Colonne")
    # rail et chariot : y pièce -> -X, x pièce -> -Z, z pièce -> +Y
    A.place3("mgn9_rail-1", (("Top Plane", "Plan X 83,3 rail"), ("Front Plane", "Plan Y 191 rail"),
                             ("Right Plane", "Plan Z -95 colonne")), "Rail")
    A.coinc(A.ref("porte_tablette_graal-1", "Right Plane"), "Right Plane", "Porte-tablette X")
    A.coinc(A.ref("porte_tablette_graal-1", "Front Plane"), "Front Plane", "Porte-tablette Z")
    A.limit(A.ref("porte_tablette_graal-1", "Plan dessous tablette"), "Top Plane", 104.0, 104.0, 104.0 + COURSE,
            "Course de la tablette", "porte_tablette_graal-1", sw, ATTENDU["porte_tablette_graal-1"])
    A.place3("mgn9h_chariot-1", (("Top Plane", "Plan X 83,3 rail"),
                                 ("Front Plane", A.ref("porte_tablette_graal-1", "Plan centre chariot")),
                                 ("Right Plane", "Plan Z -95 colonne")), "Chariot")
    A.place3("machoire_graal-1", (("Right Plane", A.ref("porte_tablette_graal-1", "Right Plane")),
                                  ("Top Plane", A.ref("porte_tablette_graal-1", "Top Plane")),
                                  ("Front Plane", A.ref("porte_tablette_graal-1", "Front Plane"))), "Machoire")
    A.place3("plaquette_appui_graal-1", (("Right Plane", A.ref("porte_tablette_graal-1", "Right Plane")),
                                         ("Top Plane", A.ref("porte_tablette_graal-1", "Top Plane")),
                                         ("Front Plane", A.ref("porte_tablette_graal-1", "Front Plane"))),
             "Plaquette")
    # servo : z pièce -> -X, y pièce -> -Z, x pièce -> +Y
    A.place3("feetech_sts3215-1", (("Front Plane", "Plan X 98 axes"), ("Right Plane", "Plan Y 68 poulie motrice"),
                                   ("Top Plane", "Plan Z -51,33 servo")), "Servo")
    for k, z in ((1, "Plan Z -78,4 roulement bas"), (2, "Plan Z -74,4 roulement haut")):
        A.place3("roulement_mr105zz-%d" % k, (("Right Plane", "Plan X 98 axes"),
                                              ("Top Plane", "Plan Y 324 poulie haute"), ("Front Plane", z)),
                 "Roulement %d" % k)
    for n, z in (("cale_m5_5x8x1-1", "Plan Z -72,4 cale"), ("rondelle_m5_iso7089-1", "Plan Z -71,4 rondelle"),
                 ("vis_m5x20_din7984-1", "Plan Z -70,4 vis-axe")):
        A.place3(n, (("Right Plane", "Plan X 98 axes"), ("Top Plane", "Plan Y 324 poulie haute"),
                     ("Front Plane", z)), n.split("-")[0])
    A.coinc(A.ref("graal_c_socle-1", "Right Plane"), "Right Plane", "Graal X")
    A.coinc(A.ref("graal_c_socle-1", "Front Plane"), "Front Plane", "Graal Z")
    A.limit(A.ref("graal_c_socle-1", "Plan plafond de la fenetre"), "Top Plane", FEN_H1, FEN_H1,
            FEN_H1 + GRAAL_LEVEE, "Hauteur du Graal", "graal_c_socle-1", sw, ATTENDU["graal_c_socle-1"])
    A.place3("graal_c_coupe-1", (("Right Plane", A.ref("graal_c_socle-1", "Right Plane")),
                                 ("Top Plane", A.ref("graal_c_socle-1", "Top Plane")),
                                 ("Front Plane", A.ref("graal_c_socle-1", "Front Plane"))), "Coupe")
    doc.ForceRebuild3(False)
    return doc


def check_asm(doc):
    A = Asm(doc)
    bad = []
    for c in A.asm.GetComponents(True):
        c = typed(c, mod.IComponent2)
        b = [round(v * 1000, 2) for v in c.GetBox(False, False)]
        print("  %-30s %s" % (c.Name2, b), flush=True)
        if c.IsFixed():
            bad.append(c.Name2 + " fixe")
        want = ATTENDU.get(c.Name2)
        if want and any(abs(b[k] - want[k]) > 1.0 for k in range(6)):     # boîte de composant : approchée
            bad.append("%s %s au lieu de %s" % (c.Name2, b, want))
    if bad:
        raise RuntimeError(bad)


def resave_asm(sw):
    """Rouvre l'assemblage enregistré, le reconstruit, le contrôle et l'enregistre (références des pièces
    régénérées mises à jour : plus d'avertissement « ID interne » à l'ouverture)."""
    path = os.path.join(MECH, G, "monte_graal_c.SLDASM")
    r = sw.OpenDoc6(path, 2, 1, "", 0, 0)
    doc = typed(r[0] if isinstance(r, tuple) else r, mod.IModelDoc2)
    print("ouvert, avertissements", r[2] if isinstance(r, tuple) else "?", flush=True)
    try:
        doc.ForceRebuild3(False)
        ext = typed(doc.Extension, mod.IModelDocExtension)
        if ext.GetWhatsWrongCount():
            raise RuntimeError("erreurs de reconstruction : %d" % ext.GetWhatsWrongCount())
        check_asm(doc)
        if "--no-save" not in sys.argv:
            err = doc.Save3(1, 0, 0)
            if not err or (isinstance(err, tuple) and not err[0]):
                raise RuntimeError("enregistrement : %s" % (err,))
            print("enregistré", flush=True)
    finally:
        sw.CloseDoc(doc.GetTitle())


# ======================================================================= main
def main():
    sw = S.app()
    ouverts = [typed(d, mod.IModelDoc2).GetPathName() for d in (sw.GetDocuments() or [])]
    PRE_OPEN.update(norm(o) for o in ouverts if o)
    pris = [o for o in ouverts if os.path.basename(o).upper() in ("ROBOT.SLDASM", "MONTE_GRAAL_C.SLDASM")
            or norm(os.path.dirname(o)) == norm(os.path.join(MECH, G))]
    if pris:
        raise SystemExit("Fermer d'abord dans SolidWorks :\n  " + "\n  ".join(sorted(set(pris))))
    saisie = sw.GetUserPreferenceToggle(10)
    sw.SetUserPreferenceToggle(10, False)
    try:
        if "--resave" in sys.argv:
            resave_asm(sw)
        else:
            build(sw)
    finally:
        sw.SetUserPreferenceToggle(10, saisie)


def titles(sw):
    return {typed(d, mod.IModelDoc2).GetTitle() for d in (sw.GetDocuments() or [])}


def build(sw):
    save = "--no-save" not in sys.argv
    only = [n for a in sys.argv if a.startswith("--only=") for n in a[7:].split(",")]
    for name, make in PARTS:
        if only and name not in only:
            continue
        avant = titles(sw)
        try:
            p = make(sw)
        except Exception:
            for t in titles(sw) - avant:        # la pièce ratée, jamais enregistrée
                sw.CloseDoc(t)
            raise
        print(name, p.log, "volume %.1f" % volume(p.doc)[0], [round(v, 2) for v in bbox(p.doc)], flush=True)
        if save:
            p.save(os.path.join(G, name + ".SLDPRT"))
            if name in STL:
                print("  ", stl(p, name), flush=True)
        sw.CloseDoc(p.doc.GetTitle())
    if not only or "monte_graal_c" in only:
        doc = monte_graal_c(sw)
        try:
            check_asm(doc)
            if save:
                err = doc.SaveAs3(os.path.join(MECH, G, "monte_graal_c.SLDASM"), 0, 1)
                if err != 0:
                    raise RuntimeError("enregistrement monte_graal_c : %s" % err)
        finally:
            if save or "--keep" not in sys.argv:
                sw.CloseDoc(doc.GetTitle())


if __name__ == "__main__":
    main()
