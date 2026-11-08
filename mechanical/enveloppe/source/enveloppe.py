"""Enveloppe extérieure du robot Galileo (Eurobot 2027 / Kamelot).

Repère = repère ROBOT.SLDASM : X gauche, Y haut, Z avant, origine au sol sous le
milieu de l'axe des roues (base_footprint). Unités : mm.

Chaque pièce plane est construite à plat (plan XY, épaisseur suivant +Z, face
extérieure en haut) puis placée par une Location : la pièce SolidWorks garde un
repère propre, l'assemblage porte le placement. Les DXF sont la vue de dessus de
la pièce à plat (face extérieure vue de l'extérieur).
"""
import math
import cadquery as cq
from OCP.gp import gp_Trsf, gp_Vec

# ---------------------------------------------------------------- paramètres
T = 3.0                      # plexi
PLAQUE_X = 165.0             # demi-largeur de la plaque alu
PLAQUE_ZAR, PLAQUE_ZAV = -109.3, 110.7
Y_PLAQUE = 7.5               # dessus de la plaque (repose des flancs)
Y_HAUT = 337.5               # haut des profilés = dessous du toit
Y_TOIT = Y_HAUT + T          # 340.5
X_FLANC = PLAQUE_X - T       # 162 : face intérieure des flancs
Z_DOS = -106.35               # face arrière des profilés arrière = face int. du dos
PROF_X = 120.0               # axe des profilés 2020 (x ±110..130)
PROF_ZAV, PROF_ZAR = 97.7, -96.3
Y_ENTRETOISES = (80.0, 300.0)
R_COIN, COIN_DX, COIN_DZ = 10.0, 155.0, 99.3   # coins de la plaque : R10, centres (±155 ; -99,3 / +100,7)
FL_Z0, FL_Z1 = -99.3, 100.7      # flancs : partie droite du bord de la plaque
Z_VIS_FLANC = 12.7               # vis M3 du flanc : 12,7 mm en dedans de l'axe du profilé

# passage de roue (encodeurs : joint Ø86,6 centré y 40, +9,9 de débattement)
ARCHE_R, ARCHE_YC = 50.0, 50.0

# ascenseur graal : pince x -33,9..36,1 -> fente x -40..42 jusqu'à y 292
FENTE_X0, FENTE_X1, FENTE_YH = -40.0, 42.0, 292.0
# découpe du toit pour l'ascenseur ventouses (bloc pompes x ±82 monte à 345,9)
TOIT_DEC_X, TOIT_DEC_Z = 88.0, 58.0

# écran 5" HDMI (cotes typiques Waveshare 5" : à relever à réception)
ECR_W, ECR_H, ECR_T = 121.0, 77.0, 10.0
ECR_ZONE_W, ECR_ZONE_H = 108.0, 65.0
ECR_Z, ECR_Y = 0.0, 235.0

# mât : RPLIDAR C1 (datasheet v1.0 : base 55,6 × 23,1, tête 18,2, laser à 29,8)
MAT_X, MAT_Z = 0.0, 0.0
MAT_RI, MAT_RE = 41.0, 48.0
Y_LIDAR = 350.0                      # dessous du lidar -> plan laser 379,8
LID_BASE, LID_TETE, LID_LASER = 23.1, 18.2, 29.8
Y_FENTE_BAS = Y_LIDAR + LID_BASE     # 373,1
Y_CHAPEAU = 392.5                    # fente de 19,4 mm (< 20 mm)
Y_BALISE = 430.0                     # 430 ± 5
PILIERS = (30.0, 150.0, 270.0)       # angles dans le plan XZ (0 = +X, 90 = +Z)
VIS_MAT = (90.0, 210.0, 330.0)
R_VIS_MAT = 43.5                     # vis du mât (inserts dans la paroi R41-46)
# créneaux sur le bord du toit et anneau LED au pied du mât
CREN_H, CREN_BASE, CREN_L, CREN_G = 6.0, 2.0, 14.0, 10.0   # 340,5 -> 346,5 (3,5 mm de marge sous 350)
CREN_EP_F, CREN_EP_D = 9.0, 10.0     # épaisseur côté flanc (x 156-165) et côté dos (z -109,3 -> -99,3)
VIS_CREN_F = (159.5, (50.0, 150.0))  # vis M3 par-dessous : x robot, positions locales le long du flanc (sous un merlon)
VIS_CREN_D = (-103.0, (65.5, 89.5))  # z robot, positions locales des demi-dos (65,5 + 89,5 = 155 : symétriques)
LED_RI, LED_RE, LED_H = 50.0, 56.0, 6.5

# BAU 22 mm encastré dans un puits sous le toit
BAU_X, BAU_Z = -115.0, -50.0
Y_BAU_FACE = 327.5                   # face d'appui du BAU (tête ~33 mm -> 360,5)

# interrupteur et tirette (dos)
INTER_X, INTER_Z, INTER_W, INTER_H = 115.0, -50.0, 29.0, 22.0   # sur le toit, symétrique du BAU
TIRETTE_X, TIRETTE_Y = 90.0, 300.0

GRAVURE = True       # False : pièces sans gravure (pour isoler le calque GRAVURE des DXF)
NOIR = cq.Color(0.30, 0.31, 0.34, 0.55)   # plexi fumé (gris transparent)
BLANC = cq.Color(0.95, 0.95, 0.93)
ROUGE = cq.Color(0.85, 0.05, 0.05)
GRIS = cq.Color(0.25, 0.25, 0.28)


def loc(cols, origin):
    """Location à partir des images des axes x, y, z de la pièce (colonnes)."""
    t = gp_Trsf()
    (a, b, c), (d, e, f), (g, h, i) = cols
    t.SetValues(a, d, g, origin[0], b, e, h, origin[1], c, f, i, origin[2])
    return cq.Location(t)


# ---------------------------------------------------------------- gravure
def blason(w=46.0, h=56.0, band=3.0):
    """Écu héraldique (contour + chevron), en faces 2D à graver."""
    def ecu(sw, sh):
        y1 = sh / 2 - 0.42 * sh
        cx, cy = sw / 2, -sh / 2 + 0.12 * sh      # point de contrôle de la courbe
        right = []
        n = 14
        for k in range(1, n):
            t = k / n
            x = (1 - t) ** 2 * (sw / 2) + 2 * (1 - t) * t * cx + t * t * 0
            y = (1 - t) ** 2 * y1 + 2 * (1 - t) * t * cy + t * t * (-sh / 2)
            right.append((x, y))
        pts = [(-sw / 2, sh / 2), (sw / 2, sh / 2), (sw / 2, y1)] + right + [(0, -sh / 2)]
        pts += [(-x, y) for (x, y) in reversed(right)] + [(-sw / 2, y1)]
        return pts
    outer = cq.Workplane("XY").polyline(ecu(w, h)).close().extrude(1)
    inner = cq.Workplane("XY").polyline(ecu(w - 2 * band, h - 2 * band)).close().extrude(1)
    ring = outer.cut(inner)
    chev = (cq.Workplane("XY").polyline([(-(w / 2 - band), -6), (0, 10), (w / 2 - band, -6),
                                          (w / 2 - band, -6 - 7), (0, 10 - 7), (-(w / 2 - band), -6 - 7)])
            .close().extrude(1))
    chev = chev.intersect(cq.Workplane("XY").polyline(ecu(w - 2 * band, h - 2 * band)).close().extrude(1))
    return ring.union(chev)


def texte(s, size):
    return cq.Workplane("XY").text(s, size, 1, font="DejaVu Serif", kind="bold", halign="center", valign="center")


def graver(plate, motif, cx, cy, prof=0.4):
    m = motif.translate((cx, cy, T - prof))
    return plate.cut(m.val().scale(1) if False else m)


# ---------------------------------------------------------------- plexi
def flanc(cote):
    """cote = +1 : flanc gauche (x+, écran) ; -1 : flanc droit (x-, zone autocollant).
    À plat : u = -z (gauche) ou z (droit), v = y."""
    s = -cote  # u = s * z
    u0, u1 = sorted((s * FL_Z0, s * FL_Z1))
    p = (cq.Workplane("XY").center((u0 + u1) / 2, (Y_PLAQUE + Y_HAUT) / 2)
         .rect(u1 - u0, Y_HAUT - Y_PLAQUE).extrude(T))
    p = p.edges("|Z and >Y").fillet(6)
    # passage de roue
    arche = (cq.Workplane("XY").center(0, (Y_PLAQUE - 1 + ARCHE_YC) / 2)
             .rect(2 * ARCHE_R, ARCHE_YC - Y_PLAQUE + 1).extrude(T)
             .union(cq.Workplane("XY").center(0, ARCHE_YC).circle(ARCHE_R).extrude(T)))
    p = p.cut(arche)
    # fixations sur entretoises
    pts = [(s * z, y) for z in (PROF_ZAV - Z_VIS_FLANC, PROF_ZAR + Z_VIS_FLANC) for y in Y_ENTRETOISES]
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(pts).hole(3.4)
    if cote > 0:
        p = (p.faces(">Z").workplane(origin=(0, 0, T)).center(s * ECR_Z, ECR_Y)
             .rect(ECR_ZONE_W, ECR_ZONE_H).cutThruAll())
        p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(
            [(s * ECR_Z + dx, ECR_Y + dy) for dx in (-66, 66) for dy in (-30, 30)]).hole(3.4)
    if GRAVURE:
        p = p.cut(blason().translate((0, 150, T - 0.4)))
    if GRAVURE:
        p = p.cut(texte("GALILEO", 9).translate((0, 112, T - 0.4)))
    if cote > 0:
        L = loc(((0, 0, -1), (0, 1, 0), (1, 0, 0)), (X_FLANC, 0, 0))
    else:
        L = loc(((0, 0, 1), (0, 1, 0), (-1, 0, 0)), (-X_FLANC, 0, 0))
    return p, L


def dos():
    """À plat : u = -x, v = y ; face extérieure en z = -109,3."""
    W = COIN_DX
    p = cq.Workplane("XY").center(0, (Y_PLAQUE + Y_HAUT) / 2).rect(2 * W, Y_HAUT - Y_PLAQUE).extrude(T)
    p = p.edges("|Z and >Y").fillet(6)
    for sgn in (-1, 1):  # encoches des patins (microswitch à z -111)
        p = p.cut(cq.Workplane("XY").center(sgn * (W + 128) / 2, (Y_PLAQUE + 52) / 2 - 1)
                  .rect(W - 128 + 2, 52 - Y_PLAQUE + 2).extrude(T))
    u0, u1 = -FENTE_X1, -FENTE_X0
    fente = (cq.Workplane("XY").center((u0 + u1) / 2, (Y_PLAQUE - 1 + FENTE_YH) / 2)
             .rect(u1 - u0, FENTE_YH - Y_PLAQUE + 1).extrude(T))
    fente = fente.edges("|Z and >Y").fillet(6)
    p = p.cut(fente)
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(
        [(sx * PROF_X, y) for sx in (-1, 1) for y in Y_ENTRETOISES]).hole(5.5)
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints([(-TIRETTE_X, TIRETTE_Y)]).hole(6.2)
    if GRAVURE:
        p = p.cut(texte("TIRETTE", 5).translate((-TIRETTE_X, TIRETTE_Y - 11, T - 0.4)))
    if GRAVURE:
        p = p.cut(blason(40, 49, 2.6).translate((-(-110.0), 200, T - 0.4)))
    L = loc(((-1, 0, 0), (0, 1, 0), (0, 0, -1)), (0, 0, Z_DOS))
    return p, L


JOUE_X0, JOUE_X1 = 112.0, COIN_DX   # la pont de la plaque ventouses reste à |x| <= 103 sur -10..93°
Z_JOUE = PROF_ZAV + 10.0            # face avant des profilés avant : 107,7


def joue_avant():
    """Joue côté pince (plexi), devant le profilé avant gauche, de x 112 à 155. À plat : u = x,
    v = y ; repère = repère robot (la joue droite est la même pièce retournée)."""
    p = cq.Workplane("XY").center((JOUE_X0 + JOUE_X1) / 2, (Y_PLAQUE + Y_HAUT) / 2).rect(
        JOUE_X1 - JOUE_X0, Y_HAUT - Y_PLAQUE).extrude(T)
    p = p.edges("|Z and <X").fillet(6)
    p = p.cut(boite(138.0, 152.0, Y_PLAQUE - 1, 38.0, -1, T + 1))      # levier du microswitch du patin
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints([(PROF_X, 60.0), (PROF_X, 320.0)]).hole(5.5)
    for y in (130.0, 200.0, 270.0):        # meurtrières
        p = p.cut(boite(133.5 - 2, 133.5 + 2, y - 18, y + 18, -1, T + 1).edges("|Z").fillet(1.9))
        p = p.cut(boite(133.5 - 7, 133.5 + 7, y + 4, y + 8, -1, T + 1).edges("|Z").fillet(1.9))
    return p


def toit():
    """À plat : u = x, v = -z ; face supérieure en y = 340,5."""
    v_ar, v_av, v_av2 = -PLAQUE_ZAR, -107.7, -PLAQUE_ZAV
    pts = [(-PLAQUE_X, v_ar), (PLAQUE_X, v_ar), (PLAQUE_X, v_av2), (126, v_av2), (126, v_av),
           (TOIT_DEC_X, v_av), (TOIT_DEC_X, -TOIT_DEC_Z), (-TOIT_DEC_X, -TOIT_DEC_Z),
           (-TOIT_DEC_X, v_av), (-126, v_av), (-126, v_av2), (-PLAQUE_X, v_av2)]
    p = cq.Workplane("XY").polyline(pts).close().extrude(T)
    p = p.edges("|Z").edges(cq.selectors.BoxSelector((-170, -115, -1), (-160, 115, 5))).fillet(R_COIN)
    p = p.edges("|Z").edges(cq.selectors.BoxSelector((160, -115, -1), (170, 115, 5))).fillet(R_COIN)
    p = p.edges("|Z").edges(cq.selectors.BoxSelector((-100, -70, -1), (100, -50, 5))).fillet(6)
    vis = [(sx * PROF_X, -z) for sx in (-1, 1) for z in (PROF_ZAV, PROF_ZAR)]
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(vis).cskHole(5.5, 10.5, 90)
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints([(MAT_X, -MAT_Z)]).hole(76)
    mv = [(MAT_X + R_VIS_MAT * math.cos(math.radians(a)), -(MAT_Z + R_VIS_MAT * math.sin(math.radians(a)))) for a in VIS_MAT]
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(mv).cskHole(3.4, 6.8, 90)
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints([(BAU_X, -BAU_Z)]).hole(44)
    bv = [(BAU_X + 28 * math.cos(math.radians(a)), -(BAU_Z + 28 * math.sin(math.radians(a)))) for a in (45, 165, 285)]
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(bv).cskHole(3.4, 6.8, 90)
    cv = [(sx * VIS_CREN_F[0], -(l + FL_Z0)) for sx in (-1, 1) for l in VIS_CREN_F[1]]
    cv += [(x, -VIS_CREN_D[0]) for l in VIS_CREN_D[1] for x in (l, l - COIN_DX)]
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints(cv).hole(3.4)
    p = p.faces(">Z").workplane(origin=(0, 0, T)).pushPoints([(MAT_X + 53, -MAT_Z)]).hole(4)   # fils LED
    p = (p.faces(">Z").workplane(origin=(0, 0, T)).center(INTER_X, -INTER_Z)
         .rect(INTER_W, INTER_H).cutThruAll())
    if GRAVURE:
        p = p.cut(texte("I / O", 6).translate((INTER_X, -INTER_Z + 19, T - 0.4)))
    L = loc(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (0, Y_HAUT, 0))
    return p, L


# ---------------------------------------------------------------- PETG
def entretoise():
    """Repère local : x de 0 (face du profilé) à 32 (face du flanc) ; z = 0 sur l'axe de la
    rainure, z+ vers le bord du flanc (avant pour un profilé avant). Vissée au profilé par
    une M5 (tête noyée côté flanc) ; le flanc s'y visse par une M3 dans un insert à z = -12,7."""
    L = X_FLANC - 130.0
    p = boite(0, L, -10, 10, -17.7, 10)
    p = p.union(boite(-1.5, 0, -10, 10, -2.9, 2.9))                   # tenon dans la rainure
    # angle extérieur arrondi R7 autour du centre du coin de plaque (x 25, z 3)
    cx, cz = COIN_DX - 130.0, 3.0
    coin = boite(cx, L + 1, -11, 11, cz, 11).cut(
        cq.Workplane("XY").add(cq.Solid.makeCylinder(R_COIN - T, 30, cq.Vector(cx, -15, cz), cq.Vector(0, 1, 0))))
    p = p.cut(coin)
    p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(2.75, 40, cq.Vector(-5, 0, 0), cq.Vector(1, 0, 0))))
    p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(5.0, 6, cq.Vector(L - 5, 0, 0), cq.Vector(1, 0, 0))))
    p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCylinder(2.0, 8, cq.Vector(L - 8, 0, -Z_VIS_FLANC), cq.Vector(1, 0, 0))))
    return p


def coin(cote, avant):
    """Habillage d'angle (quart de tube R7-R10 sur l'arrondi de la plaque), toute la hauteur,
    avec lèvres de collage (VHB) derrière le flanc (et derrière le dos à l'arrière). Repère robot
    pour le coin gauche arrière ; les autres s'en déduisent par symétrie."""
    y0, y1 = Y_PLAQUE, Y_HAUT
    cx, cz = COIN_DX, -COIN_DZ
    ring = tubeY(R_COIN, R_COIN - T, y0, y1, cx, cz).intersect(boite(cx, cx + 11, y0, y1, cz - 11, cz))
    p = ring.union(boite(X_FLANC - 2, X_FLANC, 52.0, y1, cz, cz + 8))       # lèvre derrière le flanc
    if not avant:
        p = p.union(boite(cx - 10, cx, 52.0, y1, Z_DOS, Z_DOS + 2))         # lèvre derrière le dos
    for y in Y_ENTRETOISES:   # dégagement des entretoises (sauf le quart de tube)
        garde = boite(cx, 170, y - 12, y + 12, -200, cz).cut(cylY(R_COIN - T, y - 13, y + 13, cx, cz))
        p = p.cut(boite(129, X_FLANC + 0.1, y - 10.3, y + 10.3, Z_DOS - 0.1, PROF_ZAR + 17.7 + 0.3).cut(garde))
    if avant:   # symétrie avant/arrière : centre de l'arrondi avant en z = +100,7
        p = p.mirror("XY").translate((0, 0, PLAQUE_ZAV + PLAQUE_ZAR))
    if cote < 0:
        p = p.mirror("YZ")
    return p


def coin_arriere(cote):
    return coin(cote, False)


def creneaux(longueur, ep, vis):
    """Frise crénelée posée sur le bord du toit. Repère local : x le long du bord (0 → longueur),
    y vers le haut depuis le dessus du toit, z dans l'épaisseur (0 = bord extérieur, + vers
    l'intérieur). Merlons centrés sur la longueur. vis : positions x des inserts M3 (par-dessous)."""
    p = boite(0, longueur, 0, CREN_BASE, 0, ep)
    pas = CREN_L + CREN_G
    n = int((longueur - CREN_G) // pas)
    x0 = (longueur - (n * pas - CREN_G)) / 2
    for i in range(n):
        p = p.union(boite(x0 + i * pas, x0 + i * pas + CREN_L, CREN_BASE - 0.01, CREN_H, 0, ep))
    for x in vis:
        p = p.cut(cylY(2.0, -0.1, 4.5, x, 3.5))          # insert M3 court (L 4)
    return p.edges("|Z").edges(">Y").fillet(1.0)


def creneau_angle():
    """Merlon d'angle : quart de disque R10 (centre = centre de l'arrondi de la plaque), y depuis
    le dessus du toit. Quadrant x+, z-."""
    return cylY(R_COIN, 0, CREN_H).intersect(boite(0, 11, 0, CREN_H, -11, 0)).edges(">Y").fillet(1.0)


def anneau_led():
    """Anneau diffuseur (PETG naturel/translucide) au pied du mât, ruban LED 5 mm collé sur la
    paroi intérieure. Lèvre intérieure prise sous le pied du mât (feuillure). Repère : axe du mât,
    y depuis le dessus du toit."""
    p = tubeY(LED_RE, LED_RE - 1.2, 0, LED_H)                    # paroi diffusante
    p = p.union(tubeY(LED_RE, LED_RI, LED_H - 1.0, LED_H))       # couvercle
    p = p.union(tubeY(LED_RI + 1.5, LED_RI, 0, LED_H))           # paroi support du ruban
    p = p.union(tubeY(LED_RI, MAT_RE - 1.8, 0, 1.5))             # lèvre sous le mât
    return p


def cadre_ecran():
    """Repère local : plan XY = face intérieure du flanc, z vers l'intérieur du robot."""
    p = cq.Workplane("XY").rect(141, 89).extrude(7)
    p = p.cut(cq.Workplane("XY").rect(ECR_W + 1, ECR_H + 1).extrude(7))
    for sx in (-1, 1):
        for sy in (-1, 1):
            tab = cq.Workplane("XY").workplane(offset=5).center(sx * (ECR_W / 2 - 3.5), sy * (ECR_H / 2 - 3.5)).rect(9, 9).extrude(2)
            p = p.union(tab)
    p = p.faces("<Z").workplane().pushPoints([(dx, dy) for dx in (-66, 66) for dy in (-30, 30)]).hole(3.4)
    return p


def cylY(r, y0, y1, x=0.0, z=0.0):
    return cq.Workplane("XY").add(cq.Solid.makeCylinder(r, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0)))


def tubeY(re, ri, y0, y1, x=0.0, z=0.0):
    return cylY(re, y0, y1, x, z).cut(cylY(ri, y0 - 1, y1 + 1, x, z))


def boite(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def polaire(r, a_deg):
    return r * math.cos(math.radians(a_deg)), r * math.sin(math.radians(a_deg))


def puits_bau():
    """Repère local : origine sur l'axe, y = 0 sous le toit (y robot 337,5)."""
    prof = Y_HAUT - Y_BAU_FACE           # 10
    p = tubeY(33, 22, -5, 0)             # bride sous le toit
    p = p.union(tubeY(25, 22, -prof, 0))
    p = p.union(tubeY(25, 11.25, -prof - 3, -prof))      # fond, trou Ø22,5
    p = p.cut(boite(10.5, 13.5, -prof - 3.5, -prof + 0.5, -1.6, 1.6))  # détrompeur 3,2
    for a in (45, 165, 285):
        x, z = polaire(28, a)
        p = p.cut(cylY(2.0, -5.5, 0.5, x, z))             # inserts M3 Ø4
    return p


def mat_base():
    """Repère robot : du dessus du toit (340,5) au bas de la fente (373,1)."""
    p = tubeY(MAT_RE, MAT_RI, Y_TOIT, Y_FENTE_BAS)
    for sx in (-1, 1):
        for sz in (-1, 1):
            x, z = sx * 21.5, sz * 21.5
            p = p.union(cylY(4, Y_TOIT, Y_LIDAR, x, z))
            nerv = boite(0, MAT_RI + 1 - 30.4, Y_TOIT, Y_LIDAR, -1.5, 1.5).translate((30.4, 0, 0))
            nerv = nerv.rotate((0, 0, 0), (0, 1, 0), -math.degrees(math.atan2(sz, sx)))
            p = p.union(nerv)
    for sx in (-1, 1):
        for sz in (-1, 1):
            p = p.cut(cylY(1.35, Y_TOIT - 1, Y_LIDAR + 1, sx * 21.5, sz * 21.5))
    for a in PILIERS:
        pil = boite(MAT_RE - 6.5, MAT_RE, Y_FENTE_BAS - 0.5, Y_CHAPEAU, -2.5, 2.5)
        p = p.union(pil.rotate((0, 0, 0), (0, 1, 0), -a))
        x, z = polaire(MAT_RE - 3.25, a)
        p = p.cut(cylY(1.25, Y_CHAPEAU - 15, Y_CHAPEAU + 1, x, z))
    for a in VIS_MAT:
        x, z = polaire(R_VIS_MAT, a)
        p = p.cut(cylY(2.0, Y_TOIT - 1, Y_TOIT + 6, x, z))
    p = p.cut(tubeY(MAT_RE + 1, MAT_RE - 2, Y_TOIT - 1, Y_TOIT + 1.6))   # feuillure (lèvre de l'anneau LED)
    return p.translate((MAT_X, 0, MAT_Z))


def mat_chapeau():
    p = cylY(MAT_RE, Y_CHAPEAU, Y_BALISE)
    p = p.faces(">Y").edges().chamfer(1.0)
    for a in PILIERS:
        x, z = polaire(MAT_RE - 3.25, a)
        p = p.cut(cylY(1.7, Y_CHAPEAU - 1, Y_BALISE + 1, x, z))
        p = p.cut(cylY(3.2, Y_CHAPEAU + 8, Y_BALISE + 1, x, z))
    return p.translate((MAT_X, 0, MAT_Z))


# ---------------------------------------------------------------- commerce (simplifiés)
def rplidar_c1():
    """Origine : centre du dessous de la base, y vers le haut."""
    base = boite(-27.8, 27.8, 0, LID_BASE, -27.8, 27.8).edges("|Y").fillet(5)
    tete = cylY(25.3, LID_BASE, LID_BASE + LID_TETE).faces(">Y").edges().fillet(3)
    p = base.union(tete)
    for x in (-21.5, 21.5):
        for z in (-21.5, 21.5):
            p = p.cut(cylY(1.25, -1, 4, x, z))
    return p


def ecran_5p():
    """Origine : centre de la face avant (verre), z vers l'arrière de l'écran.
    Dalle + PCB 5 mm, composants et connecteurs dans 100 × 60 × 5 derrière (à relever)."""
    p = cq.Workplane("XY").rect(ECR_W, ECR_H).extrude(5)
    return p.union(cq.Workplane("XY").workplane(offset=5).rect(100, 60).extrude(ECR_T - 5))


def bau_22():
    """Origine : face d'appui, y vers le haut. Tête Ø40, 33 mm au-dessus de la face."""
    p = cylY(15, 0, 13).union(cylY(20, 13, 33).faces(">Y").edges().fillet(4))
    return p.union(cylY(11, -3, 0)).union(cylY(14, -45, -3))


def interrupteur():
    """Origine : face extérieure du dos, z vers l'extérieur (arrière)."""
    col = cq.Workplane("XY").rect(INTER_W + 3, INTER_H + 3).extrude(3)
    bascule = cq.Workplane("XY").workplane(offset=3).rect(INTER_W - 4, INTER_H - 4).extrude(4)
    corps = cq.Workplane("XY").rect(INTER_W, INTER_H).extrude(-(T + 27))
    return col.union(bascule).union(corps)


# ---------------------------------------------------------------- assemblage
def build():
    a = cq.Assembly(name="enveloppe")
    fg, Lg = flanc(+1)
    fd, Ld = flanc(-1)
    d, Ldos = dos()
    t, Lt = toit()
    a.add(fg, name="enveloppe_flanc_gauche", loc=Lg, color=NOIR)
    a.add(fd, name="enveloppe_flanc_droit", loc=Ld, color=NOIR)
    a.add(d, name="enveloppe_dos", loc=Ldos, color=NOIR)
    a.add(t, name="enveloppe_toit", loc=Lt, color=NOIR)
    j = joue_avant()
    a.add(j, name="enveloppe_joue_avant", loc=cq.Location((0, 0, Z_JOUE)), color=NOIR)
    a.add(j, name="enveloppe_joue_avant-2", loc=cq.Location((0, 0, Z_JOUE + T), (0, 1, 0), 180), color=NOIR)
    e = entretoise()
    k = 0
    for cote in (1, -1):
        for z in (PROF_ZAV, PROF_ZAR):
            for y in Y_ENTRETOISES:
                k += 1
                if cote > 0 and z > 0:
                    L = cq.Location((130.0, y, z))
                elif cote > 0:
                    L = cq.Location((130.0, y, z), (1, 0, 0), 180)
                elif z > 0:
                    L = cq.Location((-130.0, y, z), (0, 0, 1), 180)
                else:
                    L = cq.Location((-130.0, y, z), (0, 1, 0), 180)
                a.add(e, name=f"entretoise_flanc-{k}", loc=L, color=BLANC)
    for avant in (False, True):
        for cote in (1, -1):
            nom = f"coin_{'avant' if avant else 'arriere'}_{'gauche' if cote > 0 else 'droit'}"
            o = (cote * COIN_DX, Y_PLAQUE, PLAQUE_ZAV - R_COIN if avant else -COIN_DZ)
            a.add(coin(cote, avant).translate(tuple(-v for v in o)), name=nom, loc=cq.Location(o), color=BLANC)
    # créneaux : flancs (x 156-165, z -99,3 -> 100,7), demi-dos (z -109,3 -> -99,3), 4 merlons d'angle
    LF = FL_Z1 - FL_Z0
    cf = creneaux(LF, CREN_EP_F, list(VIS_CREN_F[1]))
    # gauche : x local -> +Z, z local -> -X ; droit : x local -> -Z, z local -> +X
    a.add(cf, name="creneaux_flanc", loc=loc(((0, 0, 1), (0, 1, 0), (-1, 0, 0)), (PLAQUE_X, Y_TOIT, FL_Z0)), color=BLANC)
    a.add(cf, name="creneaux_flanc-2", loc=loc(((0, 0, -1), (0, 1, 0), (1, 0, 0)), (-PLAQUE_X, Y_TOIT, FL_Z1)), color=BLANC)
    LD = COIN_DX
    cd = creneaux(LD, CREN_EP_D, list(VIS_CREN_D[1]))
    # dos droit (x -155 -> 0) : x local -> +X, z local -> +Z, origine (-155, 340,5, -109,3)
    a.add(cd, name="creneaux_dos", loc=loc(((1, 0, 0), (0, 1, 0), (0, 0, 1)), (-COIN_DX, Y_TOIT, PLAQUE_ZAR)), color=BLANC)
    a.add(cd, name="creneaux_dos-2", loc=loc(((1, 0, 0), (0, 1, 0), (0, 0, 1)), (0.0, Y_TOIT, PLAQUE_ZAR)), color=BLANC)
    ca = creneau_angle()
    for k, (sx, avant) in enumerate(((1, False), (-1, False), (1, True), (-1, True))):
        zc = PLAQUE_ZAV - R_COIN if avant else -COIN_DZ
        cols = {(1, False): ((1, 0, 0), (0, 1, 0), (0, 0, 1)), (-1, False): ((0, 0, -1), (0, 1, 0), (1, 0, 0)),
                (1, True): ((0, 0, 1), (0, 1, 0), (-1, 0, 0)), (-1, True): ((-1, 0, 0), (0, 1, 0), (0, 0, -1))}[(sx, avant)]
        a.add(ca, name=f"creneau_angle-{k + 1}", loc=loc(cols, (sx * COIN_DX, Y_TOIT, zc)), color=BLANC)
    a.add(anneau_led(), name="anneau_led", loc=cq.Location((MAT_X, Y_TOIT, MAT_Z)), color=cq.Color(0.85, 0.9, 1.0, 0.6))
    # cadre écran : plan local XY = face int. du flanc gauche (x = 162), z local -> -X
    Lc = loc(((0, 0, -1), (0, 1, 0), (-1, 0, 0)), (X_FLANC, ECR_Y, ECR_Z))
    a.add(cadre_ecran(), name="cadre_ecran", loc=Lc, color=BLANC)
    a.add(ecran_5p(), name="ecran_5p_hdmi", loc=Lc, color=GRIS)
    pb = puits_bau()
    a.add(pb, name="puits_bau", loc=cq.Location((BAU_X, Y_HAUT, BAU_Z)), color=BLANC)
    a.add(bau_22(), name="bau_22mm", loc=cq.Location((BAU_X, Y_BAU_FACE, BAU_Z)), color=ROUGE)
    Om = cq.Location((MAT_X, Y_TOIT, MAT_Z))      # origine des pièces du mât : axe, dessus du toit
    a.add(mat_base().translate((-MAT_X, -Y_TOIT, -MAT_Z)), name="mat_base", loc=Om, color=BLANC)
    a.add(mat_chapeau().translate((-MAT_X, -Y_TOIT, -MAT_Z)), name="mat_chapeau", loc=Om, color=BLANC)
    a.add(rplidar_c1(), name="slamtec_rplidar_c1", loc=cq.Location((MAT_X, Y_LIDAR, MAT_Z)), color=GRIS)
    Li = loc(((1, 0, 0), (0, 0, -1), (0, 1, 0)), (INTER_X, Y_TOIT, INTER_Z))
    a.add(interrupteur(), name="interrupteur_kcd4", loc=Li, color=GRIS)
    return a, dict(flanc_gauche=fg, flanc_droit=fd, dos=d, toit=t, joue_avant=j)


if __name__ == "__main__":
    import sys
    a, flats = build()
    print("ok", [c.name for c in a.children])
