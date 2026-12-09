"""Pièces fabriquées de la tenaille, une version par côté (gauche X > 0, droite par symétrie X → −X).

Usage : py -I parts_tenaille.py [nom ...] [gauche|droite]
Repère ROBOT, chariot à xc = 0, bras ouvert (biellettes suivant Z). Voir geo.py et JOURNAL.md.
La biellette (pièce symétrique en X) est commune aux quatre places : une seule pièce, `tenaille_biellette`.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fab import Fab, app  # noqa: E402
from geo import *  # noqa: E402,F401,F403

PETG = {"Matériau": "PETG noir", "Procédé": "impression 3D, 100 % ou 6 périmètres"}
ALU = {"Matériau": "Aluminium EN AW-5754 4 mm", "Procédé": "découpe laser ou jet d'eau"}
EVA = {"Matériau": "mousse EVA adhésive 9 mm (3 × 3 mm)", "Procédé": "découpe au cutter"}
SIDES = {"gauche": 1, "droite": -1}


class Side:
    def __init__(self, sx):
        self.s = sx

    def x(self, a, b):
        return tuple(sorted((self.s * a, self.s * b)))

    def box(self, p, name, x0, x1, y0, y1, z0, z1, axis=2, holes=(), **kw):
        a, b = self.x(x0, x1)
        if axis == 1:      # plan (X, Z)
            holes = [(self.s * h[0], h[1], h[2]) for h in holes]
        elif axis == 2:    # plan (X, Y)
            holes = [(self.s * h[0], h[1], h[2]) if len(h) == 3 else
                     (min(self.s * h[0], self.s * h[2]), h[1], max(self.s * h[0], self.s * h[2]), h[3], h[4]) for h in holes]
        return p.box(name, a, b, y0, y1, z0, z1, axis=axis, holes=holes, **kw)

    def holes(self, p, name, axis, pts, dia):
        if axis in (1, 2):
            pts = [(self.s * u, v) for u, v in pts]
        return p.holes(name, axis, pts, dia)


def base(sw, side, S):
    p = Fab(sw, "tenaille_base_" + side, "petg", PETG)
    S.box(p, "Plaque chariot", C7_X1, C7_X1 + 3, KN_Y0, C7_Y1, C7_Z0, C7_Z1, axis=0, holes=[(y, z, 2.4) for y, z in C7_HOLES])
    S.box(p, "Chape fixe", C7_X1, BASE_X1, KN_Y0, KN_Y1, LINK_A_Z - 7, LINK_A_Z + 7, axis=1, dv=None)
    S.box(p, "Montant", 170.0, BASE_X1, BAR_Y0, KN_Y1, POST_Z0, POST_Z1, axis=1, dv=None)
    S.box(p, "Barre", 170.0, BASE_X1, BAR_Y0, BAR_Y1, POST_Z0, -8.4, axis=1, dv=None)
    # le servo monte par-dessous ; ses oreilles se plaquent sous les semelles et s'y vissent par-dessous (M2 autotaraudeuses)
    for nm, z0, z1, z2, z3 in (("arriere", POST_Z0, -44.0, -44.0, -39.5), ("avant", -11.2, -8.4, -15.9, -11.2)):
        S.box(p, "Appui " + nm, 170.0, 184.0, SV_TOP - 4.8, BAR_Y0 + 0.5, z0, z1, axis=1, dv=None)
        S.box(p, "Semelle " + nm, 170.0, 182.0, SV_TOP - 4.8, SV_TOP - 1.3, z2, z3, axis=1, dv=None)
    bx0, bx1, by0, by1, bz0, bz1 = BRIDE
    S.box(p, "Colonne bride", C7_X1, C7_X1 + 3, KN_Y1 - 1, by0 + 0.5, bz0, bz1, axis=1, dv=None)
    S.box(p, "Bride", bx0, bx1, by0, by1, bz0, bz1, axis=1, dv=None)
    p.poly("Came du fin de course", 0, *S.x(*CAM_X), CAM_PTS, dv=None)   # recouvre le montant sur 0,5 mm
    S.box(p, "Fente courroie", bx0 - 0.5, BELT_X1 + 0.1, PULLEY_Y - BELT_R1 - 0.2, PULLEY_Y - BELT_R0 + 0.2, bz0, bz1, axis=1,
          cut=True, dv=None)
    S.holes(p, "Pivots A", 1, [(LINK_X[0], LINK_A_Z), (LINK_X[1], LINK_A_Z)], 2.9)      # axes chassés
    S.box(p, "Passage du palonnier", LINK_X[0] - 6.5, LINK_X[0] + 4.5, BAR_Y0, BAR_Y1, LINK_A_Z - 4, -7.9, axis=1, cut=True, dv=None)
    S.holes(p, "Vis des oreilles", 1, [(LINK_X[0], LINK_A_Z - 19.6), (LINK_X[0], LINK_A_Z + 8.2)], 1.8)
    return p


def capot(sw, side, S):
    p = Fab(sw, "tenaille_capot_" + side, "petg", PETG)
    S.box(p, "Capot", CAP_X[0], CAP_X[2], CAP_Y[0], CAP_Y[3], CAP_Z[0], CAP_Z[2], axis=0, r=2.0,
          holes=[(y, z, 2.4) for y, z in LS_HOLES])
    S.box(p, "Logement", CAP_X[0], CAP_X[1], CAP_Y[1], CAP_Y[2], CAP_Z[1], CAP_Z[2] + 1.0, axis=0, cut=True, dv=None)
    S.box(p, "Degagement du galet", CAP_X[0], CAP_X[1], CAP_Y[2] - 0.1, CAP_Y[3] + 1.0, CAP_ROLLER_Z, CAP_Z[2] + 1.0,
          axis=0, cut=True, dv=None)
    return p


def biellette(sw, motrice=False):
    p = Fab(sw, "tenaille_biellette" + ("_motrice" if motrice else ""), "petg", PETG)
    x = LINK_X[0]
    p.box("Biellette", x - LINK_W / 2, x + LINK_W / 2, LINK_Y0, LINK_Y1, LINK_A_Z - 3, LINK_B_Z + 3, axis=1, r=2.9,
          holes=[(x, LINK_A_Z, 3.1), (x, LINK_B_Z, 3.1)])
    if motrice:   # palonnier du servo vissé dessous (2 M2 × 35 par le haut, avant la pose dans la base)
        p.holes("Vis du palonnier", 1, [(x, LINK_A_Z + r) for r in HORN_HOLES], 2.2)
    p.axis2("Axe A", (0, x), (2, LINK_A_Z))
    p.axis2("Axe B", (0, x), (2, LINK_B_Z))
    return p


def biellette_motrice(sw):
    return biellette(sw, True)


def chape(sw, side, S):
    p = Fab(sw, "tenaille_chape_" + side, "petg", PETG)
    S.box(p, "Bloc", JAW_X1, BASE_X1, CH_Y0, CH_Y1, 2.0, JAW_Z0 + 6, axis=1)
    S.box(p, "Poche des biellettes", JAW_X1, BASE_X1, LINK_Y0 - 0.5, LINK_Y1 + 0.5, 2.0, LINK_B_Z + 4, axis=1, cut=True)
    for nm, y0, y1 in (("basse", CH_Y0, LINK_Y0 - 0.5), ("haute", LINK_Y1 + 0.5, CH_Y1)):
        S.box(p, "Chape B1 " + nm, LINK_X[0] - 3.5, JAW_X1 + 0.5, y0, y1, LINK_B_Z - 3.5, LINK_B_Z + 4, axis=1, dv=None)
    S.holes(p, "Pivots B", 1, [(LINK_X[0], LINK_B_Z), (LINK_X[1], LINK_B_Z)], 2.9)      # axes chassés
    p.holes("Vis de la machoire", 0, [(70.0, JAW_Z0 + 3), (88.0, JAW_Z0 + 3)], 3.4)
    return p


def machoire(sw, side, S):
    p = Fab(sw, "tenaille_machoire_" + side, "alu", ALU)
    holes = [(98.0, 30.0, 130.0, 95.0, 5.0), (212.0, 30.0, 236.0, 95.0, 5.0), (70.0, JAW_Z0 + 3, 3.4), (88.0, JAW_Z0 + 3, 3.4)]
    S.box(p, "Machoire", JAW_X0, JAW_X1, JAW_Y0, JAW_Y1, JAW_Z0, JAW_Z1, axis=0, r=3.0, holes=holes)
    return p


def patin(sw, side, S):
    p = Fab(sw, "tenaille_patin_" + side, "eva", EVA)
    y0, y1 = PADS[0]
    pts = [(JAW_X0, PAD_Z0), (PAD_X0 + 5, PAD_Z0), (PAD_X0, PAD_Z0 + 10), (PAD_X0, PAD_Z1 - 10), (PAD_X0 + 5, PAD_Z1), (JAW_X0, PAD_Z1)]
    pts = [(S.s * u, v) for u, v in pts]
    p.poly("Patin", 1, y0, y1, pts)
    return p


def courroie(sw):
    p = Fab(sw, "courroie_tenaille", "courroie", {"Matériau": "courroie GT2 6 mm ouverte (représentation)"})
    yc = PULLEY_Y
    p.box("Brin haut", BELT_X0, BELT_X1, yc + BELT_R0, yc + BELT_R1, PULLEY_Z_REAR, PULLEY_Z_FRONT, axis=1)
    for nm, z in (("arriere", PULLEY_Z_REAR), ("avant", PULLEY_Z_FRONT)):
        p.cyl("Boucle " + nm, 0, (PULLEY_X, yc, z), 2 * BELT_R1, BELT_X1 - BELT_X0, dv=None, bore=2 * BELT_R0)
    p.box("Brin bas", BELT_X0, BELT_X1, yc - BELT_R1, yc - BELT_R0, PULLEY_Z_REAR, PULLEY_Z_FRONT, axis=1, dv=None)
    return p


PER_SIDE = [base, chape, machoire, patin, capot]
SINGLE = [biellette, biellette_motrice, courroie]

if __name__ == "__main__":
    args = sys.argv[1:]
    sides = [a for a in args if a in SIDES] or list(SIDES)
    want = set(a for a in args if a not in SIDES)
    sw = app()
    jobs = [(f, None) for f in SINGLE] + [(f, s) for f in PER_SIDE for s in sides]
    for f, side in jobs:
        if want and f.__name__ not in want:
            continue
        try:
            p = f(sw) if side is None else f(sw, side, Side(SIDES[side]))
            print("OK", p.name, p.finish())
        except Exception as e:
            print("ECHEC", f.__name__, side, e)
