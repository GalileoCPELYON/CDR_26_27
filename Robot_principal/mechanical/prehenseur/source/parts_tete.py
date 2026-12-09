"""Pièces fabriquées et représentations de la tête de redressement (voir JOURNAL.md, geo.py).

Usage (SolidWorks 2026 ouvert ou lancé par le script) : py -I parts_tete.py [nom ...]
Sans argument : toutes les pièces. Chaque pièce est refaite de zéro et enregistrée dans prehenseur/.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fab import Fab, app
from geo import *  # noqa: F401,F403

L = L_REF
ALU = {"Matériau": "Aluminium EN AW-5754 4 mm", "Procédé": "découpe laser ou jet d'eau, perçages à la main"}
PETG = {"Matériau": "PETG noir", "Procédé": "impression 3D, 100 % ou 6 périmètres"}
EVA = {"Matériau": "mousse EVA adhésive", "Procédé": "découpe au cutter"}


def cloison(sw):
    p = Fab(sw, "tete_cloison", "alu", ALU)
    pts = [(-CL_X, CL_Y0), (CL_X, CL_Y0), (CL_X, CL_EAR_Y0), (CL_EAR_X, CL_EAR_Y0), (CL_EAR_X, CL_EAR_Y1),
           (-CL_EAR_X, CL_EAR_Y1), (-CL_EAR_X, CL_EAR_Y0), (-CL_X, CL_EAR_Y0)]
    holes = [(0, R12_Y0 + 12.5 + 25 * k, 3.4) for k in range(12)]                      # rail MGN12 (M3, pas 25)
    holes += [(BELT_X, MOTOR_Y, 23.0)] + [(BELT_X + dx, MOTOR_Y + dy, 3.4) for dx in (-15.5, 15.5) for dy in (-15.5, 15.5)]
    holes += [(BELT_X, IDLER_Y, 3.4)]                                                  # axe de la poulie folle
    holes += [(sx * 119, 310, 10.0) for sx in (1, -1)] + [(sx * 119, 324, 4.5) for sx in (1, -1)]   # cales des montants
    holes += [(sx * 8, 22, 3.4) for sx in (1, -1)]                                     # pied
    p.poly("Cloison", 2, CL_Z0, CL_Z1, pts, holes=holes)
    return p


def pied(sw):
    p = Fab(sw, "tete_pied", "petg", PETG)
    p.box("Semelle", -16, 16, CL_Y0, CL_Y0 + 6, CL_Z0 - 20, CL_Z0, axis=1, holes=[(sx * 8, CL_Z0 - 12, 4.5) for sx in (1, -1)])
    p.box("Ame", -16, 16, CL_Y0 + 6, 40, CL_Z0 - 8, CL_Z0, axis=2, holes=[(sx * 8, 22, 3.4) for sx in (1, -1)], dv=None)
    p.box("Gousset", -2, 2, CL_Y0 + 6, 30, CL_Z0 - 20, CL_Z0 - 8, axis=0, dv=None)
    return p


def cale(sw):
    p = Fab(sw, "tete_cale_montant", "petg", PETG)
    p.box("Cale", 110, 128, 304, 330, CL_Z1, UPRIGHT_Z0, axis=2, holes=[(119, 310, 5.5), (119, 324, 5.6)])
    return p


def platine(sw):
    p = Fab(sw, "tete_platine", "alu", ALU)
    cy = L + CAR12_DY
    holes = [(sx * 10, cy + sy * 10, 3.4) for sx in (1, -1) for sy in (1, -1)]                 # chariot MGN12H (M3 fraisées)
    holes += [(sx * 10.2, L - xs, 2.2) for sx in (1, -1) for xs in (8.3, 32.8)]               # dos du STS3215 (M2)
    holes += [(-36, L + PL_DY0 + 6, 3.4)]                                                     # bride de courroie
    holes += [(0, L, 8.0)]                                                                    # dégagement du bossage arrière du STS3215 (Ø6,3 × 2,3)
    p.box("Platine", PL_X0, PL_X1, L + PL_DY0, L + PL_DY1, PL_Z0, PL_Z1, axis=2, r=3, holes=holes)
    return p


def bride(sw):
    p = Fab(sw, "tete_bride_courroie", "petg", PETG)
    y0, y1 = L + PL_DY0, L + PL_DY0 + 14
    p.box("Bride", -42, -30, y0, y1, BELT_Z0 - 0.5, PL_Z0, axis=1)
    p.box("Fente courroie", BELT_X - BELT_R1 - 0.1, BELT_X - BELT_R0 + 0.1, y0, y1, BELT_Z0 - 0.2, BELT_Z1 + 0.2, axis=1, cut=True, dv=None)
    return p


def courroie(sw):
    p = Fab(sw, "courroie_tete", "courroie", {"Matériau": "courroie GT2 6 mm ouverte (représentation)", "Référence fournisseur": "GT2 6 mm, 2 m"})
    t, cx = BELT_R1 - BELT_R0, BELT_X
    p.box("Brin exterieur", cx - BELT_R1, cx - BELT_R0, IDLER_Y, MOTOR_Y, BELT_Z0, BELT_Z1, axis=2)
    p.cyl("Boucle haute", 2, (cx, MOTOR_Y, (BELT_Z0 + BELT_Z1) / 2), 2 * BELT_R1, BELT_Z1 - BELT_Z0, dv=None, bore=2 * BELT_R0)
    p.box("Brin interieur", cx + BELT_R0, cx + BELT_R1, IDLER_Y, MOTOR_Y, BELT_Z0, BELT_Z1, axis=2, dv=None)
    p.cyl("Boucle basse", 2, (cx, IDLER_Y, (BELT_Z0 + BELT_Z1) / 2), 2 * BELT_R1, BELT_Z1 - BELT_Z0, dv=None, bore=2 * BELT_R0)
    return p


def flasque(sw):
    p = Fab(sw, "tete_flasque", "alu", ALU)
    holes = [(0, L, 7.0)] + [(dx, L + dy, 2.6) for dx, dy in ((7, 0), (-7, 0), (0, 7), (0, -7))]   # palonnier STS3215
    holes += [(sx * 19, L + 5, 2.2) for sx in (1, -1)]                                              # oreilles du pont
    holes += [(49, L - 6, 2.2), (-49, L + 6, 2.2)]                                              # berceaux (le second tourné de 180°)                                              # berceaux des micro-servos
    holes += [(sx * 6, L - 18.35, 2.2) for sx in (1, -1)] + [(35 + sx * 6, L + 1.3, 2.2) for sx in (1, -1)]  # ToF
    p.box("Flasque", -FL_X, FL_X, L + FL_DY0, L + FL_DY1, FL_Z0, FL_Z1, axis=2, r=4, holes=holes)
    return p


def patin(sw):
    p = Fab(sw, "tete_patin", "eva", EVA)
    p.box("Patin", -15, 15, L - 12, L + 6, FL_Z1, PAD_Z1, axis=2)
    return p


def oreille(sw):
    p = Fab(sw, "tete_oreille_pont", "petg", PETG)
    p.box("Oreille", 17, 21, L + 1, L + 12, FL_Z1, HINGE_Z + 3, axis=0, holes=[(L + HINGE_DY, HINGE_Z, 3.2)])
    p.holes("Vis", 2, [(19, L + 5)], 2.2)
    return p


def berceau(sw):
    p = Fab(sw, "tete_berceau_microservo", "petg", PETG)
    p.box("Assise", MS_X0, MS_X1, L + MS_DY0 - 3, L + MS_DY0, MS_Z0, MS_Z1 + 2, axis=1)
    p.box("Patte", MS_X0, FL_X, L + MS_DY0, L + MS_DY1, MS_Z1, MS_Z1 + 2, axis=2, dv=None, holes=[(49, L - 6, 2.2)])
    return p


def pont(sw):
    p = Fab(sw, "tete_pont", "inox", {"Matériau": "Inox 304 2 mm", "Procédé": "découpe laser, pliage des pattes"})
    p.box("Pont", -BR_X, BR_X, L + BR_DY0, L + BR_DY1, HINGE_Z + 1, FAR + 0.5, axis=1,
          holes=[(-9, HINGE_Z + 24, 9, HINGE_Z + 54, 2), (-9, HINGE_Z + 64, 9, HINGE_Z + 94, 2)])
    p.cyl("Charniere", 0, (0, L + HINGE_DY, HINGE_Z), 5.0, 2 * BR_X, dv=None, bore=3.2)
    for sx in (1, -1):
        x0, x1 = sorted((sx * (FG_X + 0.5), sx * (FG_X + 2.5)))
        p.box("Patte doigt " + ("gauche" if sx > 0 else "droite"), x0, x1, L + BR_DY0 - 2, L + 12, FAR, FG_Z + 3, axis=0, dv=None,
              holes=[(L + 9.5, FG_Z, 3.2)])
    p.holes("Alesage charniere", 0, [(L + HINGE_DY, HINGE_Z)], 3.2)
    return p


def doigt(sw):
    p = Fab(sw, "tete_doigt", "alu", {"Matériau": "Aluminium 3 mm", "Procédé": "découpe, perçage"})
    p.box("Doigt", -FG_X, FG_X, L - 16, L + 8, FG_Z - 1.5, FG_Z + 1.5, axis=2)
    p.cyl("Charniere doigt", 0, (0, L + 9.5, FG_Z), 5.0, 2 * FG_X, dv=None, bore=3.2)
    p.holes("Alesage charniere", 0, [(L + 9.5, FG_Z)], 3.2)
    return p


def patin_doigt(sw):
    p = Fab(sw, "tete_patin_doigt", "eva", EVA)
    p.box("Patin doigt", -FG_X, FG_X, L - 14, L + 5, FAR, FG_Z - 1.5, axis=2)
    return p


PARTS = [cloison, pied, cale, platine, bride, courroie, flasque, patin, oreille, berceau, pont, doigt, patin_doigt]

if __name__ == "__main__":
    want = set(sys.argv[1:])
    sw = app()
    for f in PARTS:
        if want and f.__name__ not in want:
            continue
        try:
            p = f(sw)
            print("OK", p.name, p.finish())
        except Exception as e:
            print("ECHEC", f.__name__, e)
