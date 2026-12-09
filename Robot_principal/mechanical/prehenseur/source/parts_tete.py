"""Pièces fabriquées et représentations de la tête de redressement (voir JOURNAL.md, geo.py).

Usage (SolidWorks 2026 ouvert ou lancé par le script) : py -I parts_tete.py [nom ...]
Sans argument : toutes les pièces. Chaque pièce est refaite de zéro et enregistrée dans prehenseur/.
"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fab import Fab, app
from geo import *  # noqa: F401,F403

L = L_REF
ALU = {"Matériau": "Aluminium EN AW-5754 4 mm", "Procédé": "découpe laser ou jet d'eau, perçages à la main"}
PETG = {"Matériau": "PETG noir", "Procédé": "impression 3D, 100 % ou 6 périmètres"}
BRIDE_X = (-39.5, -32.5)                                   # vis de la bride, de part et d'autre de la fente
BERCEAU_VIS = (45.0, 52.0)
LEVER_VIS = [(5.0, 134.0), (12.0, 134.0)]                  # (x, z) vis M2 pont -> levier
SUPPORT_VIS = [(13.0, 204.0), (13.0, 226.0)]               # (x, z) vis M2 pont -> support du servo du doigt
EVA = {"Matériau": "mousse EVA adhésive", "Procédé": "découpe au cutter"}


def cloison(sw):
    p = Fab(sw, "tete_cloison", "alu", ALU)
    pts = [(-CL_X, CL_Y0), (CL_X, CL_Y0), (CL_X, CL_EAR_Y0), (CL_EAR_X, CL_EAR_Y0), (CL_EAR_X, CL_EAR_Y1),
           (-CL_EAR_X, CL_EAR_Y1), (-CL_EAR_X, CL_EAR_Y0), (-CL_X, CL_EAR_Y0)]
    holes = [(0, R12_Y0 + 12.5 + 25 * k, 3.4) for k in range(12)]                      # rail MGN12 (M3, pas 25)
    holes += [(BELT_X, MOTOR_Y, 23.0)] + [(BELT_X + dx, MOTOR_Y + dy, 3.4) for dx in (-15.5, 15.5) for dy in (-15.5, 15.5)]
    holes += [(BELT_X, IDLER_Y, 3.4)]                                                  # axe de la poulie folle
    holes += [(sx * 120, 310, 10.0) for sx in (1, -1)] + [(sx * 120, 324, 4.5) for sx in (1, -1)]   # cales des montants (axe des 2020)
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
    p.box("Cale", 110, 128, 304, 330, CL_Z1, UPRIGHT_Z0, axis=2, holes=[(120, 310, 5.5), (120, 324, 5.6)])   # M5 dans la rainure du montant ; insert M4 de la cloison
    return p


def platine(sw):
    p = Fab(sw, "tete_platine", "alu", ALU)
    cy = L + CAR12_DY
    holes = [(sx * 10, cy + sy * 10, 3.4) for sx in (1, -1) for sy in (1, -1)]                 # chariot MGN12H (M3 fraisées)
    holes += [(sx * 10.2, L - xs, 2.2) for sx in (1, -1) for xs in (8.3, 32.8)]               # dos du STS3215 (M2)
    holes += [(x, L + PL_DY0 + 7, 2.2) for x in BRIDE_X]                                       # bride de courroie (2 × M2)
    holes += [(0, L, 8.0)]                                                                    # dégagement du bossage arrière du STS3215 (Ø6,3 × 2,3)
    p.box("Platine", PL_X0, PL_X1, L + PL_DY0, L + PL_DY1, PL_Z0, PL_Z1, axis=2, r=3, holes=holes)
    return p


def bride(sw):
    p = Fab(sw, "tete_bride_courroie", "petg", PETG)
    y0, y1 = L + PL_DY0, L + PL_DY0 + 14
    p.box("Bride", -42, -30, y0, y1, BELT_Z0 - 0.5, PL_Z0, axis=1)
    p.box("Fente courroie", BELT_X - BELT_R1 - 0.1, BELT_X - BELT_R0 + 0.1, y0, y1, BELT_Z0 - 0.2, BELT_Z1 + 0.2, axis=1, cut=True, dv=None)
    p.holes("Vis", 2, [(x, L + PL_DY0 + 7) for x in BRIDE_X], 1.8)        # M2 autotaraudeuses depuis la platine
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
    holes += [(x, L - 6, 2.2) for x in BERCEAU_VIS]                                                  # berceau du micro-servo du pont
    holes += [(sx * 6, L - 18.35, 2.2) for sx in (1, -1)] + [(35 + sx * 6, L + 1.3, 2.2) for sx in (1, -1)]  # ToF
    p.box("Flasque", -FL_X, FL_X, L + FL_DY0, L + FL_DY1, FL_Z0, FL_Z1, axis=2, r=4, holes=holes)
    return p


def patin(sw):
    p = Fab(sw, "tete_patin", "eva", EVA)
    p.box("Patin", -15, 15, L - 12, L + 6, FL_Z1, GRIP, axis=2)
    return p


def oreille(sw):
    p = Fab(sw, "tete_oreille_pont", "petg", PETG)
    p.box("Oreille", 17, 21, L + 1, L + 12, FL_Z1, HINGE_Z + 3, axis=0, holes=[(L + HINGE_DY, HINGE_Z, 2.9)])   # axe du pont chassé
    p.holes("Vis", 2, [(19, L + 5)], 2.2)
    return p


def berceau(sw):
    """Cadre qui tient le micro-servo du pont par ses oreilles (vis M2 par l'intérieur, servo vissé
    au cadre sur l'établi), patte vissée derrière le flasque (2 × M2 autotaraudeuses depuis l'avant)."""
    p = Fab(sw, "tete_berceau_microservo", "petg", PETG)
    yc = L + MS_AX_DY
    p.box("Cadre", 58.2, 61.2, L + MS_DY0 - 3, L + MS_DY1 + 3, MS_Z1 - 32.1 - 0.8, MS_Z1 + 2, axis=0,
          holes=[(L + MS_DY0 - 0.3, MS_Z1 - 27.65 - 0.2, L + MS_DY1 + 0.3, MS_Z1 - 4.45 + 0.2, 0.5)])
    p.box("Patte", MS_X0, 61.2, L + MS_DY0, L + MS_DY1, MS_Z1, MS_Z1 + 2, axis=2, dv=None)
    p.box("Renfort", MS_X0, 56.4, L + MS_DY0, L + MS_DY1, MS_Z1 - 2, MS_Z1, axis=2, dv=None)
    p.holes("Vis du flasque", 2, [(x, L - 6) for x in BERCEAU_VIS], 1.8)
    p.holes("Vis des oreilles", 0, [(yc, MS_Z1 - 29.95), (yc, MS_Z1 - 2.15)], 1.8)
    return p


def pont(sw):
    p = Fab(sw, "tete_pont", "inox", {"Matériau": "Inox 304 2 mm", "Procédé": "découpe laser, pliage de la patte, fraisures M2 par-dessous"})
    p.box("Pont", -BR_X, BR_X, L + BR_DY0, L + BR_DY1, HINGE_Z + 1, FAR + 0.5, axis=1,
          holes=[(-9, HINGE_Z + 24, 9, HINGE_Z + 54, 2), (-9, HINGE_Z + 64, 9, HINGE_Z + 94, 2)])
    p.cyl("Charniere", 0, (0, L + HINGE_DY, HINGE_Z), 5.0, 2 * BR_X, dv=None, bore=3.2)
    p.box("Patte doigt", -FG_X - 3.5, -FG_X - 1.5, L + 6, L + 13, FAR, FG_Z + 3.5, axis=0, dv=None, holes=[(L + 9.5, FG_Z, 3.2)])
    p.holes("Alesage charniere", 0, [(L + HINGE_DY, HINGE_Z)], 3.2)
    p.holes("Vis du levier et du support", 1, LEVER_VIS + SUPPORT_VIS, 2.2)
    return p


def doigt(sw):
    """Crochet PETG : moyeu sur l'axe du doigt, palonnier du servo pris dans une empreinte de la face +X
    et vissé par 2 M2 depuis la face −X ; axe Ø3 chassé (Ø2,9), libre dans la patte du pont."""
    p = Fab(sw, "tete_doigt", "petg", PETG)
    x0, x1, yh = -FG_X, FS_X0 - 2.0, L + 9.5
    p.box("Doigt", x0, x1, L - 16, yh, FAR + 3, FG_Z + 4.5, axis=0)
    p.cyl("Moyeu", 0, ((x0 + x1) / 2, yh, FG_Z), 9.0, x1 - x0, dv=None)
    p.box("Empreinte bras", x1 - 2.25, x1, yh - HORN_L, yh, FG_Z - 2.2, FG_Z + 2.2, axis=0, cut=True, dv=None)
    p.cyl("Empreinte moyeu", 0, (x1 - 1.125, yh, FG_Z), 7.4, 2.25, cut=True, dv=None)
    p.holes("Alesage axe", 0, [(yh, FG_Z)], 2.9)
    p.holes("Vis du palonnier", 0, [(yh - r, FG_Z) for r in HORN_HOLES], 2.2)
    return p


def patin_doigt(sw):
    p = Fab(sw, "tete_patin_doigt", "eva", EVA)
    p.box("Patin doigt", -FG_X, FG_X, L - 14, L + 5, FAR, FAR + 3, axis=2)
    return p


def levier_pont(sw):
    """Levier du pont : bras vissé sur le pont (2 M2 fraisées par-dessous), jambe qui porte le maneton
    de la bielle à côté de la charnière (parallélogramme avec le palonnier du micro-servo)."""
    p = Fab(sw, "tete_levier_pont", "petg", PETG)
    p.box("Bras", 2, LEVER_X[1], L + BR_DY1, L + BR_DY1 + 4, 128, 140, axis=1, holes=[(x, z, 1.8) for x, z in LEVER_VIS])
    p.box("Ame", LEVER_X[0], LEVER_X[1], L + BR_DY1, L + BR_DY1 + 4, 116, 140, axis=0, dv=None)
    p.box("Jambe", LEVER_X[0], LEVER_X[1], L - 6, L + BR_DY1, 116, 123.5, axis=0, dv=None)
    p.holes("Maneton", 0, [(L + LEVER_PIN[0], LEVER_PIN[1])], 2.2)
    return p


def stadium(a, b, r, n=8):
    """Contour d'une biellette à bouts ronds entre les centres a et b (u, v), n segments par bout."""
    t = math.atan2(b[1] - a[1], b[0] - a[0])
    pts = []
    for c, t0 in ((b, t - math.pi / 2), (a, t + math.pi / 2)):
        for k in range(n + 1):
            ang = t0 + math.pi * k / n
            pts.append((c[0] + r * math.cos(ang), c[1] + r * math.sin(ang)))
    return pts


def bielle_pont(sw):
    p = Fab(sw, "tete_bielle_pont", "petg", PETG)
    a = (L + CRANK_PIN[0], CRANK_PIN[1])
    b = (L + LEVER_PIN[0], LEVER_PIN[1])
    p.poly("Bielle", 0, BIELLE_X[0], BIELLE_X[1], stadium(a, b, 3.0), holes=[(a[0], a[1], 2.2), (b[0], b[1], 2.2)])
    p.axis2("Axe A", (1, a[0]), (2, a[1]))
    p.axis2("Axe B", (1, b[0]), (2, b[1]))
    return p


def support_servo_doigt(sw):
    """Support du servo du doigt, vissé sur le pont (2 M2 fraisées par-dessous) ; les oreilles du servo
    s'y vissent par 2 M2 autotaraudeuses depuis −X (servo monté avant le doigt)."""
    p = Fab(sw, "tete_support_servo_doigt", "petg", PETG)
    ya, yb = L + 9.5 - 6.05, L + 9.5 + 6.05
    p.box("Bras", 2, FS_X0 + 9.4, L + BR_DY1, L + BR_DY1 + 5, 196, 234, axis=1, holes=[(x, z, 1.8) for x, z in SUPPORT_VIS])
    pts = [(yb, 230), (yb, FG_Z - 5.9), (ya, FG_Z - 5.9), (ya, FG_Z + 17.3), (yb, FG_Z + 17.3), (yb, FG_Z + 21.75),
           (L + 0.5, FG_Z + 21.75), (L + 0.5, 234.2), (L + BR_DY1, 234.2), (L + BR_DY1, 230)]
    p.poly("Flasque", 0, FS_X0 + 6.4, FS_X0 + 9.4, pts, dv=None, holes=[(L + 9.5, FG_Z - 8.2, 1.8), (L + 9.5, FG_Z + 19.6, 1.8)])
    return p


PARTS = [cloison, pied, cale, platine, bride, courroie, flasque, patin, oreille, berceau, pont, doigt, patin_doigt,
         levier_pont, bielle_pont, support_servo_doigt]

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
