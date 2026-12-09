"""Pièces du commerce neuves du préhenseur (représentations simplifiées, cotes des fiches techniques).

Usage : py -I parts_commerce.py [nom ...]  — enregistrées dans prehenseur/commerce/.
Les pièces de la tenaille sont dessinées à leur place côté gauche (repère ROBOT, chariot à xc = 0) ;
les autres places s'en déduisent par une transformation (voir assemble.py). Les axes sont dessinés à
l'origine, suivant Y (tenaille) ou à leur place dans la tête.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fab import Fab, app  # noqa: E402
from geo import *  # noqa: E402,F401,F403

L = L_REF


def mgn7_rail(sw):
    p = Fab(sw, "mgn7_rail", "acier", {"Référence fournisseur": "rail MGN7 165 mm (200 recoupé)", "Matériau": "acier"})
    holes = [(110.0, R7_Z0 + 7.5 + 15 * k, 2.4) for k in range(round((R7_Z1 - R7_Z0) / 15))]
    p.box("Rail", FLANK_X, R7_X1, R7_Y0, R7_Y1, R7_Z0, R7_Z1, axis=0, holes=holes)
    return p


def mgn7h_chariot(sw):
    p = Fab(sw, "mgn7h_chariot", "acier", {"Référence fournisseur": "chariot MGN7H", "Matériau": "acier"})
    p.box("Chariot", C7_X0, C7_X1, C7_Y0, C7_Y1, C7_Z0, C7_Z1, axis=2)
    p.box("Passage du rail", C7_X0, R7_X1 + 0.5, R7_Y0 - 0.2, R7_Y1 + 0.2, C7_Z0, C7_Z1, axis=2, cut=True)
    p.holes("Taraudages M2", 0, C7_HOLES, 1.6)
    return p


def feetech_sts3032(sw):
    """Micro-servo à bus (boîtier 23,2 × 12,1 × 22, cannelure 3,25), axe +Y sur le pivot A de la tenaille gauche."""
    p = Fab(sw, "feetech_sts3032", "servo", {"Référence fournisseur": "Feetech STS3032 (bus TTL, 4,5 kg·cm)"})
    cx, cz = LINK_X[0], LINK_A_Z
    p.box("Boitier", cx - 6.05, cx + 6.05, SV_TOP - 22.0, SV_TOP, cz - 17.3, cz + 5.9, axis=1)
    p.box("Oreilles", cx - 6.05, cx + 6.05, SV_TOP - 6.4, SV_TOP - 4.8, cz - 21.75, cz + 10.35, axis=1, dv=None,
          holes=[(cx, cz - 19.6, 2.2), (cx, cz + 8.2, 2.2)])
    p.cyl("Bossage", 1, (cx, SV_TOP + 0.875, cz), 7.0, 1.75, dv=None)
    p.cyl("Cannelure", 1, (cx, SV_TOP + 2.5, cz), 4.8, 1.5, dv=None)
    return p


def palonnier_sts3032(sw):
    """Palonnier simple livré avec le STS3032, sur la cannelure du servo de la tenaille gauche, bras suivant +Z.

    Trous du bras à 6 et 12 mm (vis M2 autotaraudeuses) ; empreinte cannelée représentée par un Ø4,8."""
    p = Fab(sw, "palonnier_sts3032", "servo", {"Référence fournisseur": "palonnier simple Feetech (livré avec le STS3032)",
                                               "Matériau": "POM"})
    cx, cz = LINK_X[0], LINK_A_Z
    yc, t = (HORN_Y0 + HORN_Y1) / 2, HORN_Y1 - HORN_Y0
    p.cyl("Moyeu", 1, (cx, yc, cz), 7.0, t)
    p.box("Bras", cx - HORN_W / 2, cx + HORN_W / 2, HORN_Y0, HORN_Y1, cz, cz + HORN_L - HORN_W / 2, axis=1, dv=None)
    p.cyl("Bout du bras", 1, (cx, yc, cz + HORN_L - HORN_W / 2), HORN_W, t, dv=None)
    p.holes("Empreinte cannelee", 1, [(cx, cz)], 4.8)
    p.holes("Trous du bras", 1, [(cx, cz + r) for r in HORN_HOLES], 1.6)
    p.axis2("Axe", (0, cx), (2, cz))
    p.axis2("Axe bras 12", (0, cx), (2, cz + HORN_HOLES[1]))
    return p


def n20_moteur_codeur(sw):
    p = Fab(sw, "n20_moteur_codeur", "acier", {"Référence fournisseur": "moto-réducteur N20 6 V à codeur magnétique"})
    zc, yc = PULLEY_Z_REAR, PULLEY_Y
    p.box("Corps", N20_X0, N20_X1, yc - 6.0, yc + 6.0, zc - 5.0, zc + 5.0, axis=0)
    p.cyl("Arbre", 0, (N20_X1 + 5.5, yc, zc), 3.0, 11.0, dv=None)
    return p


def axe(sw, name, dia, length, axis=1, c=(0.0, 0.0, 0.0)):
    p = Fab(sw, name, "inox", {"Référence fournisseur": "axe Ø%g × %g (tige inox rectifiée ou vis épaulée)" % (dia, length)})
    cc = list(c)
    if axis == 1 and c == (0.0, 0.0, 0.0):
        cc[1] = length / 2.0
    p.cyl("Axe", axis, tuple(cc), dia, length)
    return p


def axe_d3_l40(sw):
    return axe(sw, "axe_d3_l40", 3.0, 40.0)


def axe_d3_l8(sw):
    return axe(sw, "axe_d3_l8", 3.0, 8.0)


def axe_pont(sw):
    return axe(sw, "axe_pont", 3.0, 44.0, axis=0, c=(0.0, L + HINGE_DY, HINGE_Z))


def axe_doigt(sw):
    return axe(sw, "axe_doigt", 3.0, 12.0, axis=0, c=(-8.0, L + 9.5, FG_Z))   # chassé dans le doigt, libre dans la patte du pont


PARTS = [mgn7_rail, mgn7h_chariot, feetech_sts3032, palonnier_sts3032, n20_moteur_codeur, axe_d3_l40, axe_d3_l8, axe_pont, axe_doigt]

if __name__ == "__main__":
    want = set(sys.argv[1:])
    sw = app()
    for f in PARTS:
        if want and f.__name__ not in want:
            continue
        try:
            p = f(sw)
            print("OK", p.name, p.finish("commerce"))
        except Exception as e:
            print("ECHEC", f.__name__, e)
