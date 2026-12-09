"""Assemblages du préhenseur (voir JOURNAL.md, étape 5).

Usage : py -I assemble.py [nom ...]   (sans argument : tous, dans l'ordre ; prehenseur en dernier)

Sous-assemblages rigides, origine sur celle du repère ROBOT, pièces fixées à leur place :
  tete_fixe, tete_chariot, tete_roulis, tete_pont, tete_doigt,
  tenaille_<côté>_fixe, tenaille_<côté>_chariot, tenaille_<côté>_bras.
prehenseur.SLDASM les contraint entre eux : ascenseur (limite 90–334 mm), roulis (libre), pont
(0–90°), doigt (0–100°), chariots de tenaille (xc −1…118 mm), biellettes (0–16,6°) ; la mâchoire
est portée par les deux biellettes (parallélogramme).
"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swasm import Asm, app, I3, rot, about, compose, BASE, DISTANCE, ANGLE  # noqa: E402
from geo import *  # noqa: E402,F401,F403

L = L_REF
P = "prehenseur/"
C = "prehenseur/commerce/"
STS15 = "actionneurs/feetech_sts3215.SLDPRT"
R_RAIL12 = ((-1, 0, 0), (0, 0, 1), (0, 1, 0))
R_STS15 = ((0, -1, 0), (0, 0, 1), (-1, 0, 0))
R_NEMA = rot(2, 180)                                # arbre suivant +Z, connecteur vers le bas ; face de fixation à Z 24,25 de la pièce
R_MS = ((0, -1, 0), (1, 0, 0), (0, 0, 1))
T_MS = (4.0, 372.05, 125.52)     # oreilles du servo juste sous la patte du berceau (Z 113,87)
R_PUL_X = ((0, 0, -1), (0, 1, 0), (1, 0, 0))        # poulie_bas : axe Z de la pièce suivant X
RZ180 = rot(2, 180)
RY180 = rot(1, 180)
SIDES = {"gauche": 1, "droite": -1}


def tete_fixe(sw):
    a = Asm(sw, "tete_fixe")
    for n in ("tete_cloison", "tete_pied", "tete_cale_montant", "courroie_tete"):
        a.add(P + n + ".SLDPRT", n, fix=True)
    a.add(P + "tete_cale_montant.SLDPRT", "cale 2", t=(-238, 0, 0), fix=True)
    a.add("encodeurs/mgn12_rail.SLDPRT", "rail", R_RAIL12, (0, (R12_Y0 + R12_Y1) / 2, CL_Z1 + 5.57), config="300 mm", fix=True)
    a.check("rail", [-5.98, R12_Y0, CL_Z1, 5.98, R12_Y1, CL_Z1 + R12_H])
    a.add("ascenseur/stepper_st4118m1206a.SLDPRT", "nema", R_NEMA, (BELT_X, MOTOR_Y, NEMA_FACE - 24.25), fix=True)
    for k, y in (("poulie moteur", MOTOR_Y), ("poulie folle", IDLER_Y)):
        a.add("ascenseur/poulie_bas.SLDPRT", k, I3, (BELT_X, y, CL_Z1 + 4.5), fix=True)
    return a


def tete_chariot(sw):
    a = Asm(sw, "tete_chariot")
    a.add("encodeurs/mgn12h_chariot.SLDPRT", "chariot", R_RAIL12, (0, L + CAR12_DY, CL_Z1 + 5.57), fix=True)
    for n in ("tete_platine", "tete_bride_courroie"):
        a.add(P + n + ".SLDPRT", n, fix=True)
    a.add(STS15, "servo de roulis", R_STS15, (0, L, SERVO_BACK + 18.6), fix=True)
    a.axis("Axe de roulis", (0, 0), (1, L))
    return a


def tete_roulis(sw):
    a = Asm(sw, "tete_roulis")
    for n in ("tete_flasque", "tete_patin", "tete_oreille_pont", "tete_berceau_microservo"):
        a.add(P + n + ".SLDPRT", n, fix=True)
    a.add(P + "tete_oreille_pont.SLDPRT", "oreille 2", t=(-38, 0, 0), fix=True)
    t2 = about(RZ180, (0, L, 0))
    a.add(P + "tete_berceau_microservo.SLDPRT", "berceau 2", RZ180, t2, fix=True)
    a.add(C + "feetech_sts3032.SLDPRT", "micro-servo 1", R_MS, T_MS, fix=True)
    R2, tt2 = compose(RZ180, t2, R_MS, T_MS)
    a.add(C + "feetech_sts3032.SLDPRT", "micro-servo 2", R2, tt2, fix=True)
    a.check("micro-servo 1", [MS_X0, L + MS_DY0, MS_Z1 - 32.1, MS_X1, L + MS_DY1, MS_Z1])
    a.add("capteurs/pololu_3692.SLDPRT", "tof distance", I3, (0, L - 18.35, FL_Z1), fix=True)
    a.add("capteurs/pololu_3692.SLDPRT", "tof hauteur", I3, (35, L + 1.3, FL_Z1), fix=True)
    a.add(C + "axe_pont.SLDPRT", "axe_pont", fix=True)
    a.axis("Axe de roulis", (0, 0), (1, L))
    a.axis("Axe du pont", (1, L + HINGE_DY), (2, HINGE_Z))
    a.angled_plane("Plan pont 45", "Axe du pont", BASE[2], 45, (0, math.sin(math.radians(45)), math.cos(math.radians(45))))
    return a


def tete_pont(sw):
    a = Asm(sw, "tete_pont")
    a.add(P + "tete_pont.SLDPRT", "tete_pont", fix=True)
    a.add(C + "axe_doigt.SLDPRT", "axe_doigt", fix=True)
    a.axis("Axe du pont", (1, L + HINGE_DY), (2, HINGE_Z))
    a.axis("Axe du doigt", (1, L + 9.5), (2, FG_Z))
    a.angled_plane("Plan doigt 50", "Axe du doigt", BASE[2], 50, (0, math.sin(math.radians(50)), math.cos(math.radians(50))))
    return a


def tete_doigt(sw):
    a = Asm(sw, "tete_doigt")
    for n in ("tete_doigt", "tete_patin_doigt"):
        a.add(P + n + ".SLDPRT", n, fix=True)
    a.axis("Axe du doigt", (1, L + 9.5), (2, FG_Z))
    return a


def tenaille_fixe(sw, side, sx):
    a = Asm(sw, "tenaille_%s_fixe" % side)
    left = sx > 0
    a.add(C + "mgn7_rail.SLDPRT", "rail", I3 if left else RZ180, (0, 0, 0) if left else (0, 220, 0), fix=True)
    a.add(C + "n20_moteur_codeur.SLDPRT", "n20", I3 if left else RY180, (0, 0, 0) if left else (0, 0, 2 * PULLEY_Z_REAR), fix=True)
    for k, z in (("poulie motrice", PULLEY_Z_REAR), ("poulie folle", PULLEY_Z_FRONT)):
        a.add("ascenseur/poulie_bas.SLDPRT", k, R_PUL_X, (sx * PULLEY_X, PULLEY_Y, z), fix=True)
    a.add(P + "courroie_tenaille.SLDPRT", "courroie", I3, (0, 0, 0) if left else (-2 * PULLEY_X, 0, 0), fix=True)
    return a


def tenaille_chariot(sw, side, sx):
    a = Asm(sw, "tenaille_%s_chariot" % side)
    left = sx > 0
    a.add(C + "mgn7h_chariot.SLDPRT", "chariot", I3 if left else RZ180, (0, 0, 0) if left else (0, 220, 0), fix=True)
    a.add(P + "tenaille_base_%s.SLDPRT" % side, "base", fix=True)
    a.add(C + "feetech_sts3032.SLDPRT", "servo", I3, (0, 0, 0) if left else (-2 * LINK_X[0], 0, 0), fix=True)
    a.add(C + "axe_d3_l8.SLDPRT", "axe A1", I3, (sx * LINK_X[0], KN_Y1 - 8, LINK_A_Z), fix=True)
    a.add(C + "axe_d3_l40.SLDPRT", "axe A2", I3, (sx * LINK_X[1], BAR_Y0 + 0.25, LINK_A_Z), fix=True)
    a.axis("Axe A1", (0, sx * LINK_X[0]), (2, LINK_A_Z))
    a.axis("Axe A2", (0, sx * LINK_X[1]), (2, LINK_A_Z))
    h = math.radians(PHI_CLAMP / 2)
    a.angled_plane("Plan mi-serrage", "Axe A1", BASE[0], PHI_CLAMP / 2, (math.cos(h), 0, sx * math.sin(h)))
    return a


def tenaille_bras(sw, side, sx):
    a = Asm(sw, "tenaille_%s_bras" % side)
    for n in ("chape", "machoire"):
        a.add(P + "tenaille_%s_%s.SLDPRT" % (n, side), n, fix=True)
    for k, (y0, _) in enumerate(PADS):
        a.add(P + "tenaille_patin_%s.SLDPRT" % side, "patin %d" % (k + 1), I3, (0, y0 - PADS[0][0], 0), fix=True)
    for k, x in (("axe B1", LINK_X[0]), ("axe B2", LINK_X[1])):
        a.add(C + "axe_d3_l40.SLDPRT", k, I3, (sx * x, CH_Y0, LINK_B_Z), fix=True)
    a.axis("Axe B1", (0, sx * LINK_X[0]), (2, LINK_B_Z))
    a.axis("Axe B2", (0, sx * LINK_X[1]), (2, LINK_B_Z))
    return a


def prehenseur(sw):
    a = Asm(sw, "prehenseur")
    a.add(P + "tete_fixe.SLDASM", "tete_fixe")
    a.same_frame("tete_fixe", "Tête fixe")
    a.add(P + "tete_chariot.SLDASM", "tete_chariot")
    a.coincident(("tete_chariot", BASE[0]), BASE[0], "Ascenseur X")
    a.coincident(("tete_chariot", BASE[2]), BASE[2], "Ascenseur Z")
    a.mate(DISTANCE, ("tete_chariot", BASE[1]), a.plane(1, -L), "Ascenseur (hauteur de l'axe de roulis)",
           dist=L, dmin=L_MIN, dmax=L_MAX)
    a.add(P + "tete_roulis.SLDASM", "tete_roulis")
    a.concentric(("tete_roulis", "Axe de roulis"), ("tete_chariot", "Axe de roulis"), "Roulis")
    a.coincident(("tete_roulis", BASE[2]), ("tete_chariot", BASE[2]), "Roulis Z")
    a.add(P + "tete_pont.SLDASM", "tete_pont")
    a.concentric(("tete_pont", "Axe du pont"), ("tete_roulis", "Axe du pont"), "Pont")
    a.coincident(("tete_pont", BASE[0]), ("tete_roulis", BASE[0]), "Pont X")
    a.mate(ANGLE, ("tete_pont", BASE[2]), ("tete_roulis", "Plan pont 45"), "Pont (0 à plat, 90 relevé)", ang=45, amin=-45, amax=45)
    a.add(P + "tete_doigt.SLDASM", "tete_doigt")
    a.concentric(("tete_doigt", "Axe du doigt"), ("tete_pont", "Axe du doigt"), "Doigt")
    a.coincident(("tete_doigt", BASE[0]), ("tete_pont", BASE[0]), "Doigt X")
    a.mate(ANGLE, ("tete_doigt", BASE[2]), ("tete_pont", "Plan doigt 50"), "Doigt (0 serré, 100 couché)", ang=50, amin=-50, amax=50)
    zref = a.plane(2, -100)
    for side, sx in SIDES.items():
        f, ch, br = ("tenaille_%s_%s" % (side, k) for k in ("fixe", "chariot", "bras"))
        a.add(P + f + ".SLDASM", f)
        a.same_frame(f, "Tenaille %s fixe" % side)
        a.add(P + ch + ".SLDASM", ch)
        a.coincident((ch, BASE[0]), BASE[0], "Chariot %s X" % side)
        a.coincident((ch, BASE[1]), BASE[1], "Chariot %s Y" % side)
        a.mate(DISTANCE, (ch, BASE[2]), zref, "Chariot %s (course xc + 100)" % side, dist=100, dmin=100 + XC_MIN, dmax=100 + XC_MAX)
        for k, x in ((1, LINK_X[0]), (2, LINK_X[1])):
            key = "biellette %s %d" % (side, k)
            a.add(P + "tenaille_biellette.SLDPRT", key, I3, (sx * x - LINK_X[0], 0, 0))
            a.concentric((key, "Axe A"), (ch, "Axe A%d" % k), "Biellette %s %d pivot A" % (side, k))
            a.coincident((key, BASE[1]), (ch, BASE[1]), "Biellette %s %d Y" % (side, k))
        a.mate(ANGLE, ("biellette %s 1" % side, BASE[0]), (ch, "Plan mi-serrage"), "Serrage %s (0 ouvert, 16,6 serré)" % side,
               ang=PHI_CLAMP / 2, amin=-PHI_CLAMP / 2, amax=PHI_CLAMP / 2)
        a.add(P + br + ".SLDASM", br)
        a.concentric((br, "Axe B1"), ("biellette %s 1" % side, "Axe B"), "Bras %s pivot B1" % side)
        a.concentric((br, "Axe B2"), ("biellette %s 2" % side, "Axe B"), "Bras %s pivot B2" % side)
        a.coincident((br, BASE[1]), (ch, BASE[1]), "Bras %s Y" % side)
    return a


def jobs():
    out = [tete_fixe, tete_chariot, tete_roulis, tete_pont, tete_doigt]
    for side, sx in SIDES.items():
        for f in (tenaille_fixe, tenaille_chariot, tenaille_bras):
            out.append((lambda f, side, sx: (lambda sw: f(sw, side, sx)))(f, side, sx))
            out[-1].__name__ = "%s_%s" % (f.__name__, side)
    return out + [prehenseur]


if __name__ == "__main__":
    want = set(sys.argv[1:])
    sw = app()
    for f in jobs():
        if want and f.__name__ not in want and not any(f.__name__.startswith(w) for w in want):
            continue
        try:
            a = f(sw)
            print("OK", a.name, a.finish())
            a.close()
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("ECHEC", f.__name__, e)
