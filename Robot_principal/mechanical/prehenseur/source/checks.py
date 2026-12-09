"""Étape 7 : contrôles du préhenseur dans ROBOT, pose par pose (rien n'est enregistré).

Usage : py -I checks.py [nom de pose ...]
Pour chaque pose : contraintes temporaires (hauteur de l'axe de roulis L, roulis, pont, doigt, course
xc et serrage des deux tenailles), reconstruction, puis
  - interférences entre une pièce du préhenseur et une autre pièce de ROBOT (volume > 1 mm³) ;
  - hauteur maximale et garde au sol du préhenseur (≤ 350, ≥ 3) ;
  - périmètre de l'enveloppe convexe en projection au sol (boîtes des pièces : majorant), ≤ 1200
    au départ, ≤ 1400 déployé.
"""
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swasm import app, typed, mod, BASE, DISTANCE, ANGLE, PARALLEL  # noqa: E402
from robot_insert import open_robot  # noqa: E402
from pose import open_asm  # noqa: E402
from geo import *  # noqa: E402,F401,F403

P = "prehenseur-1/"
SKIP = ("enveloppe",)
SKIP_INT = ("vinyle",)       # interférences : tout sauf les vinyles collés sur le plexi
PRESS_FIT = 6.0               # mm3 : un axe Ø3 dans un trou Ø2,9 de quelques mm de long
ROLLER = 30.0                 # mm3 : galet d'un fin de course enfoncé par la came de la tenaille (≤ 2,5 mm)
POSES = {
    #          L     roulis pont doigt  xc    serrage (deg)   limite de périmètre
    "depart": (L_MIN, 0, 90, 0, XC_MIN, 0.0, 1200),
    "prise_mur": (322.0, 0, 0, 0, XC_MAX, PHI_CLAMP - 0.1, 1400),
    "porte_haut": (L_MAX, 0, 0, 0, XC_MIN, 0.0, 1400),
    "pilier_moins90": (180.0, -90, 0, 0, XC_MIN, 0.0, 1400),
    "pilier_plus90": (180.0, 90, 0, 0, XC_MIN, 0.0, 1400),
    "linteau_180": (200.0, 180, 0, 0, XC_MIN, 0.0, 1400),
    "bas_ouvert": (L_MIN, 0, 0, 100, XC_MAX, 0.0, 1400),
}


def leaves(r):
    out = {}
    for c in r.adoc.GetComponents(False) or []:
        c = typed(c, mod.IComponent2)
        if c.GetSuppression2() == 0 or not c.Visible:
            continue
        if c.GetChildren():
            continue
        out[c.Name2] = c
    return out


def all_comps(r):
    out = {}
    for c in r.adoc.GetComponents(False) or []:
        c = typed(c, mod.IComponent2)
        out[c.Name2] = c
    return out


def hull_perimeter(pts):
    pts = sorted(set(pts))
    if len(pts) < 3:
        return 0.0

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    h = lo[:-1] + hi[:-1]
    return sum(math.dist(h[i], h[(i + 1) % len(h)]) for i in range(len(h)))


def set_pose(r, pose):
    """Pose les contraintes d'essai dans le préhenseur ouvert en mémoire (son repère est celui de
    ROBOT), que ROBOT reprend en le passant rigide : depuis ROBOT, une contrainte entre pièces
    du sous-assemblage est refusée ou ne se résout pas."""
    L, roll, pont, doigt, xc, clamp, _ = pose
    L = min(max(L, L_MIN + 0.05), L_MAX - 0.05)        # une contrainte au bord exact d'une limite est insoluble
    xc = min(max(xc, XC_MIN + 0.05), XC_MAX - 0.05)
    sub = open_asm(r.sw)
    made = []
    m = lambda *a, **k: made.append((sub, sub.mate(*a, keep=False, **k)))  # noqa: E731
    # Ordre qui se résout : serrage avant la course, puis pont, doigt, hauteur et roulis en dernier.
    z = sub.plane(2, -100.0, "Plan essai Z")
    for side, k in (("gauche", 1), ("droite", 2)):      # biellettes motrices (celles qui portent la limite de serrage)
        ch = "tenaille_%s_chariot-1" % side
        if clamp > 0:     # ouvert : les biellettes restent à 0 (bord de la limite, une contrainte y serait insoluble)
            m(ANGLE, ("tenaille_biellette_motrice-%d" % k, BASE[0]), (ch, BASE[0]), "essai serrage " + side, ang=clamp)
        m(DISTANCE, (ch, BASE[2]), z, "essai xc " + side, dist=100 + xc)
    m(ANGLE, ("tete_pont-1", BASE[2]), ("tete_roulis-1", BASE[2]), "essai pont", ang=min(max(pont, 0.05), 89.95))
    m(ANGLE, ("tete_doigt-1", BASE[2]), ("tete_pont-1", BASE[2]), "essai doigt", ang=min(max(doigt, 0.05), 99.95))
    y = sub.plane(1, -L_REF, "Plan essai Y")
    if abs(L - L_REF) > 0.01:   # déjà en place sinon (la contrainte redondante ne se résout pas)
        m(DISTANCE, ("tete_chariot-1", BASE[1]), y, "essai L", dist=L)
    rr = (("tete_roulis-1", BASE[1]), ("tete_chariot-1", BASE[1]))
    if roll == 0:
        m(PARALLEL, *rr, "essai roulis", combos=[(0, False)])
    elif abs(roll) == 180:     # parallèle opposé : point de départ singulier, le solveur n'y va pas d'un coup
        m(ANGLE, *rr, "essai roulis", ang=179.9)
    else:
        m(ANGLE, *rr, "essai roulis", ang=abs(roll), combos=[(2, roll < 0)])
    sub.doc.EditRebuild3()
    r.sw.ActivateDoc3(r.doc.GetTitle(), False, 0, 0)
    # Préhenseur rigide dans ROBOT le temps du contrôle : flexible, ROBOT ne reprend pas un serrage
    # des tenailles (aucune erreur, pièces laissées où elles étaient). Rigide, il reprend la pose résolue
    # dans le préhenseur ouvert. Rien n'est enregistré.
    pc = typed(r.adoc.GetComponentByName("prehenseur-1"), mod.IComponent2)
    pc.Select4(False, None, False)
    if not r.adoc.CompConfigProperties4(2, 0, True, False, "", False):
        raise RuntimeError("préhenseur rigide refusé")
    r.doc.ClearSelection2(True)
    r.doc.ForceRebuild3(False)
    return made


def interferences(r):
    idm = typed(r.adoc.InterferenceDetectionManager, mod.IInterferenceDetectionMgr)
    idm.TreatCoincidenceAsInterference = False
    idm.TreatSubAssembliesAsComponents = False
    idm.IncludeMultibodyPartInterferences = False
    idm.IgnoreHiddenBodies = True
    idm.ShowIgnoredInterferences = False
    out, press = [], 0
    for it in idm.GetInterferences() or []:
        it = typed(it, mod.IInterference)
        names = [typed(c, mod.IComponent2).Name2 for c in it.Components]
        if not any(n.startswith(P) for n in names) or any(s in n for n in names for s in SKIP_INT):
            continue
        vol = it.Volume * 1e9
        if all("/microswitch-" in n for n in names):
            continue                        # défauts du modèle du microswitch (axe, levier, corps), hors préhenseur
        if any("/axe_" in n for n in names) and vol < PRESS_FIT:
            press += 1                      # axe Ø3 chassé dans un trou Ø2,9 : voulu
        elif any("microswitch_petit_axe" in n or "microswitch_languette" in n for n in names)                 and any("tenaille_base" in n for n in names) and vol < ROLLER:
            press += 1                      # galet du fin de course enfoncé ; le levier du modèle, rigide, ne le suit pas : voulu
        elif vol > 1.0:
            out.append((round(vol, 1), names))
    idm.Done()
    return out, press


def report(r, name, pose):
    comps = leaves(r)
    ys, pts = [], []
    for k, c in comps.items():
        if any(s in k for s in SKIP):
            continue
        b = [v * 1000 for v in c.GetBox(False, False)]
        if k.startswith(P):
            ys.append((b[4], b[1], k))
        pts += [(b[0], b[2]), (b[0], b[5]), (b[3], b[2]), (b[3], b[5])]
    top = max(ys)
    low = min(ys, key=lambda t: t[1])
    per = hull_perimeter(pts)
    print("== %s : sommet %.1f (%s), plus bas %.1f (%s), périmètre ≤ %.0f (limite %d)%s" % (
        name, top[0], top[2].split("/")[-1], low[1], low[2].split("/")[-1], per, pose[6],
        "" if top[0] <= 350 and low[1] >= 3 and per <= pose[6] else "  <-- HORS LIMITE"))
    found, press = interferences(r)
    print("   %d ajustements serrés d'axes et galets enfoncés (voulus)" % press)
    for vol, names in found:
        print("   interférence %7.1f mm3 : %s" % (vol, " / ".join(n.replace(P, "") for n in names)), flush=True)


if __name__ == "__main__":
    sw = app()
    sw.CloseDoc("ROBOT.SLDASM")      # repartir du fichier enregistré (les poses ne sont jamais enregistrées)
    for name in [n for n in POSES if not sys.argv[1:] or n in sys.argv[1:]]:
        r = open_robot(sw)
        r.comps = all_comps(r)
        try:
            set_pose(r, POSES[name])   # rien n'est enregistré : ROBOT et le préhenseur sont refermés tels quels
            report(r, name, POSES[name])
        except Exception as e:
            print("== %s : ÉCHEC %s" % (name, e))
        finally:
            sw.CloseDoc(r.doc.GetTitle())   # sans enregistrer
            sw.CloseDoc("prehenseur.SLDASM")
