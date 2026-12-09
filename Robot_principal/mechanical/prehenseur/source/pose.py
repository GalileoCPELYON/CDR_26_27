"""Contrôle du préhenseur : erreurs des contraintes, puis poses (sans enregistrer).

Usage : py -I pose.py [mates] [poses]
Une pose fixe les mouvements par des contraintes temporaires (distance/angle) et lit les boîtes.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swasm import app, typed, mod, OUT, Asm, BASE, DISTANCE, ANGLE  # noqa: E402
from geo import *  # noqa: E402,F401,F403


def open_asm(sw, name="prehenseur"):
    d, err, warn = sw.OpenDoc6(os.path.join(OUT, name + ".SLDASM"), 2, 1, "", 0, 0)
    a = Asm.__new__(Asm)
    a.sw, a.name = sw, name
    a.doc = typed(d, mod.IModelDoc2)
    a.adoc = typed(a.doc, mod.IAssemblyDoc)
    a.ext = typed(a.doc.Extension, mod.IModelDocExtension)
    a.fm = typed(a.doc.FeatureManager, mod.IFeatureManager)
    a.feats, a.opened = {}, []
    a.mu = typed(sw.GetMathUtility(), mod.IMathUtility)
    a.comps = {}
    for c in a.adoc.GetComponents(True) or []:
        c = typed(c, mod.IComponent2)
        a.comps[c.Name2] = c
    return a


def mates(a):
    f = typed(a.doc.FirstFeature(), mod.IFeature)
    while f is not None:
        if f.GetTypeName2() == "MateGroup":
            sub = typed(f.GetFirstSubFeature(), mod.IFeature)
            n = 0
            while sub is not None:
                code, warn = sub.GetErrorCode2()
                n += 1
                if code or warn:
                    print("  ERREUR", sub.Name, code, warn)
                sub = typed(sub.GetNextSubFeature(), mod.IFeature)
            print("  %d contraintes" % n)
        f = typed(f.GetNextFeature(), mod.IFeature)
    for k, c in a.comps.items():
        print("  %-28s statut %s" % (k, c.GetConstrainedStatus()))


def box(a, k):
    return [round(v * 1000, 1) for v in a.comps[k].GetBox(False, False)]


if __name__ == "__main__":
    sw = app()
    a = open_asm(sw)
    if "mates" in sys.argv:
        mates(a)
    if "poses" in sys.argv:
        print("ref   roulis", box(a, "tete_roulis-1"), "bras g", box(a, "tenaille_gauche_bras-1"))
        z = a.plane(1, -L_REF, "Plan essai Y")
        m1 = a.mate(DISTANCE, ("tete_chariot-1", BASE[1]), z, "essai hauteur", dist=300, keep=False)
        m2 = a.mate(ANGLE, ("tenaille_biellette-1", BASE[0]), ("tenaille_gauche_chariot-1", BASE[0]), "essai serrage", ang=PHI_CLAMP - 0.1, keep=False)
        a.doc.ForceRebuild3(False)
        print("pose  roulis", box(a, "tete_roulis-1"), "bras g", box(a, "tenaille_gauche_bras-1"))
    sw.CloseDoc(a.doc.GetTitle())
