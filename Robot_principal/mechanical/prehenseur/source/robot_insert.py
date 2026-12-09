"""Étape 6 : remplace l'ancienne pince de ROBOT.SLDASM par prehenseur.SLDASM.

Usage : py -I robot_insert.py
Désactive (sans les supprimer) les composants de l'ancienne pince, insère le préhenseur à l'origine
(repère ROBOT = base_footprint), le contraint par ses trois plans de base et le rend flexible
(ses mouvements se manipulent dans ROBOT). Ré-exécutable : un préhenseur déjà présent est gardé.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swasm import Asm, app, typed, mod, MECH, OUT  # noqa: E402

OLD = ["ascenseur_module_ventouse-1", "pompes_pince-1", "profile_2020-1"]


def wrap(sw, doc, name):
    a = Asm.__new__(Asm)
    a.sw, a.name = sw, name
    a.doc = typed(doc, mod.IModelDoc2)
    a.adoc = typed(a.doc, mod.IAssemblyDoc)
    a.ext = typed(a.doc.Extension, mod.IModelDocExtension)
    a.fm = typed(a.doc.FeatureManager, mod.IFeatureManager)
    a.mu = typed(sw.GetMathUtility(), mod.IMathUtility)
    a.feats, a.opened, a.comps = {}, [], {}
    for c in a.adoc.GetComponents(True) or []:
        c = typed(c, mod.IComponent2)
        a.comps[c.Name2] = c
    return a


def open_robot(sw):
    path = os.path.join(MECH, "ROBOT.SLDASM")
    d, err, warn = sw.OpenDoc6(path, 2, 1, "", 0, 0)
    if d is None:
        raise RuntimeError("ouverture ROBOT : %s" % err)
    doc = typed(d, mod.IModelDoc2)
    if doc.IsOpenedReadOnly():
        raise RuntimeError("ROBOT ouvert en lecture seule : le fermer dans SolidWorks puis relancer")
    return wrap(sw, doc, "ROBOT")


if __name__ == "__main__":
    sw = app()
    r = open_robot(sw)
    for k in OLD:
        c = r.comps.get(k)
        if c is None:
            print("absent :", k)
            continue
        if c.GetSuppression2() != 0:
            r.doc.ClearSelection2(True)
            print("désactive", k, c.SetSuppression2(0))
    if "prehenseur-1" not in r.comps:
        c = r.add(os.path.join(OUT, "prehenseur.SLDASM"), "prehenseur-1")
        r.same_frame("prehenseur-1", "Préhenseur")
    c = r.comps["prehenseur-1"]
    r.doc.ClearSelection2(True)
    c.Select4(False, None, False)
    r.adoc.CompConfigProperties6(2, 1, True, False, "", False, False, 0)   # résolu, flexible, visible
    r.doc.ClearSelection2(True)
    r.doc.ForceRebuild3(False)
    b = [round(v * 1000, 1) for v in c.GetBox(False, False)]
    print("préhenseur", b, "flexible" if c.Solving == 1 else "rigide")
    ok, err, warn = r.doc.Save3(1, 0, 0)
    print("enregistré" if ok else "échec enregistrement %s %s" % (err, warn))
