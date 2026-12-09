"""Étape 9 : fichiers de fabrication du préhenseur, dans prehenseur/fab/.

Usage : py -I export_fab.py [nom ...]
  - pièces imprimées (PETG)            -> fab/stl/<pièce>.stl
  - plaques découpées (alu 4 et 3 mm)  -> fab/dxf/<pièce>.dxf (plus grande face plane, vraie grandeur)
                                          et fab/step/<pièce>.step
  - pont inox plié                     -> fab/step/<pièce>.step (pas de DXF : le pont n'est pas une tôlerie,
                                          développé chez le sous-traitant)
Les pièces se lisent sur disque ; rien n'est modifié.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swasm import app, typed, mod, OUT  # noqa: E402

PETG = ["tete_pied", "tete_cale_montant", "tete_bride_courroie", "tete_oreille_pont", "tete_berceau_microservo",
        "tete_levier_pont", "tete_bielle_pont", "tete_support_servo_doigt", "tete_doigt",
        "tenaille_base_gauche", "tenaille_base_droite", "tenaille_chape_gauche", "tenaille_chape_droite",
        "tenaille_biellette", "tenaille_biellette_motrice", "tenaille_capot_gauche", "tenaille_capot_droite"]
PLATES = ["tete_cloison", "tete_platine", "tete_flasque", "tenaille_machoire_gauche",
          "tenaille_machoire_droite"]
STEP_ONLY = ["tete_pont"]   # pont plié
FAB = os.path.join(OUT, "fab")


def open_part(sw, name):
    d, err, warn = sw.OpenDoc6(os.path.join(OUT, name + ".SLDPRT"), 1, 1 | 2, "", 0, 0)   # silencieux, lecture seule
    if d is None:
        raise RuntimeError("ouverture %s : %s" % (name, err))
    return typed(d, mod.IModelDoc2)


def save_as(doc, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    ext = typed(doc.Extension, mod.IModelDocExtension)
    ok = ext.SaveAs3(path, 0, 1 | 2, None, None, 0, 0)     # swSaveAsCurrentVersion, silencieux + copie
    ok = ok[0] if isinstance(ok, tuple) else ok
    if not ok or not os.path.exists(path):
        raise RuntimeError("export %s" % path)


def largest_plane(doc):
    best = None
    for b in typed(doc, mod.IPartDoc).GetBodies2(0, True) or []:
        for f in typed(b, mod.IBody2).GetFaces() or []:
            f = typed(f, mod.IFace2)
            if typed(f.GetSurface(), mod.ISurface).IsPlane() and (best is None or f.GetArea() > best.GetArea()):
                best = f
    return best


def dxf(doc, name):
    path = os.path.join(FAB, "dxf", name + ".dxf")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    face = largest_plane(doc)
    doc.ClearSelection2(True)
    typed(face, mod.IEntity).Select4(False, None)
    part = typed(doc, mod.IPartDoc)
    ok = part.ExportToDWG2(path, doc.GetPathName(), 2, True, None, False, False, 0, None)   # faces sélectionnées
    doc.ClearSelection2(True)
    if not ok or not os.path.exists(path):
        raise RuntimeError("DXF %s" % name)
    return path


if __name__ == "__main__":
    sw = app()
    want = sys.argv[1:]
    for name in PETG + PLATES + STEP_ONLY:
        if want and name not in want:
            continue
        doc = open_part(sw, name)
        try:
            if name in PETG:
                stl = os.path.join(FAB, "stl", name + ".stl")
                save_as(doc, stl)
                os.replace(stl, stl + ".tmp")      # SolidWorks écrit « .STL » : minuscules comme enveloppe/stl
                os.replace(stl + ".tmp", stl)
                print("STL ", name)
            else:
                save_as(doc, os.path.join(FAB, "step", name + ".step"))
                if name in PLATES:
                    dxf(doc, name)
                    print("DXF+STEP", name)
                else:
                    print("STEP", name)
        finally:
            sw.CloseDoc(doc.GetTitle())
