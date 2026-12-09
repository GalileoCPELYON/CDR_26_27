"""Remet SolidWorks dans un état propre pour les scripts : ferme les pièces neuves non enregistrées et les documents du préhenseur (pour pouvoir les réenregistrer),
désactive la saisie de la valeur des cotes à la création (sinon la boîte « Modifier » bloque le script)."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swlib import mod, typed, get_sw

sw = get_sw()
sw.SetUserPreferenceToggle(10, False)   # swInputDimValOnCreate
docs = [typed(d, mod.IModelDoc2) for d in (sw.GetDocuments() or [])]
docs.sort(key=lambda d: 0 if (d.GetPathName() or "").upper().endswith("SLDASM") else 1)   # assemblages d'abord
for d in docs:
    try:
        path = d.GetPathName() or ""
    except Exception:
        continue
    if not path or (os.sep + "prehenseur" + os.sep) in path:
        print("ferme", d.GetTitle()); sw.CloseDoc(d.GetTitle())
print("saisie des cotes :", sw.GetUserPreferenceToggle(10))
