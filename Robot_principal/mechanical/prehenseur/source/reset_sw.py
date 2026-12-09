"""Remet SolidWorks dans un état propre pour les scripts : ferme les pièces neuves non enregistrées et les assemblages du préhenseur (pour pouvoir les réenregistrer),
désactive la saisie de la valeur des cotes à la création (sinon la boîte « Modifier » bloque le script)."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swlib import mod, typed, get_sw

sw = get_sw()
sw.SetUserPreferenceToggle(10, False)   # swInputDimValOnCreate
for d in list(sw.GetDocuments() or []):
    d = typed(d, mod.IModelDoc2)
    path = d.GetPathName() or ""
    if not path or (os.sep + "prehenseur" + os.sep) in path and path.upper().endswith("SLDASM"):
        print("ferme", d.GetTitle()); sw.CloseDoc(d.GetTitle())
print("saisie des cotes :", sw.GetUserPreferenceToggle(10))
