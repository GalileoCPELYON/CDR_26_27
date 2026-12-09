"""Liste les composants d'un assemblage du préhenseur avec leur boîte (mm, repère de l'assemblage).

Usage : py -I boxes.py tete_fixe [prehenseur ...]
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swasm import app, typed, mod, OUT  # noqa: E402

sw = app()
for name in sys.argv[1:]:
    path = os.path.join(OUT, name + ".SLDASM")
    d, err, warn = sw.OpenDoc6(path, 2, 1, "", 0, 0)
    doc = typed(d, mod.IModelDoc2)
    print("==", name, "err", err)
    for c in typed(doc, mod.IAssemblyDoc).GetComponents(True) or []:
        c = typed(c, mod.IComponent2)
        b = [round(v * 1000, 1) for v in c.GetBox(False, False)]
        print("  %-34s %s %s" % (c.Name2, "fixe" if c.IsFixed() else "    ", b))
    sw.CloseDoc(doc.GetTitle())
