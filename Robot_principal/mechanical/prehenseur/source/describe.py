"""Décrit des pièces existantes : configurations, boîte englobante, plans/axes/points de référence.

Usage : py -I describe.py actionneurs/feetech_sts3215.SLDPRT encodeurs/mgn12_rail.SLDPRT ...
(chemins relatifs à mechanical/). Ouvre en lecture seule, referme ensuite.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swlib import mod, typed, get_sw, MECH


def describe(sw, rel):
    path = os.path.join(MECH, rel)
    kind = 1 if rel.lower().endswith("sldprt") else 2
    doc, err, warn = sw.OpenDoc6(path, kind, 1 | 2, "", 0, 0)
    doc = typed(doc, mod.IModelDoc2)
    print("==", rel, "err", err)
    names = list(doc.GetConfigurationNames() or [])
    print("  configs:", names, "| active:", typed(doc.GetActiveConfiguration(), mod.IConfiguration).Name)
    if kind == 1:
        bodies = typed(doc, mod.IPartDoc).GetBodies2(0, True) or []
        bs = [[v * 1000 for v in typed(b, mod.IBody2).GetBodyBox()] for b in bodies]
        if bs:
            bb = [min(b[k] for b in bs) for k in range(3)] + [max(b[k] for b in bs) for k in range(3, 6)]
            print("  bodies:", len(bs), "bbox:", [round(v, 2) for v in bb])
    f = typed(doc.FirstFeature(), mod.IFeature)
    while f is not None:
        t = f.GetTypeName2()
        if t in ("RefPlane", "RefAxis", "RefPoint", "CoordSys", "MateReference"):
            extra = ""
            if t == "RefPlane":
                d = list(typed(typed(f.GetSpecificFeature2(), mod.IRefPlane).Transform, mod.IMathTransform).ArrayData)
                extra = "normal %s org %s" % ([round(v, 3) for v in d[6:9]], [round(v * 1000, 2) for v in d[9:12]])
            print("  %s %s %s" % (t, f.Name, extra))
        f = typed(f.GetNextFeature(), mod.IFeature)
    sw.CloseDoc(doc.GetTitle())


if __name__ == "__main__":
    sw = get_sw()
    for rel in sys.argv[1:]:
        try:
            describe(sw, rel)
        except Exception as e:
            print("!!", rel, e)
