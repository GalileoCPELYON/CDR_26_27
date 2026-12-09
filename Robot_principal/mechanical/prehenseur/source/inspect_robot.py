"""Inventaire de ROBOT.SLDASM : composants de premier niveau, état, boîte englobante (repère ROBOT, mm).

Usage : py -I inspect_robot.py [motif]   (motif = filtre sur le nom, pour descendre dans un sous-assemblage)
Lance SolidWorks s'il ne tourne pas, ouvre ROBOT en lecture seule.
"""
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from swlib import mod, typed, get_sw, open_robot


def box(comp):
    try:
        b = comp.GetBox(False, False)
        return [round(v * 1000, 1) for v in b] if b else None
    except Exception:
        return None


def walk(comp, depth, pat, out):
    for ch in comp.GetChildren() or []:
        c = typed(ch, mod.IComponent2)
        out.append((depth, c.Name2, c.GetSuppression2(), c.IsFixed(), os.path.basename(c.GetPathName()), box(c)))
        if pat and pat in c.Name2:
            walk(c, depth + 1, None, out)


if __name__ == "__main__":
    pat = sys.argv[1] if len(sys.argv) > 1 else None
    sw = get_sw()
    doc = open_robot(sw)
    asm = typed(doc, mod.IAssemblyDoc)
    root = typed(typed(doc.GetActiveConfiguration(), mod.IConfiguration).GetRootComponent3(True), mod.IComponent2)
    out = []
    walk(root, 0, pat, out)
    for d, n, s, f, p, b in out:
        print("  " * d + "%s | supp=%s fixe=%s | %s | %s" % (n, s, f, p, b))
