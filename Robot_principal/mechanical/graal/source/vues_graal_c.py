"""Vues 2D du monte-Graal C, en SVG, depuis les cotes de `cotes_graal_c.py` (aucune autre source).

    python vues_graal_c.py      ->  graal/vues/coupe_prise.svg, graal/vues/carte_capture.svg

Coupe de prise : plan X 0 du repère ROBOT (Z vers la droite, Y vers le haut), Graal et tablette en
bas (traits pleins) et en haut (tirets). Carte de capture : celle de `capture_graal_c.py`.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cotes_graal_c import (Z_DOS, PIED_H, PIED_B, SOCLE_B, FEN_H0, FEN_H1, PAROI_B, CHAP_H1, COUPE,  # noqa: E402
                           COUPE_Z, GRAAL_LEVEE, TABLETTE, COURSE, X_AX, COL_Z)
import capture_graal_c as C  # noqa: E402

OUT = os.path.join(HERE, "..", "vues")
ENCRE, GRIS, ORANGE, OR, ROUGE, BLEU = "#222", "#9a9a9a", "#d9822b", "#c9a227", "#c62828", "#1f5fa8"
Y_PLAQUE = (2.5, 7.5)            # plaque du châssis
Y_TOIT, Z_ENCOCHE_TOIT = (337.5, 340.5), -57.5
Z_FOND_V = C.V["z_bottom"]
BORDURE_H = 70.0                 # bordures de la table


def coupe_prise():
    k, z0, y0 = 1.9, -175.0, 420.0          # échelle px/mm, origine du dessin (Z mini, Y maxi)
    W, H = int((60 - z0) * k) + 260, int((y0 + 15) * k)

    def P(z, y):
        return (round((z - z0) * k, 1), round((y0 - y) * k, 1))

    def poly(pts, fill="none", stroke=ENCRE, dash=None, w=1.2, op=1.0):
        d = " ".join("%s,%s" % P(z, y) for z, y in pts)
        st = ' stroke-dasharray="5,4"' if dash else ""
        return ('<polygon points="%s" fill="%s" fill-opacity="%s" stroke="%s" stroke-width="%s"%s/>'
                % (d, fill, op, stroke, w, st))

    def rect(z1, y1, z2, y2, **kw):
        return poly([(z1, y1), (z2, y1), (z2, y2), (z1, y2)], **kw)

    def text(z, y, s, anchor="start", col=ENCRE, size=12):
        x, yy = P(z, y)
        return ('<text x="%s" y="%s" font-family="sans-serif" font-size="%d" fill="%s" text-anchor="%s">%s</text>'
                % (x, yy, size, col, anchor, s))

    def hline(y, z1, z2, col=ROUGE, dash=True):
        (x1, yy), (x2, _) = P(z1, y), P(z2, y)
        st = ' stroke-dasharray="6,4"' if dash else ""
        return '<line x1="%s" y1="%s" x2="%s" y2="%s" stroke="%s" stroke-width="1"%s/>' % (x1, yy, x2, yy, col, st)

    def graal(dy, **kw):
        b = Z_DOS
        out = [poly([(b, dy), (b + PIED_B, dy), (b + PIED_B, dy + PIED_H), (b + SOCLE_B, dy + PIED_H),
                     (b + SOCLE_B, dy + FEN_H0), (b, dy + FEN_H0)], **kw),
               rect(b, dy + FEN_H0, b + PAROI_B, dy + FEN_H1, **kw),
               rect(b, dy + FEN_H1, b + SOCLE_B, dy + CHAP_H1, **kw)]
        kw2 = dict(kw)
        kw2["fill"] = OR if kw.get("fill", "none") != "none" else "none"
        for sg in (1, -1):              # le profil part de l'axe et y revient : une moitié par côté
            out.append(poly([(COUPE_Z + sg * r, dy + h) for r, h in COUPE], **kw2))
        return out

    t0, t1, ty0, ty1 = TABLETTE[4], TABLETTE[5], TABLETTE[2], TABLETTE[3]
    s = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (W, H, W, H),
         '<rect width="100%" height="100%" fill="#fff"/>']
    s.append(rect(-175, 0, 60, -8, fill="#e8e8e8", stroke="none"))
    s.append(rect(Z_DOS - 22, 0, Z_DOS - 0.75, BORDURE_H, fill="#cfcfcf", stroke=GRIS))
    s.append(text(Z_DOS - 12, BORDURE_H + 6, "bordure", "middle", GRIS, 11))
    s.append(rect(Z_FOND_V, Y_PLAQUE[0], 60, Y_PLAQUE[1], fill="#b8b8b8", stroke=GRIS))
    s.append(rect(Z_ENCOCHE_TOIT, Y_TOIT[0], 60, Y_TOIT[1], fill="#b8b8b8", stroke=GRIS))
    s.append(rect(COL_Z - 10, 7.5, COL_Z + 10, 337.5, fill=GRIS, stroke="none", op=0.18))
    s.append(text(COL_Z, 250, "colonne (X %g)" % X_AX, "middle", GRIS, 11))
    s += graal(0.0, fill="#3a3a3a", op=0.85)
    s += graal(GRAAL_LEVEE, dash=True, stroke=BLEU)
    s.append(rect(t0, ty0, t1, ty1, fill=ORANGE, stroke=ENCRE))
    s.append(rect(t0, ty0 + COURSE, t1, ty1 + COURSE, dash=True, stroke=ORANGE, w=1.6))
    s.append(hline(300.0, -175, 60))
    s.append(text(-172, 303, "30 cm (niveau 4)", col=ROUGE, size=11))
    zl = 70.0
    for y, lab in ((ty1 + COURSE, "appui du Graal (tablette) : %g" % (ty1 + COURSE)),
                   (GRAAL_LEVEE, "bas du Graal levé : %g" % GRAAL_LEVEE),
                   (GRAAL_LEVEE + COUPE[-4][1], "haut de la coupe : %g" % (GRAAL_LEVEE + COUPE[-4][1])),
                   (Y_TOIT[1], "toit : %g" % Y_TOIT[1]),
                   (ty0, "tablette en bas : %g à %g" % (ty0, ty1)),
                   (FEN_H1, "plafond de la fenêtre : %g" % FEN_H1)):
        s.append(hline(y, Z_DOS + SOCLE_B, zl - 4, GRIS))
        s.append(text(zl, y + (-3 if y != ty0 else -9), lab, size=11))
    s.append(text(-172, 412, "Coupe X 0 (repère ROBOT, mm) : Graal et tablette en bas (pleins), en haut (tirets)",
                  size=12))
    s.append(text(Z_DOS, -18, "dos du robot Z %g" % Z_DOS, "middle", GRIS, 11))
    s.append(text(Z_FOND_V, -18, "fond du V %g" % Z_FOND_V, "start", GRIS, 11))
    s.append("</svg>")
    return "\n".join(s)


def carte_capture():
    offs = [-40, -30, -25, -20, -15, -10, -5, -2, 0, 2, 5, 10, 15, 20, 25, 30, 40]
    angs = [5, 3, 2, 1, 0, -1, -2, -3, -5]
    res = {(r["e"], r["th"]): r for r in (C.run(e, a) for a in angs for e in offs)}
    col = {"garanti": "#2e7d32", "frottement": "#f2a900", "impossible": "#c62828"}
    lab = {"garanti": "G", "frottement": "F", "impossible": "X"}
    cw, ch, x0, y0 = 38, 30, 70, 50
    W, H = x0 + cw * len(offs) + 20, y0 + ch * len(angs) + 90
    s = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
         'font-family="sans-serif">' % (W, H, W, H), '<rect width="100%" height="100%" fill="#fff"/>',
         '<text x="%d" y="24" font-size="14" fill="#222">Capture du Graal C contre la bordure '
         '(capture_graal_c.py, CALCULÉ)</text>' % x0]
    for j, a in enumerate(angs):
        s.append('<text x="%d" y="%d" font-size="12" text-anchor="end" fill="#222">%+d°</text>'
                 % (x0 - 8, y0 + j * ch + ch * 0.65, a))
        for i, e in enumerate(offs):
            r = res[(e, a)]
            s.append('<rect x="%d" y="%d" width="%d" height="%d" fill="%s" stroke="#fff"/>'
                     % (x0 + i * cw, y0 + j * ch, cw, ch, col[r["classe"]]))
            s.append('<text x="%d" y="%d" font-size="12" text-anchor="middle" fill="%s">%s</text>'
                     % (x0 + i * cw + cw / 2, y0 + j * ch + ch * 0.65,
                        "#222" if r["classe"] == "frottement" else "#fff", lab[r["classe"]]))
    for i, e in enumerate(offs):
        s.append('<text x="%d" y="%d" font-size="12" text-anchor="middle" fill="#222">%d</text>'
                 % (x0 + i * cw + cw / 2, y0 + len(angs) * ch + 18, e))
    yb = y0 + len(angs) * ch + 40
    s.append('<text x="%d" y="%d" font-size="12" fill="#222">décalage e du Graal le long du mur (mm) ; '
             'en ordonnée, cap du robot au départ du recul</text>' % (x0, yb))
    s.append('<text x="%d" y="%d" font-size="12" fill="#222">G : centré quel que soit le frottement (≤ 0,5) · '
             'F : centré si μ pied/plaque &lt; 0,36 à 0,41 · X : coincé ou heurt</text>' % (x0, yb + 20))
    s.append("</svg>")
    return "\n".join(s)


def main():
    os.makedirs(OUT, exist_ok=True)
    for name, svg in (("coupe_prise.svg", coupe_prise()), ("carte_capture.svg", carte_capture())):
        with open(os.path.join(OUT, name), "w", encoding="utf-8", newline="\n") as f:
            f.write(svg + "\n")
        print(name)


if __name__ == "__main__":
    main()
