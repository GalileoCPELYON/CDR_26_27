"""Generate mechanical/alimentation/einhell_4511396.SLDPRT: the Einhell Power X-Change
18 V 4.0 Ah battery (item 4511396), reconstructed from product photos.

Run with SolidWorks 2026 open:  python einhell_4511396.py
Change the values of DIM below (measured battery) and run again to regenerate the part.

Frame: origin on the bottom face, centred; X across (width), Y up, Z along the battery,
+Z towards the release button (the end the battery leaves the tool by), -Z the contact end.

Where the dimensions come from (November 2026, nothing measured yet):
- 162 x 84 x 77 mm in shops is the single packaging (Einhell data sheet 4511396);
- compatible packs sold as identical: 120.7 x 77 x 66.7 mm and 119 x 76 x 64 mm;
- on the near orthographic product view, case length / case height = 1.88 and
  case length / height with the rail = 1.55; lower case / case height = 0.645.
Expected error: about 3 mm on length and height, 1 to 2 mm on width, more on details.
"""
import sys
from swpart import Part, Sketch, app, rounded_area, MECH, volume, bbox
import os

DIM = dict(
    L=120.2,     # case length, without the 0.8 mm rib panel on the contact end
    W=75.4,      # case width, without the two 0.8 mm side grip panels (77 overall)
    H=78.0,      # height at the top of the rail
    Hp=65.0,     # top of the case (plateau)
    Hb=42.0,     # parting line between lower and upper case
    R=9.0,       # vertical corner radius
)
T = 0.8                                   # proud panels and rib grooves
BLACK, RED = (30, 30, 32), (200, 32, 30)


def build(sw):
    L, W, H, Hp, Hb, R = (DIM[k] for k in ("L", "W", "H", "Hp", "Hb", "R"))
    zf, zr, xw = L / 2, -L / 2, W / 2
    p = Part(sw, os.path.join(MECH, "_templates", "Piece.PRTDOT"))
    p.body_color(BLACK)

    # case: rounded outline extruded to the plateau
    s = Sketch(p, "Top Plane")
    s.rect((-xw, 0, zr), (xw, 0, zf), R)
    p.boss(s.end("Esquisse Boitier"), "Boitier", Hp, rounded_area(W, L, R) * Hp, tol=2)

    # bottom edges: 2.5 mm bevels (rounded on the photos)
    c = 2.5
    s = Sketch(p, "Front Plane")
    for sx in (-1, 1):
        s.poly([(sx * xw, 0, 0), (sx * (xw - c), 0, 0), (sx * xw, c, 0)])
    p.cut_through(s.end("Esquisse Chanfreins bas lateraux"), "Chanfreins bas lateraux", c * c * L, tol=150)
    s = Sketch(p, "Right Plane")
    for z, dz in ((zr, c), (zf, -c)):
        s.poly([(0, 0, z), (0, 0, z + dz), (0, c, z)])
    p.cut_through(s.end("Esquisse Chanfreins bas extremites"), "Chanfreins bas extremites", c * c * W, tol=150)

    # parting groove, 0.8 deep and 1.2 high, all round
    pl = p.plane(1, Hb, "Plan Joint")
    s = Sketch(p, pl)
    s.rect((-xw - 8, Hb, zr - 8), (xw + 8, Hb, zf + 8))
    s.rect((-xw + T, Hb, zr + T), (xw - T, Hb, zf - T), R - T)
    p.cut(s.end("Esquisse Joint"), "Joint", 1.2, (rounded_area(W, L, R) - rounded_area(W - 2 * T, L - 2 * T, R - T)) * 1.2, tol=3)

    # bevels on the long top edges (9 across, 4 down)
    s = Sketch(p, "Front Plane")
    for sx in (-1, 1):
        s.poly([(sx * xw, Hp, 0), (sx * (xw - 9), Hp, 0), (sx * xw, Hp - 4, 0)])
    p.cut_through(s.end("Esquisse Chanfreins lateraux"), "Chanfreins lateraux", 2 * 18 * L, tol=900)

    # bevel on the contact end top edge (4 x 4)
    s = Sketch(p, "Right Plane")
    s.poly([(0, Hp, zr), (0, Hp, zr + 4), (0, Hp - 4, zr)])
    p.cut_through(s.end("Esquisse Chanfrein arriere"), "Chanfrein arriere", 8 * W, tol=300)

    # slope at the release end, then the red release button lying on it
    zb, yb = zf - 18.5, Hp - 13
    s = Sketch(p, "Right Plane")
    s.poly([(0, Hp, zf), (0, Hp, zb), (0, yb, zf)])
    p.cut_through(s.end("Esquisse Pente avant"), "Pente avant", 18.5 * 13 / 2 * W, tol=2500)
    pl = p.plane(0, -24, "Plan Bouton")
    s = Sketch(p, pl)
    s.poly([(-24, yb - 0.3, zf), (-24, Hp - 0.3, zb), (-24, Hp + 2, zb), (-24, yb + 2, zf)])
    f = p.boss(s.end("Esquisse Bouton"), "Bouton de deverrouillage", 48, 2.0 * 18.5 * 48, tol=3)
    p.color(f, RED)

    # charge gauge plinth
    pl = p.plane(0, -15, "Plan Jauge")
    s = Sketch(p, pl)
    s.rect((-15, Hp - 0.3, 29), (-15, Hp + 3, 41))
    p.boss(s.end("Esquisse Jauge"), "Jauge", 30, 3 * 12 * 30, tol=3)

    # red latch in front of the rail, sloping down towards the button
    pl = p.plane(0, -11, "Plan Verrou")
    s = Sketch(p, pl)
    s.poly([(-11, Hp - 0.3, 22.5), (-11, Hp - 0.3, 28.5), (-11, Hp + 5, 28.5), (-11, Hp + 11, 22.5)])
    f = p.boss(s.end("Esquisse Verrou"), "Verrou", 22, 6 * (11 + 5) / 2 * 22, tol=3)
    p.color(f, RED)

    # rail: T section (base, undercut neck, lips) from the rear bevel to the latch
    z0, z1 = zr + 4, 22.0
    pl = p.plane(2, z0, "Plan Rail")
    s = Sketch(p, pl)
    yl, yn = Hp + 4, Hp + 7.5
    s.poly([(-19, Hp - 0.3, z0), (19, Hp - 0.3, z0), (19, yl, z0), (16, yl, z0), (16, yn, z0), (19, yn, z0),
            (19, H, z0), (-19, H, z0), (-19, yn, z0), (-16, yn, z0), (-16, yl, z0), (-19, yl, z0)])
    area = 38 * 4 + 32 * 3.5 + 38 * (H - yn)
    p.boss(s.end("Esquisse Rail"), "Rail", z1 - z0, area * (z1 - z0), tol=5)

    # five contact slots, open towards the contact end
    s = Sketch(p, pl)
    for cx in (-14, -7, 0, 7, 14):
        s.rect((cx - 1.3, Hp + 4.5, z0), (cx + 1.3, H + 1, z0))
    p.cut(s.end("Esquisse Contacts"), "Contacts", 26, 5 * 2.6 * (H - Hp - 4.5) * 26, tol=5)

    # red grip panels on both long sides, with their grooves
    zs = [-6 + 5.5 * k for k in range(-6, 7)]
    for sx, side in ((1, "gauche"), (-1, "droit")):
        pl = p.plane(0, sx * xw, "Plan Panneau " + side)
        s = Sketch(p, pl)
        s.rect((sx * xw, 2.5, -46), (sx * xw, 25, 34))
        f = p.boss(s.end("Esquisse Panneau " + side), "Panneau " + side, T, T * 22.5 * 80, tol=2)
        p.color(f, RED)
        pl = p.plane(0, sx * (xw + T), "Plan Nervures " + side)
        s = Sketch(p, pl)
        for z in zs:
            s.rect((sx * (xw + T), 3, z - 1.1), (sx * (xw + T), 22, z + 1.1))
        p.cut(s.end("Esquisse Nervures " + side), "Nervures " + side, T, len(zs) * 2.2 * 19 * T, tol=2)

    # contact end: red ribbed panel; release end: ribs in the case
    xs = [5.5 * k for k in range(-4, 5)]
    pl = p.plane(2, zr, "Plan Panneau arriere")
    s = Sketch(p, pl)
    s.rect((-26, 2.5, zr), (26, 28, zr))
    f = p.boss(s.end("Esquisse Panneau arriere"), "Panneau arriere", T, 52 * 25.5 * T, tol=2)
    p.color(f, RED)
    pl = p.plane(2, zr - T, "Plan Nervures arriere")
    s = Sketch(p, pl)
    for x in xs:
        s.rect((x - 1.1, 3, zr - T), (x + 1.1, 25, zr - T))
    p.cut(s.end("Esquisse Nervures arriere"), "Nervures arriere", T, len(xs) * 2.2 * 22 * T, tol=2)
    pl = p.plane(2, zf, "Plan Nervures avant")
    s = Sketch(p, pl)
    for x in xs:
        s.rect((x - 1.1, 4, zf), (x + 1.1, 34, zf))
    p.cut(s.end("Esquisse Nervures avant"), "Nervures avant", T, len(xs) * 2.2 * 30 * T, tol=2)

    p.hide_planes()
    p.props({
        "Auteur": "Galileo CPE Lyon",
        "Matériau": "",
        "Procédé": "Commerce",
        "Référence fournisseur": "Einhell 4511396",
        "Description": "Batterie Einhell Power X-Change 18 V 4,0 Ah, reconstituée d'après photos "
                       "(source/einhell_4511396.py) : environ 3 mm près, à recaler sur une batterie mesurée",
    })
    return p


if __name__ == "__main__":
    sw = app()
    part = build(sw)
    for name, dv in part.log:
        print("%-28s %+10.1f mm3" % (name, dv))
    v, n = volume(part.doc)
    print("volume %.1f cm3, %d corps, boite %s" % (v / 1000, n, [round(c, 2) for c in bbox(part.doc)]))
    if "--no-save" not in sys.argv:
        print(part.save(os.path.join("alimentation", "einhell_4511396.SLDPRT")))
