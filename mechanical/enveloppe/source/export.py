import cadquery as cq, ezdxf, math, re
import enveloppe as E
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.GeomAbs import GeomAbs_Line, GeomAbs_Circle

a, flats = E.build()
a.export("out/enveloppe.step")
s = open("out/enveloppe.step").read().replace("'entretoise_flanc-1'", "'entretoise_flanc'").replace("'creneau_angle-1'", "'creneau_angle'").replace("'enveloppe_joue_avant-1'", "'enveloppe_joue_avant'")
open("out/enveloppe.STEP", "w").write(s); import os; os.remove("out/enveloppe.step")

def edges_at(shape, z):
    sec = cq.Workplane("XY").add(shape.val()).section(z)          # Workplane : faces à la hauteur z
    return [e for e in sec.edges().vals()]

def add_edges(msp, edges, layer):
    for e in edges:
        c = BRepAdaptor_Curve(e.wrapped)
        t = c.GetType()
        if t == GeomAbs_Line:
            p0, p1 = e.startPoint(), e.endPoint()
            msp.add_line((p0.x, p0.y), (p1.x, p1.y), dxfattribs={"layer": layer})
        elif t == GeomAbs_Circle and abs(c.Circle().Axis().Direction().Z()) > 0.99:
            ci = c.Circle(); ctr = ci.Location(); r = ci.Radius()
            if e.IsClosed():
                msp.add_circle((ctr.X(), ctr.Y()), r, dxfattribs={"layer": layer})
            else:
                p0, p1 = e.startPoint(), e.endPoint()
                a0 = math.degrees(math.atan2(p0.y - ctr.Y(), p0.x - ctr.X()))
                a1 = math.degrees(math.atan2(p1.y - ctr.Y(), p1.x - ctr.X()))
                if ci.Axis().Direction().Z() < 0: a0, a1 = a1, a0
                msp.add_arc((ctr.X(), ctr.Y()), r, a0, a1, dxfattribs={"layer": layer})
        else:
            d = GCPnts_QuasiUniformDeflection(c, 0.02)
            pts = [(d.Value(i).X(), d.Value(i).Y()) for i in range(1, d.NbPoints() + 1)]
            msp.add_lwpolyline(pts, dxfattribs={"layer": layer})

def sig(e):
    b = e.BoundingBox(); return (round(b.xmin, 2), round(b.ymin, 2), round(b.xmax, 2), round(b.ymax, 2), round(e.Length(), 2))

E.GRAVURE = False
_, lisses = E.build()
E.GRAVURE = True
for nom, p in flats.items():
    sh = p.val()
    coupe = edges_at(p, 0.2)            # sous les fraisures : diamètres de perçage
    s1 = {sig(e) for e in edges_at(lisses[nom], E.T - 0.2)}
    grav = [e for e in edges_at(p, E.T - 0.2) if sig(e) not in s1]
    doc = ezdxf.new("R2010", setup=True); doc.units = ezdxf.units.MM
    doc.layers.add("DECOUPE", color=1); doc.layers.add("GRAVURE", color=5)
    msp = doc.modelspace()
    add_edges(msp, coupe, "DECOUPE"); add_edges(msp, grav, "GRAVURE")
    doc.saveas(f"out/dxf/enveloppe_{nom}.dxf")
    bb = sh.BoundingBox()
    print(nom, f"{bb.xlen:.1f} x {bb.ylen:.1f}", "découpe", len(coupe), "gravure", len(grav), f"aire {sh.Volume()/E.T/1e4:.1f} dm2")

imp = {"entretoise_flanc": E.entretoise(), "coin_arriere_gauche": E.coin(1, False), "coin_arriere_droit": E.coin(-1, False),
       "coin_avant_gauche": E.coin(1, True), "coin_avant_droit": E.coin(-1, True),
       "creneaux_flanc": E.creneaux(E.FL_Z1 - E.FL_Z0, E.CREN_EP_F, list(E.VIS_CREN_F[1])),
       "creneaux_dos": E.creneaux(E.COIN_DX, E.CREN_EP_D, list(E.VIS_CREN_D[1])),
       "creneau_angle": E.creneau_angle(), "anneau_led": E.anneau_led(),
       "cadre_ecran": E.cadre_ecran(), "puits_bau": E.puits_bau(), "mat_base": E.mat_base(), "mat_chapeau": E.mat_chapeau()}
for n, w in imp.items():
    cq.exporters.export(w, f"out/stl/{n}.stl", tolerance=0.02, angularTolerance=0.1)
    print(n, f"{w.val().Volume()/1000:.1f} cm3")
