"""Carte de capture du Graal C contre la bordure ouest (vue de dessus, quasi statique).

    python capture_graal_c.py [écart_du_Graal_au_mur_mm] [--json]

Le robot recule au cap th (−5 à +5°) jusqu'à ce qu'un levier arrière commute (ADR-065), puis
pivote sur ce levier jusqu'au cap 0. Le Graal, dos à la bordure (ou à `écart` mm), décalé de e
le long du mur par rapport au centre final du robot, est poussé par l'entonnoir en V de la
plaque. Pour chaque (e, th) : premiers contacts, recentrage, coincement, position finale, jeux
aux pièces du monte-Graal, puis classement :

- G (garanti) : centré pour tout frottement jusqu'à 0,5 (angle de contact α, μ_adm = tan(45° − α/2)) ;
- F (dépend du frottement) : centré si μ < μ_adm (0,15 ≤ μ_adm < 0,5) : ruban PTFE sur le Graal ;
- X (impossible) : collision, coincement ou Graal pas centré à ±2,6 mm.

Modèle : plan seul, pas de dynamique ni de basculement ; contacts par séparation d'axes
(SAT) sur des polygones convexes ; le Graal glisse sur la bordure sans frottement ; l'ordre des
contacts et les jeux sont exacts à 0,25 mm près (pas du recul). Repère ROBOT (mm) : X gauche,
Z avant ; monde : s le long de la bordure, n vers la table (bordure en n = 0).
Résultats et lecture : `mechanical/ascenseur_graal.md` § 14.4.
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cotes_graal_c import (Z_DOS, GR_X, PIED_B, SOCLE_B, PAROI_X, PAROI_B, COUPE, COUPE_Z, TABLETTE, BRAS,  # noqa: E402
                           SEMELLE, OREILLE, MACHOIRE, X_AX, COL_Z)

# ---------------- robot (MESURÉ dans ROBOT et chassis_base, décembre 2026) ----------------
Z_PLATE_EDGE = -109.33           # bord arrière de la plaque
V = dict(mouth=73.0, throat=34.0, z_throat=-70.33, z_bottom=-59.35)   # fonction `Entonnoir du Graal`
LEVER = {+1: (145.0, -111.13), -1: (-145.0, -110.13)}   # galets des leviers arrière (gauche, droit)
LEVER_TRIGGER = 1.0             # enfoncement à la commutation [hypothèse]
DOS = Z_DOS                     # plan extérieur du dos
DOS_SLOT = 73.0                 # `Passage du Graal` du dos, jusqu'à Y 172
CRADLE = 17.0, 78.0, 55.0       # semelles des berceaux moteur : |X| 17 à 78, |Z| < 55, Y 7,5 à 12,5
# ---------------- Graal C (repère Graal : s latéral, b profondeur depuis le dos) ----------------
G = dict(w=2 * GR_X, foot_b=PIED_B, body_b=SOCLE_B, wall_w=2 * PAROI_X, wall_b=PAROI_B,
         cup_r=max(r for r, _ in COUPE), cup_b=COUPE_Z - Z_DOS)
ROOF_NOTCH = 25.0               # encoche du toit : X ±25


def box(x0, z0, x1, z1):
    return [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]


# pièces du monte-Graal en position basse, vues de dessus
TAB = box(TABLETTE[0], TABLETTE[4], TABLETTE[1], TABLETTE[5])          # Y 104 à 112
ARM = box(BRAS[0], BRAS[4], BRAS[1], BRAS[5])
BRACKET = box(SEMELLE[0], SEMELLE[4], MACHOIRE[1], OREILLE[5])         # semelle, chariot, oreille, mâchoire
COLUMN = box(X_AX - 10, COL_Z - 10, X_AX + 10, COL_Z + 10)
CRADLE_L = box(CRADLE[0], -CRADLE[2], CRADLE[1], CRADLE[2])
CRADLE_R = box(-CRADLE[1], -CRADLE[2], -CRADLE[0], CRADLE[2])


def plate_pieces():
    m, t, zt, zb, ze = V['mouth'], V['throat'], V['z_throat'], V['z_bottom'], Z_PLATE_EDGE
    P = []
    for sg in (1, -1):
        P.append(('flanc', sg, [(sg*m, ze), (sg*300, ze), (sg*300, zt), (sg*t, zt)]))
        P.append(('gorge', sg, [(sg*t, zt), (sg*300, zt), (sg*300, 200), (sg*t, 200)]))
    P.append(('fond', 0, [(-t, zb), (t, zb), (t, 200), (-t, 200)]))
    # bord arrière hors de la bouche
    for sg in (1, -1):
        P.append(('bord', sg, [(sg*m, ze), (sg*300, ze), (sg*300, ze+0.5), (sg*m, ze+0.5)]))
    return P
PLATE = plate_pieces()

def ccw(poly):
    a = 0
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % len(poly)]
        a += x1*y2 - x2*y1
    return poly if a > 0 else poly[::-1]

def sat_depth(A, B):
    """Profondeur de pénétration minimale (>0 si recouvrement) et normale (de A vers B)."""
    best = (1e9, None)
    for P in (A, B):
        n = len(P)
        for i in range(n):
            x1, y1 = P[i]; x2, y2 = P[(i+1) % n]
            nx, ny = y2-y1, -(x2-x1); L = math.hypot(nx, ny)
            if L == 0: continue
            nx /= L; ny /= L
            pa = [x*nx+y*ny for x, y in A]; pb = [x*nx+y*ny for x, y in B]
            o = min(max(pa), max(pb)) - max(min(pa), min(pb))
            if o <= 0: return (o, (nx, ny))
            if o < best[0]: best = (o, (nx, ny))
    return best

def gap(A, B):
    """Distance de séparation approchée (SAT, < 0 si recouvrement)."""
    best = -1e9
    for P in (A, B):
        n = len(P)
        for i in range(n):
            x1, y1 = P[i]; x2, y2 = P[(i+1) % n]
            nx, ny = y2-y1, -(x2-x1); L = math.hypot(nx, ny)
            if L == 0: continue
            nx /= L; ny /= L
            pa = [x*nx+y*ny for x, y in A]; pb = [x*nx+y*ny for x, y in B]
            sep = max(min(pa) - max(pb), min(pb) - max(pa))
            best = max(best, sep)
    return best

class Pose:
    def __init__(s, sr, nr, th): s.sr, s.nr, s.th = sr, nr, th
    def to_world(s, X, Z):
        c, si = math.cos(s.th), math.sin(s.th)
        return (s.sr + X*c - Z*si, s.nr + X*si + Z*c)
    def to_robot(s, sw, nw):
        c, si = math.cos(s.th), math.sin(s.th)
        ds, dn = sw - s.sr, nw - s.nr
        return (ds*c + dn*si, -ds*si + dn*c)

def graal_poly(g, ng, b0, b1, w):
    return [(g-w/2, ng+b0), (g+w/2, ng+b0), (g+w/2, ng+b1), (g-w/2, ng+b1)]

def rob(pose, poly_world):
    return ccw([pose.to_robot(*p) for p in poly_world])

def docking_path(th0, step=0.25):
    """Recul en ligne droite au cap th0, puis pivot sur le premier galet jusqu'au cap 0.
    Retourne la liste des poses (le robot finit galets enfoncés de LEVER_TRIGGER)."""
    poses = []
    sr, nr, th = 0.0, 260.0, th0
    def lever_n(p, k):
        X, Z = LEVER[k]
        return p.to_world(X, Z + LEVER_TRIGGER)[1]
    while True:
        p = Pose(sr, nr, th)
        poses.append(p)
        if min(lever_n(p, 1), lever_n(p, -1)) <= 0: break
        sr += step*math.sin(th); nr -= step*math.cos(th)
    # pivot sur le galet en contact
    k = 1 if lever_n(poses[-1], 1) <= lever_n(poses[-1], -1) else -1
    piv = poses[-1].to_world(LEVER[k][0], LEVER[k][1] + LEVER_TRIGGER)
    dth = math.radians(0.05)
    while abs(th) > 1e-9:
        th = th - math.copysign(min(dth, abs(th)), th)
        X, Z = LEVER[k]; Z += LEVER_TRIGGER
        c, si = math.cos(th), math.sin(th)
        sr = piv[0] - (X*c - Z*si); nr = piv[1] - (X*si + Z*c)
        poses.append(Pose(sr, nr, th))
    return poses

def alpha_world(pose, edge):
    """Angle (deg) entre une arête du robot et la normale à la bordure (axe n)."""
    (x1, z1), (x2, z2) = edge
    a = pose.to_world(x1, z1); b = pose.to_world(x2, z2)
    ds, dn = b[0]-a[0], b[1]-a[1]
    return math.degrees(math.atan2(abs(ds), abs(dn)))

def run(e, th_deg, ng0=0.0, verbose=False):
    th0 = math.radians(th_deg)
    path = docking_path(th0)
    fin = path[-1]
    g = fin.sr + e      # le Graal est posé à e du centre final du robot
    ng = ng0
    contacts = []       # (piece, côté) dans l'ordre
    amax = 0.0
    res = dict(e=e, th=th_deg, events=[])
    minclear = dict(paroi_tablette=1e9, socle_porte=1e9, pied_berceau=1e9, socle_dos=1e9)
    status = 'ok'
    for p in path:
        # 1. pied contre la plaque : pousser le Graal
        for it in range(400):
            foot = rob(p, graal_poly(g, ng, 0, G['foot_b'], G['w']))
            worst = None
            for name, sg, poly in PLATE:
                d, nrm = sat_depth(ccw(poly), foot)
                if d > 1e-6 and (worst is None or d > worst[0]):
                    worst = (d, name, sg, poly)
            if worst is None: break
            d, name, sg, poly = worst
            key = (name, sg)
            if not contacts or contacts[-1] != key:
                contacts.append(key)
            if name in ('flanc', 'gorge', 'fond'):
                if name == 'flanc':
                    amax = max(amax, alpha_world(p, (poly[0], poly[3])))
                # normale de contact (repère robot, de la plaque vers le pied) -> monde
                _, nrm = sat_depth(ccw(poly), foot)
                cx = sum(x for x, _ in foot)/4 - sum(x for x, _ in poly)/len(poly)
                cz = sum(z for _, z in foot)/4 - sum(z for _, z in poly)/len(poly)
                if nrm[0]*cx + nrm[1]*cz < 0: nrm = (-nrm[0], -nrm[1])
                c, si = math.cos(p.th), math.sin(p.th)
                ds, dn = nrm[0]*c - nrm[1]*si, nrm[0]*si + nrm[1]*c
                step = min(d, 0.2) + 0.01
                if ng + dn*step < 0:
                    # le Graal glisse sur la bordure : seule la composante latérale agit
                    if abs(ds) < 0.05:
                        status = 'coincé contre la bordure'; break
                    g += math.copysign(min(step / abs(ds), 1.0), ds)
                    ng = 0.0
                else:
                    g += ds*step; ng += dn*step
            else:
                status = 'bute sur le bord de la plaque'
                break
        if status != 'ok': break
        if abs(g - fin.sr) > 200: status = 'perdu'; break
        # 2. contrôles de collision aux autres hauteurs
        wall = rob(p, graal_poly(g, ng, 0, G['wall_b'], G['wall_w']))
        for part in (TAB, ARM):
            minclear['paroi_tablette'] = min(minclear['paroi_tablette'], gap(ccw(part), wall))
        body = rob(p, graal_poly(g, ng, 0, G['body_b'], G['w']))
        for part in (BRACKET, COLUMN):
            minclear['socle_porte'] = min(minclear['socle_porte'], gap(ccw(part), body))
        foot = rob(p, graal_poly(g, ng, 0, G['foot_b'], G['w']))
        for part in (CRADLE_L, CRADLE_R):
            minclear['pied_berceau'] = min(minclear['pied_berceau'], gap(ccw(part), foot))
        # fente du dos (±73) : le socle traverse le plan du dos
        for sg in (1, -1):
            dosm = [(sg*DOS_SLOT, DOS), (sg*300, DOS), (sg*300, DOS+3), (sg*DOS_SLOT, DOS+3)]
            minclear['socle_dos'] = min(minclear['socle_dos'], gap(ccw(dosm), body))
    res['contacts'] = ['%s%s' % (n, {1: '+', -1: '-', 0: ''}[s]) for n, s in contacts]
    res['alpha_max'] = round(amax, 1)
    res['g_final'] = round(g - fin.sr, 2)
    res['n_final'] = round(ng, 2)
    for k, v in minclear.items(): res[k] = round(v, 2)
    # classement
    coll = [k for k, v in minclear.items() if v < 0.5]
    if status != 'ok':
        cls = 'impossible'; why = status
    elif coll:
        cls = 'impossible'; why = 'collision ' + ','.join(coll)
    elif abs(res['g_final']) > 2.6:
        cls = 'impossible'; why = 'pas centré'
    else:
        mu = math.tan(math.radians(45 - amax/2)) if amax > 0 else 9.9
        res['mu_adm'] = round(mu, 2)
        if mu >= 0.5: cls, why = 'garanti', ''
        elif mu >= 0.15: cls, why = 'frottement', 'mu < %.2f (alpha %.0f)' % (mu, amax)
        else: cls, why = 'impossible', 'coincement (alpha %.0f)' % amax
    res['classe'] = cls; res['pourquoi'] = why
    # 3. après levée : appui et passages
    if cls != 'impossible':
        res['cg_sur_tablette'] = round(min(abs(-20 - res['g_final']), abs(20 - res['g_final'])), 1)
        res['coupe_encoche'] = round(ROOF_NOTCH - G['cup_r'] - abs(res['g_final']), 1)
    return res

def main():
    offs = [-40, -30, -25, -20, -15, -10, -5, -2, 0, 2, 5, 10, 15, 20, 25, 30, 40]
    angs = [-5, -3, -2, -1, 0, 1, 2, 3, 5]
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    ng0 = float(args[0]) if args else 0.0
    out = [run(e, a, ng0) for a in angs for e in offs]
    if '--json' in sys.argv:
        json.dump(out, open('capture_%g.json' % ng0, 'w'), indent=1, ensure_ascii=False)
    sym = {'garanti': 'G', 'frottement': 'F', 'impossible': 'X'}
    print('Graal à %g mm du mur' % ng0)
    print('cap \\ e   ' + ' '.join('%4d' % e for e in offs))
    for a in angs:
        row = [r for r in out if r['th'] == a]
        print('%5d°    ' % a + ' '.join('%4s' % sym[r['classe']] for r in row))
    print('\nmu admissible')
    for a in angs:
        row = [r for r in out if r['th'] == a]
        print('%5d°    ' % a + ' '.join('%4s' % ('%.2f' % r['mu_adm'] if r.get('mu_adm', 99) < 9 else
                                                  ('  - ' if 'mu_adm' in r else '  X ')) for r in row))
    ok = [r for r in out if r['classe'] != 'impossible']
    print('\ncapturés : %d / %d ; |g final| <= %.2f ; jeux mini : paroi-tablette %.2f, socle-porte-tablette %.2f, '
          'pied-berceaux %.2f, socle-dos %.2f' % (
              len(ok), len(out), max(abs(r['g_final']) for r in ok), min(r['paroi_tablette'] for r in ok),
              min(r['socle_porte'] for r in ok), min(r['pied_berceau'] for r in ok), min(r['socle_dos'] for r in ok)))
    for r in out:
        if r['classe'] == 'impossible':
            print('X', r['e'], r['th'], r['pourquoi'], r['contacts'], 'g', r['g_final'], 'n', r['n_final'])


if __name__ == '__main__':
    main()
