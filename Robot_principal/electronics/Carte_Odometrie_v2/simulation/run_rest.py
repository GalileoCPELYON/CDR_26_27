"""Campagne : freinage (regen), batterie inversee, buck (Vin / charge / echelons / ligne), USB seul, VBAT_SENSE, LDO, D6."""
import json, math, os, re, subprocess, itertools
import numpy as np
from common import run, integ
os.makedirs('raw', exist_ok=True)
R = {}

# ---------------- 1. batterie inversee (avec / sans C44) ----------------
rev = []
for var, inc in [('sans C44 (avant)', 'entree_sansC44.inc'), ('avec C44 10 nF', 'entree.inc')]:
    tpl = open('hotplug.cir.tpl').read().replace('.include entree.inc', '.include ' + inc)
    open('raw/hp_var.cir.tpl', 'w').write(tpl)
    for v in [-12, -18, -24, -28, -32]:
        p = dict(CASE=f'inverse {v}', VBAT=v, LCAB='1.5u', ESR1=0.25, RSRC=0.02, MKS='', TSTOP='1m')
        t, Y, _ = run('raw/hp_var.cir.tpl', p, 'raw/rev')
        vb, vv, iin, id6, itv, vgs, ptv = Y.T
        rev.append(dict(variante=var, vbat=v, Vbatt_min=float(vb.min()), Vgs_min=float(vgs.min()), Iin_max=float(abs(iin).max())))
    for v in [12, 24, 32]:
        p = dict(CASE=f'direct {v}', VBAT=v, LCAB='1.5u', ESR1=0.25, RSRC=0.02, MKS='', TSTOP='5m')
        t, Y, _ = run('raw/hp_var.cir.tpl', p, 'raw/rev')
        vgs = Y[:, 5]; k = np.where(vgs < -8)[0]
        rev.append(dict(variante=var, vbat=v, t_conduction_ms=float((t[k[0]]-20e-6)*1e3) if len(k) else None, Vgs_min=float(vgs.min())))
R['inverse'] = rev

# ---------------- 2. freinage moteur (regen) ----------------
UP = {'buck amont (n\'absorbe pas)': 'Rsrc src s1 20m\nDup s1 a DIDEAL',
      'batterie directe (absorbe)': 'Rsrc src a 20m'}
reg = []
for (up, upn), (ireg, treg) in itertools.product(UP.items(), [(0.5, 20e-3), (1, 20e-3), (2, 20e-3), (4, 20e-3), (2, 100e-3)]):
    tend = 1.01e-3 + treg
    p = dict(CASE=f'{up} I={ireg} T={treg}', UPSTREAM=upn, IREG=ireg, TREG=treg, TEND=f'{tend}', TEND2=f'{tend+1e-5}', TSTOP=f'{tend+5e-3}')
    t, Y, _ = run('regen.cir.tpl', p, 'raw/regen')
    vb, vv, itv, ptv, vgs = Y.T
    r = dict(amont=up, I_frein=ireg, duree_ms=treg*1e3, Vmax_batt=float(vb.max()), Vmax_buckvin=float(vv.max()),
             Ipk_TVS=float(abs(itv).max()), E_TVS_mJ=1e3*integ(t, abs(ptv)), P_TVS_moy_W=integ(t, abs(ptv))/treg)
    reg.append(r)
    if up.startswith('buck') and ireg == 2 and treg == 20e-3: np.save('raw/wf_regen.npy', np.column_stack([t, Y]))
R['freinage'] = reg

# ---------------- 3. buck ----------------
gm, Ri, k, fc, Ce = 200e-6, 0.25, 0.8/5, 60e3, 34e-6
RC = 2*math.pi*fc*Ce*Ri/(gm*k); CC = 1/(2*math.pi*RC*fc/5); CP = 1/(2*math.pi*RC*500e3)
def caps(lst):
    return ''.join(f'Co{i} out nco{i} {c}\nRco{i} nco{i} 0 {e}\n' for i, (c, e) in enumerate(lst))
COUT = {'carte': [('10u', '3m'), ('10u', '3m'), ('5u', '4m')] + [('100n', '10m')]*4,
        'carte_pire': [('7u', '3m'), ('7u', '3m'), ('3.5u', '4m')] + [('100n', '10m')]*4,
        'eval_Diodes': [('17u', '3m'), ('17u', '3m')]}
def buck(name, vin=24, ilo=0.3, ihi=1.3, cout='carte', vin2=None, tline=1.0e-3, tstop='1.6m', keep=False):
    vin2 = vin if vin2 is None else vin2
    p = dict(CASE=name, VIN=vin, VIN2=vin2, TLINE=f'{tline}', TLINE2=f'{tline+20e-6}', ILO=ilo, IHI=ihi, COUT=caps(COUT[cout]), COUTDESC=cout,
             RC=f'{RC:.0f}', CC=f'{CC:.4g}', CP=f'{CP:.4g}', TSTOP=tstop)
    t, Y, _ = run('buck.cir.tpl', p, 'raw/bk')
    vo, il, vi, id6 = Y.T
    pre = (t > 0.8e-3) & (t < 1.0e-3); post = (t > 1.0e-3) & (t < 1.35e-3); back = (t > 1.4e-3) & (t < 1.6e-3)
    r = dict(cas=name, Vin=vin, Vout=float(vo[pre].mean()), ondulation_mVpp=1e3*float(np.ptp(vo[(t > 0.9e-3) & (t < 1.0e-3)])),
             creux_mV=1e3*float(vo[pre].mean()-vo[post].min()), pic_mV=1e3*float(vo[back].max()-vo[pre].mean()),
             IL_pp=float(np.ptp(il[(t > 0.9e-3) & (t < 1.0e-3)])), ID6_moy=float(id6[pre].mean()), Vout_post=float(vo[(t > 1.3e-3) & (t < 1.4e-3)].mean()))
    if keep: np.save(f'raw/wf_{keep}.npy', np.column_stack([t, Y]))
    return r
bk = []
for vin in [6, 7, 8, 12, 18, 24, 28, 32]:
    bk.append(buck(f'Vin={vin} V, charge 1 A', vin=vin, ilo=1.0, ihi=1.0))
for (ilo, ihi) in [(0.1, 1.1), (0.3, 1.3), (1.0, 2.0)]:
    for c in ['carte', 'carte_pire', 'eval_Diodes']:
        bk.append(buck(f'echelon {ilo}->{ihi} A, Cout {c}', ilo=ilo, ihi=ihi, cout=c, keep=(f'step_{c}_{ilo}' if ilo == 0.3 else False)))
bk.append(buck('ligne 24->12 V a 1 A', vin=24, vin2=12, ilo=1.0, ihi=1.0, keep='line'))
bk.append(buck('ligne 24->32 V a 1 A', vin=24, vin2=32, ilo=1.0, ihi=1.0))
R['buck'] = bk

# ---------------- 4. USB seul ----------------
TOPO = {'avant (sans D6)': 'Rlink uin bp 1m', 'apres (D6 B5819WS)': 'D6 bp uin B5819WS'}
usb = []
for (tn, tv), vbus, rm, rx in itertools.product(TOPO.items(), [4.75, 5.0, 5.25], [('1G', 'MKS absents'), ('40', 'MKS 2x50 mA'), ('13', 'MKS 2x150 mA')], [('1G', 'bus 24 V isole'), ('40', 'bus 24 V charge 100 mA')]):
    d = open('usb.cir.tpl').read()
    for kk, vv in dict(CASE=tn, VBUS=vbus, RUSB=0.25, ILDO='85m', RENC='1G', TOPO=tv, RMKS=rm[0], REXT=rx[0]).items(): d = d.replace('{'+kk+'}', str(vv))
    open('raw/usb.cir', 'w').write(d)
    o = subprocess.run(['ngspice', '-b', 'raw/usb.cir'], capture_output=True, text=True).stdout
    g = lambda n: float(re.search(r'^%s\s+=\s+([-\d.e+]+)' % re.escape(n), o, re.M).group(1))
    usb.append(dict(topologie=tn, VBUS=vbus, mks=rm[1], bus=rx[1], V5=g('v(p5)'), Vbatt=g('v(bp)'), Vbus24=g('v(vin_ext)'), I_usb_mA=1e3*g('ibus')))
R['usb'] = usb

# ---------------- 5. VBAT_SENSE (Monte Carlo) ----------------
rng = np.random.default_rng(1)
N = 20000
r2 = 100e3*(1+rng.uniform(-0.01, 0.01, N)); r3 = 10e3*(1+rng.uniform(-0.01, 0.01, N))
vref = 3.3*(1+rng.uniform(-0.015, 0.015, N))   # VDDA = +3V3 de l'AMS1117 (+-1.5 %)
inl = rng.uniform(-3, 3, N)                      # erreur ADC +-3 LSB (12 bits)
vs = []
for vin in [18, 22, 24, 26, 28, 32, 36]:
    vadc = vin*r3/(r2+r3)
    code = np.clip(np.round(vadc/vref*4095 + inl), 0, 4095)
    est = code/4095*3.3*11.0                       # firmware : Vref nominale 3.3 V, rapport 11
    err = est - vin
    vrefint = 1+rng.uniform(-0.003, 0.003, N)          # VDDA mesure via VREFINT + VREFINT_CAL (erreur residuelle ~0.3 %)
    est2 = code/4095*(vref*vrefint)*11.0
    err2 = est2 - vin
    vs.append(dict(Vbat=vin, V_ADC_nom=vin/11, erreur_moy_V=float(err.mean()), erreur_3sigma_V=float(3*err.std()), erreur_max_V=float(abs(err).max()),
                   vrefint_3sigma_V=float(3*err2.std()), vrefint_max_V=float(abs(err2).max())))
tau = (100e3*10e3/110e3)*100e-9
R['vbat_sense'] = dict(points=vs, tau_ms=tau*1e3, note='source equivalente 9.1 kohm : C3 100 nF fournit la charge pour l echantillonnage ADC (OK)')

# ---------------- 6. LDO AMS1117 : marge et dissipation ----------------
def vdrop(i):  # dropout typique datasheet AMS1117 (~1.0 V a faible courant -> 1.1 V a 0.8 A)
    return 1.0 + 0.125*i
ldo = []
for src, vin in [('buck 5.0 V', 5.0), ('USB seul ~4.6 V', 4.6), ('USB 4.75 V - D3', 4.75-0.40)]:
    for i in [0.05, 0.1, 0.15, 0.2, 0.3]:
        p = (vin-3.3)*i
        ldo.append(dict(source=src, Vin=vin, I_A=i, marge_V=round(vin-3.3-vdrop(i), 3), P_W=round(p, 3), dT_C=round(p*90, 1)))
R['ldo'] = ldo

# ---------------- 7. D6 : dissipation ----------------
def vf(i):
    Is, n, Rs, Vt = 2e-6, 1.3, 0.1, 0.02585
    return n*Vt*math.log(i/Is+1) + i*Rs
d6 = []
for vin in [12, 18, 24, 32]:
    for i5 in [0.3, 0.6, 1.0, 1.5, 2.0]:
        iin = 5*i5/0.88/vin
        p = vf(iin)*iin
        d6.append(dict(Vin=vin, I5V_A=i5, Iin_A=round(iin, 3), Vf=round(vf(iin), 3), P_mW=round(1e3*p, 1), dT_C=round(p*400, 1)))
R['d6'] = d6

json.dump(R, open('res_rest.json', 'w'), indent=1, ensure_ascii=False)
print('ok')
