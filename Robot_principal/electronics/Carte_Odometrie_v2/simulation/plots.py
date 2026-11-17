import json, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
C = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4']
INK, MUTE = '#1f1f1e', '#6b6a63'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#c9c8c0', 'axes.labelcolor': INK, 'xtick.color': MUTE, 'ytick.color': MUTE,
                     'axes.grid': True, 'grid.color': '#e6e5df', 'grid.linewidth': 0.6, 'axes.spines.top': False, 'axes.spines.right': False,
                     'lines.linewidth': 2, 'legend.frameon': False, 'axes.titlelocation': 'left', 'axes.titlecolor': INK, 'axes.titlesize': 10})
G = json.load(open('res_hotplug_grid.json')); X = json.load(open('res_hotplug_extra.json')); R = json.load(open('res_rest.json'))
VIN = [12, 18, 24, 28, 32]; LC = ['0.3u', '1u', '2u', '4u']; ESR = [0.05, 0.1, 0.25, 0.5, 1e6]
def g(v, l, e, k): return [r for r in G if r['vbat'] == v and r['lcab'] == l and r['esr'] == e][0][k]

# ---- fig1 : branchement a chaud, cartes de Vmax
fig, ax = plt.subplots(1, 3, figsize=(13, 4))
for a, (e, ttl) in zip(ax[:2], [(0.25, 'C1 actuel (ESR 0,25 Ω)'), (1e6, 'C1 absent / déconnecté')]):
    M = np.array([[g(v, l, e, 'Vmax_batt') for l in LC] for v in VIN])
    im = a.imshow(M, cmap='Blues', vmin=10, vmax=50, aspect='auto')
    a.set_xticks(range(4), ['0,3 µH', '1 µH', '2 µH', '4 µH']); a.set_yticks(range(5), [f'{v} V' for v in VIN]); a.grid(False)
    for i in range(5):
        for j in range(4):
            val = M[i, j]; a.text(j, i, f'{val:.1f}', ha='center', va='center', fontsize=8, color='white' if val > 32 else INK, fontweight='bold' if val > 32 else None)
    a.set_title(f'Vmax +BATT (V) — {ttl}'); a.set_xlabel('inductance du câble'); a.set_ylabel('tension batterie')
a = ax[2]
for i, (v, l) in enumerate([(24, '1u'), (24, '4u'), (32, '1u'), (32, '4u')]):
    a.plot(range(5), [g(v, l, e, 'Vmax_batt') for e in ESR], marker='o', ms=4, color=C[i], label=f'{v} V, câble {l.replace("u", " µH")}')
a.axhline(32, color=MUTE, ls='--', lw=1); a.text(4, 32.7, 'VIN max AP63205 (32 V)', ha='right', fontsize=8, color=MUTE)
a.set_xticks(range(5), ['0,05', '0,1', '0,25\n(actuel)', '0,5', 'sans C1']); a.set_xlabel('ESR de C1 (Ω)'); a.set_ylabel('Vmax +BATT (V)')
a.set_title('Influence de l’ESR de C1'); a.legend(fontsize=7)
fig.tight_layout(); fig.savefig('fig1_branchement_carte.png', dpi=140)

# ---- fig2 : formes d'onde branchement
fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
for i, (n, lab) in enumerate([('wf_nom', '24 V, C1 actuel'), ('wf_lowesr', '24 V, C1 low-ESR 0,05 Ω'), ('wf_noC1', '24 V, sans C1'), ('wf_worst', '32 V, câble 4 µH, sans C1')]):
    D = np.load(f'raw/{n}.npy'); t = (D[:, 0]-20e-6)*1e6; Y = D[:, 1:]; m = (t > -5) & (t < 120)
    ax[0].plot(t[m], Y[m, 0], color=C[i], label=lab); ax[1].plot(t[m], Y[m, 1], color=C[i]); ax[2].plot(t[m], Y[m, 3], color=C[i])
ax[0].axhline(32, color=MUTE, ls='--', lw=1); ax[1].axhline(32, color=MUTE, ls='--', lw=1)
ax[0].set_ylabel('+BATT (V)'); ax[1].set_ylabel('BUCK_VIN (V)'); ax[2].set_ylabel('courant D6 (A)'); ax[2].set_xlabel('temps après contact J1 (µs)')
ax[0].set_title('Branchement à chaud — source 24/32 V, 20 mΩ, câble 1,5 µH (sauf pire cas)'); ax[0].legend(fontsize=7, ncol=2)
fig.tight_layout(); fig.savefig('fig2_branchement_formes.png', dpi=140)

# ---- fig3 : freinage
reg = R['freinage']
fig, ax = plt.subplots(1, 2, figsize=(12, 4))
for i, up in enumerate(sorted({r['amont'] for r in reg})):
    rr = [r for r in reg if r['amont'] == up and r['duree_ms'] == 20]
    ax[0].plot([r['I_frein'] for r in rr], [r['Vmax_batt'] for r in rr], marker='o', color=C[i], label=up)
ax[0].axhline(32, color=MUTE, ls='--', lw=1); ax[0].text(4, 32.7, '32 V', ha='right', fontsize=8, color=MUTE)
ax[0].set_xlabel('courant renvoyé par les MKS (A), 20 ms'); ax[0].set_ylabel('Vmax +BATT (V)'); ax[0].legend(fontsize=8); ax[0].set_title('Freinage moteur : montée de +BATT')
D = np.load('raw/wf_regen.npy'); t = D[:, 0]*1e3; Y = D[:, 1:]
ax[1].plot(t, Y[:, 0], color=C[0], label='+BATT'); ax[1].plot(t, Y[:, 1], color=C[1], label='BUCK_VIN')
a2 = ax[1]; a2.set_xlabel('t (ms)'); a2.set_ylabel('V'); a2.legend(fontsize=8); a2.set_title('2 A pendant 20 ms, amont non absorbant')
fig.tight_layout(); fig.savefig('fig3_freinage.png', dpi=140)

# ---- fig4 : buck
bk = R['buck']; vs = [r for r in bk if r['cas'].startswith('Vin=')]
fig, ax = plt.subplots(1, 3, figsize=(14, 4))
ax[0].plot([r['Vin'] for r in vs], [r['Vout'] for r in vs], marker='o', color=C[0]); ax[0].axhline(4.75, color=MUTE, ls='--', lw=1)
ax[0].text(32, 4.77, 'limite basse encodeurs E6B2 (4,75 V)', ha='right', fontsize=8, color=MUTE)
ax[0].set_xlabel('+BATT (V)'); ax[0].set_ylabel('+5V à 1 A (V)'); ax[0].set_title('Régulation en fonction de la batterie (D6 incluse)')
ax[1].plot([r['Vin'] for r in vs], [r['ondulation_mVpp'] for r in vs], marker='o', color=C[1]); ax[1].set_xlabel('+BATT (V)'); ax[1].set_ylabel('mV crête-crête'); ax[1].set_title('Ondulation +5V à 1 A')
for i, c in enumerate(['carte', 'carte_pire', 'eval_Diodes']):
    D = np.load(f'raw/wf_step_{c}_0.3.npy'); t = D[:, 0]; y = D[:, 1]; m = (t > 0.97e-3) & (t < 1.55e-3)
    ax[2].plot(t[m]*1e3, y[m], color=C[i], lw=1.3, label={'carte': 'capas carte', 'carte_pire': 'capas carte pire cas', 'eval_Diodes': 'carte d’éval Diodes'}[c])
ax[2].set_xlabel('t (ms)'); ax[2].set_ylabel('+5V (V)'); ax[2].set_title('Échelon 0,3 → 1,3 → 0,3 A'); ax[2].legend(fontsize=7)
fig.tight_layout(); fig.savefig('fig4_buck.png', dpi=140)

# ---- fig5 : USB
us = [r for r in R['usb'] if r['VBUS'] == 5.0]
labs = ['MKS absents', 'MKS 2x50 mA', 'MKS 2x150 mA']
fig, ax = plt.subplots(figsize=(9, 4)); x = np.arange(3); w = 0.2
series = [('avant (sans D6)', 'bus 24 V isole', 'avant, bus 24 V isolé'), ('avant (sans D6)', 'bus 24 V charge 100 mA', 'avant, bus 24 V chargé'),
          ('apres (D6 B5819WS)', 'bus 24 V isole', 'après correction, bus isolé'), ('apres (D6 B5819WS)', 'bus 24 V charge 100 mA', 'après correction, bus chargé')]
for j, (tp, bus, lab) in enumerate(series):
    v = [[r for r in us if r['topologie'] == tp and r['bus'] == bus and r['mks'] == m][0]['I_usb_mA'] for m in labs]
    ax.bar(x+(j-1.5)*w, v, w-0.02, color=C[j], label=lab)
    for xi, vi in zip(x+(j-1.5)*w, v): ax.text(xi, vi+8, f'{vi:.0f}', ha='center', fontsize=7, color=INK)
ax.axhline(500, color=MUTE, ls='--', lw=1); ax.text(2.5, 510, 'limite USB 2.0 (500 mA)', ha='right', fontsize=8, color=MUTE)
ax.set_ylim(0, 640); ax.set_xticks(x, labs); ax.set_ylabel('courant tiré sur l’USB (mA)'); ax.legend(fontsize=7, loc='upper left')
ax.set_title('USB seul (VBUS 5 V) : réalimentation de +BATT avant / après D6')
fig.tight_layout(); fig.savefig('fig5_usb.png', dpi=140)

# ---- fig6 : D6 et VBAT_SENSE
fig, ax = plt.subplots(1, 2, figsize=(12, 4))
for i, v in enumerate([12, 18, 24, 32]):
    rr = [r for r in R['d6'] if r['Vin'] == v]
    ax[0].plot([r['I5V_A'] for r in rr], [r['P_mW'] for r in rr], marker='o', color=C[i], label=f'+BATT = {v} V')
ax[0].axhline(250, color=MUTE, ls='--', lw=1); ax[0].text(2.0, 255, 'Pd max B5819WS (250 mW à 25 °C)', ha='right', fontsize=8, color=MUTE)
ax[0].set_xlabel('courant tiré sur +5V (A)'); ax[0].set_ylabel('dissipation D6 (mW)'); ax[0].legend(fontsize=8); ax[0].set_title('D6 : dissipation (rendement buck 88 %)')
vs = R['vbat_sense']['points']
xv = np.array([p['Vbat'] for p in vs])
ax[1].errorbar(xv-0.3, [p['erreur_moy_V'] for p in vs], yerr=[p['erreur_3sigma_V'] for p in vs], fmt='o', color=C[0], capsize=3, label='VDDA supposé = 3,3 V')
ax[1].errorbar(xv+0.3, [0]*len(vs), yerr=[p['vrefint_3sigma_V'] for p in vs], fmt='o', color=C[1], capsize=3, label='VDDA mesuré via VREFINT')
ax[1].axhline(0, color=MUTE, lw=1); ax[1].set_xlabel('tension batterie (V)'); ax[1].set_ylabel('erreur de mesure ±3σ (V)'); ax[1].legend(fontsize=8)
ax[1].set_title('VBAT_SENSE : R 1 %, VDDA ±1,5 %, ADC ±3 LSB')
fig.tight_layout(); fig.savefig('fig6_d6_vbat.png', dpi=140)
print('figs ok')

# ---- fig7 : batterie inversee / C44
inv = R['inverse']
fig, ax = plt.subplots(1, 2, figsize=(12, 4))
for i, var in enumerate(['sans C44 (avant)', 'avec C44 10 nF']):
    rr = [r for r in inv if r['variante'] == var and r['vbat'] < 0]
    ax[0].plot([-r['vbat'] for r in rr], [r['Vbatt_min'] for r in rr], marker='o', color=C[i], label=var)
    rr = [r for r in inv if r['variante'] == var and r['vbat'] > 0]
    ax[1].plot([r['vbat'] for r in rr], [r['t_conduction_ms'] for r in rr], marker='o', color=C[i], label=var)
ax[0].set_xlabel('batterie branchée à l’envers (V)'); ax[0].set_ylabel('+BATT minimum (V)'); ax[0].legend(fontsize=8)
ax[0].set_title('Inversion : tension négative transmise à +BATT (Q1 rallumé par effet Miller)')
ax[1].set_xlabel('batterie (V)'); ax[1].set_ylabel('ms'); ax[1].legend(fontsize=8); ax[1].set_title('Branchement normal : délai avant Q1 pleinement passant')
fig.tight_layout(); fig.savefig('fig7_inversion.png', dpi=140)
print('fig7 ok')
