# Simulations SPICE — carte odométrie v2 (étage d'alimentation)

ngspice ≥ 42 (XSPICE requis pour le modèle du buck), Python 3 + numpy + matplotlib.

```
python3 run_hotplug.py   # 106 transitoires : branchement à chaud (grille Vin × câble × ESR C1 + extras)
python3 run_rest.py      # inversion, freinage moteur, buck (19 cas), USB seul (36 cas), VBAT_SENSE (Monte-Carlo 20 000), LDO, D6
python3 plots.py         # fig1 à fig7
```

KiCad embarque ngspice sous forme de DLL : installer ngspice séparément pour lancer ces scripts.
Topologie simulée = schéma v2 **corrigé** (`entree.inc`) : D6 en série vers le buck, C44 entre grille et source de Q1.
`entree_sansC44.inc` sert à la comparaison avant/après.

## Corrections appliquées au schéma et au PCB

| Défaut trouvé par la simulation | Correction | Résultat simulé |
|---|---|---|
| **USB seul : +BATT réalimenté** par la diode de corps du MOS haut d'U1 (3,8–4,2 V sur +BATT, sur les MKS et sur le bus 24 V du robot via Q1 ; 185–475 mA tirés sur l'USB) | **D6 1N5819WS** (SOD-323, LCSC C191023, basic) en série entre +BATT et l'entrée du buck ; nouveau net BUCK_VIN = U1 IN/EN + C5 + C6 | +BATT ≈ 0 V, USB 85 mA (logique seule), quels que soient VBUS (4,75–5,25 V) et les charges |
| **Batterie inversée : Q1 se rallume** par couplage Miller (dV/dt du branchement), +BATT tiré à −0,9 V (−24 V) et −3,3 V (−32 V), 3 à 12 A en inverse | **C44 10 nF 50 V** (0402, LCSC C15195) entre grille et source de Q1 | +BATT ≥ −0,02 V de −12 à −32 V ; délai de mise en conduction normal 0,14 → 0,54 ms à 24 V (sans conséquence, la diode de corps conduit pendant ce temps) |

Freinage et branchement à chaud recalculés avec SMBJ24CA (déc. 2026) ; les autres cas ne font pas intervenir D2 et datent de la v2.0,
y compris l'inversion.

DRC (y compris contrôles d'habitude ignorés) : 0 erreur, 0 non connecté. ERC : 0. Schéma ↔ PCB : identiques.
BOM / CPL / gerbers JLCPCB régénérés.

## Résultats

### Branchement à chaud (fig1, fig2) — 100 combinaisons + extras

- Avec C1 (100 µF élec, ESR 0,25 Ω) : +BATT ne dépasse pas la tension batterie jusqu'à 2 µH de câble ; 25,8 V au pire à 24 V (câble 4 µH). **OK.**
  D2 (SMBJ24CA) conduit dès 26,7 V : **26 V max en continu** à l'entrée, une alimentation de 28 V la détruirait.
- **C1 est l'élément critique** : sans C1, 32 à 44 V dès 24 V ; avec un C1 « low-ESR » (0,05 Ω), jusqu'à 32 V sous 24 V. **Garder un électrolytique standard, ne pas le remplacer par un polymère.**
- Sans C1, D6 + C5 se comportent en détecteur de crête : BUCK_VIN reste à la valeur de pic pendant des centaines de µs (fig2). Raison de plus pour ne jamais retirer C1.
- Courant d'appel : 30 à 155 A crête selon câble et capas MKS (source idéale). Avec 100–300 mΩ de résistance amont (connecteurs, arrêt d'urgence) : 40–60 A. D6 : 10,6 A crête typique, 38 A au pire avec C1, I²t ≤ 0,004 A²s (tenue ~0,3 A²s pour 9 A / 8,3 ms) → OK.
- Q1 : Vgs limité à −14,9 V par D1 dans tous les cas (AOD4185 : ±20 V).

### Freinage moteur (fig3) — tension tenue par D2, **énergie à mesurer sur le robot**

Si les MKS renvoient du courant sur +BATT en décélération et que l'amont est un buck 24 V (qui n'absorbe pas),
+BATT monte jusqu'à ce que D2 conduise. D2 est passée de SMBJ28CA à **SMBJ24CA** pour garder l'entrée d'U1 sous 32 V :

| Courant de freinage | +BATT avant (SMBJ28CA) | +BATT, D2 typique | +BATT, D2 au pire (Vbr 29,5 V) | Énergie dans D2 |
|---|---|---|---|---|
| 0,5 A, 20 ms | 33,6 V | 28,5 V | 29,9 V | 0,09 J |
| 1 A, 20 ms | 34,6 V | 28,9 V | 30,3 V | 0,4 J |
| 2 A, 20 ms | 36,4 V | 29,7 V | 31,1 V | 1,0 J |
| 4 A, 20 ms | 39,9 V | 31,1 V | 32,5 V | 2,3 J |

La colonne « avant » vient d'un modèle de TVS deux fois trop résistif (0,9 Ω par diode, donc 1,8 Ω en tout), corrigé depuis.
BUCK_VIN suit à 0,4 V près. L'échauffement de D2 n'est pas modélisé : il ajoute quelques volts sur un long freinage.
Au-delà de ~1 A pendant 20 ms, l'énergie dépasse la tenue sûre de D2 (≈0,6 J en 10/1000 µs).
Avec une batterie en direct (qui absorbe), +BATT reste < 24,4 V.
**À trancher au niveau robot si la mesure dépasse 1 A** : résistance de freinage / clamp actif sur le bus 24 V, ou alimentation des MKS par la batterie
plutôt que par le buck amont, ou limitation des décélérations dans la config MKS. Le courant de freinage réel des SERVO42D
est inconnu : à mesurer (sonde de courant sur J7/J8 pendant un freinage).

### Buck AP63205 (fig4)

- Régulation 5,00 V de 6 à 32 V sur +BATT à 1 A (D6 incluse) ; ondulation 0,5 à 5,7 mV crête-crête.
- Échelons 0,1→1,1, 0,3→1,3, 1→2 A : creux/pic 66–82 mV (≤ 1,6 %), identique à ±10 mV près à la carte d'éval Diodes.
- Échelons de ligne 24→12 V et 24→32 V : < 2,5 mV.

### D6 : dissipation (fig6)

À 24 V : 25 mW (0,3 A sur +5V), 99 mW (1 A), **219 mW (2 A, proche des ~250 mW admissibles en SOD-323)**.
Consommation réelle estimée de la carte ~0,6 A → 55 mW, OK. Si un jour le 5 V doit débiter > 1,5 A en continu,
passer à une Schottky 2–3 A (SOD-123F ; il faudra libérer de la place).

### VBAT_SENSE (fig6) — correction **firmware** recommandée

Monte-Carlo (R 1 %, VDDA = sortie AMS1117 ±1,5 %, ADC ±3 LSB) : erreur ±0,82 V (3σ) à 24 V si le firmware suppose VDDA = 3,3 V.
En mesurant VDDA avec VREFINT et la valeur de calibration usine `VREFINT_CAL` : ±0,55 V. Pour mieux, résistances 0,1 %.
Constante de temps du pont : 0,91 ms (C3 fournit la charge d'échantillonnage, OK).

### LDO AMS1117

Avec le buck : marge ~0,7 V, 0,17 W à 100 mA (+15 °C). En USB seul à VBUS = 4,75 V (minimum USB), l'entrée du LDO
tombe à ~4,35 V après D3 : marge ≈ 0 → +3V3 peut descendre à ~3,2 V. Sans gravité (STM32 OK jusqu'à 1,71 V,
MPU6050 jusqu'à 2,375 V) mais l'USB seul n'est fait que pour flasher/déboguer.

## Hypothèses et limites

- Modèles construits à partir des valeurs clés des datasheets (AOD4185, BZT52C15, SMBJ24CA, B5819W/WS), pas des modèles constructeur.
- Buck : modèle comportemental en mode courant crête ; compensation interne non publiée, calée sur la carte d'éval Diodes
  (fc ≈ 60 kHz). Les résultats sont relatifs à cette référence. Pas de limitation de courant ni de PFM modélisés.
- Branchement : source idéale + câble R-L ; capas céramiques avec perte de capacité sous tension (DC bias).
- Capas d'entrée et courant de freinage des MKS SERVO42D : hypothèses (à mesurer).
- AMS1117 : pas de modèle fiable → calculs de marge/dissipation seulement. La datasheet n'impose que ESR ≤ 0,5 Ω.
