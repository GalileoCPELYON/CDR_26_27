* ==== Etage d'entree de la carte (topologie v2 corrigee : D6 en serie vers le buck) ====
* noeuds : vin (J1.1 / VBAT_IN), bp (+BATT), bv (BUCK_VIN)
M1 vin g bp AOD4185
R1 g 0 100k
D1 g bp BZT15
* C44 10 nF G-S : empeche la conduction de Q1 par couplage Miller (branchement inverse)
Cgx g bp 10n
* +BATT : C1 100u elec (ESR param, ESL 10 nH), C2 10u 50V 1206 X7R (~4.5u effectifs a 24 V)
C1 bp n1 100u IC=0
R1e n1 n1b {ESR1}
L1e n1b 0 10n
C2 bp n2 4.5u IC=0
R2e n2 n2b 5m
L2e n2b 0 1n
Vtvs bp bpt 0
Dt1 bpt t TVS28
Dt2 0 t TVS28
R2 bp vs 100k
R3 vs 0 10k
C3 vs 0 100n
* D6 + entree buck : C5 10u 50V 1206 (~4.5u), C6 100n, buck = 100 ohm (avant demarrage)
Vd6 bp bpd 0
D6 bpd bv B5819WS
C5 bv n5 4.5u IC=0
R5e n5 n5b 5m
L5e n5b 0 1n
C6 bv 0 100n IC=0
Rbuck bv 0 100
