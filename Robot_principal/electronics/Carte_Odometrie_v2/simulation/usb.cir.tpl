* Alimentation par USB seul (batterie absente / arret d'urgence ouvert) - {CASE}
.include models.lib
Vbus vb 0 DC {VBUS}
Rusb vb vbus {RUSB}
D3 vbus p5 B5819
* charges +5V : LDO 3V3 (charge 3V3 + Iq), encodeurs eventuels
Ildo p5 0 DC {ILDO}
Renc p5 0 {RENC}
* buck AP63205 non alimente : L1 + DCR, diode de corps du MOSFET haut (SW -> VIN du buck)
L1 p5 sw 6.8u
Rdcr sw swi 25m
Dbh swi uin DBODY
Ruq uin 0 20k
C5 uin 0 4.5u
{TOPO}
* +BATT : pont VBAT_SENSE, MKS sur J7/J8 (charge inconnue a ~4 V)
R2 bp vs 100k
R3 vs 0 10k
Rmks bp 0 {RMKS}
M1 vin_ext g bp AOD4185
R1 g 0 100k
D1 g bp BZT15
Rext vin_ext 0 {REXT}
.op
.control
run
let ibus=-i(Vbus)
print v(p5) v(bp) v(vin_ext) v(uin) ibus
quit
.endc
.end
