* Freinage moteur : courant renvoye par les MKS sur +BATT - {CASE}
* Amont = buck 24 V du robot, qui ne peut pas absorber de courant (modelise par une diode ideale)
.include models.lib
.param ESR1=0.25
Vbat src 0 DC 24
{UPSTREAM}
Lcab a b 1.5u
Rcab b vin 40m
.include entree.inc
* capas d'entree supposees des 2 MKS (hypothese)
Cm1 bp nm1 100u IC=24
Rm1 nm1 0 0.3
Cm2 bp nm2 100u IC=24
Rm2 nm2 0 0.3
* courant de freinage : impulsion {IREG} A pendant {TREG}
Ireg 0 bp PWL(0 0 1m 0 1.01m {IREG} {TEND} {IREG} {TEND2} 0)
.ic v(bp)=24 v(bv)=23.6 v(vin)=24
.tran 1u {TSTOP} 0 2u
.control
run
let itv=i(Vtvs)
let ptv=v(bpt)*i(Vtvs)
let vgs=v(g)-v(bp)
wrdata {OUT}.dat v(bp) v(bv) itv ptv vgs
quit
.endc
.end
