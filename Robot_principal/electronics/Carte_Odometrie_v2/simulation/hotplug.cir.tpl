* Branchement a chaud de l'entree batterie (J1) - {CASE}
.include models.lib
.param ESR1={ESR1}
Vbat src 0 DC {VBAT}
Rsrc src a {RSRC}
Lcab a b {LCAB}
Rcab b c 40m
Vctl ctl 0 PWL(0 0 20u 0 20.1u 1)
S1 c vin ctl 0 SWI
.include entree.inc
{MKS}
.tran 5n {TSTOP} 0 20n uic
.control
run
let iin=-i(Vbat)
let id6=i(Vd6)
let itv=i(Vtvs)
let vgs=v(g)-v(bp)
let ptv=v(bpt)*i(Vtvs)
wrdata {OUT}.dat v(bp) v(bv) iin id6 itv vgs ptv
quit
.endc
.end
