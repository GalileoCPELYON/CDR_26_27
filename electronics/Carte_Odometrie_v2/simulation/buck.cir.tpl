* AP63205 (buck 5 V, 1.1 MHz, mode courant crete, compensation interne) - modele comportemental - {CASE}
* La compensation interne n'est pas publiee : dimensionnee ici pour la carte d'evaluation Diodes
* (L=6.8u, Cout=2x22u 1206 25V ~ 2x17u effectifs a 5 V, fc ~ 60 kHz).
.include models.lib
Vin vsrc 0 PWL(0 {VIN} {TLINE} {VIN} {TLINE2} {VIN2})
Rsrc vsrc vbp 50m
* D6 en serie (correction USB) puis C5 / C6
Vd6 vbp vbpd 0
D6 vbpd vin B5819WS
C5 vin n5 4.5u
R5e n5 0 5m
C6 vin 0 100n
* --- etage de puissance synchrone
Shs vin sw q 0 SWI
Sls sw 0 qn 0 SWI
Dbh sw vin DBODY
Dbl 0 sw DBODY
L1 sw lx 6.8u IC=0
Vsense lx lxs 0
Rdcr lxs out 25m
* --- sortie : {COUTDESC}
{COUT}
* --- charge
Iload out 0 PWL(0 {ILO} 1.0m {ILO} 1.001m {IHI} 1.4m {IHI} 1.401m {ILO})
* --- boucle : diviseur interne 5 V -> 0.8 V, ampli gm, compensation type II
Rt out fb 52.5k
Rb fb 0 10k
Vref ref 0 PWL(0 0 0.5m 0.8)
Gea 0 vc ref fb 200u
Rc vc ncc {RC}
Cc ncc 0 {CC}
Cp vc 0 {CP}
Rclamp vc 0 100Meg
* --- modulateur
Vclk clk 0 PULSE(0 1 0 1n 1n 40n 909n)
Vramp ramp 0 PULSE(0 0.10 0 900n 1n 1n 909n)
Bisn isn 0 V=0.25*i(Vsense)+V(ramp)
Bcmp cmp 0 V=(V(isn) > V(vc)-0.2 ? 1 : 0)
Vone one 0 1
Vzero zero 0 0
Abr1 [clk cmp one zero] [dclk dcmp done dzero] adcb
.model adcb adc_bridge(in_low=0.4 in_high=0.6)
Aff dclk dcmp done dzero dzero q_d qn_d srl
.model srl d_srlatch(sr_value=0 rise_delay=1n fall_delay=1n)
Abr2 [q_d qn_d] [q qn] dacb
.model dacb dac_bridge(out_low=0 out_high=1)
.tran 10n {TSTOP} 0 10n uic
.control
run
let id6=i(Vd6)
wrdata {OUT}.dat v(out) i(Vsense) v(vin) id6
quit
.endc
.end
