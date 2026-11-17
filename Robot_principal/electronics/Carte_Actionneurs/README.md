# Carte actionneurs (pince + ascenseur)

Carte esclave CAN du Raspberry Pi qui pilote le préhenseur de l'ADR-068 :
6 pompes à vide 12 V, 6 électrovannes NF 12 V, le pas-à-pas de l'ascenseur
(module TMC2209 enfiché), son fin de course bas et l'AX-12A de la plaque.
Même organisation que `Carte_Odometrie_v2/` : projet autonome, bibliothèques
locales (`lib/`, `footprint/`, par `${KIPRJMOD}`), sorties dans
`fabrication_jlcpcb/`.

**PCB 4 couches, 72 × 50 mm**, 1,6 mm, coins arrondis R2, 4 trous M3
(entraxe 65 × 28 mm). Tous les CMS sont sur la face avant et chez JLCPCB/LCSC.

| Couche | Rôle |
|---|---|
| F.Cu | composants, signaux, masse coulée |
| In1.Cu | plan de masse plein |
| In2.Cu | plan +12 V (pompes, vannes, AX-12, LDO 5 V) |
| B.Cu | quelques signaux, masse coulée ; sérigraphie des brochages |

## Organisation de la carte

- **Bord haut** : CAN ×2 (XH 3 broches, comme l'odométrie), AX-12A ×2 (Molex
  22-03-5035), entrée 24 V (bornier DB125-3,5).
- **Bord droit** : fin de course (JST PH 2 broches), moteur de l'ascenseur
  (XH 4 broches : prend directement un câble de moteur NEMA 17 « imprimante 3D »).
- **Bord gauche** : connecteur debug 1×7 (3V3, SWCLK, GND, SWDIO, NRST, TX, RX).
- **Bord bas** : 6 connecteurs ventouses JST PH 2,0 mm, chacun au-dessus de son
  étage de puissance identique (2 × AO3400A, 2 × B5819W, 2 × 10 k).
- **Module TMC2209** à droite, tourné pour que le moteur sorte côté connecteur ;
  **le régulateur 24 → 12 V est posé sous le module**, entre les deux barrettes
  (CMS de 4,5 mm au plus, il reste ≈ 7 mm sous le module).
- Au dos : nom de la carte et brochage de chaque connecteur.

## Feuilles du schéma

| Feuille | Contenu |
|---|---|
| Alimentation | J1, Q1 AO4407A anti-inversion, D1 TVS SMAJ28CA, U1 LMR51430 (buck 12,4 V 3 A, self 12 µH), U2 AMS1117-5.0, U3 XC6206 (3,3 V depuis le 5 V), mesures VBAT/11 et V12/5,7 |
| MCU | STM32G0B1RBT6 (LQFP-64), quartz 8 MHz 5032, J2 debug, 2 LED |
| CAN | TJA1051T/3, J4/J5 (1 CANH, 2 CANL, 3 GND), terminaison 120 Ω sur JP1 (pont à souder) |
| Ascenseur | barrettes du module TMC2209 (U6), JP2 choix de la broche PDN_UART, C1 100 µF, J6 moteur, J7 fin de course |
| Pince | 6 circuits pompe + vanne, J8 à J13 (1 +12V, 2 pompe −, 3 +12V, 4 vanne −) |
| AX12 | J14/J15 (1 GND, 2 +12V, 3 DATA), tirage 1 k au 5 V |

## Brochage STM32G0B1RBT6

| Broche | Signal | Remarque |
|---|---|---|
| PA0 / PA1 | VBAT_SENSE / V12_SENSE | ADC1_IN0 / IN1 |
| PA2 / PA3 | TMC_TX / TMC_UART | USART2 ; TX par 1 k vers PDN_UART, RX direct (fil unique) |
| PA6, PA7, PB0, PB1 | PUMP1…4 | TIM3_CH1…4 (PWM possible) |
| PB10, PB11 | PUMP5, PUMP6 | TIM2_CH3/CH4 |
| PC6, PC7, PC8…PC11 | VALVE1…6 | PC8–PC11 = TIM1_CH1…4 (maintien PWM possible) |
| PB14 / PB13 / PB12 | STEP / DIR / EN | STEP sur TIM15_CH1 ; EN tiré à 3,3 V (moteur libre au reset) |
| PB4 | LIFT_HOME | fin de course, RC 1 k / 100 nF |
| PB6 | AX12_DATA | USART1_TX demi-duplex, **drain ouvert** (broche FT), tirage 1 k au 5 V |
| PA11 / PA12 | CAN_RX / CAN_TX | FDCAN1 |
| PC4 / PC5 | DBG_TX / DBG_RX | USART3 |
| PB8 / PB9 | LED_STATUS / LED_CAN | |
| PA13 / PA14 / PF2 | SWDIO / SWCLK / NRST | |

Ventouses : V1 bas gauche, V2 bas droite, V3 milieu gauche, V4 milieu droite,
V5 haut gauche, V6 haut droite (groupes `vacuum_low/middle/high` de `robot.yaml`).

## Brancher le matériel acheté

| Élément | Connecteur carte | Côté câble |
|---|---|---|
| Pompes et électrovannes | JST PH 2,0 mm 4 broches (J8–J13) | boîtier PH 4 voies + 4 contacts à sertir par ventouse (kit PH 2,0 mm) |
| Moteur ST4118M1206-A | JST XH 2,5 mm 4 broches (J6) | câble moteur NEMA 17 « 6 broches PH → 4 broches XH » du commerce, ou boîtier XH 4 voies |
| Microswitch fin de course | JST PH 2 broches (J7) | boîtier PH 2 voies, câblé sur le contact NF |
| AX-12A | Molex 22-03-5035 (J14/J15) | câble fourni avec le servo |
| CAN | XH 3 broches (J4/J5) | mêmes câbles que la carte odométrie |
| Batterie 24 V | DB125-3,5 (J1) | fiche débrochable fournie avec le bornier |
| TMC2209 | 2 barrettes femelles 1×8 (U6) | module enfiché **EN et VM du côté marqué EN / VM** (haut de la carte) ; à l'envers, il grille |

## À savoir pour le firmware

- **Dead battery UCPD** : sur le G0B1, PA8/PB15 et PD0/PD2 ont un pull-down
  5,1 k au reset tant que `UCPD1_STROBE`/`UCPD2_STROBE` (SYSCFG_CFGR1) ne sont
  pas écrits. Ces broches ne sont pas utilisées, mais le faire au démarrage.
- TMC2209 : MS1 = MS2 = GND → adresse UART 0. **PDN_UART se choisit par JP2** :
  ponté d'origine 1-2 = position 4 du rang logique (EN, MS1, MS2, **4**, 5, 6,
  STEP, DIR), câblage d'usine des BIGTREETECH V1.2/V1.3 et des clones. Pour un
  Watterott (PDN_UART en position 5), couper le pont 1-2 et ponter 2-3.
  INDEX, DIAG, CLK/PDN (position 6) ne sont pas câblés ; le diagnostic se lit
  par l'UART. Vérifier la sérigraphie de ton module avant de le brancher.
- Fin de course NF à la masse : LIFT_HOME = 0 au repos, 1 en butée basse **ou
  fil coupé** (sécurité).
- Pompes et vannes : sortie à 1 = actionneur alimenté. Aspirer = pompe 1 /
  vanne 0 ; maintenir = 0 / 0 ; lâcher = vanne 1.
- 12 V réglé à 12,4 V (100 k / 5,1 k, pièces *basic*), comme une batterie 3S
  chargée : c'est la plage d'usage courante de l'AX-12A (11,1 V nominal). Pour
  11,3 V, R5 = 5,6 k (pièce étendue).
- **Démarrer les pompes une par une** (≥ 30 ms d'écart, ou rampe PWM) : six
  moteurs démarrés ensemble dépassent la limite de courant du buck (3,67 A
  mini), et si le 12 V tombe sous 40 % le LMR51430 passe en hiccup (coupure de
  135 ms) ; le 5 V et le 3,3 V du MCU sont pris sur ce 12 V.
- Ne pas activer le remappage PA11/PA12 → PA9/PA10 (SYSCFG) : FDCAN1 est sur
  PA11/PA12.
- AX-12A à 1 Mbit/s : USART1 en demi-duplex (`HDSEL`), sortie TX en drain ouvert.
- Pompe : fil rouge sur la broche 1 (+12 V), sinon elle tourne à l'envers.

## Revue de conception (v1.1)

Vérifié contre les fiches techniques :

| Point | Vérification | Résultat |
|---|---|---|
| Brochage du STM32G0B1RBT6 | chaque broche de la netlist comparée au fichier de broches officiel de ST (STM32_open_pin_data) : numéro et fonction alternée | conforme (USART1/2/3, FDCAN1, TIM1/2/3/15, ADC, HSE, SWD, NRST, VDD/VSS/VBAT/VREF+) |
| LMR51430 | brochage, VREF 0,6 V, EN sur VIN, condensateur de bootstrap 100 nF, tableau 12 V / 500 kHz de la fiche | conforme ; **self passée de 10 à 12 µH** (valeur du tableau), 3 × 22 µF / 25 V en sortie |
| Courants | 6 pompes (1,5 A) + AX-12A (≈ 1 A) + 5 V : ≈ 2,6 A < 3,67 A de limite mini | conforme si les pompes démarrent une par une |
| Sortie 12 V | le courant du buck passait par un seul via | **zone cuivre +12 V et plusieurs vias vers le plan** |
| Module TMC2209 | brochage BIGTREETECH relu : PDN_UART en position 4 d'origine, alors que la carte v1.0 l'avait câblé en position 5 (Watterott) | **corrigé : JP2 choisit la position, 4 par défaut** |
| Bus AX-12A à 1 Mbit/s | drain ouvert + tirage 4,7 k : front montant ≈ 1 µs, trop lent | **tirage 1 k** (≈ 0,1 µs) |
| Quartz 8 MHz, CL = 20 pF | condensateurs 2 × (CL − 4 pF) | **33 pF** (au lieu de 22 pF) |
| Découplage du MCU | 100 nF et 1 µF loin de VDD (≈ 7 mm) | **posés contre les broches 7–9** |
| Vias dans les pastilles | 6 trouvés (U2, U5, D1, L1) | **supprimés**, vias déplacés à côté |
| Protection d'entrée | AO4407A (30 V, 15 mΩ), VGS = −0,32 × VBAT, TVS 28 V | conforme pour une batterie ≤ 25,2 V (6S) ; TMC2209 limité à 29 V |
| Connectique | AX-12A (1 GND, 2 VDD, 3 DATA), CAN comme l'odométrie, PH/XH | conforme |
| Netlist ↔ PCB | 351 pastilles comparées à la netlist du schéma | 0 écart |
| DRC / ERC KiCad 10 | | 0 erreur |

## Fabrication JLCPCB

| Fichier | Contenu |
|---|---|
| `gerbers_JLCPCB.zip` (= `gerbers/`) | PCB **4 couches**, 72 × 50 mm, 1,6 mm (empilage JLC04161H-7628 par défaut) |
| `BOM_JLCPCB_CMS.csv`, `CPL_JLCPCB_CMS.csv` | **recommandé** : JLCPCB pose les CMS (une seule face) |
| `BOM_LCSC_a_souder.csv` | traversants à commander sur LCSC et souder à la main |
| `BOM_JLCPCB_complet.csv`, `CPL_JLCPCB_complet.csv` | JLCPCB pose tout (plus cher : frais par connecteur) |

Coût estimé (prix relevés le 10/11/2026) : ≈ 8,4 $ de CMS par carte, dont
3,44 $ pour le MCU ; six références étendues (MCU, TJA1051, LMR51430, self,
AO4407A, TVS), ≈ 18 $ de frais par commande ; le reste est *basic*. Le passage
en 4 couches ajoute ≈ 6 à 8 $ par commande de 5 PCB. Masque noir ou bleu au
choix sans surcoût chez JLCPCB pour une carte qui « présente » mieux.

Les rotations du CPL sont corrigées pour JLCPCB (SOT-223 et SOT-23 +180°,
LQFP et SOIC +270°, base de JLCKicadTools). Contrôler quand même l'aperçu
JLCPCB avant de payer, en particulier les LED, diodes et le module de point 1.

## Ce qui reste à vérifier

- Routage fait à l'autorouteur (Freerouting, plans GND/+12V internes) puis
  repris : DRC sans erreur dans KiCad 10.
- Lancer l'ERC dans KiCad (le schéma a été vérifié par sa netlist).
- Mécanique : la CAO prévoit une carte de 26 × 64 mm sur le capot arrière du
  bloc pompes ; celle-ci (72 × 50 mm) se monte ailleurs, 4 × M3 à 65 × 28 mm.
