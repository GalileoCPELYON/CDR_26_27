# À acheter

Quantités pour le robot complet. Les prix ne sont pas notés : ils changent trop.

## Odométrie (2 modules `encodeurs/encodeur.SLDASM`)

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Ressort de compression | fil **0,6 mm**, Ø ext. **9 mm** (à défaut 8), longueur libre **40 mm**, inox 304 ou 65Mn | 2 (lot de 5 ou 10) | AliExpress : « compression spring 0.6x9x40 » |
| Rail MGN12 | **70 mm**, coupé à bouts égaux : trous à 10, 35, 60 mm | 2 | vendeur qui coupe à la longueur ; un 100 mm recoupé d'un seul côté décale les trous (12,5 / 37,5 / 62,5) : voir README |
| Chariot MGN12C | patin court, 4 × M3 en 20 × 15 | 2 | souvent vendu avec le rail |
| Encodeur Omron E6B2-CWZ1X | arbre Ø6 | 2 | — |
| Joint torique | NBR 70, **72 × 3 mm** | 2 (+ 2 de rechange) | lot ou assortiment |
| Insert M3 à chaud | Ø ext. 4, longueur ≤ 5,7 | 6 | lot d'inserts M3 |
| Vis M3 × 8 | fixation des rails dans le portique | 6 | — |
| Vis M3 × 8 tête basse | DIN 7984, support → chariot | 8 | — |
| Vis M3 × 8 | Omron → support | 6 | — |
| Vis sans tête M3 × 4 | pointeau de la roue | 2 | — |
| Vis M4 × 10 | portique → plaque, taraudée, **sans écrou** (2,5 mm sous la plaque) | 8 | — |

Ressort : ≈ 0,15 N/mm, monté à 21 mm (≈ 2,9 N de précharge + poids de la partie
mobile ≈ 2,1 N). Estimation (raideur réelle selon le nombre de spires, rarement
indiqué par les vendeurs) : si la roue patine, prendre du fil 0,7 mm
(≈ 1,8 × plus raide).

## Groupe moteur (2)

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Vis M3 × 8 tête fraisée | moteur → berceau, DIN 7991 ; pas plus long : taraudages du moteur ≈ 4,5 mm | 8 | — |
| Vis M5 × 10 + rondelle | berceau → plaque, taraudages existants ; **pas plus long** : une M5 × 12 dépasse sous la plaque (README « Groupe moteur ») | 8 | — |

Le berceau `moteur/moteur_berceau` est imprimé (PETG, voir le README).

## Appuis au sol : billes porteuses à l'avant, patins à l'arrière (`chassis/patins`)

Le centre de gravité est toujours devant l'axe des roues (≈ +9 mm à vide, ≈ +36 mm avec une pile,
`audit_cao.md`, MO-4) : le robot repose en permanence sur ses appuis avant. Des billes y roulent
(traînée ≈ 1 N avec une pile) là où des patins frotteraient (≈ 10 N).

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Bille porteuse **CY-12H**, acier au carbone | bille Ø12, collerette Ø23 × 3,2, corps Ø18, hauteur 16 ; bille 6 mm sous la collerette ; charge 7 kg (admissible 10 kg), 30 g (plan du vendeur) ; ≈ 30 N par bille au pire (porte, robot arrêté) | 1 lot de 5 (2 montées, 3 de rechange) | [AliExpress 1005010294586890](https://fr.aliexpress.com/item/1005010294586890.html), Veekaft FA Store, **variante « CY-12H Carbon Steel »**, 9,79 € le lot de 5 (relevé le 25 novembre 2026) ; ne pas prendre la CY-8H (3 kg) |
| Patin arrière | 19 × 19 × 3 mm, matériau glissant : POM, ou ruban PTFE sur le patin ; ne porte qu'au freinage | 2 (+ rechange) | à faire ou à découper |

## Plaque

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Plaque `chassis/chassis_base` | aluminium EN AW-5754 H111 ou 6082 T6 de 5 mm, découpe laser ou jet d'eau sur `chassis/dxf/chassis_base.dxf`, 330 × 220 mm | 1 | sous-traitant de découpe |
| Tarauds M4 et M5 | plaque : 10 trous M4 (percés Ø3,3) et 8 trous M5 (percés Ø4,2) ; bouts bas des 4 montants et de la colonne du Graal en M5 | 1 + 1 | — |
| Fraise à chanfreiner 90° | Ø ≥ 12 : 5 fraisures Ø10,4 par le dessous de la plaque | 1 | — |
| Vis M5 × 16 tête fraisée | DIN 7991 : montants (4) et colonne du Graal (1) → plaque, par le dessous | 5 | — |

## Servomoteurs (plaque basse, tiroir, monte-Graal)

Choisis en novembre 2026 pour le rapport qualité-prix, à la place des AX-12A de la CAO : couple
de calage ≈ 2,9 N·m (30 kg·cm) sous 12 V, contre ≈ 1,5 N·m pour un AX-12A à ≈ 57 € ; codeur
magnétique 12 bits (4096 pas sur 360°, sans usure) ; bus série demi-duplex comme l'AX-12, sur le
12 V de la carte actionneurs. À couple égal, il consomme comme un AX-12A (≈ 1,08 N·m/A) ; calage
à 2,7 A : limiter le couple dans le servo, surtout au monte-Graal (arrêt sur calage). Les
XL-320 du stock (0,39 N·m, 7,4 V) ne tiennent pas la paire de la plaque basse : ils restent pour
les maquettes. Voir `audit_cao.md` (MO-2, GR-2, EL-6) et le README.

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Servomoteur série **ST3215 12 V** (Waveshare, = Feetech STS3215 en 12 V) | **variante 12 V, 30 kg·cm**, codeur magnétique 360° ; la variante 7,4 V (19,5 kg·cm) ne convient pas au rail 12 V | 4 (3 + 1) | [Waveshare ST3215](https://www.waveshare.com/st3215-servo.htm) (≈ 17 à 22 $), DFRobot, RobotShop |

## Pince ventouses v2 (`ascenseur/ventouse_ascenseur`)

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Pompe à vide 370 | **12 V** (< 250 mA), ≥ 2,4 L/min, vide ≥ −58 kPa ; Ø 27 × 58 mm, embouts Ø 4,2 ; une par ventouse, 6 circuits indépendants | 7 (6 + 1) | [AliExpress 1005005944689306](https://fr.aliexpress.com/item/1005005944689306.html), variante 12V |
| Électrovanne de mise à l'air | normalement fermée, **12 V** ; 20 × 15 × 13 mm, embout Ø 3,0 | 7 (6 + 1) | [AliExpress 4000360706443](https://fr.aliexpress.com/item/4000360706443.html), variante 12V |
| Ventouse à soufflet | **B20-2** (taille sous l'actuelle, qui a les cotes d'une B30-2) : lèvre Ø 24, col Ø 14,5, alésage Ø 5, h 19 mm ; silicone | 8 (6 + 2) | [AliExpress 1005006655894044](https://fr.aliexpress.com/item/1005006655894044.html), couleur B20-2 ; vérifier si le lot est à l'unité ou par 10 |
| Raccord coudé cannelé M5 | « PL pagoda » M5, nickelé : vissé par l'arrière de la plaque dans l'alésage Ø 5 de la ventouse ; corps compact (≈ 8 mm) pour garder 2,7 mm devant le bloc pompes quand la plaque tourne | 8 (6 + 2) | [AliExpress 1005007747386942](https://fr.aliexpress.com/item/1005007747386942.html), variante PL pagoda, M5, tube 4 mm |
| Té PE-4 | à enfoncer, tube Ø 4 : pompe / ventouse / vanne | 8 (6 + 2) | [AliExpress 1005002915473516](https://fr.aliexpress.com/item/1005002915473516.html), variante PE-4 |
| Tube PU 4 × 2,5 | entre té, ventouse et manchons ; ≈ 0,6 à 0,85 m par ventouse (plaque, tube libre de 190 à 210 mm, retour fixe ≈ 0,3 m : voir README « Support de tuyaux et tracé »), soit ≈ 4,5 m, plus la chute | 10 m | [AliExpress 1005007992615899](https://fr.aliexpress.com/item/1005007992615899.html), variante 4×2.5mm |
| Tube silicone ID 3 | manchons sur les embouts de pompe (Ø 4,2), de vanne (Ø 3,0, ajouter un collier) et sur la cannelure des raccords de ventouse ; le PU Ø 4 entre en force | 1 m | [AliExpress 1005001482213878](https://fr.aliexpress.com/item/1005001482213878.html), variante ID 3 mm |
| Collier nylon 2,5 mm | serrage des manchons sur les embouts de vanne | 1 lot | — |
| ToF Pololu 3692 | VL53L4CD, 1,2 m, laser de classe 1 | 4 | Pololu, distributeurs |
| Vis M2 × 6 autotaraudeuse | ToF → plaque | 8 | — |
| Vis du palonnier | plaque → palonnier du servo, par l'avant : 4 trous à r 7 mm sur le palonnier métal Ø19,2 du ST3215 (Ø2,5 dans le modèle, taraudage M3 probable, à vérifier à réception) | 4 | — |
| Vis M5 × 10 + écrou marteau 2020 | bloc pompes → profilé | 2 + 2 | — |
| Vis M5 × 10 tête bombée (ISO 7380) | traverse du bloc pompes → montants droits, assemblage caché (bouts taraudés M5, trous de clé Ø 6, voir README « Bloc pompes ») | 2 | — |
| Vis M5 × 12 + écrou marteau 2020 | support de tuyaux → dessous du profilé | 1 + 1 | — |
| Insert M3 à chaud | Ø ext. 4, L ≤ 5,7 : capot avant (4), capot arrière (2), carte (4) | 10 | — |
| Vis M3 × 8 | capots → bloc, carte → capot arrière | 10 | — |

Cotes et fiches des vendeurs : `fiches_achats/`. À réception, relever pompe, vanne,
ventouse et raccord et corriger `ascenseur/pompe_12v_generique`, `actionneurs/electrovanne_5v_generique`,
`actionneurs/jxd_b20_2`, `actionneurs/raccord_coude_m5_cannele` et `capteurs/pololu_3692`.
CAO déjà ajustée à ces cotes (plaque, bloc pompes, capot arrière) ; `robot.yaml`
(`gripper`, 3 circuits et ventouses Ø 20 aujourd'hui) reste à reprendre.

## Monte-Graal, variante C (`graal/monte_graal_c`, voir README « Monte-Graal, variante C »)

Le servo est compté dans « Servomoteurs » ; la vis et le taraudage du bas de la colonne dans
« Plaque ». Les pièces imprimées (PETG noir, ≈ 50 g) sortent de la bobine de l'enveloppe.

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Profilé 2020 | **330 mm**, les deux bouts taraudés M5 (colonne, Y 7,5 à 337,5) | 1 | vendeur qui coupe à la longueur |
| Rail MGN9 | **250 mm** ; trous M3 au pas de 20, position du premier trou à relever à réception | 1 | vendeur qui coupe à la longueur |
| Patin MGN9H | patin long, 4 × M3 | 1 | souvent vendu avec le rail |
| Vis M3 × 8 + écrou marteau M3 pour 2020 (fente 6) | rail → colonne, un trou sur deux | 6 + 6 | — |
| Vis M3 × 6 tête basse | DIN 7984, porte-tablette → patin (pas plus long : pointe à 1,5 mm du rail), 0,3 N·m | 4 | — |
| Tôle ou feuillard inox 1 mm | plaquette d'appui des deux vis basses (`plaquette_appui_graal`), débit 24 × 6 | 1 chute | fablab ou chute d'atelier |
| Courroie GT2 ouverte | 6 mm ; ≈ 0,6 m (568 mm au primitif + serrage), coupée au montage | 1 m | — |
| Roulement MR105ZZ | 5 × 10 × 4, poulie folle | 2 | — |
| Cale 5 × 8 × 1 | acier, contre la bague intérieure du roulement haut | 1 | lot de cales de modélisme |
| Rondelle M5 | ISO 7089 | 1 | — |
| Vis M5 × 20 tête basse + écrou marteau 2020 | DIN 7984 : vis-axe du renvoi, à 0,5 N·m | 1 + 1 | — |
| Vis M5 × 12 + écrou marteau 2020 | DIN 912 : support du servo → colonne (glisse pour tendre la courroie) | 2 + 2 | — |
| Vis M5 × 10 tête fraisée | DIN 7991 : toit → haut de la colonne | 1 | — |
| Vis ST2,2 × 9,5 | DIN 7982, autotaraudeuse fraisée : ST3215 → support | 4 | — |
| Vis M3 × 10 | DIN 912 : poulie motrice → palonnier, à la place de sa vis | 1 | — |
| Vis M3 × 14 tête fraisée + écrou M3 | ISO 10642 : mâchoire de la courroie | 2 + 2 | — |
| Vis M3 × 18 + insert M3 × 4 à chaud | DIN 912 : coupe → socle du Graal | 1 + 1 | — |
| Ruban PTFE adhésif | dos et flancs du pied du Graal (centrage par le V) ; pas sous le plafond de la fenêtre | 1 | **à choisir** (ruban PTFE 0,13 mm, 20 mm de large) |
| PLA soie or | coupe du Graal, ≈ 10 g | 1 échantillon | **à choisir** |

## Pince à tiroir (`ascenseur/pince_tiroir`, voir README « Pince à tiroir »)

En plus de la pince ventouses v2 ci-dessus, dont elle reprend les 6 ventouses (2 B20-2 et
4 ventouses Ø 20), les 6 raccords coudés, les 6 tés, les 4 ToF et l'AX-12 de la plaque. Le
support de l'AX-12, le peigne et la vis M5 × 12 du peigne ne servent plus.

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Servomoteur du tiroir | ST3215 12 V, voir « Servomoteurs » (plus d'AX-12A à acheter) ; limites à régler pour s = 0 et 140 mm (267,4° de pignon) | — | — |
| Rail MGN12 | **200 mm**, trous au pas de 25 ; le chariot imprimé suppose le **premier trou à 10 mm** du bout : à vérifier sur le rail reçu (sinon décaler `Trous M3 rail` de `tiroir_chariot`) | 1 | vendeur qui coupe à la longueur |
| Patin MGN12H | patin long (45,4 mm), 4 × M3 en 20 × 20 | 1 | souvent vendu avec le rail |
| Vis M3 × 6 tête fraisée | DIN 7991, patin → berceau, par-dessous | 4 | — |
| Vis M3 × 8 auto-formeuse | rail → chariot imprimé, par-dessous le rail (têtes dans ses lamages) | 7 | — |
| Vis M2 autotaraudeuses | fixation des ST3215 par les bossages du boîtier (avant-trous Ø1,6 du modèle, 4 par face) ; longueur selon le support, à fixer au dessin | 12 (+ 4) | — |
| Vis du palonnier | pignon → palonnier (4), plaque basse → palonnier (4) ; palonnier métal Ø19,2 du ST3215, 4 trous à r 7 mm (taraudage M3 probable, à vérifier à réception) | 8 | — |
| Vis M2 × 6 autotaraudeuse | ToF → plaque basse (6) et bandeau (2) | 8 | — |
| Vis M5 × 10 + écrou marteau 2020 | berceau → profilé (2), butée d'indexage (1), montant droit (1), patte arrière du berceau → rainure arrière (1) | 5 + 5 | — |
| Vis M5 × 16 | vis du berceau à X +91,5, qui serre aussi le pied du montant gauche (5 + 3 mm) | 1 | — |
| Vis M3 × 12 + insert M3 à chaud | montants → bandeau de la tête (Ø ext. 4, L ≤ 5,7) | 4 + 4 | — |
| Tube PU 4 × 2,5 | ≈ 0,6 à 0,8 m par ventouse de la plaque basse, ≈ 0,45 à 0,6 m par ventouse de la tête (boucle du tiroir 218 mm, boucle de l'ascenseur ≈ 180 mm), soit ≈ 4 m : couvert par les 10 m de la pince v2 | — | — |
| Câble de servo 3 conducteurs | servo de la plaque : ≈ 0,7 m (boucles du tiroir et de l'ascenseur) ; servo du tiroir : ≈ 0,5 m ; les ST3215 ont des connecteurs Molex SPOX 3 broches comme l'AX-12 (modèle CAO) : **brochage à vérifier** avant de les brancher sur J14/J15 | 2 | connecteurs Molex 5264 3 broches à sertir |
| Câble 4 conducteurs souple | ToF de la plaque basse (3) et de la tête (1), même tracé que les tubes | ≈ 3 m | — |
| Collier nylon 2,5 mm | tenue des faisceaux aux deux bouts de chaque boucle de service | 1 lot | — |

## Transmission de l'ascenseur (`ascenseur/ascenseur_transmission`)

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Moteur pas-à-pas | ST4118M1206-A (NEMA 17, arbre Ø5 × 24) | 1 | — |
| Poulie GT2 16 dents | alésage 5, moyeu à vis pointeau, courroie 6 mm (Ø ext. 9,7 dans la CAO) | 1 | — |
| Poulie folle GT2 16 dents | **à roulement**, alésage 5, courroie 6 mm | 1 | — |
| Courroie GT2 ouverte | 6 mm ; ≈ 0,6 m (entraxe 256,5 mm, bouts pincés), couper au montage | 1 m | — |
| Profilé 2020 | 260 mm (traverse haute) | 1 | — |
| Vis M5 × 25 tête basse | DIN 7984, axe de la poulie folle + écrou M5 + 2 rondelles M5 | 1 | — |
| Vis M5 × 10 + écrou marteau 2020 | entretoises (4), support de poulie haute (2), accroche (2) | 8 + 8 | — |
| Vis M4 × 10 | support moteur → plaque, taraudée (2 trous à ajouter) | 2 | — |
| Vis M3 × 8 | moteur → support | 4 | — |
| Vis M3 × 10 tête fraisée + insert M3 à chaud | DIN 7991 : mâchoire → bloc d'accroche, tête affleurante côté tubes | 2 + 2 | — |
| Microswitch à galet | même modèle que les patins (`capteurs/microswitch`, corps 20 × 6,2, trous Ø2,5 au pas de 10) : fin de course bas | 1 (+ 1) | — |
| Vis M2 × 12 + écrou M2 | microswitch → support (lumières) | 2 + 2 | — |
| Vis M5 × 10 tête basse + écrou marteau 2020 | support de fin de course → montant | 1 + 1 | — |

## Enveloppe (`enveloppe/enveloppe.SLDASM`)

Prix relevés le 8 novembre 2026 (les moins chers trouvés avec assez de ventes et d'avis),
seule section du fichier qui en donne : ils servent au budget de l'enveloppe. Sur AliExpress, le
prix affiché est souvent celui de la variante la moins chère : **choisir la bonne variante**
(indiquée dans la colonne) et revérifier. Grouper la commande AliExpress : la livraison est en
général gratuite au-delà de ≈ 10 € d'articles « Choice ».

| Pièce | Spécification | Qté | Où acheter | Prix relevé |
|---|---|---|---|---|
| Plexi (PMMA coulé) fumé gris transparent | 3 mm, 800 × 600 : flancs, dos, toit, 2 joues ; **PMMA, pas de PVC** (le PVC dégage du chlore au laser) | 1 plaque | [Plastique sur mesure, Altuglas fumé gris 3 mm](https://plastiquesurmesure.com/plaque-plexiglass-sur-mesure-plexiglass-coule/5481-plaque-plexiglass-transparent-fume-gris-brillant-coule-3mm.html) (54,64 €/m² en promotion ; découpe possible directement sur DXF) ; à comparer : [Plexi Cindar](https://www.plexi-cindar.com/plexiglas-teinte/403-plaque-plexi-transparent-coule-fume-gris-ep-3mm.html) (≈ 73 €/m² TTC) | ≈ 26 € + port |
| Écran 5" HDMI tactile | 121 × 77 mm ; cotes à relever à réception (`ECR_*` du script) | 1 | [AliExpress 1005012319537517](https://fr.aliexpress.com/item/1005012319537517.html) (celui choisi) ; un peu moins cher : [AliExpress 1005007286275529](https://fr.aliexpress.com/item/1005007286275529.html) (capacitif, 800 × 480) | 25,99 € / 24,39 € |
| Bouton d'arrêt d'urgence | LA38-11ZS, champignon rouge Ø40, perçage 22 mm, 1 NO + 1 NC (câbler le NC), à accrochage | 1 (+ 1) | [AliExpress 1005009155884804](https://fr.aliexpress.com/item/1005009155884804.html), 553 ventes | 1,03 € |
| Interrupteur à bascule | KCD4 2 positions 4 broches ON-OFF, 16 A, découpe ≈ 30 × 22 | 1 (+ 1) | [AliExpress 1005001536963875](https://fr.aliexpress.com/item/1005001536963875.html), 614 ventes | 0,45 € |
| Ruban LED WS2812B | 2020 SMD, 5 mm de large, 5 V, **variante 160 LED/m, 1 m** (≈ 33 cm utilisés) | 1 | [AliExpress 1005006989400367](https://fr.aliexpress.com/item/1005006989400367.html), 774 ventes | dès 3,49 € |
| Jack 3,5 mm femelle de panneau | PJ-392A avec écrou, perçage Ø6 (tirette) | 1 lot de 2 | [AliExpress 1005007486711391](https://fr.aliexpress.com/item/1005007486711391.html), 669 ventes | ≈ 1 € |
| PETG **noir** (couleur unique, voir README « Couleurs ») | toutes les pièces imprimées, ≈ 350 g avec les chutes | 1 bobine 1 kg | [AliExpress 1005013183320149](https://fr.aliexpress.com/item/1005013183320149.html) (SUNLU) ; alternative [AliExpress 1005012448681704](https://fr.aliexpress.com/item/1005012448681704.html) (ERYONE PETG-Lite, 859 ventes, 11,69 €) ; **prendre la variante noire** | 9,79 € |
| Vinyle adhésif de découpe, orange et jaune | livrée « Lanceur » : nom GALILEO vertical, bague et liseré autour du robot, bague du mât, anneau du BAU ; orange 430 × 104 mm, jaune 430 × 120 mm (feuilles des SVG) | 1 rouleau par couleur (un format A4 ou 30 cm de large suffit en deux passes) | **à choisir** (vinyle de plotter extérieur, satiné) ; découpe au fablab | — |
| PETG transparent | anneau LED, ≈ 15 g | **variante 200 g** | [AliExpress 1005010443396250](https://fr.aliexpress.com/item/1005010443396250.html), 466 ventes | < 12,99 € |
| Velcro crochets adhésif | dessus du mât (pastilles rondes) | 1 lot | [AliExpress 4000291569835](https://fr.aliexpress.com/item/4000291569835.html) | ≈ 1–2 € |
| Ruban VHB double face | 4 coins | 1 | [AliExpress 1005009864267137](https://fr.aliexpress.com/item/1005009864267137.html) (3M VHB, 765 ventes) | ≈ 1–2 € |
| Écrou marteau M5 profilé 2020 (norme EU, fente 6) | entretoises (8), dos (4), joues (4) | 16 (lot de 50) | [AliExpress 1005012079762359](https://fr.aliexpress.com/item/1005012079762359.html) (50 pièces M5 × 10 × 6) | 3,89 € |
| Insert M3 à chaud | Ø ext. 4 : L ≤ 5,7 pour entretoises (8), mât (3), puits BAU (3), montant du volet de la trappe (2) | 16 (lot de 50) | [AliExpress 1005008760434485](https://fr.aliexpress.com/item/1005008760434485.html), 199 ventes, variante M3 | ≈ 2–4 € |
| Kit de vis inox M2 à M5 (tête cylindrique DIN 912) + écrous | couvre M5 × 10, M3 × 8 à 16, M2,5 × 10 et écrous M3 ; têtes fraisées du toit et du puits BAU : cylindriques acceptées (ou fraiser moins) | 1 boîte | [AliExpress 1005002046005688](https://fr.aliexpress.com/item/1005002046005688.html), 170 ventes | 7,19 € |
| Aimants néodyme | disque **Ø8 × 3 mm**, N52 : volet de la trappe batterie, 2 collés sur le volet et 2 noyés dans la butée du montant (**respecter les pôles** : voir README « Volet de la trappe ») ; prendre aussi quelques Ø8 × 2 pour l'essai de force | 4 (lot de 10 ou 20) | **à choisir** (AliExpress « 8x3mm N52 ») | — |
| Colle époxy bi-composant | charnière PETG du volet sur le plexi, aimants | 1 | **à choisir** (époxy 5 min transparente) | — |
| Tige acier Ø2 | axe de la charnière du volet, **81 mm** (corde à piano ou tige rectifiée, recoupée) | 1 | **à choisir** (lot de tiges Ø2 ou corde à piano Ø2) | — |
| Vis M5 × 30 DIN 912 | entretoises → profilés (souvent absentes des kits) | 8 | AliExpress « M5x30 DIN912 inox 10 pcs » | ≈ 1–2 € |

Le détail des vis par usage :

| Vis | Usage | Qté |
|---|---|---|
| M5 × 30 | entretoises → profilés, tête noyée | 8 |
| M5 × 10 | dos → profilés (4), joues avant → profilés avant (4), toit → bouts de profilés taraudés (4) | 12 |
| M3 × 8 | flancs → entretoises (8) | 8 |
| M3 × 10 | mât sous le toit (3), puits BAU (3) | 6 |
| M3 × 12 + écrou M3 | cadre écran | 4 + 4 |
| M3 × 16 | chapeau → piliers (trous Ø2,5, autotaraudé) | 3 |
| M2,5 × 10 | lidar → plots (≤ 4 mm dans le lidar) | 4 |

**Budget** : ≈ 90 € écran compris (≈ 65 € sans), plus le port du plexi ; lidar déjà acheté. Le plexi
et l'écran font les deux tiers du total. Moins cher : plexi **extrudé** au lieu de coulé
(≈ −30 %, chants laser moins nets), ou contreplaqué de peuplier 3 mm (≈ 5 € la plaque, opaque).
Découpe laser au fablab : 30 à 45 min pour les 6 panneaux (découpe seule, plus de gravure), si elle est facturée.
