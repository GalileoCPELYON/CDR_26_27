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
| Vis M5 × 12 + rondelle | berceau → plaque, taraudages existants | 8 | — |

Le berceau `moteur/moteur_berceau` est imprimé (PETG, voir le README).

## Patins (4, `chassis/patins`)

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Patin | 19 × 19 × 3 mm, matériau glissant : POM, ou ruban PTFE sur le patin | 4 (+ rechange) | à faire ou à découper |

## Plaque

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Plaque `chassis/chassis_base` | aluminium 5754 ou 6082 de 5 mm, découpe laser ou jet d'eau, 330 × 220 mm | 1 | sous-traitant de découpe |
| Tarauds M4 et M5 | 8 trous M4 (percés Ø3,3) et 8 trous M5 dans la plaque | 1 + 1 | — |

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
| Vis M2 × 6 | plaque → palonnier de l'AX-12, par l'avant | 4 | — |
| Vis M5 × 10 + écrou marteau 2020 | bloc pompes → profilé | 2 + 2 | — |
| Vis M5 × 12 + écrou marteau 2020 | support de tuyaux → dessous du profilé | 1 + 1 | — |
| Insert M3 à chaud | Ø ext. 4, L ≤ 5,7 : capot avant (4), capot arrière (2), carte (4) | 10 | — |
| Vis M3 × 8 | capots → bloc, carte → capot arrière | 10 | — |

Cotes et fiches des vendeurs : `fiches_achats/`. À réception, relever pompe, vanne,
ventouse et raccord et corriger `ascenseur/pompe_12v_generique`, `actionneurs/electrovanne_5v_generique`,
`actionneurs/jxd_b20_2`, `actionneurs/raccord_coude_m5_cannele` et `capteurs/pololu_3692`.
CAO déjà ajustée à ces cotes (plaque, bloc pompes, capot arrière) ; `robot.yaml`
(`gripper`, 3 circuits et ventouses Ø 20 aujourd'hui) reste à reprendre.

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
