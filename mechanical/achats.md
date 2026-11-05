# À acheter

Quantités pour le robot complet. Les prix ne sont pas notés : ils changent trop.

## Odométrie (2 modules `encodeurs/encodeur.SLDASM`)

| Pièce | Spécification | Qté | Où chercher |
|---|---|---|---|
| Ressort de compression | fil **0,6 mm**, Ø ext. **9 mm** (à défaut 8), longueur libre **40 mm**, inox 304 ou 65Mn | 2 (lot de 5 ou 10) | AliExpress : « compression spring 0.6x9x40 » |
| Rail MGN12 | 80 mm, trous à 15, 40, 65 mm | 2 | annonce Amazon trouvée par l'équipe, à vérifier ; sinon « MGN12 rail 100mm » recoupé |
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
| Kit préhenseur pneumatique | robot-maker 605 : pompe 5 V + électrovanne de mise à l'air ; une pompe et une vanne **par ventouse** | 6 | robot-maker |
| Ventouse | celle de `ventouse_verte` (PIAB B35 + raccord coudé tube Ø4), col Ø20 sur paroi de 3,15 mm | 6 | — |
| Tube silicone | Ø4 ext., T de mise à l'air entre ventouse et pompe ; prévoir le mou d'un quart de tour de la plaque | ≈ 3 m + 6 T | — |
| ToF Pololu 3692 | VL53L4CD, 1,2 m, laser de classe 1 | 3 | Pololu, distributeurs |
| Vis M2 × 6 autotaraudeuse | ToF → plaque | 6 | — |
| Vis M2 × 6 | plaque → palonnier de l'AX-12, par l'avant | 4 | — |
| Vis M5 × 10 + écrou marteau 2020 | bloc pompes → profilé | 2 + 2 | — |
| Insert M3 à chaud | Ø ext. 4, L ≤ 5,7 : capot avant (4), capot arrière (2), carte (4) | 10 | — |
| Vis M3 × 8 | capots → bloc, carte → capot arrière | 10 | — |

Électrovanne et ToF : relever les cotes à réception et corriger
`actionneurs/electrovanne_5v_generique` et `capteurs/pololu_3692` si besoin.
