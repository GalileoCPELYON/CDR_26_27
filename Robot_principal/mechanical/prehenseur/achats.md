# Préhenseur mécanique : à acheter

Nomenclature du préhenseur sans ventouses (`prehenseur.SLDASM`) : la tête de redressement et les deux
tenailles. Elle **remplace** dans `../achats.md` les sections de l'ancienne pince : ventouses,
pompes, vannes, tubes, rail du tiroir et transmission de l'ascenseur. Les servomoteurs ST3215 et la
visserie générale y restent.

Prix relevés le **9 décembre 2026** sur les pages de résultats AliExpress, par recherche web : la
page AliExpress n'était pas ouvrable depuis le poste. Ce sont les prix d'appel de l'annonce, et
souvent ceux de la variante la moins chère : **vérifier la variante, le contenu du lot et le prix
avant de commander**. Le moins cher qui convient a été retenu ; une marque (HIWIN, Pololu…) est
notée seulement quand le générique pose problème.

## Tête de redressement (`tete_*`)

| Pièce | Spécification | Qté | Où | Prix relevé |
|---|---|---|---|---|
| Rail MGN12 + patin MGN12H | rail **300 mm** (premier trou à 10 mm du bout : sinon reprendre `R12_*` de `geo.py`), patin long 4 × M3 en 20 × 20 | 1 + 1 | [AliExpress 1005004524596116](https://www.aliexpress.com/item/1005004524596116.html) : l'annonce dit « 2 PCS » mais « bloc vendu à part » ; **prendre la variante rail + patin** | à vérifier sur la page |
| Moteur pas-à-pas NEMA 17 | 17HS4401, 40 mm, 1,5 A, 40 N·cm, arbre Ø5 (modèle CAO : ST4118M1206-A, mêmes cotes de fixation) ; monté sur 4 entretoises de 9 mm derrière la cloison | 1 | [AliExpress 4000198629430](https://www.aliexpress.com/item/4000198629430.html) | ≈ 8,5 $ |
| Poulie GT2 16 dents | alésage **5**, courroie 6 mm, vis pointeau | 1 | [AliExpress 1005002998414589](https://www.aliexpress.com/item/1005002998414589.html) (GKTOOLS), variante 16T / 5 mm / 6 mm | dès 0,36 $ |
| Poulie folle GT2 16 dents à roulement | alésage **5**, courroie 6 mm, dentée | 1 | [AliExpress 32817328238](https://www.aliexpress.com/item/32817328238.html) (WINSINN), variante 16T / 5 mm / dentée | 0,71–0,97 $ |
| Servomoteur Feetech **STS3215 12 V** (roulis) | 30 kg·cm, codeur magnétique, bus TTL ; même modèle que `../achats.md` | 1 | [AliExpress 1005008284773473](https://www.aliexpress.com/item/1005008284773473.html), **variante 12 V seule** (sans carte URT-1) | dès ≈ 6,5 $ (prix d'appel, souvent > 15 $) |
| Servomoteur Feetech **STS3032** (pont et doigt) | 6 V, 4,5 kg·cm, 23,2 × 12,1 × 28,5, codeur magnétique, bus TTL | 2 | [AliExpress 1005006135452739](https://www.aliexpress.com/item/1005006135452739.html) | ≈ 11 $ pièce |
| ToF VL53L4CD | 1 à 1300 mm, I2C ; la CAO a la carte Pololu 3692 (perçages à reprendre si la carte reçue diffère) | 2 | [AliExpress 1005009990196912](https://www.aliexpress.com/item/1005009990196912.html) ; à défaut Pololu 3692 | ≈ 13,5 $ |

## Tenailles (deux côtés)

| Pièce | Spécification | Qté | Où | Prix relevé |
|---|---|---|---|---|
| Rail MGN7 + patin MGN7H | rail **150 mm**, patin long | 2 + 2 | [AliExpress 32880801484](https://www.aliexpress.com/item/32880801484.html), variante 150 mm + MGN7H | ≈ 8 $ le rail avec patin |
| Moto-réducteur N20 à codeur | **6 V, ≈ 300 tr/min** (course de 119 mm en < 1 s avec une poulie de 16 dents), codeur Hall, arbre Ø3 à méplat ; réducteur court : le tout tient en 31 mm entre le flanc et le montant 2020 | 2 | [AliExpress 1005012076110619](https://www.aliexpress.com/item/1005012076110619.html), variante 6 V / 300 rpm | ≈ 7,7 $ |
| Poulie GT2 16 dents | alésage **3**, courroie 6 mm, vis pointeau (sur l'arbre du N20) | 2 | [AliExpress 1005002998414589](https://www.aliexpress.com/item/1005002998414589.html), variante 16T / 3 mm / 6 mm | dès 0,36 $ |
| Poulie folle GT2 16 dents à roulement | alésage **3** (vis M3 dans le flanc), dentée | 2 | [AliExpress 32817328238](https://www.aliexpress.com/item/32817328238.html), variante 16T / 3 mm / dentée | 0,71–0,97 $ |
| Servomoteur Feetech **STS3032** (serrage) | idem tête, sur le pivot A de la biellette | 2 | idem | ≈ 11 $ pièce |
| Mousse EVA adhésive | 3 mm, empilée en 3 couches = patins de 9 mm (tenailles et tête) | 1 rouleau | [recherche AliExpress « 3mm self adhesive EVA foam roll »](https://www.aliexpress.com/w/wholesale-3mm-eva-foam-sheet.html) | ≈ 2–5 $ |

## Communs

| Pièce | Spécification | Qté | Où | Prix relevé |
|---|---|---|---|---|
| Courroie GT2 ouverte | 6 mm ; tête ≈ 0,65 m, tenailles 2 × 0,45 m | 1 rouleau de 5 m | [AliExpress 32918948939](https://www.aliexpress.com/item/32918948939.html) (aramide, 600+ ventes), variante 6 mm / 5 m | dès 1,22 $ |
| Tige inox Ø3 rectifiée | axes : 6 × 40 mm (biellettes), 2 × 8 mm (pivots A), 44 mm (pont), 25 mm (doigt), soit 325 mm | 4 tiges de 100 mm | [recherche AliExpress « 3mm 304 stainless rod 100mm »](https://www.aliexpress.com/popular/steel-rod-3mm.html) | ≈ 1–2 $ |
| Arrêtoirs Starlock Ø3 | retenue des axes sans gorge, 2 par axe | 20 (assortiment) | [AliExpress 32898263624](https://www.aliexpress.com/item/32898263624.html), assortiment M3–M12 | ≈ 2,3 $ |
| Entretoises M3 × 9 | NEMA 17 derrière la cloison (arbre jusqu'à Z 72, sous la platine) | 4 | assortiment d'entretoises M3 laiton | ≈ 2 $ l'assortiment |
| Convertisseur abaisseur 12 V → 6 V | **alimentation des 4 STS3032** (6 V au plus), réglable, ≥ 3 A ; même fil de données que les ST3215 en 12 V | 1 | à choisir (module à XL4015 ou LM2596 réglable) | ≈ 1–2 $ |
| Plaques aluminium | EN AW-5754 4 mm : `tete_cloison`, `tete_platine`, `tete_flasque`, `tenaille_machoire_gauche/droite` ; 3 mm : `tete_doigt` | 1 lot | sous-traitant de découpe, sur les DXF (étape 9) | — |
| Inox 304 2 mm | `tete_pont`, découpe laser et pliage des pattes | 1 | sous-traitant | — |
| PETG noir | `tete_pied`, `tete_cale_montant` (2), `tete_bride_courroie`, `tete_oreille_pont` (2), `tete_berceau_microservo` (2), `tenaille_base_*`, `tenaille_chape_*`, `tenaille_biellette` (4) | ≈ 150 g | bobine de `../achats.md` | — |
| Vis | M2 (STS3215 sur la platine, servos, rails MGN7), M3 (patin MGN12H, rail MGN12, poulies folles, bases), M4 (`tete_pied` → plaque, à tarauder) | — | kit inox M2–M5 de `../achats.md` | — |

## Ce qui ne s'achète plus

Ces éléments de l'ancienne pince disparaissent : pompes à vide 370, électrovannes, ventouses
B20-2, raccords, tés, tubes PU et silicone, rail MGN12 200 mm du tiroir. Ils restent dans
`../achats.md` tant que le préhenseur mécanique n'a pas été adopté par l'équipe ; ne pas les
commander pour cette version.
