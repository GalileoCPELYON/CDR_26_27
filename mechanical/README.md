# Mécanique — CAO SolidWorks

CAO du robot principal, au format **SolidWorks 2026** : un fichier enregistré en
2026 ne s'ouvre plus en 2025 ou avant. Toute l'équipe ouvre et enregistre donc
en **SolidWorks 2026** (décidé en équipe, octobre 2026) ; changer de version se
décide en équipe et se fait d'un coup sur tout le dossier.

`ROBOT.SLDASM` est la racine : tout fichier du dossier doit en être atteint (voir « À faire »).

| Chemin | Contenu |
|---|---|
| `ROBOT.SLDASM` | assemblage général : châssis, 2 groupes moteur, ascenseur, 2 modules d'odométrie ; plan `Avant` et repère `base_footprint` |
| `squelette.SLDPRT` | plans et esquisses de référence, cotés depuis `robot.yaml` (voir plus bas) |
| `chassis/` | base roulante, profilés 20×20, patins d'appui réglables à microswitch (`patins/`) |
| `moteur/` | groupe moteur : pas-à-pas, driver MKS, roue et moyeu Banebots, berceau imprimé |
| `encodeurs/` | roues folles d'odométrie : `encodeur.SLDASM` = module complet (portique imprimé, rail MGN12 de 70 mm, ressort, et `encodeur_mobile` : support, chariot, Omron, roue Ø80 à joint torique) |
| `actionneurs/` | module ventouses : structure, pompes, ventouses PIAB B35 ; électrovanne de la pince (`electrovanne_5v_generique`, cotes de la vanne NF 12 V achetée), ventouse `jxd_b20_2` et raccord `raccord_coude_m5_cannele` de la pince v2 |
| `capteurs/` | capteur fin de course, microswitch, ToF Pololu 3692 (VL53L4CD) |
| `ascenseur/` | ascenseur (rail MGN9, courroie GT2, moteur et poulies) et son module ventouses (`ventouse_ascenseur` : pince v2 sur l'AX-12, voir « Pince ventouses v2 »), repris de l'ancien `CAO/` |
| `enveloppe/` | capot plexi, mât lidar/balise, écran, BAU, interrupteur (voir « Enveloppe extérieure ») ; `dxf/` découpe laser, `stl/` impression, `source/` script CadQuery qui génère tout |
| `pince_tiroir.md` | cahier des charges CAO de la pince à tiroir (porte en un voyage) : exigences, états à contrôler, livrables |
| `_templates/` | modèles de pièce, d'assemblage et de mise en plan A3 (MMGS) |

## Couleurs

Pièces imprimées en blanc, au niveau de la pièce (pas de surcharge
d'apparence dans les assemblages).

## Conventions

- **Noms** : minuscules, sans espace ni accent, `_` entre les mots, sans
  préfixe d'année ni de projet (`cdr2026_…`). Une pièce du commerce porte son
  nom de base : `<fabricant>_<référence>` (`piab_b35`, `omron_e6b2_cwz1x`).
  Seule exception : `ROBOT.SLDASM`, la racine.
- **Renommer, déplacer** : jamais depuis l'explorateur. Les assemblages
  retrouvent leurs pièces par chemin relatif ; utiliser *Pack and Go* ou
  *Renommer* dans SolidWorks, qui mettent à jour les parents.
- **Pas de lien externe** : pas de pièce dérivée ou d'édition dans le contexte
  vers un fichier hors de ce dossier ; un STEP s'importe **sans** 3D
  Interconnect, en pièces SolidWorks enregistrées ici.
- **Nouveau fichier** : à partir des modèles de `_templates/` ; renseigner les
  propriétés Auteur, Matériau, Procédé, Référence fournisseur.
- **Avant de pousser** : `python3 tools/solidworks/audit_references.py mechanical`
  ne doit signaler aucun problème (références hors de `mechanical/`, fichiers
  manquants, noms non conformes).
- **Renommage en masse** : macro `tools/solidworks/renommer_references.bas`
  pilotée par `tools/solidworks/renommage_mechanical.tsv`.

## Git

Les fichiers SolidWorks sont binaires : git ne les fusionne jamais
(`.gitattributes`). On se prévient avant de modifier un fichier, on fait
`git pull` avant d'ouvrir SolidWorks et on pousse dès la modification finie.
En cas de conflit, garder une des deux versions (`git checkout --ours` ou
`--theirs`) et refaire l'autre modification à la main.

## Repère du robot

Dans `ROBOT.SLDASM`, le robot est posé comme SolidWorks l'attend :
**+Y SolidWorks = haut** (z ROS), **+Z SolidWorks = avant** (x ROS),
**+X SolidWorks = gauche** (y ROS). L'origine est `base_footprint` : au sol, sous
le milieu de l'axe des roues. Les vues standard disent donc ce qu'elles montrent
(`Face` = l'avant du robot, `Dessus` = le robot vu d'en haut) et les trois plans
d'origine ont un sens :

| Plan | Sens |
|---|---|
| `Top Plane` | le sol, Y = 0 : roues motrices et roues d'odométrie y sont tangentes |
| `Right Plane` | plan de symétrie gauche/droite |
| `Front Plane` | plan vertical de l'axe des roues |

Toutes les cotes ci-dessous sont dans ce repère. `chassis.SLDASM` et
`moteur.SLDASM`, ouverts seuls, gardent leur repère d'origine (décalé de 1 m) :
seul `ROBOT.SLDASM` fait foi.

| Élément | Hauteur (Y) ou position |
|---|---|
| Dessous / dessus de la plaque | 2,5 / 7,5 mm |
| Bas des patins | 0,5 mm, aux quatre coins |
| Axe des roues motrices | Y = 36,5, Z = 0, voie 180 mm |
| Axe des roues d'odométrie | Y = 40, Z = 0, voie 323 mm (milieu du joint) |
| Haut du robot (profilés) | 337,5 mm |

La ligne d'axe (Z = 0) est celle que la plaque définit déjà : encoches, fentes,
perçages M4 et M5 sont tous centrés dessus, à 0,67 mm vers l'arrière du milieu
de la plaque.

- Plan `Avant` : face avant des deux profilés avant (`profile_2020_330-6` et `-7`).
- Système de coordonnées `base_footprint` : sur l'origine, X ROS vers +Z,
  Y ROS vers +X, Z ROS vers +Y.

L'ascenseur (`ascenseur/ascenseur_module_ventouse`) est contraint sur les faces
intérieures des profilés avant : rail MGN9 en appui sur la face intérieure de
`profile_2020_330-7`, bas du rail au bas du profilé, rail centré sur le profilé.
Les faces d'appui des deux rails sont à 220 mm, l'écart entre les faces
intérieures des profilés.

## Squelette

*Non inséré dans `ROBOT.SLDASM`. Y haut comme lui, mais son X est l'avant du
robot, pas son Z ; ses cotes ci-dessous ne suivent plus le robot réel : à
réaligner ou à retirer.*


Origine = `base_footprint` : au sol, à l'aplomb du milieu de l'axe des roues.
Axes : X SolidWorks = x ROS (avant), Y SolidWorks = z ROS (haut),
−Z SolidWorks = y ROS (gauche).

| Élément | Cote | Clé de `robot.yaml` |
|---|---|---|
| Plan bas chassis | 35 mm au-dessus du sol | `robot.footprint.ground_clearance` |
| Contour chassis | 250 × 300 mm, face avant à 125 mm | `robot.footprint.length_x`, `width_y`, `front_contact_offset` |
| Axe des roues | 220 mm d'entraxe, à 35 mm du sol | `robot.drive.wheel_separation`, `wheel_radius` |
| Plan LiDAR | 380 mm au-dessus du sol | `robot.drive.wheel_radius` + `robot.sensors.lidar.z` |
| Face plaque ventouses | x = 125 mm | `robot.footprint.front_contact_offset` |

`software/ros2_ws/src/galileo_config/config/robot.yaml` reste la source unique
des dimensions utiles au logiciel : une cote qui change là change ici.

## Réglages SolidWorks par poste

*Options du système* :
- *Importer* : désactiver 3D Interconnect.
- *Références externes* : cocher « Rechercher les références externes dans les
  emplacements de fichiers ».
- *Emplacements des fichiers* :
  - *Documents référencés* : ajouter `<dépôt>\mechanical`.
  - *Modèles de document* : mettre `<dépôt>\mechanical\_templates` en premier.

## Fabrication

Le robot sort de l'imprimante 3D, sauf les pièces du commerce et la plaque. Pièces
imprimées en PETG, blanc, 100 % de remplissage ou 6 périmètres pour celles qui portent.

| Pièce | Qté | Procédé | Note |
|---|---|---|---|
| `moteur/moteur_berceau` | 2 | PETG | **posé sur un flanc** : les couches suivent les efforts |
| `encodeurs/encodeur_portique` | 2 | PETG | **posé sur la face latérale intérieure** (z = 4, sans poches) : l'arche reste d'un seul tenant dans les couches, poches et bossage vers le haut, sans support |
| `encodeurs/encodeur_support_mgn12` | 2 | PETG | |
| `encodeurs/roue_odometrie` | 2 | PETG | + joint torique |
| `chassis/patins/support_patin_reglable` | 4 | PETG | |
| `chassis/patins/patins` | 4 | POM ou PETG + ruban PTFE | la seule pièce qui frotte |
| `ascenseur/ventouse_ascenseur_structure` | 1 | PETG | 244 × 240 mm, **face avant à plat**, sans support : plateau de 256 mm |
| `ascenseur/bloc_pompes` | 1 | PETG | face avant (Z = 8,6) à plat ; ponts sur le dos, supports sous les semelles ; 4 périmètres, 30 % gyroïde ; + 6 inserts M3 |
| `ascenseur/capot_avant_pompes`, `capot_arriere_pompes` | 1 + 1 | PETG | à plat ; + 4 inserts M3 (carte) |
| `ascenseur/support_dynamixel`, `soutien_profile_horizontal` | 1 + 2 | PETG | |
| `ascenseur/support_moteur_ascenseur` | 1 | PETG | 18,7 cm³ ; **posé sur la semelle** : flasque et gousset debout, sans support |
| `ascenseur/entretoise_traverse` | 2 | PETG | 6,8 cm³ ; posée sur une face d'appui, fenêtre vers le haut |
| `ascenseur/poulie_haute_support` | 1 | PETG | 5,0 cm³ ; posé sur la semelle |
| `ascenseur/accroche_courroie_bloc`, `accroche_courroie_machoire` | 1 + 1 | PETG | 13,5 + 1,9 cm³ ; bloc posé sur la face arrière (tenon en haut) ; mâchoire posée sur le dos, rainures GT2 vers le haut ; + 2 inserts M3 |
| `ascenseur/fin_course_ascenseur_support` | 1 | PETG | 7,0 cm³ ; posé sur la face arrière |
| `chassis/chassis_base` | 1 | **aluminium, découpe à commander** | 330 × 220 mm, seule pièce non imprimable |

La plaque reste en aluminium : en PETG, il faudrait 16 mm d'épaisseur pour la même
raideur (5 mm × ∛33), et le robot est à 2,5 mm du sol. Elle se fait découper
(laser ou jet d'eau), puis les M5 se taraudent à la main.

Calculs SolidWorks Simulation sur la pièce seule, réactions contrôlées à chaque fois.
Matière supposée pleine : ne pas descendre sous le remplissage indiqué. Repères pour le
PETG (limite ≈ 50 MPa, moins entre les couches) : viser moins de 15 MPa en choc et
moins de 5 MPa sous charge permanente, à cause du fluage.

| Pièce | Cas | Contrainte max | Flèche max |
|---|---|---|---|
| `moteur_berceau` | 90 N sur la roue (choc) | 3 à 12 MPa | 0,05 à 0,23 mm |
| `moteur_berceau` | 30 N (usage normal) | 1 à 4 MPa | 0,02 à 0,08 mm |
| `support_patin_reglable` | 60 N sur le patin (choc) | 3,2 MPa | 0,03 mm |
| `encodeur_support_mgn12` | 30 N sur l'Omron (choc) | 3,3 MPa | 0,05 mm |
| `encodeur_portique` (ancien, tétons) | 30 N sur la traverse (tétons en butée) | 2,5 MPa | 0,08 mm |
| `encodeur_portique` (ancien) | 20 N latéral sur le rail | 3,7 MPa | 0,14 mm |
| `encodeur_portique` (ancien) | 20 N avant/arrière sur le rail | 2,8 MPa | 0,14 mm |

Le portique en arche n'a **pas** été recalculé (étude Simulation lancée par l'API sans
résultat exploitable) ; à refaire dans l'interface avec les trois cas ci-dessus. Calcul à
la main de la traverse seule, poutre encastrée de 66 mm, 30 N au milieu, section 23 × 8 mm
affaiblie au droit du lamage : ≈ 1,4 MPa et ≈ 0,02 mm.

Fourchette du berceau : pied tenu par ses seules vis, ou pied entièrement encastré. La
réalité est entre les deux. L'ascenseur n'est pas calculé : il n'est pas figé.

## Groupe moteur

`moteur/moteur_berceau` : berceau en PETG imprimé, 97 g, un par moteur, identique à
gauche et à droite. Le moteur est logé dans un U (flasque, deux flancs de 7 mm, fond)
qui travaille en caisson, parce qu'une équerre mince ne convient pas à un plastique :
la même pièce en 3 mm de PETG aurait fléchi de 1,5 à 3 mm sous le poids du robot, et
monté à 54 MPa en choc.

- Le moteur est tenu par sa **face avant** (4 × M3 fraisées, carré de 31 mm, centrage
  Ø22,5) et le berceau sur la plaque par **4 M5** dans les taraudages déjà faits
  (X ±69,8 et ±25,8, Z ±47). La plaque ne change pas pour ça.
- La charge de la roue suit un trajet droit : sol, roue, arbre, face du moteur,
  flasque, flancs, pied, plaque.
- Le flasque fait 5 mm, pour laisser de la matière sous les têtes fraisées : la face du
  moteur est à X = ±73, la face roue du flasque à X = ±78, le bord de la fente. La roue,
  centrée dans sa fente, passe à 1,3 mm.
- L'axe du moteur est à 29 mm au-dessus de la plaque. Le fond passe sous le moteur à
  0,5 mm : seul le flasque le tient. Rien ne touche le MKS, qui dépasse à l'arrière, et
  le pied est ouvert dessous pour ses fils.
- Arbre, moteur, MKS et roue sont coaxiaux, sur la ligne d'axe.
- Roue en prise directe, à 17 mm de la face. Le point faible n'est pas le berceau mais
  l'arbre et le roulement du moteur : effort nominal 15 à 25 N, contre 28 N à 20 mm
  annoncés par les vendeurs de NEMA 17 de 40 mm ; à 90 N, environ 160 à 205 MPa dans
  l'arbre Ø5 (calcul à la main), acceptable en choc seulement. Fiche du moteur à vérifier.
- Après quelques heures, resserrer les M3 et les M5 : le PETG se tasse un peu sous les
  têtes.

Pour démonter : les 4 M5 par le dessus, et le groupe (moteur, MKS, berceau, roue) sort
d'un bloc par le haut, la roue passant dans sa fente.

## Contact au sol

Le robot est bas : plaque à 2,5 mm de la table. Il porte sur ses deux roues motrices,
et quatre patins d'angle (`chassis/patins`) l'empêchent de basculer. La plaque a des
fenêtres de 20 × 20 mm pour les laisser passer.

Les patins sont à **0,5 mm au-dessus du sol**, pas au contact. Si les six appuis
étaient à la même hauteur, le robot reposerait sur une partie seulement d'entre eux,
et une roue motrice pourrait se retrouver peu chargée. Avec 0,5 mm, les roues portent
toujours et le robot bascule de ±0,3° (0,5 / 97), soit ±0,8 mm à la plaque ventouses.
Sous 0,3 mm, les défauts de la table et de la plaque mangent le jeu. Plus de 1 mm : le robot bascule pour rien.

Le réglage est celui de l'origine : chaque support glisse le long de son profilé, 2 vis
à desserrer. Dans `chassis.SLDASM`, ils sont libres en hauteur de la même façon. Marge
vers le bas : 4 à 5 mm, le levier du microswitch vient ensuite sur la plaque.

La plaque ne descend pas plus bas que 2,5 mm : patin de 3 mm + 0,5 mm de jeu, le patin
dépassant la plaque de 2 mm. Le centre de gravité y gagne 7 mm et le robot
7 mm de marge sous les 350 mm.

Le patin frotte, là où une bille roulerait : choisir un matériau glissant (POM,
ruban PTFE) et l'essayer sur la table.

## Odométrie

Deux modules `encodeurs/encodeur.SLDASM` identiques, sur la ligne d'axe, roue
vers l'extérieur ; le droit est le gauche tourné de 180° (rail vers l'avant à
gauche, vers l'arrière à droite). Seule la roue traverse la plaque ; rien ne
dépasse du périmètre.

La roue coulisse sur un **rail vertical** : une translation pure, donc la hauteur
ne se lit pas sur l'encodeur. Un bras oscillant, plus simple et plus bas, y
ajouterait 0,67 mm de lecture par mm de hauteur : il a été écarté pour cette raison.
Le point à mesurer est le frottement du chariot : force de glissement à la balance,
rail vertical, à comparer aux ≈ 5 N d'appui.

- `roue_odometrie` **Ø78**, gorge Ø74 × 3,4 pour un joint torique 72 × 3 (extérieur
  Ø80), moyeu Ø14 vers l'**intérieur**, vis pointeau M3. Le joint seul touche,
  au milieu du flanc : voie fixe de 323 mm. Le diamètre est imposé : l'Omron (Ø40)
  est coaxial à la roue, et pour qu'il reste au-dessus de la plaque l'axe doit être
  à ~30 mm du dessous de la plaque.
- `encodeur_support_mgn12` (imprimé) : palier qui reçoit l'Omron (alésage Ø41,
  3 × M3 × 8 par l'avant, paroi de 4 mm) et se visse **directement** sur un chariot
  MGN12C (4 × M3 × 8 tête basse DIN 7984, mises par l'intérieur de l'alésage, sur
  4,5 mm de matière, c'est-à-dire la limite permise par l'Omron juste derrière).
  Lamage Ø10 × 5 sur le dessus pour le ressort (plus de téton) ; le dessus plat est la
  face de butée haute. Quatre chanfreins à 45° sur les coins pour l'alléger, imprimables
  sans support. Le dessous garde un plat, qui sert de butée basse.
- `encodeur_portique` (imprimé, ≈ 90 g, 85 mm de haut au bossage) : **arche d'un seul
  tenant** fermée par la plaque, autour de la partie mobile ; esquisses entièrement
  définies (contour polygonal coté sommet par sommet). Repère = repère de
  `encodeur.SLDASM` (plaque à Y −25,44).
  - Montants effilés (avant : X −40 → −34, arrière : X 55 → 47, du pied au sommet), raccordés
    aux pieds par des congés R8 ; angles extérieurs du haut en R10 ; angles intérieurs R6
    (avant) et R4 (arrière : R6 mordait de 0,2 mm sur le bout du rail).
  - Traverse de 8 mm, **dessous à Y 48,96 = butée haute** : le support s'y pose après
    +9,9 mm. Lamage Ø10 × 6,04 pour le ressort sous un bossage Ø14 × 3 (bossage en retrait
    de 1 mm de la face, pour ne pas lui être tangent). Elle est tenue aux deux bouts, là où
    un bras en porte-à-faux pliait de plus de 2 mm à 30 N.
  - Passage du câble de l'Omron : la traverse s'arrête à z = 27 sur X −20,5 à 33,5, fond de
    lumière en R3.
  - Montant arrière : face d'appui du rail MGN12 de **70 mm** à X 39,5, 3 inserts M3 à chaud
    Ø4 à 10, 35 et 60 mm du bas.
  - Pieds : 4 × M4 dans la plaque (mêmes trous qu'avant), bouts arrondis R6 vus de dessus,
    nez R3 ; **lamages Ø8** au droit de chaque vis, du pied jusqu'en haut : appui plat de la
    tête et accès de la clé à travers les raccords.
  - Poches de 2 mm sur la face extérieure (z = 34) des deux montants, bord de 2 mm qui suit
    l'effilement, coins R1,5 ; chanfreins de 0,8 mm sur toutes les arêtes des deux faces
    latérales.
- Ressort de compression entre le support et la traverse (`ressort_odometrie`
  n'est qu'une représentation), à acheter : **fil 0,6 × Ø ext. 9 × 40 mm**
  (à défaut Ø ext. 8), inox 304 ou acier 65Mn, lot de 10 sur AliExpress
  (« compression spring 0.6 × 9 × 40 »). Monté à 21 mm : ≈ 0,15 N/mm,
  ≈ 2,9 N de précharge plus le poids de la partie mobile (≈ 2,1 N, avec un Omron de
  100 g et un chariot de 25 g, à peser), soit ≈ 5 N au sol ; longueur à bloc
  ≈ 8,5 mm, jamais atteinte : logé dans les deux lamages (5 + 6,04 mm), il est encore à
  11,04 mm quand le support touche la traverse.
- `chassis_base` : `Passage encodeurs` + `Debattement odometrie`, une encoche de
  72 mm ouverte sur le bord par roue. À 62 mm, la roue Ø80 touchait les extrémités de
  l'encoche dès 0,2 mm de descente. `Fixation portique` : 4 trous de plus ; les 8 trous
  M4 sont percés Ø3,3 et **taraudés** : avec 2,5 mm sous la plaque, un écrou (3,2 mm)
  frotterait sur la table.
- Course : au repos, le chariot est déjà 7 mm plus haut sur le rail, parce que la
  plaque est descendue et pas la roue. Il reste **+9,9 mm** (le dessus du support se
  pose sous la traverse) et **−10,5 mm** (le support se pose sur la plaque). Le chariot
  reste sur le rail aux deux butées (4 mm sous le haut du rail en butée haute).
  Vérifié dans `encodeur.SLDASM` à +9,9 / +5 / −5 / −10,5 mm et dans `ROBOT` au repos :
  aucune interférence entre pièces rigides. Le ressort est un cylindre figé : il rentre
  dans le support (et touche l'Omron au-delà de +5 mm), ce que le vrai ressort, comprimé,
  ne fait pas.

Le rail reste à 34 mm de l'axe de la roue, 2 mm plus loin qu'à l'origine pour épaissir
le support, et le ressort à sa place. Les rapprocher de la roue réduirait le jeu de la
roue d'environ 0,015 mm et le couple sur le chariot d'un quart, sans effet notable sur
le frottement.

Rail de **70 mm** : pas une longueur standard (100, 150, 200 mm…) ; le commander coupé à
70 mm avec des bouts égaux (règle des fabricants, E = (70 − 2 × 25) / 2 = 10 mm), soit
des perçages à 10, 35 et 60 mm, MGN12 (12 mm de large), chariot MGN12**C**. Un rail de
100 mm recoupé d'un seul côté aurait ses trous à 12,5 / 37,5 / 62,5 : dans ce cas,
déplacer les inserts du portique (`Inserts M3 rail`). `mgn12_rail` : configuration
`70 mm` ajoutée à la main ; le modèle, comme en 80 mm, ne porte que les trous d'extrémité.

Liste d'achat (ressort, rail, visserie) : [`achats.md`](achats.md).

Montage, dans l'ordre :

1. Inserts M3 dans le montant arrière du portique ; rail vissé (M3 × 8), chariot dessus.
2. Support vissé sur le chariot depuis l'alésage (clé coudée de 2,5) : il entre dans
   l'anneau par le côté.
3. Omron dans l'alésage (3 × M3 × 8), puis la roue et son joint.
4. Ressort dans les deux lamages, module posé sur la plaque, 4 × M4 × 10 sans écrou,
   clé passée par les lamages Ø8.

Pour voir la suspension travailler : la partie mobile (`encodeur_mobile` : support,
chariot, Omron, roue, joint) coulisse sur le rail dans `encodeur.SLDASM`, et les deux
modules sont **flexibles** dans `ROBOT` ; glisser la roue à la souris. Rien
n'arrête le mouvement aux butées : dans *Déplacer le composant*, activer *Détection
de collision* et *Arrêter à la collision*, ou rester entre −10 et +9,9 mm. Les limites
de distance créées par l'API figeaient la glissière : il n'y en a pas. Le ressort
n'est qu'un cylindre fixé au portique : il rentre dans le support quand la roue monte,
sans se comprimer. Remettre la roue au repos (annuler, ou Y = 40 mm dans `ROBOT`)
avant d'enregistrer : `ROBOT` garde la position enregistrée.

## Support de l'AX-12 (pince ventouses)

`ascenseur/support_dynamixel` : équerre imprimée posée **sur le dessus** du profilé
horizontal de l'ascenseur, et non plus vissée devant lui. La plaque ventouses
recule de **25 mm** (face des ventouses à Z = 146,4 dans `ROBOT`, contre 171,4) ;
le périmètre au départ passe d'environ 1169 à 1135 mm (≤ 1200).

- Semelle 80 × 25 × 5 mm, avant affleurant la face avant du profilé, 2 × M5 dans la
  rainure du dessus (X ±30) ; tenon de 5,8 × 1,5 mm dans la rainure pour l'alignement.
- Dos de 5 mm derrière l'AX-12, affleurant la face arrière du profilé + 5 mm ; 10 trous
  Ø2,4 au motif du dos de l'AX-12 (vis M2). Deux joues de 4,5 mm de part et d'autre.
- AX-12 **palonnier en bas** : son axe est à 16,84 mm au-dessus du profilé. Le chariot
  de l'ascenseur a été descendu d'autant (contrainte limite, aujourd'hui `Course ascenseur` : voir « Mouvements et
  contrôles ») pour que plaque et ventouses gardent leur hauteur dans `ROBOT`.
- Reculer davantage ne sert à rien : le dos de la plaque est à 15 mm de la face avant
  du profilé, ses tétons arrière à 6 mm, et les raccords des ventouses passent là.
- L'AX-12 est retourné : c'est un décalage du zéro du servo, pas un changement de pièce.
- 32 g de PETG ; imprimé posé sur le dos, sans support.

## Pince ventouses v2 (plaque sur l'AX-12, pompes au-dessus)

Deux ensembles :

- **La plaque** `ascenseur/ventouse_ascenseur_structure`, qui tourne avec l'AX-12 : six
  ventouses et quatre ToF, rien d'autre. 244 × 240 mm, 160,1 cm³ (≈ 203 g de PETG). Plaque,
  ventouses et ToF forment le sous-assemblage rigide `ascenseur/plaque_ventouses.SLDASM`,
  dans `ascenseur/ventouse_ascenseur`.
- **Le bloc pompes** `ascenseur/pompes_pince.SLDASM`, **fixe sur le châssis** depuis
  novembre 2026 (voir « Porte en deux voyages ») : un bloc imprimé `bloc_pompes` avec
  6 pompes couchées (3 étages × 2), 6 électrovannes à l'arrière et la carte de la pince
  (fictive) sur le capot arrière, posé par ses deux pieds sur une traverse 2020 de 174 mm
  (`profile_2020`, configuration `174mm`) fixée entre les deux montants droits (X −120).
  Il ne monte plus avec l'ascenseur. Bloc 105 cm³ (≈ 135 g), capots 36 g.

Structure de `ventouse_ascenseur` : l'AX-12 (`ax12-1`) et `support_tuyaux_pince` y sont
**fixes** ; `plaque_ventouses` est libre autour de l'AX-12 (palonnier coaxial à
`Axe rotation`, face contre la plaque, angle limite 0 à 90°). La plaque ne doit pas être
fixe : c'est ce qui empêchait la rotation dans les versions précédentes.

Macros : `tools/solidworks/pince/` (à importer dans l'éditeur VBA, fichiers en Windows-1252).

### Plaque

Repère : origine sur l'axe de l'AX-12, x = X `ROBOT` (latéral), y vers le haut, z vers
l'avant ; z = 0 ↔ Z `ROBOT` 123. Dans la pièce : X pièce = −y, Y pièce = x, Z pièce = z.

| Élément | Cote |
|---|---|
| Voile | 244 × 240 mm (bords à y ±120, x ±122), z 5 à 8,15 (3,15 mm), coins R35 ; dos (z = 5) contre le palonnier, face avant plate |
| Dégagement raccords coins | rebord (3,5 mm, z −1 à 5) ôté dans les 4 coins sur |y| 105 à 115, |x| 87 à 105, pour les raccords des rangées haute et basse (rebord ramené à y ±116,5, coins R35 : le raccord y entrait de 10,8 mm³) ; feature `Degagement raccords coins` |
| Ventouses | x ±100, y −110 / 0 / +110 ; rangée du milieu : JXD B20-2 (`actionneurs/jxd_b20_2`, lèvre Ø24) ; rangées haute et basse : `actionneurs/ventouse_soufflet_d20` (lèvre Ø20, même col Ø14,5 × 5, même alésage Ø5, même hauteur 19 mm, référence **à choisir**), bord de lèvre à y ±120, dans le contour ; col Ø14,5 au fond d'un lamage Ø14,8 × 1 de la face (z 7,15), tenu par un raccord coudé cannelé M5 (`actionneurs/raccord_coude_m5_cannele`) vissé par l'arrière à travers un trou Ø5,3 dans l'alésage Ø5 de la ventouse (≈ 2,8 mm de filet dans le caoutchouc) ; corps du raccord contre le dos du voile (z 5 à −3, comme l'ancien raccord), cannelure vers le centre ; lèvres à z 26,15 (Z `ROBOT` 149,2) |
| Course des ventouses | libre : rien devant la face (z 8,15) ; écrasement de la B20-2 non publié : à mesurer (la pierre s'arrête au plus tard à z 14,15, sur le col) |
| ToF | colonne x = −55, y 110 / 0 / −110, plus un 4e en x = +55, y −110 (rangée du bas) : la paire du bas, 110 mm d'entraxe, donne le cap de la pile, θ = atan((d₊ − d₋) / 110) ; le 4e est le symétrique du ToF du bas par x = 0, tourné de 180° pour garder la lumière des fils côté extérieur ; Pololu au fond d'un logement de la face (fond à z = 6), capteur affleurant (z 8,2) ; 2 vis M2 autotaraudeuses, fils par une lumière |
| Ajour de la case du bas, colonne centrale | ramené à x ±43 (au lieu de −43 à +64) pour laisser la semelle du 4e ToF |
| Passages tuyaux | fentes des nervures horizontales x ±77 à 89 (deux tubes), et des nervures verticales : x = −68 pour y −61 à −78 (tubes de gauche), x = +68 pour y −79,5 à −96,7 (tubes de droite) ; nervure conservée sur 1,5 mm côté voile (z 3,5 à 5) ; features `Passages tuyaux` et `Passages tuyaux sortie cut` |
| Sortie des tuyaux | pont imprimé derrière la case centrale du bas : x −63 à −53, y −58 à −99,5, z −14 à −8, sur deux pieds (sur la nervure y = −58 et en y −97,5 à −99,5, jusqu'au voile) ; 6 trous Ø4,4 suivant z en x = −58, y −62,5 / −68,9 / −75,3 (tubes de gauche, haut → bas) puis −81,7 / −88,1 / −94,5 (tubes de droite) ; chaque tube court dans la plaque, se courbe (r 10) entre la nervure et le pont et sort vers l'arrière ; features `Pont sortie tuyaux`, `Pieds pont sortie`, `Trous pont sortie cut`, `Amincissement pont sortie` |
| Gravure | mot GALILEO (lettrage du club seul), 92 × 15 mm, 0,6 mm en creux sur la face avant ; centré en x = 0, y = +30 (entre l'axe de l'AX-12 et la rangée du haut), lisible robot vu de face ; contours dans l'esquisse `Esquisse gravure GALILEO` |
| Arrière | rebord, nervures (y ±58, x ±68) et anneau r 46 à 50 autour de l'AX-12, z −1 à 5 ; passages de tuyaux dans les nervures ; seul le pont de sortie dépasse derrière z = −1 |
| Ajours | 13 grandes fenêtres arrondies, une par case, voiles de 4 mm le long des nervures |
| Palonnier | 4 × M2 × 6 par l'avant (carré de 8 mm à 45°), dégagement Ø9 du moyeu ; axe de référence `Axe rotation` |

Impression : face avant à plat sur le plateau (256 mm), sans support.

### Bloc pompes

Repère de `pompes_pince` : l'ancienne origine du corps de l'AX-12 (pieds à Y −16,8, sur le
dessus du profilé), X latéral, Y haut, Z avant. Dans `ROBOT`, le bloc est **fixe**, tourné de
−90° autour de Y (avant du bloc vers −X, largeur suivant Z) : origine en (−129 ; 136,84 ;
−1,5), soit X −139,6 à −78,9 (carte comprise), Y 120,1 à 267,6, Z −83,5 à 80,5. Il pose sur
`profile_2020-1` (configuration `174mm`, X −130 à −110, Y 100 à 120, Z −86,3 à 87,7), entre les
faces intérieures des montants droits avant (`profile_2020_330-6`) et arrière (`-5`), à fixer
par taraudage des bouts ou équerres (non dessinées). Jeux : 2,8 mm au montant arrière,
7,2 mm au montant avant, ≈ 2,2 mm (calcul sur les boîtes) au soutien du profilé mobile qui
passe à côté, 15 mm sous le BAU, 13 mm sous la traverse du Graal ; aucune interférence sur
toute la course.

| Élément | Cote |
|---|---|
| Encombrement | X ±82, Y −16,8 à 130,8 (au-dessus de l'axe), Z −36,5 à 10,6 (carte jusqu'à −50,1) : rien sous le profilé, 16 mm seulement derrière lui ; angles arrondis |
| Allègements | pieds en U, ajours dans le dos (au-dessus et au-dessous de la ligne d'appui des pompes) et dans les étagères (de part et d'autre de la ligne d'appui) ; parois et étagères de 2 mm |
| Pompes | couchées (axe X), 2 par étage, embout vers l'arrière ; fils par six passages 5 × 8 mm dans le dos (X ±4,3 à 9,3), à côté des cosses ; logements de 27,6 × 73,1 mm (5 mm pour les fils côté cloison centrale) ; tenues entre le dos et le capot avant |
| Électrovannes | derrière le dos, une par pompe, entre deux nervures, butée côté centre ; logement de 13,5 mm (Z −34,5 à −21) pour la vanne NF de 20 × 15 × 13, corps à X ±10 à 30 (embout à 5 mm de l'embout IN de la pompe) ; calées côté centre par deux plots aux coins du corps (X ±5,5 à 9,6), le milieu restant libre pour la mise à l'air et les fils ; tenues par le capot arrière ; embout Ø3 × 7 vers celui de la pompe (le T se loge entre les deux) |
| Pieds | X ±44 à 56, posés au-dessus du profilé de part et d'autre du support de l'AX-12 ; 2 × M5 dans la rainure du dessus (écrous marteaux), à X ±63 |
| Capot avant | 2 mm, 4 × M3 dans des inserts (oreilles du bloc) ; une barre par étage appuie sur l'axe des pompes |
| Capot arrière | 2 mm (Z −36,5 à −34,5, reculé de 1,5 mm pour la vanne de 13 mm), 2 × M3 dans le montant central ; six fentes 5,3 × 12 mm (X ±4,3 à 9,6) en face du bout des vannes pour les fils des vannes et des pompes vers la carte ; 4 bossages à inserts pour la carte (26 × 64 mm, composants jusqu'à Z `ROBOT` 56,5) |
| Échappement | une lumière dans chaque paroi d'extrémité |

Montage : visser le bloc sur la traverse, glisser les pompes par l'avant (face −X, côté flanc
droit : 22 mm jusqu'au plexi, démonter le flanc), poser le capot avant ; glisser les vannes
par l'arrière, raccorder, poser le capot arrière et la carte.

### Support de tuyaux et tracé

`ascenseur/support_tuyaux_pince` (dans `ventouse_ascenseur`, fixe, à l'ancienne position de
`pompes_pince` ; il monte avec l'ascenseur) :
bras de 20 × 7,2 mm sous le profilé 2020, d'avant en arrière (Z `ROBOT` 33 à 107,7),
vissé dans la rainure du dessous (1 × M5 × 12 + écrou marteau, X 0, Z `ROBOT` 97,7 ;
tenon de 5,8 × 1,5 mm dans la rainure contre la rotation), et peigne de 56 × 55 × 6 mm
(X −12 à 44, Y `ROBOT` 66 à 121, Z 33 à 39) percé de 6 trous Ø4,2 en diagonale. 29 cm³.

| Tube (ventouse) | Sortie plaque (x, y) | Trou du peigne (X, Y `ROBOT`) |
|---|---|---|
| gauche haut | −58, −62,5 | −6,3 ; 117,1 |
| gauche milieu | −58, −68,9 | 1,9 ; 109,0 |
| gauche bas | −58, −75,3 | 10,0 ; 100,8 |
| droite haut | −58, −81,7 | 18,2 ; 92,7 |
| droite milieu | −58, −88,1 | 26,3 ; 84,6 |
| droite bas | −58, −94,5 | 34,5 ; 76,4 |

Chaque trou du peigne est la position de sa sortie à 45° de rotation, écartée de 1,8 × autour
de (15 ; 67) puis remontée de 27 mm : à mi-course les tubes libres sont presque droits, et la
plaque ne fait que les cisailler de ±45° autour de cette position. Sorties et peigne restent
sous le profilé (Y `ROBOT` ≤ 113) sur toute la course 0 → 90°, c'est ce qui rend les 90°
possibles : un tracé qui sort au-dessus de y = −44 passe devant le profilé (15 mm entre la
plaque et sa face avant) et se coince ; dans les deux sens (±90°) aucun tracé ne tient.

- Tube libre (pont → peigne) : longueur droite + 90 mm de mou, soit 191 / 189 / 190 /
  196 / 202 / 209 mm (gauche haut → droite bas). Couper à la longueur, repérer les tubes.
- **Obsolète depuis que le bloc est sur le châssis** (novembre 2026) : les deux puces
  suivantes décrivent l'ancien côté fixe (peigne → té, bloc sur l'ascenseur). Le nouveau
  tracé, peigne (mobile) → tés du bloc (fixe, X −79 à −95), avec une boucle de service de
  104 mm de course, **n'est ni dessiné ni réservé** : voir « À faire ».
- Côté fixe (peigne → té), **tubes de gauche** : du té, le tube part vers l'arrière dans
  l'axe de l'embout de la pompe (X −45,1), rejoint son couloir derrière le bloc (X −40,5 /
  −45,5 / −50,5 pour haut / milieu / bas, Z `ROBOT` 56 à 60), descend sous le profilé,
  repart vers l'arrière jusqu'à Z 23, passe derrière le peigne et y entre par l'arrière.
  Le tube qui descend le plus bas est le plus à l'extérieur : aucun ne croise un autre.
  Rayon de courbure ≥ 10 mm (PU 4 × 2,5). Ce passage est réservé dans la CAO par
  `zone_tuyaux_gauche_pince` (voir « Zone réservée aux tubes »). Colliers sur le bras.
- Côté fixe, **tubes de droite** : symétriques de la gauche (couloir X +40,5 / +45,5 / +50,5
  derrière le bloc, Z 56 à 60), sauf en bas : le peigne s'étend jusqu'à X +44, donc les
  tubes repartent vers l'arrière **au-dessus du peigne** (Y `ROBOT` 1,6 mm au-dessus de son
  bord haut, 1,7 mm sous le profilé), puis redescendent derrière lui jusqu'à leurs trous.
  L'ancien tracé (couloirs X +88 à +100 à Z 23, puis retour vers l'avant jusqu'aux tés)
  traversait la traverse haute de l'ascenseur (Z 33 à 53) en haut de course : abandonné.
  Réservé par `zone_tuyaux_droite_pince`.
- Le volume derrière la pince, sous le profilé (Z `ROBOT` 20 à 110, Y 40 à 120), doit rester
  libre : à vérifier quand le Pi, la batterie et les cartes seront dessinés.

Simulation (page « Pince Galileo — tubes en rotation ») : forme d'équilibre de chaque tube
(courbe lisse de longueur imposée, encastrée au pont et au peigne, qui minimise la flexion et
évite pièces et autres tubes), recalculée tous les 3° de 0 à 96°. Avec 90 mm de mou : jeu
≥ 0,3 mm avec les pièces, ≥ 0,1 mm entre tubes, rayon de courbure ≥ 9,6 mm jusqu'à 96°
(PU 4 × 2,5 : 10 mm annoncé, donc à la limite). De 50 à 90 mm de mou : aucun contact avec une pièce jusqu'à 90°, les tubes se
touchent entre eux. En sens inverse : tubes tendus et 5,6 mm d'interférence. Obstacles sur
une grille de 2 mm (±1 mm), pas de gravité, pas de frottement.

### Mouvements et contrôles

Pour vérifier les mouvements dans `ROBOT.SLDASM` (glisser à la souris) :

- **Ascenseur** : contrainte limite `Course ascenseur` (chariot ↔ rail, dans
  `ascenseur_module_ventouse`) de **68,77 à 172,77 mm** (cote 120,77, variation ±52), soit
  l'axe de l'AX-12 de **123 mm** (bas de course : plaque et lèvres basses à 3,06 mm du sol)
  à **227 mm** (haut de course : bord haut de la plaque et des lèvres hautes à 347,06 mm,
  sous les 350 mm). Axe = cote + 54,23 mm. Position enregistrée : 120,77 mm, axe à 175 mm
  (hauteur de rotation). Prise d'une pile à 165 mm (rangées à 55 / 165 / 275 mm).
- **Rotation de la plaque** : contrainte limite `Rotation plaque` de 0 à 90°, dans
  `ventouse_ascenseur` : glisser `plaque_ventouses` (ou une ventouse).
- **Sens imposé** par les tuyaux : de 0 à +90° dans le sens trigonométrique vu de face
  (le pont de sortie, en bas à x < 0 au repos, part vers +X). Plage sûre −10° à +93° ;
  au-delà de −15° le pont touche le soutien du profilé (`soutien_profile_horizontal`),
  au-delà de +96° le soutien ou le chariot MGN9. À borner dans l'AX-12 (limites d'angle
  CW/CCW en EEPROM) et pas seulement dans le code. Le sens de la contrainte limite
  SolidWorks n'a pas été vérifié par macro : en glissant la plaque, le pont doit partir vers +X.
- `ascenseur_module_ventouse` (dans `ROBOT`) et `ventouse_ascenseur` (dans le module) sont
  **flexibles** : glisser la plaque la fait monter ou tourner.
- La rotation n'est sûre qu'avec l'axe entre 169 et 181 mm du sol (ventouses à 167,1 mm
  de l'axe, pierre à 169,3 mm, 350 mm en haut) : aucune contrainte ne lie les deux
  mouvements, c'est à la stratégie de le garantir. À 169 mm, le coin d'une pierre unique
  passe 0,3 mm sous le sol (rayon 169,3) : prendre 170 mm. Deux pierres tenues (rangées du
  milieu et du haut) balaient jusqu'à 229,8 mm de l'axe : à 169 à 181 mm, la pierre du haut
  monte à 399 à 411 mm, ce qui n'est permis que dans une zone de construction (pierre hors
  château ≤ 350 mm, FAQ 281). Voir « Porte en deux voyages ».
- Le **sens** obtenu par la contrainte `Rotation plaque` n'est pas garanti : selon la
  position de départ, le solveur résout +89° ou −89° (vérifié par macro, novembre 2026).
  Contrôler qu'à 89° la ventouse basse gauche (`ventouse_soufflet_d20-5`) est passée à
  X ≈ +108 ; sinon, glisser la plaque depuis 45°.
- **Transmission** (`ascenseur_transmission`, voir plus bas) : rigide, elle ne bouge pas ;
  l'accroche, liée au profilé mobile, glisse le long du brin avant de la courroie, qui
  reste une pièce figée (représentation : dans le vrai robot, c'est la courroie qui défile).
- Une contrainte limite laisse la pièce n'importe où dans sa plage : changer la cote
  nominale de `Course ascenseur` ne fait **monter** le chariot que si la nouvelle cote est
  au-dessus de la position courante. Pour redescendre, glisser à la souris.

Contrôles de novembre 2026 (porte en deux voyages) : voir « Porte en deux voyages ». Plus
ancien, contrôlé par `pince_verification.bas` : aucune interférence de la pince dans `ROBOT` à
l'axe 165 mm (0°) et 175 mm (0°, 45°, 90°) ; 215 mm contrôlé avant l'allègement (on n'a
fait qu'enlever de la matière depuis). Rien de la plaque derrière z = −1, sauf le pont de
sortie des tuyaux (z −14, sous le profilé de 0 à +90° : voir le sens imposé ci-dessus)
(le profilé et ses soutiens commencent à −10,3) ni à moins de 46 mm de l'axe derrière le
voile (corps de l'AX-12). Le capot avant du bloc est à 2,7 mm des raccords des ventouses.
Recontrôlé après le passage aux ventouses B20-2 et à la vanne de 13 mm (détection
d'interférences de `ventouse_ascenseur`, plaque à 0°, ±45° et ±90°) : aucune interférence ;
`pompes_pince` seul : aucune.
Périmètre : 1179 mm au départ ; 1399 mm avec une pile au contact des lèvres, 1380 mm
ventouses écrasées (≤ 1400 mm déployé).

Limites :

- Le palonnier de l'AX-12 porte la plaque en porte-à-faux (≈ 0,4 kg avec les ventouses)
  et tout l'effort quand le robot pousse une pile : approche à faible effort, ou palier
  de reprise si l'AX-12 prend du jeu. Aucun calcul de résistance.
- Le bloc pompes, fixe, occupe X −140 à −79, Y 100 (traverse) à 268, Z −86 à 88, côté
  droit du robot : le vérifier quand le Pi, la batterie et les cartes seront dessinés. Le
  volume au-dessus de l'AX-12 est libre.
- Les tuyaux ne sont pas dessinés dans SolidWorks ; leur tracé est fixé par le pont de
  sortie (plaque) et le peigne de `support_tuyaux_pince` (fixe), et vérifié en simulation
  (voir « Tuyaux et rotation »).
- Pompe, vanne et ventouse aux cotes des vendeurs (`fiches_achats/`), à relever à
  réception ; la pompe CAO (`pompe_12v_generique`) a déjà les cotes de la pompe 370
  achetée (Ø27, 58 mm hors embouts). Cotes Pololu approchées.
- **Hypothèses à vérifier à réception** : hauteur du col de la B20-2 (5 mm) et forme du
  soufflet, que le vendeur ne cote pas ; raccord cannelé M5 modélisé en cube de 8 avec
  5 mm de filet et une cannelure Ø4 × 8 (pas de plan vendeur). Si le filet est plus court,
  la ventouse ne tient que par 2 mm de caoutchouc : la coller ou passer à un raccord
  plus long.

### Porte en deux voyages (novembre 2026)

But : une porte (deux pierres debout collées, une couchée dessus, dessous à 320 mm, dessus à
430 mm) avec la pince actuelle, sans nouvel axe. Voyage 1 : les deux pierres du haut d'une
carrière, tenues par les rangées du milieu et du haut, dressées ensemble par l'AX-12. Voyage 2 :
la pierre du haut d'une autre carrière, prise par sa bande basse avec la rangée haute (axe à
123 mm, lèvres hautes à 233 mm, pierre de 220 à 330 mm), montée de 104 mm jusqu'à l'axe 227 mm :
dessous du linteau à 324 mm, 4 mm au-dessus des piliers.

| Modification | Avant | Après |
|---|---|---|
| Course (`Course ascenseur`) | 110,77 à 160,77 mm, axe 165 à 215 mm | **68,77 à 172,77 mm, axe 123 à 227 mm** |
| Fin de course (`Distance79`) | 110,5 mm, bascule à l'axe 165 mm | **68,5 mm** (−42), bascule à l'axe 123 mm |
| Plaque | 244 × 254 mm, 162,5 cm³ | **244 × 240 mm** (bords à ±120 de l'axe), 160,1 cm³ ; rebord dégagé aux 4 coins |
| Ventouses haute et basse | JXD B20-2, lèvre Ø24 (bord à ±122) | **`ventouse_soufflet_d20`**, lèvre Ø20 (bord à ±120), référence **à choisir** |
| Bloc pompes | sur l'ascenseur, haut à axe + 130,8 (357,8 mm à l'axe 227) | **fixe sur le châssis**, traverse 2020 de 174 mm, haut à 267,6 mm |

Dans la plaque de 240 mm : logements des ToF des rangées ±110 jusqu'à y ±119,15 (paroi de
0,85 mm au bord, à surveiller à l'impression), carte Pololu jusqu'à ±118,9 ; lamages des
ventouses à ±117,4 ; pont de sortie des tuyaux (y −58 à −99,5) et nervures inchangés, dans
le contour ; fenêtres de la case centrale haute et basse raccourcies de 7 mm (paroi de 4 mm
gardée) ; semelles des ToF ramenées à ±119,5.

Le bloc ne pouvait pas descendre à axe + 120 en gardant les pompes Ø27 : haut du corps de
l'AX-12 à axe + 38,5, trois étages de 27 mm, donc axe + 119,5 sans aucune paroi (≈ 124 avec
des étagères de 1 mm). Options présentées : pompes plus petites, moins de pompes, bloc sur le
châssis ; l'équipe a choisi le châssis. `support_tuyaux_pince` (peigne) reste sur la pince.

Contrôles dans `ROBOT` (macro, détection d'interférences de tout l'assemblage, moteur compris ;
plus de zone réservée aux tubes, voir « À faire ») :

| Axe (mm) | Plaque | Point haut / bas de ce qui monte | Interférences nouvelles |
|---|---|---|---|
| 123 | 0° | 243,1 / **3,06** (plaque et lèvres basses) | aucune |
| 165 | 0° | 285,1 / 45,1 | aucune |
| 175 | 0° | 295,1 / 55,1 | aucune |
| 175 | 45° | 333,6 / 16,6 | aucune |
| 175 | 89° | 298,5 / 51,6 | aucune |
| 169 | 89° | 292,5 / 45,6 | aucune |
| 181 | 89° | 304,5 / 57,6 | aucune |
| 227 | 0° | **347,06** / 107,1 | aucune |

À 89°, sens vérifié : la ventouse basse gauche passe à X +108 (pont vers +X). Restent les
221 interférences déjà présentes avant ce travail, toutes hors de la pince : modèles internes
du microswitch (patins et fin de course), pince et ascenseur du Graal, écran et cadre dans le
flanc, servo42d, rails MGN12 des encodeurs (< 0,001 mm³), corps multicorps des pompes.

Jeux mesurés (outil Mesurer par macro) : à l'axe 123 mm, plaque à 11,3 mm de `chassis_base`,
peigne à 2,2 mm du moteur de l'ascenseur, 4,2 mm du berceau du moteur de roue gauche et 12,5 mm
du droit, 22,8 mm de `support_moteur_ascenseur` ; fin de course : voir « Transmission ». À
l'axe 227 mm : plaque à 69,1 mm et `support_dynamixel` à 35,0 mm de la traverse haute, peigne
à 92,3 mm, bloc d'accroche à 76,0 mm de la poulie haute, plaque à 14,3 mm du toit.

Périmètre au départ : **1156 mm** (enveloppe convexe, en plan, des points extrêmes de toutes
les pièces de `ROBOT`, tous les 5°, pince du Graal sortie) ; méthode différente de celle qui
donnait 1179 mm, non recoupée, mais aucune pièce ne sort plus qu'avant (lèvres Ø20 au lieu de
Ø24, bloc à l'intérieur).

Points ouverts :

- **Tubes** : le tracé peigne (mobile) → tés du bloc (fixe) n'est ni dessiné ni réservé ; il
  faut une boucle de service sur 104 mm de course, à réserver dans la CAO (comme les anciennes
  zones) et à simuler avec la rotation. Tubes plus longs, volume mort plus grand : temps de
  prise à mesurer.
- **Marge au sol** : 3,06 mm à l'axe 123 mm pour 3 mm exigés ; le robot bascule de ±0,3°
  (±0,8 mm à la plaque, voir « Contact au sol »). Régler la butée logicielle basse à 124 mm
  ou accepter le risque ; la relation 123 → 227 (104 mm) fixe la hauteur du linteau.
- **Ventouse Ø20** : `ventouse_soufflet_d20` est une pièce de principe (profil de la B20-2
  ramené à une lèvre Ø20) ; choisir la référence (JXD B15-2 ou équivalent, lèvre ≤ Ø20, col
  Ø14,5, M5), recoter la pièce et la propriété « Référence fournisseur ». Force théorique à
  −50 kPa ≈ 11 à 13 N par ventouse, contre ≈ 19 N pour la B20-2 : le linteau, tenu par sa
  bande basse avec deux ventouses seulement et en porte-à-faux de 55 mm, est à essayer sur
  une vraie pierre.
- **Hauteur des pierres** : le dressage de deux pierres et le linteau dépassent 350 mm
  (≈ 400 mm pendant la rotation, 434 mm pour le linteau) : seulement au-dessus d'une zone de
  construction (règlement E.1.b, FAQ 281). L'actionneur, lui, reste à 347 mm.
- **Logiciel** (`robot.yaml`, URDF, `gripper_guard`) : course 0–104 mm au lieu de 0–50,
  nouvelles positions, bloc pompes fixe ; à reprendre par l'équipe logiciel.
- `zone_tuyaux_gauche_pince` et `zone_tuyaux_droite_pince` ne sont plus utilisées.

### Contraintes de l'ascenseur (corrigées en novembre 2026)

- `ascenseur_module_ventouse` était sur-contraint : les deux chariots étaient guidés chacun sur
  leur rail (Coïncidente10, Coïncidente11, Largeur2 sur `mgn9h_chariot-2`, en plus de
  `mgn9h_chariot-1`) alors qu'ils sont liés rigidement par le profilé, et `Distance1` cotait
  l'écart entre les deux rails, tous deux fixes. Ces quatre contraintes sont **supprimées**
  (désactivées, pas effacées) : seul `mgn9h_chariot-1` guide le profilé, borné par `Course ascenseur`.
- `ascenseur_graal` dans `ROBOT` : `Coïncidente12` (arête du moteur sur l'arête du berceau du
  moteur de roue) contredisait `Coïncidente8` (support posé sur la plaque) de 1,71 mm. Elle est
  supprimée et remplacée par `Position graal avant-arriere` (plan de face du sous-assemblage à
  961,51 mm du `Front Plane`, position inchangée). Plus aucune erreur de contrainte à l'ouverture.
- La pince graal n'a pas de contrainte de course : rien ne l'arrête quand on la glisse.

## Pince à tiroir (en cours, novembre 2026)

Conception selon `pince_tiroir.md`. État : la **zone réservée** est dans `ROBOT` (par
`ascenseur_module_ventouse`) ; le **berceau**, le patin, le rail et le **chariot** sont
assemblés dans `ascenseur/tiroir.SLDASM`, qui n'est **pas encore inséré** dans `ROBOT`.
Restent à dessiner : dents de la crémaillère, pignon, butée, plaque basse, tête du linteau.
`ventouse_ascenseur` et `support_dynamixel` sont toujours en place.

Trois écarts par rapport à `pince_tiroir.md`, retenus pour le dessin (ils ne sont pas encore
reportés dans le cahier des charges) :

| Exigence | Cahier des charges | Proposé | Raison |
|---|---|---|---|
| D1, D3 | 2 rails MGN12 fixes, à \|X\| ≤ 36 | **1 rail MGN12 mobile** à X +66 à +78, 1 patin MGN12H fixe sur le profilé mobile | Dans l'axe, la courroie de `ascenseur_graal` (X −7,5 à −1,5, Z −66,6 à −53,9, toute la hauteur) ne laisse que 172 mm derrière la plaque, pour 180 à 200 nécessaires. À gauche, rien du Graal ne dépasse X +42 sous Y 280. Un rail profilé seul est déjà une glissière complète : deux rails seraient hyperstatiques. |
| D1, R3 | course 150 mm ; périmètre contrôlé à 0° et 90° | **course 140 mm** ; périmètre à contrôler tous les 5° **pendant la rotation** | Le pire cas est vers 40° (diagonale de la plaque en travers). Modèle en plan, recalé sur 1111 mm au repos : 1419 mm à 150 mm de course, 1399 mm à 140 mm avec la plaque du cahier des charges. |
| P1 | plaque basse 244 × 208 mm, ventouses à X ±100 | plaque coupée au-dessus de la rangée du milieu (**204 × 136 mm**), ventouses à X ±85 | Le haut de la plaque ne porte aucune ventouse. 1362 mm de périmètre au pire angle, et la plaque ne monte plus qu'à 102 mm au-dessus de l'axe. À vérifier : position des tags ArUco sur les pierres. |

### Zone réservée du tiroir

`ascenseur/zone_tiroir` (dans `ascenseur_module_ventouse`, monte avec le chariot ; orange
translucide, **exclue de la nomenclature**) : le volume où logeront le guidage et
l'entraînement du tiroir, **toute la course comprise**, et où aucune autre pièce ne doit
entrer. Ce n'est pas le tiroir : c'est sa place, réservée avant que le Pi et la batterie
ne soient dessinés. Même principe que les anciennes zones des tubes.

Repère de la pièce : celui de `support_dynamixel`. Origine à X 0, sur le **dessus** du
profilé mobile, au milieu de sa profondeur (Z 97,67 dans `ROBOT`) ; axes de `ROBOT`.
Sept corps nommés, un plan, une esquisse entièrement cotée et une extrusion par corps.
Cotes dans `ROBOT`, ascenseur en bas (axe de l'AX-12 à 123 mm) :

| Corps | X | Y | Z | Ce qu'il réserve |
|---|---|---|---|---|
| `Rail course complete` | 66 à 78 | 114,2 à 122,2 | −79 à 261 | rail MGN12 de 200 mm, rentré (−79 à 121) puis sorti de 140 mm |
| `Patin et berceau` | 56 à 97 | 106,2 à 119,2 | 75 à 120,4 | patin MGN12H fixe, centré sur le profilé, et la semelle du berceau |
| `Cremaillere course complete` | 66 à 78 | 122,2 à 130,6 | −59 à 232 | crémaillère de module 1,5 vissée sur le rail |
| `Equerre course complete` | 17 à 55 | 107,2 à 127,2 | 108,7 à 261 | bras qui relie le bout du rail à l'AX-12 de la plaque, **devant** le profilé |
| `Pignon` | 66 à 78 | 127,6 à 190,6 | 55 à 118 | pignon de 40 dents (Ø primitif 60), axe suivant X, à Y 159,1 et Z 86,5 |
| `AX-12 du tiroir` | 20,8 à 66,5 | 106,2 à 172,9 | 68,2 à 105,2 | 2ᵉ AX-12 **debout** sur le profilé (corps vers le bas) et la paroi qui le porte |
| `Butee d'indexage` | −70 à −50 | 106,2 à 131,2 | 87,7 à 121 | appui de la plaque à droite, tiroir rentré |

Variables de la pièce (*Équations*) : `course` = 140, `rail_longueur` = 200, `rail_avant` =
23,33 (bout avant du rail rentré, depuis le milieu du profilé). Les longueurs du rail, de la
crémaillère et de l'équerre en dépendent : changer `course` suffit (essayé à 150 mm).

Contraintes dans `ascenseur_module_ventouse`, toutes **coïncidentes**, sur des plans :
`Zone tiroir avant-arriere` (`Front Plane` de la zone sur `Top Plane` du profilé),
`Zone tiroir hauteur` (`Plan milieu du profile`, 10 mm sous l'origine, sur `Right Plane` du
profilé) et `Zone tiroir lateral` (`Plan bout droit du profile`, à X −90, sur `Front Plane`
du profilé). Pas de contrainte de distance : une distance a deux solutions, et la zone
passait de l'autre côté du profilé quand on déplaçait l'ascenseur.

Contrôlé dans `ROBOT` (détection d'interférences de tout l'assemblage, ascenseur du Graal
compris), course de l'ascenseur à 0,3 / 52,06 / 103,7 mm : la zone ne rencontre que

- `support_dynamixel` (2349 mm³), qu'elle remplacera ;
- `ventouse_ascenseur_structure` (quatre volumes, 494 à 2818 mm³), la plaque actuelle : la
  zone couvre la course du tiroir, et la plaque avancera avec lui.

Aucune interférence avec `ascenseur_graal`, `pompes_pince`, `ascenseur_transmission`, les
moteurs ni l'enveloppe. Jeux contre les pièces fixes, calculés sur les boîtes englobantes
(donc par défaut) sur toute la course :

| Corps | Pièce | Jeu |
|---|---|---|
| `Pignon` | traverse haute de l'ascenseur (Z 32,9 à 52,9) | **2,1 mm**, à partir de 92 mm de course |
| `Patin et berceau` | rail MGN9 gauche | 15,5 mm |
| tous les autres | — | ≥ 18 mm |

La zone a ensuite été affinée (équerre passée devant le profilé, 2ᵉ AX-12 debout au lieu de
couché, semelle du berceau jusqu'à X 97) et **le contrôle refait** aux trois mêmes courses :
mêmes rencontres (`support_dynamixel` 2179 mm³, plaque actuelle), plus 0,1 mm³ avec un
raccord coudé de la plaque actuelle (`raccord_coude_m5_cannele-4`, X 88 à 104), qui
disparaît avec elle. Le 2ᵉ AX-12 n'est plus sous la traverse haute (15 mm devant elle) et
la semelle passe à 3 mm du chariot MGN9 gauche (X 100).

### Berceau et guidage (`ascenseur/tiroir.SLDASM`)

`tiroir_berceau` (PETG, 19,7 cm³, ≈ 25 g) : la pièce fixe du tiroir, sur le dessus du
profilé mobile, à la place de `support_dynamixel`. Même repère que la zone réservée.

| Fonction | Cotes (repère de la pièce : X, Y au-dessus du profilé, Z depuis son milieu) | Rôle |
|---|---|---|
| `Semelle` | X 20,8 à 97, Z ±10, 3 mm | appui sur le profilé |
| `Tenon rainure` | 5,8 × 1,5 mm, toute la longueur | alignement dans la rainure du dessus |
| `Trous M5 profile` | Ø 5,5 à X 52 et X 91,5 | 2 × M5 + écrous marteaux, de part et d'autre du patin |
| `Assise du patin` | X 56 à 88, Z ±22,7 | sous tout le patin MGN12H (45,4 mm), centré sur le profilé |
| `Trous M3 patin`, `Fraisures M3 patin` | Ø 3,4 à X 62 et 82, Z ±10 ; fraisures Ø 6,3 à 90° par-dessous | 4 × M3 × 6 à tête fraisée (DIN 7991), vissées **avant** de poser le berceau |
| `Paroi du servo` | X 20,8 à 25,8, Y 3 à 66,74, Z −29,5 à 7,5 | dos du 2ᵉ AX-12, à 4,8 mm de l'AX-12 de la plaque |
| `Trous M2 servo` | 10 × Ø 2,4, motif du dos de l'AX-12 (celui de `support_dynamixel`) | axe du servo à Y 52,9, Z −11,17 |
| `Gousset arriere`, `Gousset avant` | triangles de 24,2 × 10, épaisseur 3,5 | paroi sur semelle, hors de la tête de la M5 et sous le corps du servo |

Les rangées de vis du patin tombent sur les bords du profilé : l'effort du porte-à-faux
passe directement dans le profilé. La semelle de 3 mm est le point faible (elle est tirée
vers le haut entre les deux M5) : **raideur à vérifier** par calcul ou au banc avec la vraie
masse des pierres (exigence D7). Montage : visser le patin sous le berceau, poser le berceau,
puis monter le 2ᵉ AX-12 par l'arrière de la paroi, tiroir sorti (l'AX-12 de la plaque libère
alors l'accès). Impression : dos de la paroi sur le plateau, sans support.

`tiroir.SLDASM` : `tiroir_berceau`, `encodeurs/mgn12h_chariot` (retourné, face d'appui sur
l'assise) et `encodeurs/mgn12_rail` (configuration `200 mm`, face de fixation vers le haut,
Y 8 à 16). Aucune pièce fixée : le berceau est posé sur les trois plans de l'assemblage, le
patin et le rail sur les plans `Plan axe du rail` (X 72) et `Plan milieu du patin` (Y 10,5)
du berceau. **`Course tiroir`** : distance limite entre le bout arrière du rail et le plan
de face du berceau, de 176,67 mm (tiroir rentré, rail de Z −176,67 à 23,33) à 36,67 mm
(sorti de 140 mm). Elle est prise sur le bout du rail, et non sur son milieu, pour ne
jamais passer par zéro. Détection d'interférences dans `tiroir` : rien, hors le contact
patin-rail du modèle (0,00 mm³).

`tiroir_chariot` (PETG, 44,6 cm³, ≈ 57 g) : la pièce **mobile**, vissée sur le rail, qui
porte l'AX-12 de la plaque. Même repère, tiroir rentré. Sept volumes fusionnés
(`Fusion des volumes`), puis les perçages :

| Volume | X | Y | Z | Rôle |
|---|---|---|---|---|
| `Bande sur rail` | 66 à 78 | 16 à 21 | −156,67 à 23,33 | sur la face de fixation du rail ; recevra les dents de la crémaillère |
| `Pont sur patin` | 55 à 66 | 14 à 21 | 11 à 23,33 | passe 1 mm au-dessus du patin |
| `Poutre haute`, `Poutre basse` | 17 à 55 ; −18,5 à 55 | 5,4 à 21 ; −7 à 5,4 | 11 à 23,33 | bras **devant** le profilé (1 mm de sa face avant), jusque sous l'AX-12 |
| `Semelle sous AX-12` | −18,5 à 17 | 1 à 5,4 | −15 à 11 | glisse 1 mm au-dessus du profilé |
| `Dos AX-12` | ±18,5 | 5,4 à 57,4 | −15 à −10 | 10 × Ø 2,4 au motif de `support_dynamixel` : l'axe de l'AX-12 reste à X 0, 16,84 mm au-dessus du profilé |
| `Joue droite` | −18,5 à −16,5 | 5,4 à 30 | −10 à 11 | relie le dos, la semelle et la poutre |

`Trous M3 rail` : 7 avant-trous Ø 2,5 à X 72, tous les 25 mm depuis Z 13,33 (premier trou
du rail à 10 mm de son bout avant), pour des M3 × 8 auto-formeuses passées **par-dessous**
le rail, têtes dans ses lamages. **À vérifier sur le rail acheté** : le modèle n'a que ses
deux trous d'extrémité, et la cote du premier trou varie selon le fabricant.

Dans `tiroir.SLDASM`, le chariot est lié au **rail** (pas au berceau) par trois coïncidences
sur ses plans `Plan axe du rail`, `Plan origine du rail` et `Plan milieu du rail`. Détection
d'interférences à 0, 70 et 139,7 mm de course : rien, hors le contact patin-rail du modèle.

Limites du chariot : 57 g en bout de porte-à-faux, non ajouré ; l'AX-12 n'est tenu que par
son dos, et la liaison entre le dos et la poutre (semelle de 4,4 mm et joue de 2 mm) est le
point faible : **raideur à vérifier** (D7). À droite du dos, 2,3 mm de jeu avec la paroi du
berceau. Impression : dessus sur le plateau, supports sous la semelle de l'AX-12. Pas encore
contrôlé dans `ROBOT` (l'assemblage n'y est pas inséré).

`encodeurs/mgn12_rail` : la configuration `200 mm` donnait un rail de 50 mm ; corrigée
(`D1@RAIL PROFILE` = 200 dans cette seule configuration, les 40 autres vérifiées inchangées).

Limites :

- Les 2,1 mm du pignon sont au minimum exigé par `pince_tiroir.md` (2 mm). Le pignon ne
  peut avancer que si le dos de la future plaque basse lui laisse la place (4 mm aujourd'hui).
- Le tracé des tubes et des câbles du tiroir (boucle de service de 140 mm) n'est pas réservé.
- Le périmètre déployé n'est pas mesuré en CAO : il le sera quand la plaque basse existera.
- Le Pi et la batterie ne sont pas dans la CAO.
- `ROBOT.SLDASM` n'a pas été réenregistré : il reçoit la zone par le module.
- Pour placer l'ascenseur par une contrainte temporaire dans `ROBOT`, rester à 0,3 mm des
  butées de `Course ascenseur` : pile sur la butée, le solveur décroche des pièces.

## Transmission de l'ascenseur

`ascenseur/ascenseur_transmission.SLDASM` (dans `ascenseur_module_ventouse`) : pas-à-pas
en bas, courroie GT2 de 6 mm **ouverte**, poulie folle en haut ; les deux bouts de la
courroie sont pincés sur le profilé mobile par l'accroche
(`accroche_courroie_bloc` + `accroche_courroie_machoire`, dans le module).

Repère de l'assemblage = repère `ROBOT` (X gauche, Y haut, Z avant, origine au sol) ;
il est posé sur le rail gauche par trois distances (`mgn9_rail-2` : 97,7 / 132,5 /
105,3 mm), ce qui met les entretoises exactement contre les montants (Z 87,67). Ses
30 contraintes le définissent entièrement, sans pièce fixée.

| Élément | Cote (`ROBOT`) | Raison |
|---|---|---|
| Plan de la courroie | **X −60** | laisse entre le bloc pompes (capot à X −38) et la courroie le couloir des tubes de gauche (X −52,5 à −38,5) ; courroie à 4,5 mm de la zone réservée |
| Axe des poulies | Z 63 | brin avant Z 67,8 à 69,3, brin arrière Z 56,7 à 58,2 ; courroie à 16,4 mm du bloc pompes, 19,0 mm du capot arrière |
| Poulie motrice | Y 36, sur l'arbre (moyeu côté extérieur) | moteur à 1,7 mm et support à 1,0 mm du berceau du moteur de roue gauche (pièces fixes) |
| Poulie haute | Y 292,5, sur la traverse | entraxe 256,5 mm (`courroie_moteur`) |
| Traverse 2020 | 260 mm, X ±130, Y 282,5 à 302,5, Z 32,9 à 52,9 | derrière le bloc pompes (carte à Z 56,6) sur toute la course ; reliée aux deux montants |
| Accroche | bloc Z 69,3 à 87,7 sous la hauteur du profilé mobile, mâchoire Z 62,8 à 67,8 | rien au-dessus du profilé : `support_dynamixel` et le bloc pompes restent libres |

Pièces :

- `support_moteur_ascenseur` (PETG) : flasque de 5 mm à la face du moteur (centrage Ø23,
  4 × M3 au pas de 31), semelle sur la plaque **reculée à Z ≥ 56,5** pour passer devant
  les berceaux des moteurs de roue, gousset à Z 86,8–91,8 hors du moteur ; 2 × M4 dans la
  plaque (`chassis_base` : `Fixation support moteur ascenseur`, 2 trous Ø3,3 à tarauder,
  X −42,6 et −25,6, Z 95,97).
- `stepper_st4118m1206a` : import STEP du moteur (surfaces, masquées) + **enveloppe
  volumique** aux cotes du STEP (corps 43,6 × 38,05, centrage Ø21,6, arbre Ø5), sans quoi
  la détection d'interférences ignore le moteur.
- `entretoise_traverse` (×2) : 20 × 20 × 34,8 mm entre la face arrière d'un montant et la
  face avant de la traverse ; 2 × M5 × 10 + écrous marteaux, têtes dans la fenêtre
  latérale (accès clé par le côté extérieur).
- `poulie_haute_support` : semelle sur la face avant de la traverse (2 × M5 × 10 + écrous
  marteaux), oreille de 8 mm côté extérieur, **lumière de ±3 mm** pour tendre la courroie ;
  goussets aux deux bords, hors des têtes de vis.
- `vis_m5x25_din7984` : axe de la poulie haute en porte-à-faux, tête côté intérieur (3,9 mm
  de la zone réservée aux tubes, 13,3 mm du capot arrière) ; empilage `rondelle_m5_iso7089` (Ø10 × 1), poulie, rondelle, oreille,
  `ecrou_m5_iso4032` (8 sur plats × 4,7) ; la vis dépasse de l'écrou de 1,3 mm.
- `accroche_courroie_bloc` : X −73 à −30 (2 mm du soutien du profilé), 2 × M5 côté
  intérieur (X −45 et −35) dans la rainure arrière du profilé (lamés, 6 mm de paroi), tenon
  de 5,8 × 1,5 dans la rainure ; `accroche_courroie_machoire` (X −71 à −49) serre le brin
  contre le bloc par 2 × M3 **à tête fraisée** (DIN 7991, fraisures Ø6,3 à 90°) dans des
  inserts à X −67 et −53 : rien ne dépasse derrière elle, dans le couloir des tubes (2,8 mm).
  Sa face de serrage porte **10 rainures GT2**
  (pas 2 mm, 1,2 × 0,8 mm, en travers de la courroie) où viennent les dents ; la courroie
  CAO reste une bande lisse de 1,5 mm, d'où le jeu de 1,5 mm entre mâchoire et bloc, que les
  vis referment au montage.
- **Fin de course bas** (homing du pas-à-pas, qui tourne en boucle ouverte) :
  `capteurs/microswitch` (même modèle que les patins) sur `fin_course_ascenseur_support`,
  platine de 5 mm vissée dans la rainure arrière du montant gauche (1 × M5 + écrou marteau,
  tenon dans la rainure, cale de 1 mm contre le montant). Le **galet** est actionné par le
  dessous du bloc d'accroche. **Support descendu de 42 mm en novembre 2026** (`Distance79`
  de `ascenseur_transmission` : 110,5 → 68,5 mm) : au repos, le sommet du galet affleure le
  bloc à l'axe **123 mm** (Y 86,2), bas de la nouvelle course. Microswitch tenu par 2 × M2
  dans deux **lumières de ±3 mm** : le remonter au montage pour que le contact bascule
  juste avant 123 mm, sans écraser le levier. Jeux mesurés à l'axe 123 mm : languette à
  0,9 mm du bloc d'accroche, corps à 5,5 mm ; platine à 1,0 mm derrière le chariot MGN9,
  2,2 mm sous le soutien du profilé ; platine à 18,4 mm du moteur `stepper_st4118m1206a`
  et 13,4 mm de `support_moteur_ascenseur`, microswitch à 20,8 mm du moteur ; microswitch
  entièrement à X ≤ −63,6, hors du passage des tubes de la plaque (X ≥ −63). Tenon et
  lumières inchangés (la pièce n'a pas changé, seule sa position).

### Zone réservée aux tubes

**Retirées de `pompes_pince` en novembre 2026** (le bloc est fixe, le tracé qu'elles
réservaient n'existe plus) ; les fichiers restent dans `ascenseur/`, plus atteints depuis
`ROBOT` : à supprimer ou à refaire pour le nouveau tracé. Description d'origine :

`ascenseur/zone_tuyaux_gauche_pince` (dans `pompes_pince`, monte avec le bloc, ne tourne
pas ; orange translucide, **exclue de la nomenclature**) : le volume où passent les trois
tubes de gauche, côté fixe, et où **aucune pièce ne doit entrer**. Ce n'est pas un tube
dessiné : un tube souple prend sa forme au montage ; la CAO garantit seulement sa place.
Boîtes nommées : sorties des tés (de l'embout à Z 60, chacune vers son couloir), couloir en
escalier derrière le bloc (3 tubes de large sous le té du bas, 2 puis 1 au-dessus, pour ne
réserver que ce qui est occupé), retour vers l'arrière sous le profilé, passage derrière
le peigne. `support_tuyaux_pince` est désormais inséré dans `pompes_pince` (il y manquait).
`ascenseur/zone_tuyaux_droite_pince` : même principe à droite, passage au-dessus du peigne
puis descente derrière lui ; le haut du couloir passe à 3,1 mm devant la traverse haute.
Jeux contrôlés sur les cotes : l'outil *Mesurer* ne lit qu'un corps d'une pièce
multicorps ; la détection d'interférences, elle, prend tous les corps.

Contrôlé dans `ROBOT` (détection d'interférences, moteur et zones réservées compris) : aucune
interférence de l'ascenseur à l'axe 165 / 175 / 190 / 215 mm (plaque à 0°), 175 mm (45°,
89°) et 169 / 181 mm (89°). La limite de 90° de `Rotation plaque` arrête le solveur à 89°.
Le modèle du microswitch a ses propres interférences internes (axe, languette, corps), déjà
présentes sur les patins. Jeux mesurés à 175 mm : zone réservée à 4,5 mm de la courroie,
2,8 mm de la mâchoire, 3,9 mm de la vis-axe, 8,4 mm de la poulie haute ; support de poulie
haute à 16,2 mm du bloc pompes ; peigne à 18,3 mm du moteur (8,3 mm à 165 mm).
`ascenseur_transmission` et `pompes_pince` seuls : aucune interférence.

Pas de calcul de résistance ni de tension de courroie. Un pas-à-pas non alimenté ne
retient pas la charge : sur arrêt d'urgence, la pince redescend jusqu'en bas de course.

## Enveloppe extérieure

`enveloppe/enveloppe.SLDASM` (dans `ROBOT`, fixe, origine sur `base_footprint`) : capot
plexi **fumé** (gris transparent) 3 mm, pièces imprimées PETG blanc, mât lidar + support de balise, écran, BAU,
interrupteur. Thème Kamelot : frise crénelée blanche sur le bord du toit (merlons de 6 mm,
haut à 346,5), arêtes verticales blanches arrondies aux 4 coins, anneau LED translucide au pied
du mât, meurtrières découpées dans les joues avant, écu et « GALILEO » gravés sur les flancs,
écu sur le dos.

Les pièces sont des **imports STEP sans historique**. La source paramétrique est
`enveloppe/source/enveloppe.py` (CadQuery, mêmes cotes, repère `ROBOT`) ; `export.py`
régénère le STEP d'assemblage, les DXF et les STL. Une cote qui change se change là, puis on
réimporte (3D Interconnect désactivé, voir « Réglages SolidWorks par poste »).

| Pièce | Qté | Procédé | Note |
|---|---|---|---|
| `enveloppe_flanc_gauche` | 1 | plexi fumé 3, laser | 200 × 330 ; passage de roue R44 centré à y 50 (roue et joint en butée haute, +9,9 : ≈ 4 mm de jeu, calculé) ; fenêtre écran 108 × 65 |
| `enveloppe_flanc_droit` | 1 | plexi fumé 3, laser | zone autocollant 100 × 70 laissée libre au-dessus de l'écu |
| `enveloppe_dos` | 1 | plexi fumé 3, laser | 310 × 330 ; fente de l'ascenseur graal x −40 à +42 jusqu'à y 292 ; trou Ø6,2 de la tirette ; encoches des patins |
| `enveloppe_joue_avant` | 2 | plexi fumé 3, laser | 43 × 330, devant les profilés avant (x 112 à 155, z 107,7 → 110,7), 2 × M5 dans la rainure avant ; 3 meurtrières ; encoche pour le levier du microswitch de patin. Même pièce retournée à droite. Le pont de la plaque ventouses reste à \|x\| ≤ 103 sur −10 à 93° : 10,4 mm de jeu mini (rotation simulée tous les 3°, axe 169 à 181) |
| `enveloppe_toit` | 1 | plexi fumé 3, laser | 330 × 220, posé sur les 4 profilés (y 337,5 → 340,5) ; découpe x ±88, z > 58 pour le bloc pompes (monte à 345,9) ; **sans objet depuis que le bloc est sur le châssis** (novembre 2026), à refermer si l'on veut, enveloppe non modifiée ; **fraiser à la main** les 4 trous M5 et les 3 trous M3 du puits BAU |
| `entretoise_flanc` | 8 | PETG | 32 mm, tenon dans la rainure ; M5 noyée vers le profilé, insert M3 pour le flanc (12,7 mm en dedans de l'axe) ; angle extérieur R7 |
| `coin_arriere_gauche`, `_droit`, `coin_avant_gauche`, `_droit` | 4 | PETG blanc | quart de tube R7-R10 sur l'arrondi de la plaque, toute la hauteur (330 mm : imprimé couché en diagonale du plateau), collé VHB |
| `creneaux_flanc` | 2 | PETG blanc | 200 × 9 × 6, 7 merlons de 14 mm ; 2 inserts M3 courts (L 4), vis par-dessous le toit |
| `creneaux_dos` | 2 | PETG blanc | 155 × 10 × 6 (moitié du dos, symétrique : la même pièce des deux côtés) ; 2 inserts M3 |
| `creneau_angle` | 4 | PETG blanc | merlon d'angle R10, collé |
| `anneau_led` | 1 | PETG naturel (translucide) | Ø112 × 6,5 ; lèvre prise sous le pied du mât ; ruban WS2812 5 mm (≈ 33 cm) collé sur la paroi intérieure, fils par le trou Ø4 du toit |
| `cadre_ecran` | 1 | PETG | serre l'écran contre le flanc, 4 × M3 traversantes |
| `puits_bau` | 1 | PETG | sous le toit, BAU encastré de 10 mm |
| `mat_base`, `mat_chapeau` | 1 + 1 | PETG | chapeau : 15 % de remplissage suffit |

Les DXF (`enveloppe/dxf/`) sont la face extérieure vue de l'extérieur : calque `DECOUPE`
(diamètres de perçage) et `GRAVURE` (≈ 0,4 mm, gravure laser). Les six panneaux tiennent
sur une plaque de 800 × 600 (joues dans la chute).

### Règlement (vérifié sur l'export de `ROBOT`, script `source/`)

- **Périmètre** : l'enveloppe reste dans le contour de la plaque (coins R10 suivis par le toit
  et les coins arrière, flancs arrêtés à z −99,3 / +100,7, dos à x ±155) : 1165 mm pince graal
  sortie, 1111 rentrée, **inchangé** ; le déployé (pile aux ventouses) l'est aussi.
- **Hauteur** : toit 340,5 ; créneaux 346,5 ; anneau LED 347,0 ; interrupteur **347,5** (point le plus
  haut sous 350 : 2,5 mm de marge, à mesurer, le plexi coulé 3 mm fait ± 0,3) ; BAU **360,5** (≤ 375).
- **Plexi fumé et détection** : le PMMA laisse passer une partie de l'infrarouge (lidars, ToF
  adverses). Le règlement ne fait que *recommander* de fermer les espaces vides ; le mât (PETG
  opaque) et la méca derrière restent visibles. À essayer face à un lidar avant la coupe.
- **Mât** : Ø96 (≥ 70, ≤ 100), centré x 0, z 0, à 16 mm du centre de l'emprise ; dessus plat
  à **430,0** (velcro crochets). Fente du lidar de **19,4 mm** (< 20, exception des dispositifs
  tournants), la tête du lidar la bouche ; trois piliers 5 × 6,5 font chacun ~6° d'ombre.
- **Lidar** (RPLIDAR C1, datasheet v1.0) : dessous à 350, **plan laser à 379,8** (= `robot.yaml`),
  au-dessus du BAU et de tout le robot.
- Interférences (`ROBOT`, ascenseur ventouses au repos et +40 mm, pince graal +165 mm) : aucune
  hors appuis voulus (flancs et dos sur la plaque, toit et entretoises sur les profilés).

### Montage

1. Tarauder M5 les 4 bouts hauts des profilés ; inserts M3 dans les entretoises, le pied du
   mât (3), la bride du puits BAU (3) et les créneaux (8).
2. Entretoises sur les profilés (M5 × 30 + écrou marteau, tête noyée), flancs dessus (M3 × 8).
3. Dos sur les profilés arrière (4 × M5 × 10 + écrou marteau) ; les 4 coins au VHB.
4. À l'établi : mât sous le toit (3 × M3 × 10 par-dessous, têtes sous le toit) ; lidar sur les
   plots (4 × M2,5 × 10 par le trou Ø76 du toit, **≤ 4 mm** dans le lidar), câble vers le bas ;
   anneau LED glissé sous le pied du mât avant de le visser ; chapeau sur les piliers
   (3 × M3 × 16) ; puits BAU (3 × M3 fraisées par-dessus), BAU, interrupteur clipsé ;
   créneaux (8 × M3 × 8 par-dessous) et merlons d'angle collés.
5. Toit sur les profilés (4 × M5 × 10 fraisées).

### À vérifier / limites

- Écran 5" HDMI : modélisé 121 × 77 × 10 (zone active 108 × 65) sans relevé : vérifier à réception
  et corriger `ECR_*` dans le script. Le cadre ne tient que la dalle par les coins.
- BAU (tête Ø40, 33 mm au-dessus de la face) et interrupteur KCD4 (découpe 29 × 22) : cotes
  génériques, à relever ; le BAU doit couper la puissance (moteurs, pompes), le Pi peut rester.
- `slamtec_rplidar_c1` est simplifié d'après la datasheet : remplacer par le STEP officiel Slamtec.
- La fente du dos suppose une pince graal à x −34 à +36 et qui ne dépasse pas y 292 :
  l'ascenseur graal n'est pas figé (contraintes en erreur à l'ouverture de `ROBOT`).
- Aucun calcul de résistance ; le plexi 3 mm casse au choc net sur un angle : percer à 3,4 / 5,5
  sans forcer, pas de serrage fort.

## À faire

- **Pince à tiroir** (porte en un seul voyage, proposition de novembre 2026) : zone réservée,
  berceau et guidage faits (voir « Pince à tiroir »). Reste à refaire le contrôle de la zone
  dans `ROBOT`, à reporter les trois écarts dans `pince_tiroir.md`, à dessiner l'équerre, la
  crémaillère et le pignon, la butée, la plaque basse et la tête du linteau, à insérer
  `tiroir` dans `ROBOT` et à compléter le rapport de contrôle.

- Pince v2 : mettre à jour `robot.yaml` (`robot.gripper` : 6 circuits de vide au lieu
  de 3, `cup_reach` = 9,5 mm de course, rotation, ToF ; `robot.mass`) et l'ADR-044, qui
  décrit encore 3 pompes, pas de rotation, et pompes sur la plaque.
- Pince : rotation dans un seul sens (0 → +90°, trigonométrique vu de face) ; borner
  l'AX-12 en EEPROM à −10° / +93° autour du zéro, et le noter dans le contrat (ADR-044).
- Hauteur : la CAO borne la course (`Course ascenseur`, axe 123 à 227 mm, haut de la
  plaque à 347,06 mm), mais le vrai ascenseur monte plus haut : butée logicielle ou
  mécanique à prévoir au même endroit (axe de l'AX-12 ≤ 227 mm du sol).
- Porte en deux voyages : voir la liste en fin de « Porte en deux voyages » (tubes du bloc
  sur châssis, ventouse Ø20 à choisir, logiciel, marge de 0,06 mm au sol, hauteur des
  pierres pendant le dressage).

- Rotation de la plaque ventouses (AX-12, axe au centre de la rangée du milieu) :
  ventouses à ±100 mm de l'axe ; plaque, ventouses et pierre restent dans un
  rayon de 169 mm (la pierre). Ne retourner qu'**une** pierre, tenue par la
  rangée du milieu, avec l'axe entre 169 et 181 mm du sol (350 mm et sol) :
  monter de 4 à 16 mm depuis la position de prise (axe à 165 mm).
- Squelette : le réaligner sur le repère de `ROBOT.SLDASM` (Z haut, avant +Y)
  et l'insérer, ou le retirer.
- Ascenseur : ouvert seul, `ascenseur_module_ventouse` reste incliné de 17° (rails
  fixes) ; il n'est vertical que dans `ROBOT.SLDASM`.
- Transmission : poulie haute à remplacer par le modèle de la poulie folle achetée (à
  choisir). Tracé des tubes à valider au montage avec les zones réservées (gauche et droite).
  Point de bascule du fin de course à régler sur le robot (lumières) ; le logiciel doit
  s'arrêter sur le contact : rien n'arrête mécaniquement le chariot sous 123 mm (plaque
  à 3 mm du sol à 123 mm).
- Ascenseur et contrat : `robot.yaml` décrit encore un servo sur crémaillère avec retour de
  position et 20 mm de course ; la CAO a un pas-à-pas en boucle ouverte, un fin de course
  bas et 104 mm de course. Choisir la carte et le driver du pas-à-pas, puis reprendre
  `robot.actuators.lift` (`feedback`, course) et l'ADR-044.
- `actionneurs/pompe_12v` est une pièce symétrique figée : son parent,
  une pompe générique 2026, a disparu ; lien cassé. `robot.yaml` prévoit des
  pompes 5 V du kit robot-maker 605 : remplacer par le modèle réel.
- Ventouses : `piab_b35` (Ø 35 mm) retenues par l'ADR-060
  (`robot.gripper.cup_diameter`), trois rangées de deux à y = ±90 mm sur une
  plaque pleine ; refaire `ventouse_module` en conséquence.
- Pièces figées sans historique, liens cassés : `encodeurs/encodeur_rail` et
  `encodeur_chariot` (découpés dans `encodeur_guidage_source`, un guidage de
  type MGN15), les imports `moteur/banebots_*` et les pièces `capteurs/fin_de_course_*`
  et `actionneurs/piab_b35_*`. À modifier, repartir d'une pièce neuve.
- `moteur/moteur_support` et `moteur_support_v2` : remplacés par `moteur_berceau`,
  plus utilisés ; à supprimer.
- `chassis_base` : matériau déclaré 1060, un aluminium pur très mou, mal adapté
  aux taraudages et aux chocs. Commander en 5754 ou 6082 ; ce choix ne change
  ni la raideur ni la masse.
- `robot.yaml` suit la CAO depuis ADR-059 : une cote qui change ici (roues, roues
  folles, patins, empreinte, plaque à ventouses) s'y reporte, puis on régénère les
  meshes de l'URDF (`software/tools/cad_meshes`).
- `ROBOT.SLDASM` n'atteint pas encore `actionneurs/` ni
  `capteurs/fin_de_course*` : les insérer.
- Deux modules ventouses coexistent : `actionneurs/ventouse_module` (PIAB B35)
  et `ascenseur/ventouse_ascenseur` (ventouse verte, AX-12) : trancher.
- Portique en arche : recalcul Simulation (30 N en butée, 20 N latéral et 20 N
  avant/arrière sur le rail), à comparer aux valeurs de l'ancien portique.
- `encodeurs/mgn12h_chariot` sert de nouveau (patin du tiroir, dans `ascenseur/tiroir`) :
  ne pas le supprimer.
- `encodeurs/` : `encodeur_guidage` (MGN15, figé), `mgn12_guidage` et
  `mgn12h_chariot` et `encodeur_support` (support de Maxime, remplacé par
  `encodeur_support_mgn12`) et `encodeur_cadre` (remplacé par `encodeur_portique`) ne
  servent plus : supprimer.
- Les esquisses de `moteur_berceau` sont placées, pas entièrement cotées : les coter avant
  de les faire évoluer.
