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
| `encodeurs/` | roues folles d'odométrie : `encodeur.SLDASM` = module complet (portique imprimé, rail MGN12 de 80 mm, ressort, et `encodeur_mobile` : support, chariot, Omron, roue Ø80 à joint torique) |
| `actionneurs/` | module ventouses : structure, pompes, ventouses PIAB B35 |
| `capteurs/` | capteur fin de course, microswitch |
| `ascenseur/` | ascenseur (rail MGN9, courroie GT2, moteur et poulies) et son module ventouses (`ventouse_ascenseur` : AX-12, pompes, ventouse verte), repris de l'ancien `CAO/` |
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
| `encodeurs/encodeur_portique` | 2 | PETG | **posé sur une face latérale** : l'anneau reste d'un seul tenant dans les couches |
| `encodeurs/encodeur_support_mgn12` | 2 | PETG | |
| `encodeurs/roue_odometrie` | 2 | PETG | + joint torique |
| `chassis/patins/support_patin_reglable` | 4 | PETG | |
| `chassis/patins/patins` | 4 | POM ou PETG + ruban PTFE | la seule pièce qui frotte |
| `ascenseur/ventouse_ascenseur_structure` | 1 | PETG | 250 × 240 mm : il faut un plateau de 250 mm |
| `ascenseur/support_dynamixel`, `soutien_profile_horizontal` | 1 + 2 | PETG | |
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
| `encodeur_portique` | 30 N sur la traverse (tétons en butée) | 2,5 MPa | 0,08 mm |
| `encodeur_portique` | 20 N latéral sur le rail | 3,7 MPa | 0,14 mm |
| `encodeur_portique` | 20 N avant/arrière sur le rail | 2,8 MPa | 0,14 mm |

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
  Téton 4 × 4 sur le dessus pour le ressort. Quatre chanfreins à 45° sur les coins pour
  l'alléger, imprimables sans support. Le dessous garde un plat, qui sert de butée basse.
- `encodeur_portique` (imprimé, 94 g, 101 mm de haut) : anneau fermé par la plaque,
  autour de la partie mobile. Montant arrière pour le rail MGN12 de 80 mm (3 inserts M3
  à chaud Ø4, trous à 15, 40 et 65 mm du bas), traverse de 8 mm qui porte le téton du
  ressort, montant avant de 7,5 mm, 4 × M4 dans la plaque. La traverse est tenue aux deux
  bouts, là où un bras en porte-à-faux pliait de plus de 2 mm à 30 N, même épaissi. Elle
  s'arrête à z = 27 du côté du câble de l'Omron, qui remonte le long d'elle.
- Ressort de compression entre le support et la traverse (`ressort_odometrie`
  n'est qu'une représentation), à acheter : **fil 0,6 × Ø ext. 9 × 40 mm**
  (à défaut Ø ext. 8), inox 304 ou acier 65Mn, lot de 10 sur AliExpress
  (« compression spring 0.6 × 9 × 40 »). Monté à 21 mm : ≈ 0,15 N/mm,
  ≈ 2,9 N de précharge plus le poids de la partie mobile (≈ 2,1 N, avec un Omron de
  100 g et un chariot de 25 g, à peser), soit ≈ 5 N au sol ; longueur à bloc
  ≈ 8,5 mm, jamais atteinte (butée des tétons à 11 mm).
- `chassis_base` : `Passage encodeurs` + `Debattement odometrie`, une encoche de
  72 mm ouverte sur le bord par roue. À 62 mm, la roue Ø80 touchait les extrémités de
  l'encoche dès 0,2 mm de descente. `Fixation portique` : 4 trous de plus ; les 8 trous
  M4 sont percés Ø3,3 et **taraudés** : avec 2,5 mm sous la plaque, un écrou (3,2 mm)
  frotterait sur la table.
- Course : au repos, le chariot est déjà 7 mm plus haut sur le rail, parce que la
  plaque est descendue et pas la roue. Il reste **+9,9 mm** (les tétons se touchent
  avant que le ressort soit à bloc) et **−10 mm** (le support se pose sur la plaque).
  Vérifié dans `ROBOT` : aucune interférence à ces deux valeurs, contact à +11 et
  −11 mm. Seul le cylindre du ressort rentre dans le support.

Le rail reste à 34 mm de l'axe de la roue, 2 mm plus loin qu'à l'origine pour épaissir
le support, et le ressort à sa place. Les rapprocher de la roue réduirait le jeu de la
roue d'environ 0,015 mm et le couple sur le chariot d'un quart, sans effet notable sur
le frottement.

Rail de 80 mm : pas une longueur standard chez les revendeurs consultés (100, 150,
200 mm…), mais trouvé sur Amazon d'après l'équipe. Avant de commander, vérifier sur
l'annonce : MGN12 (12 mm de large), chariot MGN12**C**, perçages à 15, 40, 65 mm.
Sinon, mesurer les perçages à réception et adapter le flanc.

Liste d'achat (ressort, rail, visserie) : [`achats.md`](achats.md).

Montage, dans l'ordre :

1. Inserts M3 dans le montant arrière du portique ; rail vissé (M3 × 8), chariot dessus.
2. Support vissé sur le chariot depuis l'alésage (clé coudée de 2,5) : il entre dans
   l'anneau par le côté.
3. Omron dans l'alésage (3 × M3 × 8), puis la roue et son joint.
4. Ressort entre les deux tétons, module posé sur la plaque, 4 × M4 × 10 sans écrou.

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
  de l'ascenseur a été descendu d'autant (`DistanceLimite1` : 154,27 mm, limites 0 et
  210 inchangées) pour que plaque et ventouses gardent leur hauteur dans `ROBOT`.
- Reculer davantage ne sert à rien : le dos de la plaque est à 15 mm de la face avant
  du profilé, ses tétons arrière à 6 mm, et les raccords des ventouses passent là.
- L'AX-12 étant retourné, la plaque l'est aussi dans la CAO (pompes 9 et 10 en bas,
  8 en haut) : c'est un décalage du zéro du servo, pas un changement de pièce.
- 32 g de PETG ; imprimé posé sur le dos, sans support.

## À faire

- **Pompes sur la plaque ventouses** : à 18 mm derrière la plaque, elles touchent
  maintenant le profilé de l'ascenseur (pompes 9 et 10) et, en rotation, balaient
  l'AX-12, son support et le profilé. Il en va de même des tétons arrière de la plaque
  près de l'axe (rayons 22 et 60 mm). C'était déjà vrai avec l'ancien support (pompes
  contre l'AX-12). À déplacer hors de la plaque, par exemple sur le dessus du profilé,
  de part et d'autre du support (X ±25 à ±70), tuyaux souples jusqu'aux ventouses.
- Hauteur : chariot en haut de course, la plaque monte à 389 mm (372 avant), au-delà
  des 350 mm du règlement. Butée logicielle ou mécanique à prévoir.

- Rotation de la plaque ventouses (AX-12, axe au centre de la rangée du milieu) :
  ventouses à ±100 mm de l'axe ; plaque, ventouses et pierre restent dans un
  rayon de 169 mm (la pierre). Ne retourner qu'**une** pierre, tenue par la
  rangée du milieu, avec l'axe entre 169 et 181 mm du sol (350 mm et sol).
  À la position actuelle de l'ascenseur, l'axe est à 162 mm : monter de
  7 à 18 mm avant de retourner (12 mm visés).
- Squelette : le réaligner sur le repère de `ROBOT.SLDASM` (Z haut, avant +Y)
  et l'insérer, ou le retirer.
- Ascenseur : hauteur des rails provisoire (bas des rails 7 mm au-dessus du bas des
  profilés, libres en hauteur, ventouses de 33 à 299 mm au-dessus du sol) ; `moteur_poulie` et
  `accroche_courroie` pas encore insérés. Ouvert seul, `ascenseur_module_ventouse`
  reste incliné de 17° (rails fixes) ; il n'est vertical que dans `ROBOT.SLDASM`.
- `actionneurs/pompe_12v` est une pièce symétrique figée : son parent,
  une pompe générique 2026, a disparu ; lien cassé. `robot.yaml` prévoit des
  pompes 5 V du kit robot-maker 605 : remplacer par le modèle réel.
- Ventouses : `piab_b35` (Ø 35 mm) alors que `robot.yaml` prévoit des
  ventouses de 20 mm (`robot.gripper.cup_diameter`) : trancher.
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
- `ascenseur/ventouse_ascenseur` référence `TOF.SLDPRT` (dossier PAMI d'Ewen),
  absent du dépôt : le rapatrier ou retirer le composant.
- Deux modules ventouses coexistent : `actionneurs/ventouse_module` (PIAB B35)
  et `ascenseur/ventouse_ascenseur` (ventouse verte, AX-12) : trancher.
- Piste à étudier, portique plus bas : la hauteur de la traverse vient surtout du
  ressort (21 mm montés) et de la course vers le haut (+9,9 mm), le haut du rail de
  80 mm n'étant que 5,4 mm sous elle. Avec un rail de 70 mm, un ressort plus court
  (fil 0,6 × Ø9 × 25 mm environ, monté à 13 mm, à confirmer) et +6 mm de course, on
  descendrait la traverse d'environ 8 mm, soit un module à 93 mm. Coût : une autre
  longueur de rail, un autre ressort, moins de course. À trancher avant de commander le
  rail. Le cylindre vu dans la CAO sous la traverse est le ressort, pas une tige.
- `mgn12_rail` : la config `200 mm` de la table de famille donne en fait un
  rail de 50 mm (les autres sont justes).
- `encodeurs/` : `encodeur_guidage` (MGN15, figé), `mgn12_guidage` et
  `mgn12h_chariot` et `encodeur_support` (support de Maxime, remplacé par
  `encodeur_support_mgn12`) et `encodeur_cadre` (remplacé par `encodeur_portique`) ne
  servent plus : supprimer.
- Les esquisses de `moteur_berceau` et `encodeur_portique` sont placées, pas entièrement
  cotées : les coter avant de les faire évoluer.
