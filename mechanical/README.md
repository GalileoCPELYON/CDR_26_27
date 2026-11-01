# Mécanique — CAO SolidWorks

CAO du robot principal, au format **SolidWorks 2026** : un fichier enregistré en
2026 ne s'ouvre plus en 2025 ou avant. Toute l'équipe ouvre et enregistre donc
en **SolidWorks 2026** (décidé en équipe, octobre 2026) ; changer de version se
décide en équipe et se fait d'un coup sur tout le dossier.

`ROBOT.SLDASM` est la racine : tout fichier du dossier doit en être atteint (voir « À faire »).

| Chemin | Contenu |
|---|---|
| `ROBOT.SLDASM` | assemblage général : châssis (fixe), groupe moteur, ascenseur, 2 modules d'odométrie ; plan `Avant` et repère `base_footprint` |
| `squelette.SLDPRT` | plans et esquisses de référence, cotés depuis `robot.yaml` (voir plus bas) |
| `chassis/` | base roulante, profilés 20×20, patins à microswitch (`patins/`) |
| `moteur/` | groupe moteur : pas-à-pas, driver MKS, roue et moyeu Banebots, support |
| `encodeurs/` | roues folles d'odométrie : `encodeur.SLDASM` = module complet (Omron, roue Ø80, support et cadre imprimés, rail MGN12 de 80 mm, ressort) |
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

Dans `ROBOT.SLDASM` : **Z SolidWorks = haut**, **+Y SolidWorks = avant** (x ROS),
**−X SolidWorks = gauche** (y ROS).

- Plan `Avant` : face avant des deux profilés avant (`profile_2020_330-6` et `-7`).
- Système de coordonnées `base_footprint` (X ROS vers l'avant, Z vers le haut) :
  au sol, sous le milieu de l'axe des roues, en (0,7 ; −9,1 ; −9,6) mm. Le sol est
  pris au point bas de la roue (Ø 73 mm) ; un seul groupe moteur est inséré, le
  milieu de l'axe est supposé au milieu du châssis.

L'ascenseur (`ascenseur/ascenseur_module_ventouse`) est contraint sur les faces
intérieures des profilés avant : rail MGN9 en appui sur la face intérieure de
`profile_2020_330-7`, bas du rail au bas du profilé, rail centré sur le profilé.
Les faces d'appui des deux rails sont à 220 mm, l'écart entre les faces
intérieures des profilés.

## Squelette

*Non inséré dans `ROBOT.SLDASM`, et ses axes (Y haut) ne correspondent pas au
repère du robot ci-dessus : à réaligner ou à retirer.*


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

## Odométrie

Deux modules `encodeurs/encodeur.SLDASM` identiques, sur l'axe des roues
motrices (Y = −10,4 mm), roue vers l'extérieur ; le gauche est le même module
tourné de 180° (rail vers l'avant). Seule la roue traverse la plaque ; rien ne
dépasse du périmètre.

- `roue_odometrie` **Ø80** × 6 mm, moyeu Ø14 vers l'**intérieur**, vis pointeau
  M3 ; face extérieure de la roue et bout d'arbre au ras du bord de la
  plaque (0,5 mm en retrait) : voie des roues d'odométrie ≈ 325 mm. Le diamètre est imposé : l'Omron (Ø40) est coaxial à la roue, et pour
  qu'il reste au-dessus de la plaque l'axe doit être à ~30 mm du dessous de
  la plaque. Bande de roulement à prévoir (TPU ou joint torique).
- `encodeur_support_mgn12` (imprimé) : palier qui reçoit l'Omron (alésage
  Ø41, 3 × M3 par l'avant) et se visse **directement** sur un chariot
  MGN12C (4 × M3 × 6 tête basse DIN 7984, mises par l'intérieur de
  l'alésage, lamages Ø6). Les perçages existent des deux côtés : le chariot
  peut se monter à gauche ou à droite. Téton 4 × 4 sur le dessus pour le
  ressort.
- `encodeur_cadre` (imprimé) : flanc portant un rail MGN12 de 80 mm
  (3 inserts M3 à chaud Ø4, trous à 15, 40 et 65 mm du bas), bras supérieur
  avec téton 4 × 4 pour le ressort, 2 × M4 + écrous dans la plaque.
- Ressort de compression entre le support et le bras (`ressort_odometrie`
  n'est qu'une représentation), à acheter : **fil 0,6 × Ø ext. 9 × 40 mm**
  (à défaut Ø ext. 8), inox 304 ou acier 65Mn, lot de 10 sur AliExpress
  (« compression spring 0.6 × 9 × 40 »). Monté à 28 mm : ≈ 0,15 N/mm,
  ≈ 1,8 N de précharge plus le poids du module (≈ 1,7 N) ; longueur à
  bloc ≈ 8,5 mm, jamais atteinte (butée des tétons à 11 mm).
- `chassis_base`, découpe `Passage encodeurs` : une encoche 62 mm ouverte sur
  le bord par roue (X ±157,5 → bord dans le repère de la pièce) + 2 trous Ø4,5.
- Course : +17 mm (les tétons se touchent avant que le ressort soit à bloc),
  −3,4 mm (le support se pose sur la plaque).

Liste d'achat (ressort, rail, visserie) : [`achats.md`](achats.md).

Montage, dans l'ordre :

1. Inserts M3 dans le flanc du cadre ; rail vissé (M3 × 8), chariot dessus.
2. Support vissé sur le chariot depuis l'alésage (clé coudée de 2,5).
3. Omron dans l'alésage (3 × M3), puis la roue.
4. Ressort entre les deux tétons, module posé sur la plaque, 2 × M4 + écrous.

Composants du module et modules dans `ROBOT` placés puis **fixés** (pas de
contraintes) ; pour simuler la course, libérer le chariot.

## À faire

- Rotation de la plaque ventouses (AX-12, axe au centre de la rangée du milieu) :
  ventouses à ±100 mm de l'axe ; plaque, ventouses et pierre restent dans un
  rayon de 169 mm (la pierre). Ne retourner qu'**une** pierre, tenue par la
  rangée du milieu, avec l'axe entre 169 et 181 mm du sol (350 mm et sol).
  À la position actuelle de l'ascenseur, l'axe est à 162 mm : monter de
  7 à 18 mm avant de retourner (12 mm visés).
- Squelette : le réaligner sur le repère de `ROBOT.SLDASM` (Z haut, avant +Y)
  et l'insérer, ou le retirer.
- Ascenseur : hauteur des rails provisoire (bas des rails au bas des profilés,
  ventouses de 33 à 299 mm au-dessus du sol) ; `moteur_poulie` et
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
- `moteur/moteur_support` : remplacé dans `moteur.SLDASM` par
  `moteur_support_v2` et plus utilisé ; garder une seule version.
- `ROBOT.SLDASM` n'atteint pas encore `actionneurs/` ni
  `capteurs/fin_de_course*` : les insérer.
- `mgn12_rail` : la config `200 mm` de la table de famille donne en fait un
  rail de 50 mm (les autres sont justes).
- `ascenseur/ventouse_ascenseur` référence `TOF.SLDPRT` (dossier PAMI d'Ewen),
  absent du dépôt : le rapatrier ou retirer le composant.
- Deux modules ventouses coexistent : `actionneurs/ventouse_module` (PIAB B35)
  et `ascenseur/ventouse_ascenseur` (ventouse verte, AX-12) : trancher.
- `encodeurs/` : `encodeur_guidage` (MGN15, figé), `mgn12_guidage` et
  `mgn12h_chariot` et `encodeur_support` (support de Maxime, remplacé par
  `encodeur_support_mgn12`) ne servent plus : supprimer.
