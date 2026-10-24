# Mécanique — CAO SolidWorks

CAO du robot principal, au format **SolidWorks 2026** : un fichier enregistré en
2026 ne s'ouvre plus en 2025 ou avant. Toute l'équipe ouvre et enregistre donc
en **SolidWorks 2026** (décidé en équipe, octobre 2026) ; changer de version se
décide en équipe et se fait d'un coup sur tout le dossier.

`ROBOT.SLDASM` est la racine : tout fichier du dossier en est atteint.

| Chemin | Contenu |
|---|---|
| `ROBOT.SLDASM` | assemblage général : squelette fixe à l'origine, châssis, module ventouses |
| `squelette.SLDPRT` | plans et esquisses de référence, cotés depuis `robot.yaml` (voir plus bas) |
| `chassis/` | base roulante, profilés 20×20 |
| `moteur/` | groupe moteur : pas-à-pas, driver MKS, roue et moyeu Banebots, support |
| `encodeurs/` | roues folles d'odométrie : encodeur Omron, support, guidage linéaire (rail, chariot) |
| `actionneurs/` | module ventouses : structure, pompes, ventouses PIAB B35 |
| `capteurs/` | capteur fin de course |
| `_templates/` | modèles de pièce, d'assemblage et de mise en plan A3 (MMGS) |

## Conventions

- **Noms** : minuscules, sans espace ni accent, `_` entre les mots ; préfixe
  `achat_` pour une pièce du commerce (`achat_<fabricant>_<référence>`).
- **Renommer, déplacer** : jamais depuis l'explorateur. Les assemblages
  retrouvent leurs pièces par chemin relatif ; utiliser *Pack and Go* ou
  *Renommer* dans SolidWorks, qui mettent à jour les parents.
- **Pas de lien externe** : pas de pièce dérivée ou d'édition dans le contexte
  vers un fichier hors de ce dossier ; un STEP s'importe **sans** 3D
  Interconnect, en pièces SolidWorks enregistrées ici.
- **Nouveau fichier** : à partir des modèles de `_templates/` ; renseigner les
  propriétés Auteur, Matériau, Procédé, Référence fournisseur.
- **Avant de pousser** : *Outils → Rechercher / Lister les références externes*
  ne doit montrer que des chemins de `mechanical/`.

## Git

Les fichiers SolidWorks sont binaires : git ne les fusionne jamais
(`.gitattributes`). On se prévient avant de modifier un fichier, on fait
`git pull` avant d'ouvrir SolidWorks et on pousse dès la modification finie.
En cas de conflit, garder une des deux versions (`git checkout --ours` ou
`--theirs`) et refaire l'autre modification à la main.

## Squelette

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

## À faire

- Contraindre le châssis et le module ventouses sur le squelette dans
  `ROBOT.SLDASM` (insérés flottants).
- `actionneurs/achat_pompe_12v` est une pièce symétrique figée : son parent,
  une pompe générique 2026, a disparu ; lien cassé. `robot.yaml` prévoit des
  pompes 5 V du kit robot-maker 605 : remplacer par le modèle réel.
- Ventouses : `achat_piab_b35` (Ø 35 mm) retenues par l'ADR-060
  (`robot.gripper.cup_diameter`), trois rangées de deux à y = ±90 mm sur une
  plaque pleine ; refaire `ventouse_module` en conséquence.
- Pièces figées sans historique, liens cassés : `encodeurs/encodeur_rail` et
  `encodeur_chariot` (découpés dans `encodeur_guidage_source`, un guidage de
  type MGN15), les imports `moteur/achat_*` et les pièces `achat_fin_de_course_*`
  et `achat_piab_b35_*`. À modifier, repartir d'une pièce neuve.
- `moteur/moteur_support` : aucune référence externe, l'ancien contexte
  `Motopropulseur.SLDASM` n'existe plus ; vérifier qu'il colle encore au moteur.
