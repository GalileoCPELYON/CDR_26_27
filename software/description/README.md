# Description du robot (URDF depuis la CAO)

L'URDF est produit par [sw2robot](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2)
(v0.4.12) depuis `mechanical/ROBOT.SLDASM`. Le dossier `ROBOT/` est un paquet sw2robot :

| Fichier | Rôle |
|---|---|
| `graph.json`, `meshes/*.3dxml` | extraction SolidWorks : pièces, poses, contraintes, masses ; ne pas éditer |
| `ROBOT.joints.yaml` | **la seule source à éditer** : arbre cinématique, bornes, mimics, masses, noms, repères |

Tout le reste (`urdf/`, `*.glb`…) est régénéré et ignoré par git.

## Ce que modélise l'URDF

`base_link` sur l'axe des roues motrices, à 36,5 mm du sol, axes REP-103 (x avant,
y gauche, z haut). 178 liens, une pièce par lien ; 15 articulations mobiles :

| Articulation | Type | Débattement |
|---|---|---|
| `left_wheel_joint`, `right_wheel_joint` | continue, axe +y | — |
| `left/right_odometry_suspension_joint` | prismatique, +z | −10,5 à +9,9 mm autour du repos |
| `left/right_odometry_wheel_joint` | continue, axe +y | — |
| `suction_lift_joint` | prismatique, +z | 0 à 104 mm (axe de l'AX-12 de 123 à 227 mm du sol) ; −52 à +52 mm dans `ROBOT.urdf` (extrait à l'axe 175 mm), zéro ramené à la butée basse par `export_ros.py` |
| `suction_plate_joint` | rotoïde, +x | 0 à 90° (AX-12A : 1,5 N·m, 6,18 rad/s) |
| poulies de l'ascenseur des ventouses (×2) | continue, **mimic** de `suction_lift_joint` | 196,35 rad/m |
| leviers des 5 microswitchs | rotoïde | 0 à 30° |

Repères sans géométrie : `laser` (plan du RPLIDAR C1, 379,8 mm du sol),
`gripper_tof_*` (4 VL53L4CD) et `suction_cup_*` (lèvre des 6 ventouses), x selon l'axe
de mesure ou de prise. Masse totale : 6,79 kg.

L'ascenseur du Graal est **masqué** (`exclude: [ascenseur_graal, …]`) : ni géométrie ni
masse, tant qu'il n'est pas figé dans la CAO.

## Reconstruire

Sur n'importe quelle machine, sans SolidWorks (Python ≥ 3.12) :

```bash
pip install "sw2robot @ git+https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2@v0.4.12"
python -m sw2robot.exporter.build software/description/ROBOT --config software/description/ROBOT/ROBOT.joints.yaml
```

Ou dans l'éditeur (`sw2robot-web`, Windows) : *Open…* → coller le chemin de ce dossier
`ROBOT`. L'éditeur réécrit `ROBOT.joints.yaml` à chaque modification et efface alors
ses commentaires : préférer l'édition à la main, puis relire le diff.

## Exporter vers ROS 2 et Gazebo (`export_ros.py`)

`galileo_description` ne lit pas `ROBOT/` directement : `export_ros.py` reconstruit
l'URDF avec sw2robot puis écrit, dans `software/ros2_ws/src/galileo_description` :

| Fichier | Contenu |
|---|---|
| `urdf/galileo_cad.urdf.xacro` | les pièces de la CAO, une par lien, masses et inerties comprises, maillages sous `${mesh_root}/cad/` |
| `config/cad.yaml` | les cotes dont la simulation a besoin : butées de l'ascenseur et de la plaque, rayon des roues, boîte de la plaque, lèvres des 6 ventouses et 4 ToF dans `suction_plate_frame` |
| `meshes/cad/*.dae` | les visuels |

Ces trois sorties sont commitées (la VM et la CI n'ont pas sw2robot) et ne
s'éditent jamais à la main. Le script :

- **fige** toutes les articulations sauf `left/right_wheel_joint`,
  `suction_lift_joint` et `suction_plate_joint` (ADR-068) : poulies, leviers et
  suspensions d'odométrie que rien ne pilote ne sont pas simulés ;
- ramène le **zéro** d'une articulation prismatique commandée sur sa butée basse quand
  la CAO a été extraite plus haut (l'ascenseur est enregistré à l'axe 175 mm) : la
  valeur 0 de l'actionneur reste la butée basse ;
- élargit les **butées Gazebo** de l'ascenseur (5 mm) et de la plaque (0,1 rad)
  hors de la course commandable (ADR-063) ; la course commandable reste celle de
  `robot.yaml` ;
- **fusionne** les pièces d'un maillage en une seule (couleur de la plus grande) : le
  client Gazebo, rendu par Ogre 1, s'arrête sur certains maillages en plusieurs parties
  (chariots MGN : boîte englobante inversée) ;
- ajoute un **frottement** de maintien sur ces deux liaisons, les **collisions
  des roues** (cylindres) et le lien **`suction_plate_frame`** (sur l'axe de
  l'AX-12, x hors de la face, z en haut, plaque à 0), qui porte la collision de
  la plaque, les ventouses et les ToF.

Le reste des collisions (châssis, patins, leviers) est posé par
`galileo.urdf.xacro` depuis `robot.yaml`. `test_sim_assets` vérifie que la
plaque de la CAO est bien le préhenseur de `robot.yaml` (face, largeur,
hauteur, ventouses à ±`cup_spacing`/2).

```bash
pip install "sw2robot @ git+https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2@v0.4.12"
python software/description/export_ros.py
```

## Après une modification de la CAO

1. `sw2robot-web` → *Open…* → `mechanical\ROBOT.SLDASM` (extraction dans `%TEMP%\sw2robot\output\ROBOT`).
2. Copier **seulement** `graph.json` et `meshes\*.3dxml` de ce dossier vers `software/description/ROBOT/`
   (garder notre `ROBOT.joints.yaml`).
3. Reconstruire, puis vérifier le journal : une pièce renommée ou ajoutée apparaît en
   `matched no link` ou se retrouve fixée à `base_link`.
4. `export_ros.py`, puis reporter dans `robot.yaml` toute cote qui a bougé
   (`test_sim_assets` le signale pour la plaque).

Le journal affiche toujours « N component(s) have geometry that is MISSING » : faux
positif, le contrôle de sw2robot ne suit pas le renommage des liens. Contrôlé en comparant
la position de chaque pièce avec une extraction sans renommage : écart nul.

## Limites connues (côté CAO)

- `encodeur-8` est enregistré 2,8 mm sous le repos : à remettre à Y = 40 mm dans `ROBOT`.
- Ascenseur du Graal masqué : sa pince n'a pas de contrainte de course et est enregistrée
  6,3 mm sous le sol. Le réintégrer quand il sera figé (articulation et mimics à recréer).
- Masses non corrigées (pas de valeur fiable) : pompes, électrovannes, écran, BAU,
  MKS SERVO42D, roues Banebots, carte de la pince, interrupteur, courroies. À peser.
- Effort et vitesse des articulations : valeurs par défaut de sw2robot (10, 3,14), sauf
  l'AX-12A. À renseigner avec les moteurs réels.
- Pas d'IMU dans la CAO : son repère reste à ajouter.
- Orientation du 0° du RPLIDAR C1 non vérifiée (repère `laser` posé x avant).
- Collisions : à choisir avec la simulation (`--collision hull|coacd|primitive`).
