# Pince dans ROS 2 + Gazebo — état et reste à faire

Objectif : la pince de la CAO 100 % opérationnelle en simulation. Elle doit pouvoir monter et
descendre, tourner, et piloter ses 6 pompes une par une, avec des instructions par rangée
`low` / `middle` / `high`. Le firmware n'est pas touché, seul le HAL simulé dans Gazebo l'est.

Décisions prises avec Lucas :

- **Base logicielle :** on repart de l'archive `soft-v1`.
- **Ascenseur :** course de 50 mm. Le HAL refuse de monter au-dessus de 18 mm quand un circuit
  aspire ou maintient (règle des 350 mm).
- **Rotation de la plaque :** verrou dans le HAL. La plaque ne tourne que si l'ascenseur est
  entre 4 et 16 mm, et l'ascenseur ne sort de cette plage que si la plaque est à 0.
- **Positions nommées :**
  - ascenseur : `down` 0, `rotate` 10 mm, `carry` 15 mm, `up` 50 mm ;
  - plaque : `horizontal` 0, `vertical` 90° ;
  - circuits : `release` 0, `hold` 0.5, `suction` 1.
- **Saisie physique des pierres dans Gazebo.**
- **Accès à la VM :** pas de SSH. Lucas fait pull, build et lancement, puis colle les sorties.

## Déjà fait

Commit `62bb665` : restauration de l'archive (`software/ros2_ws`, firmware, outils, conteneur,
CI, docs). Tout ce qui suit est dans le commit `2106d6c` (wip).

- [x] **`software/description/ROBOT/ROBOT.joints.yaml`** : bornes de l'ascenseur corrigées à
      0–50 mm. L'extraction est au point bas (axe de l'AX-12 à 165 mm), et non à 120,77 mm comme
      je l'avais écrit.
- [x] **`software/description/export_ros.py`** (nouveau) : exporte l'URDF CAO vers
      `galileo_description`. Il produit `urdf/galileo_cad.urdf.xacro`, `config/cad.yaml` et
      `meshes/cad/*.dae`. Il fige les articulations passives, ne garde mobiles que les roues,
      l'ascenseur et la plaque, et ajoute :
  - les collisions des roues ;
  - le lien `suction_plate_frame`, qui porte la plaque, les ventouses et les ToF ;
  - des butées Gazebo un peu élargies (ADR-063).
- [x] **`galileo_description/urdf/galileo.urdf.xacro`** réécrit :
  - inclut le modèle CAO ;
  - collisions primitives tirées de `robot.yaml` (châssis, patins, leviers de recalage) ;
  - deux contrôleurs de position Gazebo (ascenseur, plaque) ;
  - `JointStatePublisher` ;
  - système `Suction` avec 6 circuits ;
  - `MotorBoard`, dont les ToF sont sur `suction_plate_frame` ;
  - LiDAR sur le repère `laser` de la CAO.
- [x] **`galileo_config`** :
  - `robot.yaml` en schéma 6 : géométrie de la CAO (lèvres B20-2 à 0,1491, plaque, mât et BAU
    à leur place, LiDAR à x = 0) et actionneurs `lift`, `plate`, `vacuum_<rangée>_<left|right>` ;
  - les rangées portent `left` et `right` ; `plate`, `turning_lift` et `loaded_lift_max` sont
    ajoutés ;
  - `configuration.py` : groupes (`GripperConfig.groups`, `RobotConfig.commandable_actuators`),
    validations, paramètres `actuator_groups.*` et `gripper.*`, nouvelles correspondances xacro ;
  - schéma JSON, tests et fixture `grail_robot.yaml` mis à jour ;
  - **171 tests passés en local** (hors linters et `test_walls`, qui demande ROS).
- [x] **`galileo_strategy`** :
  - `strategy_node.cpp` accepte les groupes (`actuator_groups.*`) ;
  - points des thèmes `walls`, `castle` et `test` déplacés de ≤ 2 mm : la face avant passe de
    0,1464 à 0,1491, donc le rayon de pivotement grandit. Tous les thèmes repassent la validation
    de `galileo_config`.
- [x] **`galileo_strategy_editor`** : les groupes sont proposés et chronométrés (`editor_window`,
      `motion`).
- [x] **`galileo_hal_core`** :
  - `gripper_guard.py` (nouveau) pour les verrous, avec 5 tests passés en local ;
  - `actuator_node.py` : un goal sur un groupe déplace tous ses membres ; les verrous sont
    appliqués ; les articulations mesurées sont publiées sur `joint_states` ;
  - `package.xml` : ajout de `sensor_msgs`.
- [x] **`galileo_simulation/src/suction.cpp`** : 3 états. Sous 0,25 le circuit lâche, dès 0,75
      il prend, entre les deux il maintient.

## Fait sur la VM (9 novembre 2026)

- [x] `galileo_description` : anciens STL et `software/tools/cad_meshes` supprimés, `config`
      installé.
- [x] `robot.launch.py` : `lift → suction_lift_joint`, `plate → suction_plate_joint`, mesurés
      sur `sim/joint_states` et republiés sur `joint_states` (TF et RViz suivent) ; `mesh_root`
      et le pont `sim/actuators/<nom>` des 8 actionneurs vérifiés.
- [x] Compilation complète du premier coup ; URDF valide (`check_urdf`, `gz sdf`).
- [x] Deux défauts du modèle trouvés dans Gazebo, corrigés à la source puis régénérés
      (`export_ros.py` avec sw2robot v0.4.12) :
  - collision de la plaque en croix de deux boîtes : la boîte englobante heurtait la table
    vers 45° (la plaque réelle a des coins arrondis, 161,6 mm de l'axe au plus) ;
  - effort de l'ascenseur 75 N au lieu de 10 N (`ROBOT.joints.yaml`, HYPOTHESIS) : l'équipage
    de 0,89 kg glissait jusqu'à la butée.
- [x] Tests mis à jour : `test_sim_assets` (plaque de la CAO = préhenseur de `robot.yaml`),
      `test_actuators` (plaque, groupes, circuits, verrous ; allure en charge sur la vérité
      terrain), `test_themes` et l'éditeur (groupes commandables), mypy de `galileo_hal_core`.
      `test_operator_window` et les tests du HAL passaient sans changement.
- [x] Validé dans Gazebo : les commandes ci-dessous, les refus des quatre verrous, et une pile
      de carrière prise (`TakeStack`) puis posée (`BuildWall`) par `test_actuators`.
- [x] Docs : ADR-068, `status.md`, `hardware.md`, `README.md`, `CLAUDE.md`,
      `software/description/README.md`.

## Reste à faire

- [ ] Écran opérateur : boutons par rangée (groupes) si l'usage le demande ; il pilote déjà les
      8 actionneurs un par un.
- [ ] `mechanical/README.md` (l. 748) renvoie encore à `software/tools/cad_meshes`, supprimé :
      à remplacer par `software/description/export_ros.py` (hors périmètre de cette branche).
- [ ] Hors pince, en échec sur la suite (détail dans `docs/project/status.md`) :
  - séquence de départ (`test_start_calibration`, `test_strategy`, `test_match`) : après le
    contact nord, le robot de la CAO n'a pas la place de pivoter vers le relais ouest ;
    `field.yaml` (placement 0,27 / 1,73, non commité) est nécessaire mais pas suffisant ;
  - `test_lidar` : le plan du scan traverse le visuel du C1 de la CAO, qui aveugle le
    `gpu_lidar` ;
  - tests du Graal (`galileo_game`, `galileo_strategy`) sur un robot qui n'en a plus.

## Limites connues (à garder en tête)

- Firmware et catalogue CAN non mis à jour : `galileo_hal_can` ne connaît ni la plaque ni les 6
  circuits. Seule la simulation est concernée.
- Le 4ᵉ ToF de la CAO (en bas à gauche) n'est pas simulé, le firmware n'en connaît que 3.
- Le maintien (`hold`) ne fuit pas en simulation, alors que le vrai circuit fuit lentement.
- Hypothèses à mesurer : vitesse de l'ascenseur (0,05 m/s), vitesse de la plaque (3 rad/s),
  effort de l'ascenseur (75 N), `cup_reach`, masses des pompes, vannes et écran.
- La roue d'odométrie gauche apparaît 2,8 mm sous la table (position de la CAO, accepté).
