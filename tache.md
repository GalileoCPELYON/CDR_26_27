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
CI, docs). Tout ce qui suit est **non commité**, dans l'arbre de travail.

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

## Reste à faire (code)

- [ ] `galileo_description` : supprimer les anciens `meshes/*.stl` (hors `meshes/cad/`) et
      ajouter `config` à `install(DIRECTORY …)` dans `CMakeLists.txt` (le xacro lit
      `config/cad.yaml`).
- [ ] `galileo_sim_bringup/launch/robot.launch.py` :
  - `_measured_joints` : `lift → suction_lift_joint`, `plate → suction_plate_joint` ;
  - passer `joint_states.actuators` et `joint_states.joints` au nœud `sim_actuators`, pour que
    RViz et le TF suivent l'ascenseur et la plaque ;
  - vérifier que `mesh_root` pointe toujours sur `share/galileo_description/meshes`.
- [ ] Vérifier `galileo_hal_sim` : `sim/actuators/<nom>` pour les 8 actionneurs, et la mesure
      par `sim/joint_states`.
- [ ] Mettre à jour les tests touchés par les nouveaux noms ou le nouveau modèle :
  - `galileo_sim_bringup/test/test_actuators.py` : `vacuum_low` est maintenant un groupe ;
    l'état publié est par circuit ; ajouter des cas pour la plaque et les verrous ;
  - `galileo_sim_bringup/test/test_sim_assets.py` : il cherche un lien `lift` et les anciens
    STL ;
  - `galileo_hal_core/test/test_actuators.py` et `test_hal_node_ros.py` : vérifier qu'ils
    construisent encore le nœud ;
  - `galileo_hmi/test/test_operator_window.py` : valeurs de `lift` ;
  - lancer toute la suite sur la VM et corriger le reste.
- [ ] Écran opérateur (`galileo_hmi`) : il affiche les 8 actionneurs. Ajouter si besoin des
      boutons par rangée (groupes `vacuum_low`, `vacuum_middle`, `vacuum_high`).
- [ ] Documentation :
  - nouvelle ADR-068 dans `docs/design/decisions.md` (pince de la CAO : course de 50 mm, plaque
    AX-12, 6 circuits groupés par rangée, verrous, hold, description depuis sw2robot) ;
  - mettre à jour `docs/project/status.md`, `docs/reference/hardware.md` (6 pompes et vannes,
    plaque tournante, 4 ToF), `README.md` (commandes de la pince) et `CLAUDE.md` ;
  - `software/description/README.md` : section sur `export_ros.py`.
- [ ] Commit, sans mention de Claude.

## À faire par Lucas sur la VM (validation)

```bash
cd ~/Documents/CDR_26_27 && git pull
cd software/ros2_ws && rm -rf build install log
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose      # me coller les échecs
ros2 launch galileo_sim_bringup robot.launch.py gui:=true hmi:=true
```

Essais manuels de la pince, dans un second terminal du même environnement :

```bash
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: lift, position: rotate}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: plate, position: vertical}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: plate, position: horizontal}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: lift, position: down}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: vacuum_low, position: suction}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: vacuum_low_left, position: hold}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator "{actuator: vacuum_low, position: release}"
# doivent être refusés : plaque avec l'ascenseur à down, ascenseur à up pendant une aspiration
```

À contrôler : le modèle s'affiche avec ses pièces, la plaque tourne dans le bon sens (0 → 90°
trigonométrique vu de face) et une pile de carrière est prise puis lâchée.

## Limites connues (à garder en tête)

- Firmware et catalogue CAN non mis à jour : `galileo_hal_can` ne connaît ni la plaque ni les 6
  circuits. Seule la simulation est concernée.
- Le 4ᵉ ToF de la CAO (en bas à gauche) n'est pas simulé, le firmware n'en connaît que 3.
- Le maintien (`hold`) ne fuit pas en simulation, alors que le vrai circuit fuit lentement.
- Hypothèses à mesurer : vitesse de l'ascenseur (0,05 m/s), vitesse de la plaque (3 rad/s),
  `cup_reach`, masses des pompes, vannes et écran.
- La roue d'odométrie gauche apparaît 2,8 mm sous la table (position de la CAO, accepté).
- Rien n'a encore été compilé : pas d'environnement ROS de mon côté. Seuls les tests Python de
  `galileo_config` et des verrous ont tourné.
