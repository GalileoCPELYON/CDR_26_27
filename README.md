# Galileo — robot principal CDR 2027

Fondation ROS 2 software-only du robot principal Galileo. Le POC valide dans
Gazebo un contrat HAL qui sera implémenté plus tard par le backend CAN, sans
modifier les couches navigation, stratégie ou match.

L’état exécutable courant est dans [`docs/status.md`](docs/status.md), les
décisions dans [`docs/decisions.md`](docs/decisions.md), et le contrat public
dans [`docs/hal_contract.md`](docs/hal_contract.md).

Pour une visite guidée destinée aux développeurs, avec les flux d’exécution et
les diagrammes de la transition simulation → réel, voir
[`docs/architecture_guide.md`](docs/architecture_guide.md).

## Environnement de développement

La voie supportée est le Dev Container macOS/Linux, disponible en `amd64` et
`arm64`. L’image de base Ubuntu 26.04 / ROS 2 Lyrical est verrouillée par digest
et utilise explicitement Cyclone DDS, comme la CI et la future image robot.
Les paquets apt restent évolutifs ; la CI archive l’ID de l’image effectivement
testée et l’inventaire des paquets. Ce n’est pas une reconstruction bit à bit.

```bash
docker build -t galileo-ros -f .devcontainer/Dockerfile .
tools/run_docker.sh
```

`tools/run_docker.sh` bind-mounts le dépôt et forwarde X11 quand un
`DISPLAY` est disponible, pour que `gui:=true` puisse ouvrir le client
Gazebo. Sans display, il retombe silencieusement sur `gui:=false`. Pour un
`docker run` minimal sans GUI :

```bash
docker run --rm -it -v "$PWD:/workspace" -w /workspace galileo-ros
```

Dans le conteneur :

```bash
rosdep update
rosdep check --from-paths ros2_ws/src --ignore-src
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

### Diagnostiquer `Permission denied: log`

Le conteneur doit lancer `colcon` avec `galileo`, et cet utilisateur doit
pouvoir écrire dans le workspace monté. Après une reconstruction du Dev
Container, vérifier :

```bash
id
stat -c '%A %u:%g %n' /workspace /workspace/ros2_ws/log
mkdir /workspace/ros2_ws/log/.permission_probe && rmdir /workspace/ros2_ws/log/.permission_probe
```

Si le dernier test échoue, vérifier sur l'hôte :

```bash
stat -f '%Sp %Su:%Sg %N' ros2_ws/log
```

Un répertoire possédé par `root` peut être réparé par son propriétaire avec
`sudo chown -R "$(id -u):$(id -g)" ros2_ws/log` (ou en supprimant `ros2_ws/log`,
qui est un artefact ignoré par Git), puis le Dev Container doit être
reconstruit. `updateRemoteUserUID` aligne explicitement l'UID de `galileo` sur
celui de l'utilisateur local quand le runtime Dev Container le permet.

## Démarrer le POC

```bash
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=false start_side:=yellow
```

Utiliser `gui:=true` pour l’interface Gazebo et `start_side:=blue` pour la pose
miroir générée depuis la configuration. `namespace:=team/robot` préfixe les
interfaces et isole ce simulateur dans sa propre partition Gazebo. Le futur point d’entrée matériel est
séparé afin que l’image robot ne dépende jamais de Gazebo :

```bash
ros2 launch galileo_robot_bringup robot.launch.py
```

Il échoue volontairement et explicitement tant que le firmware et le HAL CAN ne
sont pas implémentés et validés.

## Contrat public actuel

- actions `/motion/go_to_pose`, `/motion/rotate`, `/motion/translate` et
  `/motion/recalibrate` (accostage sensorless avec position inférée) ;
- services `/motion/lease` et `/motion/permit` : propriété de manœuvre et
  permissions indépendantes expirantes ;
- service `/emergency_stop` et état transient-local
  `/emergency_stop/active` ;
- `/localization/state` (pose cohérente, session, révision, incertitude),
  `/odom`, `/hal/status`, `/diagnostics` et TF REP-105
  `map -> odom -> base_footprint -> base_link` ;
- au-dessus du HAL, action `/navigation/navigate_to` : une pose cible devient
  une route bornée de waypoints exécutée par `GoToPose` sous une lease.
  `/navigation/recover` réarme après une perte de transport réconciliée.

Les topics `/sim/*` sont strictement privés au backend simulation. La
configuration autoritaire se trouve dans `galileo_config/config/field.yaml` et
`galileo_config/config/robot.yaml`; les réglages du contrôleur simulé et de son
watchdog sont séparés dans `galileo_hal_sim/config/hal_sim.yaml`.

Le contrat v0.2 exige une reconstruction de tous les participants. Voir
[le bilan de durcissement](docs/stack_hardening.md) pour les corrections,
la migration et les limites restant à valider sur matériel.
