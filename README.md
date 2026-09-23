# Galileo — robot principal CDR 2027

Fondation ROS 2 software-only du robot principal Galileo. Le POC valide dans
Gazebo un contrat HAL qui sera implémenté plus tard par le backend CAN, sans
modifier les couches navigation, stratégie ou match.

L’état exécutable courant est dans
[`docs/project/status.md`](docs/project/status.md), les décisions dans
[`docs/design/decisions.md`](docs/design/decisions.md), et le contrat public
dans [`docs/reference/hal-contract.md`](docs/reference/hal-contract.md).

Pour une visite guidée destinée aux développeurs, avec les flux d’exécution et
les diagrammes de la transition simulation → réel, voir
[`docs/design/architecture.md`](docs/design/architecture.md). L’index complet
et la responsabilité de chaque document sont dans [`docs/README.md`](docs/README.md).

## Environnement de développement

La voie supportée est le Dev Container macOS/Linux, disponible en `amd64` et
`arm64`. L’image de base Ubuntu 26.04 / ROS 2 Lyrical est verrouillée par digest
et utilise explicitement Cyclone DDS, comme la CI et la future image robot.
Les paquets apt restent évolutifs ; la CI archive l’ID de l’image effectivement
testée et l’inventaire des paquets. Ce n’est pas une reconstruction bit à bit.

Avec VS Code et l’extension Dev Containers : ouvrir le dépôt, puis
`Ctrl+Shift+P` → **Dev Containers: Reopen in Container**. Chaque terminal
interactif du conteneur source ROS et, une fois construit, `ros2_ws/install`.
Sous Linux, le socket X11 et `DISPLAY` de l’hôte sont transmis, donc
`gui:=true` ouvre le client Gazebo. Le conteneur force le rendu OpenGL logiciel
(`LIBGL_ALWAYS_SOFTWARE=1`) : il n’a pas accès au GPU de l’hôte, et les GPU
virtuels (VMware SVGA3D notamment) affichent une vue 3D noire avec Ogre2.
Sous macOS, cette transmission ne vise pas XQuartz : utiliser
`tools/run_docker.sh` pour la GUI.

Sans VS Code :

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

Construire, dans le conteneur :

```bash
rosdep update
rosdep check --from-paths ros2_ws/src --ignore-src
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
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

## Tester

Le conteneur est la **seule référence**. Un ROS installé sur la machine hôte
peut être d'une autre distribution : ce qu'il dit d'une suite verte ou rouge ne
vaut rien pour ce dépôt.

### Tout, en une commande depuis l'hôte

C'est la commande à lancer avant de pousser. Elle reproduit ce que fait la CI.

```bash
docker build -t galileo-ci -f .devcontainer/Dockerfile .
docker run --rm -v "$PWD:/workspace" -w /workspace/ros2_ws galileo-ci bash -lc '
  source /opt/ros/lyrical/setup.bash
  rm -rf build install log
  colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
  source install/setup.bash
  colcon test
  colcon test-result --verbose
'
```

Compter **5 à 6 minutes**, dont ~4 min 30 pour la seule acceptation Gazebo.

> **`rm -rf build install log` n'est pas une précaution de confort.** Dès qu'une
> définition de `galileo_interfaces` change, un `install/` périmé mélangé à un
> paquet reconstruit décode les constantes de l'ancienne numérotation — en
> silence, sans erreur de build ni de type. C'est arrivé avec ADR-023.

### Cibler une partie de la suite

Une fois dans le conteneur, workspace construit et `install/setup.bash` sourcé :

```bash
# Logique pure, linters et types — quelques dizaines de secondes.
colcon test --packages-skip galileo_sim_bringup

# Acceptation Gazebo headless seule, les deux couleurs — ~4 min 30.
colcon test --packages-select galileo_sim_bringup

# Un seul paquet.
colcon test --packages-select galileo_navigation

# Détail des échecs du dernier run, avec le message complet.
colcon test-result --verbose
```

### Descendre à un fichier ou à un test

`colcon test` masque la sortie test par test. Pour itérer vite, appeler
directement les exécuteurs sous-jacents depuis `ros2_ws` :

```bash
# Un fichier de tests, ou un test précis.
python3 -m pytest src/galileo_navigation/test/test_planner.py -q
python3 -m pytest src/galileo_hal_sim/test -q -k recalibration

# Un test de lancement Gazebo, avec toute la sortie des noeuds.
python3 -m launch_testing.launch_test src/galileo_sim_bringup/test/test_sim_contract.py
python3 -m launch_testing.launch_test src/galileo_sim_bringup/test/test_waypoint_routine.py
```

Les tests de lancement démarrent un vrai Gazebo headless et pilotent le robot par
le contrat public : leur sortie contient les journaux du HAL, du watchdog et des
ponts, ce qui en fait le meilleur outil de diagnostic quand la suite complète
échoue.

### Ce que la CI ajoute, et ce qu'elle ne prouve pas

La CI rejoue la même suite sur runners `amd64` **et `arm64` natifs**, et
construit l'image de développement sur les deux architectures. Elle ne dit en
revanche rien du Raspberry Pi 5 réel — ni temps réel, ni mémoire, ni bus CAN.
Cette vérification-là demande la cible et appartient à la Phase 4.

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

## Piloter le robot à la main

### Ouvrir un second shell dans le MÊME conteneur

Deux `docker run` séparés ne partagent pas le graphe ROS : chacun a sa pile
réseau, et les commandes n'atteindront jamais le simulateur. Il faut un
`docker exec` sur le conteneur qui fait déjà tourner le bringup.

```bash
# Terminal 1 : le simulateur
tools/run_docker.sh
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=false

# Terminal 2, sur l'hôte : entrer dans ce conteneur
docker exec -it "$(docker ps -lq)" bash
source /opt/ros/lyrical/setup.bash && source /workspace/ros2_ws/install/setup.bash
```

### Regarder ce que le robot croit

```bash
ros2 topic echo /localization/state --once   # pose table, révision, incertitude
ros2 topic echo /hal/status --once           # état, session, lease, causes d'inhibition
ros2 action list
```

`/localization/state` est l'autorité sur la pose, pas `/odom` : lui seul porte la
correction appliquée par le dernier recalage.

### Naviguer vers une pose

```bash
ros2 action send_goal --feedback /navigation/navigate_to \
  galileo_interfaces/action/NavigateTo "{target: {x: 1.2, y: 0.6, theta: 0.0}}"
```

La navigation prend et rend elle-même sa lease HAL ; il n'y a rien à acquérir.
Les champs non renseignés prennent leur défaut : session courante acceptée,
aucune barrière de révision, budget de route par défaut.

### Recaler contre un mur

Deux conditions d'admission, sinon le goal est rejeté :

- le mur visé doit être à **moins de `max_approach` (0,50 m)** devant le robot ;
- le disque circonscrit de l'empreinte (**0,166 m**) doit tenir là où il se
  trouve, puisque le HAL commence par pivoter face au mur.

Donc on navigue d'abord près du bord, puis on accoste. Le HAL se met en cap tout
seul : le goal ne porte que le bord visé.

```bash
# Se placer à ~0,28 m du bord sud, loin des autres murs.
ros2 action send_goal --feedback /navigation/navigate_to \
  galileo_interfaces/action/NavigateTo "{target: {x: 1.5, y: 0.40, theta: 0.0}}"

# Accoster. wall : 0=NORTH, 1=SOUTH, 2=EAST, 3=WEST.
ros2 action send_goal --feedback /motion/recalibrate \
  galileo_interfaces/action/Recalibrate "{wall: 1}"

# Vérifier l'effet : correction_revision incrémenté, last_contact_wall à 1,
# contact_evidence à 1 (CONTACT_INFERRED).
ros2 topic echo /localization/state --once
```

Un mur ne fixe que la **normale et le cap**, jamais la coordonnée le long de
lui-même. Pour borner les deux axes il en faut deux perpendiculaires. Après le
premier contact, la navigation effectue elle-même, si la pose courante le
nécessite, un recul borné sous sa lease avant de tourner. On peut donc envoyer
directement le prochain goal de navigation :

```bash
ros2 action send_goal --feedback /navigation/navigate_to \
  galileo_interfaces/action/NavigateTo "{target: {x: 0.45, y: 0.80, theta: 3.14159}}"
ros2 action send_goal --feedback /motion/recalibrate \
  galileo_interfaces/action/Recalibrate "{wall: 3}"
```

Le recul automatique dépend d'une pose fraîche, du dernier mur de contact et
d'un trajet rectiligne restant dans les bornes de la table. S'il est impossible
à établir ou si le HAL refuse le recul, la route échoue : la navigation ne
force jamais la rotation. Ce mécanisme ne détecte pas les obstacles mobiles.

### Primitives et arrêt d'urgence

```bash
ros2 action send_goal /motion/rotate    galileo_interfaces/action/Rotate    "{angle: 1.5708}"
ros2 action send_goal /motion/translate galileo_interfaces/action/Translate "{distance: 0.25}"
ros2 action send_goal /motion/go_to_pose galileo_interfaces/action/GoToPose \
  "{target: {x: 1.0, y: 1.0, theta: 0.0}}"

ros2 service call /emergency_stop galileo_interfaces/srv/EmergencyStop "{engage: true}"
ros2 service call /emergency_stop galileo_interfaces/srv/EmergencyStop "{engage: false}"
```

> **`Motion rejected: ownership or safety permit missing`** signifie qu'une autre
> couche détient la lease HAL — typiquement une route `NavigateTo` encore en
> cours. Ces appels directs passent avec un `lease_id` vide, qui n'est accepté
> que tant que personne ne possède la manœuvre. Attendre la fin de la route, ou
> l'annuler, puis réessayer.

Si le bringup a été lancé avec `namespace:=team/robot`, préfixer tous les noms
ci-dessus par `/team/robot`.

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

Le contrat v0.2 exige une reconstruction de tous les participants. Les limites
actuelles et les capacités restant à valider sur matériel sont suivies dans
[`docs/project/status.md`](docs/project/status.md).
