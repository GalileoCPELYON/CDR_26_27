# Galileo — robot principal CDR 2027

Fondation ROS 2 software-only du robot principal Galileo. Le POC valide dans
Gazebo un contrat HAL qui sera implémenté plus tard par le backend CAN, sans
modifier les couches navigation, stratégie ou match.

L’état exécutable courant est dans
[`docs/project/status.md`](docs/project/status.md), les décisions dans
[`docs/design/decisions.md`](docs/design/decisions.md), et le contrat public
dans [`docs/reference/hal-contract.md`](docs/reference/hal-contract.md).
Les deux PDF du règlement sont dans [`docs/reglement/`](docs/reglement/) ; leur
impact sur le robot principal est suivi dans
[`docs/reference/reglement-2027.md`](docs/reference/reglement-2027.md).

Pour une visite guidée destinée aux développeurs, avec les flux d’exécution et
les diagrammes de la transition simulation → réel, voir
[`docs/design/architecture.md`](docs/design/architecture.md). L’index complet
et la responsabilité de chaque document sont dans [`docs/README.md`](docs/README.md).

La [carte géométrique initiale](docs/reference/field-map.md) se superpose au fond
avec « Plan initial » dans l'éditeur et dans Outils → Carte de l'écran opérateur.
Elle montre les zones et les pierres nominales du règlement officiel, avec les hypothèses
tracées dans `field.yaml` (schéma 3). Un lieu de stratégie posé sur un
élément de la carte en prend le nom (`tower_south`, `quarry_center_south`…),
vérifié au chargement : la carte reste la seule source des noms.

## Environnement de développement

La voie supportée est le Dev Container macOS/Linux, disponible en `amd64` et
`arm64`. L’image de base Ubuntu 26.04 / ROS 2 Lyrical est verrouillée par digest
et utilise explicitement Cyclone DDS, comme la CI et la future image robot,
configuré pour le seul loopback (`.devcontainer/cyclonedds.xml`) : le graphe
n’est pas visible depuis une autre machine, sauf à relancer avec
`CYCLONEDDS_URI=` vide.
Les paquets apt restent évolutifs ; la CI archive l’ID de l’image effectivement
testée et l’inventaire des paquets. Ce n’est pas une reconstruction bit à bit.

Hors conteneur (ROS installé sur la machine), reproduire ce choix avant de
lancer quoi que ce soit : `ros-lyrical-rmw-cyclonedds-cpp` installé,
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` et
`CYCLONEDDS_URI=file://<dépôt>/.devcontainer/cyclonedds.xml`. Sans eux, ROS
prend Fast DDS en multicast : sur une VM chargée, des annonces de découverte
se perdent, des réponses d’action n’arrivent jamais (`failed to send response`,
séquence de départ en `TRANSPORT_LOST`) et `ros2 node list` ne voit qu’une
partie du graphe.

Avec VS Code et l’extension Dev Containers : ouvrir le dépôt, puis
`Ctrl+Shift+P` → **Dev Containers: Reopen in Container**. Chaque terminal
interactif du conteneur source ROS et, une fois construit, `software/ros2_ws/install`.
Sous Linux, le socket X11 et `DISPLAY` de l’hôte sont transmis, donc
`gui:=true` ouvre le client Gazebo. Le conteneur force le rendu OpenGL logiciel
(`LIBGL_ALWAYS_SOFTWARE=1`) : il n’a pas accès au GPU de l’hôte, et les GPU
virtuels (VMware SVGA3D notamment) affichent une vue 3D noire avec Ogre2.
Le client est donc allégé pour le CPU (`galileo_simulation/gui/gui.config`) :
rendu Ogre 1, vue 3D et statistiques seulement, sans ombres, texture de table
en 1500 × 1000 et llvmpipe borné à deux threads. Surveiller le
facteur temps réel affiché : s’il chute, le HAL et la carte moteurs manquent de CPU.
Sous macOS, cette transmission ne vise pas XQuartz : utiliser
`software/tools/run_docker.sh` pour la GUI.

Sans VS Code :

Depuis la racine du dépôt (le dossier qui contient `Robot_principal/`) :

```bash
docker build -t galileo-ros -f .devcontainer/Dockerfile .
Robot_principal/software/tools/run_docker.sh
```

`software/tools/run_docker.sh` bind-mounts le dépôt et forwarde X11 quand un
`DISPLAY` est disponible, pour que `gui:=true` puisse ouvrir le client
Gazebo. Sans display, il retombe silencieusement sur `gui:=false`. Pour un
`docker run` minimal sans GUI :

```bash
docker run --rm -it -v "$PWD/Robot_principal:/workspace" -w /workspace galileo-ros
```

Construire, dans le conteneur :

```bash
rosdep update
rosdep check --from-paths software/ros2_ws/src --ignore-src
cd software/ros2_ws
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
stat -c '%A %u:%g %n' /workspace /workspace/software/ros2_ws/log
mkdir /workspace/software/ros2_ws/log/.permission_probe && rmdir /workspace/software/ros2_ws/log/.permission_probe
```

Si le dernier test échoue, vérifier sur l'hôte :

```bash
stat -f '%Sp %Su:%Sg %N' software/ros2_ws/log
```

Un répertoire possédé par `root` peut être réparé par son propriétaire avec
`sudo chown -R "$(id -u):$(id -g)" software/ros2_ws/log` (ou en supprimant `software/ros2_ws/log`,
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
docker run --rm -v "$PWD/Robot_principal:/workspace" -w /workspace/software/ros2_ws galileo-ci bash -lc '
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

# Acceptation Gazebo headless seule, les deux couleurs — plusieurs minutes.
colcon test --packages-select galileo_sim_bringup

# Un seul paquet.
colcon test --packages-select galileo_navigation

# Détail des échecs du dernier run, avec le message complet.
colcon test-result --verbose
```

### Descendre à un fichier ou à un test

`colcon test` masque la sortie test par test. Pour itérer vite, appeler
directement les exécuteurs sous-jacents depuis `software/ros2_ws` :

```bash
# Un fichier de tests, ou un test précis.
python3 -m pytest src/galileo_navigation/test/test_planner.py -q
python3 -m pytest src/galileo_hal_can/test -q -k docking

# Un test de lancement Gazebo, avec toute la sortie des noeuds.
python3 -m launch_testing.launch_test src/galileo_sim_bringup/test/test_sim_contract.py
python3 -m launch_testing.launch_test src/galileo_sim_bringup/test/test_waypoint_routine.py
```

Les tests de lancement démarrent un vrai Gazebo headless et pilotent le robot par
le contrat public : leur sortie contient les journaux du HAL, de la carte moteurs
et des ponts, ce qui en fait le meilleur outil de diagnostic quand la suite complète
échoue.

### Ce que la CI ajoute, et ce qu'elle ne prouve pas

La CI rejoue la même suite, dans la même image, sur un runner `amd64`
auto-hébergé : qualité, puis l'acceptance Gazebo sur chacun des deux chemins
sous le HAL (ADR-056, [runner de CI](docs/reference/ci-runner.md)). Elle ne
se lance que si `software/`, `.devcontainer/` ou le workflow changent.
L'`arm64` n'y est pas : la commande ci-dessus, lancée sur un Mac Apple
Silicon, le teste nativement. La CI ne dit rien non plus du Raspberry Pi 5
réel — ni temps réel, ni mémoire, ni bus CAN. Cette vérification-là demande
la cible et appartient à la Phase 4.

## Démarrer le POC

```bash
source /opt/ros/lyrical/setup.bash
source software/ros2_ws/install/setup.bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=false start_side:=yellow
```

Arguments du bringup simulation :

| Argument | Valeurs | Défaut | Effet |
|---|---|---|---|
| `gui` | `true` / `false` | `true` | Ouvre la fenêtre Gazebo ; `false` = headless, le mode testé en CI. |
| `start_side` | `yellow` / `blue` | `yellow` | Couleur de départ : pose de départ que le HAL croit au lancement, apparition, couleur initiale de l'écran. Le bleu est le miroir généré. |
| `placement` | `auto` / `start` / `corner` | `auto` | `auto` : `corner` avec l'écran (`hmi:=true`), dont « Lancer le recalage » déclare le robot au coin, `start` sinon. `start` : le robot apparaît à la pose de départ, dans la salle du trône (85 mm au nord de son centre, pour laisser la place au Graal). `corner` : il apparaît à une pose tirée au hasard près du coin de table (±4 cm, ±0,1 rad), comme une pose à la main avant la [séquence de départ](#séquence-de-départ). Dans les deux cas, le HAL croit être à la pose de départ tant que la séquence n'a pas déclaré le coin. |
| `placement_seed` | texte libre | vide | Graine du tirage de `placement:=corner` et des téléportations de l'écran : la même graine rejoue les mêmes poses ; vide = nouveau tirage à chaque lancement. |
| `hmi` | `true` / `false` | `false` | Ouvre l'[écran opérateur](#écran-opérateur) dans une fenêtre. Hors processus critiques : le fermer n'arrête rien. |
| `lidar` | `true` / `false` | `false` | Simule le LiDAR (RPLIDAR C1) sur `scan`. En rendu logiciel, il suspend parfois la physique assez longtemps pour que le HAL arrête un mouvement (voir l'[état](docs/project/status.md)). La pile robot ne démarre qu'après le premier scan. |
| `grail` | `auto` / `true` / `match` / `false` | `auto` | Le Graal de l'équipe (un calice doré) sur sa palette dans la salle du trône, à `grail_pose` de `field.yaml` (ADR-060). `true` : posé dès le lancement. `match` : les mains de l'opérateur simulé le posent quand le match est armé, après la séquence de départ. `auto` : `match` avec l'écran (`hmi:=true`), `false` sinon. La séquence `GrailToRoof` du thème `walls` le monte sur les cliquets, et l'arbre `walls` la joue en rentrant, les mains vides. La table crue ne le croit posé qu'avec `true` ou `match`. |
| `firmware` | `true` / `false` | `false` | La carte actionneurs dans Gazebo. `false` : la carte émulée de `galileo_hal_sim`, qui porte tous les actionneurs, tiroir compris (ADR-075). `true` : son firmware sous `galileo_hal_can` (ADR-070), refusé tant que le catalogue CAN ne porte pas le tiroir. La carte moteurs est toujours son firmware. |
| `strategy_theme` | nom de dossier | `walls` | Thème de `galileo_strategy` proposé au départ ; l'écran opérateur peut en choisir un autre pendant la préparation. |
| `namespace` | nom ROS | vide | Préfixe les interfaces (`team/robot` → `/team/robot/...`) et isole ce simulateur dans sa propre partition Gazebo. |
| `hal_critical` | `true` / `false` | `true` | Arrête tout le bringup si le HAL meurt. `false` est réservé au test de contrat qui tue le HAL exprès. |
| `field_config`, `robot_config` | chemins | fichiers installés de `galileo_config` | Autres `field.yaml` / `robot.yaml`, validés au chargement. |

Exemple pour jouer la séquence de départ avec l'écran :

```bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=true start_side:=blue placement:=corner hmi:=true
```

Le LiDAR simulé publie sur `scan`, y compris en headless. Par défaut
(`lidar:=computed`), le scan est calculé sans rendu contre les robots adverses
simulés : sur la table vide il ne voit rien, les bordures passant sous le
faisceau. Poser un adversaire, puis le voir dans les obstacles de la perception
(ADR-038) ; un `NavigateTo` qui le traverse s'arrête devant lui avec
`PREEMPTED` :

```bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=false
software/tools/place_opponents.sh 1.3 1.0
ros2 topic echo /perception/obstacles --once
ros2 action send_goal /navigation/navigate_to galileo_interfaces/action/NavigateTo \
  "{target: {x: 2.0, y: 1.0, theta: 0.0}}"
software/tools/place_opponents.sh
```

Avec `lidar:=rendered`, Gazebo rend le capteur : il voit tous les modèles, mais
suspend la physique par moments (voir l'état du projet), ce qui fait échouer
les mouvements longs.

Le futur point d’entrée matériel est séparé afin que l’image robot ne dépende
jamais de Gazebo :

```bash
ros2 launch galileo_robot_bringup robot.launch.py
```

Il échoue volontairement et explicitement tant que la chaîne n'est pas validée
sur le robot. Le backend `galileo_hal_can` (ADR-049) et le firmware de la carte
moteurs (ADR-050) parlent le catalogue CAN, mais chacun n'a encore été testé
que contre une imitation de l'autre.

## Piloter le robot à la main

### Ouvrir un second shell dans le MÊME conteneur

Deux `docker run` séparés ne partagent pas le graphe ROS : chacun a sa pile
réseau, et les commandes n'atteindront jamais le simulateur. Il faut un
`docker exec` sur le conteneur qui fait déjà tourner le bringup.

```bash
# Terminal 1 : le simulateur
software/tools/run_docker.sh
source /opt/ros/lyrical/setup.bash && source software/ros2_ws/install/setup.bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=false

# Terminal 2, sur l'hôte : entrer dans ce conteneur
docker exec -it "$(docker ps -lq)" bash
source /opt/ros/lyrical/setup.bash && source /workspace/software/ros2_ws/install/setup.bash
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
Tant que la ligne droite garde le robot à l'écart des pierres initiales, le
feedback annonce un seul waypoint, la cible finale : le robot la rejoint sans
freiner à un point intermédiaire. Sinon, la navigation contourne les carrières
par quelques coins ; une cible trop proche des pierres, ou inatteignable, finit
en `NO_ROUTE` (17) sans bouger (ADR-041).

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

### Séquence de départ

Séquence annexe, à lancer pendant les trois minutes de préparation (ou à tout
moment pour se recaler) : le robot, posé à la main près du coin de table, se
recale sur deux murs puis se gare au centre de sa salle du trône. Aujourd'hui
elle ne tourne qu'en simulation ; le bringup robot échoue tant que le firmware
ne parle pas le catalogue CAN.

**1. Poser le robot.** Près du coin de table **nord** de sa couleur (jaune :
coin x = 0, y = 2 m ; bleu : coin x = 3 m, y = 2 m), **face à la table**, à
l'œil, **sans toucher les murs** :

```
   coin (0, 2 m)
     ┌──────────────────────► x
     │ ≥4 cm   ≥6 cm entre le flanc et le mur nord
     │   ┌──────────┐
     │   │  robot ─►│  face à la table (+x)
     │   └──────────┘
     │
   y ▼                         jaune, vu de dessus
```

- au moins **~4 cm** entre l'arrière et le mur ouest (est pour le bleu), et
  **~6 cm** entre le flanc et le mur nord ; plus près, le robot ne peut pas
  pivoter sans frotter ;
- viser la pose nominale : **8,5 cm** derrière, **10 cm** sur le flanc, droit ;
  la séquence tolère ±4 cm et ±6° autour ;
- le bleu est le miroir exact : même coin nord, arrière contre le mur est.

Ce coin est l'**écurie nord** : poser les PAMI une fois que le robot l'a quittée.
Le chemin vers le mur nord puis la salle du trône doit être libre ; le Graal
peut déjà être posé : la séquence ne passe jamais dessus.

**2. Lancer le système.** En simulation, `placement:=corner` fait apparaître le
robot à une pose **tirée au hasard** dans la tolérance (±4 cm, ±6°) autour de la
pose nominale, comme une vraie pose à l'œil ; le HAL croit encore être à la pose
de départ, comme un vrai robot qu'on vient de poser :

```bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=true start_side:=yellow placement:=corner
```

La pose tirée est affichée (`Robot spawned at ...`). Pour rejouer exactement la
même, ajouter `placement_seed:=<n'importe quel texte>`. Attendre
`Start calibration is READY` dans les logs.

**3. Déclencher la séquence**, depuis un second shell (voir plus haut) :

```bash
# side : 0 = jaune, 1 = bleu. placement : 1 = robot posé près du coin.
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 1}"
```

`placement` est obligatoire : un goal sans lui est refusé, pour ne jamais
déclarer une pose de coin à un robot qui n'y est pas.

**4. Suivre le feedback.** `step` indique l'étape, `wall` le mur visé
(0 = nord, 1 = sud, 2 = est, 3 = ouest) :

| `step` | Ce que fait le robot |
|---|---|
| 0 | déclare au HAL la pose nominale de coin ; ne bouge pas (seulement avec `placement: 1`) |
| 1 | rejoint la pose d'approche du mur `wall` |
| 2 | pivote face au mur `wall` et l'accoste lentement |
| 3 | quitte le dernier mur et rejoint la pose de départ |

Ordre : mur sud sur place, puis mur de sa couleur à hauteur de la salle du
trône, puis pose de départ. Le budget total est de 90 s.

**5. Vérifier.** Le résultat doit porter `code: 1` (`SUCCEEDED`) et `pose`
proche de (0,25 ; 1,0 ; 0) en jaune, (2,75 ; 1,0 ; π) en bleu. Contrôler :

```bash
ros2 topic echo /localization/state --once
# correction_revision a augmenté, last_contact_wall = mur de la couleur (3 ou 2)
```

Sur la vraie table, vérifier à l'œil que le robot est entièrement dans la
salle du trône, puis poser Graal et PAMI.

**6. Relancer après une séquence réussie.** Tant que personne n'a déplacé le
robot à la main, on peut recommencer depuis là où il est, par exemple pour se
recaler juste avant la fin de la préparation :

```bash
# placement : 2 = garder l'estimation courante, ne rien déclarer.
ros2 action send_goal --feedback /localization/calibrate_start \
  galileo_interfaces/action/CalibrateStart "{side: 0, placement: 2}"
```

Le robot quitte la salle du trône, ré-accoste le mur sud puis le mur de sa
couleur, et revient se garer. Si le robot a été déplacé à la main entre-temps,
reposer près du coin et relancer avec `placement: 1` : relancer avec `2` d'un
robot déplacé ferait partir la séquence d'une pose fausse.

**7. En cas d'échec**, le robot s'arrête là où il est. Lire `outcome.detail`,
reposer le robot près du coin (étape 1) puis relancer avec `placement: 1`
(étape 3) : la pose déclarée remplace l'ancienne estimation.

| `code` | Signification | Que faire |
|---|---|---|
| 16 `CALIBRATION_INCONSISTENT` | un contact a déplacé la pose plus que la tolérance ne l'explique : arrêt sur un PAMI, une pierre, ou robot posé trop loin de la pose nominale | dégager le chemin, reposer plus près de la pose nominale |
| 13 `CONTACT_UNCONFIRMED` | le HAL a bloqué trop loin du mur ou de travers | idem |
| 9 `NO_CONTACT` | le mur n'a jamais été touché : robot posé bien plus loin que prévu | reposer près du coin |
| 10 `HAL_REJECTED` | déclaration ou mouvement refusé : autre client qui tient le HAL, robot trop près d'un mur pour pivoter | attendre la fin de l'autre manœuvre, reposer avec plus de marge |
| 5 `ESTOPPED` | arrêt d'urgence | réarmer l'e-stop puis relancer |
| 4 `TIMEOUT` | budget de 90 s dépassé | relancer |
| 2 `CANCELED` | annulation (Ctrl+C dans `send_goal`) | relancer quand prêt |

Les commandes pour tester chaque cas (automatiques et scénarios manuels en
simulation) sont dans
[docs/reference/tests-sequence-depart.md](docs/reference/tests-sequence-depart.md).

Pose nominale, murs et approches : `start_calibration` dans
`software/ros2_ws/src/galileo_config/config/field.yaml`. Tolérances et budget :
`software/ros2_ws/src/galileo_localization/config/start_calibration.yaml`.

### Écran opérateur

L'écran tactile du robot (ADR-026) s'ouvre dans une fenêtre en simulation :

```bash
ros2 launch galileo_sim_bringup robot.launch.py gui:=true placement:=corner hmi:=true

# Ou seul, contre un bringup déjà lancé ; fullscreen:=true pour le vrai écran.
ros2 run galileo_hmi operator_screen --ros-args -p fullscreen:=false
```

L'écran suit la préparation dans son ordre (ADR-026). Le rail de gauche liste
les étapes **1 Couleur**, **2 Stratégie**, **3 Recalage** et **4 Match**, chacune
avec son état (✓ fait, ! à revoir) et un mot sur elle. En dessous se trouvent
l'outil **Carte**, puis **ARRÊT**, toujours au même endroit. Une touche ouvre
n'importe quelle page ; **Suivant : … →** mène à l'étape d'après. Chaque page
dit en une ligne à quoi elle sert. L'écran impose son thème sombre, quel que
soit celui du bureau.

1. **Couleur** : jaune ou bleu. La couleur appartient au match
   (`match/state`).
2. **Stratégie** : le thème joué, avec son parcours tracé sur la table.
3. **Recalage** : poser le robot près du coin, puis **Lancer le recalage**.
   Avant, **Réarmer l’ascenseur** le référence à nouveau sur son fin de
   course (en bas, il remonte de quelques millimètres et redescend dessus ;
   plus haut, il descend), puis le laisse à sa position initiale. Refusé
   plaque tournée, armé ou sous arrêt d'urgence, comme tout actionneur.
   Pendant la séquence, l'écran affiche l'étape et propose **Annuler** ; à la
   fin, il affiche le succès, ou le code d'échec et la consigne. **Relancer
   ici** n'apparaît qu'après une séquence qui a laissé la pose digne de
   confiance : c'est aussi le moyen de se recaler après des essais qui ont
   déplacé le robot. On le fait en dernier, juste avant d'armer.
4. **Match** : liste ce qui empêche encore d'armer, puis **Armer** fige le
   robot jusqu'au départ. En simulation, **Tirer la tirette** lance le match :
   100 s de temps simulé, puis le robot est figé jusqu'à **Nouveau match**, qui
   ramène à l'étape 1. Sur le vrai robot, ce bouton n'existe pas : on tire le
   vrai cordon. Une fois armé, l'écran reste sur cette page, en lecture seule,
   avec la carte et le temps restant.

Sous les étapes, **Outils** ouvre trois pages, avec « ← » pour revenir aux outils :

- **Carte** : la vue de dessus décrite plus bas ;
- **Séquences** : choisir une séquence du thème et ses lieux, **Jouer**,
  **Arrêter**. Aussi depuis « Tester une séquence » à l'étape 2. Le robot
  bouge : l'étape Recalage repasse **à refaire**, et **Relancer ici** le recale
  là où il est ;
- **Actionneurs** : la valeur de chaque actionneur en direct, mesurée ou
  seulement commandée ; ses positions nommées en un geste ; **−** / **+** pour
  l'ajuster par pas de 0,01 ou 0,1, sans sortir de ses bornes. La valeur
  trouvée se recopie à la main dans `robot.yaml` : l'écran n'écrit aucun
  fichier.

Le bouton **ARRÊT** engage l'arrêt logiciel, puis devient **Réarmer
l'arrêt** ; il ne remplace pas l'arrêt d'urgence matériel. Fermer l'écran
n'arrête rien d'autre.

En simulation, **changer d'équipe** téléporte le robot près du coin de la
nouvelle couleur, à une pose tirée au hasard comme une vraie pose à la main.
**Recommencer** annule la séquence en cours, attend son arrêt, repose le
robot près du coin de la couleur choisie et remet l'écran au départ ; il ne
réarme pas l'arrêt logiciel. La téléportation est refusée pendant un
mouvement. Sur le vrai robot, ces deux gestes restent à faire à la main : le
service de simulation `sim/place_robot` n'y existe pas.

La page **Carte** (et la page Match une fois armé) montre une **vue de dessus** : la table et le robot là où il **croit**
être : la pose publiée dans `localization/state`, jamais la vérité Gazebo. Le
cadre rouge pointillé est l'enveloppe d'erreur annoncée, le robot grisé une
pose périmée. En simulation elle est dessinée sur l'image de la table ; sans
image, depuis `field.yaml` seul. Elle coûte presque rien : sur une machine sans
GPU, préférer `gui:=false hmi:=true` au client Gazebo pour le travail courant.
Les retours du scan s'y affichent en violet, placés
depuis la même pose estimée : un scan qui ne colle pas aux mâts montre une pose
fausse. Les bordures sont sous le faisceau (ADR-007) : sur une table vide, rien
ne s'affiche. Un scan de plus de 0,5 s n'est plus montré.
Pour voir quelque chose, poser un adversaire : `software/tools/place_opponents.sh 2.2 1.4`.

L'image doit contenir `python_qt_binding` : reconstruire le conteneur après
cette mise à jour du `Dockerfile`.

### Stratégie

Pendant le match, `galileo_strategy` joue l'arbre du thème choisi sur l'écran
opérateur (liste « Stratégie », en préparation seulement ; `strategy_theme`
fixe le thème de départ, ADR-030). Le thème `walls` prend une carrière entière
avec le préhenseur à ventouses et la pose telle quelle sur une zone de mur
(trois pierres couchées empilées, thème E.1), trois fois, puis rentre dans la
salle du trône ; armer puis tirer la tirette depuis l'écran suffit pour le
voir. Dans Gazebo, les pierres sont réellement tenues, levées et lâchées
(ADR-044).

Écrire un thème, c'est créer `software/ros2_ws/src/galileo_strategy/themes/<thème>/`
avec deux fichiers, et des séquences si besoin :

- `points.yaml` : des lieux nommés **côté jaune** (`x`, `y`, `theta` en repère
  table). Le bleu est généré ; `start`, la pose de départ, existe toujours.
  Un lieu peut porter `wall: north|south|east|west` : le bord à accoster
  depuis ce lieu pour se recaler (miroité pour le bleu, ADR-032).
- `tree.xml` : un arbre BehaviorTree.CPP v4 qui combine les feuilles
  `NavigateTo target="…"`, `Translate distance="…"` (m, + avant ;
  `contact="true"` pour une approche courte au contact de ce qui est devant),
  `Rotate angle="…"` (rad, sens trigonométrique pour le jaune, inversé pour le
  bleu), `Recalibrate target="…"` (lieu qui porte un `wall`),
  `MoveActuator actuator="…" position="…"` (actionneur et position nommés
  dans `robot.yaml`), `Wait seconds="…"`, `TimeRemainingAbove seconds="…"`,
  `IsSide side="yellow|blue"` et les nœuds de contrôle standard
  (`Sequence`, `Fallback`, `ReactiveSequence`, `RetryUntilSuccessful`…).
  `Recalibrate` échoue sur un contact jugé incohérent (PAMI, adversaire) :
  la localisation a alors remis la pose d'avant. `MoveActuator` réussit
  quand la position est mesurée atteinte, ou, en boucle ouverte, commandée
  le temps de sa course ; sous un `Parallel`, le robot roule et bouge son
  actionneur en même temps. Armé, après la fin ou sous arrêt d'urgence, il
  est refusé comme un mouvement (ADR-033).

- `sequences/*.xml` (ADR-031) : des sous-arbres réutilisables — prendre des
  blocs, les déposer — écrits et mis au point une fois. Chaque paramètre est un
  lieu, déclaré dans le `<TreeNodesModel>` et lu en `{place}` ;
  `tree.xml` les appelle par `<SubTree ID="TakeStack" place="quarry_center_south"/>`. Une
  séquence ne reprend pas ses échecs : c'est `tree.xml` qui décide.

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="GoAndBack">
    <Sequence>
      <NavigateTo target="{place}"/>
      <Wait seconds="1"/>
      <NavigateTo target="start"/>
    </Sequence>
  </BehaviorTree>
  <TreeNodesModel>
    <SubTree ID="GoAndBack"><input_port name="place"/></SubTree>
  </TreeNodesModel>
</root>
```

Les tests chargent chaque thème avec le vrai moteur et vérifient que chaque
lieu nommé existe et laisse le robot pivoter ; un lieu mal orthographié, un
paramètre non déclaré ou oublié par l'arbre arrêtent aussi le bringup au
démarrage.

Pendant la préparation seulement, une séquence se joue seule, avec la couleur
du match, pour la mettre au point sur la table (depuis un second terminal du
conteneur qui fait tourner le bringup) :

```bash
ros2 action send_goal /strategy/run_sequence galileo_interfaces/action/RunSequence \
  "{sequence: GoAndBack, parameters: [place], places: [quarry_center_south]}"
```

**Actionneurs** (ADR-033). Ils se déclarent dans `robot.yaml`, section
`robot.actuators` : bornes `min`/`max` dans leur unité (rad pour un servo,
0/1 pour une pompe), `speed`, `initial` et des `positions` nommées.
`feedback: true` (la carte mesure la position) exige une `tolerance`. Ce sont
ceux de la **pince** de la CAO (ADR-068), décrite par `robot.gripper` :

| Actionneur | Unité, course | Positions | Mesure |
|---|---|---|---|
| `lift` (ascenseur) | m, 0 à 0,104 | `down` 0, `carry` 0,015, `pillars` 0,037, `stand` 0,047, `rotate` 0,052, `turn_pair` 0,087, `lintel` 0,1, `up` 0,104 | oui |
| `plate` (plaque basse, AX-12) | rad, 0 à π/2 | `horizontal` 0, `vertical` π/2 | oui |
| `drawer` (tiroir, 2ᵉ AX-12) | m, 0 à 0,14 | `in` 0, `out` 0,14 | oui |
| `vacuum_{low,middle,high}_{left,right}` (un circuit par ventouse) | 0 à 1 | `release` 0, `hold` 0,5, `suction` 1 | non |

Les groupes `vacuum_low`, `vacuum_middle` et `vacuum_high` commandent les deux
circuits d'une rangée en un seul goal. `hold` arrête la pompe et garde la
vanne fermée : la ventouse tient sans aspirer. Le HAL refuse ce que la
mécanique interdit (ADR-075) : tourner la plaque sans le tiroir sorti, ou avec
l'ascenseur hors de 38–93 mm (82–93 mm quand la plaque tient la paire), rentrer
le tiroir plaque tournée, monter au-dessus de 18 mm ou aspirer là-haut tant
qu'un circuit aspire ou maintient. Le tiroir ne bouge qu'à l'arrêt, et le robot
ne roule pas tiroir sorti. En simulation (`firmware:=false`, par défaut), la
carte émulée de `galileo_hal_sim` mène les mécanismes de Gazebo et les mesure
sur ses liaisons, et chaque circuit qui aspire prend la pierre sur laquelle sa
ventouse est posée. Avec `firmware:=true`, le firmware de la carte (ADR-070) ;
son ascenseur se référence au premier goal, mais il ne porte pas encore le tiroir. On les règle depuis la page **Actionneurs** de
l'écran ; en ligne de commande, par nom de position ou par valeur :

```bash
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator \
  "{actuator: lift, position: rotate}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator \
  "{actuator: plate, position: vertical}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator \
  "{actuator: vacuum_low, position: suction}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator \
  "{actuator: vacuum_low_left, position: hold}"
ros2 action send_goal /actuators/move galileo_interfaces/action/MoveActuator \
  "{actuator: lift, value: 0.01}"
```

**Éditeur graphique**, dans le conteneur, depuis le dépôt :

```bash
ros2 run galileo_strategy_editor strategy_editor
```

Il ouvre les thèmes **sources** (`software/ros2_ws/src/galileo_strategy/themes`) et se
pilote entièrement au trackpad, sans molette ni clic droit obligatoires :

| Geste | Effet |
|---|---|
| **Ajouter un lieu** (ou `A`), puis clic sur la table | pose un lieu ; `Échap` revient en sélection |
| glisser un lieu | le déplace, sur la grille choisie (1 cm, 5 cm ou libre) |
| glisser la **poignée ronde** du lieu sélectionné | l'oriente par pas de 15° ; `Maj` pour un angle libre |
| double-clic sur un lieu, ou `Entrée` | l'ajoute au plan |
| flèches (`Maj` : ×5) | déplacent le lieu sélectionné de 1 cm |
| `Q` / `E`, ou ↺ / ↻ | tournent de 15° |
| `Suppr`, `Ctrl+D` | suppriment, dupliquent |
| `Ctrl+Z`, `Ctrl+Maj+Z` / `Ctrl+Y`, `Ctrl+S` | annulent, rétablissent, enregistrent |
| tap à deux doigts (clic droit) | menu des mêmes actions |

Un lieu trop près d'un mur pour pivoter passe en rouge ; « Montrer le côté
bleu » superpose le miroir que jouera le robot. À droite : le plan, dont on
réordonne les étapes en les glissant (double-clic sur une attente pour en
changer la durée), le lieu et la marge de retour, et une barre de temps sur
les 100 s : étapes, retour (vert, orange si c'est juste, rouge si c'est trop
tard) et instant où l'arbre abandonne le tour faute de temps. Une étape ratée
(un adversaire sur le chemin) est sautée : le tour continue avec la suivante.
**Enregistrer** fait valider une copie temporaire du thème par le moteur C++
avant de modifier les sources ; quitter ou changer de thème demande avant de
perdre des modifications. Un arbre dont la structure complète n'est pas
représentable dans l'éditeur n'est pas réécrit : seuls ses lieux se modifient, l'arbre se retouche dans Groot2.
Cela inclut les attributs supplémentaires et les anciennes variantes qui
traitaient autrement les échecs. Le bringup lit la copie installée des thèmes : l'éditeur y recopie aussi chaque enregistrement
quand l'espace de travail est construit, si bien que relancer le bringup
suffit ; sinon, reconstruire `galileo_strategy`.

**Décisions** (ADR-036). Le bouton **Décisions…** d'une étape du plan
règle, sans Groot2 :

| Réglage | Effet |
|---|---|
| « s'il reste plus de X s » | l'étape ne commence que s'il reste assez de match |
| « si ces drapeaux sont levés / baissés » | l'étape ne se joue que si la mémoire du match le permet |
| « bloquée : réessayer N fois après X s » | un adversaire sur le chemin : attendre, puis retenter (au plus 3 fois) |
| « sinon » | aller ailleurs, ou jouer la même séquence à un autre lieu, si l'étape échoue quand même |
| « si elle réussit : lever / baisser » | retenir ce qui est fait, ce que le robot tient |

Un **drapeau** est un nom en minuscules (`holding`, `stock_a_pris`) ; jamais
levé, il est baissé. Une séquence en lève ou en baisse avec **+ Drapeau** :
c'est ainsi qu'elle dit à l'arbre ce qu'elle a accompli. Lire un drapeau que
rien ne lève est refusé à l'enregistrement et au démarrage (faute de frappe).
Une étape qui ne se joue pas, ou échoue malgré tout, est sautée. La barre de
temps suppose que tout réussit au premier essai et grise les étapes que le
temps ou les drapeaux écarteraient.

L'onglet **Séquences** écrit les séquences sans Groot2 :
- **Nouvelle…** crée une séquence ; elle prend d'emblée un paramètre, `place`.
- Les boutons **+ Aller**, **+ Attendre**, **+ Avancer / reculer**, **+ Tourner**,
  **+ Se recaler**, **+ Actionneur** et **+ Drapeau** ajoutent une action après
  celle sélectionnée. Un double-clic modifie une action.
- **En même temps que la précédente** lance une action avec celle d'avant,
  par exemple lever le bras pendant le trajet ; elle s'affiche avec `∥`. Deux
  déplacements ou deux commandes du même actionneur en parallèle sont refusés.
- Les paramètres sont les lieux que l'appel donnera ; dans une action, un
  paramètre s'écrit `{place}`.

Pendant qu'on écrit une séquence, la table dessine son trajet, ses paramètres
placés au lieu sélectionné. Dans le **Plan de match**, **+ Jouer au lieu
sélectionné** appelle la séquence choisie ; un double-clic sur l'appel change
ses lieux. La barre de temps compte ses actions. Une séquence écrite à la main
dans une autre forme reste appelable, mais l'éditeur ne la réécrit pas.

Sur l'écran opérateur, l'étape **Stratégie** montre le parcours du thème choisi,
et la **Carte** (Outils) le superpose sur demande (**Tracé de la stratégie**) :
ses lieux et, numérotées, les étapes dans l'ordre où l'arbre les vise, du côté
de la couleur jouée.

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
- service `/localization/initialize` : déclaration d'une pose posée à la main ;
- au-dessus du HAL, action `/navigation/navigate_to` : une pose cible devient
  un mouvement rectiligne continu exécuté par un `GoToPose` sous une lease.
  `/navigation/recover` réarme après une perte de transport réconciliée ;
- action `/localization/calibrate_start` : séquence de départ annexe depuis le
  coin de table ;
- action `/actuators/move` : un actionneur de `robot.yaml` vers une position
  nommée, sur la permission de mouvement du HAL (ADR-033).

Les topics `/sim/*` sont strictement privés au backend simulation. La
configuration autoritaire se trouve dans `galileo_config/config/field.yaml` et
`galileo_config/config/robot.yaml`, profils de mouvement et d'accostage de la
carte moteurs compris ; les périodes et délais du contrat HAL sont dans
`galileo_hal_core/config/hal_contract.yaml`.

Le contrat v0.2 exige une reconstruction de tous les participants. Les limites
actuelles et les capacités restant à valider sur matériel sont suivies dans
[`docs/project/status.md`](docs/project/status.md).
