# Firmware carte moteurs — STM32G473

Firmware de la carte odométrie/moteurs (`electronics/Carte_Odometrie_v2`) : lecture des deux
codeuses passives (J20/J21) et du MPU6050, estimation de pose par EKF au cap gyro (ADR-015,
ADR-046), mouvement en trois temps avec boucle de vitesse, pilotage des deux MKS SERVO42D sur le
bus CAN privé, protocole Pi du catalogue CAN sur le bus robot (ADR-048, ADR-050) et recalage
contre un bord par la face arrière, où la carte lit ses deux fins de course, juge le contact
et corrige sa pose (`dock.c`, ADR-053, ADR-065).

## Architecture

```
app/main.c          câblage BSP <-> app, boucle 1 kHz, watchdog
lib/bsp/            seul code qui touche le HAL ST (horloge, GPIO, UART, I2C, TIM, FDCAN, ADC, IWDG)
lib/core/           logique pure C11, sans matériel, compilée à l'identique sur PC et sur cible
                    (app_link.c : le protocole Pi du catalogue CAN)
host/               la carte sur PC (model/ : sim_board, la carte sans son robot, MKS et
                    MPU6050 simulés ; sim_robot, le robot cinématique des tests), et
                    motors_host, lib/core sur SocketCAN (ADR-051)
tests/              GoogleTest : tests unitaires + scénarios carte complète (host/model)
renode/             plateforme STM32G473 simulée + tests du binaire ARM réel
tools/              génération de robot_params.h depuis robot.yaml
cmake/motors_core.cmake  codec, robot_params.h, lib/core et host/model, inclus aussi par
                    galileo_sim_motors, qui fait tourner la carte dans Gazebo (ADR-054)
../common/          partagé avec la carte actionneurs (ADR-069) : trame CAN, file d'émission,
                    bit timing, anneau, génération du codec, bus SocketCAN du PC, appels système
```

`robot_params.h` et le codec `can_catalog.{h,c}` sont générés dans `build/*/generated/` à chaque
compilation, jamais commités.

Chaîne de commande, toutes les 20 ms : `motion.c` (rotation, translation, `goto` en trois temps,
profil de `robot.yaml`, `robot.motion`) → `drive.c` (feedforward cinématique + PI sur
v mesurée par les codeuses et ω mesurée par le gyro, comparées à la consigne de la période
qu'elles mesurent : une rampe n'est pas une erreur de gain, et le PI ne porte pas le robot
au-delà des plafonds en fin d'accélération) → vitesses des SERVO42D. Estimation, à
1 kHz : `odometry.c`, EKF à 8 états `[x, y, θ, biais gyro, échelle gyro, échelle codeuses,
écart gauche/droite, entraxe codeuses]`. Le gyro donne le cap ; les codeuses ne corrigent que
les erreurs du gyro (à l'arrêt, puis par fenêtres de 200 ms avec rejet χ² du patinage). La pose
table est la déclaration (`pose`) composée avec l'odométrie continue (ADR-012).

`lib/core` reçoit le matériel par des interfaces (`i2c_bus_t`, trames `can_frame_t`, compteurs
bruts) : c'est ce qui permet de tester sur PC tout ce qui n'est pas un registre. La géométrie
(diamètre et entraxe des roues codeuses, ticks/tour) est générée depuis `robot.yaml` à la
compilation, et le codec du protocole Pi depuis `galileo_can_catalog/config/catalog.yaml` : pas
de seconde source de vérité.

| Fonction | Brochage | Réglage |
|---|---|---|
| Horloge | HSE 8 MHz → PLL 170 MHz | repli HSI16 signalé par le self-test |
| ENC1 / ENC2 | TIM2 (PA0/PA1, index PA2) / TIM4 (PB6/PB7, index PB9) | quadrature x4, filtre 6 |
| MPU6050 | I2C3 PC8/PC11, 0x68 (AD0 = PB4 bas) | ±500 °/s, ±4 g, DLPF 98 Hz, lu à 500 Hz |
| CAN moteurs | FDCAN2 PB12/PB13 | 500 kbit/s, MKS adresses 1 (gauche) et 2 (droite) |
| CAN robot | FDCAN3 PA8/PA15 | débit du catalogue (500 kbit/s, provisoire) |
| Console | USART1 PA9/PA10 (J4) | 115200 8N1 |
| VBAT | PC0 (ADC1_IN6, pont 100k/10k) | mesurée via VREFINT |
| RNG | sur HSI48 | `boot_id` du lien Pi, tiré à chaque démarrage |
| LED | PC13 (D5, active basse) | voir codes ci-dessous |

## Outils

- CMake ≥ 3.25, Ninja, Python 3 (+ PyYAML facultatif).
- PyYAML est **obligatoire** : le codec CAN est généré par le paquet `galileo_can_catalog` du
  dépôt (`python3-yaml`, fourni par le devcontainer).
- Cible : `arm-none-eabi-gcc` (Arm GNU Toolchain ou STM32CubeCLT), `STM32_Programmer_CLI`
  pour flasher (fourni par STM32CubeCLT / CubeProgrammer).
- Tests PC : GCC ou Clang. **MSVC n'est pas supporté** (options GCC) ; sous Windows, utiliser
  WSL ou MinGW-w64 (ASan/UBSan uniquement sous WSL/Linux). GoogleTest est téléchargé par CMake.
- HAL/CMSIS ST : téléchargés à des versions figées (HAL v1.2.7, CMSIS device v1.2.6). Hors
  ligne : `-DSTM32CUBE_G4_DIR=<dossier contenant les trois dépôts>`.
- VS Code : extensions recommandées dans `.vscode/extensions.json` (CMake Tools, cpptools,
  Cortex-Debug, TestMate).

## Devcontainer (recommandé)

`.devcontainer/firmware/` (à la racine du dépôt) contient tout l'outillage : GCC, CMake, Ninja,
`arm-none-eabi-gcc` 13.2, gcovr, gdb-multiarch et Renode 1.15.3 (version et somme de contrôle
figées). Ouvrir **la racine du dépôt** dans VS Code, puis « Dev Containers: Reopen in Container »
et choisir « Galileo firmware (STM32G473) » (l'autre configuration est celle de ROS). Le dépôt
entier est monté, car la compilation lit `robot.yaml`. Toutes les tâches de `.vscode/tasks.json`
y fonctionnent, sauf le flash : Docker Desktop ne transmet pas l'USB au conteneur. On flashe
donc depuis Windows avec STM32CubeProgrammer (le `.hex` est dans `build/fw/app/`, visible des
deux côtés).

## Compiler, tester, flasher

Tout passe par les presets (`CMakePresets.json`), utilisables en ligne de commande ou depuis
CMake Tools ; les mêmes commandes existent en tâches VS Code (`Ctrl+Shift+B` = build firmware).

```sh
cmake --preset fw-debug && cmake --build --preset fw-debug        # build/fw/app/motors_g473.elf/.hex/.bin
cmake --preset host && cmake --build --preset host && ctest --preset host
cmake --preset host-asan && cmake --build --preset host-asan && ctest --preset host-asan
cmake --preset host-coverage && cmake --build --preset host-coverage && ctest --preset host-coverage
gcovr -r . --filter lib/core/src build/cov --print-summary
python3 renode/run_renode_tests.py --renode <chemin>/renode       # binaire ARM réel simulé
```

Flasher :

- **SWD** (ST-LINK sur le connecteur SWD) : tâche « flash: ST-LINK (SWD) », ou
  `STM32_Programmer_CLI -c port=SWD mode=UR -w build/fw/app/motors_g473.elf -v -rst`.
- **USB DFU** sans sonde : maintenir BOOT, appuyer sur RST, relâcher BOOT, puis
  `STM32_Programmer_CLI -c port=usb1 -w build/fw/app/motors_g473.hex -v -go`.
- Débogage : configuration « Debug G473 (ST-LINK) » de `launch.json` (Cortex-Debug, serveur
  ST-LINK GDB de CubeCLT). Renseigner `motors.svd` dans `.vscode/settings.json` pour voir les
  registres (SVD `STM32G473.svd` livré avec CubeCLT).

## Voir le robot rouler : firmware réel + robot simulé

`renode/motor_board_robot.resc` ajoute à la carte simulée un robot sur la table
(`renode/models/RobotPlant.cs`) : les vitesses des SERVO42D font avancer une base différentielle
(géométrie lue dans `robot.yaml`), ses roues folles font tourner TIM2/TIM4, sa vitesse de lacet
arrive au MPU6050, et les bords de la table l'arrêtent. C'est le **binaire ARM réel** qui pilote,
en boucle fermée.

```sh
python3 renode/viewer.py --renode renode        # puis http://localhost:8080
python3 renode/viewer.py --check --renode renode   # même boucle, sans page : goto + bord
```

(tâches « renode: robot viewer » et « renode: closed-loop check »). La page montre la table, le
robot réel et la pose estimée par le firmware (trames `estimate_pose` et `correction`, décodées
par le paquet du Pi), leur écart, les rpm des MKS et la console J4 ; un clic sur la table prépare
un `goto`. On peut bloquer le robot, faire patiner la
roue folle gauche, ajouter un biais ou une erreur d'échelle au gyro. Tant que la page est ouverte,
elle envoie `alive` chaque seconde pour renouveler le lease ; fermée, le robot s'arrête.

Vitesse : la vue est calée sur l'horloge murale (× 1,00 mesuré). Renode a de la marge, environ
3 × le temps réel sur la machine de développement, parce que le firmware dort en `WFI` entre deux
millisecondes, que la machine ne se synchronise que toutes les 1 ms et que l'EKF ne calcule que
les termes non nuls. Sur une machine trop lente, la vue descend sous × 1 (affiché sous « Vitesse
sim. ») ; le temps simulé reste exact.

Limites du modèle : moteurs sans inertie (la vitesse MKS est appliquée telle quelle), pas de
glissement des roues motrices, pas d'impulsion d'index, robot rectangulaire sans obstacle autre que
les bords.

## Face au Pi : la carte sur PC, le bus robot sur `vcan`

`motors_host` (Linux) fait tourner `lib/core` à 1 kHz en temps réel sur le robot simulé des
tests de scénario, avec le bus robot sur une interface SocketCAN et la console J4 sur
stdin/stdout. `galileo_hal_can` le pilote exactement comme la carte (ADR-051).

```sh
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
cmake --preset host && cmake --build --preset host --target motors_host
build/host/host/motors_host --channel vcan0               # --boot-id 0x1234, --rate 2.0
```

La console accepte les commandes habituelles (`status`, `stop`… ; lien ouvert, le Pi pilote) et
`host truth`, qui donne la pose vraie du robot simulé dans son repère d'odométrie. Dans un
conteneur, créer `vcan0` demande `--cap-add NET_ADMIN`. Le test d'intégration côté Pi,
`galileo_hal_can/test/test_firmware_vcan.py`, lance cet exécutable (`GALILEO_MOTORS_HOST` pour
un autre chemin, `GALILEO_VCAN` pour une autre interface) et se saute sans eux.

Avec `--table x,y,theta --field longueur,largeur --footprint avant,arrière,demi-largeur`, le
robot démarre sur une table dont les bords l'arrêtent : un recalage devient possible.
`--caster-scale` donne aux roues folles un diamètre réel différent de `robot.yaml`, une dérive que
le firmware ignore.

Limites : robot cinématique sans inertie, que les bords arrêtent sans l'aligner, sans autre
obstacle ; `vcan` n'a ni débit ni arbitrage ; le BSP réel n'est pas exercé (Renode l'est).

## Dans Gazebo : la carte sous `galileo_hal_can`

Le paquet ROS `galileo_sim_motors` compile `lib/core` et `host/model` dans colcon (par
`cmake/motors_core.cmake`) en un système Gazebo, `galileo_sim_motors::MotorBoard`, que le
URDF pose sur le robot (ADR-054) : c'est la seule carte moteurs de la simulation (ADR-057). Après chaque pas physique, il fait
un `app_tick` par milliseconde simulée : les vitesses des MKS commandent les joints des roues
motrices, les roues folles et le gyro lisent le mouvement vrai du châssis, et leurs erreurs
(`galileo_sim_motors/config/sensors.yaml`) font dériver l'EKF. Le bus robot est un bus de
datagrammes Unix que `galileo_hal_can` ouvre avec `can.channel: sim:<bus>` ; la console J4
sort sur la sortie du serveur Gazebo, préfixée `[motors]`.

```sh
ros2 launch galileo_sim_bringup robot.launch.py     # depuis software/ros2_ws
```

Actionneurs, ventouses, ascenseur et tirette restent ceux de `galileo_hal_sim`, faute de
carte G0B1. Limites : un pas physique de 20 ms, si bien que l'actionnement suit la mesure
d'un pas ; roues folles calculées depuis le châssis, sans contact propre ni patinage ; pas
d'impulsion d'erreur sur le bus ; le BSP réel n'est pas exercé.

## Ce que couvrent les tests

| Niveau | Quoi | Où |
|---|---|---|
| Unitaires PC | codec MKS, client MKS (acquittements, timeouts, reprise), EKF (biais à l'arrêt et en roulant, échelle gyro apprise en tournant, patinage rejeté, défauts codeuses non absorbés par le gyro, repli sans IMU, covariance symétrique définie positive, cohérence Monte-Carlo), machine 3 temps (rampes, freinage, blocage, plus court chemin ; arrêt sur la cible, pas au bord de la tolérance, ADR-052), accostage (budget, jugement du contact, correction), boucle de vitesse (rayon de roue faux, saturation, anti-windup), codeuses (débordement 16/32 bits, index), MPU6050 (init, contrôle des plages, calibration), lease, VBAT, timings CAN/I2C, CLI, self-test, LED, ring buffer, file d'émission CAN, enveloppe (contient les erreurs systématiques à leurs bornes, aller-retour qui se compense), VL53L4CD (séquences de ST contre un modèle de registres, adresses, capteur muet ou absent), jugement de l'approche ToF | `tests/test_*.cpp` |
| Scénarios PC | carte complète en boucle fermée (`sim_robot`) : démarrage, self-test, conduite, perte d'un MKS, panne IMU → repli codeuses, expiration du lease, calibration refusée en mouvement… | `tests/test_app_scenarios.cpp` |
| Mouvements PC | `goto`/`rot`/`tr` jusqu'à la pose vraie, roues motrices usées de 5 %, mur → BLOCKED en < 0,7 s, lease perdu → arrêt sans rampe, moteur perdu en route, `stop`, gyro faux de 3 % sur quatre tours de table | `tests/test_motion_scenarios.cpp` |
| Protocole Pi | carte complète face à un faux Pi qui parle le codec généré : périodes, estimation en quatre trames d'un même `stamp_ms`, lien et empreinte, `txn`/`req` répétés répondus sans double effet, droit de rouler absent, d'un autre `txn`, expiré (arrêt à 100 ms, sans rampe), retiré, `busy`, mur, moteurs perdus, correction avant l'estimation de sa révision, enveloppe contre la vérité sur un tour de table, console muette lien ouvert, valeur hors champ non envoyée, accostage arrière contre un bord de la table (deux leviers : contact confirmé, enveloppe resserrée ; un levier d'abord : pivot jusqu'à l'autre ; leviers muets : contact déduit, enveloppe élargie, défaut signalé ; fils coupés : jamais confirmé ; un seul levier vivant : `unconfirmed` ; `unconfirmed` hors zone, `no_contact`, refus hors budget, dégagement après contact, ordre correction → verdict → statut) ; approche d'une pile sur les ToF (arrêt sans pousser, un axe recalé sur un repère, pile déplacée et rangée seule sans correction, capteurs absents : blocage, rien devant : distance parcourue) | `tests/test_pi_link.cpp` |
| Sanitizers | ASan + UBSan sur toute la suite | preset `host-asan` |
| Avec le Pi | `HalNode` + `galileo_hal_can` face à `motors_host` sur `vcan` : lien, pose de départ, `GoToPose` en trois phases (pose estimée et vraie), droit de rouler expiré, arrêt d'urgence, redémarrage (`boot_id`), contrat HAL partagé complet, recalage compris | `galileo_hal_can/test/test_firmware_vcan.py` (6 tests) |
| Dans Gazebo | la carte sous `galileo_hal_can` dans le bringup simulation : toute la suite d'acceptance (contrat HAL partagé et sûreté de la simulation, routine de waypoints avec et sans recalage, séquence de départ, faux contact annulé, match, stratégie, prise et dépose d'une pile, perception, deux couleurs) ; à la moitié du temps réel, mouvements réussis et arrêt seul quand le HAL meurt | `galileo_sim_bringup` (toute la suite, `test_firmware_slow` compris, ADR-054, ADR-057) |
| Binaire ARM | l'ELF réel sous Renode : bannière, 12 items de self-test, VBAT 24 V, `boot_id` tiré par le RNG, 226 trames du catalogue/s, enable/vitesse MKS via la console, arrêt à l'expiration du lease, odométrie d'un tour de roue codeuse, lecture gyro I2C, translation qui lance les roues puis s'arrête en BLOCKED faute de progression ; puis lien Pi ouvert, déclaration, console muette, translation sous droit de rouler et arrêt à son expiration ; absence de HardFault | `renode/run_renode_tests.py` (44 vérifications) |

En CI (job `Firmware` de `.github/workflows/ros.yml`, dans l'image `.devcontainer/firmware/`) :
`host-asan` (unitaires, scénarios, protocole), compilation croisée `fw-debug`, puis
`run_renode_tests.py` sur l'ELF obtenu. Le test `vcan` reste hors CI.

État au moment de l'écriture : 200 tests PC verts, ASan/UBSan propres ; mesuré avant le recalage
(ADR-053) : couverture de `lib/core` 97,3 % des lignes (86,7 % des branches), 44/44 vérifications Renode et la boucle fermée du
viewer, FLASH 85 Ko en Debug (`-Og`, 79 Ko en MinSizeRel), RAM 16,5 Ko. Charge CPU mesurée sous
Renode en régime établi : environ 4 millions d'instructions par seconde, soit quelques pour cent du
M4F à 170 MHz ; l'EKF tourne à 500 Hz, au rythme de l'IMU.

## Premier allumage (banc)

1. Sans +BATT, alimenter par USB, ouvrir la console J4 (115200). Le self-test s'affiche ;
   attendu : tout PASS sauf `VBAT`/`MKS_*` en SKIP et `ENC_*` en WARN (index pas encore vu).
2. Avec +BATT et les deux SERVO42D (adresses 1 et 2, 500 kbit/s) : `selftest` doit passer
   `MKS_LEFT`/`MKS_RIGHT` en PASS.
3. Roues levées : `lease 2000`, `en all 1`, `spd all 60`. Vérifier le sens de chaque roue.
4. Pousser le robot à la main : `status` montre les compteurs `enc1`/`enc2` et la pose.
5. Au sol, `lease 10000`, `pose 0 0 0`, puis `tr 0.3`, `rot 90`, `goto 0.5 0.5 0` en mesurant
   la pose réelle. Faire dix tours sur place dans les deux sens : `status` montre l'échelle
   gyro apprise.

Commandes console :

| Commande | Effet |
|---|---|
| `help` | liste des commandes |
| `status` | pose table et odométrie, incertitude (σ), erreurs gyro estimées, compteurs codeuses, VBAT, état MKS |
| `selftest` | relance et affiche le self-test |
| `en <l\|r\|all> <0\|1>` | active/désactive un moteur |
| `spd <l\|r\|all> <rpm> [acc]` | consigne de vitesse (−3000..3000 rpm), tenue par le lease |
| `stop` | arrêt d'urgence des deux moteurs |
| `lease <ms>` | durée du lease de `spd` et des mouvements (100..10000 ms) ; à expiration, arrêt et message |
| `goto <x> <y> <deg>` | mouvement en trois temps vers une pose table ; finit par `motion done` ou `motion blocked` |
| `rot <deg>` | rotation relative |
| `tr <m>` | translation droite, négative = marche arrière |
| `pose <x> <y> <deg>` | déclare la pose table actuelle (refusé pendant un mouvement) |
| `zero` | déclare la pose (0, 0, 0) |
| `alive` | renouvelle le lease en cours, sans réponse ; ne démarre jamais rien (homme mort d'un outil) ; ignoré lien Pi ouvert |
| `cal` | recalibre le biais gyro (refusé si le robot bouge) |

Codes LED : allumée fixe = self-test en cours ; flash 1 s = OK au repos ; 4 Hz = lease actif ;
N clignotements puis pause = premier item du self-test en échec, dans l'ordre du rapport
console (1 = CLOCK_HSE, 2 = VDDA, 3 = VBAT, 4 = IMU_ID, 5 = IMU_DATA (1 g sur l'axe de lacet : module à plat, composants vers le haut), 6 = IMU_GYRO_BIAS,
7 = ENC_LEFT, 8 = ENC_RIGHT, 9 = CAN_MOT_LOOP, 10 = CAN_SYS_LOOP, 11 = MKS_LEFT, 12 = MKS_RIGHT).

## Bus robot : le protocole Pi

Le bus robot ne porte que les trames du [catalogue CAN](../../../docs/reference/can-catalog.md)
(ADR-048, ADR-050), dont le sens est décrit dans `catalog.yaml`. Dès le démarrage, la carte
émet son estimation (quatre trames à 50 Hz), sa correction (2 Hz), le statut du dernier
mouvement et son heartbeat (10 Hz), sa santé (2 Hz), son identité et son profil (1 Hz). Pour
suivre une carte avec un adaptateur USB-CAN :

```sh
candump can0 | ros2 run galileo_can_catalog can_catalog decode
```

Ce que le firmware ajoute au catalogue :

- Un mouvement accepté ne démarre qu'au **premier `drive_grant`** de son `txn`. Sans droit de
  rouler dans les 500 ms, il finit `stopped` / `expired`. Le droit de rouler renouvelle le même
  lease que la console, et son expiration arrête sans rampe.
- **Lien ouvert, le Pi seul pilote.** La console refuse `en`, `spd`, `goto`, `rot`, `tr`,
  `pose` et `zero` (« the Pi link is open »), et ignore `alive`. `stop`, `status`,
  `selftest` et `cal` restent disponibles ; `stop` arrête aussi le mouvement du Pi
  (`stopped` / `revoked`). `status` affiche l'état du lien et ses compteurs.
- **Enveloppe en repère table** (`lib/core/src/envelope.c`) : échelle des codeuses et biais
  du gyro (ADR-028), plus l'échelle du gyro par radian tourné. Elle vaut
  « n'importe où » jusqu'à la première déclaration du Pi, et à nouveau après une déclaration
  faite à la console.
- Seules les bornes d'erreur saturent au maximum de leur champ. Toute autre valeur hors de son
  champ n'est **pas envoyée** et le refus est compté (`status`) ; elle n'est jamais écrêtée.

## Limites connues — à vérifier sur la carte réelle

- **Réglages provisoires** : les profils de mouvement et d'accostage de `robot.yaml` (v_max
  0,7 m/s, 0,8 m/s², tolérances 15 mm / 0,02 rad, fenêtre de blocage 0,6 s) ; les gains du PI et
  le modèle de bruit de l'EKF sont des estimations. Tout est à mesurer sur le robot.
- **Échelle du gyro** : les codeuses n'observent que la différence entre l'erreur d'échelle du
  gyro et l'erreur d'entraxe des codeuses. Le gyro est donc appris à la précision de l'entraxe
  (0,5 % supposé), soit environ 2° de cap après 1 440° de rotations. Étalonner l'entraxe
  (dix tours contre un repère) améliore directement le cap.
- **Covariance** : légèrement optimiste en Monte-Carlo (NEES ≈ 1,3 sur le cap, ≈ 2,7 pour
  x, y au lieu de 1 et 2) : les erreurs systématiques sont approchées.
- **Résolution des SERVO42D** : 1 rpm, soit 3,7 mm/s par roue ; aux vitesses minimales (3 cm/s),
  la consigne est quantifiée à environ 12 %.

- **Sens de rotation MKS** : le bit 7 de la commande F6 et l'inversion du moteur droit
  (`mks_inverted = {false, true}`) sont des hypothèses ; à confirmer roues levées (étape 3).
- **Codeuses** : affectation gauche/droite (ENC1 = gauche) et signes à confirmer en poussant
  le robot ; corriger `app_default_config` si besoin.
- **Bus robot** : 500 kbit/s provisoire, aucun nœud pour l'acquitter tant que la Pi n'est pas
  branchée (sans nœud, les trames restent en erreur d'acquittement et la file d'émission
  déborde : normal, compté par `status`). Le self-test
  ne teste que la boucle interne du contrôleur, pas le transceiver.
- **Enveloppe** : constantes provisoires (`envelope_default_config` : codeuses à 1 %, biais
  gyro 0,03 °/s, échelle gyro 0,5 %, patinage 0,2 %), à mesurer comme le reste. La borne
  d'échelle du gyro suppose l'échelle apprise par l'EKF : avant les premiers tours, la
  tolérance du MPU6050 (3 %) n'est pas couverte.
- **Pi jamais branché** : le protocole est testé face à un faux Pi (PC) et à des trames
  injectées (Renode), pas encore face à `galileo_hal_can`.
- **Renode** est une approximation : les modèles RCC, ADC, TIM, FDCAN et MPU6050 sont écrits pour
  ce projet et ne reproduisent ni les temps de bus, ni les erreurs électriques. Le modèle I2C de
  Renode (STM32F7_I2C) affiche `Changing NBYTES when START is set` à chaque lecture de registre :
  il ne remet pas START à zéro après l'adresse comme le fait le silicium ; le transfert aboutit
  quand même et la séquence HAL est correcte sur la vraie puce.
- Le Renode portable tourne sous Linux (WSL convient). Avant chaque lancement, supprimer les
  extractions temporaires (`rm -rf ~/tmp/renode-*`) si Renode signale « Could not unpack
  resource ».
