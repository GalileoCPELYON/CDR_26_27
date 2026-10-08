# Firmware carte moteurs — STM32G473

Firmware de la carte odométrie/moteurs (`electronics/Carte_Odometrie_v2`) : lecture des deux
codeuses passives (J20/J21) et du MPU6050, odométrie au cap gyro (ADR-015), pilotage des deux
MKS SERVO42D sur le bus CAN privé, diagnostic sur le bus robot. Périmètre actuel : **bring-up +
cœur testé**. Le PID 3 temps, l'EKF et le catalogue CAN Pi (Phase 4) viendront ensuite.

## Architecture

```
app/main.c          câblage BSP <-> app, boucle 1 kHz, watchdog
lib/bsp/            seul code qui touche le HAL ST (horloge, GPIO, UART, I2C, TIM, FDCAN, ADC, IWDG)
lib/core/           logique pure C11, sans matériel, compilée à l'identique sur PC et sur cible
tests/              GoogleTest : tests unitaires + scénarios carte complète (sim_robot)
renode/             plateforme STM32G473 simulée + tests du binaire ARM réel
tools/              génération de robot_params.h depuis robot.yaml
```

`lib/core` reçoit le matériel par des interfaces (`i2c_bus_t`, trames `can_frame_t`, compteurs
bruts) : c'est ce qui permet de tester sur PC tout ce qui n'est pas un registre. La géométrie
(diamètre et entraxe des roues codeuses, ticks/tour) est générée depuis `robot.yaml` à la
compilation : pas de seconde source de vérité.

| Fonction | Brochage | Réglage |
|---|---|---|
| Horloge | HSE 8 MHz → PLL 170 MHz | repli HSI16 signalé par le self-test |
| ENC1 / ENC2 | TIM2 (PA0/PA1, index PA2) / TIM4 (PB6/PB7, index PB9) | quadrature x4, filtre 6 |
| MPU6050 | I2C3 PC8/PC11, 0x68 (AD0 = PB4 bas) | ±500 °/s, ±4 g, DLPF 98 Hz, lu à 500 Hz |
| CAN moteurs | FDCAN2 PB12/PB13 | 500 kbit/s, MKS adresses 1 (gauche) et 2 (droite) |
| CAN robot | FDCAN3 PA8/PA15 | 500 kbit/s **provisoire** |
| Console | USART1 PA9/PA10 (J4) | 115200 8N1 |
| VBAT | PC0 (ADC1_IN6, pont 100k/10k) | mesurée via VREFINT |
| LED | PC13 (D5, active basse) | voir codes ci-dessous |

## Outils

- CMake ≥ 3.25, Ninja, Python 3 (+ PyYAML facultatif).
- Cible : `arm-none-eabi-gcc` (Arm GNU Toolchain ou STM32CubeCLT), `STM32_Programmer_CLI`
  pour flasher (fourni par STM32CubeCLT / CubeProgrammer).
- Tests PC : GCC ou Clang. **MSVC n'est pas supporté** (options GCC) ; sous Windows, utiliser
  WSL ou MinGW-w64 (ASan/UBSan uniquement sous WSL/Linux). GoogleTest est téléchargé par CMake.
- HAL/CMSIS ST : téléchargés à des versions figées (HAL v1.2.7, CMSIS device v1.2.6). Hors
  ligne : `-DSTM32CUBE_G4_DIR=<dossier contenant les trois dépôts>`.
- VS Code : extensions recommandées dans `.vscode/extensions.json` (CMake Tools, cpptools,
  Cortex-Debug, TestMate).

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

## Ce que couvrent les tests

| Niveau | Quoi | Où |
|---|---|---|
| Unitaires PC | codec MKS, client MKS (acquittements, timeouts, reprise), odométrie (cap gyro, biais à l'arrêt, divergence), codeuses (débordement 16/32 bits, index), MPU6050 (init, contrôle des plages, calibration), lease, VBAT, timings CAN/I2C, CLI, self-test, LED, trames diag, ring buffer | `tests/test_*.cpp` |
| Scénarios PC | carte complète en boucle fermée (`sim_robot`) : démarrage, self-test, conduite, perte d'un MKS, panne IMU → repli codeuses, expiration du lease, calibration refusée en mouvement… | `tests/test_app_scenarios.cpp` |
| Sanitizers | ASan + UBSan sur toute la suite | preset `host-asan` |
| Binaire ARM | l'ELF réel sous Renode : bannière, 12 items de self-test, VBAT 24 V, 60 trames diag/s, enable/vitesse MKS via la console, arrêt à l'expiration du lease, odométrie d'un tour de roue codeuse, lecture gyro I2C, absence de HardFault | `renode/run_renode_tests.py` (30 vérifications) |

État au moment de l'écriture : 108 tests PC verts, ASan/UBSan propres, couverture de `lib/core`
≈ 93 %, 30/30 vérifications Renode, FLASH 79 Ko en Debug (55 Ko en MinSizeRel), RAM 15 Ko.

## Premier allumage (banc)

1. Sans +BATT, alimenter par USB, ouvrir la console J4 (115200). Le self-test s'affiche ;
   attendu : tout PASS sauf `VBAT`/`MKS_*` en SKIP et `ENC_*` en WARN (index pas encore vu).
2. Avec +BATT et les deux SERVO42D (adresses 1 et 2, 500 kbit/s) : `selftest` doit passer
   `MKS_LEFT`/`MKS_RIGHT` en PASS.
3. Roues levées : `lease 2000`, `en all 1`, `spd all 60`. Vérifier le sens de chaque roue.
4. Pousser le robot à la main : `status` montre les compteurs `enc1`/`enc2` et la pose.

Commandes console :

| Commande | Effet |
|---|---|
| `help` | liste des commandes |
| `status` | pose, vitesses, compteurs codeuses, gyro, VBAT, état MKS |
| `selftest` | relance et affiche le self-test |
| `en <l\|r\|all> <0\|1>` | active/désactive un moteur |
| `spd <l\|r\|all> <rpm> [acc]` | consigne de vitesse (−3000..3000 rpm), tenue par le lease |
| `stop` | arrêt d'urgence des deux moteurs |
| `lease <ms>` | durée du lease (100..10000 ms) ; à expiration, arrêt et message |
| `zero` | remet la pose à zéro |
| `cal` | recalibre le biais gyro (refusé si le robot bouge) |

Codes LED : allumée fixe = self-test en cours ; flash 1 s = OK au repos ; 4 Hz = lease actif ;
N clignotements puis pause = premier item du self-test en échec, dans l'ordre du rapport
console (1 = CLOCK_HSE, 2 = VDDA, 3 = VBAT, 4 = IMU_ID, 5 = IMU_DATA, 6 = IMU_GYRO_BIAS,
7 = ENC_LEFT, 8 = ENC_RIGHT, 9 = CAN_MOT_LOOP, 10 = CAN_SYS_LOOP, 11 = MKS_LEFT, 12 = MKS_RIGHT).

Trames de diagnostic sur le bus robot (bring-up uniquement, **pas** le protocole Pi) :
`0x7F0` heartbeat 10 Hz (mode, masque d'échecs, VBAT en 10 mV, état MKS/lease/divergence,
température IMU, compteur) et `0x7F1` pose 50 Hz (x, y en mm, θ en mrad, gyro z en 0,01 °/s,
int16 little-endian). Détail dans `lib/core/include/core/diag.h`.

## Limites connues — à vérifier sur la carte réelle

- **Sens de rotation MKS** : le bit 7 de la commande F6 et l'inversion du moteur droit
  (`mks_inverted = {false, true}`) sont des hypothèses ; à confirmer roues levées (étape 3).
- **Codeuses** : affectation gauche/droite (ENC1 = gauche) et signes à confirmer en poussant
  le robot ; corriger `app_default_config` si besoin.
- **Bus robot** : 500 kbit/s provisoire, aucun nœud pour l'acquitter tant que la Pi n'est pas
  branchée (sans nœud, les trames diag restent en erreur d'acquittement : normal). Le self-test
  ne teste que la boucle interne du contrôleur, pas le transceiver.
- **Renode** est une approximation : les modèles RCC, ADC, TIM, FDCAN et MPU6050 sont écrits pour
  ce projet et ne reproduisent ni les temps de bus, ni les erreurs électriques. Le modèle I2C de
  Renode (STM32F7_I2C) affiche `Changing NBYTES when START is set` à chaque lecture de registre :
  il ne remet pas START à zéro après l'adresse comme le fait le silicium ; le transfert aboutit
  quand même et la séquence HAL est correcte sur la vraie puce.
- Le Renode portable tourne sous Linux (WSL convient). Avant chaque lancement, supprimer les
  extractions temporaires (`rm -rf ~/tmp/renode-*`) si Renode signale « Could not unpack
  resource ».
