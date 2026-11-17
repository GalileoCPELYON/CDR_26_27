# Firmware carte actionneurs — STM32G0B1

Firmware de la carte actionneurs (`electronics/Carte_Actionneurs`) : l'ascenseur
de la pince (pas-à-pas sur un module TMC2209 enfiché, fin de course bas), la
plaque tournée par l'AX-12A et les six circuits de ventouse (pompe + vanne de
mise à l'air), face au Pi par le catalogue CAN (ADR-048, ADR-069). Le Pi la
pilote par le nœud `can_actuators` de `galileo_hal_can`, sous `MoveActuator`.

## Architecture

Même organisation que `motors_g473` :

```
app/main.c          câblage BSP <-> app, boucle 1 kHz, watchdog
lib/bsp/            seul code qui touche la HAL ST (horloge, GPIO, USART, TIM15, FDCAN, ADC, IWDG)
lib/core/           logique pure C11, compilée à l'identique sur PC et sur cible
                    (app_link.c : le protocole Pi du catalogue CAN)
host/               la carte sur PC : model/ (ascenseur et son fin de course,
                    TMC2209 et AX-12A simulés), aussi compilé dans Gazebo par
                    galileo_sim_actuators (ADR-070), et actuators_host, lib/core sur SocketCAN
tests/              GoogleTest : modules et scénarios carte complète face à un faux Pi
tools/              génération de robot_params.h depuis robot.yaml
../common/          ce que les firmwares partagent : trame CAN, file d'émission, bit
                    timing, anneau, codec généré, bus SocketCAN et bus simulé du PC
```

`robot_params.h` (course et vitesse de l'ascenseur et de la plaque, depuis
`robot.actuators`) et le codec `can_catalog.{h,c}` sont générés dans
`build/*/generated/` à chaque compilation, jamais commités. Ce que seule la
carte connaît est dans `lib/core/include/core/board_config.h`, les valeurs non
mesurées marquées `HYPOTHESIS`.

| Fonction | Brochage | Réglage |
|---|---|---|
| Horloge | HSE 8 MHz → PLL 64 MHz | repli HSI16 signalé par l'autotest |
| CAN robot | FDCAN1 PA11/PA12 | débit du catalogue (500 kbit/s) |
| TMC2209 | USART2 PA2 (via 1 k) / PA3, PDN_UART (JP2 : position 4 ou 5) | 115200, adresse 0, 16 micropas par UART, StealthChop |
| Pas-à-pas | STEP PB14 (TIM15_CH1), DIR PB13, EN PB12 (actif bas) | générateur à 1 MHz, jamais au-delà de sa limite |
| Fin de course | PB4, NF à la masse | haut = ascenseur en bas, ou fil coupé |
| AX-12A | USART1 PB6 demi-duplex, drain ouvert, tirage 1 k au 5 V | 1 Mbit/s, ID 1, protocole 1.0 |
| Pompes | PA6, PA7, PB0, PB1, PB10, PB11 | V1 à V6 : rangées de bas en haut, gauche puis droite |
| Vannes | PC6 à PC11 | ouvertes 500 ms à un `release` |
| Console | USART3 PC4/PC5 (J2 broches 6, 7) | 115200 8N1 |
| VBAT, 12 V | PA0 (÷ 11), PA1 (÷ 5,7) | mesurés via VREFINT |
| LED | PB8 STATUS, PB9 CAN | STATUS : 1 Hz, 4 Hz sur un défaut ; CAN : lien ouvert |

## Comportement

- **Lien.** `actuators_link_open` arrête ascenseur et plaque où ils sont et
  met les six circuits à l'air. Le Pi répète `vacuum_set` toutes les 100 ms :
  sans elle 500 ms, la carte ferme le lien, arrête les pompes (`suction` →
  `hold` : rien n'est lâché) et arrête ascenseur et plaque. Lien ouvert, la
  console ne pilote plus.
- **Ascenseur.** Inconnu au démarrage. La première consigne le descend au fin
  de course (zéro), en s'en dégageant d'abord s'il est déjà appuyé, puis va à
  la consigne : profil trapézoïdal, 0,05 m/s, 0,5 m/s². Fin de course qui ne
  se relâche pas (fil coupé) ou ne s'appuie jamais : défaut, une nouvelle
  consigne réessaie. Appuyé au-dessus de 3 mm : pas perdus, il se
  re-référence à la consigne suivante ; un nouveau compteur `home` de
  `lift_target` (ADR-071), ou `home` sur la console, le re-référence aussi
  (en bas, il remonte de 3 mm puis redescend sur le fin de course). Rien ne bouge tant que le TMC2209 n'a
  pas pris sa configuration, relue à chaque réinitialisation du driver.
- **Plaque.** Molle jusqu'à sa première consigne, bornée à 0–90°.
- **Circuits.** Les pompes démarrent une à une, 40 ms d'écart, jamais
  ensemble sur le régulateur 12 V.

## Compiler, tester, flasher

```sh
cmake --preset fw-debug && cmake --build --preset fw-debug        # build/fw/app/actuators_g0b1.elf/.hex/.bin
                                                                  # ~68 Ko de flash sur 128, 13 Ko de RAM sur 144
cmake --preset host && cmake --build --preset host && ctest --preset host
cmake --preset host-asan && cmake --build --preset host-asan && ctest --preset host-asan
```

Outils, devcontainer et HAL ST : comme `motors_g473` (CMake ≥ 3.25, Ninja,
Python 3 + PyYAML, `arm-none-eabi-gcc`) ; la HAL G0 (v1.4.6) et le CMSIS
(G0 v1.4.4, cœur comme `motors_g473`) sont téléchargés à des versions figées
par leur somme de contrôle, ou pris d'un dossier local : `-DSTM32CUBE_G0_DIR=<dossier contenant cmsis_core,
cmsis_device_g0 et stm32g0xx_hal_driver>`.

Flasher par SWD (ST-LINK sur J2 : 3V3, SWCLK, GND, SWDIO, NRST) :
`STM32_Programmer_CLI -c port=SWD mode=UR -w build/fw/app/actuators_g0b1.elf -v -rst`.

Console (J2, broches 6 et 7) : `help`, `status`, `selftest`, `home`,
`lift <mm>`, `plate <deg>`, `vac <1-6|all> <release|hold|suction>`, `stop`.

## Face au Pi : la carte sur PC, le bus sur `vcan`

```sh
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
cmake --preset host && cmake --build --preset host --target actuators_host
build/host/host/actuators_host --channel vcan0      # --boot-id 0x1234, --rate 2.0, --lift-mm 12
```

`galileo_hal_can/test/test_actuators_vcan.py` le pilote comme la carte (sauté
sans `vcan`). `host truth` sur sa console donne la position vraie de
l'ascenseur et de la plaque.

## Dans Gazebo : la carte sous `can_actuators`

Le paquet ROS `galileo_sim_actuators` compile `lib/core` et `host/model` dans colcon (par
`cmake/actuators_core.cmake`) en un système Gazebo, `galileo_sim_actuators::ActuatorBoard`,
que l'URDF pose sur le robot (ADR-070) : c'est la pince de la simulation. Après chaque pas
physique, il fait un `app_tick` par milliseconde simulée, et publie le chariot, le palonnier de
l'AX-12A et l'état de chaque circuit, que suivent les liaisons de l'ascenseur et de la plaque et
les ventouses (`galileo_simulation::Suction`). Son bus robot est un bus de datagrammes Unix à
lui (`common/host/datagram_bus.h`), que `can_actuators` ouvre avec `can.channel: sim:<bus>` ; la
console sort sur la sortie du serveur Gazebo, préfixée `[actuators]`.

## Mise en service sur la carte

1. Régler le courant du TMC2209 au potentiomètre du module et poser JP2 selon
   la position de son PDN_UART (README de la carte).
2. `selftest` : horloge, VDDA, batterie, 12 V, bus, driver, servo.
3. `home`, puis `lift 10` : vérifier le sens (sinon `LIFT_DIR_UP`) et la
   distance (sinon la poulie, `LIFT_METRES_PER_TURN`).
4. `plate 0` puis `plate 90` : régler `AX12_ZERO_TICKS` et `AX12_DIRECTION`.
5. `vac all suction`, `vac all hold`, `vac all release` : pompes une à une,
   vannes.
