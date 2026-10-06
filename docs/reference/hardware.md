# Matériel

> Le matériel **n'est pas figé** (la mécanique se construit en parallèle). Ce document fige les **choix d'architecture** ; les dimensions numériques seront renseignées dans `ros2_ws/src/galileo_config/config/robot.yaml`, puis injectées dans l’URDF. La table et la pose de départ restent dans `field.yaml`.

## Calcul (cerveau)

- **Raspberry Pi 5**, ROS 2 **Lyrical Luth**.
- DDS isolé en loopback recommandé pendant le match (déterminisme réseau ; le WiFi de salle ne perturbe pas le temps-réel). À reprendre de l'ancien déploiement (bonne idée).
- Le **Pi est un nœud du bus CAN** : HAT CAN (ex. MCP2515 SPI, ou MCP2518FD si FD) ou adaptateur USB-CAN, exposé via **SocketCAN**.
- Interface distante = **dashboard HTTP** via AP WiFi, à réécrire proprement
  selon les [conventions](../project/conventions.md).
- **Écran tactile ~6 pouces** relié au Pi (DSI, ou HDMI + USB tactile) :
  interface opérateur locale `galileo_hmi` (ADR-026), prévue pour 800 × 480 au
  minimum. Modèle non choisi.

## Base roulante

- **Différentiel 2 roues**, **NEMA 17** pilotés par des **MKS SERVO42D** (boucle fermée intégrée) sur un **bus CAN privé** de la carte moteurs.
- **Odométrie découplée** : **2 roues folles** (non motrices) portant les encodeurs → l'odométrie ne subit pas le glissement moteur.

## Capteurs

- **Encodeurs** : 8000 tics/tour (roues folles). Mesure de **distance** primaire.
- **IMU / gyro** : mesure de **cap θ** primaire (cf. ADR-005). Le différentiel des 2 roues fournit un cap redondant croisé dans l'EKF.
- **LiDAR** : **Slamtec RPLIDAR C1**, **monté haut**, vise les **mâts adverses** → **perception/évitement uniquement**, jamais localisation (les murs ~5 cm passent sous le faisceau). Connexion directe au Pi (USB/série), **pas** sur le CAN. Portée, rayons par tour, cadence et bruit sont dans `robot.yaml` (`sensors.lidar`) et alimentent la simulation.
  - Sur le robot, le scan viendra du pilote Slamtec `sllidar_ros2` (profil C1), publié sous le **même nom** `scan` et le **même frame** `laser` que la simulation : rien au-dessus ne change.
  - **À vérifier en Phase 4** : le pilote oriente le 0 rad du scan selon sa propre convention, pas selon le boîtier. Mesurer sur le robot le lacet réel (un obstacle posé devant doit sortir à 0 rad) et le reporter dans `sensors.lidar.yaw`, pas dans le code. Vérifier aussi les valeurs de la fiche technique reprises dans `robot.yaml`.

## Microcontrôleurs

| Carte | MCU | Rôle | Embarque |
|---|---|---|---|
| Moteurs | **STM32G473RCT6** (LQFP-64) | Esclave CAN « intelligent » | 2 encodeurs E6B2-CWZ1X, maître du bus CAN privé des 2 MKS SERVO42D, IMU/gyro (module MPU6050 GY-521 sur J14, I2C3 natif : SCL PC8, SDA PC11, INT PB5), **PID 3 temps + EKF local**, 22 GPIO libres sur connecteurs (J10 : 14 broches ADC + PC15/PB10 numériques ; J11 : PB14/PB15 ADC, PC6/PC7/PC10/PC9 numériques — I2C4, PWM TIM3/TIM8). Bus robot sur FDCAN3, bus privé MKS sur FDCAN2. Programmation par USB-C (DFU, boutons BOOT0/RESET), SWD (ST-LINK) ou UART |
| Actionneurs | **STM32G0B1** | Esclave CAN simple | servos, pompes (selon thème) |
| Match I/O | **STM32G0B1** | Esclave CAN simple | tirette (départ), LEDs d'état |

Pourquoi G473 (vs ancien ESP32/F446) : 3 FDCAN, accélérateurs **CORDIC/FMAC**, M4F@170 MHz ; le G474 initialement retenu est en rupture et son HRTIM ne sert pas (les MKS génèrent les pas). Le G473RCT6 est en stock et posé par JLCPCB. Détail et alternatives : [`design/decisions.md`](../design/decisions.md), ADR-002.

## Bus CAN

- **CAN classique** aujourd'hui ; matériel **FDCAN-ready** (G4/G0).
- La carte moteurs porte un **second bus, privé**, vers les deux MKS SERVO42D : il ne transite pas par le Pi et ne fait pas partie du catalogue `firmware/can_catalog/`.
- **Attention bus mixte** : classique et FD ne cohabitent pas. Pour passer au FD : **tous** les nœuds FDCAN (Pi compris). Sinon, configurer les G4/G0 en mode classique.
- Les cartes parlent un **catalogue de trames** défini dans `firmware/can_catalog/` (cf. [`can-catalog.md`](can-catalog.md)) — **pas** de micro-ROS sur les MCU.

## Firmware

- Projets STM32 dans `firmware/` (hors colcon), un par carte.
- La carte moteurs exécute en local : consignes aux MKS SERVO42D (bus CAN privé FDCAN2), lecture quadrature, **PID 3 temps**, **EKF** (pose corrigée en repère table). Pendant la translation de `GoToPose`, elle corrige le cap vers la cible à partir de la pose courante et applique des limites d'accélération et de freinage calibrées. Elle ne dialogue avec le Pi qu'en « objectif / pose / atteint / bloqué ».
- **Source unique** du protocole : `firmware/can_catalog/` → génère structs firmware **et** mapping du pont (`galileo_hal_can`).

## Sécurité / homologation (à intégrer tôt)

- **Arrêt d'urgence matériel** (coupe-puissance) — absent de l'ancien repo, à prévoir.
- **Watchdog commande** : arrêt moteur si le flux de commande s'interrompt (bonne pratique de l'ancien repo à garder).
- **Freeze de fin de match** géré par `galileo_match`.
