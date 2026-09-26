# Matériel

> Le matériel **n'est pas figé** (la mécanique se construit en parallèle). Ce document fige les **choix d'architecture** ; les dimensions numériques seront renseignées dans `ros2_ws/src/galileo_config/config/robot.yaml`, puis injectées dans l’URDF. La table et la pose de départ restent dans `field.yaml`.

## Calcul (cerveau)

- **Raspberry Pi 5**, ROS 2 **Lyrical Luth**.
- DDS isolé en loopback recommandé pendant le match (déterminisme réseau ; le WiFi de salle ne perturbe pas le temps-réel). À reprendre de l'ancien déploiement (bonne idée).
- Le **Pi est un nœud du bus CAN** : HAT CAN (ex. MCP2515 SPI, ou MCP2518FD si FD) ou adaptateur USB-CAN, exposé via **SocketCAN**.
- Interface distante = **dashboard HTTP** via AP WiFi, à réécrire proprement
  selon les [conventions](../project/conventions.md), pour la préparation et les
  essais. La communication avec un client hors table est interdite pendant un
  match (règlement général F.6) : le bringup réel devra couper ou isoler ce lien.
- **Écran tactile ~6 pouces** relié au Pi (DSI, ou HDMI + USB tactile) :
  interface opérateur locale `galileo_hmi` (ADR-026), prévue pour 800 × 480 au
  minimum. Modèle non choisi.

## Base roulante

- **Différentiel 2 roues**, **moteurs pas-à-pas** (steppers) pour la traction, avec drivers.
- **Odométrie découplée** : **2 roues folles** (non motrices) portant les encodeurs → l'odométrie ne subit pas le glissement moteur.

## Capteurs

- **Encodeurs** : 8000 tics/tour (roues folles). Mesure de **distance** primaire.
- **IMU / gyro** : mesure de **cap θ** primaire (cf. ADR-005). Le différentiel des 2 roues fournit un cap redondant croisé dans l'EKF.
- **LiDAR** : **Slamtec RPLIDAR C1**, **dans le mât de balise** (fente < 20 mm, plan à 380 mm, ADR-043), vise les **mâts adverses** → **perception/évitement uniquement**, jamais localisation (les bordures de 70 mm passent sous le faisceau). Il n'est pas destiné à voir les pierres ni les PAMI bas ; la [revue du règlement](reglement-2027.md) distingue la carte des éléments fixes et le moyen complémentaire à choisir pour les PAMI. Connexion directe au Pi (USB/série), **pas** sur le CAN. Portée, rayons par tour, cadence et bruit sont dans `robot.yaml` (`sensors.lidar`) et alimentent la simulation.
  - Sur le robot, le scan viendra du pilote Slamtec `sllidar_ros2` (profil C1), publié sous le **même nom** `scan` et le **même frame** `laser` que la simulation : rien au-dessus ne change.
  - **À vérifier en Phase 4** : le pilote oriente le 0 rad du scan selon sa propre convention, pas selon le boîtier. Mesurer sur le robot le lacet réel (un obstacle posé devant doit sortir à 0 rad) et le reporter dans `sensors.lidar.yaw`, pas dans le code. Vérifier aussi les valeurs de la fiche technique reprises dans `robot.yaml`.

## Microcontrôleurs

| Carte | MCU | Rôle | Embarque |
|---|---|---|---|
| Moteurs | **STM32G474** (ex. G474RET6) | Esclave CAN « intelligent » | 2 steppers + drivers, 2 encodeurs, IMU/gyro, **PID 3 temps + EKF local** |
| Actionneurs | **STM32G0B1** | Esclave CAN simple | servos, pompes (selon thème) |
| Match I/O | **STM32G0B1** | Esclave CAN simple | tirette (départ), LEDs d'état |

Pourquoi G474 (vs ancien ESP32/F446) : FDCAN, accélérateurs **CORDIC/FMAC**, timers moteur + HRTIM, M4F@170 MHz. Détail et alternatives : [`design/decisions.md`](../design/decisions.md), ADR-002.

## Bus CAN

- **CAN classique** aujourd'hui ; matériel **FDCAN-ready** (G4/G0).
- **Attention bus mixte** : classique et FD ne cohabitent pas. Pour passer au FD : **tous** les nœuds FDCAN (Pi compris). Sinon, configurer les G4/G0 en mode classique.
- Les cartes parlent un **catalogue de trames** défini dans `firmware/can_catalog/` (cf. [`can-catalog.md`](can-catalog.md)) — **pas** de micro-ROS sur les MCU.

## Firmware

- Projets STM32 dans `firmware/` (hors colcon), un par carte.
- La carte moteurs exécute en local : génération des pas, lecture quadrature, **PID 3 temps**, **EKF** (pose corrigée en repère table). Pendant la translation de `GoToPose`, elle corrige le cap vers la cible à partir de la pose courante et applique des limites d'accélération et de freinage calibrées. Elle ne dialogue avec le Pi qu'en « objectif / pose / atteint / bloqué ».
- **Source unique** du protocole : `firmware/can_catalog/` → génère structs firmware **et** mapping du pont (`galileo_hal_can`).

## Sécurité / homologation (à intégrer tôt)

- **Arrêt d'urgence matériel** (coupe-puissance) — absent de l'ancien repo, à prévoir.
- **Watchdog commande** : arrêt moteur si le flux de commande s'interrompt (bonne pratique de l'ancien repo à garder).
- **Freeze de fin de match** géré par `galileo_match`.
