# Matériel

> Le matériel **n'est pas figé** (la mécanique se construit en parallèle). Ce document fige les **choix d'architecture** ; les dimensions numériques seront renseignées dans `software/ros2_ws/src/galileo_config/config/robot.yaml`, puis injectées dans l’URDF. La table et la pose de départ restent dans `field.yaml`.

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

- **Différentiel 2 roues**, **NEMA 17** pilotés par des **MKS SERVO42D** (boucle fermée intégrée) sur un **bus CAN privé** de la carte moteurs.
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
| Moteurs | **STM32G473RCT6** (LQFP-64) | Esclave CAN « intelligent » | 2 encodeurs E6B2-CWZ1X, maître du bus CAN privé des 2 MKS SERVO42D, IMU/gyro (module MPU6050 GY-521 sur J14, I2C3 natif : SCL PC8, SDA PC11, INT PB5), **PID 3 temps + EKF local**, 22 GPIO libres sur connecteurs (J10 : 14 broches ADC + PC15/PB10 numériques ; J11 : PB14/PB15 ADC, PC6/PC7/PC10/PC9 numériques — I2C4, PWM TIM3/TIM8). Bus robot sur FDCAN3, bus privé MKS sur FDCAN2. Programmation par USB-C (DFU, boutons BOOT0/RESET), SWD (ST-LINK) ou UART |
| Actionneurs | **STM32G0B1** | Esclave CAN simple | préhenseur (ADR-059) : servo de l'ascenseur et servos de `head_x`, `head_y` et `head_roll` avec recopie de position, pas-à-pas de `head_z` avec fin de course de référence, 5 pompes + 5 électrovannes |
| Match I/O | **STM32G0B1** | Esclave CAN simple | tirette (départ), LEDs d'état |

### Préhenseur (ADR-059)

Plaque à l'avant du robot, face de contact de l'empreinte, sur un ascenseur de
**20 mm** de course : la hauteur qu'une pile de 330 mm peut prendre sans passer
350 mm. Quatre ventouses de 20 mm en **deux colonnes** (y = ±0,12 m) et deux
rangées (55 et 275 mm au-dessus de la table, plaque en bas), une vanne par
ventouse. Une **tête centrale** traverse la plaque par une fente en « + » : elle
tient la pierre du milieu d'une pile, la dresse par un roulis de 90° centré à
175 mm, puis la range debout ou la pose. Sa barrette porte deux ventouses
espacées de 50 mm, sur un seul circuit. Le sommet de la tête ne dépasse jamais
350 mm : 338 mm de hauteur de ventouses au plus (linteau d'une porte), plus
12 mm. Les cinq axes de l'ascenseur et de la tête sont mesurés :

| Axe | Course | Mécanisme |
|---|---|---|
| `lift` (ascenseur) | 0 à 20 mm | servo, recopie de position |
| `head_x` (sortie) | 0 à 125 mm | servo, recopie de position |
| `head_y` (travers) | ±125 mm | servo, recopie de position |
| `head_z` (hauteur) | 15 à 338 mm | pas-à-pas, fin de course de référence |
| `head_roll` (roulis) | 0 à 90° | servo, recopie de position |

La vanne `head_vacuum` de la tête et les quatre vannes de la plaque sont en
boucle ouverte. Chaque circuit est un **kit préhenseur pneumatique robot-maker
605** : **cinq kits** (un par ventouse de plaque, un pour la tête, dont les deux
ventouses sont sur un raccord en T).

| Élément | Valeur du fabricant |
|---|---|
| Pompe | 3–5 V (nominal 4,5 V), 0,35 A à 5 V (pointes 1,1 A), 1,5–2,4 L/min, dépression 50–80 kPa, 65 × 27 mm, 58 g |
| Électrovanne | 2 positions, 1 voie, 5 V : mise à l'air pour lâcher |
| Ventouse | 20 mm, caoutchouc ; les deux de la tête sur un raccord en T |
| Commande | carte L9110 (pont en H), à piloter par la G0B1 |

Sous 50 kPa, une ventouse de 20 mm tient environ 15 N, pour une pierre de 90 g.
La marge sert à l'étanchéité sur le carton, qui reste à mesurer, comme la tenue
en cisaillement d'une pierre debout sur ses deux ventouses. Cinq pompes à 1,1 A
de pointe (5 × 1,1 A en 5 V) demandent une alimentation 5 V à dimensionner en
conséquence. Aucun capteur de pression n'est posé pour l'instant : la prise
n'est pas mesurée. Un vacuostat par circuit, lu par la G0B1 (une entrée
analogique par circuit, soit cinq), est prévu et la rendrait vérifiable. Les
dimensions vivent dans `robot.yaml` (`robot.gripper`), vérifiées au chargement.

Pourquoi G473 (vs ancien ESP32/F446) : 3 FDCAN, accélérateurs **CORDIC/FMAC**, M4F@170 MHz ; le G474 initialement retenu est en rupture et son HRTIM ne sert pas (les MKS génèrent les pas). Le G473RCT6 est en stock et posé par JLCPCB. Détail et alternatives : [`design/decisions.md`](../design/decisions.md), ADR-002.

## Bus CAN

- **CAN classique** aujourd'hui ; matériel **FDCAN-ready** (G4/G0).
- La carte moteurs porte un **second bus, privé**, vers les deux MKS SERVO42D : il ne transite pas par le Pi et ne fait pas partie du catalogue `software/firmware/can_catalog/`.
- **Attention bus mixte** : classique et FD ne cohabitent pas. Pour passer au FD : **tous** les nœuds FDCAN (Pi compris). Sinon, configurer les G4/G0 en mode classique.
- Les cartes parlent un **catalogue de trames** défini dans `galileo_can_catalog/config/catalog.yaml` (cf. [`can-catalog.md`](can-catalog.md), ADR-048) — **pas** de micro-ROS sur les MCU.

## Firmware

- Projets STM32 dans `software/firmware/` (hors colcon), un par carte.
- Carte moteurs : `software/firmware/motors_g473/` — pilotes, self-test, client MKS, lease, EKF au cap gyro, mouvement en trois temps et boucle de vitesse (ADR-046), commandés pour l'instant depuis la console ; recalage et enveloppe table pas encore écrits, catalogue CAN (ADR-048) pas encore branché. Construction, tests et premier allumage : son `README.md`.
- La carte moteurs exécute en local : consignes aux MKS SERVO42D (bus CAN privé FDCAN2), lecture quadrature, **PID 3 temps**, **EKF** (pose corrigée en repère table). Pendant la translation de `GoToPose`, elle corrige le cap vers la cible à partir de la pose courante et applique des limites d'accélération et de freinage calibrées. Elle ne dialogue avec le Pi qu'en « objectif / pose / atteint / bloqué ».
- **Source unique** du protocole : `galileo_can_catalog/config/catalog.yaml` → codec C généré pour les firmwares **et** codec Python du pont (`galileo_hal_can`).

## Sécurité / homologation (à intégrer tôt)

- **Arrêt d'urgence matériel** (coupe-puissance) — absent de l'ancien repo, à prévoir.
- **Watchdog commande** : arrêt moteur si le flux de commande s'interrompt (bonne pratique de l'ancien repo à garder).
- **Freeze de fin de match** géré par `galileo_match`.
