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
- **Odométrie découplée** : **2 roues folles** (non motrices) portant les encodeurs → l'odométrie ne subit pas le glissement moteur. Chacune coulisse sur un rail vertical à ressort, sur l'axe des roues motrices : la hauteur ne se lit pas sur l'encodeur. Détail et raisons : [`mechanical/README.md`](../../mechanical/README.md).
- **Appuis** : 2 roues motrices toujours chargées et 4 patins d'angle réglables, à 0,5 mm du sol ; plaque à 2,5 mm de la table.

## Capteurs

- **Encodeurs** : 8000 tics/tour (roues folles). Mesure de **distance** primaire.
- **IMU / gyro** : mesure de **cap θ** primaire (cf. ADR-005). Le différentiel des 2 roues fournit un cap redondant croisé dans l'EKF.
- **Fins de course de recalage** (ADR-065) : deux, en bas des bords de la face arrière (`robot.docking.switch_y`, `switch_z`), câblés NC à la masse sur la carte moteurs G473 (PC10/PC9 de J11, pull-up interne : à confirmer sur le câblage) ; seule face de recalage. Cotes à fixer dans la CAO.
- **ToF de la pince** (ADR-066) : trois **VL53L4CD**, un par rangée de ventouses, sur l'axe de la plaque, en retrait de `robot.gripper.tof.recess` ; sur la carte moteurs G473, **I2C4 (PC6/PC7 de J11)**, XSHUT sur PC15, PB10 et PB14 (à confirmer sur le schéma), adresses 0x30 à 0x32. Ils arrêtent l'approche d'une pile sans la pousser et recalent l'axe qui la traverse.
- **LiDAR** : **Slamtec RPLIDAR C1**, **dans le mât de balise** (fente < 20 mm, plan à 380 mm, ADR-043), vise les **mâts adverses** → **perception/évitement uniquement**, jamais localisation (les bordures de 70 mm passent sous le faisceau). Il n'est pas destiné à voir les pierres ni les PAMI bas ; la [revue du règlement](reglement-2027.md) distingue la carte des éléments fixes et le moyen complémentaire à choisir pour les PAMI. Connexion directe au Pi (USB/série), **pas** sur le CAN. Portée, rayons par tour, cadence et bruit sont dans `robot.yaml` (`sensors.lidar`) et alimentent la simulation.
  - Sur le robot, le scan viendra du pilote Slamtec `sllidar_ros2` (profil C1), publié sous le **même nom** `scan` et le **même frame** `laser` que la simulation : rien au-dessus ne change.
  - **À vérifier en Phase 4** : le pilote oriente le 0 rad du scan selon sa propre convention, pas selon le boîtier. Mesurer sur le robot le lacet réel (un obstacle posé devant doit sortir à 0 rad) et le reporter dans `sensors.lidar.yaw`, pas dans le code. Vérifier aussi les valeurs de la fiche technique reprises dans `robot.yaml`.

## Microcontrôleurs

| Carte | MCU | Rôle | Embarque |
|---|---|---|---|
| Moteurs | **STM32G473RCT6** (LQFP-64) | Esclave CAN « intelligent » | 2 encodeurs E6B2-CWZ1X, maître du bus CAN privé des 2 MKS SERVO42D, IMU/gyro (module MPU6050 GY-521 sur J14, I2C3 natif : SCL PC8, SDA PC11, INT PB5), **PID 3 temps + EKF local**, 22 GPIO libres sur connecteurs (J10 : 14 broches ADC + PC15/PB10 numériques ; J11 : PB14/PB15 ADC, PC6/PC7/PC10/PC9 numériques — I2C4, PWM TIM3/TIM8). Bus robot sur FDCAN3, bus privé MKS sur FDCAN2. Programmation par USB-C (DFU, boutons BOOT0/RESET), SWD (ST-LINK) ou UART |
| Actionneurs | **STM32G0B1** | Esclave CAN simple | préhenseur (ADR-060) : servo de l'ascenseur avec recopie de position, 3 pompes + 3 électrovannes ; à venir, servo de l'ascenseur du Graal avec recopie |
| Match I/O | **STM32G0B1** | Esclave CAN simple | tirette (départ), LEDs d'état |

### Préhenseur (ADR-044, ADR-060)

Plaque pleine à l'avant du robot, face de contact de l'empreinte, sur un
ascenseur à un seul rail de **18 mm** de course : la hauteur qu'une pile de
330 mm peut prendre, tolérance comprise, sans passer 350 mm. Six ventouses
**Piab B35** (Ø35) en trois rangées de deux, espacées de 180 mm, une rangée au
milieu de chaque pierre d'une pile de carrière (55, 165 et 275 mm au-dessus de
la table, plaque en bas). Chaque rangée est un circuit : pompe et vanne du
**kit préhenseur pneumatique robot-maker 605**, posées sur le châssis, et les
deux ventouses sur un raccord en T :

| Élément | Valeur du fabricant |
|---|---|
| Pompe | 3–5 V (nominal 4,5 V), 0,35 A à 5 V (pointes 1,1 A), 1,5–2,4 L/min, dépression 50–80 kPa, 65 × 27 mm, 58 g |
| Électrovanne | 2 positions, 1 voie, 5 V : mise à l'air pour lâcher |
| Ventouse | Piab B35 (Ø35, soufflet) à la place des 20 mm du kit ; les deux d'une rangée sur un raccord en T |
| Commande | carte L9110 (pont en H), à piloter par la G0B1 |

Sous 50 kPa, une ventouse de 35 mm tient environ 48 N sur une surface parfaite,
pour une pierre de 90 g ; contre le moment de pelage d'une pierre de 180 g
tenue à 55 mm de sa face, deux B35 ont une marge théorique de 17, deux 20 mm
de 3. La tenue sur le carton et sur le tag ArUco reste à mesurer au banc
(ADR-060). Trois pompes à 1,1 A de pointe demandent une alimentation 5 V
dimensionnée en conséquence. Aucun capteur de pression n'est posé : la prise
n'est pas mesurée. Un vacuostat par circuit, lu par la G0B1, la rendra
vérifiable ; il sera choisi après le banc. Les dimensions vivent dans
`robot.yaml` (`robot.gripper`), vérifiées au chargement.

### Ascenseur du Graal (ADR-060, à réaliser)

À l'arrière, une baie ouverte de 110 mm de profondeur, 2 mm plus large que la
palette de chaque côté (bouche évasée), reçoit la palette de 100 mm sur
laquelle est posé le Graal. Un ascenseur à un servo avec recopie de position
(câble, descente par le poids) la monte de 9 à 329 mm (haut des dents) ; son
chariot, au fond de la baie, sert de butée. Elle relève en passant deux
cliquets de 10 × 3 mm, articulés dans une poche de chaque paroi à 305 mm, qui
retombent à plat sous elle (il faut la monter de 9,5 mm au-dessus, 12 mm
retenus) et la portent quand l'ascenseur redescend. Le chariot (MGN7C,
22,5 mm) culmine à 347,5 mm, tolérance comprise, sur un rail de 3 à 350 mm. Le
reste du robot lui laisse la place (`robot.yaml` v4) : mât et LiDAR avancés
à x = +0,06 m, bouton d'arrêt à côté du mât, deux roulettes arrière à
(−0,08 ; ±0,101) m de part et d'autre de la baie ; `galileo_config` le vérifie
au chargement. Les cotes sont dans l'ADR-060 (`robot.grail_lift`,
`robot.grail`) ; rien n'est encore dessiné. Les cliquets attendent la
réponse de la FAQ et un essai sur maquette.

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
