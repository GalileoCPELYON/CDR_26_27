# Journal des décisions (ADR)

Chaque entrée : la décision, son contexte, ses raisons, et les **alternatives rejetées** (pour ne pas refaire le débat sans nouvel élément). Toutes sont **adoptées** sauf mention contraire. Figées en juin 2026.

---

## ADR-001 — Pont SocketCAN plutôt que micro-ROS

**Décision.** Communication Pi↔cartes via un **pont SocketCAN** : le Pi est sur le bus CAN, un nœud ROS2 (`galileo_hal_can`) traduit le catalogue CAN ↔ contrat ROS2. Les cartes sont des esclaves CAN « bruts ». **Pas de micro-ROS.**

**Contexte.** Plusieurs cartes interfaces (moteurs, actionneurs, match I/O) sur un **bus CAN partagé**, Pi inclus. MCU à **CAN classique** (bxCAN / FDCAN configuré en classique).

**Raisons.**
- micro-ROS est pensé pour un transport **point-à-point** vers un Agent (série/UDP), pas pour un **bus de terrain multi-nœuds** en CAN classique.
- Le transport CAN officiel de micro-ROS vise le **CAN-FD** et n'est supporté en standard que sur la famille Renesas RA ; sur STM32 à CAN classique il faudrait un transport custom fragmentant XRCE-DDS sur des trames de 8 octets (lourd, fragile).
- SocketCAN sous Linux est éprouvé ; un seul nœud pont = le HAL, un seul endroit qui possède la traduction. Cartes plus simples (firmware CAN bare-metal). Déterminisme (arbitrage CAN), pas de couche session.

**Alternatives rejetées.**
- *micro-ROS sur le bus CAN* : à contre-emploi sur CAN classique (cf. ci-dessus).
- *micro-ROS en série point-à-point par carte* : 3+ liens USB/UART, perte de l'immunité au bruit du CAN différentiel (steppers bruyants).

**On reviendrait dessus si** : passage à des MCU CAN-FD **et** volonté d'exposer des types ROS2 natifs sur les MCU, **ou** abandon du bus partagé.

**Conséquence.** On maintient un **catalogue CAN** comme source unique (cf. `can_catalog.md`) ; idéalement généré (DBC/yaml → structs firmware + mapping pont) pour récupérer l'avantage « source unique » de micro-ROS.

---

## ADR-002 — STM32G474 (moteurs) + STM32G0B1 (cartes simples)

**Décision.** Carte moteurs sur **STM32G474** (ex. G474RET6) ; cartes simples sur **STM32G0B1**. Remplace l'ancien ESP32 / STM32F446.

**Raisons (G474).**
- **FDCAN** (3 contrôleurs) : fait du CAN classique aujourd'hui, garde le CAN-FD ouvert (trames 64 o, plus de débit) sans rejouer le choix matériel.
- **CORDIC + FMAC** : accélérateurs trigonométrie/filtrage → utiles pour l'EKF (sin/cos/atan2) et le filtrage encodeurs/IMU.
- **Timers moteur** (3 advanced + HRTIM 184 ps + GP) : génération propre des pas steppers, décodage quadrature hardware.
- Cortex-M4F @170 MHz, 512 Ko flash / 128 Ko SRAM. Même boîtier LQFP64 que le F446RET6 (migration PCB peu coûteuse ; **pas** drop-in firmware).

**G0B1** pour actionneurs / match I/O : petit, pas cher, **FDCAN** → bus homogène FD-ready.

**Note bus mixte.** CAN classique et CAN-FD **ne cohabitent pas** sur un même bus. Pour exploiter le FD un jour, **tous** les nœuds doivent être FDCAN (Pi compris : HAT/USB-CAN-FD). En attendant, configurer les G4/G0 en mode classique.

**Alternative conservée.** Le **F446** resterait viable pour le modèle SocketCAN en CAN classique ; le G474 est choisi pour le future-proof (FDCAN) + accélérateurs, profitant du fait qu'on repart sur une base propre.

---

## ADR-003 — Pas de Nav2, pas de `ros2_control` complet

**Décision.** Navigation et contrôle **maison**, légers. Pas de pile Nav2, pas de `controller_manager`/contrôleurs standards.

**Raisons.**
- Table 3×2 m connue + actions précises point-à-point ⇒ Nav2 (AMCL, costmaps, recovery, contrôle continu `cmd_vel`) est sur-dimensionné et se bat contre le modèle de mouvement.
- `ros2_control` brille avec ses contrôleurs standards ; or l'**odométrie vient de roues folles** (pas des roues motrices) et le mouvement est en **3 phases** → on réécrirait des contrôleurs custom en gardant la lourdeur.

**Alternative rejetée.** Réutiliser l'ancienne config Nav2 : c'était une source de dette (params morts, dérive commentaire↔valeur, inflation surdimensionnée).

---

## ADR-004 — Interface de mouvement par actions (PID 3 temps), pas `cmd_vel`

**Décision.** Le HAL expose des **actions** : `GoToPose` (PID 3 temps : angle→distance→angle), `Rotate`, `Translate`, `Recalibrate`. **Pas** de flux `cmd_vel`/`Twist`.

**Raisons.** Le STM32 exécute un PID 3 temps point-à-point localement. Les actions (annulables, avec feedback de phase/progression) collent à des moves longs et précis ; un flux de vitesse serait un décalage avec ce modèle. Voir `hal_contract.md`.

---

## ADR-005 — 2 encodeurs (roues folles) + gyro primaire pour le cap

**Décision.** **2 roues folles** d'odométrie (encodeurs 8000 t/tr). **Gyro = source primaire du cap θ** ; encodeurs = distance. EKF (sur le STM32) pour fusionner le recalage et **croiser** le cap (gyro vs différentiel des roues).

**Raisons.** Sur un différentiel, le cap issu de l'odométrie roues dérive vite (diamètre/glissement) ; le gyro est meilleur. Deux roues donnent en plus un **cap redondant** indépendant → l'EKF détecte dérive gyro / patinage / robot soulevé. Robustesse jugée prioritaire pour la compétition.

**Alternative.** *Une seule roue centrale + gyro* : plus simple mécaniquement, mais le gyro devient point de défaillance unique sur le cap, et l'EKF deviendrait limite sur-dimensionné (un filtre complémentaire suffirait). Choix : **2 roues** pour la redondance.

---

## ADR-006 — Stratégie en Behavior Tree

**Décision.** Couche stratégie en **BehaviorTree.CPP** (+ ROS2). Feuilles = primitives agnostiques au thème (C++) ; arbres = fichiers **XML** par thème. Sélecteur de missions simple (liste de priorités) au départ.

**Raisons.** Le thème 2027 est inconnu → il faut pouvoir réécrire la stratégie **sans** toucher au moteur ni aux couches basses. Les BT gèrent nativement priorités et fallback (« essaie A sinon B »), sont réactifs (tick), et l'XML isole le « quoi » du « comment ». Complexité justifiée (elle simplifie le futur).

**Alternative rejetée.** Machine à états : explose en transitions quand les missions/conditions se multiplient ; réordonner pour un nouveau thème = chirurgie.

---

## ADR-007 — Localisation : odométrie + recalage mur (LiDAR = perception seule)

**Décision.** Localisation = odométrie + **recalage par contact mur**. **Pas** d'AMCL/SLAM/balises. Le **LiDAR sert uniquement à la perception** (adversaires/obstacles).

**Raisons.** Le LiDAR est **monté haut** pour voir les **mâts adverses** ; les murs de table font ~5 cm → le LiDAR ne les voit pas, donc pas de localisation LiDAR-sur-murs. Le recalage se fait mécaniquement (pousser contre un bord connu).

---

## ADR-008 — Sim-first via Gazebo, swap au niveau HAL

**Décision.** Développer en **simulation Gazebo** d'abord (URDF temporaire, table 3×2), avec `galileo_hal_sim` implémentant le même contrat que `galileo_hal_can`. Brancher le réel ensuite, sans changer les couches hautes.

**Raisons.** Permet de coder le soft **avant** la mécanique, et de tester la logique (mouvement 3 temps, recalage, stratégie) entièrement en sim.

---

## ADR-009 — Monorepo, contracts-first, préfixe `galileo_`

**Décision.** Un dépôt unique : `ros2_ws/` (paquets), `firmware/`, `docs/`, `tools/`. Préfixe `galileo_`. Dépendances qui pointent vers `galileo_interfaces`. **Pas de paquet-dieu.**

**Raisons.** L'ancien repo concentrait l'intégration dans un seul paquet/launch (`my_robot_pi`, 8 dépendances). On compose par launch, pas par couplage de code. Voir `lessons_old_repo.md`.

---

## ADR-010 — Type `galileo_interfaces/Pose2D` maison (au lieu de `geometry_msgs/Pose2D`)

**Décision.** Le contrat de mouvement (`GoToPose`, `Recalibrate`) utilise un message **`galileo_interfaces/Pose2D`** (`float64 x, y, theta`) défini dans `galileo_interfaces`, et **non** `geometry_msgs/Pose2D`.

**Raisons.** `geometry_msgs/Pose2D` a été **retiré** de ROS 2 (absent sur Lyrical Luth ; vérifié à l'install — `ros2 interface show geometry_msgs/msg/Pose2D` échoue). Le robot est strictement **planaire** (repère table), donc un type 2D dédié est plus juste qu'un `Pose` 3D et supprime toute dépendance à un type déprécié. Mis à jour dans `hal_contract.md`.

**Alternative rejetée.** `geometry_msgs/Pose` (3D) : surdimensionné pour un mouvement plan, et oblige à manipuler quaternions là où un cap `theta` suffit.

---

## ADR-011 — Arrêt d'urgence logiciel = service `EmergencyStop`

**Décision.** L'e-stop logiciel du contrat HAL est un **service** `galileo_interfaces/EmergencyStop` (`bool engage` → `bool active`) qui court-circuite toute action de mouvement en cours. Complète (ne remplace pas) l'**e-stop matériel** câblé côté électronique.

**Raisons.** `hal_contract.md` laissait le choix « service et/ou topic latché » ouvert. Le service set/clear est le plus simple et suffit pour la préemption ; on pourra ajouter un topic latché de diffusion d'état plus tard si un consommateur l'exige. L'e-stop était un manque connu de l'ancien repo (cf. `roadmap.md`, risques).
