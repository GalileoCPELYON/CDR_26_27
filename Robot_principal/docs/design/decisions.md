# Journal des décisions (ADR)

Chaque entrée : la décision, son contexte, ses raisons, et les **alternatives
rejetées**. Toutes sont **adoptées** sauf mention contraire. ADR-001 à ADR-011
datent de juin 2026 ; les ADR suivantes suivent l'évolution de la fondation.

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

**Conséquence.** On maintient un **catalogue CAN** comme source unique (cf. [`reference/can-catalog.md`](../reference/can-catalog.md)) ; idéalement généré (DBC/yaml → structs firmware + mapping pont) pour récupérer l'avantage « source unique » de micro-ROS.

---

## ADR-002 — STM32G473 (moteurs) + STM32G0B1 (cartes simples)

**Décision.** Carte moteurs sur **STM32G473RCT6** (LQFP-64) ; cartes simples sur **STM32G0B1**. Remplace l'ancien ESP32 / STM32F446.

**Révision (octobre 2026).** Le choix initial était le **STM32G474** (G474VET6 sur
la première carte) ; il est en rupture chez les distributeurs. Le **G473RCT6** est
le même cœur et les mêmes périphériques **sans HRTIM**, en stock chez JLCPCB
(posé par l'assembleur), moins cher. Le HRTIM ne sert plus : les MKS SERVO42D
génèrent les pas. Le LQFP-64 suffit : FDCAN2 (bus privé MKS) et FDCAN3 (bus
robot), TIM2 32 bits + TIM4 pour les encodeurs, I2C3 pour l'IMU (MPU6050), USB, et 22 GPIO
libres sur connecteurs. Brochage : `electronics/Carte_Odometrie` (feuille racine du
schéma).

**Raisons (G4).**
- **FDCAN** (3 contrôleurs) : fait du CAN classique aujourd'hui, garde le CAN-FD ouvert (trames 64 o, plus de débit) sans rejouer le choix matériel.
- **CORDIC + FMAC** : accélérateurs trigonométrie/filtrage → utiles pour l'EKF (sin/cos/atan2) et le filtrage encodeurs/IMU.
- **Timers** (3 advanced + GP, dont 2 en 32 bits) : décodage quadrature hardware avec capture de l'index.
- Cortex-M4F @170 MHz, 256 Ko flash / 128 Ko SRAM.

**G0B1** pour actionneurs / match I/O : petit, pas cher, **FDCAN** → bus homogène FD-ready.

**Note bus mixte.** CAN classique et CAN-FD **ne cohabitent pas** sur un même bus. Pour exploiter le FD un jour, **tous** les nœuds doivent être FDCAN (Pi compris : HAT/USB-CAN-FD). En attendant, configurer les G4/G0 en mode classique.

**Alternatives.** Le **F446** resterait viable pour le modèle SocketCAN en CAN
classique ; le G4 est choisi pour le future-proof (FDCAN) + accélérateurs. Le
**G431** (1 seul FDCAN) ne porte pas les deux bus ; le **G0B1** (2 FDCAN) n'a ni
FPU ni CORDIC pour l'EKF ; le **H523** (2 FDCAN, M33) imposerait une autre
famille et un autre outillage firmware.

---

## ADR-003 — Pas de Nav2, pas de `ros2_control` complet

**Décision.** Navigation et contrôle **maison**, légers. Pas de pile Nav2, pas de `controller_manager`/contrôleurs standards.

**Raisons.**
- Table 3×2 m connue + actions précises point-à-point ⇒ Nav2 (AMCL, costmaps, recovery, contrôle continu `cmd_vel`) est sur-dimensionné et se bat contre le modèle de mouvement.
- `ros2_control` brille avec ses contrôleurs standards ; or l'**odométrie vient de roues folles** (pas des roues motrices) et le mouvement est en **3 phases** → on réécrirait des contrôleurs custom en gardant la lourdeur.

**Alternative rejetée.** Réutiliser l'ancienne config Nav2 : c'était une source de dette (params morts, dérive commentaire↔valeur, inflation surdimensionnée).

---

## ADR-004 — Interface de mouvement par actions (PID 3 temps), pas `cmd_vel`

**Décision.** Le contrat HAL utilise des **actions** : `GoToPose` (PID 3 temps :
angle→distance→angle), `Rotate`, `Translate` et `Recalibrate`. **Pas** de flux
`cmd_vel`/`Twist` public. La sémantique de correction de `Recalibrate` a été
figée en ADR-020 avant que le backend simulation ne la serve.

**Raisons.** Le STM32 exécute un PID 3 temps point-à-point localement. Les actions (annulables, avec feedback de phase/progression) collent à des moves longs et précis ; un flux de vitesse serait un décalage avec ce modèle. Voir le [contrat HAL](../reference/hal-contract.md).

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

**Raisons.** Le LiDAR est **monté haut** pour voir les **mâts adverses** ; les bordures de table sont basses → le LiDAR ne les voit pas, donc pas de localisation LiDAR-sur-murs. Le recalage se fait mécaniquement (pousser contre un bord connu).

**Invariant vérifié.** La hauteur des bordures vit dans `field.yaml`
(`field.border_height_z`) et la hauteur du LiDAR dans `robot.yaml` ; `galileo_config`
refuse au chargement toute géométrie où le LiDAR ne dominerait pas les bordures.
Aucune valeur n'est répétée dans le monde Gazebo ni dans cette ADR.

---

## ADR-008 — Sim-first via Gazebo, swap au niveau HAL

**Décision.** Développer en **simulation Gazebo** d'abord (URDF temporaire, table 3×2), avec `galileo_hal_sim` implémentant le même contrat que `galileo_hal_can`. Brancher le réel ensuite, sans changer les couches hautes.

**Raisons.** Permet de coder le soft **avant** la mécanique, et de tester la logique (mouvement 3 temps, recalage, stratégie) entièrement en sim.

---

## ADR-009 — Monorepo, contracts-first, préfixe `galileo_`

**Décision.** Un dépôt unique : `software/ros2_ws/` (paquets), `software/firmware/`, `docs/`, `software/tools/`. Préfixe `galileo_`. Dépendances qui pointent vers `galileo_interfaces`. **Pas de paquet-dieu.**

**Raisons.** L'ancien repo concentrait l'intégration dans un seul paquet/launch (`my_robot_pi`, 8 dépendances). On compose par launch, pas par couplage de code. Les règles qui en découlent sont dans les [conventions](../project/conventions.md).

---

## ADR-010 — Type `galileo_interfaces/Pose2D` maison (au lieu de `geometry_msgs/Pose2D`)

**Décision.** Le contrat de mouvement (`GoToPose`, `Recalibrate`) utilise un message **`galileo_interfaces/Pose2D`** (`float64 x, y, theta`) défini dans `galileo_interfaces`, et **non** `geometry_msgs/Pose2D`.

**Raisons.** `geometry_msgs/Pose2D` a été **retiré** de ROS 2 (absent sur Lyrical Luth ; vérifié à l'install — `ros2 interface show geometry_msgs/msg/Pose2D` échoue). Le robot est strictement **planaire** (repère table), donc un type 2D dédié est plus juste qu'un `Pose` 3D et supprime toute dépendance à un type déprécié. Mis à jour dans le [contrat HAL](../reference/hal-contract.md).

**Alternative rejetée.** `geometry_msgs/Pose` (3D) : surdimensionné pour un mouvement plan, et oblige à manipuler quaternions là où un cap `theta` suffit.

---

## ADR-011 — Arrêt d'urgence logiciel = service `EmergencyStop`

**Décision.** L'e-stop logiciel du contrat HAL est un **service**
`galileo_interfaces/EmergencyStop` (`bool engage` → `bool active`) qui
court-circuite toute action de mouvement en cours. Son état est diffusé sur
`/emergency_stop/active` avec QoS transient-local. Il complète (ne remplace pas)
l'**e-stop matériel** câblé côté électronique.

**Raisons.** Le service sépare la commande set/clear de l'observation ; le topic
latched permet aux consommateurs tardifs de connaître l'inhibition sans modifier
son état. L'e-stop était un manque connu de l'ancien repo.

---

## ADR-012 — Pose table HAL conforme REP-105

**Décision.** Le HAL actif reste l'unique autorité de la pose publique, mais il
publie la chaîne standard `map → odom → base_footprint → base_link` :

- `odom → base_footprint` et `/odom` représentent l'estimation locale continue ;
- `map → odom` porte la correction table et peut sauter lors d'un recalage ;
- les consommateurs obtiennent `map → base_link` par composition TF.

En simulation, `/sim/odom_raw` reste privé et **n'est jamais republié tel quel** :
le HAL en intègre les incréments à travers un modèle d'erreur, ancre l'estimation
à l'origine de `odom` et porte la pose de départ configurée dans `map → odom`
(cf. ADR-019). Sur le robot, le G473 doit exposer à la fois son estimation
continue et sa correction table (ou les deux poses permettant au HAL de calculer
cette correction).

**Raisons.** Ce modèle conserve l'EKF et le recalage sur le G473, sans créer une
seconde estimation sur le Pi, tout en respectant REP-105. Un contrôleur local
peut utiliser l'odométrie continue même lorsqu'une correction globale saute ; les
outils ROS standards s'intègrent sans adaptateur spécifique.

**Alternative rejetée.** Publier directement `map → base_link` dans `/odom` :
plus court pour le POC, mais confond état continu et correction globale, rend la
covariance ambiguë et crée une dette avant le premier recalage réel.

---

## ADR-013 — Backends et capacités honnêtes

**Décision.** Les bringups de simulation et du robot sont des paquets distincts.
Seul le bringup simulation est opérationnel pendant le POC ; le bringup robot
échoue explicitement tant que le backend CAN n'est pas implémenté. Les interfaces
futures peuvent être générées contracts-first, mais aucun serveur ne doit
annoncer une capacité simulée par un stub mensonger. `SetLeds` est donc absent
du graphe courant ; `Recalibrate` n'y est entré qu'une fois sa sémantique de
contact définie et vérifiée (ADR-020), les actionneurs qu'une fois leur
contrat défini (`MoveActuator`, ADR-033, qui remplace `SetActuator`).

**Raisons.** Un échec explicite protège les tests et les couches hautes contre de
faux succès. Le même jeu de tests de contrat pourra être appliqué au backend CAN
et au hardware-in-the-loop lorsque ceux-ci existeront.

---

## ADR-014 — Bringups séparés et dépendances installables

**Décision.** `galileo_config` contient la configuration indépendante du
backend. `galileo_sim_bringup` dépend de Gazebo et du HAL simulé ; le futur
`galileo_robot_bringup` dépendra du HAL CAN et des drivers matériels. Un paquet
de composition commun ne sera créé que lorsqu’il contiendra une vraie
composition partagée.

**Raisons.** Les dépendances `package.xml` ne sont pas conditionnelles à un
argument de launch. Un bringup unique `backend:=sim|can` imposerait donc Gazebo
sur l'image réelle, ou cacherait des dépendances à `rosdep`. Séparer les
entrypoints garde une frontière de déploiement aussi propre que la frontière ROS.

---

## ADR-015 — Asservissement et fusion sur le STM32G473

**Décision.** Le G473 possède les boucles PID, la machine de mouvement en trois
phases, la génération des pas, l'acquisition encodeurs/IMU, l'EKF, la détection
de blocage et le watchdog moteur. Le Pi envoie des objectifs transactionnels et
traduit les états firmware en actions ROS ; il ne ferme aucune boucle moteur et
ne publie aucun `cmd_vel` public.

Le HAL simulé reproduit les mêmes sémantiques observables, mais ses gains restent
des paramètres de simulation. Ils ne constituent pas la configuration du PID
réel.

**Raisons.** Les boucles critiques doivent rester déterministes et indépendantes
des latences Linux, DDS et CAN. Le swap de backend ne doit pas déplacer la
responsabilité temps réel ni exposer le détail de l'asservissement aux couches
hautes.

---

## ADR-016 — Cyclone DDS explicite pour les processus ROS du Pi

**Décision.** Les images de développement, CI et robot fixent
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. Tous les nœuds du Pi utilisent donc le
même middleware choisi, au lieu de dépendre du RMW par défaut de la distribution.
`CYCLONEDDS_URI` le restreint au loopback, avec une découverte unicast vers
localhost : le graphe n'est jamais annoncé sur le réseau du stand.

**Raisons.** Le graphe Galileo est local au Pi et composé de plusieurs processus
à latence courte. Les essais Fast DDS dans Docker Desktop ont produit des pauses
de transport supérieures aux budgets de sûreté ainsi que des terminaisons
instables de `ros_gz_bridge`. Cyclone DDS supprime aussi une source de variation
entre postes, CI et déploiement. Ce choix n'affecte ni le protocole CAN ni les
boucles temps réel du STM32.

**On reviendrait dessus si** des mesures reproductibles sur la cible Pi 5
montrent un autre RMW supérieur sur latence, jitter, mémoire et arrêt propre ; le
contrat ROS et les tests HAL restent inchangés.

---

## ADR-017 — ROS 2 Launch possède directement le serveur Gazebo

**Décision.** Le bringup résout puis lance directement `gz-sim-server` fourni
par `gz_sim_vendor`. Il n'utilise pas la commande enveloppe `gz sim`. Le client
graphique reste un processus distinct et optionnel.

**Raisons.** L'enveloppe Ruby `gz` crée un processus enfant que ROS 2 Launch ne
possède pas. Arrêter le launch pouvait donc tuer l'enveloppe tout en laissant le
serveur et son monde actifs, rendant le prochain bringup non reproductible. La
possession du vrai PID garantit la propagation des signaux et a été vérifiée sur
deux cycles d'acceptation consécutifs dans le même conteneur.

**Conséquence.** Le chemin interne du vendor est contrôlé au démarrage : une
mise à jour Gazebo incompatible échoue explicitement au lieu de retomber sur un
processus non supervisé. Cette résolution est confinée au bringup simulation et
n'affecte aucun contrat public ni l'image robot.

---

## ADR-018 — Le profil d'accostage de `Recalibrate` appartient au firmware

> Mis en œuvre sur le bus par ADR-053 : seul le budget d'approche y passe.

**Décision.** Le goal `Recalibrate` ne porte que le **bord visé**. La vitesse
d'approche, le seuil de détection de contact et le profil de décélération sont
possédés par le STM32G473 ; ils ne traversent pas le bus CAN.

**Contexte.** Le goal contenait un champ `approach_speed` hérité du premier jet
du contrat, alors qu'ADR-015 place « les boucles PID, la machine de mouvement, la
génération des pas » sur le G473 et interdit au Pi de fermer une boucle moteur.

**Raisons.**
- Le Pi ne dispose d'aucune information que le firmware n'a pas déjà : ni le
  courant moteur, ni les encodeurs, ni l'IMU ne remontent à cette cadence. Un
  réglage décidé en haut serait un réglage décidé à l'aveugle.
- Une primitive sans réglage est plus difficile à mal utiliser en match. Une
  vitesse d'accostage exposée à la couche stratégie finit par être « optimisée »
  la veille de la compétition, sur le paramètre le plus susceptible d'abîmer la
  mécanique ou de fausser le recalage.
- Le contrat reste identique pour les backends simulation et CAN : moins il
  transporte de détail d'asservissement, moins le swap peut mentir.

**Alternative rejetée.** *Conserver `approach_speed` comme paramètre de mission
(« accoste doucement »)* : défendable, mais il faudrait alors définir sa
sémantique exacte des deux côtés de la frontière et la tester, pour un besoin qui
n'est apparu dans aucun scénario. À rouvrir si un thème 2027 impose des
accostages de raideurs franchement différentes.

**Conséquence.** `Recalibrate.action` expose `wall` seul. Le firmware devra
documenter son profil d'accostage dans le catalogue CAN au moment de l'implémenter.

---

## ADR-019 — La simulation publie une odométrie qui dérive

**Décision.** `galileo_hal_sim` ne republie jamais la pose vérité terrain de
Gazebo. Il intègre ses **incréments** à travers un modèle d'erreur déterministe
(erreur d'échelle sur la distance, biais de gyroscope) et publie le résultat.
L'estimation démarre à l'origine de `odom` ; `map → odom` porte la pose de départ
configurée. La vérité terrain reste disponible sous `/sim/*` **uniquement** pour
les vérifications de test.

**Contexte.** Jusqu'ici la pose publique était exacte en permanence : le HAL
ancrait `map → odom` une fois puis recopiait la pose Gazebo.

**Raisons.**
- ADR-007 fait de « odométrie + recalage mur » **toute** la localisation. Sans
  dérive, `Recalibrate` n'a rien à corriger et ne peut pas être validée en
  simulation — la brique centrale de la localisation resterait non testée
  jusqu'au robot réel, ce que le sim-first devait précisément éviter.
- Navigation et stratégie seraient réglées contre un robot omniscient ; leurs
  tolérances seraient fausses et invalidées d'un coup en Phase 4.
- Les seuils de blocage sont calibrés sur la progression observée ; sans bruit,
  ils ne rencontrent jamais le cas réel où le bruit ressemble à du progrès.
- La dérive non corrigée est un défaut identifié de l'ancien robot
  (retour d’expérience de l’ancien dépôt). La reproduire en simulation est le seul moyen de la
  traiter avant la compétition plutôt que pendant.

**Déterministe, sans aléa.** Le modèle n'utilise aucun générateur pseudo-aléatoire :
une acceptation doit rester reproductible. Un bruit stochastique rendrait les
tests intermittents pour une valeur de vérification quasi nulle. La dérive avance
avec le **temps simulé** — c'est un processus du monde simulé — alors que les
échéances de sûreté restent en temps mural monotone.

**Alternative rejetée.** *Injecter le bruit dans Gazebo (plugin d'odométrie
bruité)* : le bruit vivrait dans le modèle du robot, donc dans un asset partagé
avec la description réelle, et ne serait pas rejouable indépendamment du
simulateur. Le garder sous la frontière HAL le confine au backend simulation.

**Conséquence.** Les valeurs de `hal_sim.yaml` sont provisoires et devront être
recalées sur les mesures du robot réel. Elles ne sont **pas** une spécification
du capteur : leur rôle est de forcer les couches hautes à tolérer l'erreur.

**Amendement (ADR-028).** Le profil par défaut est celui d'un robot étalonné
(0,5 %, 0,03 °/s). Le profil pessimiste d'origine (2 %, 0,11 °/s) reste dans
`odometry_stress.yaml`, activé par `odometry_stress:=true` : les acceptances qui
prouvent qu'un recalage corrige une dérive réelle le demandent explicitement.

---

## ADR-020 — Sémantique de contact du recalage mur

> Révisé par ADR-022 : les assertions de contact certain, de lecture TF et
> d’attente terminale non bornée ci-dessous décrivent la décision historique.


**Décision.** Un contact franc contre un bord de table fixe **deux degrés de
liberté et deux seulement** : la coordonnée **normale** au mur et le **cap**. La
coordonnée **tangentielle** n'est pas corrigée. La correction est écrite
**entièrement dans `map → odom`** ; `odom → base_footprint` n'est jamais
réécrit. Un accostage qui parcourt tout son budget sans rien toucher renvoie
`MotionOutcome.NO_CONTACT` et **ne corrige rien**.

**Contexte.** ADR-007 fait du recalage mur toute la correction de localisation,
ADR-018 réduit le goal au seul bord visé, et ADR-019 vient de rendre la dérive
observable. Il restait à définir ce qu'« un contact » signifie exactement, sans
quoi le backend simulation et le futur backend CAN pouvaient corriger deux
choses différentes.

**Ce que le contact établit.**

- **Normale.** Le robot s'arrête quand sa face avant touche le bord. La
  coordonnée de son point de référence vaut donc `bord ± bumper_offset`, où
  `bumper_offset` est une donnée mécanique de `robot.yaml`
  (`footprint.length_x / 2`).
- **Cap.** Un contact à plat aligne mécaniquement le robot sur le mur. Le cap
  vaut la normale sortante du bord visé. Mesuré en simulation : après contact,
  le cap réel s'écarte de la normale de **0,002 rad**, contre 0,05 rad d'erreur
  accumulée avant l'accostage.
- **Tangentielle.** Le mur n'en dit **rien**. Une routine qui veut borner les
  deux axes doit accoster **deux murs perpendiculaires** — c'est ce que fait
  l'acceptation de bout en bout.

**L'aire de jeu est la face interne des murs.** Les bordures Gazebo ont été
déplacées **à l'extérieur** de `[0, length_x] × [0, width_y]`. Sans cela, une
demi-épaisseur de bordure (10 mm) se serait glissée entre `field.yaml` et la
pose corrigée, c'est-à-dire exactement la dérive doc↔valeur que
les [conventions](../project/conventions.md) interdisent. `galileo_config` refuse en plus toute géométrie où le
châssis passerait **au-dessus** des bordures : le contact serait alors
mécaniquement impossible et chaque recalage échouerait silencieusement.

**Détection du contact = perte de progression.** La simulation ne dispose pas
plus de capteur de contact que le futur firmware : les deux constatent le
contact parce que le robot **cesse d'avancer alors qu'on le pousse**. Le
détecteur de blocage existant est donc réutilisé tel quel, avec une fenêtre et
un seuil propres à l'accostage.

**Le budget d'accostage est ce qui rend la primitive utilisable.** Le robot
commande la distance qu'il **croit** le séparer du mur, **plus une marge** — et
cette croyance est précisément ce qui a dérivé. Sans marge, un robot qui se
croit déjà arrivé n'avancerait pas. Symétriquement, un mur plus loin que le
budget de l'accostage fait **rejeter** le goal : une poussée à l'aveugle de deux
mètres à vitesse d'accostage traverse du terrain que le robot ne voit pas et
coûte un temps de match qu'il n'a pas.

**`NO_CONTACT` plutôt qu'un code existant.** `BLOCKED` dit l'inverse de ce qui
s'est passé (arrêt de progression) et `TIMEOUT` parle du temps, pas du mur. La
stratégie doit pouvoir distinguer « j'ai recalé » de « je n'ai pas trouvé le
mur, ma pose est toujours fausse » sans qu'un canal parallèle soit inventé plus
tard hors du contrat — même raisonnement que `PREEMPTED` (ADR-013). Le code est
**ajouté** à `MotionOutcome`, aucune valeur existante n'est renumérotée.

**Alternative rejetée.** *Corriger la pose complète au contact (les trois
degrés de liberté)* : plus simple à écrire, et faux. La coordonnée le long du
mur serait remplacée par une valeur inventée, donc un recalage pourrait
**dégrader** l'estimation. Le contrat vérifie au contraire qu'un recalage ne
laisse jamais l'estimation plus fausse qu'il ne l'a trouvée.

**Alternative rejetée.** *Détecter le contact par un capteur simulé dédié
(bumper Gazebo)* : plus direct en simulation, mais le vrai robot n'en a pas. Le
backend simulation aurait alors une capacité que le backend CAN devra imiter
sans l'avoir, ce qu'ADR-008 interdit précisément.

**Conséquence.** Le profil d'accostage vit dans `hal_sim.yaml`
(`recalibrate.*`), pas dans le goal (ADR-018). Le firmware G473 devra
documenter le sien dans le catalogue CAN et satisfaire le **même** test de
contrat.

---

## ADR-021 — `galileo_navigation` planifie, le HAL exécute

> Révisé par ADR-022 : les assertions de contact certain, de lecture TF et
> d’attente terminale non bornée ci-dessous décrivent la décision historique.
> Révisé par ADR-027 : le découpage d'une ligne droite en `GoToPose` successifs
> a été supprimé pour éviter les arrêts intermédiaires.


**Décision.** `galileo_navigation` transforme une pose cible en **liste de
waypoints** et les exécute **uniquement** via `GoToPose`. Il expose
`NavigateTo.action` sur `/navigation/navigate_to`, lit la pose publique par
**TF** (`map → base_footprint`) et ne connaît ni backend actif, ni topic
`/sim/*`, ni détail d'asservissement. Il **propage tel quel** le `MotionOutcome`
du HAL.

**Contexte.** La Phase 2 demande « pose cible → waypoints, ligne droite
d'abord ». Sans frontière explicite, cette couche devient vite l'endroit où
fuient les détails du backend, comme dans l'ancien repo.

**Raisons.**
- **Ligne droite d'abord, mais pas un stub.** La table est vide tant que
  `galileo_perception` n'existe pas (Phase 3) : un planificateur qui inventerait
  des contournements ne serait vérifiable par rien. Ce que le découpage en
  segments apporte est réel et mesurable : chaque waypoint relance le 3 temps,
  donc réaligne le cap, et l'erreur de cap cesse de se transformer en écart
  latéral sur toute la longueur d'une jambe.
- **Aucune traduction du résultat.** La stratégie doit distinguer un adversaire
  (`BLOCKED`, demain `PREEMPTED`) d'un `TIMEOUT`. Réécrire le code en un booléen
  « échec » détruirait l'information que le contrat a été conçu pour porter.
- **Délégation transactionnelle.** Une route ne se termine jamais avec un goal
  HAL encore actif. À l'annulation ou à l'expiration du délai navigation, elle
  annule le waypoint délégué et attend son état terminal avant de libérer le
  slot de route ; abandonner seulement la future locale laisserait le robot
  continuer après un résultat déjà rendu.
- **TF plutôt que `/odom`.** `map → base_footprint` est la pose publique
  composée ; s'abonner à `/odom` seul reviendrait à ignorer la correction que le
  recalage vient d'appliquer.

**Ce que cette couche ne fait pas.** Elle ne décide **pas** quand recaler.
Séquencer les recalages est un arbitrage de confiance de localisation : c'est
la responsabilité que la roadmap réserve à un futur `galileo_localization`, et
en attendant elle appartient à l'appelant (aujourd'hui l'acceptation, demain la
stratégie). Une couche qui recalerait « toute seule » rendrait le coût en temps
de match invisible à celui qui le paye.

**Alternative rejetée.** *Ne pas créer le paquet et laisser la stratégie
enchaîner des `GoToPose`* : cohérent tant que tout est en ligne droite, mais
l'évitement d'obstacle de la Phase 3 devrait alors se greffer dans le moteur BT,
c'est-à-dire dans la couche qu'ADR-006 veut pouvoir réécrire entièrement à la
sortie du règlement.

**Conséquence.** `galileo_localization` **reste non créé** : le HAL possède la
pose (ADR-012) et rien n'orchestre encore les recalages. Le paquet ne se
justifiera que le jour où il arbitrera vraiment.


---

## ADR-022 — Propriété bornée et localisation honnête (v0.2)

**Décision.** La route possède une lease de session HAL expirante, avec au plus
un renouvellement en attente. Toutes les opérations distantes ont une échéance.
Une issue ambiguë entraîne arrêt par expiration et récupération explicite ; une
future locale abandonnée n'est pas une preuve d'arrêt physique.

Les permissions de sources indépendantes se combinent par ET, expirent et ne
reprennent aucun mouvement interrompu. La commande privée du simulateur porte
sa propre expiration et sa séquence ; l'e-stop sérialise sa décision avec la
publication finale. L'intégration ignore les doublons et détecte un reset source.

**Localisation.** `LocalizationState` remplace la lecture du dernier TF dans la
navigation : pose, date source, correction, révision et session sont atomiques.
Le résultat d'un recalage fournit une barrière de révision que le consommateur
doit lui-même observer. Les horloges de mesure ROS et de sûreté monotone sont
séparées explicitement.

**Accostage.** Le matériel reste sans capteur de contact. Une poussée lente avec
surcourse dans une zone configurée autorise seulement `CONTACT_INFERRED`, après
vérification du résidu normal et du cap. Une obstruction trop précoce ou de
travers donne `CONTACT_UNCONFIRMED`. Recentrer la pose nominale ne réduit jamais
l'enveloppe d'erreur antérieure. Seule exception, à la fin d'une séquence de
départ réussie : voir ADR-028. L'hypothèse historique « tout blocage est le mur
et fixe exactement le cap » est abandonnée. Les tests de vérité terrain prouvent
le scénario simulé, pas l'identification d'un mur dans toutes les situations.

**Évolution.** Schémas de configuration v2, garde au sol et face de contact
explicites, namespace ROS et partition Gazebo paramétrables. Aucun paquet vide
n'est créé pour simuler la présence du CAN, de la perception ou de la stratégie.
Voir le [contrat HAL](../reference/hal-contract.md) pour le comportement courant
et [l’état du projet](../project/status.md) pour les garanties validées et les
limites restantes.

---

## ADR-023 — `MotionOutcome` réserve zéro : `UNKNOWN` n'est jamais un succès

**Décision.** `MotionOutcome.UNKNOWN = 0` ; toutes les autres constantes sont
décalées d'un rang. Aucun backend n'émet délibérément `UNKNOWN`. Tout
consommateur traite `UNKNOWN`, ainsi qu'un `SUCCEEDED` contredit par le statut
ROS du goal, comme un échec dont l'issue réelle est inconnue.

**Contexte.** `SUCCEEDED` valait zéro depuis la fondation. Un message ROS non
renseigné arrive à zéro : un résultat d'action livré vide — goal terminé par la
couche action sans que le backend ait écrit son verdict, processus qui meurt en
cours de route — se lisait donc « mouvement réussi ». `galileo_navigation`
enchaînait alors sur le waypoint suivant en se croyant arrivée.

**Raisons.**
- **La valeur par défaut doit être l'échec.** Sur un robot autonome, ce qu'un
  bug produit gratuitement ne doit jamais être ce qui autorise la suite de la
  mission.
- **Deux autorités, une seule vérité.** Le statut ROS du goal et le code métier
  décrivent le même événement. Quand ils se contredisent, aucun des deux n'est
  digne de confiance : la navigation rend `INTERNAL_ERROR`.
- **Gratuit maintenant, impossible plus tard.** Les quinze constantes sont
  référencées par symbole partout — aucun littéral numérique dans le dépôt — donc
  le décalage est mécanique tant qu'aucun firmware ne les grave. Après la
  Phase 4, le catalogue CAN et les cartes les porteraient.

**Alternative rejetée.** *Garder la numérotation et ne vérifier que le statut
ROS côté client* : cela répare le seul consommateur d'aujourd'hui et laisse le
piège armé pour la stratégie, les outils et le futur HIL, qui liront tous ce
même message. Le coût évité — un décalage de constantes — est très inférieur au
risque conservé.

**Conséquence.** Toute reconstruction doit repartir d'un workspace propre : un
`install/` périmé mélangé à un paquet neuf décoderait les verdicts décalés d'un
rang, sans erreur visible.

---

## ADR-024 — Le HAL publie ses serveurs d'action hors du chemin de l'odométrie

**Décision.** Les quatre serveurs d'action sont créés par un timer dédié, sur son
propre groupe de callbacks, et seulement une fois l'odométrie **fraîche**. Un
drapeau unique ne bascule qu'après la création des quatre, et c'est lui qui
autorise l'état `READY`.

**Contexte.** La création se faisait depuis `_on_raw_odom`. Elle bâtit une
douzaine d'entités RMW et prend plusieurs centaines de millisecondes ; comme
l'odométrie tourne sur un groupe mutuellement exclusif, l'ingestion restait gelée
pendant toute la durée. Le HAL annonçait `READY` avec une pose déjà plus vieille
que son propre budget de fraîcheur, puis rejetait le tout premier goal du client.
L'acceptation Gazebo l'a montré : « Motion action servers are READY », puis
« odometry age 0.311s exceeds 0.250s » trois millisecondes plus tard.

**Raisons.**
- **Une annonce de disponibilité ne doit pas consommer ce qu'elle annonce.** La
  construction ne peut plus affamer la mesure dont dépend l'admission.
- **`READY` est une promesse, pas une étape.** L'ancien état lisait
  `_goto_server is not None`, vrai dès le premier serveur créé : le HAL se
  déclarait prêt au milieu de sa propre construction. L'état intermédiaire est
  désormais `INITIALIZING`, qui est la vérité.

**Alternative rejetée.** *Allonger `safety.odom_stale_timeout` pour absorber la
durée de construction* : cela dégraderait en permanence la garantie de fraîcheur
du contrat pour contourner un problème de démarrage.

**Conséquence.** Un simulateur durablement plus lent que le budget de fraîcheur
n'annonce plus du tout ses actions au lieu de les annoncer puis de tout refuser ;
`HalStatus` distingue explicitement `INITIALIZING` de `DEGRADED`.


---

## ADR-025 — Séquence de départ : déclaration de pose et deux bords, orchestrées par `galileo_localization`

**Décision.** Le HAL expose un service `localization/initialize`
(`InitializePose`) : l'opérateur, ou une couche au-dessus, **déclare** la pose
table d'un robot posé à la main et l'enveloppe d'erreur qu'il garantit. Le paquet
`galileo_localization` est créé et sert l'action `localization/calibrate_start`
(`CalibrateStart`). Elle déclare la pose nominale de coin, accoste deux bords
perpendiculaires via `NavigateTo` et `Recalibrate`, **juge chaque contact**, puis
rejoint la pose de départ. Un contact que le HAL accepte mais que la séquence
contredit termine en `CALIBRATION_INCONSISTENT`.

**Contexte.** Au départ, le robot est posé à l'œil à quelques centimètres du
coin de table sud de sa couleur, face à la table, sans toucher les murs ; le bleu
est le miroir exact. Plaqué contre deux murs, il ne pourrait plus pivoter : sa
demi-diagonale (0,166 m) dépasse sa demi-largeur (0,11 m), et un robot
différentiel collé par le flanc ne peut que glisser le long du mur. La pose
nominale laisse donc le cercle de rotation entier sur la table, enveloppe
déclarée comprise. La salle du trône n'a qu'un vrai mur ; ses autres côtés sont
des lignes. Le HAL ne connaissait jusqu'ici que la pose de départ configurée au
lancement : un robot déplacé à la main ne pouvait pas être re-déclaré, donc
aucune séquence n'était relançable.

**Raisons.**
- **La déclaration est une primitive HAL, pas une estimation parallèle.** Elle
  réécrit `map → odom` comme un recalage (ADR-012) ; le HAL reste l'unique
  propriétaire de la pose. Sur le robot réel, elle deviendra une commande de
  réinitialisation de l'état du G473.
- **Une déclaration n'est pas une mesure.** L'enveloppe publiée devient
  exactement celle déclarée, et aucun contact n'est mémorisé. La séquence doit
  donc encore accoster.
- **Rejeter l'incohérent là où l'information existe.** Le HAL accepte tout arrêt
  plausible dans sa fenêtre de 0,18 m ; il ne sait pas d'où vient le robot. La
  séquence le sait : elle a déclaré l'enveloppe et l'a regardée grandir. Une
  correction qui en sort est un arrêt sur autre chose (PAMI, pierre), et une fois
  le cap fixé par un premier bord, le second ne peut plus corriger que la dérive.
  Croire un tel contact déplacerait la pose d'un coup ; s'arrêter et faire
  reposer le robot est l'issue honnête.
- **L'ordre limite la dérive.** Le dernier contact est le plus proche de la pose
  de départ : le cap final vient du trajet le plus court. Ce qui reste est
  l'erreur d'échelle sur la remontée depuis le bord sud, qu'aucun ordre ne
  supprime et que seule la calibration des roues d'odométrie réduira.
- **Le paquet orchestre, il n'estime pas.** C'est la condition fixée par ADR-021
  pour créer `galileo_localization` : il séquence des recalages et arbitre leur
  crédibilité, sans seconde estimation sur le Pi.

**Alternatives rejetées.**
- *Pose de coin comme `start_pose` au lancement* : la séquence ne serait correcte
  qu'une fois, juste après le démarrage, et jamais relançable.
- *Robot plaqué contre les deux murs du coin* : pose plus précise, mais il faudrait
  une primitive HAL de sortie en arc pour s'en dégager.
- *Faire juger la cohérence par le HAL* : il faudrait lui passer l'historique de
  la manœuvre, que le goal `Recalibrate` ne porte volontairement pas (ADR-018).
- *Réessayer automatiquement un contact incohérent* : ce qui a arrêté le robot
  est peut-être encore là. Le temps de préparation permet de reposer le robot.

**Relance.** Le goal dit d'où part le robot : `PLACED_AT_CORNER` déclare la pose
de coin, `KEEP_ESTIMATE` garde l'estimation courante pour relancer la séquence
après un succès sans le reposer. Zéro est réservé et refusé, comme pour
`MotionOutcome` (ADR-023) : un goal non renseigné ne doit ni déclarer une pose
de coin à un robot garé ailleurs, ni faire confiance à une estimation que
personne n'a garantie. En simulation, `placement:=corner` tire la pose
d'apparition dans l'enveloppe même que déclare la séquence.

**Conséquence.** `field.yaml` porte la salle du trône (`start_zone`), la pose
nominale de coin et la liste ordonnée des accostages (`start_calibration`) du
côté jaune ; le bleu est généré. Le chargement vérifie que l'empreinte **entière**
de départ tient dans la zone, que la pose de coin permet de pivoter et que les
deux bords sont perpendiculaires ; la séquence vérifie au démarrage que toute
l'enveloppe déclarée le permet aussi. Le coin est l'écurie jaune : les PAMI y
sont posés une fois la séquence partie. Le futur
HAL CAN devra servir `InitializePose` avec la même sémantique.

**Amendement (ADR-028).** Une fois garée, la séquence réussie redéclare la pose
courante avec l'enveloppe serrée `calibrated` de `start_calibration.yaml`.


---

## ADR-026 — Écran tactile opérateur : `galileo_hmi`, client des interfaces publiques

**Décision.** Le robot porte un écran tactile (~6 pouces) relié au Raspberry Pi 5
(DSI ou HDMI + USB tactile). Il est servi par le paquet `galileo_hmi` : une
application **Qt native** en Python (`python_qt_binding`, comme `rqt`), qui est
aussi un nœud ROS, `operator_screen`. Elle ne parle qu'aux interfaces publiques
et n'importe aucun paquet métier. La même application tourne dans une fenêtre sur
le PC contre la simulation, et en plein écran sur le Pi.

**Ce que l'écran fait (v1, sans `galileo_match`).**
- **État permanent** (bandeau) : état du HAL, e-stop, pose estimée et son
  incertitude, révision de correction.
- **Préparation** : choix de la couleur, puis lancement de la séquence de
  départ, « robot posé au coin » (`PLACED_AT_CORNER`). « Relancer sur
  place » (`KEEP_ESTIMATE`) n'est proposé qu'après une séquence de la session
  HAL courante qui a laissé la pose digne de confiance : succès, annulation,
  blocage, délai, arrêt ou autorité perdue. Jamais après un contact incohérent
  ou non confirmé, une absence de contact ou une pose périmée.
- **Séquence en cours** : étape et mur visé, bouton d'annulation.
- **Résultat** : succès, ou code d'échec traduit en consigne opérateur
  (« reposer le robot près du coin », « réarmer l'arrêt »…).
- **Arrêt logiciel** toujours visible (`emergency_stop`), avec réarmement.
- **Réinitialiser** : annule la séquence en cours, attend son arrêt et remet
  l'écran au départ. Il ne réarme jamais l'arrêt logiciel.
- **En simulation seulement**, changer d'équipe ou réinitialiser repose aussi le
  robot près du coin de la couleur et les pierres à leur place initiale, via le service privé `sim/place_robot` de
  `galileo_sim_operator` : les mains de l'opérateur dans Gazebo. Sur le robot
  réel, ce service n'existe pas et l'opérateur déplace le robot lui-même ;
  l'écran ne connaît pas Gazebo, il appelle le service seulement s'il répond.

**Ce que l'écran ne fait jamais.**
- **Pas de départ de match.** Le départ reste à la tirette : aucun bouton
  « GO ».
- **Pas d'arrêt d'urgence principal.** L'arrêt d'urgence reste matériel ; le
  bouton de l'écran s'ajoute à lui, il ne le remplace pas.
- **Pas d'état qui n'existe que dans l'écran.** La couleur choisie ne vit dans
  l'écran que tant que `galileo_match` n'existe pas ; elle passera ensuite à
  `galileo_match`, seule autorité, que l'écran ne fera que régler.
- **Pas de rôle de sûreté.** Le processus n'est pas critique : s'il plante, le
  robot, le HAL et le futur match continuent. Le bringup ne s'arrête pas pour
  lui.

**Cible future, avec `galileo_match`.** La machine à états du match vit dans
`galileo_match`, pas dans l'écran : initialisation → couleur choisie → recalé →
armé (tirette insérée) → match → fin et arrêt. L'écran l'affiche et en
déclenche les transitions de préparation. Une fois le robot armé, il passe en
**lecture seule** : le règlement interdit de toucher le robot après la
préparation.

**Raisons.**
- **Qt natif plutôt que page web** : moins de pièces (ni navigateur ni pont
  WebSocket), démarrage plus fiable sur le Pi, et `python_qt_binding` est déjà
  une dépendance ROS standard.
- **Écran relié au Pi plutôt que carte CAN dédiée** : rien de plus sur le bus,
  et l'interface est au même endroit que ROS.
- **Client des interfaces publiques** : l'écran se développe dès maintenant
  contre la simulation. Il ne crée aucun couplage : on peut le réécrire sans
  toucher au reste.
- **Logique séparée de l'affichage** : ce que l'écran permet dans chaque état
  (boutons actifs, textes, consignes) est une fonction pure, testée sans Qt ni
  ROS ; la couche Qt se contente d'afficher.

**Alternatives rejetées.**
- *Page web en mode kiosque + rosbridge* : plus facile à styliser et consultable
  depuis un téléphone, mais un navigateur et un pont de plus à démarrer et à
  maintenir sur le robot.
- *Mettre la machine à états du match dans l'écran* : un plantage de l'interface
  bloquerait le match.

**Conséquence.** L'image de développement installe `python_qt_binding`. Les
cibles tactiles font au moins 60 px et l'interface tient dans 800 × 480. Le
bringup simulation lance l'écran sur demande (`hmi:=true`), hors des processus
critiques ; le bringup robot le lancera en plein écran quand il existera.

**Amendement (septembre 2026) : écran ~7", préparation guidée par étapes.**
Tout ne tient plus lisiblement sur une seule vue de 800 × 480, et une pile de
pages avec accueil et retour laissait l'opérateur deviner l'ordre et l'endroit
où il se trouvait. L'écran suit donc la préparation **dans son ordre** : un rail
à gauche liste les étapes numérotées **1 Couleur, 2 Stratégie, 3 Recalage,
4 Match**, chacune avec un badge d'état (à faire, fait ✓, à revoir !) et un mot
sur elle (« Jaune », « demo », « Fait · ± 0,4 cm », « 1 point à régler »),
puis l'outil **Carte**, puis **ARRÊT**, toujours au même endroit. L'étape
affichée est surlignée ; toute page est à une touche, sans historique, et
chaque étape se termine par « Suivant : … → ». Le recalage vient **juste avant
d'armer**, parce que tout mouvement ensuite rouvre l'enveloppe (ADR-028).
Chaque page dit en une ligne à quoi elle sert et ne montre que les actions
possibles maintenant. La page Match liste ce qui empêche d'armer, puis le
bouton **Armer**. Une fois armé, l'écran est **forcé** sur Match, en lecture
seule, avec la carte et le temps restant, jusqu'au nouveau match, qui ramène à
l'étape 1. L'écran impose son **propre thème sombre** (style Fusion, palette et
feuille de style), si bien que le thème du bureau, clair ou sombre, ne peut
plus rendre un bouton illisible. L'état des étapes et la navigation sont des
logiques pures (`screen_model.py`, `pages.py`), testées sans Qt.

Sous les étapes, une entrée **Outils** mène à trois pages, chacune avec un
bouton retour « ← » vers les outils : **Carte** ; **Séquences**, qui joue une séquence du
thème choisi avec ses lieux (`strategy/run_sequence`, ADR-031) et l'arrête,
depuis « Tester une séquence » de l'étape Stratégie aussi ; **Actionneurs**,
qui montre chaque actionneur en direct (`actuators/state`), l'envoie à ses
positions nommées et l'ajuste pas à pas (0,01 ou 0,1, dans les bornes de
`robot.yaml`) pour trouver les valeurs à recopier à la main dans `robot.yaml`
(ADR-033). L'écran n'écrit jamais `robot.yaml`. Une séquence jouée déplace le
robot : l'étape Recalage repasse « à refaire » et propose « Relancer ici ».
Une seule chose bouge à la fois : pendant une séquence, ni recalage ni
changement de couleur ou de stratégie.

---

## ADR-027 — Ligne droite continue et vitesse à variation bornée

**Constat.** Le découpage à 0,6 m d'une seule ligne droite lançait plusieurs
`GoToPose` successifs. Chaque action freinait à son point terminal, publiait
zéro et attendait son résultat avant la suivante. Pour le trajet de
`(0,25 ; 1,0)` à `(1,2 ; 0,6)`, cela ajoutait un arrêt à `(0,725 ; 0,8)`.
Le renouvellement de lease ne change pas la génération d'autorité ; le
watchdog coupe après 150 ms sans commande encore valide.

**Décision.** Tant que le plan est une seule ligne droite, la navigation
envoie un `GoToPose` unique vers la pose finale. La translation du HAL corrige
le cap vers la cible à partir de chaque nouvelle pose. En simulation, les
vitesses linéaire et angulaire ont des variations bornées et une vitesse de
freinage bornée par la distance résiduelle. Le futur firmware moteur applique
les mêmes propriétés avec des limites mesurées sur le robot. Une annulation,
une perte d'autorité, un défaut ou un arrêt d'urgence coupent la commande
immédiatement ; la sûreté ne dépend jamais d'une rampe d'arrêt.

**Portée.** Le contrôleur en trois temps garde une rotation initiale et une
orientation finale. La ligne droite ne comporte plus de freinage puis relance
au milieu. Des parcours avec plusieurs points traversants nécessiteront une
action de suivi de trajectoire qui possède toute la route et gère sa vitesse
aux virages ; enchaîner des `GoToPose` y recréerait le même problème.

---

## ADR-028 — Enveloppe d'erreur resserrée : départ garanti et erreurs systématiques

**Décision.** Trois changements, qui amendent ADR-019, ADR-022 et ADR-025.
1. **La séquence de départ garantit la pose qu'elle a construite.** Une fois
   deux bords perpendiculaires accostés, chaque contact jugé cohérent avec
   l'enveloppe qu'il corrigeait, et le robot garé à la pose de départ, elle
   redéclare la pose courante au HAL (`InitializePose`) avec l'enveloppe
   `calibrated` (2 cm, 0,02 rad, provisoires).
2. **L'enveloppe du HAL simulation traite les erreurs du modèle comme
   systématiques.** L'échelle de roue et le biais du gyroscope sont constants
   pendant un match : leur effet dépend du déplacement plus que du chemin
   parcouru, et un aller-retour se compense en grande partie. La borne suit le
   déplacement D et le déplacement pondéré par le temps M depuis le dernier
   réglage de l'enveloppe, avec des termes du second ordre et de glissement le
   long du chemin. La borne historique, en longueur de chemin, reste calculée et
   la plus serrée des deux est publiée.
3. **La simulation représente par défaut un robot étalonné** (ADR-019 amendé).

**Contexte.** Après deux allers-retours sur la table, l'écran opérateur montrait
une enveloppe d'environ un demi-mètre alors que l'erreur réelle mesurée restait
de quelques centimètres. Deux causes : l'incertitude de cap déclarée au coin
(0,1 rad) ne diminuait jamais, puisqu'aucun contact sans capteur ne réduit
l'enveloppe (ADR-022), et chaque mètre s'additionnait comme si l'erreur allait
toujours dans le même sens. Une enveloppe aussi large n'informe plus personne.

**Raisons.**
- **Au départ, la séquence dispose de ce qui manque à un contact isolé.** Elle a
  déclaré une enveloppe, l'a vue grandir, et a vérifié que les deux corrections
  y tiennent. Un obstacle qui imiterait les deux bords à la fois, sur une table
  préparée par l'opérateur, dans l'enveloppe déclarée, est l'hypothèse qu'elle
  accepte. En match, un contact isolé reste régi par ADR-022.
- **Déclarer une fois garé, pas contre le mur.** Une déclaration efface le
  dernier contact, dont la navigation a besoin pour reculer droit avant de
  pivoter.
- **Une borne systématique reste une borne.** Sous le modèle d'erreur simulé,
  `test_uncertainty.py` vérifie à chaque pas que l'erreur réelle reste dans
  l'enveloppe, sur des allers-retours, des carrés, des parcours aléatoires avec
  arrêts, avec ou sans recentrage, et sur les profils étalonné et pessimiste.
  L'acceptance de la séquence de départ vérifie aussi, sur la vérité Gazebo, que
  l'enveloppe serrée contient l'erreur réelle.

**Alternatives rejetées.**
- *Réduire seulement la dérive* : l'incertitude de cap héritée du coin continue
  de dominer ; l'enveloppe ne perd qu'un tiers.
- *Réduire l'enveloppe à chaque contact en match* : un PAMI ou un robot adverse
  peuvent arrêter le robot ; c'est exactement ce qu'ADR-022 refuse.

**On reviendrait dessus si** un capteur de contact réel (micro-rupteurs de
pare-chocs) était ajouté : un contact confirmé pourrait alors réduire
l'enveloppe à tout moment du match. Le futur HAL CAN publiera la borne issue de
l'EKF du G473, pas ce modèle.

---

## ADR-029 — Cycle de match : `galileo_match`, source de permission et tirette HAL

**Décision.** `galileo_match` est la seule autorité du cycle de match, de la
couleur et du chrono. Il publie `match/state` (`MatchState`) et sert
`match/set_side` (`SetMatchSide`), `match/arm`, `match/disarm` et `match/reset`
(`std_srvs/Trigger`). Quatre états : `PREPARING` → `ARMED` → `RUNNING` →
`FINISHED`, avec retour de `ARMED` à `PREPARING` par désarmement et de
`FINISHED` à `PREPARING` par un nouveau match. Zéro est réservé (`UNKNOWN`).

- **L'arrêt passe par les permissions existantes.** Le match est la source
  `match` de `safety.required_permits` : il accorde le mouvement en
  `PREPARING` et `RUNNING`, le refuse en `ARMED` (règle H.1 : plus de
  mouvement jusqu'au départ) et en `FINISHED` (règle H.3).
- **La tirette est une entrée HAL.** Le HAL publie `match_io/start_cord`
  (`StartCord`), lue sur la carte match I/O en CAN, tenue en simulation par
  `sim/start_cord` (`SimSetStartCord`), les mains de l'opérateur. Zéro est
  réservé : une carte muette publie `UNKNOWN`, qui ne vaut jamais « tirée ».
- **Départ** sur le seul passage `INSERTED` → `REMOVED` observé en `ARMED`.
- **Armer** exige : HAL prêt, pas d'arrêt d'urgence, tirette insérée et
  fraîche, pose valide et enveloppe de position au plus
  `arming.max_position_bound` (3 cm provisoires). Seule une séquence de départ
  réussie serre l'enveloppe sous ce seuil (ADR-028) : le match sait que le
  robot est recalé sans connaître la séquence. Le cap n'est pas jugé, son
  enveloppe grandit pendant l'attente. `arm_blockers` dit à l'écran ce qui
  manque.
- **Arrêt d'urgence** : sans effet en `ARMED`, le règlement tolère le BAU en
  attendant le départ ; en `RUNNING`, il termine le match
  (`END_EMERGENCY_STOP`), comme un BAU pressé par l'arbitre.
- **Chrono en temps ROS** : en simulation, le robot joue 100 s simulées même
  sous le temps réel. La durée réglementaire (100 s, règle H.2) vit dans
  `field.yaml`.

**Raisons.**
- **Réutiliser l'inhibition du HAL** : elle est déjà expirante, par source et
  testée. Une interruption invalide la trajectoire ; un match qui plante voit
  ses accords expirer en moins d'une seconde et le robot s'arrête.
- **La couleur a une seule autorité.** L'écran la règle, le match la détient,
  la stratégie et la séquence de départ la lisent. L'interrupteur de couleur
  de la carte match I/O (`STATE_COLOR`) est retiré du catalogue CAN : deux
  sources pourraient se contredire.
- **Juger « recalé » sur l'état public** évite de coupler le match à la
  séquence de départ ou de lui faire orchestrer la préparation.

**Écran (ADR-026 précisé).** Il règle la couleur par le match, arme avec la
liste de ce qui bloque, affiche le temps restant et propose un nouveau match
en `FINISHED`. Il est en lecture seule en `ARMED` et `RUNNING`, sauf l'arrêt
logiciel. En simulation seulement, un bouton « Tirer la tirette » appelle
`sim/start_cord` quand ce service répond ; sur le robot il n'existe pas, et
aucun départ n'est jamais proposé à l'écran.

**Alternatives rejetées.**
- *Nouvelle primitive HAL de gel* : doublerait l'inhibition par permissions.
- *Chrono en temps monotone* : en simulation lente, le robot perdrait du temps
  de jeu que le vrai robot aurait.
- *Le match lance la séquence de départ* : plus explicite, mais le match
  deviendrait aussi l'orchestrateur de la préparation.

**Enveloppe de démarrage.** Le HAL démarre en croyant la pose de départ
configurée ; l'enveloppe qu'il publie alors vient du bringup
(`start_pose.position_bound`, `start_pose.heading_bound`). La simulation qui
pose le robot exactement à la pose de départ en répond (1 cm, 0,01 rad) ; une
pose à la main près du coin la laisse inconnue (diagonale de table, π) jusqu'à
la déclaration de la séquence. Sans cela, le match armerait un robot jamais
recalé, qui se croirait à 1 cm près ailleurs que là où il est.

**Hors périmètre.** Couper les actionneurs en fin de match (Phase 5) : le HAL
appliquera la même permission. Le HAL CAN devra publier `StartCord` avec la
même sémantique (Phase 4).

---

## ADR-030 — Moteur de stratégie v1 : `galileo_strategy`

**Décision.** `galileo_strategy` réalise ADR-006 : un nœud C++ qui joue un
arbre BehaviorTree.CPP (v4) choisi par thème, pendant le match seulement.

- **Un thème est un dossier** `themes/<thème>/` : `tree.xml` dit *quoi faire*,
  `points.yaml` dit *où*, côté jaune seulement. `galileo_config` génère le bleu
  avec `field.mirror` et ajoute `start`, la pose de départ de `field.yaml` ; le
  moteur reçoit les deux côtés déjà prêts. Aucune coordonnée dans l'XML.
- **Feuilles v1, génériques** : `NavigateTo(target)`, `Wait(seconds)`,
  `TimeRemainingAbove(seconds)`, `IsSide(side)`. Elles ne connaissent qu'une
  interface `Robot` ; le nœud ROS l'implémente, les tests la simulent.
- **Cycle** : l'arbre est créé au passage en `RUNNING`, avec la couleur du
  match, tické à 10 Hz sur le fil unique du nœud, et arrêté hors de `RUNNING`.
  Un arbre terminé avant la fin laisse le robot immobile jusqu'à la fin.
- **Échec explicite au démarrage** : un arbre mal formé ou un lieu inconnu
  arrête le bringup, jamais le robot en plein match.

**Raisons.**
- **La symétrie reste à un seul endroit.** Un moteur C++ ne peut pas appeler
  `galileo_config` ; lui faire recevoir des lieux déjà miroités évite une
  seconde implémentation.
- **Le thème 2027 se réécrit sans toucher au moteur** : un XML et un YAML, que
  des tests valident (chargement par le vrai moteur, lieux connus et sur la
  table).
- **Aucune responsabilité de sûreté** : le match fige le robot par sa
  permission (ADR-029), la navigation borne chaque route. Le moteur peut
  planter sans rien débloquer ; le bringup s'arrête pour le signaler.
- **`NavigateTo` échoue sur tout sauf un succès confirmé** (ADR-023) :
  blocage, refus, préemption future et résultat vide sont des échecs que
  l'arbre traite par ses replis. Dans l'arbre qu'écrit l'éditeur, chaque étape
  du tour est sous un `ForceSuccess` : une étape ratée (un adversaire sur le
  chemin) est sautée et le tour continue, au lieu de renvoyer le robot à la
  base dès le premier échec. Seule la marge de temps arrête le tour.

**Choix du thème à l'écran.** Le bringup fournit tous les thèmes installés ;
le moteur les valide tous au démarrage, publie `strategy/state`
(`StrategyState` : thèmes offerts, thème joué) et sert `strategy/select`
(`SelectStrategy`), accepté seulement en `PREPARING`, comme la couleur. Il
reste la seule autorité du thème ; `strategy_theme` ne fixe que le thème
initial. L'écran opérateur propose la liste et la fige une fois armé.
`StrategyState` porte aussi la géométrie du thème choisi : lieux jaunes et
bleus (miroir de `galileo_config`) et lieux visés par l'arbre dans l'ordre de
parcours. L'écran la superpose à sa carte sur demande, sans lire les fichiers
du thème (ADR-026).

**Reportés.** Recalage en match (réalisé par ADR-032 ; feuille `Recalibrate`, qui devra gérer sa
lease), actionneurs (réalisés par ADR-033), adversaires (réalisés par ADR-038). L'arbre de
démonstration n'a aucune action de jeu : un tour de trois lieux, puis retour
dans la salle du trône avant la fin (règle E.3).

## ADR-031 — Séquences : sous-arbres réutilisables, mis au point seuls

**Décision.** Une action de jeu qui revient (prendre des blocs, les déposer,
se recaler) s'écrit **une fois**, comme une *séquence* : un sous-arbre
BehaviorTree.CPP nommé, rangé dans `themes/<thème>/sequences/*.xml`.

- **Paramètres = lieux.** Une séquence déclare ses paramètres dans le
  `<TreeNodesModel>` standard (`<SubTree ID="…"><input_port name="place"/>`) et
  les lit en `{place}`. Chaque paramètre reçoit un lieu nommé du thème ; rien
  d'autre pour l'instant (pas de nombre saisi à l'écran).
- **`tree.xml` l'appelle** par `<SubTree ID="PickBlocks" place="stock_2"/>`.
- **Une séquence ne reprend pas ses échecs** : elle échoue dès qu'une feuille
  échoue, et `tree.xml` décide des replis. Les séquences restent simples et
  toutes les décisions de match restent lisibles au même endroit.
- **Validée au démarrage, comme l'arbre** (`Playbook`) : chaque séquence est
  construite seule, chaque paramètre remplacé par un lieu connu ; un lieu
  inconnu, un paramètre lu sans être déclaré, un paramètre que l'arbre
  n'envoie pas, deux séquences du même nom arrêtent le bringup. La route
  affichée à l'écran suit les lieux passés aux séquences.
- **Mise au point seule** : l'action `strategy/run_sequence` (`RunSequence`)
  joue une séquence du thème choisi avec ses lieux, **seulement en
  `PREPARING`**, avec la couleur du match ; le temps restant y vaut la durée
  entière du match. Le moteur répond toujours par un résultat : `REFUSED`
  (hors préparation, séquence ou lieu inconnu, paramètre manquant ou en trop,
  autre séquence en cours), `FAILED`, `CANCELED`, ou `INTERRUPTED` si le match
  quitte la préparation ; zéro réservé (ADR-023). Le thème ne change pas
  pendant qu'une séquence joue. `StrategyState` liste les séquences du thème
  et leurs paramètres pour l'écran.

**Raisons.**
- **Aucun concept nouveau dans le moteur** : BehaviorTree.CPP sait déjà
  appeler un sous-arbre avec des ports ; le format reste lisible par Groot2.
- **On teste une fois, on réutilise** : la même séquence tourne sur la table
  pendant la préparation et dans le match, avec les mêmes feuilles.
- **Pas de nouvelle autorité de mouvement** : une séquence jouée seule passe
  par les mêmes feuilles, donc par la navigation et la permission `match`
  (ADR-029) ; armer l'interrompt.

**Suite prévue.** Petits mouvements et recalage en match relayés par
`galileo_navigation`, seul détenteur de la lease (feuilles `Translate`,
`Rotate`, `Recalibrate` ; lieux de recalage portant leur mur, miroité par
`galileo_config`) ; actionneurs par nom et positions nommées de `robot.yaml`,
en boucle ouverte ou fermée, refusés armé et après la fin ; pages Séquences et
Actionneurs sur l'écran opérateur ; séquences dans l'éditeur.

**Amendement (septembre 2026) : séquences dans l'éditeur.**
`galileo_strategy_editor` écrit et appelle les séquences sans passer par
Groot2. Une séquence y est une **liste ordonnée d'actions** : aller à,
attendre, avancer ou reculer, tourner, se recaler, bouger un actionneur. Une
action peut se faire **en même temps que la précédente** : ces actions
s'écrivent sous un `Parallel` qui réussit quand toutes ont réussi et échoue dès
que l'une échoue. Chaque séquence a ses paramètres (des lieux, lus en
`{nom}`) et une description, écrite en commentaire. Elle est enregistrée dans
son propre fichier, `sequences/<nom_en_minuscules>.xml`.

- **Réécriture.** L'éditeur ne réécrit que les fichiers qui ont cette forme.
  Tout autre fichier, écrit à la main, reste tel quel : ses séquences restent
  appelables, avec une durée inconnue.
- **Appels depuis le plan.** Le plan de match appelle une séquence par
  `<SubTree ID="…" lieu="…"/>`, un lieu par paramètre.
- **Refus à l'enregistrement.** L'enregistrement refuse ce que le moteur
  refuserait au démarrage :
  - lieu, paramètre, actionneur ou position inconnus ;
  - recalage depuis un lieu sans mur ;
  - appel qui ne donne pas exactement les paramètres attendus.

  Il refuse aussi deux déplacements en même temps, car la navigation n'en tient
  qu'un et le second remplacerait le premier.
- **Durée estimée.** La barre de temps compte chaque action : trajets aux
  limites de vitesse, courses des actionneurs depuis leur position connue (tirée
  de `robot.yaml`), 3 s d'accostage par recalage. Des actions faites ensemble
  durent autant que la plus longue.
- **Fichiers du thème démo.** Ce sont les sorties de l'éditeur : les tests
  vérifient qu'il les relit et les réécrit à l'identique. Un fichier écrit par
  l'éditeur est donc un fichier que le moteur charge.

## ADR-032 — Petits mouvements et recalage en match pour les séquences

**Décision.** Trois feuilles de plus pour écrire des séquences (ADR-031) :
`Translate distance="…"`, `Rotate angle="…"` et `Recalibrate target="…"`.

- **Petits mouvements relayés par la navigation.** `navigation/translate`
  (`NavigateTranslate`) et `navigation/rotate` (`NavigateRotate`) passent par
  la même lease, la même admission (un mouvement à la fois, rien après une
  faute non réconciliée) et la même réconciliation que les routes. Une
  translation est refusée si son arrivée ne laisse plus pivoter le robot ; une
  rotation recule d'abord droit d'un mur qui vient d'être touché, comme une
  route. La stratégie ne voit jamais le HAL.
- **Angles écrits pour le jaune.** Les lieux arrivent miroités de
  `galileo_config` ; un angle relatif est la seule grandeur que le moteur
  miroite lui-même : le bleu, image par réflexion, tourne dans l'autre sens.
- **Lieux de recalage.** Un lieu de `points.yaml` peut porter `wall:
  north|south|east|west`, le bord à accoster depuis ce lieu. `galileo_config`
  miroite le bord avec le lieu (est ↔ ouest) et vérifie que le lieu est dans
  la plage d'accostage de `field.yaml`. Le moteur refuse au démarrage un
  `Recalibrate` depuis un lieu sans bord ; pour un paramètre de séquence, la
  vérification a lieu là où le lieu est donné (appel dans `tree.xml`, ou
  `run_sequence`).
- **Recalage orchestré par `galileo_localization`**, pas par la navigation :
  l'action `localization/recalibrate` (`RecalibrateAt`) rejoint le point
  d'approche par la navigation, accoste sous sa propre lease, puis **juge le
  contact avec la règle de la séquence de départ** (la correction doit tenir
  dans l'enveloppe publiée juste avant, plus les marges). En match, le cap a
  dérivé depuis le départ : c'est l'enveloppe de cap, pas l'accord entre deux
  bords, qui borne sa correction.
- **Un contact incohérent est annulé.** Le HAL a déjà appliqué la correction ;
  la localisation redéclare (`InitializePose`) la pose que l'ancienne
  correction donnerait maintenant, avec une enveloppe au moins aussi large que
  celles d'avant et d'après le contact, puis répond
  `CALIBRATION_INCONSISTENT`. L'arbre décide de la suite.

**Raisons.**
- **En match, un PAMI ou le robot adverse peuvent arrêter l'accostage.** Le
  HAL accepte tout arrêt plausible dans sa fenêtre (0,18 m en simulation) ;
  sans jugement, la suite du match partirait d'une pose fausse sans que
  personne ne le signale. ADR-021 interdit à la navigation de juger un
  recalage ; la localisation sait déjà le faire (ADR-025).
- **Annuler plutôt que signaler seulement** : la pose d'avant, avec une
  enveloppe élargie, reste vraie ; la pose corrigée à tort ne l'est pas.
- **Un seul client de mouvement pour la stratégie** : la navigation, qui
  possède déjà lease, bornes et réconciliation ; la localisation prend la
  lease comme pendant la séquence de départ, jamais en même temps.

**Limites connues.** Un contact annulé laisse le robot contre l'obstacle, sa
dernière position de contact oubliée par la redéclaration : la route suivante
pivote sans recul préalable. Un recalage en match ne resserre jamais
l'enveloppe (ADR-028) : avant d'armer, seule la séquence de départ le fait.

**Acceptation Gazebo.** La séquence `WallRecalibration` du thème towers accoste le bord
ouest, recule, fait demi-tour et rentre ; un mât posé à 2 cm du mur arrête un
accostage 10 cm trop tôt, le contact est jugé incohérent et l'estimation
restaurée reste à moins de 5 cm de la vérité.

## ADR-033 — Actionneurs nommés, en boucle ouverte ou fermée

**Décision.** Les actionneurs se déclarent dans `robot.yaml` et se pilotent par
leur nom, avec l'action `actuators/move` (`MoveActuator`) servie par le HAL.
Elle remplace `SetActuator`, réservé et jamais servi.

- **Déclaration.** Chaque actionneur a ses bornes (`min`, `max`, dans son
  unité : rad pour un servo, 0/1 pour une pompe), sa vitesse, sa position
  initiale et des **positions nommées** (`up`, `down`, `suction`…).
  `feedback: true` dit que la carte mesure la position (boucle fermée) et
  exige une `tolerance` ; `feedback: false` qu'on ne connaît que la commande
  (boucle ouverte). `galileo_config` valide et génère les paramètres pour le
  HAL et le moteur de stratégie.
- **Résultat honnête.** Boucle fermée : `REACHED` quand la mesure entre dans la
  tolérance, `BLOCKED` si elle n'y est pas après une fois et demie la course
  plus 0,5 s ; l'actionneur reste alors là où il est. Boucle ouverte :
  `COMMANDED` une fois la course écoulée, sans prétendre rien mesurer. Zéro
  reste réservé (ADR-023).
- **Même permission que le mouvement, sans lease.** Refusé quand le HAL
  n'accorde plus le mouvement (armé, match fini, arrêt d'urgence, ADR-029) ;
  interrompu (`INTERRUPTED`) si la permission tombe en route. Un actionneur
  bouge pendant que le robot roule : pas de lease. Un nouveau goal sur le même
  actionneur remplace le précédent (`PREEMPTED`).
- **Goal par position nommée ou par valeur.** Les arbres n'utilisent que les
  positions nommées ; une valeur brute, bornée par `min`/`max`, sert à régler
  les positions depuis l'écran (incrément suivant), valeurs recopiées ensuite
  à la main dans `robot.yaml`.
- **Feuille `MoveActuator actuator="…" position="…"`.** Succès sur `REACHED`
  ou `COMMANDED`, échec sinon ; stoppée, elle annule son seul actionneur. Elle
  laisse le mouvement tranquille : sous un `Parallel`, le robot roule et lève
  son bras en même temps. Actionneur et position sont des littéraux (un
  paramètre de séquence est un lieu, ADR-031), vérifiés au démarrage contre
  `robot.yaml`.
- **État publié.** Le HAL publie tous les actionneurs sur `actuators/state`
  (`ActuatorStates`) à 10 Hz : valeur mesurée ou commandée, et laquelle. Un
  topic muet veut dire carte ou HAL absents.
- **Simulation en état seulement.** Le nœud `sim_actuators` de
  `galileo_hal_sim` fait avancer chaque mécanisme à sa vitesse et lit la
  permission dans le `hal/status` du HAL (périmé au-delà de 0,5 s : refus).
  Rien n'est dessiné ni simulé physiquement dans Gazebo. Depuis ADR-034, la
  permission et les verdicts sont servis par `galileo_hal_core` ; le sim ne
  fournit que les mécanismes.
- **Réglage à l'écran.** La page Actionneurs de l'écran opérateur (ADR-026)
  envoie les positions nommées et ajuste pas à pas ; les valeurs trouvées se
  recopient à la main dans `robot.yaml`.

**Raisons.**
- **Le thème 2027 est inconnu** : des noms et des positions nommées suffisent
  à écrire des séquences maintenant ; les vrais mécanismes remplaceront les
  deux actionneurs **provisoires** (`arm`, servo mesuré ; `vacuum`, pompe
  sans capteur) sans toucher aux arbres qui gardent les mêmes noms.
- **Boucle fermée ou non n'est pas encore tranché** : le contrat couvre les
  deux, et le résultat dit lequel a été obtenu plutôt que de faire passer une
  commande pour une mesure.
- **Règles H.1 et fin de match** : un actionneur est un mouvement du robot ;
  réutiliser la permission du HAL évite une seconde autorité.
- **Une action plutôt qu'un service** : un mouvement prend du temps, se suit,
  s'annule et se remplace.

**Limites connues.** Interrompue, une commande en boucle ouverte déjà partie
est exécutée par la carte : seule une position mesurée peut être tenue. Couper
les actionneurs (pompe relâchée) en fin de match reste à la carte et au HAL
CAN. `SetLeds` reste réservé (ADR-013).

**Acceptation Gazebo.** Positions nommées atteintes (`REACHED`) et pompe
commandée (`COMMANDED`) ; valeur hors bornes, position ou actionneur inconnus
refusés ; un second goal préempte le premier ; arrêt d'urgence en route :
`INTERRUPTED`, puis refus ; armé : refus, désarmé : de nouveau permis ; la
séquence `TakeStone` du thème towers roule vers une carrière en levant le bras,
descend, aspire et remonte (d'abord `PickUp`, remplacée par le scénario de
l'ADR-040).

---

## ADR-034 — Un seul cœur de HAL, des backends qui ne sont que des cartes

**Décision.** Le contrat HAL est servi **une seule fois**, par
`galileo_hal_core` : serveurs d'action, lease et permissions, admission,
supervision d'un mouvement (annulation, e-stop, fraîcheur, échéance), pose
publique REP-105, statut, diagnostics, déclaration de pose, et
`actuators/move` avec ses verdicts. Un backend n'implémente que deux
frontières, taillées sur les cartes :

- `MotionBackend`, la carte moteurs : une estimation cohérente (pose locale,
  correction, révision, enveloppe, contact), un mouvement exécuté pas à pas
  jusqu'à son `Outcome`, une autorisation de rouler **expirante** (`grant`),
  une déclaration de pose, et ses propres limites d'admission (portée
  d'accostage, ADR-018) ;
- `Mechanisms`, la carte actionneurs : commander une cible, mesurer.

`galileo_hal_sim` émule ces cartes sur Gazebo ; `galileo_hal_can` les pilotera
en SocketCAN. Un faux backend en processus teste le cœur sans simulateur.

**Contexte.** `HalSim` (1 300 lignes) mêlait le contrat et Gazebo, et le nœud
des actionneurs simulés portait aussi la permission et les verdicts. Le HAL
CAN aurait dû tout recopier ou tout réécrire : deux comportements qui
divergent sans que rien ne le voie, précisément ce que la convention « une
implémentation, une seule » interdit.

**Raisons.**
- **Le contrat ne peut plus diverger entre sim et réel** : il n'existe qu'une
  fois. Les tests boîte noire vérifient ce qui reste propre à chaque carte.
- **La frontière est la spécification du catalogue CAN.** Ce qu'elle transporte
  (estimation datée et révisée, mouvement et issue, autorisation expirante,
  déclaration, cible et mesure d'actionneur) est ce que les trames devront
  porter ; le firmware sait ce qu'il doit fournir avant qu'on écrive une trame.
- **ADR-015 respecté** : `grant` porte une échéance monotone que la carte doit
  appliquer seule ; le Pi ne ferme aucune boucle, il autorise.
- **Un second backend, même factice, garde la frontière honnête** : si le cœur
  ne tournait que sur Gazebo, rien n'empêcherait une dépendance cachée à la
  simulation.

**Alternatives rejetées.**
- *Écrire `galileo_hal_can` en copiant `HalSim`* : rapide, puis deux contrats.
- *Une frontière au niveau vitesse (`cmd_vel` privé)* : contredit ADR-015,
  le PID trois temps et la détection de blocage vivent sur le G473.
- *Mettre tout l'accostage dans le cœur* : le profil appartient à la carte
  (ADR-018) ; le cœur ne vérifie que ce que la table configure (zone
  d'accostage, dégagement de rotation).

**Conséquences.** Le point d'entrée `wait_ready` vient de `galileo_hal_core`.
Les noms de nœuds, topics, paramètres et `hal_sim.yaml` sont inchangés. Une
nouvelle primitive de mouvement ajoute un type `Motion` au cœur et son
exécution dans **chaque** backend.

---

## ADR-035 — L'arbre sait pourquoi un mouvement a échoué

**Décision.** Chaque feuille de mouvement (`NavigateTo`, `Translate`,
`Rotate`, `Recalibrate`) et `MoveActuator` écrit en finissant, sur son port
de sortie `reason`, un mot parmi un vocabulaire court :

| Mot | Sens pour la stratégie | Codes lus |
|---|---|---|
| `none` | Réussi | `SUCCEEDED` confirmé par le statut ROS ; `REACHED`, `COMMANDED` |
| `blocked` | Quelque chose barre le chemin : attendre, réessayer ou aller ailleurs | `BLOCKED`, `PREEMPTED`, `CONTACT_UNCONFIRMED`, `CALIBRATION_INCONSISTENT` ; actionneur `BLOCKED` |
| `timeout` | Plus long que son budget | `TIMEOUT` |
| `refused` | N'a pas pu partir : lieu inconnu, serveur absent, goal rejeté, aucun trajet | `HAL_REJECTED`, `NO_ROUTE` (ADR-041), goal non envoyé ou rejeté ; actionneur `REFUSED` |
| `stopped` | Arrêté par le match, l'arrêt d'urgence ou un ordre plus récent | `CANCELED`, `ESTOPPED`, `AUTHORITY_LOST` ; actionneur `INTERRUPTED`, `PREEMPTED`, `CANCELED` |
| `lost` | Le robot n'est pas où il croit : se recaler d'abord | `NO_CONTACT` |
| `fault` | Quelque chose sous la stratégie a cassé | tout le reste, `UNKNOWN` d'abord, et un succès que le statut ROS contredit |

Sans remappage, le mot va dans l'entrée `{@failure}` du blackboard **racine** :
un échec dans une séquence (sous-arbre) atteint l'arbre qui l'appelle. La
condition `FailedBecause reason="blocked"` réussit si le dernier mouvement a
échoué pour cette raison ; elle échoue si rien n'a encore bougé ou si le
dernier mouvement a réussi. Une raison mal orthographiée arrête le chargement
de l'arbre, comme un lieu inconnu. Le nœud ROS journalise chaque échec avec
son mot et le détail du HAL.

**Raisons.**
- **L'arbre ne peut pas choisir sans cause** : attendre qu'un adversaire passe
  n'a de sens que pour `blocked` ; réessayer un lieu `refused` échouera encore.
- **Un vocabulaire de décision, pas de transport** : les 17 codes de
  `MotionOutcome` décrivent qui a échoué dans la pile ; un auteur de thème
  n'en exploite que quelques cas, et `ODOM_STALE` ou `TRANSPORT_LOST` ne
  changent pas sa décision. La table vit en un seul endroit
  (`galileo_strategy/failures.cpp`), testée code par code.
- **Une condition nommée plutôt qu'un script** : l'éditeur pourra l'écrire, et
  le chargement la vérifie ; une comparaison de chaînes dans un script BT se
  tromperait en silence.

**Alternatives rejetées.** *Exposer le code brut* : l'arbre dépendrait de la
numérotation de `MotionOutcome`. *Une feuille « réessayer si bloqué »* : fige
une seule politique, alors que `Fallback` + `FailedBecause` + `Wait` exprime
attendre, réessayer ou abandonner.

**Limite.** Levée par ADR-038 : un adversaire vu par le LiDAR arrête le robot
avant contact, avec `PREEMPTED`, lu `blocked` comme un blocage mécanique.

---

## ADR-036 — Des étapes qui décident, et une mémoire du match

**Décision.** Une étape du plan écrit par l'éditeur porte des **décisions**
facultatives, chacune rendue en BehaviorTree.CPP standard :

| Décision | XML écrit |
|---|---|
| ne commencer que s'il reste plus de X s | `TimeRemainingAbove` en tête d'une `Sequence` |
| ne jouer que si des drapeaux sont levés / baissés | `FlagIs flag="…" [value="false"]` en tête |
| bloquée : réessayer N fois (N ≤ 3) après W s | `Fallback` : l'action, puis N fois `Sequence(FailedBecause blocked, FlagIs…, Wait W, action)` |
| sinon, jouer une autre étape | dernier enfant du `Fallback`, dans `Sequence(FlagIs…, étape)` si l'étape a des drapeaux |
| en cas de réussite, lever / baisser des drapeaux | `SetFlag flag="…" [value="false"]` en fin de `Sequence` |

L'étape reste sous son `ForceSuccess` : ne pas jouer ou échouer quand même la
fait sauter, sans arrêter le tour (ADR-030). Une étape de remplacement ne
décide rien elle-même.

*Amendement (29 octobre 2026).* Chaque réessai et l'étape de remplacement
revérifient les drapeaux de l'étape : la première tentative a pu les changer
avant d'échouer. Dans le thème `walls`, `TakeStack` lève `stack_held` avant
d'allumer la première pompe et `BuildWall` le baisse dès le lâcher : le
drapeau suit les pompes, pas la réussite de l'étape. Une prise qui échoue
après l'aspiration (ascenseur resté en bas) laisse donc la pile tenue, qui
est posée au mur suivant au lieu d'être poussée dans une autre carrière. Un
arbre écrit avant, aux réessais sans ces gardes, reste lisible par le moteur
mais en lecture seule dans l'éditeur.

Le retour peut commencer par **un actionneur mis en place**, sous son propre
`ForceSuccess` entre le tour et `RetryUntilSuccessful` : il se joue quelle
que soit la fin du tour, marge de temps comprise, ce qu'aucune étape ne peut
faire. Le thème `walls` y lève l'ascenseur (ADR-044).

La **mémoire du match** est un jeu de drapeaux booléens nommés, sur le
blackboard **racine** (`flag_<nom>`) : `SetFlag` les écrit, `FlagIs` les lit,
un drapeau jamais levé vaut baissé. Une séquence lève un drapeau pour dire à
l'arbre ce qu'elle a accompli (`holding` après une prise). Au démarrage, lire
un drapeau que rien n'écrit (arbre ou séquence) arrête le bringup, comme un
lieu inconnu. L'éditeur relit exactement ce qu'il écrit ; toute autre forme
reste un arbre écrit à la main, retouché dans Groot2.

**Raisons.**
- **La stratégie doit choisir sans que l'équipe quitte l'éditeur** : sauter un
  stock déjà pris, changer d'ordre selon le temps restant, ne déposer que si
  l'on tient quelque chose, attendre qu'un adversaire passe. Chacun de ces
  choix est une décision par étape ; aucun ne demande un éditeur d'arbre
  général.
- **Des nœuds nommés plutôt que des scripts** : `FlagIs`, `SetFlag`,
  `FailedBecause` sont vérifiés au chargement ; une expression de script BT
  mal orthographiée échouerait en silence ou en plein match.
- **Des booléens suffisent** : ce qui est fait, ce que le robot tient. Un
  compteur (points, niveau) viendra s'il manque au thème 2027.

**Alternatives rejetées.** *Un `plan.yaml` source que l'éditeur compile en
XML* : deux sources de vérité pour un même arbre. *Des scripts BT
(`_skipIf`, `Script`)* : puissants mais invérifiables au démarrage, et
illisibles pour l'écran de l'éditeur. *Un nœud « réessayer si bloqué »* :
figerait une politique que `Fallback` + `FailedBecause` exprime déjà.

**Limites.** Les paramètres d'une séquence restent des lieux ; une valeur
numérique (niveau, nombre) passe aujourd'hui par une position nommée
d'actionneur ou une séquence dédiée. La barre de temps suppose que tout
réussit au premier essai. La route de l'écran opérateur montre une seule fois
un lieu réessayé.


---

## ADR-037 — Commandes de stratégie identifiées et arrêt confirmé

**Décision.** Chaque feuille de mouvement ou d'actionneur possède une opération
qui conserve son propre résultat et sa propre annulation. Le client C++ partage
un seul cycle de vie pour toutes les actions : envoi, acceptation, résultat,
annulation et confirmation terminale. Les budgets d'acceptation, de résultat et
d'arrêt utilisent l'horloge monotone et sont configurés dans `strategy.yaml`.

Une ressource est soit le déplacement du robot, soit un actionneur nommé. Deux
branches parallèles susceptibles de commander la même ressource sont refusées
au chargement du thème, y compris à travers les sous-arbres. Le client refuse
également une commande concurrente à l'exécution. Une commande suivant une
annulation peut attendre la confirmation terminale de sa devancière ; elle
n'est pas envoyée avant cette confirmation.

`RunSequence` attend la terminaison de ses enfants avant d'annoncer une
annulation ou une fin. Si le budget d'arrêt expire, il répond `FAILED` avec un
arrêt non confirmé ; la ressource reste indisponible. Une réponse tardive peut
réconcilier cet arrêt, mais ne réécrit jamais le verdict déjà communiqué. Une
acceptation tardive déclenche encore l'annulation du goal accepté. Sans réponse
terminale, il faut rétablir le transport et confirmer l'arrêt ou redémarrer la
pile ; relancer simplement une séquence ne libère pas la ressource.

**Raisons.** Un état global par actionneur confondait le résultat de deux
commandes. Une demande d'annulation acquittée ne prouve pas que le robot a fini
de s'arrêter. Les mêmes garanties doivent s'appliquer aux déplacements et aux
actionneurs, sans dépendre de l'ordre des callbacks ni d'une horloge simulée.

**Alternatives rejetées.** Remplacer silencieusement la commande précédente ;
libérer une ressource après un délai sans résultat terminal ; suivre chaque
transport avec une copie différente de la logique d'annulation.

**Éditeur et validation.** Le XML reste la source du comportement. L'éditeur
ne réécrit un arbre ou une séquence que si le document complet correspond à ce
que son modèle peut générer : éléments, attributs, ordre et commentaires
internes. Toute extension non représentée reste en lecture seule. Les anciens
arbres dont les échecs n'étaient pas ignorés ne sont pas migrés silencieusement.
Avant d'enregistrer, une copie temporaire du thème complet passe par le même
`Playbook` C++ que le robot (`strategy --validate-only`). Les vérifications Python
servent aux diagnostics immédiats ; le moteur décide de la validité finale,
y compris pour les XML conservés tels quels. Un refus ou une validation
indisponible laisse les fichiers sources inchangés.

---

## ADR-038 — Perception : la permission de rouler vers un obstacle

**Décision.** `galileo_perception` lit le `scan` public, l'odométrie et la pose
table, et fait deux choses :

- **publier `perception/obstacles`** (`Obstacles`) : les retours du dernier tour,
  sur la table seulement, groupés en obstacles (centre et rayon en repère
  table) ;
- **tenir la source de permission `perception`** du HAL (ADR-022). Elle est
  retirée tant que le robot **roule vers** un retour situé dans le couloir de
  son châssis, plus proche que sa distance d'arrêt
  `base + v × réaction + v² / (2 × décélération)` (`perception.yaml`), ou tourne
  sur place avec un retour dans son cercle balayé. Un robot à l'arrêt n'est
  jamais retenu : il peut toujours s'éloigner. Une fois retirée, la permission
  ne revient qu'une fois le robot arrêté.

Le HAL requiert désormais `match` **et** `perception`. Un mouvement que la
perception interrompt se termine `PREEMPTED` (`MotionAuthority.interrupted_by`),
propagé tel quel par la navigation et lu `blocked` par l'arbre (ADR-035) : les
décisions d'ADR-036 (réessayer après W s, sinon ailleurs) s'appliquent sans rien
de nouveau. La navigation attend au plus `admission_wait` (1 s) une autorité
refusée avant de répondre `HAL_REJECTED`, pour que l'étape qui suit une
préemption ne soit pas refusée pendant le freinage. Les actionneurs ignorent un
refus venu de la seule perception : elle garde la base, pas un mécanisme.

**Sûreté par défaut.** Scan plus vieux que 0,35 s, odométrie plus vieille que
0,25 s ou perception arrêtée (permission expirée en 0,4 s) : plus rien ne roule.
Les retours hors table ne comptent que si la pose est connue à 10 cm près ;
sinon tout ce que voit le LiDAR compte, public compris. Les points sont tenus
dans le repère `odom`, continu : un robot qui avance entre deux tours ne se
rapproche pas d'un obstacle figé à la distance du tour précédent.

**Simulation.** Le `gpu_lidar` de Gazebo suspend la physique pendant son rendu
logiciel (voir l'état du projet) : la perception ne pouvait pas rouler avec.
`galileo_sim_opponents` pose des adversaires (cylindres) dans Gazebo sur
`sim/opponents` (`PoseArray`) et **calcule** le `scan` par lancer de rayons
contre eux, depuis la vérité terrain et le montage de `robot.yaml`, avec le
bruit de la fiche technique. C'est le défaut (`lidar:=computed`) ;
`lidar:=rendered` garde le capteur rendu, qui voit tous les modèles.

**Raisons.**
- **La permission existait pour cela** (ADR-022) : un seul chemin d'arrêt, déjà
  borné, déjà testé, au lieu d'un canal de préemption parallèle.
- **Juger le mouvement réel, pas l'intention** : la vitesse mesurée dit où va
  le robot, quelle que soit la couche qui l'a commandé (navigation, séquence de
  départ, recalage).
- **Un résultat qui dit pourquoi** : `PREEMPTED` distingue « quelqu'un devant »
  d'un match fini ou d'un arrêt d'urgence (`AUTHORITY_LOST`, `stopped`).

**Alternatives rejetées.** *Arrêter dans la navigation* : la séquence de départ
et le recalage ne passent pas par elle. *Retirer la permission tant qu'un
obstacle est proche, même à l'arrêt* : le robot ne pourrait plus s'en éloigner.
*Transmettre au HAL la direction du mouvement demandé* : élargit le contrat
alors que la vitesse mesurée suffit. *Rendre le LiDAR plus rarement* : chaque
rendu gèle quand même la physique.

**Limites.** Un robot relancé vers un obstacle immobile repart, puis s'arrête
de nouveau un peu plus près, jamais en deçà d'environ `base_distance` : les
réessais de l'arbre sont bornés (ADR-036). Aucun contournement : la route reste
une ligne droite. Le scan calculé ne voit que les adversaires simulés, pas les
éléments de jeu ni les modèles posés par un test. Distance d'arrêt, latence du
pilote et freinage réels restent à mesurer sur le robot. Le bringup robot
devra lancer le pilote LiDAR et la perception.


## ADR-039 — Carte initiale du jeu dans la configuration, rendu partagé

**Décision.** La section `game_map` de `field.yaml` v3 décrit des zones peintes
(rectangles orientés, cercles, polygones) et l'implantation nominale des pierres.
Le modèle immuable de `galileo_config` développe la symétrie et valide formes,
sources, identifiants et absence de chevauchement physique initial. La salle du
trône réutilise `start_zone`. Les dimensions écrites priment sur le dessin de la
bêta ; tout relevé de grille ou hypothèse de placement est identifié comme tel.

**Affichage.** Un SVG métrique transparent produit sans ROS ni Qt par la
bibliothèque est rendu dans l'éditeur et l'écran opérateur. Les deux interfaces
partagent ainsi le tracé, sans importer l'autre paquet métier ni introduire un
nouveau nœud. Le plan initial de l'écran est optionnel et limité à la page Carte.

**Portée.** Un rôle de zone n'implique ni collision ni interdiction. Les pierres
sont des positions initiales, jamais des observations en match. Navigation,
collisions Gazebo et suivi des objets seront intégrés séparément sur cette base.

**Alternatives écartées.** Extraire les obstacles du JPEG confond marquages et
volumes physiques. Recopier des coordonnées dans chaque vue crée plusieurs
sources de vérité. Donner directement les poses réelles de Gazebo à la stratégie
rendrait la simulation plus informée que le robot. Créer un service ROS pour une
configuration immuable ajoute une dépendance d'exécution sans besoin actuel.

**Vérification et limites.** Voir la [référence de carte](../reference/field-map.md),
notamment les écarts texte/plan et les placements de pierres encore nominaux.

## ADR-040 — Les lieux d'un thème portent le nom des éléments de la carte

**Décision.** Un lieu de `points.yaml` qui sert un élément de `game_map` le
déclare par `at:` (nom côté jaune : `tower_south`, `quarry_center_south`…) et
porte son nom, seul ou suivi d'un suffixe (`wall_front_gate`). Le même nom
désigne l'élément miroité pour le bleu. `galileo_config` refuse au chargement
un élément inconnu de la carte ou un lieu qui n'en porte pas le nom : renommer
un élément de la carte casse visiblement les thèmes qui le servent au lieu de
les laisser dériver. Un simple point de passage reste libre et sans `at`.

**Éditeur.** Un lieu posé sur un élément en prend le nom et le lien (le plus
petit élément sous le point : la salle du trône plutôt que la cour). La colonne
« Élément de la carte » montre, change ou retire le lien, avec annulation.

**Portée.** Le lien nomme, il ne contraint pas la pose : l'approche dépend du
mécanisme, pas encore défini, et aucune portée n'est inventée. Il ne devient
pas un paramètre ROS : le moteur joue des lieux, comme avant. `points.yaml`
reste au schéma 2, le champ étant optionnel.

**Alternatives écartées.** Déduire l'élément du seul nom est ambigu
(`tower_south_front` serait aussi `tower_south` + suffixe). Nommer les lieux
comme les éléments sans lien vérifié reviendrait à une convention sans contrôle.
Rattacher la pose à l'élément par un décalage calculé exigerait un mécanisme
qui n'existe pas encore.

## ADR-041 — Les pierres initiales sont des obstacles, pour la navigation et Gazebo

**Décision.** Les empreintes des dix carrières de `game_map` (leurs trois
pierres avant le match, les deux moitiés de table) sont les obstacles de la
navigation. Le centre du robot en reste à au moins le rayon de pivotement de
l'empreinte (`robot.footprint_radius`) : le robot peut tourner à chaque
waypoint et translater entre eux, sans marge supplémentaire. La ligne droite
reste la route tant qu'elle est dégagée, puisque chaque waypoint est un arrêt.
Sinon, le plus court chemin passe par les sommets d'octogones tangents à cette
distance autour de chaque empreinte (graphe de visibilité, Dijkstra) ; chaque
coin regarde déjà le segment suivant. Une cible trop proche, ou sans chemin,
termine en `NO_ROUTE` (nouveau code de `MotionOutcome`, lu `refused` par la
stratégie) sans que rien ne bouge. Un robot déjà trop proche peut s'éloigner,
jamais se rapprocher ; une translation relayée suit la même règle.

**Même règle partout.** La géométrie et le planificateur vivent dans
`galileo_config` (`field_map`, `routes`), comme la géométrie de contact mur :
la navigation les exécute, l'éditeur de stratégie dessine et chronomètre
exactement les mêmes trajets, détours compris. `navigation_parameters` transmet
les rectangles. Le chargement d'un thème refuse un lieu où le robot ne pourrait
pas tourner sans toucher ces pierres ; l'éditeur le montre en rouge et refuse
de l'enregistrer, avant que la navigation ne le refuse en match.

**Simulation.** Le launch pose les 30 pierres de `initial_objects` dans le monde,
d'après le modèle `galileo_simulation/worlds/stone.sdf` : boîtes **dynamiques**
(un robot qui les heurte les pousse ou les renverse), empilées par trois, chacune
posée 0,5 mm **dans** ce qui la porte. Sous un pas physique de 20 ms, une boîte
posée au contact exact ou au-dessus tombe librement un pas entier (g dt² ≈ 4 mm)
avant que le contact ne soit vu : avec l'ancien jeu de 1 mm, une pile s'enfonçait
de 18 mm puis remontait d'environ 1 mm/s, et l'acceptation des actionneurs
mesurait parfois sa hauteur au milieu de cette remontée. Le léger recouvrement
donne le contact dès le premier pas ; la pile rejoint sa cote en quelques
secondes, 1,5 mm sous elle au pire. Masse (0,1 kg) et frottement (0,5) sont des
hypothèses signalées dans ce modèle, à remplacer par des mesures. Le scan
calculé (défaut) ne les contient pas. **Le LiDAR rendu voit leur sommet au
loin** : le robot est bien à plat et le plan à 335 mm, mais les rayons du
`gpu_lidar` de Gazebo (gz-rendering 10) pointent **vers le bas** de 0,29 à
0,43°, soit un demi-pas horizontal (0,36° pour 500 points). Mesuré avec des
boîtes de hauteur connue : posées au sol, une boîte de 330 mm est vue à 1 m
mais pas à 0,5 m ; suspendues, aucune boîte au-dessus du plan n'est vue, ni
une boîte qui le traverse de 330 à 530 mm à 1 m ; à 2 000 points, l'écart
disparaît presque. Le champ vertical y vaut bien zéro : l'unique rangée lit
l'image de profondeur rendue un demi-texel sous l'horizon. À 2 m, le rayon
passe ~13 mm sous le plan. C'est un artefact du rendu, pas du modèle du robot.
Avec le plan d'alors à 335 mm, il voyait le haut des piles (330 mm) : le LiDAR
est depuis monté dans le mât de balise, plan à 380 mm (ADR-043).
`stones:=false` laisse la table nue pour un contrôle du capteur seul.

**Portée et limites.** L'empreinte d'une carrière reste un obstacle tout le
match, même vidée : sans suivi des objets, rien n'indique qu'une pierre est
partie, ni où une pierre posée ou une tour construite se trouve. Les
constructions, la dépose et les pierres déplacées attendent ce suivi. Les
remparts, douves et zones peintes ne sont pas des obstacles. L'accostage d'un
bord n'est pas planifié, mais un lieu de recalage ou une étape de la séquence de
départ dont l'accostage (largeur du robot, jusqu'au bord) traverserait des
pierres est refusé au chargement ; les spans de `docking` restent larges.

**Alternatives écartées.** Une grille d'occupation ou Nav2 (écarté, ADR-003)
pour dix rectangles connus. Des obstacles statiques dans Gazebo : un robot mal
placé y « bloquerait » au lieu de renverser les pierres comme sur la vraie
table. Une marge de sécurité en plus du rayon de pivotement : les approches de
carrière n'ont que quelques centimètres, et le disque circonscrit est déjà
large de 5,6 cm par côté en translation.

*Amendement (30 octobre 2026).* Chaque point de passage est un arrêt complet
et une rotation sur place (ADR-004). Deux coins qui se suivent sont donc
remplacés par le seul point où se croisent la branche qui arrive au premier et
celle qui part du second, si ce point garde le rayon de pivotement, si les deux
branches gardent la bande de translation et si le détour n'excède pas
`MERGE_DETOUR` (0,3 m, environ un arrêt et une rotation, ADR-061). Mesuré dans
Gazebo sur le thème `castle`, du mur nord diagonal construit à la carrière sud
extérieure : 3 → 2 points de passage, 10,5 → 7,4 s. La précision visée à
chaque point de passage (ADR-052) n'a pas changé : un point intermédiaire
atteint seulement à sa tolérance demanderait un nouveau champ dans
`GoToPose` et le catalogue CAN.

## ADR-042 — La table crue par le robot, déduite de ses propres actions

**Contexte.** Une carrière vidée ne doit plus bloquer la navigation, une tour
construite doit la bloquer, et la stratégie doit savoir ce qu'elle a déjà fait.
Le robot n'a aucun capteur qui voie les pierres ; la simulation, elle, connaît
leur vraie position, qu'aucune couche au-dessus du HAL ne doit lire (ADR-019).

**Décision.** Un nouveau paquet `galileo_game` est la seule autorité de ce que
le robot **croit** : pierres sur chaque carrière, tour et mur de `game_map`, et
pierres en main. Il publie `game/state` (latched, `GameState`, formes de la
carte comprises) et sert `game/move_stones` (`MoveStones`). Le compte ne change
que lorsque la stratégie déclare une action réussie : feuilles `TakeStones` et
`PutStones`, placées dans les séquences après la prise ou la libération, sur un
lieu qui sert l'élément (`at:`, ADR-040) et dont `galileo_config` transmet le
nom développé de chaque couleur. Prendre ne se fait que sur une carrière,
poser que sur une tour ou un mur ; un compte négatif est refusé, et la feuille
échoue alors en `refused`. Le moteur refuse au chargement une feuille dont le
lieu ne sert pas un élément du bon rôle ; l'éditeur le signale aussi.

**Remise à zéro.** À l'armement, personne ne touche plus la table : elle
redevient l'implantation initiale, et ce que les séquences jouées en
préparation ont noté est oublié. Après la fin du match, plus rien n'est noté.

**Navigation.** Ses obstacles sont les éléments crus non vides, avec leurs
formes (rectangle d'une pile, cercle d'une tour) : une carrière vidée cesse
d'en être un, une tour construite le devient. Tant que `game/state` n'est pas
reçu, elle n'annonce pas ses actions. La règle de dégagement devient double :
rayon d'encombrement pour pivoter à un waypoint, demi-largeur plus une marge
(`route.passing_margin`, 2 cm) en translation. Sans cela, le robot ne rentrerait
plus par la porte du château, 300 mm entre deux tours construites.

**Carrières.** Les trois pierres d'une carrière sont une pile de pierres
couchées, 330 mm de haut, dont l'empreinte est celle d'une pierre (D.4 lu
avec le plan) ; la carte et Gazebo le représentent ainsi.

**Portée et limites.** Aucune mesure : une pierre prise par l'adversaire,
tombée ou mal saisie reste crue en place ; un robot bloqué par une pile
fantôme finira en `blocked`. Le suivi n'a pas de capacité par zone ni de règle
de construction : ce n'est pas un arbitre. L'éditeur chronomètre les trajets
autour des pierres initiales, sans simuler les constructions du plan.

**Alternatives écartées.** Lire les poses Gazebo : la simulation en saurait
plus que le robot réel. Garder cet état dans les drapeaux de la stratégie : la
navigation ne les voit pas. Le confier à `galileo_match` : il en deviendrait
un paquet-dieu, pour une remise à zéro qu'un abonnement suffit à suivre.

## ADR-043 — Un modèle du robot conforme au règlement, LiDAR dans le mât de balise

**Contexte.** Le plan du LiDAR à 335 mm ne passait que 5 mm au-dessus des piles
des carrières (330 mm). Le règlement général 1.3 fixe la hauteur du robot à
350 mm (F.3), mais en exclut le mât du support de balise et les capteurs qui y
sont intégrés ; ce mât porte un plateau à 430 ± 5 mm, a une section entre un
cercle de 70 mm et un carré de 100 mm, se tient à moins de 100 mm du centre du
robot, et ne peut être ouvert que sur moins de 20 mm pour un dispositif
tournant (F.6). Le bouton d'arrêt d'urgence, rouge, d'au moins 20 mm, peut
monter à 375 mm (F.3, F.4.c).

**Décision.** `robot.yaml` passe au schéma 3 : châssis haut de 350 mm, mât de
80 mm de section au centre avec son plateau à 430 mm, bouton d'arrêt de 40 mm
dont le sommet est à 375 mm, et le LiDAR qui tourne dans une fente de 18 mm du
mât, plan à **380 mm**. Ce plan passe 50 mm au-dessus des piles, murs et tours
(≤ 330 mm) et reste sous le plateau adverse, dans la bande 350–430 mm que le
règlement garde pleine. Une section `rules` porte les limites du règlement et
`galileo_config` refuse au chargement un robot qui ne les respecte pas
(périmètre de départ, hauteurs, bouton, mât, fente). L'URDF dessine le mât en
deux tronçons autour de la fente, et le bouton.

**Conséquences.** À 380 mm, le LiDAR ne voit de l'adversaire que son **mât** :
son corps s'étend dessous. La perception ajoute donc `guard.opponent_reach`
(0,20 m, provisoire : un robot au périmètre de départ maximal tient dans un
cercle de 0,19 m) à sa distance d'arrêt, à son couloir et à son cercle de
rotation. L'adversaire simulé a un corps de 350 mm et un mât de 430 mm ; le
LiDAR calculé coupe celui qu'atteint son plan. Les constructions hautes (porte
de 430 mm, Graal surélevé) restent visibles, dans les zones du château.

**Limites.** L'empreinte du châssis (250 × 220 mm, périmètre 0,94 m) reste
provisoire : le règlement autorise jusqu'à 1,2 m. Aucun mécanisme, ni la zone
d'autocollant de 100 × 70 mm, ni le périmètre déployé ne sont encore modélisés.
Un robot adverse très allongé, ou au mât décentré, peut dépasser la marge
`opponent_reach`, à revoir avec des mesures. Les PAMI, sous le plan, restent
invisibles au LiDAR.

## ADR-044 — Un préhenseur à ventouses sur ascenseur, qui prend une pile entière

> Révisé par ADR-059, puis rétabli par ADR-060 : une rangée de deux ventouses Ø35 par pierre, ascenseur borné par la pile.

**Contexte.** Une carrière est une pile de trois pierres couchées (ADR-042), et
un mur est exactement cela : trois pierres couchées empilées dans une zone de
mur (thème E.1). Les actionneurs `arm` et `vacuum` n'étaient que des états
provisoires. L'équipe retient le kit préhenseur pneumatique robot-maker 605 :
une pompe 5 V (50–80 kPa), une électrovanne 2/1 de mise à l'air, une ventouse
de 20 mm et un raccord en T, sans capteur de pression.

**Décision.** Le robot porte à l'avant une **plaque sur ascenseur** avec six
ventouses, trois rangées de deux, une rangée par pierre d'une pile. Chaque
rangée est un circuit du kit : une pompe et sa vanne pour deux ventouses en T.
Une ventouse hors de la pierre fait fuir sa rangée entière, jamais les deux
autres. Une carrière incomplète se prend donc encore, et une rangée peut
lâcher sa pierre seule. `robot.yaml` décrit ce préhenseur (`gripper`) et quatre
actionneurs (ADR-033). `lift` est mesuré, en mètres. `vacuum_low`,
`vacuum_middle` et `vacuum_high` sont en boucle ouverte, 0/1. La plaque est la
**tranche avant de l'empreinte** : sa face, où affleurent les lèvres des
ventouses, est la face de contact. L'accostage, le rayon de pivotement et la
salle du trône restent justes sans rien changer. L'empreinte passe à
250 × 300 mm, la largeur d'une pierre (320 mm) moins un porte-à-faux de 10 mm
de chaque côté. `galileo_config` refuse au chargement un préhenseur qui ne
sert pas une pile ou qui sort du règlement. Les deux ventouses d'une rangée
doivent tenir sur une pierre, face au milieu de sa pierre, sur la plaque. Il
faut une rangée par étage, un circuit 0/1 par rangée, un ascenseur mesuré qui
part du bas, et la plaque levée doit rester sous 350 mm (F.3). La course de
l'ascenseur est donc de **20 mm** : une pile portée (330 mm) ne peut monter
plus haut sans dépasser 350 mm. 15 mm suffisent à la décoller de la table.

**Approche au contact.** Un lieu doit garder le rayon de pivotement des
pierres (ADR-041) : la face s'arrête à 75 mm de la pile. `NavigateTranslate`
gagne `contact`, une approche **en avant et bornée** (`route.contact_reach`,
0,15 m) qui peut finir contre ce qui est devant. La feuille `Translate` la
demande par `contact="true"`. `TakeStack` avance de 0,11 m, soit 35 mm
au-delà de la face. Le contrôleur s'arrête à 15 mm près, et après un match
l'erreur de pose dépasse 25 mm : à 0,10 m, l'acceptation a vu une approche
finir avant la pile nord. On ne peut guère aller plus loin contre un bord :
le HAL refuse une arrivée commandée d'où il ne pourrait pas pivoter, soit à
moins de 0,195 m du bord, ce qui borne le dépassement à 40 mm. Une pile libre
est poussée d'autant. Contre un bord, la pile ne cède pas et le HAL
finit `BLOCKED`. La navigation le propage tel quel (ADR-021), et la séquence
lit ce `blocked` comme le contact cherché. L'éditeur en fait une action à part
entière, « Jusqu'au contact » : il la lit et l'écrit sous la forme de ce
`Fallback` (`Translate contact="true"`, sinon `FailedBecause reason="blocked"`).
Elle se joue seule, jamais en même temps qu'une autre action. Tout autre
`Fallback` reste une séquence écrite à la main.

**Thème `walls`.** Il remplace `towers`, que ce mécanisme ne peut plus jouer
car il ne dresse pas une pierre. Chaque aller-retour prend une carrière
entière (`TakeStack`) et la pose telle quelle sur une zone de mur
(`BuildWall`). Le mur diagonal sud part de la carrière extérieure sud. Le mur
avant part de la carrière intérieure sud, réessayée une fois, sinon de la
carrière centrale sud. Le mur nord part de la carrière extérieure nord s'il
reste 40 s. Le mur sud reste libre : il borde le coin de la séquence de départ,
à 75 mm de son accostage sud. Construit, il empêcherait de la rejouer tant que
la table crue n'est pas remise à zéro. Le retour à la salle du trône est gardé.
Il commence par lever l'ascenseur : la marge de temps peut couper une prise ou
une pose plaque en bas, rangées encore aspirantes sur une pile posée sur la
table ; pivoter la traînerait et finirait bloqué. Levée, la pile rentre
portée, la table crue la compte tenue ; mains vides, lever ne change rien.

**Simulation.** La carte actionneurs simulée publie où en est chaque mécanisme
sur `sim/actuators/<nom>`, ponté vers Gazebo. `lift_joint` suit sa position
(`JointPositionController`, en vitesse bornée par la limite du joint). Un
système Gazebo du dépôt, `galileo_simulation::Suction`, tient ce que les
ventouses d'une rangée touchent. Tant que sa pompe tourne, si **toutes** ses
ventouses sont posées sur une même boîte dynamique (lèvre à moins de
`cup_reach` de la face, disque entier sur la face), il crée un joint fixe. Il
le retire quand la pompe s'arrête. Les pierres suivent alors vraiment la plaque
: l'acceptation vérifie dans Gazebo qu'une pile se lève, puis qu'elle repose
dans la zone du mur une fois lâchée. `DetachableJoint` de Gazebo n'a pas été
retenu : il attache son enfant dès le démarrage et n'a pas d'option pour
démarrer détaché. Avec 30 pierres, toutes seraient soudées au robot au spawn.
La pose de coin de la séquence de départ passe de (0,22 ; 0,22) à
(0,25 ; 0,25). Le robot élargi y tourne sur 0,195 m, et le recul après
l'accostage sud doit finir à 0,245 m de chaque bord : rayon plus
`departure_clearance`.

**Limites.** Aucun capteur ne prouve la prise ni la libération : une commande
`COMMANDED` reste une commande. Une approche qui finit avant la pile est crue
prise ; seule l'acceptation, qui lit Gazebo, le voit. Un vacuostat par circuit la rendrait mesurable,
il faudrait alors une entrée analogique par rangée sur la G0B1. La pile
portée, qui dépasse de 110 mm devant la plaque, était ignorée de la
navigation ; ADR-047 la prend en compte. `blocked` ne distingue pas le contact d'un arrêt de la
perception devant un adversaire (ADR-038). `cup_reach` (10 mm), la masse du
préhenseur (0,3 kg) et l'ascenseur à servo mesuré sont des hypothèses. Les
pas d'ajustement de l'écran (0,01 et 0,1 unité) conviennent à des radians, pas
aux 20 mm de l'ascenseur.

**Alternatives écartées.** Un seul circuit pour les six ventouses : une
ventouse face au vide, dans une carrière entamée, ferait tout lâcher. Une pince
: elle ne tient pas trois pierres empilées, et elle s'ouvre plus large que la
pile. Lever plus haut pour empiler : impossible sous 350 mm avec une pile
entière. Une approche jusqu'au lieu seul : l'erreur de pose après navigation
(plusieurs centimètres) dépasse de loin la tolérance d'une ventouse.

## ADR-045 — Firmware carte moteurs : un cœur sans matériel, testé avant la carte

> Complété par ADR-046 : le mouvement en trois temps, la boucle de vitesse et l'EKF sont écrits.

**Contexte.** La carte moteurs G473 (ADR-002, ADR-015) part en fabrication
avant qu'aucun firmware n'ait tourné dessus. Tout ce qui peut être faux sans
la carte doit l'être sur PC, et le binaire réel doit avoir démarré au moins
une fois, même simulé.

**Décision.** `software/firmware/motors_g473/` sépare deux couches. `lib/core`
est du C11 pur : odométrie au cap gyro, client MKS SERVO42D, MPU6050 derrière
une interface I2C, lease de commande, self-test, console, trames diag. Il ne
voit aucun registre et se compile à l'identique sur PC et sur cible.
`lib/bsp` est le seul code qui appelle le HAL ST (STM32Cube HAL/LL, CMake,
versions figées). La géométrie odométrique est générée depuis `robot.yaml` à
la compilation. Trois niveaux de tests : GoogleTest sur PC (unitaires et
scénarios carte complète en boucle fermée, sous ASan/UBSan), et l'ELF réel
sous Renode avec des modèles du projet (RCC, ADC, TIM, FDCAN avec deux MKS
émulés, MPU6050). Toute consigne moteur est tenue par un **lease** : sans
renouvellement, la carte arrête les deux MKS. Tant que le catalogue CAN de la
Phase 4 n'existe pas, la carte publie seulement deux trames de bring-up au
fond de l'arbitrage, `0x7F0` (heartbeat 10 Hz) et `0x7F1` (pose 50 Hz).
Elles disparaîtront ou seront reprises par le catalogue.

**Limites.** Les modèles Renode sont écrits pour ce projet. Ils ne valident
ni l'électrique, ni les temps de bus, ni le sens réel des moteurs et des
codeuses : ces points restent au premier allumage (procédure dans le README
du firmware). Le PID 3 temps et l'EKF ne sont pas écrits. Les tests firmware
ne passent pas encore par la CI du dépôt.

**Alternatives écartées.** Code généré par CubeMX : régénération destructive,
logique mêlée au HAL, intestable sur PC. Zephyr : pas de gain pour une carte
mono-tâche à 1 kHz, et un portage G473 de plus à maintenir. Tests seulement sur
la carte : rien de vérifiable avant la fabrication. QEMU : aucune machine
STM32G4.

## ADR-046 — Mouvement et estimation sur la G473 : la loi du HAL simulé, un EKF qui ne corrige que le gyro

> Révisé par ADR-052 : la loi freine vers la cible, plus vers le bord de la tolérance.

**Contexte.** ADR-015 place le mouvement en trois temps, les boucles et l'EKF sur la carte
moteurs. Le HAL simulé a été accepté avec une loi de mouvement précise (ADR-027) ; le firmware
doit en garder les sémantiques. Côté estimation, le MPU6050 a une tolérance de sensibilité de
±3 % : sur un match, une erreur d'échelle non corrigée coûte plusieurs dizaines de degrés.

**Décision.**
- **Mouvement.** `motion.c` est le portage en C de `galileo_hal_sim/controller.py` : rotation,
  translation qui garde son cap initial, `goto` en trois temps avec cap recorrigé vers la cible,
  vitesse proportionnelle bornée par la vitesse de freinage, variations bornées, `BLOCKED` quand
  la distance restante ne diminue plus pendant la fenêtre, arrêt sans rampe. Ses tests portent
  ceux du HAL simulé. Les valeurs de départ sont celles de la simulation ; elles seront mesurées.
- **Boucle de vitesse.** `drive.c` convertit (v, ω) en vitesses de roues par la cinématique, et
  corrige par un PI sur v mesurée par les roues folles et ω mesurée par le gyro, avec
  intégration conditionnelle et saturation qui garde la courbure. Les SERVO42D ferment leur
  propre boucle de position : le PI ne rattrape que le contact au sol (rayon, glissement).
- **Estimation.** `odometry.c` est un EKF à 8 états : pose, biais et échelle du gyro, et trois
  erreurs d'étalonnage des roues folles (échelle commune, écart gauche/droite, entraxe). Le gyro
  reste la seule source du cap (ADR-005). Les codeuses n'observent que les erreurs du gyro : à
  l'arrêt (le gyro ne mesure que son biais), et en roulant par comparaison des incréments de cap
  sur 200 ms, rejetée par un test χ² si elle est incohérente (patinage, robot soulevé).
- **Repère table.** La pose table est une déclaration composée avec l'odométrie continue,
  comme dans le HAL simulé (ADR-012) ; la déclaration ne réécrit jamais l'odométrie.

**Écart assumé avec le HAL simulé.** Dans le firmware, la vitesse minimale borne aussi la vitesse
de freinage. Les SERVO42D ne prennent que des rpm entiers : sans ce plancher, la fin d'une
rotation passait sous 1 rpm, le robot s'arrêtait à un centième de radian de la tolérance et la
fenêtre de blocage concluait à un blocage. L'EKF tourne à 500 Hz, au rythme de l'IMU.

**Limites.** Les codeuses ne distinguent pas l'erreur d'échelle du gyro de l'erreur d'entraxe :
le gyro est appris à la précision de l'entraxe, pas mieux. Les erreurs systématiques sont
approchées : en Monte-Carlo, la covariance est un peu optimiste (NEES ≈ 1,3 sur le cap). Le
recalage contre un bord, l'enveloppe en repère table et le dialogue avec le Pi ne sont pas
écrits ; les mouvements se commandent depuis la console, sous lease.

**Alternatives écartées.** Corriger le cap directement par les codeuses (filtre complémentaire) :
un patinage passerait dans le cap, ce qu'ADR-005 refuse. Un EKF à 5 états (pose, biais,
échelle) : il traite les erreurs d'étalonnage des codeuses comme du bruit blanc, les moyenne et
devient nettement trop confiant (NEES ≈ 12 en Monte-Carlo). Une boucle de vitesse sans
feedforward : le PI porterait toute la commande et la réponse dépendrait de ses gains.

## ADR-047 — Ce que le robot porte : une empreinte et une allure publiées par le HAL

> Amendé par ADR-059 (cinq vannes, empreinte `reaching`), amendement annulé par ADR-060 : trois vannes de rangée, une empreinte chargée.

**Contexte.** Une pile tenue par le préhenseur dépasse de 110 mm devant la
plaque et mesure 320 mm de large (ADR-044). Le rayon de pivotement passait
de 0,195 m à 0,29 m sans que personne le sache : l'empreinte était un
paramètre figé au lancement, lu par le HAL, la navigation, la perception,
l'éditeur et la vérification des lieux. Au lieu `wall_south` du thème `test`,
à 0,24 m du bord ouest, la rotation finale balayait la pile dans la bordure.
Et trois pierres tenues chacune par deux ventouses se cisaillent à la
première accélération franche : en charge, il faut aussi rouler doucement.

**Décision.** Une seule notion, la **charge**, d'où découlent ensemble
l'encombrement et l'allure. Le HAL en est l'autorité, parce qu'il commande
les pompes : le robot **porte** dès qu'une rangée est commandée allumée, ou
relâche encore, quel que soit le nombre de pierres, et tant qu'aucun capteur
ne dit mieux (`measured` faux). Deux états seulement, `EMPTY` et `CARRYING` ;
zéro `UNKNOWN` réservé, compté comme porté, et `READY` attend que les pompes
soient entendues. Le HAL publie sur `robot/load` (`LoadState`, latched) l'état,
une révision, l'empreinte en `base_footprint` (`geometry_msgs/Polygon`) et les
plafonds `MotionLimits` (vitesses et accélérations linéaire et angulaire,
freinage compris), qui changent ensemble. Il republie l'empreinte en
`geometry_msgs/PolygonStamped` sur `robot/footprint`, la convention de ROS pour
une empreinte dynamique, que RViz affiche telle quelle.

- **Source unique.** `galileo_config` dérive les deux empreintes de ce qui
  existe : le châssis, et une pile en travers de la plaque (profondeur et
  longueur d'une pierre de `field.yaml`), jusqu'à `cup_reach` de la face.
  Un module pur, `galileo_config.body`, en tire le rayon de pivotement,
  l'avant, l'arrière et la demi-largeur pour tous. Seuls les plafonds sont
  nouveaux : `gripper.carrying` dans `robot.yaml`, hypothèses à mesurer.
- **HAL.** Une rotation n'est admise que si ce qu'elle **balaie réellement**
  reste sur la table : l'arc parcouru par chaque sommet de l'empreinte
  courante (`Footprint.swept`), pas le cercle entier. Un `GoToPose` est jugé
  sur ses trois phases (rotation vers la cible, translation, rotation finale
  depuis le cap d'arrivée). Une translation garde le rayon entier à
  l'arrivée, pour pouvoir repartir. `Recalibrate` est refusé en charge (la pile, pas la plaque, toucherait le
  bord). `MotionBackend` expose `nominal_limits` et reçoit
  `begin(motion, limits)` : le profil de la carte abaissé aux plafonds, jamais
  élevé (ADR-018 tient : le profil reste au firmware, le Pi ne pose que des
  plafonds). La carte simulée plafonne son contrôleur ; le G473 devra faire
  de même.
- **Un mouvement, un profil.** Les pompes ne basculent qu'à l'arrêt : une
  pompe attend au plus 0,5 s que la base s'arrête, puis est refusée. Une
  pompe allumée ne réussit qu'une fois `hal/status.load` à `CARRYING` : ce qui
  suit roule déjà prudemment. Une charge qui change pendant un mouvement
  l'arrête (`INTERNAL_ERROR`). `TakeStack` accoste donc avant d'aspirer.
- **Une charge qui s'établit.** Une rangée en route, vers allumée ou
  éteinte, laisse la charge **en cours** : un mouvement admis pendant ce
  temps attend, dans son propre délai et sans rien commander, que plus
  aucune pompe ne bouge, puis démarre sous la charge établie, à vide si
  elle a lâché (l'empreinte ne fait que rétrécir) ; toute autre bascule
  reste `INTERNAL_ERROR`. Une pompe en boucle ouverte dont le goal est
  annulé ou interrompu reste en mouvement jusqu'au bout de sa course, la
  carte exécutant la commande déjà partie, et `actuators/state` publie tout
  début ou fin de mouvement aussitôt, avant la réponse du goal. Cas d'usage :
  la garde de fin de match annule la relâche de `BuildWall` et lance aussitôt
  le retour au départ ; il partait chargé et finissait `fault` en route.
- **Consommateurs.** La navigation prend rayon et bande dans `robot/load`, et
  n'est prête qu'une fois la charge connue. La perception y lit le corps
  (la pile devient l'avant) et freine au plus au plafond d'accélération : sa
  distance d'arrêt s'allonge. L'écran dessine l'empreinte publiée. L'éditeur
  suit les pompes le long du plan pour tracer et chronométrer les trajets
  chargés. La navigation exige que l'empreinte tienne à la cible et que la
  rotation finale, depuis le cap de la dernière branche, ne balaie aucun
  bord ; sinon `NO_ROUTE`. Un lieu `at:` d'un mur ou d'une tour, où l'on
  arrive chargé et d'où l'on repart vide, est vérifié au chargement : pile
  sur la table au cap du lieu, rayon à vide sur la table, rayon chargé loin
  des pierres. Près d'un bord, le thème y arrive presque aligné depuis un lieu
  d'approche : `wall_south` (test) garde x = 0,24 m, atteint depuis
  `wall_south_approach` ; `wall_north` (walls) passe à x = 0,32 m.

**Limites.** La charge est déduite des commandes : une pompe allumée face au
vide fait rouler le robot chargé pour rien, une pierre restée collée après
une relâche ne se voit pas ; un vacuostat par rangée rendrait `measured` vrai
sans changer le contrat. La pile est supposée centrée sur la plaque. Dans
Gazebo, `Suction` soude les pierres : elles ne tombent jamais, la simulation
prouve que les plafonds sont tenus, pas qu'ils suffisent ; les valeurs se
mesurent sur le vrai préhenseur, en freinant de plus en plus fort jusqu'au
glissement d'une pile de trois. En simulation, un arrêt sur retrait de
permission reste celui de Gazebo (2 m/s²) ; le freinage plafonné est une
exigence du G473. La vérification des lieux chargés ne suit pas l'arbre :
elle suppose qu'on arrive chargé sur un mur ou une tour, et à vide ailleurs ;
la rotation finale n'est jugée qu'à l'exécution, et l'éditeur ne la signale
pas encore.

**Alternatives écartées.** Un rayon chargé permanent : le coin de départ, la
salle du trône et le recalage ne passeraient plus. Le `held` de
`galileo_game` : une croyance en retard sur les pompes, et le HAL, qui garde
les bords, ne peut lire une couche au-dessus de lui. Une vitesse ou une
empreinte dans chaque goal : chaque feuille devrait s'en souvenir, et le HAL
resterait aveugle. Des niveaux par nombre de pierres : rien ne les justifie
encore ; les consommateurs lisant des valeurs résolues, il suffira de les
ajouter dans `robot.yaml`. Un lien URDF de la charge : utile en 3D, inutile
pour planifier en 2D, et Gazebo porte déjà les pierres.

## ADR-048 — Catalogue CAN : un fichier YAML, lu par le Pi, compilé dans les firmwares

> Complété par ADR-050 : la carte moteurs parle le catalogue ; par ADR-051 :
> le Pi et le firmware tournent ensemble sur `vcan` ; par ADR-053 : le recalage.

**Contexte.** ADR-001 remplace micro-ROS par un pont SocketCAN et un catalogue
de trames, source unique du protocole. ADR-034 fixe ce que la frontière doit
transporter. Le firmware de la carte moteurs tourne (ADR-045, ADR-046) mais ne
parle au Pi que par deux trames de bring-up, et les exigences transactionnelles
du [catalogue](../reference/can-catalog.md) n'avaient pas encore de forme.

**Décision.**
- **Une source, deux codecs.** `galileo_can_catalog/config/catalog.yaml` décrit
  chaque trame. Le paquet le charge et le vérifie, puis encode et décode en
  Python à l'exécution : aucun code Python n'est généré. Pour les cartes,
  `can_catalog generate-c` écrit `can_catalog.h` et `can_catalog.c` au moment
  de la compilation du firmware, comme `robot_params.h` depuis `robot.yaml`,
  sans jamais les commiter. Les deux arrondissent de la même façon. Un test
  compile le C sous les options du firmware et le compare octet par octet au
  Python, dans la CI colcon.
- **Un paquet ROS, pas `software/firmware/can_catalog/`.** Ses tests passent
  ainsi dans la CI, `galileo_hal_can` en dépendra par son manifeste, et le
  firmware le lit par chemin relatif, comme `robot.yaml`.
- **Format fil.** CAN classique, identifiant 11 bits = classe << 8 | nœud << 4
  | index. Classes : `grant` 0, `command` 1, `reply` 2, `state` 3,
  `heartbeat` 6 ; l'arbitrage donne donc la même priorité aux mêmes rôles sur
  toutes les cartes. Nœud 0 réservé à une diffusion future, `0x7F0`-`0x7FF` aux
  diagnostics de bring-up. Little-endian, champs entiers alignés sur l'octet,
  valeur physique = entier × échelle. L'arrondi est déclaré par champ : une
  limite arrondit vers le bas, une borne d'erreur vers le haut. Zéro est
  réservé dans toute énumération et dans tout champ `nonzero` : l'émetteur ne
  l'écrit jamais, le récepteur refuse la trame (ADR-023).
- **Empreinte au lieu d'un numéro de version.** Un CRC-32 du contenu fil
  (identifiants, champs, échelles, arrondis, énumérations ; pas les
  descriptions) devient `CC_FINGERPRINT`. Le Pi l'envoie dans `link_open` ; la
  carte refuse un Pi construit sur un autre catalogue (`catalog_mismatch`) et
  publie la sienne dans `motors_identity`.
- **Lien.** `link_open(nonce)` → `link_ack(nonce, boot_id, verdict)` : la carte
  oublie tout mouvement et toute déclaration en cours. `boot_id`, tiré à
  chaque démarrage et répété par le heartbeat, rend un redémarrage visible.
- **Mouvement = `begin` + `grant`.** Cible et plafonds ne tiennent pas dans
  8 octets : `motion_caps` puis `motion_goto`, `motion_rotate` ou
  `motion_translate`, joints par `txn`. La première trame a l'identifiant le
  plus bas, pour gagner l'arbitrage si les deux attendent ensemble. Un `txn`
  répété est répondu à nouveau, jamais exécuté deux fois. `drive_grant(txn,
  allowed, duration)` porte `grant()` : une **durée** comptée à la réception,
  pas une échéance, car le Pi et la carte n'ont pas d'horloge commune. La carte
  s'arrête seule à l'expiration ; `allowed=false` arrête et oublie le
  mouvement. Il n'y a pas d'autre annulation : le cœur arrête toujours par
  `grant(allowed=false)`. `motion_status` part à chaque changement et à
  10 Hz : un résultat perdu se relit.
- **Déclaration.** `pose_bounds` puis `pose_declare`, joints par `req`,
  répondus par `pose_declared(req, verdict, revision)`.
- **Estimation cohérente.** Quatre trames à 50 Hz portent le même `stamp_ms`
  (pose continue, vitesses et révision, enveloppe, sigma). `correction`
  (révision, `map → odom`) part à chaque changement, avant les estimations
  qui la portent, puis à 2 Hz. Le Pi n'assemble une estimation qu'une fois
  les quatre trames et la correction de sa révision reçues (ADR-022).
  `stamp_ms` est l'horloge de la carte sur 16 bits, déroulée par `uptime_ms`
  du heartbeat ; le Pi la convertit en temps ROS, jamais l'inverse.
- **Ce que la carte sait d'elle-même.** Son profil nominal et ses tolérances
  d'arrivée arrivent dans `motors_profile` : `nominal_limits`,
  `distance_tolerance` et `angle_tolerance` ne sont pas recopiés côté Pi.
  Heartbeat à 10 Hz, identité et profil à 1 Hz, santé (autotest, batterie) à
  2 Hz.
- **Charge.** La carte moteurs prend 7,0 % du bus à 500 kbit/s, bourrage au
  pire ; un test garde ce chiffre sous 10 %.
- **Outil.** `ros2 run galileo_can_catalog can_catalog list | decode |
  generate-c` ; `decode` lit la sortie de `candump`, pour suivre une carte
  avec un adaptateur USB-CAN avant que le pont existe.

**Limites.** v0 ne couvre que la carte moteurs. Le recalage n'a pas de trames :
il faut d'abord décider, avec le firmware, qui calcule la correction de
contact, de la carte ou du Pi ; `last_contact_*` restent vides en attendant.
Les cartes actionneurs et match I/O, et l'arrêt diffusé de fin de match,
viendront avec elles. L'empreinte de configuration (`robot.yaml` compilé dans
le firmware) n'est pas encore échangée, et `firmware_build` reste à fournir
par le build. Ni le firmware ni `galileo_hal_can` n'utilisent encore le
catalogue : les trames `0x7F0`/`0x7F1` restent jusqu'à ce que le firmware y
passe. Les résolutions (1 mm, 0,1 mrad, 1 mm/s) et le débit sont provisoires.

**Alternatives écartées.** Un fichier DBC lu par `cantools` : format standard
et outils existants, mais il n'exprime ni le zéro réservé, ni l'arrondi
dirigé, ni les trames jointes, qu'il aurait fallu décrire à côté, donc dans
une seconde source. Un code Python généré : un second artefact à garder à
jour, alors que le chargeur fait déjà référence. Commiter le C généré : il
dériverait du YAML. Un numéro de version manuel : on oublie de l'incrémenter,
pas une empreinte. Une trame d'annulation : elle doublerait
`grant(allowed=false)`. Une horloge synchronisée entre le Pi et la carte :
inutile, une durée relative suffit au droit de rouler, et le Pi date les
mesures.

## ADR-049 — Backend CAN : SocketCAN sans dépendance, un HAL qui refuse de démarrer sans sa carte

**Contexte.** Le catalogue v0 (ADR-048) définit les trames de la carte moteurs.
Il restait à écrire le côté Pi, `galileo_hal_can`, sous `galileo_hal_core`
(ADR-034), avant que le firmware parle le catalogue.

**Décision.**
- **SocketCAN par la bibliothèque standard.** Le module `socket` de Python
  parle SocketCAN nativement. Le pont n'a besoin que de trames 11 bits : ni
  `python-can`, ni paquet de plus dans l'image. Un filtre noyau ne laisse
  passer que les classes émises par la carte moteurs.
- **Trois couches.** `transport` (le bus, remplaçable en test), `board`
  (l'état du protocole, sans ROS : lien, estimation, transactions,
  déclarations) et `backend` (`MotionBackend`, paramètres, supervision). La
  réception ne rappelle jamais le HAL : les défauts attendent dans une file
  que le backend vide sur le fil de l'exécuteur, si bien qu'une réception ne
  bloque jamais sur les verrous du HAL.
- **Le lien s'ouvre au démarrage, ou le HAL ne démarre pas.** `attach` envoie
  `link_open` jusqu'à `link_ack`, attend l'identité et le profil, puis déclare
  la pose de départ du bringup à la carte, comme le fait la simulation. Une
  carte muette, un autre catalogue ou une déclaration refusée arrêtent le
  processus avec une raison explicite, au lieu d'un HAL qui servirait un robot
  mort. Carte moteurs obligatoire, comme le veut le démarrage selon criticité.
- **Ce qui vient de la carte n'est pas recopié.** `nominal_limits` et les
  tolérances d'arrivée sont ceux de `motors_profile`. `hal_can.yaml` ne règle
  que la liaison : interface, délais, nombre d'envois, silence toléré, marge
  retirée du droit de rouler.
- **Défauts.** Un nouveau `boot_id`, un profil qui change ou une horloge carte
  qui recule exigent un redémarrage. Un silence de la carte au-delà de
  `heartbeat_timeout` est un défaut acquittable : la carte s'est déjà arrêtée
  seule, faute de droit de rouler.
- **Mouvements.** Un mouvement sans réponse est renvoyé sous le même `txn`,
  puis finit `TRANSPORT_LOST`. Un droit de rouler expiré sur la carte donne
  `TRANSPORT_LOST`, sauf quand la lease, une permission ou le budget de
  l'action bornait ce droit : la carte s'arrête alors `grant_margin` avant
  l'échéance et peut le dire avant que le HAL ne la voie passer ; c'est cette
  borne qui a fini le mouvement (`AUTHORITY_LOST`, `TIMEOUT`). Un refus ou une
  panne de la carte donne `INTERNAL_ERROR` avec sa cause. `Recalibrate` est refusé à l'admission tant que le catalogue n'a pas
  ses trames, et tout mouvement l'est quand le heartbeat signale un moteur
  hors ligne.

**Vérification.** Une fausse carte moteurs (`test/fake_board.py`) applique la
sémantique du catalogue comme le firmware doit le faire. Les tests font
tourner `HalNode` sur le backend CAN face à elle, sur un bus en mémoire. Le
transport est testé sur une interface `vcan` quand elle existe, et le HAL
complet a tourné sur `vcan0` face à la même fausse carte.

**Limites.** Pas encore de `Mechanisms` ni de tirette : aucune carte G0B1
n'existe. Le recalage attend ses trames. `galileo_robot_bringup` échoue
toujours, puisque le firmware ne parle pas encore le catalogue. La marge du
droit de rouler et les délais sont provisoires, à mesurer sur le robot. Les
horodatages s'appuient sur l'heure de réception en Python, pas sur
l'horodatage du noyau.

**Alternatives écartées.** `python-can` : une dépendance et un paquet de plus
pour des trames qu'un `socket` sait lire. Un HAL qui démarre sans carte et
attend qu'elle réponde : il annoncerait un état sans profil ni tolérances,
et `READY` ne voudrait plus rien dire. Recopier le profil de la carte dans
`hal_can.yaml` : deux sources du même profil. Bloquer la réception sur les
rappels du HAL : un défaut arrivant pendant une déclaration la ferait
attendre sur le verrou que la déclaration tient.

## ADR-050 — La carte moteurs parle le catalogue : un seul pilote, une enveloppe sur la carte

**Contexte.** Le catalogue v0 (ADR-048) et son côté Pi (ADR-049) sont écrits,
mais le firmware de la carte moteurs (ADR-045, ADR-046) ne parlait au bus robot
que par deux trames de bring-up, `0x7F0` et `0x7F1`. Le catalogue lui demande
en plus ce qu'il ne savait pas faire : une enveloppe d'erreur en repère table,
un identifiant de démarrage et la sémantique transactionnelle des mouvements
et des déclarations.

**Décision.**
- **Le codec est généré à la compilation.** Une commande CMake lance
  `galileo_can_catalog.cli generate-c` avec le paquet du dépôt dans
  `PYTHONPATH`, comme `robot_params.h` depuis `robot.yaml`. Le générateur
  ajoute les bornes physiques des champs à l'échelle (`CC_<TRAME>_<CHAMP>_MIN`
  et `_MAX`), pour que le firmware sature sans recopier une échelle.
- **Un module de protocole, la même machine de mouvement.** `app_link.c`, dans
  `lib/core`, tient le lien, le mouvement du Pi, les déclarations et
  l'estimation. Il démarre le même `motion.c` que la console, avec le profil
  de la carte abaissé par les plafonds (`motion_config_capped`). Un plafond
  ne relève jamais le profil.
- **Un mouvement accepté ne démarre qu'au premier droit de rouler.** Sans
  droit de rouler, la carte n'avance pas et ne compte donc pas de blocage.
  Faute de droit de rouler dans les 500 ms, le mouvement finit `stopped` /
  `expired`. Le droit de rouler renouvelle le même lease que la console
  (ADR-045) : son expiration arrête sans rampe.
- **Un seul pilote.** Une fois le lien ouvert, la console refuse `en`, `spd`,
  `goto`, `rot`, `tr`, `pose`, `zero` et ignore `alive`. Elle garde `stop`,
  `status`, `selftest` et `cal`. `stop` arrête aussi le mouvement du Pi, qui
  finit `stopped` / `revoked`. `link_open` arrête et oublie tout, mouvement de
  la console compris.
- **L'enveloppe est calculée sur la carte**, avec le modèle du HAL simulé
  (ADR-028) : erreur d'échelle des codeuses et biais du gyro, systématiques.
  S'y ajoute l'erreur d'échelle du gyro qui reste après l'apprentissage de
  l'EKF, bornée par radian tourné. Une rotation se mesure avec le gyro
  fautif : elle est divisée par (1 − g). Une déclaration du Pi fixe
  l'enveloppe à ses bornes. Avant toute déclaration, et après une déclaration
  faite à la console, elle vaut « n'importe où ».
- **Rien n'est écrêté, sauf les bornes.** Une borne au-delà de son champ
  sature à sa valeur maximale : elle dit encore « n'importe où ». Toute autre
  valeur hors de son champ est refusée par le codec : la trame n'est pas
  envoyée et le refus est compté. Le Pi voit alors une estimation manquante,
  jamais une estimation fausse. Les seules exceptions sont la tension et la
  température du diagnostic, qui saturent.
- **Une file d'émission de 32 trames** devant les trois places du FIFO FDCAN :
  une même milliseconde peut produire dix trames. Les trames partent dans
  l'ordre, si bien que la correction d'une nouvelle révision précède toujours
  les estimations qui la portent.
- **Identité.** `boot_id` est tiré par le générateur aléatoire matériel du
  G473, sur HSI48. S'il échoue, le firmware se rabat sur l'UID et la date de
  démarrage, et le signale sur la console. `firmware_build` reprend les
  32 premiers bits du commit.
- **Les trames de bring-up disparaissent.** La plage `0x7F0`-`0x7FF` reste
  réservée aux autres cartes. Le harnais Renode et le viewer lisent les trames
  du catalogue avec le paquet Python du Pi.

**Vérification.** Sur PC, la carte entière tourne en simulation face à un
faux Pi qui parle le codec généré : périodes, estimation en quatre trames,
lien et empreinte, `txn` et `req` répétés, droit de rouler (absent, pour un
autre `txn`, expiré, retiré), `busy`, blocage, moteurs perdus, déclarations,
enveloppe contre la vérité, console. Sous ASan et UBSan aussi. Sous Renode, le
binaire ARM ouvre le lien, accepte une déclaration, roule sous droit de rouler
et s'arrête seul à son expiration ; le viewer garde l'estimation à moins de
1 cm de la vérité en boucle fermée.

**Limites.** `galileo_hal_can` et le firmware n'ont pas encore tourné
ensemble : chacun est testé contre une imitation de l'autre. C'est l'objet du
firmware dans la simulation (Phase 4). Les constantes de l'enveloppe sont
provisoires. Sa borne d'échelle du gyro suppose l'échelle apprise : avant les
premiers tours, la tolérance du MPU6050 (3 %) n'est pas couverte. Les vitesses
de l'estimation sont des différences sur 20 ms. Le recalage n'a toujours pas
de trames.

**Alternatives écartées.** Garder `0x7F0`/`0x7F1` à côté du catalogue : deux
sources de la pose. Démarrer la machine de mouvement dès l'acceptation : la
fenêtre de blocage courrait sans droit de rouler. Écrêter les valeurs hors
champ : un sigma écrêté affirme une certitude que la carte n'a pas. Laisser la
console piloter avec le lien ouvert : deux autorités sur le même moteur.
Recopier les échelles du catalogue dans le firmware : une seconde source.
Calculer l'enveloppe sur le Pi : il ne voit pas les mesures, et le catalogue
la place sur la carte.

## ADR-051 — Le firmware dans la simulation : `lib/core` sur PC, le bus robot sur `vcan`

> Complété par ADR-053 : le contrat partagé passe en entier, recalage compris ;
> `run_motion_contract` a disparu.

**Contexte.** `galileo_hal_can` (ADR-049) et le firmware de la carte moteurs
(ADR-050) parlent le même catalogue, mais chacun n'a tourné que face à une
imitation de l'autre : `fake_board.py` côté Pi, un faux Pi en C++ et des
trames injectées sous Renode côté firmware. Une erreur commune aux deux
imitations, de lecture du catalogue ou de temps, ne se verrait qu'à la mise
sous tension. La roadmap (Phase 4) prévoyait de faire tourner le firmware dans
la simulation, sans dire avec quel robot.

**Décision.**
- **Le cœur du firmware, inchangé, sur PC.** `lib/core` est compilé pour
  l'hôte, comme pour les tests, et un exécutable Linux,
  `software/firmware/motors_g473/host/motors_host`, appelle `app_tick` toutes
  les millisecondes sur l'horloge monotone. `--rate` accélère ou ralentit le
  temps ; en retard de plus de 100 ms, la boucle se recale au lieu de
  rattraper, et compte un dépassement. `--boot-id` fixe l'identifiant de
  démarrage, sinon tiré au hasard à chaque lancement, comme le RNG de la carte.
- **Le BSP simulé est le modèle des tests de scénario.** `SimRobot`, le bus
  privé des deux MKS SERVO42D et le MPU6050 au niveau registres quittent
  `tests/support/` pour `host/model/`, bibliothèque `board_model` partagée par
  les tests et l'exécutable : un seul modèle. Le robot est **cinématique** : les
  vitesses des MKS font avancer une base différentielle (géométrie de
  `robot.yaml`), ses roues folles font tourner TIM2 et TIM4 avec leurs index,
  le gyro voit la vraie vitesse de lacet plus un biais de 0,4 °/s. Les
  vérifications matérielles du self-test (HSE, boucles CAN, VBAT) répondent
  « carte saine ».
- **Le bus robot est une interface SocketCAN.** Un socket brut sur `vcan0`
  (ou une vraie interface) : `galileo_hal_can` y parle par son transport
  réel, sans changement. Une trame refusée par l'interface est rendue au
  firmware comme un FIFO plein. Le socket est isolé du cœur, dont
  `can_frame.h` redéfinit `CAN_MAX_DLC`.
- **La console est l'entrée et la sortie standard.** Tout ce que le firmware
  imprime sur J4 sort sur stdout ; une ligne tapée va à sa CLI. Seule
  `host truth` est répondue par l'hôte : la pose vraie du robot simulé dans
  son repère d'odométrie. Elle ne passe jamais sur le bus.
- **D'abord le modèle cinématique, Gazebo plus tard.** Le modèle existe, il
  est validé face au firmware par les scénarios PC, déterministe et sans
  dépendance : il suffit à tester le protocole et ses temps, qui sont l'objet
  de cette étape. Brancher Gazebo (roues motrices commandées, roues folles et
  gyro lus) remplacera `host/model` par un client gz quand l'inertie, les
  contacts ou les pierres compteront. `galileo_hal_sim` et le bringup
  simulation restent tels quels.
- **Un test d'intégration côté Pi.** `galileo_hal_can/test/test_firmware_vcan.py`
  lance `motors_host` et un `HalNode` avec `CanBackend` sur SocketCAN :
  ouverture du lien et pose de départ, `GoToPose` en trois phases jusqu'au
  succès (pose estimée et pose vraie), droit de rouler qui expire quand le HAL
  ne le renouvelle plus, arrêt d'urgence, redémarrage de la carte reconnu à
  son nouveau `boot_id`. Il est sauté sans interface (`GALILEO_VCAN`, `vcan0`
  par défaut) ou sans exécutable (`GALILEO_MOTORS_HOST`, sinon
  `build/host/host/motors_host`). Le harnais du HAL est partagé avec les tests
  contre la fausse carte (`hal_harness.py`).
- **Le contrat partagé jusqu'au mur.** `galileo_hal_contract_tests` expose
  `run_motion_contract`, le contrat sans l'accostage ; `run_hal_contract` reste
  ce même contrat suivi du recalage. Le firmware passe le premier, comme
  `galileo_hal_sim` passe le second.

**Vérification.** Dans le conteneur ROS (OrbStack, arm64) avec `vcan0`, les
six tests passent ; les tests PC du firmware (179) et ceux de `galileo_hal_can`
et `galileo_hal_contract_tests` restent verts. Sans `vcan0`, les six tests sont
sautés avec leur raison. Le `GoToPose` de 0,36 m s'arrête dans la tolérance
annoncée par la carte (15 mm), et la pose vraie à moins de 2 cm au-delà.

**Limites.** Linux seulement (SocketCAN) ; un conteneur a besoin de
`NET_ADMIN` et d'un noyau qui a le module `vcan`. L'exécutable se compile
hors colcon, avec le firmware : la CI ne le lance pas encore. `vcan` n'a ni
débit, ni arbitrage, ni trame d'erreur : la charge et les temps du bus à
500 kbit/s ne sont pas validés. Le temps réel est celui d'un OS ordinaire.
Le modèle n'a ni inertie, ni bord de table, ni obstacle : un blocage n'est
pas testé par le bus. Le BSP réel n'est pas exercé : c'est le rôle de
Renode. Le recalage n'a pas de trames : le contrat s'arrête avant le mur. La
loi de mouvement freine vers le bord de sa tolérance : le robot s'arrête
systématiquement environ 15 mm avant sa cible, comme celle du HAL simulé.

**Alternatives écartées.** Gazebo d'abord : il ajoute un simulateur et son
facteur temps réel à un test de protocole, sans rien vérifier de plus sur le
fil. Le binaire ARM sous Renode branché sur `vcan` : il exercerait le BSP
réel, mais lourd à lancer dans le conteneur ROS et lent ; Renode reste le
banc du binaire. Un modèle Python de la carte : une imitation de plus. Un
socket TCP ou le bus virtuel de python-can : le HAL ne passerait pas par son
vrai transport, et ADR-049 écarte python-can. Lancer `motors_host` depuis
colcon : le firmware reste hors du workspace ROS.

## ADR-052 — La loi de mouvement vise la cible ; la tolérance ne juge que l'arrivée

**Contexte.** La loi du HAL simulé, portée telle quelle dans le firmware (ADR-027,
ADR-046), freinait vers le bord de la tolérance : vitesse de freinage
`sqrt(2a (d − tolérance))`, succès dès que le reste passe sous la tolérance. Le
robot s'arrêtait donc toujours au bord : face au firmware sur `vcan` (ADR-051),
un `GoToPose` de 0,36 m finissait 15 mm avant sa cible, et la rotation finale à
0,02 rad de son cap. La tolérance, censée borner l'erreur, devenait un biais
systématique, dans le même sens à chaque mouvement.

**Décision.** Même changement dans `galileo_hal_sim/controller.py` et dans
`motion.c`, qui gardent la même loi :
- **Chaque phase vise sa cible.** Vitesse de freinage `sqrt(2a d)`.
- **La tolérance dit s'il y a quelque chose à faire.** Une phase qui commence
  dans sa tolérance ne bouge pas, comme avant.
- **Une phase qui bouge s'arrête quand continuer laisserait plus d'erreur que
  s'arrêter** : quand le reste passe sous la moitié de ce que la dernière vitesse
  couvre en une période. Sans paramètre nouveau.
- **Dépasser la cible dans la tolérance est une arrivée.** Une rotation dont
  l'erreur change de signe ne revient pas en arrière ; un robot plus lent à
  s'arrêter que commandé n'oscille pas.
- **Un blocage dans la tolérance est une arrivée.** Des roues qui ne tournent plus
  pour le dernier millimètre ne font pas un `BLOCKED`.
- **Le dernier tronçon d'un `goto` est droit.** Sous la tolérance de distance, le
  robot ne vise plus un point à quelques millimètres, ce qui ferait tourner son
  cap : il va tout droit jusqu'au pied de la cible sur son cap. Poussé hors de la
  tolérance, il vise de nouveau.

**Vérification.** Firmware : translation de 0,5 m à moins de 1 mm, rotation de
1 rad à moins de 2 mrad, `goto` à moins de 2 mm et 2 mrad sur l'unicycle ; en
boucle fermée sur la carte simulée, `goto` à moins de 1 cm et 0,5° de la vérité.
Sur `vcan`, le même `GoToPose` de 0,36 m finit à 1 mm et 1,5 mrad de sa cible
(contre 15 mm et 20 mrad). Mêmes tests côté simulation.

**Limites.** Un robot réel plus lent à s'arrêter que commandé dépasse d'autant : la
règle du dépassement l'empêche d'osciller, rien ne le ramène. Les tolérances
gardent leur rôle d'admission et de verdict ; leurs valeurs restent provisoires.

**Alternatives écartées.** Garder la loi et réduire les tolérances : l'arrêt reste
au bord, seulement plus près, et une tolérance trop fine se lit en `BLOCKED`.
Viser la cible et conclure dès la tolérance : l'arrêt reste au bord. Un seuil
d'arrivée configurable : une constante de plus, que la vitesse donne déjà.

*Amendement (26 décembre 2026).* La vitesse de freinage tient compte de la période :
`√((a·dt/2)² + 2·a·d) − a·dt/2`, la plus grande dont on s'arrête sur la cible en baissant
de `a·dt` par période. `√(2·a·d)` suppose un temps continu ; freiné à la limite `a`, le
robot arrivait sur sa cible encore à 0,1 m/s (0,5 rad/s en rotation). Cela ne se voyait
pas tant que le terme `k_lin · d` finissait le freinage ; avec `k_lin` = 3 (ADR-061) et
`v_max` = 1 m/s, le freinage reste à la limite jusqu'au bout. Un `goto` roulait alors
pendant sa rotation finale : 7 mm après 0,63 m, 10 mm après 1,2 m ; 0,4 mm au plus
désormais, pour 0,1 s de plus par mouvement, le temps de finir de freiner.

## ADR-053 — Le recalage sur le catalogue CAN : la carte juge le contact

**Contexte.** Le catalogue v0 (ADR-048) n'avait pas de trames de recalage :
`galileo_hal_can` refusait `Recalibrate` et le contrat partagé s'arrêtait avant le
mur (ADR-051). Il fallait décider qui calcule la correction de contact : la carte,
à partir d'une géométrie de contact envoyée par le Pi, ou le Pi, à partir d'un
arrêt sur blocage rapporté par la carte.

**Décision.**
- **La carte juge et corrige.** Elle tient déjà la correction `map → odom`, la
  révision et l'enveloppe (ADR-012, ADR-050) ; une correction calculée sur le Pi
  ferait deux autorités sur la pose. Le Pi n'envoie que la géométrie du contact.
- **`motion_dock`**, une commande complétée par `motion_caps` comme les autres
  mouvements : direction de poussée (`x_negative`, `x_positive`, `y_negative`,
  `y_positive`, qui donne le cap au contact sans que la carte connaisse la
  table), coordonnée du point de référence au contact, zone libre le long du
  bord (bornes arrondies vers l'intérieur).
- **Le profil d'accostage reste sur la carte** (ADR-018) : vitesse 0,12 m/s,
  fenêtre de contact 400 ms, progression 4 mm, marge 0,2 m, budget 0,5 m,
  plausibilité 0,18 m et 0,15 rad, les valeurs de la simulation (provisoires).
  Seul le budget passe sur le bus, dans `motors_docking` (1 Hz et après
  `link_ack`), pour que le HAL refuse un accostage hors de portée avant de
  l'accepter. La carte le refuse aussi (`out_of_reach`).
- **Même jugement que le HAL simulé** (`dock.c`, portage de
  `recalibration.py`) : face au bord, poussée sur la distance crue plus la marge
  avec une fenêtre de blocage courte, un blocage dans la zone, près de la
  coordonnée et du cap est `inferred` ; ailleurs `unconfirmed` ; budget
  parcouru `no_contact`. Seul `inferred` corrige : coordonnée normale et cap,
  jamais la tangentielle (ADR-020), l'enveloppe élargie du décalage (ADR-022).
- **`dock_result`** porte le verdict, la révision de la correction et les
  résidus. La carte envoie la correction, puis `dock_result`, puis
  `motion_status` `concluded` (nouvel état), et répète le verdict avec le statut.
  Phases `face_wall` et `approach`.
- **Le dernier contact est publié sur le Pi.** `MotorBoard` retient le bord de
  chaque accostage ; la première estimation de la révision du contact porte déjà
  `last_contact_wall`. Une révision plus récente (déclaration) l'oublie.
- **Le contrat partagé passe en entier sur le firmware** (ADR-051), recalage
  compris. Il tolère désormais la résolution publiée par le backend : 2 mm et
  2e-4 rad sur le fil CAN, nulle en simulation. Le robot simulé de la carte a
  maintenant des bords de table et une erreur d'échelle des roues folles (2 %,
  comme le profil « stress » du HAL simulé), pour qu'il y ait une dérive à
  corriger. `run_motion_contract` disparaît.

**Vérification.** Firmware : accostage contre un bord, contact déduit avec la
pose crue 3 cm à côté (correction, révision, résidu, enveloppe élargie de 3 cm),
blocage hors de la zone `unconfirmed`, poussée dans le vide `no_contact`,
accostage hors budget refusé, ordre correction → verdict → statut, verdict
répété. Pi : face à la fausse carte, les trois verdicts, le dernier contact
publié puis oublié par une déclaration, le refus hors budget. Sur `vcan`, le
contrat partagé complet passe face au firmware.

**Limites.** Le modèle de table de la carte simulée n'aligne pas le robot contre
le bord : son cap vrai reste celui qu'il avait. Le catalogue ne transporte pas le
profil complet : le Pi ne connaît que le budget. Les valeurs d'accostage sont
celles de la simulation, à mesurer sur le robot.

**Alternatives écartées.** Le Pi calcule la correction à partir d'un blocage
rapporté : il ne voit pas les mesures, déclarerait une pose qui oublie le
contact, et l'enveloppe serait remise à des bornes au lieu d'être élargie. Le
bord par son nom (`west`…) : la carte devrait connaître la table. Envoyer tout le
profil d'accostage au Pi : il n'en utilise que le budget. Le résultat dans
`motion_status` : ses 8 octets sont pris, et la révision n'y tient pas.

## ADR-054 — Le firmware de la carte moteurs dans Gazebo, sous `galileo_hal_can`

> Révise ADR-008 et ADR-013 : en simulation, le HAL peut être `galileo_hal_can`
> face au vrai firmware, et `galileo_hal_sim` n'y garde que ce qui n'a pas
> encore de carte. Amende ADR-019 sur ce chemin : la dérive vient des capteurs
> simulés et de l'EKF de la carte. Prolonge ADR-051. Amendé (octobre 2026) :
> toute la suite d'acceptance sur les deux chemins, la fenêtre de blocage
> annoncée par la carte (`motors_stall`), l'ascenseur de Gazebo hors de ses
> butées.

**Contexte.** La loi de mouvement, l'accostage, l'estimation et l'enveloppe
existent deux fois : en Python dans `galileo_hal_sim`, en C dans `lib/core`.
Chaque changement (ADR-052, ADR-053) se fait des deux côtés, et rien ne prouve
que les deux restent la même chose. ADR-051 a mis le firmware face au HAL sur
`vcan`, mais sur un robot cinématique, sans inertie, sans pierres et qui ne
s'aligne pas contre un bord ; les acceptances Gazebo, elles, ne voient que le
HAL simulé. La règle verrouillée « le swap sim↔réel se fait en remplaçant
`galileo_hal_sim` par `galileo_hal_can` » faisait de la simulation un monde
où le firmware n'entre jamais.

**Décision.**
- **Deux chemins dans le bringup simulation, au choix.** `hal:=sim` (défaut,
  inchangé) : `galileo_hal_sim` pilote le DiffDrive de Gazebo. `hal:=firmware`
  : le firmware de la carte moteurs fait tourner les roues dans Gazebo et
  `galileo_hal_can`, le HAL du robot, sans une ligne propre à la simulation,
  sert le contrat sur son bus. `galileo_hal_sim` n'y fournit plus que ce qui
  n'a pas encore de carte : actionneurs, ventouses et ascenseur
  (`sim_actuators`), tirette (`sim_start_cord`). Le watchdog de `cmd_vel` n'y
  est pas lancé : la carte a le vrai, son droit de rouler qui expire.
  `GALILEO_SIM_HAL` donne le défaut de l'argument, pour rejouer une suite
  d'acceptances entière sur l'un ou l'autre chemin. La règle du swap devient :
  **au-dessus du HAL, rien ne change d'un backend à l'autre** ; en dessous, la
  simulation emploie le backend du robot dès qu'une carte a son firmware.
  ADR-014 tient : `galileo_hal_can` ne dépend pas de Gazebo, c'est
  `galileo_sim_bringup` qui dépend des deux.
- **Un système Gazebo héberge `lib/core`, inchangé** : paquet
  `galileo_sim_motors`, plugin `galileo_sim_motors::MotorBoard` posé sur le
  modèle par le URDF quand `motor_board` est vrai, à la place du DiffDrive. Il
  compile les sources du firmware dans colcon par `cmake/motors_core.cmake`,
  le même module que le projet du firmware : codec généré depuis
  `catalog.yaml`, `robot_params.h` depuis `robot.yaml`, mêmes options
  d'avertissement. Il réutilise `host/model` : la carte sans son robot
  (`SimBoard`, MKS SERVO42D et MPU6050 simulés, compteurs TIM2/TIM4 et leurs
  index) est séparée du robot cinématique (`SimRobot`), qui n'en est plus
  qu'un utilisateur. Gazebo est l'autre.
- **Les capteurs viennent du châssis, les actionneurs vont aux joints.** Les
  vitesses des MKS commandent les joints des roues motrices
  (`JointVelocityCmd`, comme un pas-à-pas qui tient sa vitesse ; les roues
  patinent contre un mur). Les roues folles et le gyro lisent le mouvement
  vrai du lien de base : avance le long du cap moyen et lacet, sur le pas.
  Le firmware publie sur `sim/cmd_vel` la vitesse qu'il demande à ses moteurs,
  pour que les tests observent la commande comme sous le HAL simulé.
- **Le temps est celui de Gazebo, jamais l'horloge murale.** Après chaque pas
  physique (20 ms), le système rattrape le temps simulé : un `app_tick` par
  milliseconde du pas, roues folles et gyro suivant le mouvement du pas à
  vitesse constante. Les vitesses atteintes sont appliquées au pas suivant :
  l'actionnement suit la mesure d'un pas, comme un bus et un driver le font
  sur le robot. Gazebo en pause, la carte s'arrête aussi.
- **Le droit de rouler et les fraîcheurs restent cohérents sous le temps
  réel.** La carte compte son droit de rouler et horodate son estimation en
  temps simulé ; le Pi renouvelle et juge la fraîcheur sur son horloge
  monotone, et convertit les horodatages par `BoardClock`, contre l'horloge
  ROS, simulée ici. Le monde plafonne le facteur temps réel à 1 : un
  renouvellement n'arrive donc jamais plus tard, en temps de la carte, que sur
  le robot, et un HAL disparu laisse la carte rouler la même distance avant de
  s'arrêter. Le facteur peut descendre : l'estimation (50 Hz simulés) reste
  fraîche pour le HAL (250 ms murales) au-dessus de 0,08, le heartbeat (10 Hz)
  au-dessus de 0,29 ; en dessous, le HAL déclare la carte silencieuse, un échec
  honnête et non un mouvement faux. Avant le premier `/clock`, l'heure ROS
  vaut zéro : `BoardClock` n'en apprend plus rien, sans quoi le décalage le
  plus faible, faux, était gardé pour toujours et l'estimation n'était jamais
  fraîche. Pour la même raison, le décalage est le plus petit transit des
  **2 dernières secondes** (`WINDOW`), et non plus le minimum de tout l'historique :
  un `/clock` reçu en retard par le HAL ne vieillit plus toutes les estimations
  suivantes de ce retard (HAL `DEGRADED` « odometry is stale or invalid »,
  navigation jamais prête), et sur le robot une trame lente ne bouge toujours
  rien tant qu'une rapide reste dans la fenêtre. `real_time_factor` (monde et bringup, 1 par défaut) permet de le
  vérifier.
- **Le bus robot simulé est un bus de datagrammes, en espace utilisateur.**
  Deux sockets Unix du namespace abstrait nommées d'après le bus,
  `<bus>.board` et `<bus>.pi`, chaque datagramme une `struct can_frame` de
  SocketCAN. `galileo_hal_can` y parle par `DatagramTransport`, branché sur son
  interface `Transport` (ADR-049) quand `can.channel` vaut `sim:<bus>` ; tout
  le reste du HAL est celui du robot. Comme `vcan` : ni arbitrage ni
  acquittement, une trame que personne n'écoute est perdue sans erreur, le
  filtre du noyau est refait à la réception. Le bringup tire un nom par
  lancement, qu'un simulateur encore en train de s'arrêter ne peut pas
  occuper, et ne lance la pile robot qu'une fois le robot apparu, puisque le
  HAL refuse de démarrer sans sa carte (ADR-049).
- **L'odométrie qui dérive vient des capteurs.** Sur ce chemin, aucun modèle
  d'erreur n'est posé sur la vérité terrain : la carte mesure un robot dont les
  roues folles, leur entraxe et le gyro diffèrent de ce qu'elle croit
  (`galileo_sim_motors/config/sensors.yaml`), et son EKF en apprend ce qu'il
  peut observer. Il apprend le biais du gyro à l'arrêt ; il n'observe que
  l'écart entre la rotation du gyro et celle des roues folles, et des roues
  folles trop petites sur-lisent les deux. Profils `calibrated` (0,5 %, ce que
  suppose l'enveloppe de la carte) et `stress` (`odometry_stress:=true` : 2 %
  sur les distances, 1,5 % sur les rotations). La vérité terrain reste sous
  `/sim/*` pour les tests seulement.
- **Les acceptances savent quel chemin elles jugent.** `GALILEO_SIM_HAL` dit aux
  runners quel HAL tuer et d'où vient l'erreur attendue des distances. Quatre
  acceptances repassent sur le firmware dans la CI (`*_firmware`), et
  `test_firmware_slow` le fait rouler à la moitié du temps réel : mouvements
  réussis, aucun défaut, et la carte qui s'arrête seule quand le HAL meurt.

**Vérification.** Dans l'image `galileo-ci` (OrbStack, arm64, visualiseur
Renode arrêté) : le système compile dans colcon (GCC 15, `-Werror`, lints du
paquet) ; `test_sim_contract`, `test_waypoint_routine`,
`test_start_calibration` et `test_recalibration` passent sur `hal:=firmware`,
deux couleurs, et `test_firmware_slow` à la moitié du temps réel ; toute la
suite reste verte sur `hal:=sim`. Sur la suite complète rejouée sous
`GALILEO_SIM_HAL=firmware`, seule `test_actuators` diverge encore (pile non
prise). Un accostage à 0,08 rad de travers aligne le robot contre le bord et
laisse 0,0015 rad d'erreur ; à 0,16 rad, la carte le juge `unconfirmed`
(résidu de cap au-delà de 0,15 rad), comme il se doit. Tests PC du firmware
(197) verts, ASan/UBSan compris ; tests de `galileo_hal_can` verts, transport
de datagrammes et horloge sous temps simulé compris. Le firmware a révélé que
la borne de cap `calibrated` de la séquence de départ (0,02 rad) ne couvrait
pas le demi-tour du garage pour un gyro appris à 0,5 % : elle passe à
0,03 rad.

**Limites.** Pas physique de 20 ms : l'actionnement suit la mesure d'un pas.
Les roues folles sont calculées depuis le châssis, sans contact propre ni
patinage. Le bus n'a ni débit, ni arbitrage, ni trame d'erreur. Le BSP réel
n'est pas exercé (Renode l'est). Linux seulement (namespace abstrait). Le
firmware fait dériver le cap avec les rotations, et non avec le temps comme le
HAL simulé : les valeurs de `sensors.yaml` sont provisoires, choisies pour que
le profil `stress` dérive à peu près comme celui du HAL simulé ; à 2 %
d'erreur sur les rotations, la routine de waypoints recalée sort de sa
tolérance de cap (0,05 rad) après le demi-tour de son dernier tronçon. Les
écarts restants entre les deux chemins sont relevés dans l'état du projet ;
la parité est l'étape suivante (faite, voir l'amendement).

**Alternatives écartées.**
- *`vcan` pour le bus simulé* : le vrai transport du HAL, mais il faut
  `NET_ADMIN` et le module du noyau. Ni l'image `galileo-ci` (pas
  d'`iproute2`) ni les runners GitHub ne le garantissent : le paquet
  `linux-modules-extra` doit correspondre exactement au noyau Azure du jour, et
  il a déjà manqué ; Docker Desktop et OrbStack demandent un réglage de plus à
  chaque développeur. Le transport reste remplaçable : un bringup sur `vcan`
  ne changerait que `can.channel`.
- *Le bus dans gz-transport* : le HAL du robot dépendrait de Gazebo.
- *UDP sur la boucle locale* : des ports à attribuer et des collisions entre
  simulations parallèles ; le namespace abstrait est propre au conteneur et
  disparaît avec le processus.
- *`motors_host` sur l'horloge murale, Gazebo à côté* : deux horloges, et la
  carte continuerait de rouler pendant une pause de la physique.
- *Pas physique de 1 ms* : aucun retard d'actionnement, mais vingt fois plus
  de physique et un `/clock` à 1 kHz dans chaque nœud Python, pour un retard
  de 20 ms devant une boucle de vitesse à 50 Hz qui le tolère.
- *Prédire le pas à venir par la cinématique et corriger après* : la carte
  verrait un robot avancer puis reculer contre un mur.
- *Remplacer `galileo_hal_sim` d'un coup* : la comparaison entre les deux
  chemins disparaîtrait avant d'avoir montré l'écart ; la parité est l'étape
  suivante, la suppression celle d'après.
- *Garder un modèle d'erreur de `hal_sim.yaml` sur ce chemin* : il
  s'ajouterait à l'EKF au lieu de l'exercer.

**Amendement (octobre 2026) : parité des deux chemins.** Toute la suite
`galileo_sim_bringup` passe sur les deux chemins, et la CI la joue sur les deux.
- **Chaque acceptance existe deux fois** : `test_<nom>` sous `hal:=sim`,
  `test_<nom>_firmware` sous `hal:=firmware`, étiquetées `hal_sim` et
  `hal_firmware` (`test_firmware_slow` compris). La CI les sépare en deux jobs
  par architecture (`-L hal_firmware` et `-LE hal_firmware`, lints du paquet
  avec le second) : une suite par chemin dure 16 min sous `hal:=sim` et
  17 min sous `hal:=firmware` sur la machine de développement, build non
  compris ; les deux, plus la construction de l'image et du workspace sur un
  runner GitHub plus lent, ne tiendraient pas dans un job de 45 min.
- **L'ascenseur de Gazebo suit enfin ses consignes, sur les deux chemins.**
  `test_actuators` échouait une fois sur deux sous le firmware : la pile était
  bien saisie, mais la plaque ne montait pas. Le `JointPositionController` de
  `lift_joint` commande une vitesse, et DART ignore la consigne de vitesse
  d'une liaison posée sur sa butée ; avec la butée basse en `down`, la plaque y
  tombait sous son poids avant la première consigne et n'en repartait que si
  un choc l'en décollait. Sous le HAL simulé, la saisie de la pile l'en
  décollait à chaque fois ; sous le firmware, dont l'arrêt est sec et suivi
  d'un recul de 3 mm du châssis, une fois sur deux. Aucune consigne d'ascenseur
  antérieure à la prise
  n'atteignait Gazebo, sur aucun chemin : le test ne le voyait pas, la mesure
  de l'ascenseur venant de la carte actionneurs simulée. Les butées de Gazebo
  sont désormais posées un centimètre hors de la course commandable, et la
  vitesse commandée est bornée à celle de l'actionneur. Ni le firmware, ni la
  séquence, ni le test ne changent.
- **La carte annonce sa fenêtre de blocage** : trame `motors_stall` du
  catalogue (1 Hz et juste après `link_ack`, arrondie vers le haut : c'est
  l'échéance d'un `blocked`). `galileo_hal_can` l'attend à l'ouverture du lien,
  comme ses autres profils, et l'expose en paramètre en lecture seule
  `board.stall_window`, jamais réglable. Le runner de contrat demande la
  fenêtre au HAL qui tourne : celle de la carte sous `hal_can`,
  `safety.stall_window` sous `hal_sim` ; il ne lit plus `hal_sim.yaml` pour le
  firmware.
- **Le cap après une rotation est plus juste sous le HAL simulé, et c'est lui
  qui est optimiste.** Son modèle d'erreur ne fait dériver le cap qu'avec le
  temps (`heading_drift_rate`) ; il n'a pas d'erreur d'échelle des rotations.
  Le firmware en a une, celle qu'il ne peut pas apprendre : son EKF n'observe
  que l'écart entre gyro et roues folles, et les profils de `sensors.yaml` les
  font se tromper d'autant. Un demi-tour à r d'erreur coûte π × r de cap,
  quoi qu'ait corrigé le dernier contact. La séquence de départ finit par le
  demi-tour du garage : π × 0,5 % ≈ 0,016 rad pour un robot étalonné, ce que
  suppose l'enveloppe de la carte (`rotation_fraction`), d'où un cap réel de
  0,010 à 0,031 rad sur quatre passes, contre 0,0001 à 0,005 sous le HAL
  simulé. La borne `calibrated` de 0,03 rad reste, justifiée par ce demi-tour
  plus le résidu du contact et la dérive en temps, mais au bord : une fin à
  0,031 rad n'est passée que parce que l'enveloppe publiée avait déjà grandi. La routine de waypoints recalée finit aussi
  par un demi-tour après son dernier contact : π × 1,5 % ≈ 0,046 rad sous le
  profil `stress`, mesuré de 0,041 à 0,049 rad pour une tolérance de mission
  de 0,05 rad : la marge est mince ; la tolérance reste celle d'une mission, et le
  profil `stress` celui d'un robot non étalonné que la routine sans recalage
  doit manquer d'au moins 0,07 m. Sur le robot réel, l'étalonnage des roues
  folles et du gyro dira ce que vaut r.

## ADR-055 — Le robot choisit le mur de son recalage

**Contexte.** ADR-032 recale depuis un lieu du thème qui nomme son bord
(`wall:`). Il faut poser ce lieu à la main, et le vérifier au chargement
contre les seules pierres initiales : un lieu accepté au chargement peut être
refusé en match, quand une tour ou un mur construit entre-temps le serre
(un lieu sud à 0,182 m du mur diagonal construit juste avant, pour 0,195 m de
rayon de pivotement). Le choix doit se faire en match, avec la règle qui y
sera appliquée.

**Décision.** Une feuille `Recalibrate` **sans `target`** recale contre le bord
que le robot choisit lui-même.

- **Une géométrie, `galileo_config.docking`** : plage d'accostage d'un bord,
  bande d'accostage (la largeur du robot, de l'approche jusqu'au bord) et
  choix du bord (`choose_wall`). Les vérifications de chargement des lieux
  `wall:` et des étapes de la séquence de départ s'en servent aussi.
- **Exécutée par la navigation**, action `navigation/approach_wall`
  (`ApproachWall`). Elle seule tient à la fois les pierres crues
  (`game/state`), la charge (`robot/load`) et son planificateur : le choix se
  fait sur les obstacles et avec les routes qu'elle exécutera, au moment de
  partir. Pour chaque bord, le point d'approche se tient au rayon de
  pivotement plus la borne d'erreur de position (`LocalizationState`) du bord,
  le robot doit pouvoir y pivoter où qu'il soit dans son enveloppe, dans la
  plage d'accostage, au rayon de pivotement des pierres, bande d'accostage
  libre ; on part de la projection du robot sur le bord et on glisse le long
  de celui-ci par pas de 1 cm. Le bord retenu est celui du **trajet le plus
  court** (`plan_route`). Aucun bord, ou robot qui porte peut-être une pile
  (ADR-047 : c'est elle qui toucherait) : `NO_ROUTE`, rien ne bouge, et le
  détail dit pourquoi pour chaque bord ; la stratégie lit `refused`.
- **Accostage et jugement inchangés**, par `galileo_localization` :
  `RecalibrateAt` prend un `mode` (zéro refusé, ADR-023) : `MODE_AT_PLACE`
  (ADR-032) ou `MODE_NEAREST_WALL`, qui demande l'approche à la navigation puis
  accoste le bord qu'elle a retenu et juge le contact comme avant (normale et
  cap corrigés, jamais la tangentielle ; contact incohérent annulé). Le
  feedback `STEP_DOCK` nomme le bord.
- **La forme avec lieu reste** : elle sert les accostages voulus à un endroit
  précis (acceptation de l'annulation, mât posé près du mur ouest).
- **Éditeur** : « Le mur le plus proche (choisi en match) » ; la ligne du temps
  le chronomètre avec `choose_wall` sur les pierres initiales, enveloppe nulle,
  sans le dessiner : le match peut choisir autrement.

**Raisons.** Une seule règle, celle du moment de l'exécution ; ADR-021 tient :
la navigation choisit **où** se placer, jamais **quand** recaler, ni ne juge le
contact. Le trajet plutôt que la distance au bord : un bord proche mais
derrière une carrière coûte plus qu'un bord plus lointain à découvert.

**Limites.** Pas d'accostage le long d'une pierre posée entre deux pas du
glissement (1 cm). L'éditeur ne voit pas les constructions du plan. Les
adversaires ne comptent pas : la perception arrête le robot devant eux
(ADR-038) et un contact sur eux est annulé (ADR-032).

**Alternatives écartées.** Le choix dans `galileo_localization` : il lui
faudrait les pierres crues, la charge et la marge de passage de la navigation,
une seconde copie. Le choix dans `galileo_strategy` : la stratégie ne voit ni
la pose fine ni les obstacles. Une carte des « bons » lieux de recalage dans
`field.yaml` : statique, elle ne verrait pas les constructions du match.

## ADR-056 — La CI tourne sur un runner x64 auto-hébergé ; l'arm64 se teste nativement

**Contexte.** La CI jouait chaque suite sur les runners hébergés de GitHub,
`amd64` et `arm64`. Le plafond de dépense du compte a arrêté tout job
(octobre 2026). Le passage sur une VM Proxmox x64 de l'équipe a gardé l'arm64
en l'émulant par QEMU : plus de 3 h 20 pour la seule qualité, coupée par le
délai du job, une construction d'image arm64 en échec dans `apt-get`, et des
images et caches qui ont rempli le disque jusqu'à arrêter le runner.

**Décision.** `.github/workflows/ros.yml` tourne sur **un runner x64
auto-hébergé, persistant**, un job à la fois, provisionné depuis le dépôt
(`software/tools/ci_runner/`, [référence](../reference/ci-runner.md)).

- **Trois jobs** : qualité (build et tests hors Gazebo), puis l'acceptance
  Gazebo sur chacun des deux chemins (ADR-054).
- **Déclenchée** par un push sur `main`, une pull request ou à la main, et
  seulement si le workspace ROS, son image ou le workflow changent.
- **Image** construite sur le cache du démon Docker, avec l'UID du runner ;
  conteneurs étiquetés et lancés avec `--init`, supprimés par les hooks du
  runner s'ils survivent à leur job.
- **L'arm64 n'est plus dans la CI.** Les Mac Apple Silicon de l'équipe le
  testent nativement : la suite complète dans l'image `galileo-ci` y est déjà
  la référence (README). En Phase 4, le Pi 5 rejoindra la CI comme second
  runner, étiqueté `arm64`, pour l'image robot et les tests hors Gazebo.

**Raisons.** Un runner émulé ne finit pas et ne dit rien du Pi ; un runner
hébergé coûte des minutes que le compte n'a plus. Un runner persistant garde
le cache Docker : l'image de 6 Go n'est reconstruite que lorsque
`.devcontainer/` change.

**Limites.** Peu de jobs à la fois, sur un disque dur : un push qui touche le
workspace occupe les runners pendant toute la suite. Entre deux runs sur Mac,
une régression propre à l'arm64 passe inaperçue jusqu'à la Phase 4.

**Alternatives écartées.** L'arm64 émulé par QEMU : des heures, sans rien
prouver du Pi. Les runners `ubuntu-24.04-arm` hébergés : des minutes payantes
sur un dépôt privé, et le plafond est déjà atteint. Une VM éphémère restaurée
par Proxmox après chaque job : elle perd le cache Docker et reconstruit
l'image à chaque job. La construction multiplateforme `buildx` par job : un
builder et trois copies de cache par job, ceux qui ont rempli le disque.

**Amendement (octobre 2026) : deux runners sur la VM.** Deux acceptances
Gazebo jouées ensemble, deux passes, durent autant que seules (16–18 min),
sans alerte de fraîcheur, la pression CPU à 9 % au plus : la VM a la marge.
Un second runner (`runnerGithub-2`) partage le démon Docker ; qualité et
firmware tournent pendant l'acceptance, et un run ne dure plus que son plus
long chemin. Conditions : acceptance sans réseau (`--network none`), sinon
deux Gazebo de deux runs se découvrent sur le pont Docker et le second refuse
un monde du même nom ; conteneurs étiquetés par runner, que seuls ses hooks
suppriment ; qualité et firmware à `--cpu-shares 256`, l'acceptance d'abord
servie. Un build ou Renode pendant une acceptance n'a pas été mesuré.

## ADR-057 — Le firmware, seule carte moteurs de la simulation

> **Adoptée et réalisée (octobre 2026)** : audit ROS 2, items 7, 8 et 10 (O1,
> O2, O3, T1). Révise ADR-008, ADR-013 et ADR-054 (fin du choix `hal:=`) ;
> ADR-019 et ADR-028 ne valent plus que par le firmware (`sensors.yaml`,
> `envelope.c`).

**Contexte.** ADR-054 a mis le vrai `lib/core` dans Gazebo et gardé
`hal:=sim` par défaut, le temps de montrer l'écart entre les deux chemins ;
« la parité est l'étape suivante, la suppression celle d'après ». La parité
est faite : toute la suite d'acceptance passe sur les deux chemins, en CI.
Il reste deux implémentations de la carte moteurs :

- **Python**, dans `galileo_hal_sim` : `controller.py` (loi de mouvement),
  `estimator.py` et `odometry.py` (estimation qui dérive), `recalibration.py`
  (accostage), `uncertainty.py` (enveloppe), `backend.py` (le `MotionBackend`)
  et `watchdog_node.py` (garde du DiffDrive) : environ 1 400 lignes, et
  1 100 de tests.
- **C**, dans `lib/core` : `motion.c`, `dock.c` (portage de
  `recalibration.py`), `envelope.c` (même modèle que `uncertainty.py`), l'EKF,
  et leurs 197 tests PC, dont `test_motion.cpp` et `test_dock.cpp` portés des
  tests Python.

Le firmware est ce qui tournera sur le robot ; le chemin Python est ce que le
défaut, l'éditeur et les réglages voient. Rien ne lie les deux :
`motion_default_config()` recopie à la main le bloc `control` de
`hal_sim.yaml`, et ils divergent déjà (plancher de vitesse de freinage du
firmware, absent en Python : O1). Chaque changement de loi (ADR-052, ADR-053)
s'est fait deux fois, en deux langages. La CI joue la suite deux fois, en
série sur le runner : 20 min sous `hal:=sim`, 21 min sous `hal:=firmware`,
plus 7 min de qualité (dernier run vert de `main`, 20 octobre 2026, avant
le runner d'ADR-056, qui ne prend lui aussi qu'un job à la fois).
`hal_sim.yaml` sert aussi hors de son paquet : timings du contrat pour
`galileo_hal_can` (`_contract_parameters`, O3), profil de vitesse de
l'éditeur (`load_motion`), échelle de distance attendue des acceptances
(`hal_parameter`), plafonds du DiffDrive (`test_sim_assets`).

**Décision.**
- **Un seul chemin.** Dans le bringup simulation, la carte moteurs est
  toujours le firmware hébergé par `galileo_sim_motors::MotorBoard`, sous
  `galileo_hal_can`. L'argument `hal`, `GALILEO_SIM_HAL`, le DiffDrive du
  URDF, le watchdog de `cmd_vel` et les doublons `test_<nom>_firmware`
  disparaissent ; les étiquettes `hal_sim`/`hal_firmware` et la matrice `hal`
  de la CI aussi.
- **`galileo_hal_sim` ne garde que les cartes sans firmware** : actionneurs,
  ventouses et ascenseur (`mechanisms.py`, `actuators_node.py`), tirette
  (`start_cord_node.py`). La pile mouvement et estimation est supprimée,
  tests compris. La règle d'ADR-054 s'applique telle quelle aux cartes G0B1 :
  dès qu'elles ont leur firmware, il entre dans Gazebo et leur émulation
  Python part à son tour.
- **Les timings du contrat quittent `hal_sim.yaml`** pour
  `galileo_hal_core/config/hal_contract.yaml`, lu par les deux bringups
  (item 7 de l'audit). Préalable à la suppression : sans lui, le HAL du
  firmware perd ses paramètres.
- **Les profils de la carte ont une seule source** (item 8, O1) : les
  sections `robot.motion` (loi de mouvement et blocage) et `robot.docking`
  (accostage) de `robot.yaml`, compilées dans `robot_params.h` par
  `gen_robot_params.py` comme les dimensions, et lues par l'éditeur à travers
  `galileo_config`. Des sections à part plutôt que `robot.drive.motion` :
  `drive` reste une table de dimensions. `robot.yaml` porte déjà les plafonds
  de charge (`gripper.carrying`) et les dimensions compilées dans la carte ;
  un YAML propre au firmware serait un fichier de plus à lire pour l'éditeur.
  Le Pi n'en a pas d'autre copie : le HAL les lit sur la carte (ADR-049).
- **`DriveCommand` disparaît de `galileo_interfaces`** : seul le watchdog de
  `cmd_vel` le recevait ; la carte a son propre droit de rouler.
- **Les références du firmware à la pile Python** (`motion.h`, `dock.h`,
  `envelope.h`, `test_motion.cpp`, `test_dock.cpp`) deviennent historiques :
  elles sont réécrites pour décrire la sémantique elle-même, sans renvoyer à un
  fichier supprimé.
- **Une seule PR, dans cet ordre** : `hal_contract.yaml` ; source unique du
  profil, éditeur compris ; bascule et suppression ensemble, documentation
  comprise (`CLAUDE.md`, état, feuille de route). Jamais de chemin `hal:=sim`
  laissé en place sans CI ni défaut : ce serait du code mort.
- **Marges : aucun changement préventif.** Les tolérances de mission ne
  bougent pas. Si une acceptance devient intermittente, on revoit d'abord
  l'erreur de rotation simulée du profil `stress` (`gyro_scale` de
  `sensors.yaml`, provisoire ; celle de `calibrated` reste alignée sur
  `rotation_fraction` d'`envelope.c`).

**Vérification.** Dans l'image `galileo-ci` (OrbStack, arm64), après un build
propre : 868 tests hors Gazebo verts, dont `test_contract_file.py` (contrat et
`galileo_config` règlent tout, chaque valeur a un seul propriétaire) et le
chargement des profils de `robot.yaml` ; toute la suite `galileo_sim_bringup`
verte en un passage, 13 acceptances et lints, 16,6 min. Tests PC du firmware
(200) verts sous ASan/UBSan, dont la cohérence des profils compilés. Non
vérifié : la compilation croisée STM32, faute de chaîne `arm-none-eabi` sur la
machine de développement.

**Ce qu'on gagne.** Une seule loi de mouvement, celle qui sera réglée sur le
robot ; chaque acceptance Gazebo exerce le firmware livré. Environ 2 500
lignes de moins. Une seule suite Gazebo en CI, soit une vingtaine de minutes de
moins par run. O1 disparaît avec le Python au lieu d'être épinglé.

**Ce qu'on perd, et risques.**
- **Des marges minces, désormais sans autre chemin.** ADR-054 relève que le
  cap de fin de séquence de départ va de 0,010 à 0,031 rad pour une borne
  `calibrated` de 0,03, et que la routine de waypoints recalée finit de 0,041
  à 0,049 rad pour une tolérance de 0,05 sous le profil `stress`. Ce sont
  aujourd'hui les acceptances les plus proches de l'intermittence ; elles ne
  seront plus doublées par un chemin optimiste.
- **Linux seulement** : le bus simulé est en namespace Unix abstrait
  (ADR-054). Tout le travail Gazebo passe déjà par le Dev Container.
- **Une loi en C** : régler ou instrumenter le mouvement demande de
  recompiler `lib/core` (déjà fait par colcon) et de lire du C plutôt que du
  Python. C'est le code qui tournera sur la carte, et il se débogue sur PC
  (`motors_host`, ASan/UBSan).
- **Plus de comparaison possible** entre un HAL simulé et le firmware. Elle a
  servi (ADR-054 y a trouvé le cap d'après demi-tour et l'ascenseur) ; la
  comparaison utile est maintenant celle avec le robot réel.

**Alternatives écartées.**
- *Garder les deux piles, épinglées par des vecteurs de test partagés*
  (option ouverte par O2) : chaque changement reste fait deux fois, et les
  vecteurs n'épinglent que ce qu'ils couvrent ; la divergence du plancher de
  vitesse s'est installée malgré une loi écrite une fois en Python puis
  portée. La CI garde ses deux suites.
- *Garder `hal:=sim` en option, hors défaut et hors CI* : du code non testé
  dans `main`, que la prochaine évolution de la loi rendra faux sans que rien
  ne le dise.
- *Garder la pile Python comme oracle des tests du firmware* : les tests ont
  déjà été portés ; l'oracle ne vérifierait que lui-même.
- *Attendre la carte sur banc pour basculer* : le firmware doit pouvoir casser
  la simulation dès maintenant, c'est ce qui le rend sûr le jour du banc.
- *Basculer le défaut sans supprimer* : deux vérités moteur pour toujours
  (T1), avec la fausse toujours entretenue.
- *Élargir d'avance les tolérances, ou réordonner les manœuvres pour que le
  dernier contact suive le demi-tour* : du travail contre une intermittence
  qui ne s'est pas montrée.
- *Trois PR* : chacune verte seule, mais trois runs de CI pour un changement
  qui n'a de sens qu'entier.

## ADR-058 — Chaque message coûte à chacun de ses abonnés : pose publique à 25 Hz

> **Adoptée et réalisée (octobre 2026).** Précise ADR-024 (le timer de la pose
> publique) ; ne touche ni au catalogue CAN ni à la boucle de la carte.

**Contexte.** Le robot tournera sur un Raspberry Pi 5, sans Gazebo. Mesuré
dans une VM de développement (8 vCPU, Cyclone DDS loopback d'ADR-016, robot
à l'arrêt), le CPU d'un nœud Python de la pile ne vient presque pas de son
code : compteurs posés sur chaque timer et chaque abonnement, les callbacks de
`hal_can` ne prennent que 6,7 % sur les 17,9 % de son thread principal, ceux
de la navigation 0,8 % sur 5,1 %. Sur banc isolé, recevoir un message coûte
~350 µs au thread de l'executor, callback vide compris (`raw=True` : ~250 µs),
et en publier un ~400 µs vers un abonné, ~700 µs vers cinq : Cyclone sans
multicast envoie l'échantillon à chacun. Construire les messages, lui, ne
coûte que 10 à 40 µs. Le plus gros flux de la Pi est la pose publique :
`localization/state` vers cinq nœuds (match, perception, navigation, séquence
de départ, écran) qui n'en gardent tous que le dernier, plus `odom` et la TF,
le tout à 50 Hz, au rythme de `control.period`. En simulation, `sim_actuators`
renvoyait aussi ses quatre sorties à Gazebo 50 fois par seconde, inchangées.

**Décision.**
- **`publication.period`** (`hal_contract.yaml`, 0,04 s) cadence seule `odom`,
  la TF et `localization/state` ; `control.period` (0,02 s) garde le pas des
  mouvements et du droit de rouler. La carte continue d'estimer à 50 Hz : le
  HAL en publie une estimation sur deux, sans doublon (ADR-024 inchangé). Elle
  doit rester plus courte que `safety.odom_stale_timeout`, refusé au
  chargement sinon. Les fraîcheurs des abonnés ne bougent pas : 40 ms d'âge
  au plus, contre 250 ms (perception `odom.max_age`, HAL) et 500 ms
  (navigation, séquence de départ). Le `reaction_time` de la perception
  compte toujours une période HAL : 20 ms de plus dans ses 0,30 s.
- **Simulation** : `sim_actuators` publie une sortie quand elle change, et à
  nouveau quand un abonné apparaît (un pont volatile démarré après le premier
  envoi ne l'aurait jamais reçue) ; Gazebo garde la dernière commande.

**Mesure.** Même VM, robot à l'arrêt, CPU par thread sur 30 s : `hal_can`
25,9 → 22,6 %, perception 12,6 → 10,9 %, match, navigation et séquence de
départ −0,6 à −0,8 point chacun, `sim_actuators` 16,8 → 15,1 %, pont des
mécanismes 15,5 → 6,7 %. Environ 8 % d'un cœur pour la pile du Pi, 17 % avec
la simulation. Ce qui reste par nœud en simulation est surtout `/clock`
(50 Hz vers 16 processus), absent du robot. À refaire sur le Pi 5.

**Ce qu'on perd.** Une pose publique jusqu'à 20 ms plus vieille, pour la
perception (décision d'arrêt sur odométrie), l'écran et la navigation ; une
correction publiée jusqu'à 20 ms plus tard, donc une action de recalage qui
répond d'autant plus tard.

**Alternatives écartées.**
- *Abonnements `raw=True`, désérialisés à la lecture* : ~30 % de gain par
  message, dans chaque nœud, pour un coût dominé par le réveil de l'executor.
- *Un topic décimé pour l'écran ou le match* : un second topic de pose, donc
  deux autorités sur la même grandeur.
- *S'abonner seulement pendant une manœuvre* : chaque création d'abonnement
  repasse par la découverte, au moment où la fraîcheur compte.
- *Fusionner les ponts Gazebo en un seul processus* : un participant DDS de
  moins par pont, mais un pont qui tombe en `SIGSEGV` à l'arrêt emporterait
  l'horloge (architecture §10).
- *Un profil Fast DDS à grands tampons de socket* : corrige les pertes de
  découverte d'une installation native en Fast DDS, mais introduit une seconde
  configuration DDS ; la voie retenue est celle d'ADR-016 (README).

**Vérification.** Dans la VM de développement, sous Cyclone DDS et hors
Dev Container : `galileo_hal_core` (66, dont le refus d'une
`publication.period` qui atteint `odom_stale_timeout` et le contrôle que
`hal_contract.yaml` et `galileo_config` règlent tout), `galileo_hal_can` (56,
7 sautés sans `vcan`), `galileo_hal_sim` (14, dont l'envoi au changement et à
un nouvel abonné), contrat partagé, perception, navigation, séquence de départ,
match et écran verts. Acceptances Gazebo vertes : `test_sim_contract`,
`test_actuators`, `test_start_calibration` (deux couleurs), `test_perception`.
Non rejouées ici : le reste de la suite `galileo_sim_bringup`, et la CI.

## ADR-059 — Une tête à quatre axes qui dresse les pierres : tours et porte

> **Remplacée par ADR-060 (octobre 2026)** : la revue mécanique l'a jugée non
> réalisable telle quelle. Conservée pour l'historique.
>
> Adoptée (octobre 2026). Révise ADR-044 (les rangées de la plaque) et
> amende ADR-047 (les vannes de la charge, l'empreinte `loaded`, une empreinte
> `reaching`). Se fonde sur le règlement officiel du thème 1.0 et le règlement
> général 1.4, publiés le 17 octobre 2026, qui remplacent la bêta 0.4.

**Contexte.** Le barème officiel (thème E) donne 1 point à une pierre en zone
de construction, 5 à un mur, 5 à une tour et 20 à une porte ; un mur vaut 5
plus 1 par pierre (FAQ n° 269) et une pierre ne compte que pour une
construction (FAQ n° 257). Une tour d'une pierre vaut donc **6 points**, une
porte de trois pierres **23**, un mur de trois pierres **8**. ADR-044 ne dresse
aucune pierre : il ne construit que des murs, **32 points** au plus avec les
douze pierres de nos quatre carrières. Un château complet vaut 79 points
mais demande 19 pierres, hors d'atteinte ; avec douze pierres, trois tours,
deux murs et une porte en rapportent **57**.

Trois réponses de l'arbitre (FAQ officielle) règlent la géométrie. N° 5 : les
limites de dimension sont exprimées hors de toute interaction avec les
éléments de jeu, donc les pierres tenues ne comptent pas dans le périmètre (la
hauteur, elle, inclut les objets manipulés). N° 281 : les éléments de jeu
peuvent dépasser la hauteur dans les zones de construction et dans le château,
les actionneurs jamais, à aucun moment du match. N° 248 : seule la projection
verticale compte, des pierres en travers sont admises.

Dresser une pierre est la difficulté. Dans une carrière on n'atteint que la
grande face d'une pierre couchée (320 × 110 mm, `field.yaml`), alors qu'une
tour ou un montant se tient debout : il faut un **roulis de 90°** autour de
l'axe avant. La pierre balaie le cercle dont le rayon est la demi-diagonale de
sa face, sqrt(0,16² + 0,055²) = 0,1692 m ; centrée à 0,175 m au-dessus de la
table, elle balaie de 0,006 à 0,344 m, sous les 350 mm. Tout pivot décentré
dépasse. Un linteau, lui, se pose sur des montants debout de 320 mm : son bas
est au-dessus de 320 mm, et un actionneur limité à 350 mm ne peut le tenir que
par sa **bande basse**. Il n'est à cette hauteur que dans le château, où la
pierre a le droit de dépasser : la porte se construit depuis la cour.

**Décision.** La base, la plaque avant sur son ascenseur de 20 mm (`lift`) et
la face de contact ne changent pas (ADR-044). La plaque change de ventouses,
et une **tête centrale à quatre axes** s'y ajoute : elle prend une pierre dans
une pile, la dresse, la range ou la pose. `galileo_config` décrit le tout dans
`robot.gripper` et le vérifie au chargement.

- **Plaque : quatre ventouses, une vanne chacune.** Quatre ventouses de
  20 mm en **deux colonnes** à y = ±`column_y` = ±0,12 m (`left` = +y) et deux
  rangées : la basse à z = 0,055 m (pierre 1 d'une pile) et la haute à
  z = 0,275 m (pierre 3). Chaque ventouse a son circuit, une pompe et sa vanne
  du kit robot-maker 605 : `vacuum_low_left`, `vacuum_low_right`,
  `vacuum_high_left`, `vacuum_high_right` (0/1, `release` / `suction`, boucle
  ouverte). Une pierre couchée est tenue par les deux ventouses d'une rangée ;
  une pierre **debout et garée** à y = ±0,12 m, par la colonne de son côté
  (basse et haute). Une ventouse hors de la pierre ne fait plus fuir qu'elle.
- **Tête : quatre axes mesurés et une vanne.** Elle traverse la plaque par une
  fente en « + » (verticale à y = 0, horizontale à z ≈ 0,165 m) où la plaque ne
  porte aucune ventouse. Une barrette porte deux ventouses de 20 mm espacées
  de 0,05 m en travers à roulis 0, sur un seul circuit, `head_vacuum`. Les
  quatre axes sont en boucle fermée (`feedback: true`), `head_vacuum` en
  boucle ouverte (ADR-033) :

  | Actionneur | Unité | Course | Vitesse | Tolérance | Initial | Positions |
  |---|---|---|---|---|---|---|
  | `head_x` | m (0 = lèvres au ras de la face) | 0 à 0,125 | 0,25 | 0,003 | `flush` | `flush` 0,0 ; `out` 0,12 |
  | `head_y` | m (+ = gauche) | −0,125 à 0,125 | 0,30 | 0,003 | `centre` | `centre` 0,0 ; `left` 0,12 ; `right` −0,12 |
  | `head_z` | m, centre des ventouses au-dessus de la table | 0,015 à 0,338 | 0,25 | 0,002 | `middle` | `band` 0,015 ; `band_lifted` 0,02 ; `low` 0,055 ; `low_lifted` 0,06 ; `stand` 0,16 ; `middle` 0,165 ; `middle_lifted` 0,17 ; `roll` 0,175 ; `high` 0,275 ; `high_lifted` 0,28 ; `lintel_set` 0,335 ; `lintel` 0,338 |
  | `head_roll` | rad | 0 à 1,5708 | 3,0 | 0,02 | `flat` | `flat` 0,0 ; `upright` 1,5708 |
  | `head_vacuum` | 0/1 | 0 à 1 | 4,0 | — | `release` | `release` 0,0 ; `suction` 1,0 (`feedback: false`) |

- **La pierre du milieu est prise en sandwich.** La rangée du milieu d'une
  pile n'a plus de ventouses de plaque. Les rangées basse et haute tiennent
  les pierres 1 et 3 ; celle du milieu repose sur la première, sous la
  troisième, et la tête, rentrée à `flush` / `centre` / `middle` / `flat`,
  lui sert de butée **sans aspirer** : la tête ne monte pas avec l'ascenseur,
  et l'aspirer pendant que `lift carry` lève la plaque enfoncerait la pierre
  du bas dans celle du milieu (observé dans Gazebo). Un mur se prend d'un bloc
  par `vacuum_low_*` et `vacuum_high_*`.
- **Roulis centré à 175 mm.** La pierre tenue par la tête tourne autour de
  son centre, à `head_z` = `roll` (0,175 m) : elle balaie 6 à 344 mm et ne
  touche ni la table ni le plafond de 350 mm. Debout, elle se pose à `stand`
  (0,16 m : sommet à 0,32 m, bas au sol) ou se tient à `middle` (0,165 m : bas
  à 5 mm du sol).
- **Linteau par sa bande basse.** La tête tient la pierre couchée `A` par sa
  bande basse, la ventouse à `band_offset` = 15 mm au-dessus de son arête ;
  au linteau, `head_z` = `lintel` = 0,338 m et le sommet de la tête est à
  0,338 + `top_above_cups` (0,01, le rayon d'une ventouse) = **0,348 m**. Le bas du linteau est
  alors à 0,323 m, au-dessus des montants (sommets à 0,32 m), et il se pose à
  `lintel_set`.
- **Procédures** (la référence des séquences et de l'acceptation) :
  - *Mur.* Approche au contact d'une carrière pleine, tête à `flush` / `centre`
    / `middle` / `flat` ; aspirer les quatre ventouses de plaque (la tête, butée, n'aspire pas) ; `lift` `carry` ;
    aller sur la zone de mur ; `lift` `down` ; tout relâcher ; reculer.
  - *Kit de trois tours, en une visite de carrière pleine* (robot face à la
    pile, au contact), les pierres prises du haut vers le bas, `C`, `B` puis
    `A`, et rangées debout côte à côte devant la plaque (`C` à y = +0,12 m,
    `B` à −0,12 m, `A` au centre). Pour `C` : `lift` `down` ; tête `flush` /
    `centre` / `high`, aspirer ; `head_z` `high_lifted` ; reculer de 0,13 m (`C`
    glisse de la pile) ; `head_z` `roll`, `head_roll` `upright`, `head_z`
    `middle`, `head_y` `left`, `head_z` `stand` (`C` debout au sol) ; aspirer
    `vacuum_low_left` et `vacuum_high_left`, relâcher la tête ; `head_y`
    `centre`, `head_roll` `flat` ; `lift` `carry` (les pierres garées ne
    traînent jamais au sol pendant un déplacement). Pour `B` : avancer au
    contact (la face avant de `C` touche la pile restante) ; `head_x` `out`,
    `head_z` `middle`, aspirer ; `middle_lifted` ; reculer de 0,13 m ; `roll`,
    `upright`, `middle` ; `head_y` `right`, `head_x` `flush` ; `lift` `down`,
    `head_z` `stand` ; aspirer `vacuum_low_right` et `vacuum_high_right`,
    relâcher la tête ; `centre`, `flat`, `lift` `carry`. Pour `A` : avancer au
    contact ; `head_x` `out`, `head_z` `low`, aspirer ; `low_lifted` ; reculer
    de 0,13 m ; `roll`, `upright`, `middle` ; `head_x` `flush` : `A` se range
    entre `B` et `C`, avec 10 mm de jeu de chaque côté (pas de 120 mm pour
    110 mm de large), tenue par la tête, le bas à 5 mm de la table.
  - *Pose d'une tour.* Aller au lieu. La pierre de la tête : `head_z`
    `stand`, relâcher la tête, reculer. Une pierre garée se pose en baissant
    `lift` puis en relâchant sa colonne, ou repasse d'abord par la tête
    (`head_y` `left` ou `right`, `head_roll` `upright`, `head_z` `middle`,
    aspirer, relâcher la colonne) puis se pose comme la pierre de la tête. Les
    voisines garées dépassent de ±0,12 m : on pose les tours avant les murs
    voisins, et le lieu se décale au besoin (FAQ n° 248 : la projection
    suffit).
  - *Kit de porte, depuis une carrière pleine.* Les étapes `C` et `B` du kit de
    tours (`C` à gauche, `B` à droite : les montants), puis `A` gardée
    **couchée** : avancer au contact, `head_x` `out`, `head_z` `band`, aspirer,
    `band_lifted`, reculer. Le reste ne se fait **que dans la cour**.
  - *Porte posée assemblée, depuis la cour.* `lift` `down` (montants au sol,
    sommets à 0,32 m) ; `head_z` `lintel` (bas du linteau à 0,323 m) ;
    `head_x` `flush` (le linteau glisse au-dessus des montants garés, 3 mm de
    jeu) ; `head_z` `lintel_set` (posé sur les montants) ; relâcher la tête ;
    `lift` `carry` (la porte entière monte de 15 mm, permis dans le château) ;
    avancer de 0,2 m dans la zone de mur avant ; `lift` `down` ; relâcher les
    quatre ventouses de plaque ; reculer. Les montants sont tenus pendant
    toute la pose.
- **Configuration.** `gripper.rows` donne pour chaque rangée un `z` et deux
  vannes `left` et `right` (au lieu d'un `vacuum`) ; `gripper.column_y`
  remplace le `cup_spacing` de la plaque ; `gripper.head` nomme les cinq
  actionneurs de la tête (`x`, `y`, `z`, `roll`, `vacuum`) et porte
  `cup_spacing` (0,05 m, désormais celui de la barrette), `top_above_cups`
  (0,01 m) et `band_offset` (0,015 m) ; `mass.head` vaut 0,15 kg (barrette,
  servo de roulis, chariots). `vacuum_low`, `vacuum_middle` et `vacuum_high`
  disparaissent ; les séquences et thèmes qui les nommaient suivent.
  `gripper.carrying` (ADR-047) vaut pour toute charge.
- **Validations au chargement** (`galileo_config`, ADR-044 étendu). Plaque : la
  rangée basse fait face à la pierre 1 d'une pile et la haute à la dernière ;
  chaque ventouse tient sur la plaque et sur une pierre couchée
  (2·`column_y` + diamètre ≤ longueur d'une pierre) ; `column_y` + rayon de
  ventouse ≤ demi-largeur de l'empreinte ; `column_y` ≥ largeur d'une pierre
  (trois pierres debout côte à côte) ; les noms de vannes sont distincts et
  les circuits 0/1. Tête : les actionneurs existent ; x, y, z et roll sont
  mesurés ; `head_y` a `centre` à 0, `left` à `column_y` et `right` à
  −`column_y` ; `head_x` `out` ≥ largeur d'une pierre ; `head_z` `middle` fait
  face à la pierre du milieu d'une pile ; `head_z` `roll` − R ≥ 0 et
  `roll` + R ≤ `max_height`, R étant la demi-diagonale de la face (longueur ×
  hauteur) d'une pierre ; `head_z` max + `top_above_cups` ≤ `max_height` ;
  `head_z` `lintel` − `band_offset` ≥ longueur d'une pierre (le linteau passe
  au-dessus d'une pierre debout) ; `band_offset` ≥ rayon de ventouse ;
  `head_roll` `flat` = 0 et `upright` = π/2 ; `cup_spacing` + diamètre ≤
  hauteur d'une pierre, et ≤ largeur d'une pierre (les deux ventouses tiennent
  aussi sur la face d'une pierre debout).
- **Amendement d'ADR-047 : la charge.** `load.vacuums` compte les **cinq
  vannes**, les quatre de la plaque et `head_vacuum` : une seule qui aspire ou
  relâche suffit à porter (`CARRYING`). L'empreinte **`loaded`** (tête rentrée)
  est le châssis plus le rectangle de la face (pare-chocs et `cup_reach`),
  prolongé d'une largeur de pierre, de demi-largeur
  max(longueur / 2, `column_y` + largeur / 2) = **0,175 m** : les pierres
  garées debout dépassent de la plaque. Une nouvelle empreinte **`reaching`**
  (tête sortie, une pierre tenue devant les pierres garées) prolonge la même
  jusqu'à la face plus `head_x.out` plus une largeur de pierre. Le HAL choisit
  `reaching` s'il porte et que le `head_x` mesuré dépasse la moitié de `out`
  ou est inconnu, `loaded` sinon. Paramètres : `footprint.reaching.x` et
  `.y`, `load.reach` (le nom de l'actionneur) et `load.reach_threshold`. Les
  deux empreintes viennent de `galileo_config.body` et sont publiées avec les
  plafonds d'allure sur `robot/load`, comme avant ; le reste d'ADR-047 tient.
- **Simulation.** L'URDF de `galileo_description` porte la plaque et ses
  quatre ventouses, avec un visuel qui montre la fente en « + » (collision :
  une boîte pleine, la face de contact), et la chaîne de la tête :
  `base_link` → `head_y_joint` (prismatique, y) → `head_z_joint` (prismatique,
  z ; sa valeur est la hauteur des ventouses au-dessus de la table) →
  `head_x_joint` (prismatique, x ; 0 = lèvres au ras de la face) →
  `head_roll_joint` (révolution autour de x) → lien `head` (la barrette, deux
  ventouses sur sa face +x), de masse `mass.head`. Les butées de Gazebo sont
  posées hors de la course, de 0,01 m (axes prismatiques) et de 0,05 rad
  (roulis), comme celles de `lift` (ADR-054). Un `JointPositionController` par
  axe, sur `<sim>/actuators/<nom>`, commande une vitesse bornée à celle de
  l'actionneur ; tout vient de `robot.yaml` par `robot_xacro_mappings`. Dans le
  système `Suction` (ADR-044), chaque rangée peut nommer son lien (par défaut,
  celui du plugin) : la plaque déclare quatre rangées d'une ventouse, la tête
  une rangée de deux sur `head`. Une pierre déjà tenue par une rangée n'est
  pas reprise par une autre, et une rangée qui aspire sans rien tenir
  réessaie à chaque pas : c'est le passage de main entre la tête et la
  plaque. Le thème **`castle`**
  (`galileo_strategy/themes/castle`) joue ces séquences, avec les
  déclarations `TakeStones` et `PutStones` de la table crue (ADR-042) : kit de
  tours sur `quarry_north_inner`, tours (nord, avant nord, avant sud), murs
  diagonaux sud puis nord, kit de porte sur `quarry_south_inner`, porte depuis
  la cour, salle du trône, le tout gardé par `TimeRemainingAbove`.
  L'acceptation Gazebo (`galileo_sim_bringup/test`) est jugée sur la vérité
  terrain des pierres, les poses de Gazebo, et non sur la table crue.

**Chrono.** Les chiffres suivants sont un **modèle grossier**, pas une mesure :
mouvement en trois temps, 15 % de marge, une base à **0,7 m/s à vide et
0,4 m/s chargée**. Dans ce modèle, trois tours, deux murs et la porte (douze
pierres, 57 points de château plus 10 de retour complet) prennent environ
**83 s** ; une tête simple sans X ni Y (deux murs, une tour, la porte :
45 points), environ 90 s ; quatre murs seuls (32 points), environ 72 s. Avec
le profil actuel de `robot.yaml` (0,4 m/s à vide, `gripper.carrying` à
0,2 m/s chargé), le plan à trois tours, deux murs et porte prend environ
**101 s**, soit plus que le match de 100 s. D'où une **exigence sur la base** :
tenir 0,7 m/s à vide et 0,4 m/s chargée, accélérations comprises. C'est une
hypothèse du plan, à mesurer sur le robot. Une base plus lente ne dépasse pas
le match : `TimeRemainingAbove` garde l'arbre, qui perd la fin du plan, la
porte et ses 23 points, plutôt que de la jouer trop tard.

**Limites.** **Centrage avant le roulis.** Les 6 mm de marge valent aussi
pour le centrage : la tête doit saisir la pierre à 6 mm près de son centre,
sinon le roulis la monte au-dessus de 350 mm (0,428 m mesurés dans Gazebo pour
10 cm d'écart, après une approche au contact qui avait poussé la pile et
tourné le robot de 14°). Hors du château, un roulis exige donc soit un
centrage mesuré (deux télémètres aux bouts de la plaque, puis `head_y` sur
l'écart mesuré : capteur et primitive à ajouter), soit un roulis fait dans
les limites du château, où la pierre, élément de jeu, peut dépasser 350 mm
tant que la tête reste dessous. Une réapproche au contact avec une seule
pierre garée appuie d'un seul côté et fait tourner le robot : se réapprocher
d'une distance connue. Aucun vacuostat n'existe : la prise des cinq circuits reste
`COMMANDED`, comme en ADR-044, et une pierre manquée ou lâchée en route ne se
voit pas ; un vacuostat par circuit est prévu, pas codé. Les marges sont
serrées et viennent de cotes, pas de mesures : **6 mm** de la pierre en roulis
à la table, le sommet de la tête **à 348 mm** au linteau (2 mm de marge, que
la tolérance de 2 mm de `head_z` consomme : la butée mécanique de l'axe, à
338 mm, doit la tenir), **3 mm** de jeu entre le linteau et les montants,
**5 mm** entre la pierre de la tête et la table, **10 mm** entre deux pierres
garées. Elles sont à valider en CAO et sur de vraies pierres, comme les
courses, vitesses et tolérances des quatre axes, la masse de la tête et la
tenue en cisaillement d'une pierre debout sur deux ventouses. La vitesse de
base du chrono est à mesurer (voir ci-dessus). Les pierres garées voisines
dépassent de ±0,12 m : on pose les tours avant les murs voisins. L'empreinte
est jugée sur le `head_x` mesuré à l'admission d'un mouvement (ADR-047) : une
tête qui sort pendant un déplacement n'est pas couverte, et les procédures ne
la sortent qu'à l'arrêt. Gazebo soude les pierres (ADR-044) : sa physique est
approchée, elle prouve les séquences et les cotes, pas l'adhérence d'une
pierre debout, la glisse hors de la pile ni l'inertie d'un roulis.

**Alternatives rejetées.**
- *Garder ADR-044, des murs seuls* : quatre murs, 32 points avec les douze
  pierres, quand les mêmes pierres en trois tours, deux murs et une porte en
  rapportent 57.
- *Une tête simple, en Z et roulis, sans X ni Y* : elle ne sort pas devant les
  pierres garées et ne les range pas côte à côte. Elle donne 45 points en
  environ 90 s.
- *Un robot à deux faces préhensives* : environ 2 s gagnées sur le plan, pour
  un second préhenseur.
- *Un pivot décentré, ou un basculement de la pierre sur son arête* : le
  balayage dépasse 350 mm ; seul le centre de la pierre, à 0,175 m, tient
  sous 0,344 m.
- *Le roulis d'une pile de deux ou trois pierres d'un coup* : le balayage
  dépasse 350 mm hors du château, et 430 mm dedans pour trois pierres ; les
  montants sortiraient jointifs.
- *Des pinces par les bouts des pierres* : leurs mors dépassent des bouts et
  heurtent les tours et les murs voisins d'un château serré, qui ne laissent
  que 10 à 60 mm d'écart.
- *Le linteau sur une fourche par-dessous* : la fourche devrait passer entre
  les montants.
- *Garer les pierres debout sur la plaque sans axe X* : la pierre garée
  bloque la face pour la pierre suivante.

## ADR-060 — Le socle : une plaque par pile et un ascenseur pour le Graal

> **Adoptée (octobre 2026).** Remplace ADR-059. Rétablit et précise ADR-044
> (une rangée de ventouses par pierre) ; annule l'amendement d'ADR-047 par
> ADR-059 (cinq vannes, empreinte `reaching`). Revue complète, calculs et
> comparaisons : dossier de la refonte, publié hors du dépôt.

**Contexte.** Une revue mécanique d'ADR-059 a établi, par le calcul et dans le
code, que la tête à quatre axes n'était pas réalisable telle quelle :
- les séquences ne tournaient jamais la pierre au roulis centré à 175 mm qui
  justifiait la tête, mais à 280 mm : la pierre montait à 449 mm, et le
  roulis n'était légal que dans le château ;
- la barrette, à `flush`, était dans l'épaisseur de la plaque ; les séquences
  la déplaçaient à 280 mm de haut alors que la fente horizontale allait de 115
  à 215 mm. Gazebo ne pouvait pas le voir (plaque en boîte pleine, pas
  d'auto-collision, chariots sans géométrie), et rien n'interdisait une
  combinaison d'axes hors de la fente ;
- l'axe X traversait la roulette avant aux hauteurs basses ; la course de Z
  (323 mm) ne laissait que 27 mm sous 350 mm pour le chariot et ses
  extrémités ;
- la réapproche avec deux pierres garées demandait 20 mm de fenêtre à une
  base tolérante à ±15 mm ; le linteau n'avait que 2 mm de marge ; un roulis
  hors du château demandait un centrage à 3–4 mm sans capteur ;
- le basculement d'une pierre sur son arête, rejeté par ADR-059 comme
  dépassant 350 mm, culmine en fait à √(0,32² + 0,11²) = 338,4 mm.

La tête n'existait pas en CAO. Ses axes X et Y ne servaient qu'à garer des
pierres à bord pour un kit de trois tours que l'arbre `castle` ne jouait pas.

**Objectifs.** L'équipe privilégie la fiabilité. Dans un modèle de temps
grossier (profil actuel de `robot.yaml`, détour ×1,25, 4 s par prise ou
dépose), trois murs, le retour et le Graal sur le toit rapportent 59 points en
environ 64 s, quatre murs 67 points en environ 85 s : autant que le plan
d'ADR-059 (67 points en environ 101 s) avec deux axes au lieu de cinq. Le
Graal sur le toit (niveau 4, thème E.2) vaut 25 points sans pierre ; nous le
fabriquons, donc le dessinons pour son mécanisme : il est posé sur une
palette qu'on enfourche. Tours et porte deviennent une
extension, la porte (+15 points sur un mur) seulement si une mise debout fait
ses preuves sur de vraies pierres.

**Décision.**
- **Avant : une plaque pleine sur ascenseur, une rangée de deux ventouses par
  pierre** (ADR-044). Chaque pierre est retenue : deux pierres seulement posées
  sur la première glissent dès 2,9–4,9 m/s² et basculent à 4,9 m/s², ce
  qu'un arrêt brusque dépasse. Ventouses **Piab B35** (Ø35, déjà en CAO) à
  y = ±0,09 m : chaque ventouse reste sur sa pierre jusqu'à 52,5 mm d'écart
  latéral, deux fois l'erreur d'approche supposée ; contre le moment de
  pelage d'une pierre de 180 g dont le centre est à 55 mm de la face, deux Ø35
  tiennent 17 fois sur une surface parfaite, deux Ø20 seulement 3. Un circuit
  par rangée (pompe et vanne sur le châssis, plus sur la plaque levée). La
  plaque glisse sur **un seul rail** : deux rails parallèles sont
  hyperstatiques de degré 5 et coincent.
- **Course de l'ascenseur bornée par la pile.** `galileo_config` refuse un
  ascenseur dont le haut de course, plus sa tolérance, porterait une pile de
  trois pierres au-dessus de 350 mm : `lift.max` vaut 18 mm (330 + 18 + 2).
  Le plafond tient pour toute commande, un réglage de l'écran compris.
- **Arrière : un ascenseur dans une baie, qui pose le Graal sur des
  cliquets.** Un seul axe mesuré, un servo qui tire un câble (descente par le
  poids). Le Graal est posé sur une **palette** de 100 mm à pieds de 12 mm,
  le canal des dents entre eux, posée dans l'axe où le robot recule. Le
  robot recule jusqu'à ce que la palette entre dans une **baie** ouverte à
  l'arrière (110 mm de profondeur, **2 mm de jeu** de chaque côté, bouche
  évasée pour l'erreur d'approche), les dents de 6 mm de l'ascenseur sous
  elle ; le chariot, au fond, sert de **butée**. L'ascenseur la monte tout
  droit au-delà de **cliquets** à 305 mm (plus de 300 mm, thème E.2.b), qu'elle
  relève en passant et qui retombent sous leur poids, puis redescend : la
  palette reste sur les cliquets, libre de tout actionneur. Couper
  l'ascenseur à 100 s ne change rien, la palette ne repose plus sur lui.
- **Les cliquets, dimensionnés par trois contraintes que la simulation a
  montrées.** Articulés dans une poche de la paroi, leur épaisseur (3 mm)
  au-delà de la face, ils s'y replient entièrement : relevés dans la baie, ils
  coinçaient la palette. Leur bout passe 5 mm sous les pieds, encore 3 mm
  palette plaquée de l'autre côté (longueur 10 mm ≥ 2 × jeu + épaisseur +
  3 mm) : avec 10 mm de jeu, une palette décalée de 5 mm passait à côté. Un
  cliquet relevé appuie son bout sur le flanc de la palette et ne retombe
  qu'une fois les pieds plus hauts que ce bout, √(10² − 3²) = 9,5 mm :
  l'ascenseur les dépasse de 12 mm. Les dents montent donc de 9 à 329 mm, et
  le chariot (MGN7C, 22,5 mm) culmine à 347,5 mm, tolérance comprise, sous
  350 mm. Le chariot butée vient du même passage : la base s'arrête à 15 mm
  près, plus que le jeu de la palette en profondeur, et une palette poussée
  trop loin glissait sous le châssis.
- **Placement dans la salle du trône.** Le robot y pivote au départ et y
  revient enfourcher le Graal ; avec un cercle de pivotement de 195 mm de
  rayon (HAL) et la tolérance d'arrivée de la base (15 mm), la salle de
  500 mm ne contient les deux que si le Graal est entre y = 0,82 et 0,855 m
  et le départ 0,245 m au nord de lui. Retenus, avec 10 mm de marge partout :
  départ jaune à (0,25 ; **1,085**), Graal à (0,25 ; 0,83), passages
  nord-sud ; le robot recule de 0,185 m cap nord et finit à (0,25 ; 0,90).
  `galileo_config` le vérifie au chargement, tolérance d'arrivée comprise.
- **Simulation des cliquets : une approximation.** Au pas de 20 ms de
  Gazebo, l'ascenseur monte de 3 mm par pas, autant que le recouvrement des
  cliquets : modélisés en volets articulés, ils laissaient la palette se
  poser sur leur bout ou la traverser selon l'essai (2 réussites sur 5).
  Le système `galileo_simulation::Pawls` en garde l'issue sans le contact :
  une palette qui a dépassé les cliquets de √(longueur² − épaisseur²) dans
  la baie est jointe au châssis quand elle redescend à leur hauteur, à un pas
  de course près ; les cliquets n'y sont qu'une image. Ce qui a dimensionné
  les cliquets (poche, recouvrement, dépassement) vient des essais avec les
  volets articulés ; leur tenue réelle se juge sur une maquette.
- **Châssis.** Le mât avance à x = +0,06 m et le bouton d'arrêt passe à côté
  de lui, hors de la baie ; la roulette arrière devient une paire de part et
  d'autre de la baie.

**Réalisation par étapes.** La plaque (C2) est en place : `robot.gripper`
retrouve trois rangées et une vanne par rangée (`vacuum_low`,
`vacuum_middle`, `vacuum_high`), l'URDF une plaque pleine, la charge
d'ADR-047 ses trois vannes et une seule empreinte chargée. Le thème `castle`
et ses acceptations sont retirés ; `walls` et `test` reprennent les rangées.
Le châssis (C4) est en place : `robot.yaml` v4 avance le mât et le LiDAR à
x = +0,06 m, pose le bouton d'arrêt à côté du mât (y = −0,095 m, au milieu de
la bande que son centre peut occuper entre le mât et le flanc), remplace la
roulette arrière par une paire à (−0,08 ; ±0,101) m (à mi-chemin entre les
roues motrices et la face arrière, et entre la baie et le flanc) et décrit
l'ascenseur (`robot.grail_lift` : baie, cliquets, dents, chariot ;
`rules.min_grail_roof`). Le Graal et son ascenseur (C5) sont dans Gazebo :
`robot.grail` (palette, hauteur, masse, contrôlés contre la règle PAMI F.7),
`grail_pose` dans `field.yaml`, l'actionneur `grail_lift` (`down`, `up`), la
baie découpée dans le châssis de l'URDF, les dents et le chariot butée, les
cliquets du système `Pawls`, le modèle `grail.sdf` porté par les dents par
contact (`grail:=true`), la séquence `GrailToRoof` du thème
`walls` et l'acceptation `test_grail`. `galileo_config` refuse au chargement
des cliquets à 300 mm ou moins, trop courts pour passer sous les pieds au
pire jeu, ou que la palette ne dépasse pas assez pour qu'ils retombent ; des
dents qui ne passent pas sous la palette ou entre ses pieds, ou entrent dans
la table ; un chariot qui monte au-dessus de 350 mm ; une palette qui ne tient
pas dans la baie ; une baie qui atteint la plaque ou les flancs ; une
roulette, une roue, le mât ou le bouton dans la baie ; un Graal hors de la
salle du trône, dans le cercle de pivotement du départ, ou que le robot ne
peut pas enfourcher en restant dans la salle. L'arbre du socle (C6) joue le
Graal en rentrant ; [`status.md`](../project/status.md) dit ce qui est fait.

**Le Graal dans le match (C6).** Joué tel quel, l'arbre `walls` poussait le
Graal dans Gazebo dès son premier trajet (171 mm), puis l'emportait au
recalage (434 mm) : la navigation ne le connaissait pas. Le porter tout le
match n'est pas permis : à 430 mm environ, il ne dépasse les 350 mm que dans
le château (E.2.b, FAQ n° 281). Il est donc pris en fin de match, et évité
jusque-là :
- **Un élément de la table crue** (amende ADR-042). `galileo_config` ajoute
  le Graal de chaque couleur aux éléments de `game_parameters` (rôle
  `grail`, `GameElement.GRAIL`), carré de la palette à `grail_pose`.
  `galileo_game` ne croit debout que celui de la couleur jouée
  (`MatchState.side`), et seulement si l'opérateur le pose (paramètre
  `grail_placed`, l'argument `grail` dans Gazebo) : le thème `test` mène
  sa pile au mur sud à travers la salle du trône ; un match peut se jouer
  sans lui. La séquence de départ, elle, tolère un Graal posé trop tôt : son
  contact ouest se fait à la hauteur de la pose de départ, y = 1,085 (point
  d'approche à 0,228 m de la palette pour 0,195 m ; à y = 1,0 il en était à
  0,156 m et la navigation le refusait), et le chargement refuse un point
  d'approche qui pivoterait dans la palette ou accosterait à travers. Celui de l'adversaire,
  de taille et de place inconnues, vaut 0. La navigation l'évite comme une carrière pleine,
  accostage du recalage compris. `TakeStones place="grail"` le déclare pris
  (`MoveStones` TAKE sur `<couleur>_grail`) : il quitte la table sans entrer
  dans les pierres tenues. Un lieu de thème le sert par `at: grail` (ADR-040),
  nom que `galileo_config` connaît sans `game_map` (`element_names`).
- **Le recul au contact** (amende ADR-044). `NavigateTranslate.contact`
  admet un recul jusqu'à `route.back_contact_reach`, que `galileo_config`
  calcule depuis `robot.yaml` : du Graal juste hors du cercle de pivotement,
  sa demi-diagonale au-delà, à sa palette au milieu de la baie, plus la
  tolérance d'arrivée (0,211 m ; 0 sans baie, donc aucun recul au contact).
  Il peut finir plus près des éléments que le passage ne le permet ; un
  blocage contre le chariot y est le contact cherché. `GrailToRoof` recule
  ainsi de 0,185 m, puis déclare le Graal pris une fois l'ascenseur
  redescendu.
- **L'arbre : une garde de temps par étape.** Une coupe globale qui laisse
  le retour le plus long (20,6 s depuis la carrière sud intérieure) coupait
  le deuxième mur à 77 s, le robot à 14 s de la salle. Chaque étape ne
  commence donc que si sa durée, mesurée dans Gazebo, laisse le retour par
  le Graal depuis là où elle finit (13,6 à 17,3 s), l'ascenseur avant
  (0,9 s) et 1,5 s pour arrêter une étape (`HYPOTHESIS`), arrondi à la
  seconde au-dessus ; une prise compte le mur qui la suit, le robot ne
  prenant le Graal que les mains vides. Mesures : prise sud extérieure
  12,5 s, mur diagonal 14,7 s, recalage 6,7 s, prise sud intérieure 27,2 s,
  mur de façade 20,9 s, prise nord 16,4 s, mur nord 14,6 s ; gardes 45, 33,
  73, 66, 39, 49 et 33 s. Une étape qui déborde est coupée à 17 s (le retour
  simple depuis le fond du tour, 14 s, l'ascenseur et l'arrêt). Sans le
  recalage du milieu du tour (`recalibrated`), aucune pile n'est prise après
  la première : dans Gazebo, la prise sud intérieure manquait alors sa pile.
  Enfin, s'il reste 32 s et les mains vides, `RecalibrateAt` se recale sur
  le bord ouest au nord de la salle (`courtyard_recalibration`, 9,4 à
  11,4 s, puis 17,3 s de retour par le Graal, environ 13 s de plus qu'en
  direct) : sans lui, la dérive d'un match avait laissé un coin arrière du
  robot hors de la salle, le Graal enfourché. Puis l'ascenseur avant monte
  et le robot rentre : les mains vides et s'il reste 19 s, par
  `GrailToRoof` ; sinon, ou en cas d'échec, à `start` ; chargé, il ne peut
  pivoter ni au départ (0,25 m du bord ouest) ni à côté du Graal (rayon
  chargé 0,293 m) : il va à `home_loaded` (0,305 ; 1,19), en partie dans la
  salle (retour partiel). L'éditeur représente ce retour (`Plan.home_by`,
  sa garde de temps et ses drapeaux, `Plan.home_otherwise`) ; il ne le
  modifie pas encore à l'écran.
- **Amendement (28 octobre 2026) : murs tant que le temps le permet, un
  seul recalage.** À 0,7 m/s (ADR-059), le recalage du milieu du tour
  n'est plus fait : les piles suivantes sont prises sans lui dans Gazebo.
  Quatre murs prennent 106 s, et le dernier des deux diagonales et du mur
  avant ferme le château : il ne se pose que depuis l'extérieur, et la
  navigation ne trouve plus de route vers la salle. Le tour enchaîne donc
  le mur diagonal sud (24,8 s), le mur nord (prise nord 13 s, mur 12,4 s)
  et le mur diagonal nord depuis les douves (`wall_north_diagonal`,
  0,817 ; 1,567 ; −135°, 22,6 s plus 5 s pour rentrer dans la cour), le mur
  avant restant libre. Chaque garde laisse le recalage (32 s) et l'arrêt :
  59, 47, 59, 46, 61 et 49 s. Le seul recalage reste `RecalibrateAt` sur
  `courtyard_recalibration`, descendu à y = 1,25 pour rester hors du mur
  nord construit (10,7 s, puis 15,2 s pour le Graal). Mesuré : deux murs,
  le recalage et le Graal en 72,6 s ; le troisième mur est sauté.
- **Amendement (29 octobre 2026) : départ du coin nord, profil plus rapide,
  trois murs.** Le Graal reste en (0,25 ; 0,83) et peut être posé dès la
  préparation : l'opérateur pose le robot au coin **nord** de sa couleur
  (0,25 ; 1,75), la séquence accoste le bord nord puis le bord ouest à
  y = 1,085 et rejoint la pose de départ sans jamais passer sur le Graal ;
  dans Gazebo avec l'écran, `grail:=auto` le pose dès le lancement. Profil
  `HYPOTHESIS` : 1 m/s, 3 rad/s, 0,8 m/s², 4 rad/s², 0,6 m/s et 2 rad/s
  chargé (à 1,6 m/s², la prise au contact écrasait la pile contre la
  bordure). Le tour : mur diagonal sud, mur nord, mur diagonal nord depuis
  les douves puis retour dans la cour (`BuildWallFromMoat`) ; le mur avant
  reste libre, le Graal ne laissant dans la cour aucune place pour pivoter
  chargé avant de le poser, et posé de l'extérieur il enfermerait le robot
  dehors. Une prise ne commence que si le mur qui la suit et le Graal
  tiennent encore. Mesuré : trois murs, le recalage et le Graal en 92 s.
  Les actionneurs simulés sont jugés en temps simulé (horloge du nœud) :
  au temps du système, une simulation ralentie faisait croire bloqué un
  ascenseur à peine parti, retenu ensuite en bas sous sa pile. Point
  ouvert : dans Gazebo, l'ascenseur avant reste parfois collé en bas après
  une prise (environ un match sur trois), sans appui de la pile contre la
  bordure ; cause non trouvée.
- **Amendement (29 octobre 2026) : le mur avant posé de l'intérieur, plus
  de passage par les douves.** Mesuré dans Gazebo, le recalage avant le
  Graal n'était jamais joué, et le tour perdait son temps en détours :
  - la troisième prise visait `quarry_north_inner`, où le robot chargé,
    aspiré contre le bord nord, ne peut ni reculer (la carrière centrale
    nord est trop près, à quelques centimètres d'arrivée près) ni pivoter
    (0,24 m du bord pour un rayon chargé de 0,293 m) ; le mur des douves
    n'était posé qu'en repartant vers `quarry_center_north` la pile aux
    ventouses, et le temps perdu sautait le recalage ;
  - posé depuis les douves, le mur diagonal nord fermait la cour : 5 points
    de passage et 22 s pour rentrer jusqu'au recalage ;
  - au départ, la première carrière (sud) obligeait à contourner le Graal.
  Le tour devient : pile nord extérieure au mur nord, pile sud extérieure
  au mur diagonal sud, pile centrale nord (réessayée si bloquée) au **mur
  avant**, posé de l'intérieur de la cour en (0,67 ; 1,085 ; 0°), puis le
  recalage et le Graal. Le premier trajet va droit au nord, loin du Graal.
  Les lieux ont été cherchés par le planificateur de la navigation, la pile
  tenue modélisée à 0,18 m devant l'axe (0,32 × 0,11 m). Au mur avant, le
  cap 0° pose la pile parallèle à la zone (87 % de sa projection dedans,
  92° mesurés dans Gazebo pour une zone à 90°) ; un cap de −15° en couvrait
  99 % mais la posait de travers, et plus au sud le mur diagonal sud empêche
  de pivoter chargé. Le château reste ouvert au nord-est et chaque trajet
  tient en un seul point de passage.
  `BuildWallFromMoat` est retirée. `wall_south` (le long du bord sud) a été
  écarté : de l'intérieur, le Graal empêche d'y pivoter chargé, et posé de
  la bande sud, il y enferme le robot. Un recalage au milieu du tour aussi :
  le reste du tour laissait 24 mm d'erreur latérale à l'enfourchage, plus
  que les 2 mm de jeu de la palette, et le Graal était poussé. Mesuré, deux
  matchs : murs posés à 16,5, 35 et 54 s, recalage à 64 s, Graal monté à
  72 s, arbre fini à 77 s (contre 90 s), `test_strategy` (pierres dans les
  zones de mur sur la vérité Gazebo) et `test_walls_grail` passent. Les
  gardes de temps n'ont pas changé : il reste environ 20 s inutilisées, et
  elles ne suffisent pas à une quatrième pile. Aucun quatrième mur n'est
  faisable (diagonale nord ou mur sud, depuis toute carrière restante, sans
  pivot chargé dégagé ou sans retour au Graal) ; une pile posée en partie
  sur la zone de tour nord coûterait environ 20 s pour 3 points au mieux
  et ferait sauter le recalage, donc le Graal. Ces 20 s restent une marge
  pour le robot réel, plus lent et gêné par l'adversaire.
  L'éditeur ne trace ni le Graal ni les murs construits : il ne montre pas
  ces détours.
- **Lieux du thème revus.** Les murs construits sont des obstacles
  (ADR-042) : `wall_front` passe à y = 1,085, hors du cercle de pivotement
  chargé autour du mur diagonal (0,226 m à y = 1,0), et `wall_south_diagonal`
  glisse de 80 mm vers le nord-est, hors de celui du Graal (0,260 m) ; les
  deux refus coûtaient un mur. La stratégie journalise désormais le détail
  de chaque échec (`motion failed (refused): target lies…`).
- **Acceptation** `test_walls_grail` : un match entier avec le Graal posé,
  au moins un mur, le Graal déclaré pris et, sur la vérité Gazebo, sur les
  cliquets dans la baie, le robot entier dans la salle du trône.

La procédure de préparation pose le Graal **après** la séquence de départ
(README), qui ne peut pas se jouer avec lui. Sans Graal posé, `GrailToRoof`
échoue à sa déclaration et l'arbre `walls` rentre à `start`, environ 10 s
plus tard.

**Hypothèses** (marquées `HYPOTHESIS` dans `robot.yaml`) : tenue des B35 sur le
carton et sur le tag ArUco, jeu de soufflet `cup_reach`, profondeur de la
tranche avant, masse de la plaque (0,4 kg), `carry` à 15 mm (à fixer d'après
la plus haute pierre mesurée : 350 mm − 3 × H − tolérance), erreur latérale
d'approche de ±25 mm.

**Limites.** Rien n'est validé physiquement. La FAQ doit dire si des
cliquets qui retiennent la palette par-dessous, sans la serrer ni l'empêcher
d'être soulevée, sont un support ou un « moyen de fixation » ; s'ils sont
refusés, le Graal se limite aux 5 points de présence au château. L'ascenseur
est serré : 2,5 mm sous 350 mm pour un chariot de 22,5 mm, un rail de 3 à
350 mm, des poulies ou un treuil aux extrémités ; la baie prend 110 × 104 mm
sur toute la hauteur de l'arrière du châssis. Les 2 mm de jeu latéral
supposent une bouche évasée qui recentre la palette malgré l'erreur
d'approche ; Gazebo, où la base arrive à 1 mm près, ne la modélise pas. Les
cliquets y sont une approximation (système `Pawls`) ; leur tenue réelle est
à essayer sur une maquette. Un banc doit mesurer les pierres
(cotes, masse) et les B35 (dépression, temps de prise, arrachement,
cisaillement, pelage, lâcher) ; il dira aussi s'il faut un circuit par
ventouse. La CAO doit loger les deux modules avec les roues, roues folles,
batterie, cartes et le pied du mât. La FAQ doit dire si le Graal compte 5
points sans être déplacé, ce que « ne pas bloquer la balise adverse » impose
à sa hauteur, et si le masquage d'un secteur du LiDAR par le Graal en fin de
match est admis. La prise reste `COMMANDED` : les vacuostats viendront après
le banc, avec leur propre ADR, puisqu'ils changent ce que rend une vanne
(ADR-033). Gazebo ne prouve ni l'adhérence sur le carton, ni l'absence
d'interférences internes.

**Alternatives rejetées.**
- *La tête d'ADR-059* : voir le contexte.
- *Une pince qui serre la pile par ses bouts* : pas de vide, et elle centre la
  pile, mais l'ouverture pour ±25 mm d'erreur porte la largeur à environ
  400 mm, soit 200 mm de long au départ (périmètre 1200 mm), sauf mâchoires
  repliables, un axe de plus.
- *Tenir la pierre du haut et celle du bas, celle du milieu en sandwich* : son
  frottement (environ 1 N) égale à peine l'inertie d'un arrêt à 10 m/s²
  (0,9 N).
- *Ventouses Ø20* : marge de pelage 3,2 en théorie, moins sur le carton.
- *Un bras en parallélogramme (ou gardé horizontal par une courroie) qui
  dépose le Graal sur le toit*, d'abord retenu : calculé sur le Graal et non
  plus sur le bras seul, le Graal traverse le haut arrière du châssis de
  44 mm et arrive par-dessous, si bien que des appuis fixes ne peuvent pas le
  recevoir. Aucun bras à un pivot ne le pose par-dessus en restant sous
  350 mm avec 150 mm de dépassement arrière au plus.
- *Un arc suivi d'une glissière horizontale* : sans géométrie si les deux axes
  bougent l'un après l'autre ; possible s'ils bougent ensemble (pivot à
  (0,025 ; 0,175) m, bras de 180 mm, glissière de 115 mm), mais deux
  actionneurs coordonnés, que le contrat des actionneurs ne sait pas faire.
- *Un ascenseur derrière le robot, puis un transfert au-dessus du toit* : le
  transfert ne tient ni sur le chariot (34 mm) ni par une bascule du mât, qui
  redescend le Graal de 20 mm. *Télescopique* : le haut de l'étage mobile
  vaut la course totale plus le chariot, la même limite.
- *Un bras à un pivot* : le Graal s'incline d'environ 60°.

## ADR-061 — Le temps des déplacements se mesure : banc de référence, approche plus franche, actionneurs simulés mesurés

> **Adoptée (octobre 2026).** Précise ADR-052 (réglage de la loi) et ADR-057
> (`galileo_hal_sim`). Ne touche pas ADR-004 : le mouvement reste en trois
> temps.

**Contexte.** Les déplacements semblaient perdre leur temps en arrêts entre
commandes. L'audit de la chaîne (navigation → `GoToPose` → carte moteurs)
confirme qu'elle est faite de mouvements indépendants : la navigation attend
chaque waypoint (`_follow`), le HAL refuse un but pendant un mouvement, et
`motion.c` freine jusqu'à zéro sur chaque cible puis pivote sur place. Un
banc dans Gazebo (six trajets entre lieux du tour, temps simulé, vitesse de
`odom`) chiffre le reste : sur 47,7 s, 24,9 s de rotation sur place, 21,8 s
de translation, mais seulement 0,9 s d'arrêt complet (cinq fois 0,13 s) :
les temps morts entre commandes ne sont pas le problème.

**Décision.**
- **`k_lin` passe de 1,5 à 3.** La vitesse vaut `min(k · reste,
  √(2 · a · reste))` ; à 1,5, le terme proportionnel prenait la main dès
  0,71 m de la cible, d'où une approche exponentielle. Balayé avec le vrai
  `motion.c` au pas de 20 ms (modèle cinématique, sans retard des moteurs),
  l'arrêt reste à 0,4 mm près jusqu'à 3 et passe à 3,5 mm à 4. Mesuré dans
  Gazebo, deux fois : 47,7 → 42,2 s (−11,4 %), translation 21,8 → 16,5 s,
  erreurs d'arrivée vraies inchangées. `k_ang` (rotations) reste à 3 : à 4,
  le modèle gagne environ 10 s mais l'erreur de cap passe de 0,0004 à
  0,0044 rad, au-delà du test de 0,002 rad ; c'est une décision de précision
  à prendre à part.
- **Les actionneurs simulés mesurés lisent Gazebo.** Le passage à 3 a fait
  échouer `test_grail` : les dents montaient dans Gazebo avec quelques
  centimètres de retard sur la rampe de `galileo_hal_sim`, qui les disait
  arrivées, et la palette redescendait avant d'avoir dépassé les cliquets.
  Aucune consigne n'était perdue (les 215 consignes publiées arrivaient toutes
  à Gazebo). Désormais, le système `JointStatePublisher` publie `lift_joint`
  et `grail_lift_joint` sur `sim/joint_states`, et `SimulatedMechanisms`
  mesure un actionneur par sa liaison (`joints.actuators`, `joints.names`,
  fournis par le lancement) dès que Gazebo l'a prise en main, c'est-à-dire
  vue une fois à la tolérance près de la position de la carte simulée : au
  démarrage, tant que le pont n'a pas transmis de première consigne,
  l'ascenseur avant repose où le robot s'est posé (−6 mm) et c'est encore le
  modèle qui répond. Ensuite, `REACHED` veut dire arrivé dans Gazebo, comme
  la recopie d'un servo sur le robot. L'ascenseur avant reçoit le gain de
  celui du Graal (`p_gain` 25). La montée du Graal dure environ 1,3 s de plus
  qu'annoncé avant. Une fois sur trois matchs avec le Graal, la mesure a
  révélé des dents bloquées à 40 mm (« not reached in time ») : la palette
  entrée de travers dans une baie à 2 mm de jeu, la bouche évasée n'étant
  pas modélisée (ADR-060) ; l'arbre rentre alors à `start`.

**Banc de référence** (`route_bench`, à reprendre sur le robot réel) : même
parcours, au moins deux passages, temps total, temps à l'arrêt, en rotation
et en translation, nombre d'arrêts, erreur vraie à chaque lieu, vitesse de
pointe. Une optimisation n'est retenue que si elle gagne au moins 10 %, sans
plus de 2 mm d'erreur moyenne en plus par lieu, sans dépasser les limites du
profil et sans casser la suite d'acceptation.

**Ensuite, par ordre de coût.** `k_ang` et la queue des rotations (précision
à décider) ; un cap final facultatif là où l'arbre n'en a pas besoin
(contrat de `NavigateTo`) ; passer les coins de contournement sans s'arrêter,
ce qui demande d'envoyer la route entière à la carte, une vitesse non nulle
aux transitions, un suivi de trajectoire et un nouveau calcul de l'emprise
balayée en virage, et rouvre ADR-004.

**Limites.** Tout est mesuré dans Gazebo, dont les moteurs n'ont ni le retard
des MKS SERVO42D ni le patinage : la précision d'arrêt avec `k_lin` = 3 est
à vérifier sur la mécanique. Les gardes de temps de l'arbre `walls`
(ADR-060) ont été mesurées avant ces deux changements.

## ADR-062 — Des allures nommées : rapide par défaut, lent au contact

> **Adoptée (octobre 2026).** Précise ADR-004 (actions de mouvement), ADR-032
> (feuilles relayées par la navigation) et ADR-047 (plafonds). Ne touche ni
> le firmware ni le catalogue CAN : `motion_caps` portait déjà des plafonds
> par mouvement.

**Contexte.** Un seul profil réglait tout : le relever pour tenir trois murs
et le Graal (ADR-060, amendement) faisait toucher une pile de carrière à
environ 0,4 m/s (`√(2 · 0,8 · 0,11)`), et la palette du Graal à peu près
autant en reculant ; à 1,6 m/s², la prise écrasait la pile contre la
bordure. Seule la charge abaissait l'allure, et une approche se fait à vide.

**Décision.**
- **`robot.paces` dans `robot.yaml`** : des allures nommées, chacune un
  ou plusieurs plafonds (`linear_speed`, `angular_speed`,
  `linear_acceleration`, `angular_acceleration`) ; un plafond omis garde la
  valeur du profil. Vérifiées au chargement : aucun au-dessus du profil de la
  carte (il ne s'appliquerait jamais), aucune vitesse sous `v_min`/`w_min`.
  Première allure : `approach` (0,15 m/s, 0,5 m/s²), `HYPOTHESIS`.
- **Sans allure, le profil entier** : le déplacement rapide de base reste
  le défaut, rien à écrire dans l'arbre.
- **`string pace`** sur `GoToPose`, `Translate`, `Rotate` et leurs
  pendants de navigation ; vide = profil entier. La navigation le relaie à
  chaque mouvement HAL de l'action (waypoints, dégagement d'un mur compris).
  Le HAL **rejette** un nom inconnu à l'admission, puis passe à `begin` le
  profil abaissé aux plafonds de la charge **et** de l'allure, le plus
  strict l'emportant : une allure ne relève jamais une limite. Un recalage
  garde son profil d'accostage, sur la carte (ADR-053).
- **Feuilles** `NavigateTo`, `Translate` et `Rotate` : port `pace`,
  littéral (un paramètre de séquence est un lieu), refusé au démarrage s'il
  n'est pas dans `robot.yaml`, comme un actionneur (ADR-033).
- **Éditeur** : allure choisie dans le dialogue d'un mouvement, écrite,
  relue, vérifiée et chronométrée.
- `TakeStack` et `GrailToRoof` font leur approche au contact en `approach`.

**Rejeté.** Des plafonds chiffrés dans l'arbre (des nombres que rien ne
vérifie, et une deuxième source des allures) ; une allure implicite pour
tout contact (moins de code, mais un choix caché à la stratégie, et rien pour
les autres cas) ; une allure limitée au dernier tronçon d'un `NavigateTo`
(à rouvrir si une arrivée lente sur un lieu lointain devient utile).

**Limites.** Les valeurs d'`approach` sont à mesurer sur la mécanique : une
pile qui glisse, une palette qui entre de travers. La détection de blocage
(`stall_window`, 5 mm en 0,6 s) reste valable jusqu'à environ 0,01 m/s.

## ADR-063 — La plaque ne descend jamais à moins de 3 mm du sol ; un actionneur pas en place empêche d'armer

> **Adoptée (octobre 2026).** Précise ADR-044 (plaque du préhenseur),
> ADR-061 (actionneurs simulés mesurés) et ADR-029/033 (armement,
> actionneurs).

**Contexte.** Dans Gazebo, le match `walls` échouait presque à chaque coup
sur sa première prise : la plaque ne montait pas (« lift: stopped at -0.000,
0.015 not reached in time »), le robot restait chargé et plus large, et tout
le reste était refusé. Mesuré sur `sim/joint_states` : suivie en vitesse, la
liaison descendait sous 0 à chaque `down` (jusqu'à −5 mm sans charge), et sa
butée, un centimètre plus bas, laissait la plaque, à 5 mm de la table, s'y
poser et y frotter quand le robot roulait ; posée sur sa butée, elle n'en
repartait plus. Une première hypothèse, la pile serrée contre la bordure,
est écartée : la panne se produisait loin de tout bord et sans pile.

**Décision.**
- **Garde au sol** : la plaque ne descend jamais à moins de
  `gripper.floor_clearance` (3 mm) du sol, la butée mécanique de l'ascenseur,
  vérifiée au chargement (`0 < floor_clearance <= bottom_z`). Gazebo pose la
  butée basse de `lift_joint` à cette hauteur.
- **Position basse à 13 mm** (`bottom_z`, au lieu de 5) : 10 mm au-dessus de
  la butée, ce que la plaque peut descendre sous sa consigne (jeu, poids
  d'une pile ; dans Gazebo, le dépassement du suivi en vitesse) ne l'y amène
  jamais. Les ventouses gardent leurs hauteurs ; la plaque couvre toujours
  la pierre du bas et les bordures.
- **Rejeté** : l'ascenseur simulé suivi en effort (PID). Il suivait sa rampe
  sans dépasser, mais bloquait dans Gazebo l'ascenseur du Graal vers 0,20 m
  (cause non trouvée) ; et une butée à 2 mm sous `down` en suivi de vitesse,
  où la plaque tombée au démarrage restait collée.
- `ActuatorState.in_place` : mesuré à sa consigne à la tolérance près, ou
  en boucle ouverte course finie. `galileo_match` refuse d'armer tant qu'un
  actionneur ne l'est pas (« actionneur pas en place : lift »), sur le robot
  comme dans Gazebo.

**Limites.** La carte simulée répond par son modèle tant que la liaison
n'a pas été vue à sa position : `in_place` n'y voit pas une plaque tombée
sur sa butée au démarrage. Le jeu réel sous la consigne est à mesurer sur la
crémaillère ; 10 mm est la marge que Gazebo demande.

---

## ADR-064 — L'éditeur de stratégie essaie le thème dans Gazebo, et passe lieux et séquences d'un thème à l'autre

> **Adoptée (octobre 2026).** Précise ADR-026 (clients des interfaces
> publiques), ADR-030/031 (thèmes, séquences) et ADR-013/014 (bringup sim).

**Contexte.** Mettre au point un thème demandait d'enregistrer, reconstruire
ou relancer le bringup, puis de jouer la séquence depuis l'écran opérateur.
Les séquences et les lieux utiles à plusieurs thèmes se recopiaient à la
main d'un dossier à l'autre. La liste des paramètres de thèmes du moteur
était écrite deux fois (bringup sim et validation de l'éditeur).

**Décision.**
- **Une source pour les paramètres des thèmes** :
  `ProjectConfig.strategy_themes_parameters(themes, theme)` (fichiers
  `tree.xml`, `sequences/*.xml`, lieux miroités) sert le bringup sim, la
  validation de l'éditeur et le moteur que l'éditeur lance.
- **`strategy:=false`** dans `galileo_sim_bringup` : le bringup ne lance pas
  le moteur de stratégie, qui n'est alors pas critique. Défaut `true`,
  inchangé.
- **`strategy_editor --sim`** lance Gazebo ainsi, Graal posé (`grail:=true`),
  à côté de l'éditeur ;
  l'éditeur y fait tourner le moteur sur ses **thèmes sources** et le
  relance à chaque enregistrement (un seul moteur à la fois). Si un bringup
  lancé à part a son propre moteur, l'éditeur le voit (`strategy/state`
  publié par un autre) et ne recharge rien.
- **L'éditeur est un client des interfaces publiques**, comme l'écran
  (ADR-026) : sous la table, « Au départ » (fin du match par l'arrêt
  d'urgence relâché aussitôt, nouveau match, actionneurs à leur position
  initiale, pompes d'abord, mains simulées, séquence de départ),
  « ▶ Séquence » (`strategy/run_sequence`, la séquence de l'onglet au lieu
  sélectionné ou l'étape choisie du plan), « ▶ Match » (au départ d'abord
  si l'armement est bloqué, puis armer, tirette simulée), « ■ Arrêter ».
  Chaque essai enregistre d'abord : le moteur ne joue que ce qui est écrit.
  La pose publiée (`localization/state`) est dessinée sur la table avec sa
  trace ; jamais la vérité Gazebo (ADR-019).
- **Importer d'un autre thème** : lieux et séquences cochés ; une séquence
  importée apporte les lieux qu'elle nomme elle-même, avec leur mur et leur
  élément ; ce qui diffère ici est gardé sauf « Remplacer » ; une séquence
  écrite à la main n'est jamais copiée ni remplacée. Une étape d'annulation,
  rien d'écrit avant l'enregistrement.

**Limites.** L'éditeur ne joue que le côté choisi par le match ; ses lieux
restent jaunes.

*Amendement (30 octobre 2026).* Choisir une couleur à l'écran (ADR-026)
prépare toute la table : nouveau match ou désarmement, couleur, actionneurs
à leur position initiale (pompes d'abord), puis les mains simulées
(`sim/place_robot`) : robot au coin, pierres, et Graal décroché des cliquets
(`Pawls` relâche sa liaison sur demande) dans la salle du trône de la
couleur. « Au départ » de l'éditeur reprend les mêmes mains. Sur le robot
réel, seuls le match, la couleur et les actionneurs sont concernés. Gazebo et le moteur lancés par l'éditeur s'arrêtent avec lui.

---

## ADR-065 — Recalage par la face arrière, sur deux fins de course lus par la carte moteurs

> **Adoptée (31 octobre 2026).** Révise ADR-020/022/053 (accostage sans
> capteur, gardé en repli), rouvre ADR-028 (enveloppe en match) comme elle le
> prévoyait, lève le refus de recalage en charge d'ADR-047.

**Contexte.** Le recalage pousse aujourd'hui la face avant, c'est-à-dire la
plaque du préhenseur, contre la bordure, et la carte déduit le contact d'une
perte de progression des roues folles : un blocage prouve un obstacle, pas le
mur, et le cap n'est que supposé aligné. La mécanique pose deux fins de course
à l'arrière, côté libre du robot, l'avant étant pris par la pince.

**Décision.**
- **Capteurs** : deux fins de course à levier, en bas des deux bords de la
  face arrière, câblés en **NC** (un fil coupé se voit) sur deux GPIO libres
  de la carte moteurs G473. Hauteur entre la garde au sol (35 mm) et le haut
  de la bordure (70 mm) ; en largeur, hors de la baie du Graal
  (|y| ≤ 0,052 m) et des roulettes arrière (y = ±0,101 m), vers y = ±0,13 m ;
  le levier commute quelques millimètres avant la face. Cotes dans
  `robot.yaml`, `HYPOTHESIS` jusqu'à la CAO.
- **Recalage par l'arrière seulement** : le robot tourne le dos au bord et
  recule à `docking.approach_speed`. La face de contact du recalage devient
  la face arrière ; la face avant ne sert plus qu'aux approches de la pince
  (`TakeStack`), qui restent sans capteur (blocage cherché, ADR-062).
- **La carte juge** (ADR-015, ADR-053) : elle lit les deux leviers dans sa
  boucle et arrête la poussée dès le contact, sans attendre le Pi. Un seul
  levier appuyé : elle pivote autour de lui, borné par
  `docking.max_heading_error`, jusqu'au second ; sinon `CONTACT_UNCONFIRMED`.
- **`CONTACT_CONFIRMED`**, nouveau verdict : les deux leviers appuyés, arrêt
  dans la fenêtre où le bord doit être (`max_contact_error`). La coordonnée
  normale et le cap sont **mesurés** ; la tangentielle n'est jamais corrigée.
  La fenêtre reste exigée : deux leviers appuyés peuvent aussi être le flanc
  plat d'un adversaire.
- **Enveloppe** (ADR-028 rouverte) : un contact confirmé la resserre en
  normale et en cap, en match comme au départ ; un contact inféré ne la
  réduit toujours pas.
- **Repli sans capteur** : un levier déjà appuyé quand le robot commence à
  reculer (fil coupé, ou robot déjà plaqué) ne compte pas tant qu'il n'a pas
  été vu relâché ; si aucun levier ne confirme, l'accostage actuel s'applique
  (`CONTACT_INFERRED`, progression des roues folles), et un blocage dans la
  fenêtre sans aucun levier appuyé signale le défaut. Les MKS SERVO42D ne publient pas
  d'effort ; leur erreur d'angle ou leur protection de blocage pourraient
  s'y ajouter comme indice, après mesure au banc.
- **Recalage en charge permis** : une pile tenue à l'avant ne touche pas la
  face arrière. La rotation qui tourne le dos au bord reste admise sur
  l'empreinte chargée (ADR-047) ; plafonds d'allure inchangés.
- **Contrat** : catalogue CAN (état des leviers et verdict dans
  `dock_result`, défaut des leviers), firmware (`dock.c`), HAL et contrat
  partagé ; la séquence de départ accoste ses deux bords en reculant.
- **Sim-first** : deux capteurs de contact Gazebo à l'arrière du châssis,
  lus par `galileo_sim_motors::MotorBoard` comme les GPIO de la carte
  (et par `host/model` pour les tests de scénario) ; acceptance de la
  séquence de départ et d'un recalage en match, chargé.

**Mise en œuvre.**
- `robot.yaml` : `robot.docking.switch_y` (0,13 m), `switch_z` (0,05 m),
  `trigger_reach` (2 mm), `switch_tolerance` (2 mm), `HYPOTHESIS`, vérifiés au
  chargement (dans la largeur, hors de la baie, sous les bordures, plus serrés
  que la fenêtre) et compilés dans `robot_params.h`. `robot.dock_offset` (la
  face arrière) remplace `bumper_offset` dans tout ce qui accoste ;
  `WallContact.heading` est le cap dos au bord, `push` le sens de l'approche.
- Firmware : leviers lus chaque milliseconde (`app_io_t.dock_switch`,
  PC6/PC7 sur J11, NC à la masse, pull-up : à confirmer sur le câblage) ;
  un appui ne compte que vu venir (relâché puis appuyé), tenu 100 ms ; deux
  appuyés : fin, verdict `confirmed` ; un seul pendant l'approche : roues
  arrêtées à la milliseconde, puis pivot (`motion_start_pivot`, rotation
  dont la vitesse linéaire tient le levier sur le bord) ; blocage sans levier
  appuyé : `inferred`, `DOCK_SWITCHES` en avertissement. Enveloppe
  `envelope_measured` sur un contact confirmé.
- Catalogue : `dock_verdict.confirmed`, bits `rear_left_switch` /
  `rear_right_switch` du heartbeat, item `dock_switches` de la santé.
- Pi : `MotionOutcome.CONTACT_CONFIRMED` (18), `contact_evidence` publié,
  admission en charge, navigation qui approche dos au bord et se dégage du
  mur dans le sens qui l'en éloigne ; la séquence de départ ne déclare jamais
  une enveloppe plus large que celle que les leviers ont mesurée.
- Gazebo : un lien sans frottement par levier, dépassant la face de
  `trigger_reach` ; `MotorBoard` lit ses contacts comme l'entrée de la carte.
  Acceptation `test_recalibration` : contact confirmé au mur, puis panneau
  plat à 6 cm du mur qui appuie les deux leviers, confirmé par la carte,
  rejeté par la localisation, pose restaurée.

**Limites.** Pivoter sur un levier frotte le coin contre le bord : à
vérifier sur la mécanique. La position des leviers, leur course et leurs
broches sont à relever ; la précision du cap mesuré (≈ 15 mrad pour 2 mm sur
0,26 m) aussi.

*Amendement (26 décembre 2026).* Le pivot décollait le levier appuyé. À son départ, le PI
de vitesse comparait la mesure d'avant l'arrêt (−0,12 m/s) à une consigne remise à zéro
et poussait le robot vers l'avant ; et quand l'appui tombait sur la milliseconde d'un pas
de contrôle, la première consigne, nulle, remplaçait l'arrêt immédiat par une rampe. Avec
la géométrie d'ADR-067, le levier restait relâché plus de 100 ms : `CONTACT_UNCONFIRMED`.
La première mesure après une remise à zéro n'est plus une erreur de vitesse, et un
mouvement né dans la milliseconde attend la période suivante pour commander.

**On reviendrait dessus si** les leviers se montraient peu fiables au banc
(repli permanent), ou si un recalage par l'avant devenait nécessaire.

---

## ADR-066 — Trois ToF sur la pince : s'arrêter devant une pile, et s'y recaler sur un axe

> **Adoptée (31 octobre 2026).** Précise ADR-044/060 (préhenseur), ADR-062
> (approche au contact), ADR-053 (la carte juge et corrige) ; déplace les
> fins de course d'ADR-065 de PC6/PC7 vers PC10/PC9.

**Contexte.** `TakeStack` approchait une pile jusqu'au blocage : la plaque
poussait la pile contre la bordure. Trois VL53L4CD, un par rangée de
ventouses, voient la pierre en face de chaque rangée ; les arbitres posent
les piles avec précision : la face d'une pile, droit devant, dit où se tient
le robot sur l'axe qui la traverse.

**Décision.**
- **Capteurs** : un VL53L4CD par rangée, sur l'axe de la plaque, à la hauteur
  de sa rangée, en retrait de `robot.gripper.tof.recess` derrière la face
  (`HYPOTHESIS` jusqu'à la CAO). Lus par la **carte moteurs G473**, sur
  l'**I2C4 (PC6/PC7 de J11)** ; un XSHUT par capteur (PC15, PB10, PB14), pour
  les sortir un à un de leur arrêt et leur donner leur adresse (0x30, 0x31,
  0x32). Pilote : la ULD de ST portée en C (`vl53l4cd.c`, BSD-3, séquences et
  configuration de ST inchangées), budget de 10 ms en continu, un capteur lu
  par créneau d'une milliseconde. Les leviers d'ADR-065 passent sur PC10/PC9.
- **Approche** (`motion_approach`) : une translation en avant que la carte
  arrête dès qu'une rangée voit la face à `stop_distance` (4 mm, sous
  `cup_reach`), sans pousser ; rien vu, un blocage l'arrête comme avant.
  Côté Pi, `Translate.sensed` ; la navigation le pose sur toute translation
  au contact vers l'avant : `TakeStack` en profite sans changer d'arbre.
- **Recalage pendant la prise** : le HAL cherche une pile de carrière
  (`landmarks.*`, les empreintes initiales de `game_map`) droit devant,
  d'aplomb à `max_heading_error` près, l'axe du robot dans sa largeur, et
  envoie à la carte où se tiendrait le robot plaque contre sa face. La carte
  corrige **cet axe seulement, jamais le cap** (les capteurs sont l'un
  au-dessus de l'autre) si les trois rangées voient la face et concordent à
  deux précisions près, si le cap est d'aplomb et si l'écart tient dans
  l'enveloppe plus la tolérance du repère ; l'enveloppe de cet axe devient
  le plus petit de la sienne et de `tof.accuracy + placement_tolerance`
  (`field.yaml`, 2 mm, `HYPOTHESIS`). Sinon, rien n'est corrigé et la prise
  continue. Verdicts : `measured`, `stopped`, `stalled`, `travelled`.
- **Diagnostic** : `gripper_ranges` (heartbeat, 10 Hz) donne ce que voit
  chaque rangée ; item `tof_sensors` de la santé (un capteur absent
  avertit, l'approche retombe sur le blocage).
- **Carrière vide** : rien de neuf pour l'instant ; la séquence échoue comme
  avant, la table crue reste déduite des seules actions (ADR-042).
- **Simulation** : sur PC, un modèle de registres des trois capteurs et les
  rayons du robot cinématique contre piles et bordures ; dans Gazebo,
  `MotorBoard` lance trois rayons depuis la plaque contre les pierres (où
  que la physique les ait mises) et, sous 70 mm, contre les bordures. Les
  adversaires et le Graal n'y sont pas vus.

**Limites.** Le BSP (I2C4, broches, horloge) n'a pas été compilé pour l'ARM
dans cette session. La ToF du bas voit aussi la bordure : une approche le
long d'un bord s'y arrête, ce qui est voulu, mais une seule rangée ne
corrige jamais rien. La lecture d'arrêt date au plus d'un créneau (≈ 1,5 mm à
l'allure d'approche), sous la précision du capteur. Dans Gazebo les pierres
sont exactement à leur place : le rejet d'une pile déplacée n'y est testé
que sur PC.

**On reviendrait dessus si** la précision mesurée au banc dépassait le
centimètre, ou si l'on voulait que la table crue retienne une carrière vue
vide (rouvrir ADR-042).

## ADR-067 — Le robot de la CAO : `robot.yaml` v5 la suit, l'URDF en porte les pièces, sans Graal

**Contexte.** `robot.yaml` (v4) décrivait le robot d'ADR-060 : 250 × 300 mm,
garde au sol 35 mm, roues Ø70 à 220 mm, trois roulettes à bille, roues folles
Ø60 à 200 mm, une baie du Graal à l'arrière. La CAO
(`mechanical/ROBOT.SLDASM`) est autre : plaque de 330 mm à 2,5 mm du sol,
roues Banebots Ø73 à 180 mm, quatre patins d'angle à 0,5 mm de la table, roues
folles Ø80 à 323 mm, plaque à ventouses de 240 × 250 mm, ventouses à ±100 mm,
microswitchs sur les patins arrière à ±145 mm, et les berceaux des moteurs là
où passait la baie du Graal. L'URDF n'en montrait que des boîtes.

**Décision.**
- `robot.yaml` passe en **v5** et sa géométrie suit la CAO : empreinte de
  −113 à +146,4 mm sur 330 mm, faîte à 337,5 mm, roues, roues folles,
  plaque (`gripper.width_y` nouveau, `cup_spacing` 0,2 m, `bottom_z` 40 mm et
  butée `floor_clearance` 30 mm pour garder les rangées des piles), leviers de
  recalage (`switch_y` 0,145 m, `switch_z` 22 mm), LiDAR à 380 mm du sol. La
  section `caster` devient `skids`, les quatre patins.
- **Pas de Graal** : la CAO n'a ni baie, ni ascenseur, ni cliquets. Les
  sections `grail_lift` et `grail` deviennent facultatives dans le schéma et
  disparaissent de `robot.yaml`, avec l'actionneur `grail_lift` ; le Graal
  n'est alors plus un élément de la table crue (ADR-060 le prévoyait déjà
  sans `robot.grail`). La séquence `GrailToRoof` et les lieux `grail` quittent
  les thèmes `walls` et `castle` ; `walls` rentre à `start`, ou à
  `home_loaded` chargé. Le bringup refuse `grail:=true|match` sans ascenseur
  du Graal, et `auto` vaut alors `false` ; les acceptations `test_grail` et
  `test_walls_grail` sont retirées. Le code de l'ascenseur du Graal reste dans
  `galileo_config`, ses validations testées sur le robot d'ADR-060
  (`test/grail_robot.yaml`) : le robot de 330 mm pivote trop large au départ
  pour laisser une place au Graal dans la salle du trône.
- L'URDF garde des **collisions primitives** (bloc du châssis, roues, patins,
  leviers, plaque dont la face est la face de contact) et prend pour
  **visuels** les pièces de la CAO : un STL par lien et matière, dans le
  repère du lien, produit par `software/tools/cad_meshes` depuis un export
  STEP et `robot.yaml`. Nouveaux repères : quatre patins, deux roues folles
  (fixes, sans collision : le firmware lit leur déplacement sur le châssis,
  ADR-054) et `gripper_plate` sur l'axe de l'AX-12, fixe tant que l'actionneur
  de rotation n'existe pas (ADR-033). Gazebo reçoit les meshes en `file://`.
- Les lieux des thèmes sont recalculés : le robot pivote plus large (221 mm
  au lieu de 195, 311 en charge au lieu de 293). Les lieux de carrière et de
  mur reculent de 21 mm ; `quarry_south_inner` et `quarry_north_inner` se
  décalent de 26 mm vers l'ouest, la carrière centrale étant trop proche pour
  pivoter au milieu de la leur ; `wall_north_diagonal` recule de 15 mm en x et
  11 mm en y pour pivoter chargé.

**Conséquences.**
- Le mât, le bouton d'arrêt, les ToF et les pompes ne sont pas dans la CAO :
  ils restent des hypothèses de `robot.yaml`, comme les masses, la course de
  l'ascenseur (18 mm, quand la CAO a des rails de 250 mm) et les profils.
- Les durées des étapes de `walls` (`TimeRemainingAbove`) ont été mesurées
  sur l'ancien robot, avec le retour par le Graal : à remesurer.
- Avec les leviers à ±145 mm, `PiLink.OneSwitchFirstPivotsUntilTheOtherPresses`
  (firmware) échoue : pendant le pivot, le premier levier s'écarte de 2,3 à
  2,5 mm du bord et retombe au-delà des 2 mm de `trigger_reach`, si bien que
  les deux ne sont jamais pressés ensemble. Course réelle du levier,
  hystérésis ou pivot à reprendre (ADR-065) ; non masqué ici.
- Toute modification de la CAO qui touche un repère se reporte dans
  `robot.yaml`, puis on régénère les meshes.

**Alternatives écartées.**
- *Garder la géométrie d'ADR-060 et n'ajouter que des meshes* : l'image juste,
  les calculs faux, et des meshes décalées des collisions.
- *Garder la baie du Graal dans le modèle* : la CAO n'a pas la place, les
  berceaux moteurs l'occupent.
- *Collisions en meshes* : coûteuses pour Gazebo, et la face de contact
  dépendrait des ventouses plutôt que de la configuration.

**Vérification.** Dans un conteneur sans ROS : tests Python de
`galileo_config` (dont les validations du Graal sur `grail_robot.yaml`), des
thèmes, de l'éditeur, de la navigation, du catalogue CAN, du HAL, de la
perception, du match et de l'écran qui s'importent sans ROS ; géométrie de
`test_sim_assets` ; firmware `motors_g473` sur PC (le test du pivot ci-dessus
et deux tests déjà rouges sur la branche de départ). Non rejoués : la suite
colcon, les acceptances Gazebo et la CI.

## ADR-068 — La pince de la CAO : ascenseur de 50 mm, plaque tournante, un circuit par ventouse, verrous dans le HAL

**Contexte.** ADR-060 et ADR-067 décrivaient une plaque fixe sur un ascenseur
de 18 mm, trois circuits (un par rangée) et des visuels STL placés d'après
`robot.yaml`. La CAO de la pince (`mechanical/ROBOT.SLDASM`,
`ascenseur_module_ventouse`) est autre : un ascenseur sur deux rails MGN9 de
**50 mm** de course (axe de l'AX-12 de 165 à 215 mm du sol), une plaque
tournée de 0 à 90° par un **AX-12A**, et **six ventouses B20-2**, chacune
avec sa pompe et sa vanne (`pompes_pince`). La plaque ne tourne qu'à une
hauteur où l'AX-12 dégage le cadre, et une pile de trois pierres tenue trop
haut dépasse les 350 mm du règlement (F.3). Le firmware et le catalogue CAN ne
connaissent encore ni la plaque ni les six circuits.

**Décision.**
- **Description depuis la CAO.** `software/description/export_ros.py`
  produit, depuis le paquet sw2robot `ROBOT/`, `galileo_cad.urdf.xacro`,
  `config/cad.yaml` et `meshes/cad/*.dae` (commités, jamais édités à la main).
  Seules `left/right_wheel_joint`, `suction_lift_joint` et
  `suction_plate_joint` restent mobiles ; poulies, leviers et suspensions sont
  figés. Le lien `suction_plate_frame` (axe de l'AX-12, x hors de la face)
  porte la collision de la plaque, les 6 ventouses et les 4 ToF ;
  `galileo.urdf.xacro` garde les collisions primitives du châssis tirées de
  `robot.yaml`. Les STL et `software/tools/cad_meshes` d'ADR-067 sont
  retirés. Valeur d'un actionneur = position de son articulation URDF
  (0 = butée basse de la CAO).
- **`robot.yaml` v6.** Actionneurs `lift` (m, 0–0,05 ; `down` 0, `rotate`
  0,01, `carry` 0,015, `up` 0,05, mesuré), `plate` (rad, 0–π/2 ;
  `horizontal`, `vertical`, mesuré par l'AX-12) et six circuits
  `vacuum_{low,middle,high}_{left,right}` (`release` 0, `hold` 0,5,
  `suction` 1, boucle ouverte). `gripper.rows` nomme pour chaque rangée ses
  deux circuits et son **groupe** `vacuum_<rangée>` ; `gripper.plate`,
  `turning_lift` et `loaded_lift_max` sont nouveaux.
- **Groupes.** Un goal `MoveActuator` sur un groupe déplace tous ses membres
  vers la même position nommée, et réussit ou échoue comme le premier membre
  qui échoue ; un groupe ne masque jamais un actionneur. La stratégie,
  l'éditeur et le HAL les lisent dans `actuator_groups.*` (`galileo_config`).
  `actuators/state` publie chaque circuit, jamais un groupe.
- **Verrous dans `galileo_hal_core`** (`gripper_guard.py`), valables sur tout
  backend : la plaque ne tourne que si l'ascenseur (commande et mesure) est
  dans `turning_lift` (4–16 mm) ; l'ascenseur ne sort de cette bande que la
  plaque à 0 ; tant qu'un circuit aspire ou maintient, l'ascenseur ne dépasse
  pas `loaded_lift_max` (18 mm) ; aucun circuit n'aspire au-dessus. Un refus
  est un résultat `REFUSED` avec sa raison.
- **`hold`.** Pompe arrêtée, vanne fermée : la ventouse garde ce qu'elle
  tient sans aspirer. Le HAL le compte comme chargé (ADR-047, commande > 0).
  Dans Gazebo (`galileo_simulation::Suction`, un circuit par ventouse) : sous
  0,25 le circuit lâche, à partir de 0,75 il prend, entre les deux il garde
  ce qu'il tient sans rien prendre de nouveau.
- **Gazebo.** Deux `JointPositionController` (ascenseur, plaque) suivent
  `sim/actuators/<nom>` ; `JointStatePublisher` publie les deux liaisons sur
  `sim/joint_states`, que la carte simulée lit pour juger `REACHED`
  (ADR-061) ; `sim_actuators` republie ces deux mesures sur `joint_states`
  pour `robot_state_publisher`, donc pour RViz et le TF.

**Conséquences.**
- Seule la simulation est concernée : `galileo_hal_can` ne sert pas encore la
  carte actionneurs, et le firmware, le catalogue CAN et la carte
  actionneurs G0B1 devront porter la plaque et les six circuits (une ADR à
  venir). Les verrous restent alors dans le HAL, au-dessus de toute carte.
- Le maintien ne fuit pas en simulation ; le vrai circuit fuit lentement.
- Le quatrième ToF de la CAO (bas gauche) n'est pas simulé : le firmware n'en
  connaît que trois (ADR-066).
- `HYPOTHESIS` : vitesses de l'ascenseur (0,05 m/s) et de la plaque
  (3 rad/s), tolérance de la plaque (0,03 rad), `cup_reach`, masses des
  pompes, vannes et écran.
- La face avant passe de 0,1464 à 0,1491 m (lèvres des B20-2) : les lieux des
  thèmes `walls`, `castle` et `test` bougent de 2 mm au plus.

**Alternatives écartées.**
- *Un circuit par rangée* (ADR-060) : la CAO en a six ; une ventouse qui fuit
  ne lâche plus la pierre voisine.
- *Verrous dans le firmware seulement* : la simulation hors firmware des
  actionneurs ne les aurait pas, et la stratégie apprendrait le refus trop
  tard ; ils pourront s'y ajouter en défense.
- *Groupes dans la stratégie* (trois feuilles en parallèle) : chaque thème les
  réécrirait, et l'écran ou l'éditeur n'en profiteraient pas.

**Vérification.** Sur la VM (Lyrical, Gazebo) : compilation complète ; URDF
généré par xacro validé par `check_urdf` et `gz sdf` ; `test_sim_assets`
(plaque de la CAO = préhenseur de `robot.yaml`, dégagement de la table en
tournant, articulations mobiles) ; acceptation Gazebo `test_actuators` :
plaque, groupes, circuit par circuit, refus des quatre verrous, pile de
carrière prise par `TakeStack` puis posée par `BuildWall` sous les plafonds
en charge (jugés sur la vérité terrain). Commandes de `tache.md` jouées à la
main dans Gazebo. Deux défauts du modèle trouvés en simulation et corrigés
dans `export_ros.py` / `ROBOT.joints.yaml` : la boîte englobante de la plaque
(176 mm de demi-diagonale) heurtait la table en tournant, quand la plaque
réelle, aux coins arrondis, ne s'éloigne que de 161,6 mm de l'axe (collision
en croix de deux boîtes) ; l'effort de 10 N par défaut de sw2robot ne portait
pas l'équipage de l'ascenseur (0,89 kg), porté à 75 N (`HYPOTHESIS`).
Un troisième défaut arrêtait le client Gazebo (`gui:=true`) : Ogre 1
(`gui.config`, choisi pour son coût sans GPU) échoue sur certains maillages en
plusieurs parties (chariots MGN, assertion de boîte englobante) ; `export_ros.py`
fusionne les parties de chaque maillage (10 maillages, couleur de la plus
grande pièce).

*Amendement (12 novembre 2026) : la pince de la porte.* La CAO passe à une
course de **104 mm** (axe de l'AX-12 de 123 à 227 mm du sol), une plaque de
240 mm et des ventouses D20 en haut et en bas ; le bloc pompes est sur le
châssis. L'URDF est réextrait par sw2robot (toujours sans Graal) ;
`export_ros.py` ramène le zéro de l'ascenseur sur sa butée basse quand la CAO
est extraite au-dessus. `robot.yaml` suit : plaque à 3,1 mm du sol (ADR-063),
rangées à 13 / 123 / 233 mm ascenseur en bas (13 mm au-dessus du pied de
chaque pierre, `HYPOTHESIS` d'étanchéité à valider au banc), `lift` 0–0,104
(`down` 0, `carry` 0,015, `rotate` 0,052, `up` 0,104), `turning_lift`
46–58 mm (même bande d'axe, 169–181 mm). `loaded_lift_max` reste à 18 mm :
le verrou est absolu, et une pile peut être prise ascenseur en bas ; la
monter plus haut la sortirait des 350 mm. Conséquence : la plaque ne tourne
plus en charge (la bande commence à 46 mm), et le linteau à 104 mm ne se sert
qu'à vide ; un verrou relatif à la hauteur de prise serait à concevoir pour
lever l'une ou l'autre limite.

## ADR-069 — La carte actionneurs sur le catalogue : consignes répétées jusqu'à leur écho, firmware G0B1, `galileo_hal_can` sous `MoveActuator`

**Contexte.** ADR-068 laissait la pince de la CAO à la simulation : ni
catalogue CAN, ni firmware, ni backend réel pour l'ascenseur, la plaque et
les six circuits. La carte actionneurs existe
(`electronics/Carte_Actionneurs`, STM32G0B1RBT6) : pas-à-pas de l'ascenseur
sur un module TMC2209 enfiché (UART par PDN_UART, fin de course bas NF),
AX-12A sur un bus série demi-duplex, six pompes et six vannes en 12 V
derrière un régulateur de 3,67 A au moins, mesures de la batterie et du
12 V. La frontière est celle d'ADR-034 : `Mechanisms` (`command`,
`measure`, `update`) sous l'`ActuatorNode` de `galileo_hal_core`, qui garde
la permission, les verrous de la pince et les verdicts.

**Décision.**
- **Catalogue : nœud `actuators` (2).** Pi → carte : `actuators_link_open`
  (même sens que `link_open`), `lift_target` (m au-dessus du fin de course),
  `plate_target` (rad), `vacuum_set` (le mode des six circuits,
  `circuit_mode` : `release`, `hold`, `suction`). Carte → Pi :
  `actuators_link_ack`, `lift_state` et `plate_state` à 20 Hz (mesure,
  consigne tenue, drapeaux), `vacuum_state` à 2 Hz, `actuators_heartbeat`
  à 10 Hz, `actuators_identity`, `actuators_health` (autotest, batterie,
  12 V). Une empreinte pour tout le catalogue : les deux cartes se
  recompilent ensemble.
- **Consignes, pas de transactions.** Une consigne répétée ne change rien
  sur la carte. Le Pi la renvoie (au plus toutes les 100 ms) tant que les
  trames d'état n'en renvoient pas l'écho, comparé au pas du fil ; il ne
  renvoie pas pendant un homing, ni sur un ascenseur en défaut : seul un
  nouveau goal réessaie. Aucun `txn`, aucune réponse à attendre.
- **`vacuum_set` toutes les 100 ms est la vie du Pi.** Sans elle 500 ms, la
  carte ferme le lien : pompes arrêtées (`suction` → `hold`, rien n'est
  lâché), ascenseur et plaque arrêtés où ils sont. `actuators_link_open`
  arrête ascenseur et plaque et met tous les circuits à l'air, ce que croit
  un Pi qui démarre (positions initiales de `robot.yaml`).
- **Ascenseur mesuré depuis son fin de course.** Le premier `lift_target`
  le descend au fin de course (zéro), en s'en dégageant d'abord s'il est
  déjà appuyé ; un fil coupé (lu appuyé) ou un fin de course muet finit en
  défaut. Appuyé au-dessus de 3 mm, des pas sont perdus : il se re-référence
  au goal suivant. Profil trapézoïdal (`sqrt(2 a d)`, ADR-052) sur un
  générateur de pas qui ne dépasse jamais sa limite. Non référencé, le Pi le
  lit **en haut de sa course** : pire cas pour les verrous, jamais en place,
  le match n'arme pas sur un ascenseur que personne n'a référencé (ADR-063).
  Rien ne bouge tant que le TMC2209 n'a pas pris sa configuration (16
  micropas par UART, prouvée par son compteur d'écritures).
- **Plaque.** AX-12A, protocole 1.0 à 1 Mbit/s, mou jusqu'à sa première
  consigne, vitesse de `robot.yaml`, alarmes du servo dans `plate_state`.
- **Circuits.** Pompe et vanne par circuit ; les pompes démarrent une à une,
  40 ms d'écart (le régulateur 12 V), la vanne d'un `release` s'ouvre 500 ms
  puis se ferme. Une valeur d'actionneur devient un mode aux seuils de
  `Suction` en simulation (< 0,25 lâche, ≥ 0,75 aspire).
- **Firmware `software/firmware/actuators_g0b1`**, organisé comme
  `motors_g473` : `lib/core` en C11 sans matériel, `lib/bsp` sur la HAL ST
  G0, `host/` (`actuators_host` sur SocketCAN, mécanismes simulés),
  GoogleTest. Course et vitesse de l'ascenseur et de la plaque générées
  depuis `robot.yaml` ; ce que seule la carte connaît (pas par mètre, zéro
  de l'AX-12, écarts des pompes) dans `board_config.h`. Ce que les deux
  firmwares partagent (trame CAN, file d'émission, calcul du bit timing,
  anneau, génération du codec, bus SocketCAN du PC, appels système) passe
  dans `software/firmware/common`.
- **`galileo_hal_can`** : `actuator_board.py` (protocole, sans ROS),
  `mechanisms.py` (`CanMechanisms`), exécutable `actuators` (nœud
  `can_actuators`, paramètres `can.*` dans `hal_can.yaml`). Comme le HAL
  (ADR-049), il refuse de démarrer si la carte ne répond pas ou tourne un
  autre catalogue ; une carte muette, redémarrée ou qui a fermé le lien
  arrête le nœud : rien de ce qu'elle tient n'est plus connu.

**Conséquences.**
- La charge périodique du bus passe de 7,3 % à 9,3 % ; le test la garde
  sous 10 %, la carte match I/O devra y tenir ou rouvrir le budget.
- Le bringup robot reste en échec explicite : la chaîne n'a pas tourné sur
  un vrai bus. Gazebo garde `sim_actuators` (`galileo_hal_sim`) ; y faire
  tourner ce firmware, comme la carte moteurs (ADR-054, ADR-057), est à
  faire (fait par ADR-070).
- Une carte actionneurs perdue n'a pas de défaut dans `HalStatus` : le nœud
  s'arrête, et le bringup doit le traiter comme un nœud de sûreté perdu.
- Le G0B1 n'a pas de RNG : le `boot_id` vient de l'identifiant unique, du
  bruit de l'ADC et de la phase du SysTick ; distinct d'un démarrage à
  l'autre, pas imprévisible.
- `HYPOTHESIS` : poulie GT2 20 dents (40 mm/tour), accélération de
  l'ascenseur (0,5 m/s²), sens de DIR, zéro et sens de l'AX-12, durée de la
  mise à l'air, courants du TMC2209 (le potentiomètre du module les règle).

**Alternatives écartées.**
- *Transactions par commande, comme les mouvements* : l'ascenseur et la
  plaque ne demandent pas de droit de rouler, et une consigne idempotente
  répétée jusqu'à son écho couvre perte et doublon sans état à corréler.
- *Référencer l'ascenseur à la mise sous tension* : il bougerait sans la
  permission du HAL ; le premier goal, permis, le fait.
- *Trame de vie dédiée* : `vacuum_set` doit de toute façon être répété (une
  pompe commandée perdue resterait arrêtée) ; il porte la vie sans trame de
  plus.
- *Une trame `gripper_state` unique* : sans écho des consignes, la reprise
  d'une trame perdue demanderait un renvoi périodique de tout.

**Vérification.** Firmware : 37 tests PC (GoogleTest, aussi sous ASan et
UBSan) : homing, profil sans dépassement, fil coupé, fin de course muet,
pas perdus, driver absent ou réinitialisé, écho UART du TMC2209, paquets de
l'AX-12, démarrage échelonné des pompes, lien, refus hors lien, vie du Pi,
console. `galileo_hal_can` : 12 tests contre une fausse carte (lien, renvoi
d'une consigne perdue, défaut non répété, circuits, carte redémarrée,
muette, lien fermé) ; de bout en bout (bus de datagrammes, faute de `vcan`
sur la machine de développement), `lib/core` du firmware face à
`ActuatorBoard` et `ActuatorBank` : ascenseur référencé puis `REACHED`,
plaque `REACHED`, six circuits `COMMANDED`, lien fermé par la carte quand
le Pi se tait. `test_actuators_vcan.py` rejoue cela sur `vcan` (sauté
sans). Le binaire ARM (HAL G0 v1.4.6, CMSIS G0 v1.4.4, sommes de contrôle
figées) compile en Debug et en MinSizeRel sans un avertissement : 68 et
65 Ko de flash sur 128, 13 Ko de RAM ; chaque interruption utilisée est
liée à son vecteur. Le job firmware de la CI doit encore l'ajouter (tests
PC sous ASan et compilation croisée, comme `motors_g473`).

## ADR-070 — Le firmware de la carte actionneurs dans Gazebo, sous `can_actuators`

**Contexte.** ADR-069 a donné un firmware à la carte actionneurs, testé sur PC
seulement : Gazebo gardait `sim_actuators` (`galileo_hal_sim`), un modèle
Python des mécanismes servi par `ActuatorNode`. La carte moteurs, elle, tourne
déjà dans Gazebo sous `galileo_hal_can` (ADR-054, ADR-057). Tant que la pince
de la simulation n'est pas celle du firmware, le homing de l'ascenseur, ses
défauts, les pompes échelonnées, la mise à l'air et la vie du Pi ne sont
essayés nulle part avec la stratégie.

**Décision.**
- **`galileo_sim_actuators`**, système gz `galileo_sim_actuators::ActuatorBoard` :
  `lib/core` du G0B1 inchangé, sur les mécanismes simulés de ses tests
  (`host/model` : pas-à-pas et fin de course, TMC2209, AX-12A), compilés par
  `cmake/actuators_core.cmake`. Un paquet à lui : les deux cartes définissent
  les mêmes cibles CMake (`core`, `board_model`, `robot_params_if`). Comme la
  carte moteurs : un `app_tick` par milliseconde simulée, rattrapé après
  chaque pas ; console sur la sortie du serveur, préfixée `[actuators]`.
- **Un bus simulé par carte.** `DatagramBus` passe de `galileo_sim_motors` à
  `software/firmware/common/host` (`FIRMWARE_COMMON_DATAGRAM`), partagé par
  les deux systèmes. Le bringup nomme `galileo-motors-<id>` et
  `galileo-actuators-<id>` ; côté Pi, `open_bus` (`transport.py`) lit
  `can.channel` pour les deux nœuds : `sim:<bus>` dans Gazebo, sinon
  SocketCAN. Sur le robot, un seul bus CAN ; chaque nœud du Pi y ouvre déjà
  sa propre socket filtrée sur sa carte.
- **Gazebo suit la carte**, sur les topics qu'il suivait déjà
  (`<sim>/actuators/<nom>`, envoyés au changement) : le chariot que les pas
  ont mené (m), le palonnier de l'AX-12A sous couple (rad), et chaque circuit
  (pompe en marche 1, vanne ouverte 0, sinon 0,5). `JointPositionController`
  et `galileo_simulation::Suction` sont inchangés. L'AX-12A mou lit la
  liaison de la plaque. Le fin de course est celui du modèle : un ascenseur
  que la physique retient traîne derrière ses pas, il n'en perd pas.
- **La butée de l'ascenseur.** Moteur libre au démarrage, le chariot tombe
  sur la butée basse de la liaison (−5 mm). Posée là, une liaison commandée
  en vitesse n'obéit plus à DART, la contrainte de butée prenant la place de
  la commande, jusqu'à ce qu'une secousse l'en décolle (le mouvement de la
  plaque, par exemple). Le système la replace au chariot quand elle repose
  sur sa butée alors que le chariot est au-dessus ; le chariot ne descend
  jamais si bas. `sim_actuators` masquait ce défaut : il jugeait `REACHED`
  sur son modèle tant que la liaison n'avait pas été vue à sa place.
- **`can_actuators` remplace `sim_actuators`** dans le bringup Gazebo, avec
  `hal_can.yaml` ; critique : une carte perdue arrête le nœud, donc la
  simulation. `joint_states` vient des mesures de la carte. `galileo_hal_sim`
  ne garde que la tirette ; `SimulatedMechanisms`, le pont
  `sim/actuators/*`/`sim/joint_states` vers ROS et `JointStatePublisher`
  disparaissent, comme les mappings `gripper_*_initial` de l'URDF.
- **L'ascenseur non référencé empêche d'armer**, dans Gazebo comme sur le
  robot (ADR-069) : il se lit en haut de course jusqu'au premier goal.
  L'écran et l'éditeur remettent la pince au départ avant un match ; les
  acceptations aussi (`home_actuators` de `simulation_probe.py`).

**Conséquences.**
- Au-dessus du HAL, rien ne change : le swap sim↔réel de la pince se fait au
  niveau du bus, comme pour la carte moteurs.
- Seule la carte match I/O (tirette) reste émulée.
- La carte moteurs garde ce qu'ADR-066 lui donne : les ToF de la pince.
- Les `HYPOTHESIS` d'ADR-069 (poulie, accélération, zéro de l'AX-12, mise à
  l'air) règlent désormais aussi la simulation.

**Alternatives écartées.**
- *Commander les liaisons en vitesse depuis le système* : essayé, même
  blocage sur la butée, et rien de plus simple que les contrôleurs déjà réglés.
- *Un seul bus simulé pour les deux cartes* : il faudrait un commutateur de
  datagrammes qui diffuse ; deux paires suffisent.
- *Un seul paquet pour les deux cartes* : leurs cibles CMake se heurtent.

**Vérification.** `test_sim_assets.py` (la carte, ses circuits V1 à V6 dans
l'ordre des ventouses, les contrôleurs bornés à la vitesse de l'actionneur) ;
`test_transport.py` (`sim:` ouvre le bus simulé) ; dans Gazebo, l'ascenseur
suit le chariot à 1 mm près, homing compris ; acceptation `test_actuators`
sur le firmware : verrous, ascenseur référencé puis `REACHED`, groupes,
arrêt d'urgence, armement, pile prise (`TakeStack`) et posée sur le mur avant
(`BuildWall`). Le 11 novembre 2026 sur la VM, la suite Gazebo passe sauf
trois acceptations qui échouent de la même façon sur le commit d'avant :
`test_lidar` (rendu), `test_start_calibration` (cap hors enveloppe au second
passage) et `test_match` (contact nord non confirmé, −0,06 m, au recalage
d'après-match).

## ADR-071 — Réarmer l'ascenseur à la demande : un compteur `home` dans sa consigne, un bouton à l'écran

**Contexte.** La carte actionneurs ne référence l'ascenseur qu'à son premier
goal, après un défaut, ou quand son fin de course s'appuie au-dessus de 3 mm
(ADR-069). Un glissement plus petit, un chariot remis à la main ou un doute
avant le match ne se corrigent qu'en redémarrant la carte. L'équipe veut, à
l'écran, avant la séquence de départ, réarmer l'ascenseur proprement : il
monte et redescend jusqu'au contact du fin de course.

**Décision.**
- **Contrat** : `bool home` sur le goal `MoveActuator` : référencer d'abord
  l'actionneur sur sa butée, puis aller à la position. `Mechanisms` gagne
  `homes`, `home` et `homing` (par défaut : rien ne se référence) ;
  `ActuatorBank` refuse `home` pour ce que sa carte ne référence pas, ne rend
  aucun verdict tant que `homing` dure, et compte l'échéance depuis sa fin ;
  les verrous de la pince jugent aussi le trajet jusqu'au bas de la course
  (refusé plaque tournée).
- **Catalogue** : `lift_target` porte un compteur `home` (u8 ; 0 : aucun
  demandé depuis l'ouverture du lien, puis 1 à 255), `lift_state` en renvoie
  l'écho. Un compteur nouveau fait oublier son zéro à la carte, qui se
  référence (au fin de course appuyé : dégagement de 3 mm puis descente) avant
  d'aller à la consigne ; répété, il ne change rien : la consigne reste
  idempotente, renvoyée jusqu'à son écho (ADR-069). Pas de nouvelle trame.
- **Firmware** : `lift_forget` (`lift.c`), `app_lift_home` ; la commande
  console `home` force aussi le référencement.
- **Écran** : bouton **Réarmer l’ascenseur** sur la page Recalage, permis
  comme tout actionneur (préparation, permission du HAL, pas pendant une
  séquence) ; il envoie l'ascenseur à sa position initiale de `robot.yaml`
  avec `home`, et dit l'issue sous la consigne.

**Conséquences.**
- L'empreinte du catalogue change : les deux firmwares se recompilent.
- Comme le premier référencement, un réarmement en cours ne s'arrête pas sur
  l'arrêt d'urgence logiciel : la carte ne l'abandonne qu'à la fermeture du
  lien ; le fin de course et la butée le bornent.
- Le temps du référencement n'est plus borné par l'échéance du HAL mais par
  la carte (course plus marge, puis défaut) : un goal `home` sur une carte
  qui ne finit jamais de se référencer attend la perte de la carte.

**Alternatives écartées.**
- *Une trame `lift_home` à part* : elle demanderait un écho et un renvoi à
  elle ; le compteur dans la consigne en hérite.
- *Une position nommée réservée (« home »)* : un nom magique dans
  `robot.yaml`, qui mélangerait où aller et comment y aller.
- *Un service `Trigger`* : sans verdict ni préemption, l'écran devrait
  deviner la fin dans `actuators/state`.

**Vérification.** Firmware : 39 tests PC, dont un ascenseur qui a glissé de
2 mm retrouvé au réarmement, un compteur répété qui ne relance rien, et le
dégagement puis le retour sur le fin de course depuis le bas.
`galileo_hal_core` : verdict suspendu pendant le référencement, échéance
comptée de sa fin, refus sans référencement. `galileo_hal_can` : réarmement
face à la fausse carte, un seul par compteur. Écran : bouton, permission,
issue. Gazebo, `test_actuators` sur le firmware : refusé plaque tournée,
référencé depuis le bas puis `REACHED`, refusé pour la plaque et les
circuits.

## ADR-072 — La porte en deux voyages : positions d'ascenseur « de construction », thème `door`

**Contexte.** La pince de la porte (amendement d'ADR-068, CAO du
12 novembre 2026) a une course de 104 mm et des rangées à 13 / 123 / 233 mm,
ascenseur en bas. La porte (23 points, la plus chère par pierre) se fait en
deux voyages (`mechanical/README.md`, « Porte en deux voyages ») : deux
pierres tenues par les rangées du milieu et du haut, dressées par l'AX-12,
puis une pierre du haut d'une carrière prise par la rangée haute et montée
de 104 mm, son pied à 324 mm, 4 mm au-dessus des piliers. Mais le verrou
absolu `loaded_lift_max` (18 mm) interdit, chargé, et la bande de rotation
(46–58 mm) et la hauteur du linteau. Le règlement ne borne pas les pierres
au-dessus d'une zone de construction ou dans le château (E.1.b, FAQ 281) :
seuls les actionneurs restent sous 350 mm, ce que `lift.max` garantit déjà.
L'équipe voulait un seul voyage, la pierre du bas posée de côté puis reprise
comme linteau : impossible. Une pierre tenue 13 mm au-dessus de son pied
monte au plus à 233 + 104 − 13 = 324 mm par la rangée haute, et seulement si
elle se trouve à 216 mm du sol au moins : sur deux autres pierres. Couchée
sur la table, elle ne monte qu'à 104 mm. Plaque tournée, elle reviendrait
debout. La pierre du bas ne se dresse pas non plus : tenue par la rangée
basse, son coin passerait 33 mm sous la table pendant la rotation.

**Décision.**
- **Positions de construction** : `gripper.construction_lift` (`robot.yaml`) nomme
  les positions de l'ascenseur qu'une pince chargée peut encore atteindre,
  au-dessus de `loaded_lift_max` : `rotate`, `stand` (47 mm, bas de la bande
  plus sa tolérance : piliers lâchés à 10 mm du sol), `lintel` (100 mm :
  linteau posé à 320 mm) et `up`. Le HAL (`gripper_guard.py`) ne les accepte
  **que par leur nom** : une valeur nue, un jog de l'écran, reste refusée.
  `galileo_config` vérifie que chacune existe et dépasse `loaded_lift_max`.
- **La stratégie répond de la zone** : au démarrage, une séquence (ou l'arbre)
  qui envoie l'ascenseur à une position de construction doit poser des
  pierres elle-même (`PutStones`, dont le lieu est déjà vérifié sur une tour
  ou un mur). Le HAL ne connaît ni la carte ni la couleur.
- **Thème `door`**, au plus court : `TakePillars`, les deux pierres du haut
  de la carrière extérieure nord (rangées du milieu et du haut ; la pierre
  du bas, inutile, reste dans la carrière), recul de 0,2 m (la carrière, non
  vide, reste un obstacle pour le rayon chargé) ; `BuildPillars` sur le mur
  avant : ascenseur à `rotate`, plaque verticale, ascenseur à `stand`, deux
  rangées à l'air, recul, plaque à 0 ; `TakeLintel`, la pierre du haut de
  la carrière extérieure sud par la seule rangée haute, l'ascenseur
  descendant pendant le trajet ; `PlaceLintel` : ascenseur à `up` hors de
  la zone, 0,125 m en ligne droite (au plus près que le passage de la zone
  permet), puis approche au contact arrêtée par les ToF à 4 mm des piliers,
  ascenseur à `lintel` (bloqué = posé), rangée haute à l'air, recul ; le
  retour descend l'ascenseur en roulant. Environ 3,1 m de trajet entre les
  deux carrières extérieures. Drapeaux `stack_held` et `pillars_standing`.
- **Une rangée aveuglée par ce qu'elle tient** (amende ADR-066) : la carte
  moteurs juge chaque rangée sur sa première lecture de l'approche ; déjà à
  la distance d'arrêt, elle voit la pierre tenue (le linteau devant la
  rangée haute) et ne compte plus, ni pour l'arrêt ni pour le repère. Si les
  trois le sont, le robot est déjà contre la face et s'arrête aussitôt, comme
  avant (`approach_note_rows`, `approach_sighted`). Rien ne change au
  catalogue ni au Pi.
- **La plaque ne tourne que dans un sens** (anti-horaire vu de face, les
  tuyaux) : les piliers tombent à droite du robot, leur milieu à 97 mm de
  son axe, et le miroir bleu les mettrait de l'autre côté de la porte. Les
  piliers ont un lieu par couleur (`wall_front_pillars`,
  `wall_front_pillars_mirrored`, choisi par `IsSide`), tous deux centrés à
  y = 1,0, comme le lieu unique du linteau.

**Conséquences.**
- Le verrou ne protège plus d'une erreur d'arbre sur le lieu : une séquence
  qui pose des pierres ailleurs qu'au-dessus de sa zone pourrait monter une
  pierre au-delà de 350 mm. La règle reste vérifiable par l'arbitre, pas par
  le HAL.
- Le linteau monte à 434 mm devant la zone, dans la cour : permis dans les
  limites du château (thème E.1.b), à confirmer par la FAQ si un arbitre lit
  « zone de construction » seulement.
- Physique non prouvée : piliers lâchés de 10 mm, linteau tenu par deux
  ventouses Ø20 en porte-à-faux, 4 mm au-dessus des piliers ; que le
  VL53L4CD réel lise bien la pierre tenue sous la distance d'arrêt (lentille
  à 18 mm de la lèvre) est à vérifier au banc.
- Le thème `door` rend `wall_front` inutilisable pour un mur dans le même
  match, et laisse une pierre dans la carrière extérieure nord.
- Rien ne mesure le robot le long de la porte : l'odométrie seule y place
  le linteau (5 cm du milieu des piliers observé une fois, piliers encore
  couverts).

**Alternatives écartées.**
- *Le HAL juge la zone* (pose, couleur et zones de `field.yaml`) : plus sûr,
  mais la carte du jeu entrerait dans le HAL, pour une règle d'arbitrage.
- *Un champ de goal `MoveActuator`* : un booléen que le HAL croirait sans
  pouvoir le vérifier, au prix d'un changement de `galileo_interfaces`.
- *Le Pi dit à la carte quelles rangées tiennent* (`motion_caps` ou
  `Translate`) : exact, mais catalogue, firmware et contrat changent pour ce
  que la première lecture dit déjà.
- *Un seul voyage avec la pierre du bas* : impossible avec cette course
  (voir le contexte) ; la reprendre plaque tournée puis la poser debout pour
  la recoucher demanderait trois prises et deux lâchers d'une pierre debout.

**Vérification.** `galileo_hal_core` : positions de construction acceptées par
leur nom seulement, aspiration toujours refusée là-haut. `galileo_config` :
position inconnue ou sous `loaded_lift_max` refusée. `galileo_strategy` :
une position de construction sans `PutStones` dans la même séquence arrête
le démarrage, y compris quand l'appelant pose les pierres. Gazebo, acceptation
`test_door` (jaune, VM, 12 novembre 2026) passée deux fois de suite :
pierre du bas restée dans sa carrière, deux piliers debout dans le mur avant,
linteau couché dessus (chaque pilier au moins à moitié dessous) ; la rangée
haute aveuglée laisse les deux autres arrêter le robot à x = 0,651 ; linteau
posé à 42 s de match, robot rentré à 49 s. Bleu non joué. Firmware : trois tests en échec (`Motion.GotoEndsOnItsTarget`,
`MotionScenario.AliveKeepsALongMotionGoingAndNeverStartsOne`,
`PiLink.OneSwitchFirstPivotsUntilTheOtherPresses`) l'étaient déjà avant
ce changement.

## ADR-073 — Le plan de match : la porte, puis les murs dans l'ordre qui garde une entrée (thème `door_and_walls`)

**Contexte.** La pince à tiroir (`mechanical/pince_tiroir.md`, proposition non encore
dessinée) ferait la porte en un voyage, en environ 20 s estimées. L'équipe veut ensuite poser
le plus de murs et de tours possible. Trois contraintes se croisent :
- Les remparts ferment la cour, et la salle du trône est dedans : chaque mur bouche une
  entrée.
- La navigation garde le robot chargé au rayon de pivotement (0,313 m) de toute zone où
  des pierres sont crues (ADR-041, ADR-042). Une zone de mur collée à un mur déjà posé ne
  se pose donc plus depuis l'intérieur : `wall_south` et `wall_south_diagonal` se touchent,
  tout comme `wall_north` et `wall_north_diagonal`.
- Le temps : un cycle de mur mesuré prend environ 19 s (de 18,4 à 20,2).

**Décision.**
- Thème `door_and_walls`, dans cet ordre :
  1. **la porte**, sur `wall_front`, avec la pile de `quarry_north_outer`. Tant que le
     tiroir n'existe pas, `DoorStandIn` la remplace. La pile est posée comme un mur entier
     là où se dresseront les piliers (lieu `wall_front_door`, lèvres à 0,796 m), puis le
     robot **attend 9 s**, le temps des mouvements propres à la porte. Le modèle de temps
     de `mechanical/pince_tiroir.md` donne 9,4 s, de l'arrivée au linteau lâché, dont
     environ 1,3 s pour poser un mur ; les 8 s restantes sont arrondies à 9, car le modèle
     va plus vite que les murs mesurés. Le mur est réel et compté dans la table crue ;
     seule l'attente tient la place de quelque chose qui n'est pas construit ;
  2. `wall_south`, posé **depuis la cour** avec la pile de `quarry_south_inner`, entrée par
     l'ouverture sud-ouest. Le robot arrive presque aligné depuis
     `wall_south_court_approach` : à 0,25 m du bord ouest, il ne peut pas pivoter chargé ;
  3. `wall_north`, posé **depuis la cour** avec la pile de la carrière partagée
     `quarry_center_north`, entrée par l'ouverture nord-est. Le robot reste à l'intérieur,
     à 7 s de la salle du trône ;
  4. `wall_south_diagonal`, **seulement s'il reste le temps**, posé depuis l'**extérieur**
     (sud-est) à côté de sa carrière `quarry_south_outer`. Le retour prend alors 11 s, par
     l'ouverture nord-est. Après la porte, il ne tient pas.

  `wall_north_diagonal` reste ouvert : le fermer par l'extérieur obligerait à rentrer par
  le sud, soit environ 3 m de plus.
- Gardes de temps mesurées : une prise prend de 7,6 à 12,1 s, un mur de 7,1 à 10,8 s, le
  retour de 5 à 11,4 s, plus 4 à 5 s de marge.
- Pas de tours pour l'instant. Un aller « deux tours » (environ 13 points en 26 s, estimé)
  porterait une pierre debout que la navigation ne voit pas ; il est à reprendre une fois
  la porte éprouvée au banc.

**Intégration de la porte**, quand le tiroir existera, dans cet ordre :
1. `robot.yaml` : actionneur `drawer` (mesuré, 0 à 0,150 m, `in` 0, `clear` 0,140,
   `out` 0,150). Positions de l'ascenseur `pillars` 0,037, `turn_pair` 0,087, `lintel`
   0,100, `up` 0,104. Ces positions s'ajoutent à `construction_lift` (ADR-072).
2. `galileo_hal_core` (`gripper_guard.py`) :
   - la plaque ne tourne que tiroir à 0,140 ou plus ;
   - le tiroir ne passe sous 0,140 que plaque à 0 ;
   - avec la paire, la plaque ne tourne qu'ascenseur entre 0,082 et 0,093 ; plaque vide,
     entre 0,038 et 0,093 ;
   - la bande `turning_lift` actuelle disparaît.
3. Catalogue CAN, firmware G0B1 et `galileo_hal_can` : le 2ᵉ AX-12 (ID 2, connecteur J15)
   sous des consignes répétées jusqu'à leur écho, comme la plaque (ADR-069). Ne jamais
   démarrer les pompes en même temps que les servos (budget de 3,67 A).
4. Simulation : `drawer_joint` dans l'URDF (export depuis la CAO, `export_ros.py`), suivi
   par `ActuatorBoard` (ADR-070).
5. Stratégie :
   - remplacer `DoorStandIn` par une séquence `BuildDoor`, qui joue les états E3 à E11 de
     `mechanical/pince_tiroir.md` ;
   - déplacer `wall_front_door` à x = 0,501 : le tiroir pose les piliers 0,15 m plus loin,
     puis le robot avance de 0,146 m ;
   - remesurer les gardes de la porte, puis celles des murs qui suivent.
6. `test_door_and_walls` : remplacer l'assertion du mur sur `wall_front` par celle de la
   porte (piliers debout dans la zone, linteau dessus).

**Conséquences.**
- Mesuré dans Gazebo, avec la porte de substitution :

  | Étape | Fin |
  |---|---|
  | Mur de la porte posé | 15,0 s |
  | Attente de la porte et recul | 26 s |
  | `wall_south` | 49,5 à 50,4 s |
  | `wall_north` | 69,4 à 70,4 s |
  | Retour | 76,3 à 77,4 s |

  Avec la vraie porte, le plan vaut 23 + 16 + 10 = **49 points**, avec environ 23 s de
  marge. Le 3ᵉ mur ne tient pas : il faudrait environ 19 s de plus, et le retour depuis
  l'extérieur en prend 11.
- Sans la porte, le thème pose trois murs (`wall_south`, `wall_north`, puis
  `wall_south_diagonal`).
- Les lieux sont réglés au centimètre près, à 0,32 m des pierres initiales pour une
  exigence de 0,313 m. Un changement d'empreinte (`robot.yaml`) peut les faire refuser
  au chargement, ce qui se voit dans `test_themes`.

**Alternatives écartées.**
- *Poser les murs diagonaux depuis la cour, piles décalées* : le mur collé posé ensuite
  devient inaccessible (cible à 0,243 m d'un mur, refusée par la navigation, constaté
  dans Gazebo).
- *Trois murs après la porte* : la porte de substitution montre qu'ils ne tiennent pas.
  Le 3ᵉ mur est sauté par sa garde, et le retour se fait à 82,6 s depuis l'extérieur.

**Vérification.** `test_door_and_walls` (Gazebo, jaune), passé deux fois de suite avec la
porte de substitution :
- les trois pierres de chaque pile couchées l'une sur l'autre, dans leur zone (`wall_front`,
  `wall_south`, `wall_north`) ;
- la pile de `quarry_south_outer` restée dans sa carrière, ou posée sur sa zone si le temps
  le permet ;
- le robot arrêté dans la salle du trône.

Un essai plus ancien, sans la porte, a échoué sur une coupure du transport multicast de
Gazebo (« Network is unreachable », odométrie perdue) : c'est la VM, pas la stratégie.

## ADR-074 — La pince à tiroir de la CAO dans l'URDF et dans Gazebo

**Contexte.** `ROBOT.SLDASM` porte la pince à tiroir (`mechanical/pince_tiroir.md`) : la
tête du linteau, fixe sur l'ascenseur, tient la rangée haute ; la plaque basse, sur
l'AX-12 n° 1 d'un tiroir (rail MGN12 mobile, 0 à 140 mm), tient les rangées basse et
milieu ; l'AX-12 n° 2 mène le tiroir par un pignon et une crémaillère. L'URDF de l'ADR-068
décrivait encore la plaque unique à trois rangées.

**Décision.**
- Nouvelle extraction sw2robot (v0.4.12) de `ROBOT.SLDASM`. `ROBOT.joints.yaml` prend
  chaque articulation de la pince dans les contraintes de la CAO :
  - `suction_drawer_joint`, prismatique +x, 0 à 0,140 m (`Course tiroir`) ;
  - `suction_drawer_pinion_joint`, mimic du tiroir, −33,333 rad/m (pignon de 30 mm de
    rayon primitif, crémaillère dessous) ;
  - `suction_plate_joint`, +x, 0 à 90°, sur le palonnier de l'AX-12 n° 1, coaxial à la
    contrainte d'angle de la CAO.
  Les zones réservées aux tubes sont exclues ; l'ascenseur du Graal reste masqué.
- `export_ros.py` laisse mobiles roues, ascenseur, tiroir et plaque. Le tiroir garde ses
  butées mécaniques (0,5 mm au-delà de sa course) et un frottement de maintien.
- Deux repères dans Gazebo, confondus tiroir rentré et plaque à 0 : `suction_plate_frame`
  (plaque basse, coins R20 en croix) et `suction_head_frame` (tête). `cad.yaml` donne le
  repère de chaque rangée ; `galileo_simulation::Suction` prend un `<link>` par rangée.
- `robot.yaml` suit la CAO : `gripper.depth_x` passe à 0,0262 m (dos des deux faces à
  x = 0,123 m). `cup_spacing` reste 0,2 m, la rangée la plus large (la tête) ; les rangées
  de la plaque basse sont à 0,17 m.

**Conséquences.**
- Le tiroir n'a encore ni actionneur (`robot.yaml`), ni verrou (HAL), ni trame CAN, ni
  firmware : la simulation le garde rentré. Les étapes 1 à 3 et 5 à 6 de l'ADR-073 restent
  à faire ; le nom de l'articulation est `suction_drawer_joint`.
- Le HAL tourne encore la plaque dans la bande `turning_lift`, tiroir rentré. La CAO ne
  le permet plus, et la rangée haute ne tourne plus avec elle. `test_door`
  (porte en deux voyages, ADR-072) n'est donc plus jouable tel quel dans Gazebo. Les
  murs, pris et posés tiroir rentré, ne changent pas.
- Masse du modèle : 7,18 kg.

**Vérification.** `test_sim_assets` : les deux repères confondus au repos, ensemble le
préhenseur de `robot.yaml`, lèvres sur la face, six circuits sur leur repère, articulations
mobiles. Les acceptations Gazebo ne sont pas rejouées.

## ADR-075 — Le tiroir de la pince commandé, d'abord par une carte émulée (`firmware:=false`)

**Contexte.** L'ADR-074 a mis la pince à tiroir dans l'URDF, mais sans actionneur : la
simulation gardait le tiroir rentré et le HAL tournait encore la plaque dans la bande
`turning_lift` de la plaque unique, que la CAO ne permet plus. Le tiroir doit fonctionner
dans Gazebo avant que le catalogue CAN et le firmware G0B1 portent le 2ᵉ AX-12 (étape 3
de l'ADR-073).

**Décision.**
- `robot.yaml` **v7** (étapes 1 et 2 de l'ADR-073) :
  - actionneur `drawer`, mesuré, 0 à 0,140 m (`in` 0, `out` 0,140), vitesse 0,1 m/s
    (`HYPOTHESIS`), tolérance 2 mm ; `gripper.drawer` le nomme ;
  - `turning_lift` 0,038–0,093 (plaque vide) et `turning_lift_loaded` 0,082–0,093 (paire
    tenue), fenêtres de `mechanical/pince_tiroir.md` ;
  - chaque rangée dit si elle est sur la plaque basse (`on_plate`) : la rangée haute est
    sur la tête du linteau ;
  - positions de l'ascenseur `turn_pair` 0,087 et `pillars` 0,037, ajoutées à
    `construction_lift`. Pas de `clear` distinct : la course retenue est 140 mm, `out`
    est la fin de course.
- Verrous de `galileo_hal_core` (`gripper_guard.py`) :
  - la plaque ne tourne qu'avec le tiroir à l'arrêt en fin de course, et l'ascenseur à
    l'arrêt dans la bande qui s'applique : la bande en charge tant qu'un circuit d'une
    rangée de la plaque aspire ou maintient, la bande vide sinon ;
  - le tiroir ne quitte la fin de course que plaque à 0 ;
  - l'ascenseur attend une plaque qui tourne. La règle « l'ascenseur ne quitte la bande
    que plaque à 0 » disparaît : tiroir sorti, la plaque est devant le châssis (E6 pose les
    piliers à 37 mm, plaque à 90°) ;
  - la règle des 350 mm (`loaded_lift_max`, positions de construction) ne change pas.
- Le tiroir ne bouge **qu'à l'arrêt**, hors de toute route, comme une pompe. Le HAL
  **refuse tout mouvement** (les quatre actions) tant que le tiroir n'est pas rapporté
  rentré, à sa tolérance près, et immobile (`load.drawer`). Non rapporté, il compte comme
  sorti. Sorti, il dépasse l'empreinte que toute route et toute admission vérifient.
- Simulation : argument **`firmware`** du bringup, **`false` par défaut**. Avec `false`,
  la carte émulée de `galileo_hal_sim` (`sim_actuators`, celle d'avant l'ADR-070,
  restaurée) porte tous les actionneurs, tiroir compris :
  - Gazebo suit `<sim>/actuators/<nom>` par trois contrôleurs de position (ascenseur,
    plaque, tiroir) ;
  - la carte lit les liaisons sur `<sim>/joint_states` pour juger `REACHED` ;
  - les mesures sont republiées sur `joint_states`, `suction_drawer_joint` compris, pour
    le TF.
  Avec `true`, le firmware de l'ADR-070 : le bringup refuse de démarrer tant que le
  catalogue ne porte pas le tiroir, plutôt que de laisser `can_actuators` refuser
  `robot.yaml` après le lancement de Gazebo.
- Le bringup ne démarre la pile robot qu'à la **première odométrie du modèle**
  (`<sim>/odom_raw`, 60 s au plus). Gazebo convertit l'URDF de 183 liens dans sa boucle,
  après le retour de la pose : environ 11 s sur la VM, sans un pas de physique. Le HAL,
  lancé aussitôt, abandonnait une carte moteurs qui n'avait pas encore fait un tick
  (`link_open` sans réponse en 3 s). C'était déjà le cas au commit de l'ADR-074, dont les
  acceptations n'avaient pas été rejouées.

**Conséquences.**
- Dans Gazebo, la carte actionneurs n'est plus son firmware tant que l'étape 3 de
  l'ADR-073 n'est pas faite : l'ADR-070 est suspendue, pas retirée. La carte émulée ne
  référence rien (le bouton « Réarmer l'ascenseur » est refusé), et son ascenseur est
  connu dès le démarrage : le match arme sans premier goal.
- `galileo_robot_bringup` et `can_actuators` refusent ce `robot.yaml` : la carte réelle
  n'a pas de tiroir.
- Les ToF de la carte moteurs restent tous sur le repère de la plaque basse. Le robot ne
  roule que tiroir rentré, où les deux repères sont confondus.
- `test_door` (deux voyages) reste injouable. La séquence `BuildDoor` (étape 5) reste à
  écrire.

**Alternatives écartées.**
- *Tiroir dans le firmware dès maintenant* : catalogue, codec, bus AX-12 partagé et
  budget de courant à faire d'un coup. C'est l'étape suivante, une fois la séquence
  éprouvée dans Gazebo.
- *Empreinte « tiroir sorti » publiée sur `robot/load`* : la porte ne roule jamais tiroir
  sorti (E3 à E9 à l'arrêt, E10 tiroir rentré). Refuser de rouler est plus simple, et
  cela suffit.

**Vérification.**
- `test_gripper_guard`, `test_actuators` (tiroir à l'arrêt seulement),
  `test_hal_node_ros` (mouvement refusé tiroir sorti, en mouvement ou non rapporté) ;
- `test_configuration` (tiroir mesuré, bandes dans la course) ;
- `test_sim_assets` (carte émulée : trois contrôleurs, trois liaisons publiées) ;
- acceptation Gazebo `test_actuators` réécrite pour la pince à tiroir, **passée sur la
  VM** : refus tiroir rentré, tiroir sorti, robot immobile, plaque tournée dans la bande
  vide, tiroir retenu plaque tournée, puis rentré, et le robot roule à nouveau ; suite
  inchangée (pile prise puis posée en mur). Une hauteur au-dessus de `loaded_lift_max` y
  est demandée en valeur brute : `up` est une position de construction (ADR-072).

## ADR-076 — La porte en un voyage avec le tiroir (thème `door`)

**Contexte.** Le thème `door` de l'ADR-072 faisait la porte en deux voyages : piliers
d'une carrière, linteau d'une autre. La pince à tiroir (ADR-074, ADR-075) la fait en un
seul, avec la pile entière d'une carrière (`mechanical/pince_tiroir.md`, états E1 à E11).

**Décision.**
- Thème `door` réécrit :
  - `TakeStack` (celle de `walls`) sur `quarry_north_outer` ;
  - puis `BuildDoor` sur `wall_front_door`, puis retour.
  - Les séquences `TakePillars`, `BuildPillars`, `TakeLintel` et `PlaceLintel` sont
    retirées.
- `BuildDoor`, le robot immobile du tiroir sorti au tiroir rentré :
  1. tiroir `out` (E3), ascenseur `turn_pair` (E4), plaque `vertical` (E5) ;
  2. ascenseur `pillars` (E6), rangées basse et milieu lâchées, deux pierres posées dans
     la table crue ;
  3. ascenseur `rotate`, plaque `horizontal` (E8) ;
  4. tiroir `in`, ascenseur `up` (E9) ;
  5. approche au contact de 0,149 m à l'allure `approach` (E10), arrêtée par les ToF ;
  6. ascenseur `lintel` (E11, bloqué = posé), rangée haute lâchée, une pierre posée, recul.
- `wall_front_door` à x = 0,501 : les lèvres à 0,650 m, les piliers de 0,79 à 0,90 m (dans
  `wall_front`, 0,75 à 0,95), le linteau posé lèvres à environ 0,79 m.
- E7 (tiroir reculé de 10 mm pour décoller les ventouses) n'existe pas avec la course
  retenue de 140 mm : les ventouses lâchent, puis l'ascenseur remonte à `rotate`.

**Conséquences.**
- Pas d'avance libre près des piliers : la navigation refuse une translation qui passe
  plus près des pierres que le pivotement ne le demande. Les 0,14 m jusqu'aux piliers se
  font donc en une approche au contact, sous `contact_reach` (0,15 m).
- Un goal `Translate` est en float32 : 0,15 dépasse 0,15 après conversion, d'où 0,149.
  Même piège pour une valeur brute de `MoveActuator` à la borne d'une course.
- Mesuré dans Gazebo (temps simulé, depuis le départ) :

  | Étape | Fin |
  |---|---|
  | Pile prise | 5,8 s |
  | Tiroir sorti devant la zone | 14,6 s |
  | Linteau lâché | 25,3 s |
  | Retour au départ | 32,7 s |

  La porte (23 points) prend environ 20 s après la prise, ce qu'estimait l'ADR-073.
- **Éditeur de stratégie.** La porte est découpée en trois séquences, pour que
  `door_and_walls` reste dans la forme que l'éditeur sait réécrire (ADR-037, ADR-064) :
  - `BuildDoor` (E3 à E10), modifiable ;
  - `LayLintel` (E11), écrite à la main : l'éditeur ne lit aucun mouvement d'actionneur
    dont la fin bloquée est acceptée ;
  - `PutAway` (plaque à l'horizontale, tiroir rentré), modifiable, jouée après la porte
    même si celle-ci a échoué.

  Le mur sud passe par `BuildWallVia` (`approach`, puis `place`) : l'étape qui enchaînait
  deux actions ne se lisait pas, si bien que `door_and_walls` n'avait jamais été
  modifiable dans l'éditeur.
- `door_and_walls` : `DoorStandIn` est remplacé par ces séquences (étape 5 de l'ADR-073),
  et `wall_front_door` passe à x = 0,501. Chaque prise ratée avant ses pompes est rejouée
  une fois, en « sinon » de l'étape et gardée par le même drapeau ; une prise qui a
  commencé à aspirer (`stack_held`) ne l'est jamais. Un premier essai avait perdu la
  porte sur un échantillon d'odométrie en retard de 10 ms sous charge (défaut de route).
  Les gardes de temps de l'ADR-073 tiennent sans changement. Mesuré dans Gazebo, trois
  passages :

  | Étape | Fin |
  |---|---|
  | Tiroir sorti devant `wall_front` | 14,6 à 14,8 s |
  | Linteau lâché | 25,0 à 25,3 s |
  | `wall_south` | 51,5 à 51,6 s |
  | `wall_north` | 71,3 à 71,5 s |
  | Retour | 78,2 à 78,7 s |

  La porte et deux murs valent 23 + 16 + 10 = 49 points, comme estimé ;
  `wall_south_diagonal` est sauté par sa garde.

**Vérification.**
- `test_door_and_walls` (Gazebo, jaune) : passé cinq fois de suite (une avant la reprise
  des prises, deux après, deux après le découpage pour l'éditeur) ; `test_door` encore
  une fois après le découpage. Il contrôle la porte sur `wall_front`, les murs sud et
  nord, la pile de `quarry_south_outer` restée dans sa carrière ou posée, et le robot
  dans la salle du trône.
- `test_door` (Gazebo, jaune, `firmware:=false`), passé sur la VM :
- deux pierres debout dans `wall_front` ;
- la troisième couchée dessus, dans la zone ;
- chaque pilier au moins à moitié sous le linteau.
