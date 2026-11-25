# Projet — Robot principal, Coupe de France de Robotique 2027

> Équipe **Galileo, CPE Lyon** — Eurobot / CDR 2027. **Robot principal uniquement** (les PAMI sont gérés par une autre sous-équipe, hors périmètre de ce dépôt).
>
> Ce dépôt démarre **de zéro**, en repartant sur une base propre après analyse d'un ancien repo. Ce fichier oriente Claude Code : lis-le en entier, puis consulte `docs/README.md` avant de coder.

---

## 1. Contexte en une page

- **Compétition** : robots **autonomes** sur une table **3000 × 2000 mm**, deux robots adverses **simultanément** sur la table (détection/évitement obligatoires). Match de **100 s**. Homologation stricte, arrêt d'urgence, départ par **tirette** (jack), adaptation **couleur/côté** (jaune/bleu) par symétrie.
- **Thème 2027 : règlement officiel 1.0 (thème) et 1.4 (général), avec la FAQ officielle,** dans `docs/reglement/`. Le barème est chiffré. Les conséquences pour le robot principal sont relevées dans `docs/reference/reglement-2027.md`. La couche stratégie reste remplaçable sans toucher au HAL ni aux couches basses.
- **Objectif logiciel** : commencer le soft **avant que la mécanique soit prête**, grâce à une **simulation Gazebo** (URDF temporaire), puis brancher le **vrai matériel** via une seule frontière d'abstraction (HAL), sans rien changer au-dessus.

## 2. État actuel du projet

- **Fondation logicielle Phases 0–2 : POC exécutable en simulation.** Le contrat
  public, le firmware de la carte moteurs dans Gazebo (recalage mur inclus), le
  monde Gazebo, la navigation par waypoints et le bringup sont en place. Voir
  **`docs/project/status.md`**, source unique de l'état réellement disponible.
- `galileo_match` sert le cycle de match (ADR-029) ; `galileo_strategy` joue un
  arbre BehaviorTree.CPP par thème pendant le match (ADR-030) ;
  `galileo_perception` arrête le robot devant un adversaire (ADR-038) ;
  `galileo_game` tient la table crue par le robot (ADR-042).
  `galileo_can_catalog` définit le protocole CAN de la carte moteurs (ADR-048),
  `galileo_hal_can` le sert côté Pi (ADR-049) et le firmware de la carte le parle
  (ADR-050), recalage compris (ADR-053) ; les deux tournent ensemble sur
  `vcan`, le firmware compilé pour le PC (ADR-051), et dans Gazebo, où
  `galileo_sim_motors` fait tourner `lib/core` au pas de la simulation sous
  `galileo_hal_can` (ADR-054), seule carte moteurs de la simulation (ADR-057) ;
  jamais encore sur un vrai bus.
  `galileo_localization` ne sert que la séquence de départ (ADR-025). La pince
  de la CAO (ascenseur, plaque tournante, six circuits groupés par rangée,
  verrous dans le HAL) tourne en simulation (ADR-068) ; la carte actionneurs
  a son catalogue, son firmware G0B1 et son nœud `can_actuators` dans
  `galileo_hal_can` (ADR-069), et ce firmware est la pince de Gazebo, hébergé
  par `galileo_sim_actuators` sous `can_actuators` (ADR-070) ; jamais encore
  sur la carte ni sur un vrai bus. Ne pas
  inventer de scaffold ou de faux comportement pour compléter la pile visuellement.
- ROS 2 cible : **Lyrical Luth (LTS)**. Simulateur : **Gazebo (gz)** + `ros_gz`.

## 3. Comment aider sur ce dépôt (instructions Claude Code)

1. **Contrats d'abord.** Rien ne se code avant que les types concernés existent dans `galileo_interfaces`. Toutes les couches communiquent par actions/topics/services, **jamais** par import direct d'un autre paquet métier.
2. **Respecte la frontière HAL.** Au-dessus du HAL : aucune connaissance du CAN, du STM32, du PID. En dessous : aucune connaissance de la stratégie. Le swap sim↔réel ne change rien au-dessus du HAL : sur le robot comme en simulation, `galileo_hal_can` ; dans Gazebo, il parle au firmware de toute carte qui en a un (ADR-054, ADR-057, ADR-070), et `galileo_hal_sim` n'émule que les cartes sans firmware.
3. **Sim-first.** Toute fonctionnalité doit tourner en simulation avant le réel. Ce que le contrat promet se code dans `galileo_hal_core`, jamais dans un backend ; si tu ajoutes une primitive HAL, son exécution va dans le firmware de la carte, qui la porte en simulation comme sur le robot (ADR-057).
4. **Ne réintroduis JAMAIS les anti-patterns de l'ancien repo** (cf. `docs/project/conventions.md`) : pas de code mort/commenté dans `main`, une seule source de vérité pour les constantes, pas de dérive commentaire↔valeur, une seule autorité par topic, manifestes complets, tests + CI.
5. **Complexité justifiée seulement.** On accepte une complexité si elle simplifie le futur ; sinon on s'en passe. En cas de doute, propose l'option la plus simple d'abord.
6. **Pas de Nav2, pas de `ros2_control` complet, pas de micro-ROS** (décisions verrouillées, cf. `docs/design/decisions.md`). Si tu penses qu'il faut y revenir, ouvre la discussion explicitement, ne le fais pas en douce.

## 4. Décisions clés verrouillées (détail + raisons : `docs/design/decisions.md`)

| # | Décision |
|---|---|
| ADR-001 | Communication Pi↔cartes via **pont SocketCAN** sur le Pi. **Pas de micro-ROS.** Cartes = esclaves CAN « bruts ». |
| ADR-002 | MCU : **STM32G473** (carte moteurs ; G474 en rupture, oct. 2026), **STM32G0B1** (cartes simples). Remplace l'ancien ESP32/F446. |
| ADR-003 | **Pas de Nav2, pas de `ros2_control` complet.** Navigation/contrôle maison, légers. |
| ADR-004 | Interface de mouvement = **actions** (`GoToPose` en **PID 3 temps** : angle→distance→angle, `Rotate`, `Translate`, `Recalibrate`). **Pas** de flux `cmd_vel` public. |
| ADR-005 | Odométrie = **2 roues folles** + encodeurs (8000 tics/tour). **Gyro = source primaire du cap θ** ; encodeurs = distance. EKF (sur le STM32) surtout pour fusionner le recalage + croiser le cap. |
| ADR-006 | Stratégie = **Behavior Tree** (BehaviorTree.CPP). Primitives agnostiques + arbres XML par thème. |
| ADR-007 | Localisation = **odométrie + recalage par contact mur**. Pas d'AMCL/SLAM/balises. **LiDAR = perception/adversaires uniquement** (monté haut, voit les mâts, pas les bordures de 70 mm). |
| ADR-008 | **Sim-first** : Gazebo + URDF, swap au niveau HAL (révisé par ADR-054 et ADR-057 : le firmware de la carte moteurs tourne dans Gazebo). |
| ADR-009 | **Monorepo**, contracts-first, préfixe `galileo_`, dépendances qui pointent vers le bas, **pas de paquet-dieu**. |
| ADR-012 | Pose conforme **REP-105** : `map→odom→base_footprint→base_link`; le HAL adapte, le STM32 conserve état continu + correction. |
| ADR-013/014 | Capacités honnêtes et **bringups sim/robot séparés** pour ne jamais installer Gazebo sur le robot. |
| ADR-015 | **PID 3 temps, EKF, détection de blocage et watchdog moteur sur STM32G473** ; aucune boucle moteur fermée par le Pi. |
| ADR-019 | La simulation publie une **odométrie qui dérive** (depuis ADR-057 : capteurs simulés de `sensors.yaml` sous l'EKF de la carte) ; la vérité terrain Gazebo n'est jamais republiée. |
| ADR-020 | Accostage borné ; v0.2/ADR-022 : correction nominale inférée, incertitude conservée, jamais la tangentielle. |
| ADR-021 | `galileo_navigation` planifie des waypoints et **propage tel quel** le résultat du HAL ; il ne décide pas quand recaler. |
| ADR-022 | Lease HAL pour toute manœuvre, permissions indépendantes, attentes bornées, pose atomique avec révision ; accostage sensorless inféré. |
| ADR-023 | `MotionOutcome` réserve **zéro** (`UNKNOWN`) : un résultat non renseigné, ou contredit par le statut ROS, n'est jamais lu « succès ». |
| ADR-024 | Le HAL publie ses serveurs d'action sur un timer dédié, hors du chemin de l'odométrie, et `READY` n'est annoncé qu'une fois les quatre créés. |
| ADR-025 | Séquence de départ annexe : pose de coin **déclarée** au HAL (`InitializePose`), deux bords perpendiculaires, contact incohérent **rejeté**, orchestrée par `galileo_localization`. |
| ADR-026 | Écran tactile opérateur `galileo_hmi` : Qt natif sur le Pi, client des interfaces publiques uniquement, **jamais** de départ de match ni de rôle de sûreté. |
| ADR-028 | Enveloppe d'erreur : la séquence de départ réussie la **resserre** une fois garée ; en match, un contact sans capteur ne la réduit toujours pas. Borne HAL sim fondée sur des erreurs systématiques. |
| ADR-029 | `galileo_match` : seule autorité couleur/chrono, **source de permission `match`** (mouvement refusé armé et après la fin) ; tirette publiée par le **HAL** (`StartCord`, zéro réservé). |
| ADR-030 | Stratégie v1 : thème = `tree.xml` (quoi) + `points.yaml` côté jaune (où), bleu miroité par `galileo_config` ; feuilles génériques derrière une interface `Robot` ; arbre joué seulement en `RUNNING` ; thème choisi à l'écran en préparation (`strategy/select`). |
| ADR-031 | Séquences = sous-arbres BT paramétrés par des **lieux** (`themes/<thème>/sequences/`), appelés par `tree.xml` ; échec remonté à l'arbre ; validées au démarrage ; jouées seules par `strategy/run_sequence` **en `PREPARING` seulement**. |
| ADR-032 | Feuilles `Translate`/`Rotate` relayées par la navigation (même lease) ; `Recalibrate` depuis un lieu qui porte son `wall`, orchestré par **`galileo_localization`** qui juge le contact et **annule** un contact incohérent (pose d'avant redéclarée, enveloppe jamais réduite). |
| ADR-033 | Actionneurs **nommés dans `robot.yaml`** avec positions nommées, `feedback: true/false` ; action HAL `actuators/move` (`MoveActuator`) : `REACHED` mesuré ou `COMMANDED` en boucle ouverte, **même permission que le mouvement** (refus armé/fin/arrêt d'urgence), pas de lease ; feuille `MoveActuator`. |
| ADR-034 | Contrat HAL servi **une fois** par `galileo_hal_core` ; un backend n'est que les cartes (`MotionBackend` : estimation, mouvement pas à pas, droit de rouler expirant, déclaration ; `Mechanisms` : cible, mesure). |
| ADR-035 | Chaque mouvement/actionneur écrit sa raison d'échec (`none`, `blocked`, `timeout`, `refused`, `stopped`, `lost`, `fault`) dans `{@failure}` du blackboard racine ; condition `FailedBecause reason=…`, vérifiée au chargement. |
| ADR-036 | Étapes du plan à **décisions** (temps restant, drapeaux, réessai si bloqué, « sinon », drapeaux levés si réussite) rendues en BT standard ; **mémoire du match** = drapeaux booléens `SetFlag`/`FlagIs` sur le blackboard racine, lecture sans écriture refusée au démarrage. |
| ADR-037 | Chaque feuille possède son opération ; conflits de ressources parallèles refusés, attentes monotones bornées, arrêt des enfants confirmé avant fin de séquence. XML réécrit seulement si entièrement représentable et validé par le moteur avant sauvegarde. |
| ADR-038 | `galileo_perception` : source de permission **`perception`** retirée quand le robot **roule vers** un obstacle plus proche que sa distance d'arrêt (jamais à l'arrêt) ; mouvement interrompu → `PREEMPTED` ; publie `perception/obstacles`. En sim, **scan calculé** sans rendu contre les adversaires de `galileo_sim_opponents` (`sim/opponents`). |
| ADR-039 | Carte initiale dans `field.yaml` v3 : zones et pierres nominales, sources explicites, symétrie et SVG partagé par les interfaces ; aucun état observé ni collision implicite. |
| ADR-040 | Un lieu de thème qui sert un élément de la carte le déclare (`at:` dans `points.yaml`) et **porte son nom** (côté jaune, bleu déduit) ; vérifié au chargement ; l'éditeur nomme ainsi un lieu posé sur un élément. |
| ADR-041 | Pierres initiales = obstacles : la navigation garde le **rayon de pivotement** des empreintes de carrières (ligne droite si dégagée, sinon détour par graphe de visibilité, deux coins de suite fusionnés en un si dégagé, sinon `NO_ROUTE`) ; lieux trop proches refusés au chargement ; Gazebo pose les 30 pierres **dynamiques** depuis `game_map`. |
| ADR-042 | `galileo_game` : **table crue** (`game/state`), déduite uniquement des actions réussies déclarées par la stratégie (`game/move_stones`, feuilles `TakeStones`/`PutStones` sur des lieux `at:`), remise à zéro à l'armement ; la navigation contourne ce qu'elle porte (carrières non vides, tours et murs construits). Jamais la vérité Gazebo. |
| ADR-043 | Robot conforme au règlement général (`robot.yaml` v3, section `rules` vérifiée au chargement) : châssis 350 mm, BAU à 375 mm, **mât de balise** 80 mm à 430 mm ; **LiDAR dans une fente du mât, plan à 380 mm** (au-dessus des piles de 330 mm) ; il ne voit que les mâts adverses, la perception garde `opponent_reach` pour leur corps. |
| ADR-044 | (précisée par ADR-060) **Préhenseur** : plaque avant sur ascenseur (`lift`, 18 mm), **6 ventouses en 3 rangées de 2**, une par pierre d'une pile ; un circuit pompe + vanne par rangée (kit robot-maker 605, boucle ouverte) ; la plaque est la face de contact (empreinte 250 × 300 mm) ; prend une carrière entière = un **mur** ; approche bornée `NavigateTranslate.contact` ; thème `walls` (remplace `towers`) ; prise physique Gazebo par le système `galileo_simulation::Suction`. |
| ADR-047 | **Charge portée** : le HAL déduit des pompes (une rangée allumée ou qui relâche = porte) l'**empreinte** et les **plafonds d'allure**, publiés ensemble sur `robot/load` (`LoadState`, + `robot/footprint` pour RViz) ; source unique `galileo_config.body` ; admission au rayon courant, `begin(motion, limits)`, recalage refusé en charge ; pompes basculées **à l'arrêt** seulement ; navigation, perception, écran et éditeur suivent ; lieux `at:` d'un mur/tour vérifiés chargés. |
| ADR-048 | **Catalogue CAN** : source unique `galileo_can_catalog/config/catalog.yaml` ; le Pi le lit à l'exécution, les firmwares compilent un codec C **généré** au build (jamais commité) ; ID = classe<<8 \| nœud<<4 \| index ; limites arrondies vers le bas, bornes d'erreur vers le haut ; **zéro réservé** (énumérations, `txn`, `req`…) ; **empreinte CRC-32** échangée à `link_open` (catalogues différents → pas de mouvement) ; mouvement = `motion_caps` + cible joints par `txn`, `drive_grant` = droit de rouler à **durée** relative ; estimation = 4 trames de même `stamp_ms` + `correction`. v0 : carte moteurs ; recalage ajouté par ADR-053. |
| ADR-049 | **Backend CAN** `galileo_hal_can` : SocketCAN par la **bibliothèque standard** (pas de python-can) ; couches transport / board (protocole, sans ROS) / backend ; **le HAL refuse de démarrer** si la carte ne répond pas, tourne un autre catalogue ou refuse la pose de départ ; profil et tolérances **lus sur la carte** ; nouveau `boot_id` → défaut à redémarrage ; `Recalibrate` jugé par la carte (ADR-053). |
| ADR-050 | **Firmware carte moteurs sur le catalogue** : codec généré au build (bornes `_MIN`/`_MAX` comprises) ; `app_link.c` dans `lib/core`, même `motion.c`, plafonds qui n'abaissent que le profil ; mouvement démarré au **premier `drive_grant`** (sinon `stopped`/`expired` à 500 ms) ; **lien ouvert = la console ne pilote plus** (garde `stop`) ; **enveloppe table sur la carte** (modèle ADR-028 + échelle gyro) ; seules les bornes saturent, toute autre valeur hors champ n'est **pas envoyée** ; file d'émission 32 trames ; `boot_id` par le RNG ; `0x7F0`/`0x7F1` supprimées. |
| ADR-051 | **Firmware dans la simulation** : `lib/core` inchangé compilé pour le PC (`host/motors_host`, Linux), `app_tick` à 1 kHz temps réel (`--rate`) ; BSP simulé = **modèle cinématique** des tests de scénario (`host/model`, partagé) ; bus robot sur **SocketCAN/`vcan`**, console stdin/stdout ; Gazebo plus tard ; `galileo_hal_sim` inchangé ; test `test_firmware_vcan.py` sauté sans `vcan` ; contrat partagé complet (ADR-053). |
| ADR-052 | **La loi de mouvement vise la cible** (`sqrt(2a d)`) ; la **tolérance ne juge que l'arrivée** : rien à faire si l'on y commence, arrêt quand continuer laisserait plus d'erreur (moitié d'une période à la vitesse courante), dépassement ou blocage dans la tolérance = arrivée, dernier tronçon d'un `goto` droit ; même loi sim et firmware. |
| ADR-053 | **Recalage sur le catalogue : la carte juge le contact.** `motion_dock` (direction de poussée, coordonnée, zone libre) complété par `motion_caps` ; profil d'accostage **sur la carte** (seul le budget passe, `motors_docking`) ; `dock.c` = portage de `recalibration.py` ; `inferred` corrige normale + cap, jamais la tangentielle, **enveloppe élargie** ; correction → `dock_result` (verdict, révision, résidus) → statut `concluded` ; le contrat partagé tolère la résolution du fil (2 mm, 2e-4 rad). |
| ADR-054 | **Firmware de la carte moteurs dans Gazebo** (révise ADR-008/013) : `galileo_hal_can`, inchangé, face à `lib/core` hébergé par le système gz `galileo_sim_motors::MotorBoard` (MKS → joints des roues, roues folles et gyro lus sur le châssis, `host/model` réutilisé, compilé par `cmake/motors_core.cmake`) ; `galileo_hal_sim` ne garde qu'actionneurs et tirette ; **un `app_tick` par milliseconde simulée**, rattrapé après chaque pas de 20 ms, actionnement au pas suivant ; droit de rouler et horodatage en temps simulé, fraîcheurs du Pi en monotone, facteur temps réel ≤ 1 (testé à 0,5) ; bus robot = **datagrammes Unix abstraits** (`can.channel: sim:<bus>`, `DatagramTransport`), pas `vcan` ; la dérive vient des capteurs simulés (`sensors.yaml`) et de l'EKF. |
| ADR-057 | **Le firmware, seule carte moteurs de la simulation** : plus de `hal:=`, ni DiffDrive, ni watchdog `cmd_vel` ; `galileo_hal_sim` n'émule que les cartes sans firmware (actionneurs, tirette) ; timings du contrat dans `galileo_hal_core/config/hal_contract.yaml` ; profils de mouvement et d'accostage dans `robot.yaml` (`robot.motion`, `robot.docking`), compilés dans `robot_params.h` et lus par l'éditeur ; une suite d'acceptance, un job CI. |
| ADR-058 | **Chaque message coûte à chacun de ses abonnés** : pose publique (`odom`, TF, `localization/state`) à `publication.period` (25 Hz, une estimation de la carte sur deux), distincte de `control.period` (50 Hz, mouvements) et plus courte que `odom_stale_timeout` ; en sim, `sim_actuators` ne publie une sortie qu'au changement ou à un nouvel abonné. Le CPU d'un nœud Python vient du nombre de messages, pas de ses callbacks. |
| ADR-059 | (**remplacée par ADR-060**, conservée pour l'historique) **Tête à quatre axes, tours et porte** (barème officiel : tour 6 pts/pierre, porte 23) : plaque à **4 ventouses en deux colonnes** (±0,12 m), **une vanne par ventouse** ; **tête centrale** (`head_x`, `head_y`, `head_z`, `head_roll` mesurés + `head_vacuum`) par une fente en « + », qui tient la pierre du milieu d'une pile ; **roulis centré à 175 mm** (pierre 6–344 mm) pour dresser ; **kit de 3 tours** en une visite de carrière (pierres garées debout sur les colonnes) ; **porte posée assemblée** depuis la cour (linteau par sa bande basse, tête ≤ 348 mm) ; ADR-047 amendée : 5 vannes, empreintes `loaded` et `reaching` (tête sortie) ; thème `castle`. |
| ADR-060 | **Le socle : murs + Graal sur le toit + retour**, fiabilité d'abord ; tours et porte en extension. Avant : plaque **pleine** sur un seul rail, **3 rangées de 2 ventouses Piab B35** (Ø35, y = ±0,09 m), une vanne par rangée, pompes sur le châssis ; `lift.max` borné pour qu'une pile reste sous 350 mm (330 + 18 + tolérance), vérifié au chargement. Arrière : **ascenseur dans une baie** (`robot.grail_lift`, v4) qui monte la **palette** du Graal au-delà de **cliquets passifs** à 305 mm, repliés dans une poche de la paroi (10 × 3 mm, palette dépassée de 12 mm ; chariot MGN7C butée, sommet 347,5 mm ; cliquets sous réserve de la FAQ) ; dans Gazebo (`grail:=true`) Graal porté par contact, cliquets approchés par le système `Pawls`, séquence `GrailToRoof`, acceptation `test_grail` ; départ jaune à (0,25 ; 1,085), Graal à (0,25 ; 0,83) ; **le Graal est un élément de la table crue** (`GameElement.GRAIL`, seul celui de la couleur jouée, une fois posé : `grail_placed`), évité par la navigation, enfourché par un **recul au contact** borné par `route.back_contact_reach` (calculé depuis `robot.yaml`), déclaré pris (`TakeStones place="grail"`) ; l'arbre `walls` garde chaque étape par sa durée mesurée plus le retour par le Graal (coupe à 17 s), enchaîne trois murs tant que le temps le permet, se recale une seule fois avant le Graal s'il reste 28 s, rentre par le Graal les mains vides, sinon à `start`, chargé à `home_loaded` ; acceptation `test_walls_grail` ; la séquence de départ part du coin nord et ne passe jamais sur le Graal, qui peut rester posé (contact ouest à y = 1,085) ; mât et LiDAR avancés à +0,06 m, bouton d'arrêt à côté du mât, deux roulettes arrière hors de l'axe. Thème `castle` et empreinte `reaching` retirés. Valeurs non mesurées marquées `HYPOTHESIS`. |
| ADR-061 | **Le temps des déplacements se mesure** : banc de référence dans Gazebo (six trajets, temps simulé : 52 % du temps en rotations sur place, 0,9 s d'arrêts entre commandes) ; `k_lin` 1,5 → 3 (le terme proportionnel ne prend la main qu'à 0,18 m de la cible, arrêt à 0,4 mm près) : −11,4 % mesuré, erreurs inchangées ; `k_ang` à décider (précision) ; les actionneurs simulés mesurés lisent la liaison Gazebo (`sim/joint_states`) pour juger `REACHED` ; trajectoire continue = rouvrir ADR-004. |
| ADR-062 | **Allures nommées** : `robot.paces` (`robot.yaml`), plafonds sous le profil de la carte vérifiés au chargement ; `string pace` sur `GoToPose`/`Translate`/`Rotate` et leurs pendants de navigation (vide = profil entier, le rapide par défaut), relayé par la navigation ; le HAL **rejette** un nom inconnu et applique le plus strict de l'allure et de la charge ; port `pace` des feuilles, refusé au démarrage s'il est inconnu ; contacts de `TakeStack`/`GrailToRoof` en `approach` ; firmware et CAN inchangés. |
| ADR-063 | **Plaque jamais à moins de 3 mm du sol** : `gripper.floor_clearance` (butée mécanique, vérifiée au chargement), position basse `bottom_z` à 13 mm, butée basse de `lift_joint` à 3 mm dans Gazebo ; `ActuatorState.in_place`, et le match **n'arme pas** tant qu'un actionneur n'est pas à sa consigne. |
| ADR-064 | **Éditeur de stratégie relié à Gazebo** : `strategy_editor --sim` lance la sim avec `strategy:=false` (moteur non lancé par le bringup) ; l'éditeur fait tourner le moteur sur ses thèmes **sources**, relancé à chaque enregistrement ; client des interfaces publiques (au départ, séquence, match, arrêt), pose publiée dessinée sur la table ; paramètres de thèmes en une source (`strategy_themes_parameters`) ; **import** de lieux et séquences d'un autre thème (une séquence apporte ses lieux, l'existant gardé sauf remplacement, jamais une séquence écrite à la main). |
| ADR-065 | **Recalage par la face arrière** : deux **fins de course** en bas des bords arrière (NC, hors baie du Graal et roulettes), lus par la **G473** qui arrête la poussée, pivote sur un seul levier ; verdict `CONTACT_CONFIRMED` (normale et cap mesurés, fenêtre toujours exigée) qui **resserre l'enveloppe** même en match (ADR-028 rouverte) ; accostage sans capteur gardé en **repli** si un levier est en défaut ; **recalage permis en charge** (pile devant) ; face avant réservée à la pince. |
| ADR-066 | **Trois ToF VL53L4CD sur la pince**, un par rangée, lus par la **G473** (I2C4 PC6/PC7, XSHUT, ULD de ST portée) : `Translate.sensed` (posé par la navigation sur toute approche au contact vers l'avant) arrête le robot à `stop_distance` de la pile **sans pousser**, blocage en repli ; une pile de carrière droit devant sert de **repère sur un axe** (jamais le cap) si les trois rangées concordent et l'écart tient dans l'enveloppe, qui devient au plus `accuracy + placement_tolerance` ; leviers d'ADR-065 déplacés sur PC10/PC9 ; rien pour une carrière vide. |
| ADR-067 | **Le robot de la CAO** : `robot.yaml` **v5** suit `mechanical/ROBOT.SLDASM` (empreinte −113/+146,4 × 330 mm, roues Ø73 à 180 mm, 4 patins `skids`, roues folles Ø80 à 323 mm, plaque 240 × 250, leviers à ±145 mm) ; **sans Graal** (`grail_lift`/`grail` facultatifs et retirés, `GrailToRoof` hors des thèmes, `grail:=` refusé sans ascenseur) ; l'URDF garde des **collisions primitives** et prend les **pièces de la CAO** pour visuels (STL par lien, `software/tools/cad_meshes`) ; `gripper_plate` sur l'axe de l'AX-12, fixe. (visuels et plaque révisés par ADR-068) |
| ADR-068 | **La pince de la CAO** (simulation) : URDF, cotes (`config/cad.yaml`) et visuels `.dae` exportés par `software/description/export_ros.py` (sw2robot), seules roues, `suction_lift_joint` et `suction_plate_joint` mobiles ; `robot.yaml` **v6** : `lift` 0–50 mm (`down`/`rotate`/`carry`/`up`), `plate` AX-12 0–90° (`horizontal`/`vertical`), **six circuits** `vacuum_<rangée>_<left\|right>` (`release`/`hold`/`suction`) et **groupes** `vacuum_<rangée>` (`gripper.rows`) qu'un goal `MoveActuator` déplace ensemble ; **verrous dans `galileo_hal_core`** (`gripper_guard.py`) : plaque seulement ascenseur entre 4 et 16 mm, ascenseur hors de cette bande seulement plaque à 0, ascenseur ≤ 18 mm et pas d'aspiration au-dessus tant qu'un circuit aspire ou maintient ; `hold` compte comme chargé ; Gazebo : `Suction` un circuit par ventouse (lâche < 0,25, prend ≥ 0,75), mesures sur `sim/joint_states` republiées sur `joint_states` ; firmware et catalogue CAN par ADR-069. |
| ADR-069 | (Gazebo : ADR-070) **Carte actionneurs sur le catalogue** (nœud `actuators`) : **consignes** `lift_target`/`plate_target`/`vacuum_set` répétées par le Pi tant que les trames d'état n'en renvoient pas l'écho, aucune transaction ; **`vacuum_set` à 10 Hz = vie du Pi** (500 ms sans : lien fermé, pompes arrêtées, rien lâché) ; ascenseur **référencé au premier goal** sur son fin de course NF (fil coupé, fin de course muet → défaut ; pas perdus → re-référencé), lu en haut de course tant que non référencé ; pompes échelonnées (régulateur 12 V) ; firmware `actuators_g0b1` organisé comme `motors_g473`, commun dans `software/firmware/common` ; `CanMechanisms` + nœud `can_actuators` (`galileo_hal_can`), qui refuse de démarrer sans la carte et s'arrête si elle est perdue ; Gazebo garde `sim_actuators`. |
| ADR-070 | **Firmware de la carte actionneurs dans Gazebo** : système gz `galileo_sim_actuators::ActuatorBoard` (`lib/core` du G0B1 et `host/model`, par `cmake/actuators_core.cmake`, un `app_tick` par ms simulée) sous `can_actuators`, qui remplace `sim_actuators` ; **un bus simulé par carte** (`DatagramBus` dans `firmware/common/host`, `open_bus` côté Pi, `sim:<bus>`) ; Gazebo suit chariot, palonnier et circuits sur `<sim>/actuators/<nom>` (contrôleurs et `Suction` inchangés) ; liaison de l'ascenseur décollée de sa butée où DART ne la commande plus ; ascenseur non référencé = pas d'armement, l'écran, l'éditeur et les acceptations (`home_actuators`) remettent la pince au départ ; `galileo_hal_sim` ne garde que la tirette. |
| ADR-071 | **Réarmer l'ascenseur à la demande** : `bool home` sur le goal `MoveActuator` (`Mechanisms.homes/home/homing`, verdict suspendu pendant le référencement, échéance comptée de sa fin, verrous jugés jusqu'au bas de la course) ; compteur `home` (u8, 0 = aucun) dans `lift_target`, écho dans `lift_state`, la carte oublie son zéro et se référence (en bas : dégagement puis retour sur le fin de course) ; bouton **Réarmer l’ascenseur** sur la page Recalage de l'écran. |
| ADR-072 | **La porte en deux voyages** : `gripper.construction_lift` (`rotate`, `stand`, `lintel`, `up`) = positions que l'ascenseur **chargé** atteint encore, au-dessus d'une zone de construction seulement (pierres > 350 mm, E.1.b) ; le HAL ne les accepte **que par leur nom** ; une séquence qui en nomme une doit poser des pierres elle-même (`PutStones`), vérifié au démarrage ; thème `door` : deux pierres du haut d'une carrière dressées en piliers (`TakePillars`/`BuildPillars`, celle du bas reste), linteau = pierre du haut d'une **autre** carrière (`TakeLintel`/`PlaceLintel`) ; une rangée qui voit dès le début de l'approche la pierre qu'elle tient est écartée de l'arrêt ToF (firmware) ; plaque à sens unique → lieu des piliers par couleur (`IsSide`) ; un seul voyage impossible (course 104 mm). |
| ADR-073 | **Plan de match `door_and_walls`** : porte sur `wall_front` (aujourd'hui `DoorStandIn` : la pile posée en mur à la place des piliers, puis **9 s d'attente**, le temps estimé de la porte), puis `wall_south` et `wall_north` depuis la cour, `wall_south_diagonal` depuis l'extérieur seulement s'il reste le temps ; ordre imposé par le château qui se referme et par le rayon de pivotement chargé (0,313 m) autour des murs posés ; mesuré dans Gazebo : porte et 2 murs, retour à 77 s, soit 49 points avec la vraie porte ; étapes d'intégration de la porte listées dans l'ADR. |
| ADR-074 | **La pince à tiroir de la CAO dans l'URDF** : nouvelle extraction sw2robot ; `suction_drawer_joint` (prismatique +x, 0–140 mm), pignon en mimic (−33,333 rad/m), `suction_plate_joint` sur l'AX-12 du tiroir (0–90°), tête du linteau fixe sur l'ascenseur (rangée haute) ; tiroir **mobile dans Gazebo** (butées mécaniques, frottement de maintien) mais **sans actionneur** (`robot.yaml`, HAL, CAN, firmware : étapes de l'ADR-073) ; repères `suction_plate_frame` et `suction_head_frame` confondus au repos, `Suction` un `<link>` par rangée ; `gripper.depth_x` 0,0262 ; `test_door` (deux voyages) n'est plus jouable avec cette pince. |
| ADR-075 | **Le tiroir commandé, d'abord par une carte émulée** : `robot.yaml` **v7** (`drawer` mesuré 0–140 mm `in`/`out`, `turning_lift` 38–93 mm vide et `turning_lift_loaded` 82–93 mm paire tenue, `on_plate` par rangée, `turn_pair`/`pillars` de construction) ; verrous : plaque seulement tiroir en fin de course et ascenseur dans sa bande, tiroir rentré seulement plaque à 0, ascenseur qui attend une plaque qui tourne ; tiroir **à l'arrêt seulement**, **aucun mouvement du HAL tiroir sorti** ; bringup `firmware:=false` par défaut = carte émulée de `galileo_hal_sim` restaurée (Gazebo suit `<sim>/actuators/*`, mesures sur `<sim>/joint_states`) ; `firmware:=true` refusé tant que le catalogue ne porte pas le tiroir (ADR-070 suspendue). |
| ADR-076 | **La porte en un voyage** (thème `door`) : `TakeStack` sur `quarry_north_outer`, puis `BuildDoor` sur `wall_front_door` (x 0,501) : tiroir `out`, `turn_pair`, plaque `vertical`, `pillars`, rangées basse et milieu lâchées, `rotate`, plaque `horizontal`, tiroir `in`, `up`, approche au contact de 0,149 m (`contact_reach` 0,15, goal en float32), `lintel`, rangée haute lâchée ; anciennes séquences en deux voyages retirées ; mesuré dans Gazebo : linteau lâché à 25 s, retour à 33 s ; `door_and_walls` joue `BuildDoor` (porte puis `wall_south` et `wall_north`, retour à 78 s, 49 points, trois passages), prises ratées avant les pompes retentées une fois. |

## 5. Stack & matériel (détail : `docs/reference/hardware.md`)

- **Cerveau** : Raspberry Pi 5, ROS 2 Lyrical Luth, **physiquement sur le bus CAN** (HAT/USB-CAN, SocketCAN).
- **Base** : différentiel 2 roues, **moteurs pas-à-pas**, 2 roues folles d'odométrie.
- **Capteurs** : encodeurs (8000 t/tr), **IMU/gyro**, **LiDAR** en hauteur.
- **Bus** : **CAN classique** aujourd'hui, **FDCAN-ready** (G4/G0 le permettent). NB : classique et FD ne se mélangent pas sur un même bus → si un jour FD, tous les nœuds doivent être FDCAN, Pi compris.
- **Cartes CAN** : moteurs (G473 ; 2 steppers+drivers, 2 encodeurs, IMU, PID 3 temps + EKF local), actionneurs (G0B1 ; servos, pompes), match I/O (G0B1 ; tirette, LEDs).

## 6. Structure cible du dépôt (détail : `docs/design/architecture.md`)

```
.
├── CLAUDE.md
├── docs/                           # CE bundle de contexte
├── mechanical/                     # CAO SolidWorks (châssis, groupe moteur, encodeurs, actionneurs…)
├── electronics/                    # projets KiCad, un dossier par carte (schéma, PCB, fabrication)
└── software/
    ├── ros2_ws/src/
    │   ├── galileo_interfaces/     # LE socle (.action/.msg/.srv) — dépend de rien
    │   ├── galileo_config/         # schémas + field.yaml/robot.yaml autoritaires
    │   ├── galileo_description/    # URDF/xacro + meshes
    │   ├── galileo_hal_core/       # le contrat HAL, servi une fois au-dessus d'un backend
    │   ├── galileo_hal_can/        # backend SocketCAN : robot, et firmware dans Gazebo
    │   ├── galileo_hal_sim/        # sim : cartes sans firmware (tirette)
    │   ├── galileo_hal_contract_tests/ # tests black-box partagés sim/CAN/HIL
    │   ├── galileo_can_catalog/    # catalogue CAN : source unique du protocole Pi↔cartes
    │   ├── galileo_localization/   # orchestration autour de la pose HAL (séquence de départ)
    │   ├── galileo_perception/     # LiDAR → adversaires + préemption sécurité
    │   ├── galileo_navigation/     # pose cible → waypoints
    │   ├── galileo_strategy/       # moteur BT + primitives ; arbres XML séparés
    │   ├── galileo_strategy_editor/ # éditeur graphique des thèmes de stratégie
    │   ├── galileo_match/          # cycle de match : tirette, couleur, timer, freeze
    │   ├── galileo_game/           # table crue : pierres par élément, déduites des actions du robot
    │   ├── galileo_hmi/            # écran tactile opérateur (Qt), client des interfaces
    │   ├── galileo_simulation/     # assets Gazebo privés + système ventouses
    │   ├── galileo_sim_operator/   # sim : mains de l'opérateur (téléportation au coin)
    │   ├── galileo_sim_motors/     # sim : firmware de la carte moteurs dans Gazebo (ADR-054)
    │   ├── galileo_sim_actuators/  # sim : firmware de la carte actionneurs dans Gazebo (ADR-070)
    │   ├── galileo_sim_opponents/  # sim : adversaires Gazebo + scan calculé sans rendu
    │   ├── galileo_sim_bringup/    # entrypoint Gazebo : firmwares sous hal_can + tirette émulée
    │   └── galileo_robot_bringup/  # futur entrypoint matériel, échec honnête actuel
    ├── firmware/                   # projets STM32 (hors colcon)
    │   └── motors_g473/  actuators_g0b1/  match_io_g0b1/   # codec CAN à générer au build (ADR-048)
    └── tools/                      # docker, sim, runner de CI (ci_runner/), futurs route_editor + calibration odo/gyro
```

## 7. Index des documents

L’index canonique et la responsabilité de chaque page sont dans
`docs/README.md`. Ne pas ajouter de rapport daté au niveau racine de `docs/` :
intégrer les conclusions durables à la référence concernée et laisser
l’historique détaillé à Git.

> **Avertissement de fraîcheur** : les hypothèses initiales datent de juin 2026 ;
> le thème 2027 est en **version officielle 1.0** (octobre 2026) avec barème
> chiffré. Le statut logiciel courant vit dans `docs/project/status.md` et les
> exigences du thème dans `docs/reference/reglement-2027.md`. Revalider à chaque
> clarification de la FAQ avant de figer les mécanismes et la stratégie.

## 8. Vérifier son travail

L'équipe travaille sous macOS, Linux et Windows : le conteneur est la voie commune, ne pas
supposer `colcon` ou ROS installés sur l'hôte. Les commandes `docker` se lancent depuis la
racine du dépôt, le dossier qui contient `Robot_principal/` et `PAMI/` (bash ou PowerShell) ;
le conteneur monte `Robot_principal/` sur `/workspace`. Détail : `README.md`.

- Tout, comme la CI (5 à 6 min) :
  `docker build -t galileo-ci -f .devcontainer/Dockerfile .` puis
  `docker run --rm -v "$PWD/Robot_principal:/workspace" -w /workspace/software/ros2_ws galileo-ci bash -lc 'source /opt/ros/lyrical/setup.bash && rm -rf build install log && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash && colcon test && colcon test-result --verbose'`
- Rapide, sans Gazebo : `colcon test --packages-skip galileo_sim_bringup`
- Un paquet : `colcon test --packages-select <paquet>` ; un fichier : `python3 -m pytest src/<paquet>/test/<fichier>.py -q`
- Firmware : dans `software/firmware/motors_g473` (et `actuators_g0b1`), `cmake --preset host && cmake --build --preset host && ctest --preset host`
- Toujours `rm -rf build install log` après un changement dans `galileo_interfaces`.

Ne jamais déclarer un changement terminé sans avoir lancé au moins la suite rapide du paquet touché.
