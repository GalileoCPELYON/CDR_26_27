# Leçons de l'ancien repo

Synthèse de l'analyse de l'ancien dépôt ROS 2 (Jazzy — la base propre cible Lyrical Luth). Chaque défaut → la règle qui le neutralise (reprise dans `conventions.md`). But : **ne pas répéter ces erreurs** dans la base propre.

## Couplage & structure

- **Paquet-dieu** : `my_robot_pi` agrégeait 8 paquets ; tout le risque d'intégration sur un seul launch.
  → *Règle* : pas de paquet-dieu ; composition par launch, dépendances vers `galileo_interfaces` (ADR-009).

## Code mort / dupliqué

- **Doublon** : filtre arène en **C++ et en Python** (seul le C++ tournait).
- **Configs mortes** : `nav2_odom_only.yaml`, `cyclone_localhost.xml` non référencés ; bloc **`amcl`** complet présent mais jamais instancié ; interface `Ascenseur.action` sans client ni serveur.
- **Pipelines dormants commentés** dans les launch : caméra, ArUco, `pick_object_node`, `table_display_node`.
  → *Règle* : zéro code mort/commenté dans `main` ; le dormant vit sur une branche.

## Dérive doc ↔ réalité

- **Deux poses de départ divergentes** : `start_routine` `(0.110/2.890, 1.770)` vs `team_color_keepout` `(0.300/2.700, 1.775)` — avec un commentaire « doit rester cohérent ».
- **`inflation_radius`** : commentaires « 0.5 / 0.16 m » vs valeurs réelles **1.0 / 0.7 m** (potentiellement infaisable sur table 3×2). `obstacle_max_range`/`raytrace_max_range` idem.
- **`ekf.yaml`** : commentaire « yaw activé car IMU désactivée » alors que l'IMU **est** fusionnée.
- `use_stamped_vel: false` alors que toute la chaîne convertit en `TwistStamped`.
  → *Règle* : source unique de vérité (`field.yaml`) ; pas de commentaire contredisant la valeur.

## Conflits d'autorité

- **Double publieur** sur `/switch_start/state` et `/switch_couleur/state` : `interrupt_switch_node` (GPIO, 1 Hz) **et** le dashboard (`ros2 topic pub`) → commande IHM écrasée en ≤1 s.
- `my_robot_pc` (RViz via WiFi) incohérent avec `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
  → *Règle* : une seule autorité par topic ; commandes IHM par service.

## Manifestes & qualité

- `package.xml` avec `description`/`license` = **TODO** (bringup, camera, control, vision, interfaces).
- `my_robot_camera`/`my_robot_vision` ne déclaraient pas leurs `exec_depend` (`v4l2_camera`/`aruco_opencv`).
- **Aucun test** des nœuds custom (seuls les boilerplate ament).
- Fichier launch nommé avec une **espace** (`sllidar_a2m12_launch .py`).
  → *Règle* : manifestes complets, tests + CI obligatoires.

## Robustesse

- **Pas de surveillance active** : aucun nœud ne vérifiait la liveness de Nav2/EKF ni la dérive ; le dashboard **affichait** seulement, et surveillait **`/odom`** qui **n'existe pas** (le robot publie `/odometry/filtered` et `/diff_drive_controller/odom`) → indicateur toujours « absent ».
- **Dépendance bloquante** : `cdr-microros.service` en `oneshot` sans auto-restart + `cdr-ros2.service` en `Requires` → un seul ESP32 mal énuméré bloquait **toute** la pile.
- **Crash = perte d'état** : restart systemd ⇒ retour `WAITING_ARMED`, ~15–20 s perdues sur un match de ~100 s.
- **Filtre LiDAR fail-open** : sur erreur TF, republie le scan brut → les murs/public redeviennent des obstacles.
- **Détection « bloqué » lente** : `movement_time_allowance=30 s` (~⅓ du match) ; recovery limitée à `Wait` (ni spin ni backup).
- **Pas d'E-stop matériel** dans le dépôt (arrêt = cancel logiciel).
  → *Règles* : watchdog qui agit, démarrage tolérant, détection de blocage rapide + recovery sûre, e-stop matériel.

## Localisation

- **Dead-reckoning sans recalage global** (pas d'AMCL/SLAM/balises ; LiDAR = évitement seul) → dérive cumulée non corrigée ; après un choc/patinage, le robot « croit » être ailleurs.
  → *Décision* : on conserve dead-reckoning **mais** on outille la calibration et on ajoute le **recalage par contact mur** en début de routine (ADR-007).

## Ce qui était bien (à garder)

Pile Nav2 cohérente *en soi*, isolation DDS loopback, temps-réel soigné (`taskset`/`isolcpus`, tuning sysctl), watchdog `cmd_vel`, filtre arène C++, adaptation couleur (symétrie + keepout), machine à états tirette, déploiement systemd + AP WiFi, outils `route_editor`/`record_grab_pose`. Voir `roadmap.md` §À récupérer.

> Note : la base propre **abandonne Nav2 et `ros2_control`/micro-ROS** (ADR-001/003), donc certains « points forts » de l'ancien repo (config Nav2, chaîne ros2_control) ne sont **pas** repris — seules les *idées* transférables le sont.
