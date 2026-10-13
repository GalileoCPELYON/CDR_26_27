# Roadmap & ordre de construction

Approche **sim-first, incrémentale**. Objectif : un robot qui « joue » entièrement en simulation **avant** que la mécanique existe, puis bascule au réel sans toucher aux couches hautes.

## Phases

### Phase 0 — Fondations
- **POC implémenté.** Monorepo, `software/ros2_ws/`, environnement Lyrical reproductible,
  CI (`colcon build`/`test`/lint), `CLAUDE.md` + `docs/`.
- **`galileo_interfaces`** : les actions/services/topics du [contrat HAL](../reference/hal-contract.md).
- `galileo_config` : `field.yaml` et `robot.yaml` versionnés, validés par schéma,
  avec génération de la pose miroir et des mappings Xacro.
- *Jalon* : `galileo_interfaces` compile ; le contrat est figé (v0).

### Phase 1 — Le robot bouge en simulation — **POC implémenté**
- `galileo_description` : URDF minimal (boîte englobante + 2 roues + frame LiDAR), raffiné ensuite.
- `galileo_simulation` : monde Gazebo = table 3×2.
- `galileo_hal_sim` : implémente `GoToPose`/`Rotate`/`Translate`, e-stop,
  frames REP-105 et watchdog en **imitant le 3 temps**. `Recalibrate` reste
  volontairement non servi jusqu'à une implémentation fidèle.
- *Jalon* : un `GoToPose` envoyé → le modèle se déplace en sim.

### Phase 2 — Navigation de base — **implémentée**
- **`Recalibrate` d'abord.** La simulation produit une odométrie qui dérive
  (ADR-019) ; le recalage mur est la seule chose qui la corrige, donc il
  conditionne toute chaîne de waypoints. Sémantique de contact figée en ADR-020,
  serveur simulation, test de contrat étendu.
- `galileo_navigation` : pose cible → ligne droite continue en un `GoToPose`,
  exécutée uniquement par les actions publiques du HAL (ADR-027) ; détour
  autour des pierres initiales quand la ligne droite les touche (ADR-041).
- `galileo_localization` : créé pour la séquence de départ (ADR-025), qui
  séquence deux recalages et arbitre leur crédibilité. Le HAL garde la pose
  (ADR-012) ; en match, décider quand recaler appartient encore à l'appelant.
- *Jalon atteint* : la routine de waypoints tourne en Gazebo headless sur les
  deux couleurs et **échoue sans recalage, réussit avec** ; l'écart est mesuré
  sur la vérité terrain et vérifié en CI.

### Phase 3 — Stratégie & match
- **Capteur LiDAR en simulation — implémenté** : `scan` aux caractéristiques
  du RPLIDAR C1 (`robot.yaml`), calculé sans rendu contre les adversaires
  simulés par défaut, ou rendu par un `gpu_lidar` Gazebo (`lidar:=rendered`),
  qui suspend la physique par moments (voir l'état).
- **`galileo_perception` — implémenté pour le scan des mâts adverses** (ADR-038) : obstacles sur la table et
  permission `perception` du HAL, retirée quand le robot roule vers un
  obstacle ; mouvement interrompu `PREEMPTED`. Filtre arène **fail-safe** :
  pose incertaine, scan ou odométrie périmés ne laissent jamais passer un
  robot aveugle. Adversaires simulés par `galileo_sim_opponents`. Reste :
  contournement autour des éléments du thème et détection des PAMI bas à définir
  séparément, selon la [référence du règlement](../reference/reglement-2027.md).
- **`galileo_match` — implémenté** (ADR-029) : tirette simulée publiée par le
  HAL, couleur, chrono en temps simulé, arrêt par la permission `match`.
- `galileo_hmi` : l'écran opérateur v1 (ADR-026) sert déjà la séquence de départ ;
  il passera sur `galileo_match` pour la couleur et l'armement, et en lecture
  seule une fois le robot armé.
- **`galileo_strategy` — implémenté** (ADR-030) : moteur BT, primitives
  agnostiques, thème `walls` (une carrière entière posée en mur par aller-retour, préhenseur à ventouses sur ascenseur, puis retour dans la salle du trône).
- **`galileo_strategy_editor` — implémenté** : éditeur graphique des thèmes
  (lieux, plan, durée estimée), qui remplace le `route_editor` de l'ancien
  dépôt.
- *Jalon* : match complet jouable en simulation, départ tirette → routine → freeze.

### Phase 4 — Bascule au réel
- `software/firmware/` : firmware G473 (PID 3 temps + EKF + steppers + encodeurs + IMU).
- **Catalogue CAN — carte moteurs complète** (ADR-048, ADR-050, ADR-053) :
  `galileo_can_catalog`, source unique du protocole, codec Python et codec C
  généré à la compilation du firmware ; recalage compris. Reste : les cartes
  actionneurs et match I/O.
- **`galileo_hal_can` — carte moteurs écrite** (ADR-049) : backend SocketCAN
  implémentant `MotionBackend` sous le même `galileo_hal_core` (ADR-034), testé
  contre une fausse carte qui parle le catalogue, recalage compris (ADR-053).
  Reste `Mechanisms` et la tirette, avec les cartes G0B1.
- **Firmware dans la simulation — fait pour la carte moteurs** (ADR-051,
  ADR-054) : `lib/core` compilé pour le PC (`motors_host`) face au HAL sur
  `vcan`, puis hébergé dans Gazebo par `galileo_sim_motors`, au pas de la
  simulation, sous `galileo_hal_can` inchangé (`hal:=firmware`). Le contrat
  partagé, la routine de waypoints, la séquence de départ et le faux contact y
  passent, comme sous le HAL simulé, qui reste le défaut. Reste, dans l'ordre :
  1. **la parité** sur toute la suite d'acceptance Gazebo (écarts relevés dans
     l'état) ;
  2. **retirer de `galileo_hal_sim`** mouvement, estimation et accostage, dont
     le firmware devient la seule implémentation ; actionneurs et tirette y
     restent tant que les cartes G0B1 n'ont pas de firmware.
  Renode reste le banc du binaire ARM et du BSP réel ; `motors_host` sur
  `vcan` n'est toujours pas dans la CI.
- *Bascule* : le bringup robot lance `galileo_hal_can` sur SocketCAN, le backend que la simulation emploie déjà face au firmware → **zéro ligne changée au-dessus**.
- Recalage mur validé sur le vrai robot ; calibration odométrie/gyro (outils dans `software/tools/`).
- Écran opérateur lancé en plein écran par le bringup robot, sur l'écran choisi.
- *Jalon* : le robot réel exécute la routine de waypoints.

### Phase 5 — Actionneurs & thème 2027
- Cartes actionneurs (G0B1) + match I/O (G0B1) ; interface actionneurs générique.
- **Carte initiale disponible** (ADR-039) : zones et pierres nominales dans
  `galileo_config`, surimpression dans les interfaces, pierres évitées par la
  navigation et posées dans Gazebo (ADR-041), table crue par le robot en match
  (ADR-042). Reste à définir la prise, la dépose et la
  libération du Graal ou des pierres. Adapter navigation et BT au terrain, au
  retour en salle du trône et, si retenue, à l'attaque entre 85 et 100 s.
  Voir les [exigences et critères de sortie](../reference/reglement-2027.md).
- *Jalon* : le robot marque des points selon le thème.

## À récupérer de l'ancien repo

- Logique du **filtre arène** (C++) pour ignorer le hors-table.
- **Déploiement systemd + AP WiFi** (démarrage au boot, services ordonnés).
- Concept de **dashboard** — mais **réécrit en souscripteur ROS propre** (pas de `ros2 topic echo`/`pub` relancé à chaque poll).
- **`route_editor`** (édition des waypoints), **symétrie couleur**, **machine à états tirette**.
- Bonnes pratiques temps-réel : **watchdog cmd_vel**, isolation cœur CPU, tuning sysctl.

## À jeter

- Config **Nav2** lourde (params morts, inflation surdimensionnée, bloc AMCL inutilisé).
- Couplage **`ros2_control` / micro-ROS-série**.
- Tous les **fichiers morts** : `scan_arena_filter.py` (doublon), `nav2_odom_only.yaml`, `cyclone_localhost.xml`, interfaces inutilisées.
- Les **dérives doc/valeur** et les manifestes `TODO`.

## Risques connus à traiter tôt (hérités de l'analyse)

- Pose de départ : **une seule source**, sémantique validée sur cible.
- Détection « bloqué » : rapide + recovery sûre (pas 30 s d'attente).
- Démarrage robuste aux cartes manquantes.
- Dérive de localisation : calibration figée + recalage mur en début de routine.
- **E-stop matériel** : à ajouter (absent de l'ancien repo).
