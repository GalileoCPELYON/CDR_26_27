# État d’implémentation

Ce fichier est l’unique page d’état changeante du dépôt. Les documents
d’architecture décrivent l’intention ; cette page décrit ce qui fonctionne.

## Disponible — fondation software-only Phases 0–1

- Contrats ROS 2 v0.1 pour les trois actions de mouvement, l’e-stop logiciel,
  les résultats communs et l’état du HAL.
- Modèle Gazebo provisoire généré depuis la configuration mécanique validée.
- HAL simulation avec logique de contrôle pure, pose REP-105, validation des
  goals, annulation, e-stop concurrent, timeouts monotoniques, odométrie fraîche
  et détection de blocage.
- **Odométrie simulée qui dérive** (erreur d'échelle + biais de gyroscope,
  déterministe) : la vérité terrain Gazebo n'est jamais republiée, si bien que
  les couches supérieures sont développées contre un robot qui se trompe sur sa
  position, comme le vrai. Voir ADR-019.
- Watchdog indépendant sous le HAL, qui force zéro dès 150 ms d'absence de
  commande privée et **maintient** ce zéro tant que le heartbeat manque.
- Ponts Gazebo séparés pour horloge, odométrie et commandes : aucun flux ne peut
  bloquer la fraîcheur d'un autre ; le rendu est désactivé en mode headless.
- Serveur Gazebo possédé directement par ROS 2 Launch : deux bringups successifs
  dans le même conteneur redémarrent sans processus ni monde orphelin.
- Point d’entrée simulation unique :
  `ros2 launch galileo_sim_bringup robot.launch.py gui:=false`.
- Sortie de n’importe quel processus critique — Gazebo, ponts, watchdog **et
  HAL** — coupe le bringup entier. Seul le test de contrat, qui tue le HAL
  volontairement pour prouver l’arrêt watchdog, passe `hal_critical:=false`.
- Suite de contrat backend-neutre et acceptation Gazebo headless, **exécutée sur
  les deux couleurs** (jaune et son miroir bleu généré) : mouvements, marche
  arrière, obstacle, concurrence, annulation, e-stop, dérive d'odométrie
  mesurée et crash réel du HAL avec arrêt watchdog mesuré.
- Dev Container Lyrical multiarchitecture et CI séparant qualité, simulation
  headless et construction de l’image `amd64`/`arm64`.

## Défini mais volontairement indisponible

| Capacité | État courant | Phase prévue |
|---|---|---|
| `Recalibrate` | Interface générée, aucun serveur | Phase 2 : c'est la seule chose qui corrige la dérive désormais simulée |
| `SetActuator` / `SetLeds` | Interfaces générées, aucun service | Phase 5 |
| HAL CAN | Non créé ; bringup robot en échec explicite | Phase 4 |
| Localisation, navigation | Paquets non créés | Phase 2 |
| Stratégie, match, perception | Paquets non créés | Phase 3 |
| Firmware et e-stop matériel | Non implémentés | Phase 4 |

Les anciens scaffolds générés et vides ont été retirés : ils ne gonflent pas
artificiellement un build vert avant de contenir une vraie implémentation. Aucun
stub ne doit annoncer une capacité absente.

## Limite externe observée

Sur ROS 2 Lyrical, un processus `ros_gz_bridge/parameter_bridge` peut
occasionnellement terminer avec `SIGSEGV` après avoir reçu le `SIGINT` de l'arrêt
global. Cela arrive après la mise à zéro et n'empêche ni l'arrêt du serveur ni le
redémarrage suivant. Les trois ponts restent isolés pour qu'une défaillance en
exécution coupe immédiatement le bringup sans contaminer les autres flux. Ce
comportement de terminaison de la dépendance doit être revalidé à chaque mise à
jour de `ros_gz` ; il n'existe pas dans l'image robot, qui n'embarquera pas
Gazebo.

## Données provisoires

Les dimensions de table et la pose de départ vivent dans `field.yaml`. La
géométrie du châssis, des roues motrices, des roues d’odométrie et des capteurs
vit dans `robot.yaml`. Elles restent provisoires jusqu’au règlement 2027 et à la
validation mécanique, mais constituent déjà l’unique entrée runtime des launches
et des modèles générés.
