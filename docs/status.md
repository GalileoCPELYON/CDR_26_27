# État d’implémentation

Ce fichier est l’unique page d’état changeante du dépôt. Les documents
d’architecture décrivent l’intention ; cette page décrit ce qui fonctionne.

## Disponible — fondation software-only Phases 0–2

- Contrats ROS 2 v0.1 pour les quatre actions de mouvement, la navigation,
  l’e-stop logiciel, les résultats communs et l’état du HAL.
- Modèle Gazebo provisoire généré depuis la configuration mécanique validée.
- HAL simulation avec logique de contrôle pure, pose REP-105, validation des
  goals, annulation, e-stop concurrent, timeouts monotoniques, odométrie fraîche
  et détection de blocage.
- **Odométrie simulée qui dérive** (erreur d'échelle + biais de gyroscope,
  déterministe) : la vérité terrain Gazebo n'est jamais republiée, si bien que
  les couches supérieures sont développées contre un robot qui se trompe sur sa
  position, comme le vrai. Voir ADR-019.
- **Recalage par contact mur servi** : le HAL oriente le robot face au bord
  visé, accoste jusqu'à la perte de progression, puis écrit toute la correction
  dans `map → odom`. Un contact fixe la coordonnée normale au mur et le cap, et
  rien d'autre ; un accostage qui ne touche rien renvoie `NO_CONTACT` sans
  corriger la pose, un mur hors du budget d'accostage fait rejeter le goal, et
  le succès n'est rendu qu'après publication effective de la correction. Voir
  ADR-020.
- **Navigation** : `NavigateTo` transforme une pose cible en waypoints en ligne
  droite, bornés en longueur, exécutés uniquement par `GoToPose`. Le résultat du
  HAL est propagé sans traduction. Un timeout ou une annulation ne libère la
  route qu'après l'arrêt terminal du goal HAL délégué. Voir ADR-021.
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
  mesurée, **erreur de pose mesurée avant et après un contact mur**, et crash
  réel du HAL avec arrêt watchdog mesuré.
- **Routine de waypoints de bout en bout**, en Gazebo headless et sur les deux
  couleurs : les **mêmes** waypoints sont parcourus avec puis sans recalage, et
  l'erreur est mesurée sur la vérité terrain du simulateur à l'arrivée. Sans
  contact mur, la routine **manque** sa tolérance de mission ; avec deux
  contacts perpendiculaires, elle la tient avec une marge d'un facteur cinq à
  dix. C'est la vérification qui rend la dérive ADR-019 et sa correction
  observables ensemble plutôt que séparément.
- Dev Container Lyrical multiarchitecture et CI séparant qualité, simulation
  headless et construction de l’image `amd64`/`arm64`.

## Défini mais volontairement indisponible

| Capacité | État courant | Phase prévue |
|---|---|---|
| `SetActuator` / `SetLeds` | Interfaces générées, aucun service | Phase 5 |
| HAL CAN | Non créé ; bringup robot en échec explicite | Phase 4 |
| Localisation | **Paquet volontairement non créé** : le HAL possède la pose (ADR-012) et rien n'orchestre encore les recalages ; qui recale et quand appartient aujourd'hui à l'appelant | Le jour où il arbitre vraiment |
| Évitement d'obstacle dans la navigation | La route est une ligne droite segmentée ; aucun contournement | Phase 3, avec `galileo_perception` |
| Capteur LiDAR simulé | Le lien `laser` existe, mais aucun `<sensor>` ni `/scan` | Phase 3 |
| Stratégie, match, perception | Paquets non créés | Phase 3 |
| Firmware et e-stop matériel | Non implémentés | Phase 4 |

Les anciens scaffolds générés et vides ont été retirés : ils ne gonflent pas
artificiellement un build vert avant de contenir une vraie implémentation. Aucun
stub ne doit annoncer une capacité absente.

## Mesuré en simulation

Ces chiffres viennent de l'acceptation headless et se recalculeront le jour où
les valeurs provisoires de `hal_sim.yaml` seront remplacées par des mesures du
robot réel. Ils ne sont pas une spécification.

| Grandeur | Valeur observée |
|---|---|
| Écart de cap réel après contact mur | ≈ 0,002 rad |
| Erreur de cap accumulée avant l'accostage, corrigée par le contact | ≈ 0,05 rad |
| Erreur de position à l'arrivée, routine **sans** recalage | 0,09 – 0,13 m |
| Erreur de position à l'arrivée, routine **avec** recalage | 0,009 – 0,019 m |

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
vit dans `robot.yaml` ; la distance de contact du recalage en est déduite
(`footprint.length_x / 2`) et n’est répétée nulle part. Elles restent provisoires jusqu’au règlement 2027 et à la
validation mécanique, mais constituent déjà l’unique entrée runtime des launches
et des modèles générés.
