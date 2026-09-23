# État d’implémentation

Ce fichier est l’unique page d’état changeante du dépôt. Les documents
d’architecture décrivent l’intention ; cette page décrit ce qui fonctionne.

## Disponible — fondation software-only Phases 0–2

- Contrats ROS 2 v0.2 pour les quatre actions de mouvement, la navigation,
  l’e-stop logiciel, les résultats communs et l’état du HAL.
- Modèle Gazebo provisoire généré depuis la configuration mécanique validée.
- HAL simulation avec logique de contrôle pure, pose REP-105, validation des
  goals, annulation, e-stop concurrent, timeouts monotoniques, odométrie fraîche
  et détection de blocage.
- **Odométrie simulée qui dérive** (erreur d'échelle + biais de gyroscope,
  déterministe) : la vérité terrain Gazebo n'est jamais republiée, si bien que
  les couches supérieures sont développées contre un robot qui se trompe sur sa
  position, comme le vrai. Voir ADR-019.
- **Accostage sensorless borné** : approche lente avec surcourse dans les zones
  configurées, rejet des blocages précoces ou de travers, correction nominale
  `CONTACT_INFERRED`. Un mur n'est pas identifié par le blocage seul ; aucune
  réduction d'incertitude n'est revendiquée. Voir ADR-022.
- **Localisation cohérente** : pose table, correction, session, révision, date
  source et enveloppes d'erreur dans `localization/state`. Les doublons ne
  rafraîchissent pas l'odométrie ; un reset source verrouille le backend.
- **Navigation** : ligne droite exécutée en un seul `GoToPose` sous une lease,
  sans arrêt artificiel entre segments. Le HAL simulation borne les variations
  de vitesse et corrige le cap pendant la translation. Le HAL CAN devra reprendre
  cette sémantique avec des limites calibrées sur la mécanique. La lease couvre
  toute la route. Après contact contre un mur, recul droit calculé et borné
  sous cette même lease si la pose courante manque de dégagement pour tourner ;
  nouvelle pose observée avant les waypoints. Attentes bornées, nettoyage sur
  exception et annulation, expiration indépendante puis récupération explicite
  si le transport est perdu. Aucun évitement d'obstacle n'est revendiqué.
- **Permissions indépendantes** : les sources configurées doivent toutes fournir
  un accord frais. Aucun composant match/perception n'est simulé par un stub ;
  la liste de sources est vide dans le POC actuel.
- Watchdog indépendant sous le HAL, qui force zéro dès 150 ms d'absence de
  commande privée et **maintient** ce zéro tant que le heartbeat manque.
  Les commandes portent session, séquence et expiration ; un paquet retardé
  ne peut pas renouveler un mouvement expiré.
- Ponts Gazebo séparés pour horloge, odométrie et commandes : aucun flux ne peut
  bloquer la fraîcheur d'un autre ; le rendu est désactivé en mode headless.
- Serveur Gazebo possédé directement par ROS 2 Launch : deux bringups successifs
  dans le même conteneur redémarrent sans processus ni monde orphelin.
- Point d’entrée simulation unique :
  `ros2 launch galileo_sim_bringup robot.launch.py gui:=false`.
- Sortie de n’importe quel processus critique — Gazebo, state publisher, ponts,
  watchdog **et HAL** — coupe le bringup entier. Le spawner est vérifié sur son
  code de sortie et une sonde one-shot borne à 10 s l'atteinte de `HAL READY`.
  Seul le test de contrat, qui tue le HAL
  volontairement pour prouver l’arrêt watchdog, passe `hal_critical:=false`.
- Suite de contrat backend-neutre et acceptation Gazebo headless, **exécutée sur
  les deux couleurs** (jaune et son miroir bleu généré) : mouvements, marche
  arrière, obstacle, concurrence, annulation, e-stop, dérive d'odométrie
  mesurée, pose absolue de spawn contrôlée directement dans Gazebo, **erreur de
  pose mesurée avant et après un contact mur**, et crash réel du HAL avec arrêt
  physique mesuré après stabilisation du robot.
- **Routine de waypoints de bout en bout**, en Gazebo headless et sur les deux
  couleurs : chaque variante part d'un simulateur neuf, les **mêmes** waypoints
  sont parcourus avec ou sans recalage, sans recul manuel entre recalage et
  navigation, et
  l'erreur est mesurée sur la vérité terrain du simulateur à l'arrivée. Sans
  contact mur, la routine **manque** sa tolérance de mission ; avec deux
  contacts perpendiculaires, elle la tient avec une amélioration minimale exigée d’un facteur deux. C'est la vérification qui rend la dérive ADR-019 et sa correction
  observables ensemble plutôt que séparément.
- **Séquence de départ annexe** (`/localization/calibrate_start`, ADR-025) :
  le robot posé à l'œil près du coin de table déclare cette pose au HAL
  (`localization/initialize`), accoste le bord sud puis le bord de sa couleur,
  rejette un contact que l'enveloppe déclarée ne peut pas expliquer
  (`CALIBRATION_INCONSISTENT`), puis se gare à la pose de départ. Relançable
  depuis l'estimation courante (`KEEP_ESTIMATE`) ou après avoir reposé le robot.
  Acceptation Gazebo sur les deux couleurs, depuis une pose d'apparition tirée
  au hasard dans l'enveloppe déclarée, puis relance : jugée sur la vérité
  terrain, pose atteinte et empreinte entière dans la zone à chaque fois.
- **Écran opérateur** `galileo_hmi` (ADR-026), dans une fenêtre en simulation
  (`hmi:=true`) : état du HAL et pose, choix de la couleur, séquence de départ
  depuis le coin ou relance, étape en cours, échec traduit en consigne, arrêt
  logiciel et réarmement, réinitialisation. En simulation, changer d'équipe ou
  réinitialiser repose le robot près du bon coin (`sim/place_robot`). Logique
  d'affichage testée sans Qt ; boutons testés hors écran. Pas encore de cycle de match ni de lancement sur le robot réel.
- Dev Container Lyrical multiarchitecture et CI séparant qualité, simulation
  headless sur runners natifs `amd64`/`arm64` et construction de l’image
  multiarchitecture. La CI archive l’ID de l’image et son inventaire de paquets.
- Bringup paramétrable par namespace, frames préfixées et partition Gazebo
  isolée ; test live d’expiration de propriété dans un namespace imbriqué.

## Défini mais volontairement indisponible

| Capacité | État courant | Phase prévue |
|---|---|---|
| `SetActuator` / `SetLeds` | Interfaces générées, aucun service | Phase 5 |
| HAL CAN | Non créé ; bringup robot en échec explicite | Phase 4 |
| Localisation au-delà du départ | `galileo_localization` ne sert que la séquence de départ ; en match, qui recale et quand appartient encore à l'appelant | Phase 3, avec la stratégie |
| Évitement d'obstacle dans la navigation | La route est une ligne droite ; aucun contournement ni trajectoire continue multi-points | Phase 3, avec `galileo_perception` |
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
| Erreur de position à l'arrivée, routine **sans** recalage | 0,0741 – 0,0743 m |
| Erreur de position à l'arrivée, routine **avec** recalage et recul automatique | 0,0125 – 0,0169 m |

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

Les dimensions de table, la pose de départ, la salle du trône et les
accostages de la séquence de départ vivent dans `field.yaml`, relevés sur le plan
du règlement bêta 0.4. La
géométrie du châssis, des roues motrices, des roues d’odométrie et des capteurs
vit dans `robot.yaml` ; la distance de contact du recalage y est explicite
(`footprint.front_contact_offset`) et n’est répétée nulle part. Elles restent provisoires jusqu’au règlement 2027 et à la
validation mécanique, mais constituent déjà l’unique entrée runtime des launches
et des modèles générés.


## Passage v0.1 → v0.2

Reconstruire tous les packages et redémarrer les participants ROS. Les schémas
`field.yaml` et `robot.yaml` passent à la version 2 : zones d'accostage, garde au
sol et face de contact deviennent explicites. Les nouveaux champs d'action et
services sont détaillés dans le [contrat HAL](../reference/hal-contract.md).
Les garanties validées et les limites actives restent consignées ici ; les
rapports ponctuels appartiennent à l’historique Git.
