# État d’implémentation

Ce fichier est l’unique page d’état changeante du dépôt. Les documents
d’architecture décrivent l’intention ; cette page décrit ce qui fonctionne.

## Disponible — fondation software-only Phases 0–2

- Contrats ROS 2 v0.2 pour les quatre actions de mouvement, la navigation,
  l’e-stop logiciel, les résultats communs et l’état du HAL.
- **Carte initiale du jeu** (ADR-039) : zones nommées et 30 pierres nominales
  dans `field.yaml` v3, provenance explicite, validation géométrique et symétrie.
  Surimpression commune dans l'éditeur et dans Outils → Carte de l'écran,
  activable indépendamment des trajets. Aucun état observé ni collision n'en
  découle encore ; détails dans la [référence de carte](../reference/field-map.md).
  Les lieux des thèmes qui servent un élément en portent le nom, vérifié au
  chargement (`at:`, ADR-040).
- **Table crue** (ADR-042) : `galileo_game` publie `game/state` (pierres par
  carrière, tour et mur, et en main) et sert `game/move_stones` ; feuilles
  `TakeStones`/`PutStones` dans les séquences, vérifiées au chargement ; remise
  à zéro à l'armement ; la navigation contourne les carrières non vides et les
  constructions crues. Acceptation Gazebo : après un match `walls`, chaque
  pierre prise est crue sur un mur jaune ou en main, et Gazebo la trouve
  réellement dans une zone de mur jaune.
- **Pierres initiales** (ADR-041) : obstacles de la navigation (rayon de
  pivotement gardé, détour par graphe de visibilité, deux coins de suite fusionnés quand c'est dégagé), lieux trop proches ou
  accostages à travers des pierres refusés au chargement et dans l'éditeur,
  qui dessine et chronomètre les mêmes détours que la navigation ; 30 pierres dynamiques dans Gazebo, masse et
  frottement supposés. Acceptation Gazebo : la routine de waypoints contourne la
  carrière centrale nord, le thème `walls` joue son match parmi les pierres.
- Modèle Gazebo provisoire généré depuis la configuration mécanique validée.
- **HAL en deux couches** (ADR-034) : `galileo_hal_core` sert le contrat une
  seule fois (lease, permissions, admission, e-stop, supervision, pose REP-105,
  statut, actionneurs) ; en dessous, la carte moteurs est son firmware, sous
  `galileo_hal_can`, et `galileo_hal_sim` n'émule que les cartes sans
  firmware : mécanismes et tirette (ADR-054, ADR-057). Périodes et délais du
  contrat dans `galileo_hal_core/config/hal_contract.yaml`. Le cœur est
  testé en processus sur une fausse carte moteurs, sans simulateur.
- **Catalogue CAN v0** (ADR-048) : `galileo_can_catalog/config/catalog.yaml`
  décrit les 23 trames de la carte moteurs (lien et empreinte, droit de rouler,
  mouvements, recalage, déclaration de pose, estimation cohérente, vie, profils,
  santé), 7,3 % du bus. Le paquet le vérifie au chargement, l'encode et le décode en
  Python, et génère le codec C des firmwares ; un test compile ce C sous les
  options du firmware et le compare octet par octet au Python dans la CI, et
  il compile sans avertissement pour le STM32. `can_catalog decode` lit une
  capture `candump`.
- **Firmware de la carte moteurs sur le catalogue** (ADR-050) : codec généré à
  la compilation ; lien et empreinte, mouvements suivis par `txn` et démarrés
  au premier droit de rouler, déclarations par `req`, estimation en quatre
  trames et correction, heartbeat, identité (`boot_id` tiré par le RNG),
  profil et santé. Enveloppe d'erreur en repère table calculée sur la carte.
  Lien ouvert, la console ne pilote plus. Les trames `0x7F0`/`0x7F1` ont
  disparu. Testé sur PC face à un faux Pi, sous ASan/UBSan, et sous Renode
  sur le binaire ARM (lien, déclaration, mouvement sous droit de rouler, arrêt
  à son expiration) ; tout cela en CI, compilation croisée comprise.
- **Recalage sur le catalogue** (ADR-053, ADR-065) : `motion_dock` envoie la
  géométrie du contact ; la carte tourne le dos au bord et recule avec son
  propre profil d'accostage (`robot.docking` de `robot.yaml`). Ses deux fins de
  course arrière l'arrêtent dès qu'ils sont appuyés (pivot sur un seul jusqu'à
  l'autre) ; elle juge le contact (`dock.c`) et, s'il est plausible, corrige
  elle-même coordonnée normale et cap et incrémente la révision : contact
  **confirmé**, enveloppe resserrée à ce que mesurent les leviers ; leviers muets
  à un blocage, repli sans capteur, enveloppe élargie et défaut
  `DOCK_SWITCHES` signalé. `dock_result` porte le verdict, le heartbeat l'état
  des leviers.
- **Approche des piles sur les ToF** (ADR-066) : trois VL53L4CD lus par la
  carte (ULD de ST portée, testée contre un modèle de registres) ; la prise
  d'une pile s'arrête à 4 mm de sa face sans la pousser, et recale l'axe qui
  la traverse quand les trois rangées concordent. Testé sur PC (arrêt,
  repère, pile déplacée rejetée, capteurs absents, bordure vue par la seule
  rangée basse) et dans Gazebo (rayons contre les pierres et les bordures).
  BSP de l'I2C4 non compilé pour l'ARM ici. Le HAL refuse un
  accostage hors du budget annoncé par la carte (`motors_docking`) et publie le
  dernier contact avec la révision qui le porte.
- **Loi de mouvement** (ADR-052) : chaque phase vise sa cible, la tolérance ne
  juge que l'arrivée, dans le firmware seul ; profil dans `robot.yaml`
  (`robot.motion`), compilé dans `robot_params.h` et lu par l'éditeur
  (ADR-057). Un `GoToPose` finit à 1 mm de sa cible au lieu de 15 mm.
- **Allures nommées** (ADR-062) : `robot.paces` dans `robot.yaml`, port
  `pace` des feuilles `NavigateTo`, `Translate` et `Rotate`, relayé par la
  navigation, appliqué par le HAL avec les plafonds de la charge ; sans
  allure, le profil entier. Les approches au contact d'une pile et du Graal
  roulent en `approach` (0,15 m/s, `HYPOTHESIS`). L'éditeur la choisit, la
  vérifie et la chronomètre.
- **Garde au sol de la plaque et armement** (ADR-063) : la plaque ne
  descend jamais à moins de 3 mm du sol (`gripper.floor_clearance`, butée
  de `lift_joint` dans Gazebo), sa position basse à 13 mm ; le match
  n'arme pas tant qu'un actionneur n'est pas à sa consigne
  (`ActuatorState.in_place`).
- **Backend CAN** `galileo_hal_can` (ADR-049) : la carte moteurs sous
  `galileo_hal_core`, sur SocketCAN par la bibliothèque standard. Lien ouvert
  au démarrage (sinon le HAL refuse de démarrer), pose de départ déclarée à la
  carte, profil et tolérances lus sur elle, estimation assemblée de cinq trames
  cohérentes, mouvements suivis par transaction et renvoyés sans double
  exécution, droit de rouler en durée, redémarrage de la carte et silence
  latchés en défauts, recalage jugé par la carte (ADR-053). Testé : `HalNode`
  complet face à une fausse carte qui parle le catalogue (translation,
  `GoToPose` en trois phases, déclaration, recalage et ses trois verdicts,
  arrêt d'urgence, redémarrage de la carte, carte absente), et sur une
  interface `vcan` du noyau.
- **Firmware dans la simulation** (ADR-051) : `lib/core` de la carte moteurs
  compilé pour le PC (`motors_host`, Linux), sur le robot cinématique de ses
  tests de scénario, bus robot sur `vcan` et console sur stdin/stdout.
  `HalNode` avec `galileo_hal_can` le pilote comme la vraie carte : lien et
  pose de départ, `GoToPose` en trois phases jusqu'à la cible, droit de rouler
  expiré quand le HAL se tait, arrêt d'urgence, redémarrage reconnu au
  `boot_id`. Le contrat partagé passe en entier, recalage compris, sur une
  table dont les bords arrêtent le robot et des roues folles 2 % trop grandes.
  Test sauté sans `vcan` ou sans l'exécutable ; pas encore dans la CI.
- **Firmware de la carte moteurs dans Gazebo** (ADR-054, ADR-057) : seule
  carte moteurs de la simulation, `galileo_hal_can` inchangé face à
  `lib/core` hébergé par le système gz
  `galileo_sim_motors::MotorBoard`. Un `app_tick` par milliseconde simulée,
  rattrapé après chaque pas de 20 ms ; vitesses des MKS sur les joints des
  roues, roues folles et gyro lus sur le châssis, erreurs des capteurs dans
  `galileo_sim_motors/config/sensors.yaml` (profils `calibrated` et `stress`) ;
  bus robot de datagrammes Unix (`can.channel: sim:<bus>`). Actionneurs et
  tirette restent ceux de `galileo_hal_sim`. En CI, toute la suite
  d'acceptance en un job, et `test_firmware_slow` à la moitié du temps réel (mouvements réussis, aucun défaut, arrêt seul de la
  carte quand le HAL meurt). La carte annonce sa fenêtre de blocage
  (`motors_stall`), que `galileo_hal_can` expose en lecture seule
  (`board.stall_window`).
- **Odométrie simulée qui dérive** (déterministe) : la vérité terrain Gazebo
  n'est jamais republiée, si bien que les couches supérieures sont développées
  contre un robot qui se trompe sur sa position, comme le vrai. Voir ADR-019.
  La carte mesure un robot dont roues folles, entraxe et gyro diffèrent de ce
  qu'elle croit (`sensors.yaml`), et son EKF en apprend ce qu'il peut : profil
  par défaut d'un robot étalonné (0,5 %) ; le profil pessimiste (`stress`, 2 %
  sur les distances, 1,5 % sur les rotations) sert aux acceptances de dérive
  via `odometry_stress:=true` (ADR-028, ADR-054).
- **Enveloppe d'erreur fondée sur des erreurs systématiques**, calculée sur la
  carte (`envelope.c`) : un aller-retour se compense au lieu de s'additionner.
  Un test du firmware vérifie à chaque pas que l'erreur réelle du modèle reste
  dedans (ADR-028).
- **Accostage par la face arrière** (ADR-065) : approche lente en reculant
  avec surcourse dans les zones configurées. Deux leviers appuyés là où le bord
  doit être : `CONTACT_CONFIRMED`, normale et cap mesurés, enveloppe resserrée,
  en match aussi. Leviers muets : repli sensorless, rejet des blocages précoces
  ou de travers, correction nominale `CONTACT_INFERRED` sans réduction
  d'incertitude. Un appui hors de la fenêtre, ou un seul levier, ne corrige
  rien. Voir ADR-022, ADR-028 et ADR-065.
- **Localisation cohérente** : pose table, correction, session, révision, date
  source et enveloppes d'erreur dans `localization/state`, publiée avec `odom`
  et la TF à 25 Hz (`publication.period`, ADR-058). Les doublons ne
  rafraîchissent pas l'odométrie ; un reset source verrouille le backend.
- **Navigation** : ligne droite exécutée en un seul `GoToPose` sous une lease,
  sans arrêt artificiel entre segments, tant qu'elle reste à l'écart des
  pierres initiales ; sinon détour autour des carrières, ou `NO_ROUTE` sans
  bouger (ADR-041). La carte moteurs borne les variations de vitesse et
  corrige le cap pendant la translation, avec des limites provisoires à
  calibrer sur la mécanique (`robot.motion`). La lease couvre
  toute la route. Après contact contre un mur, dégagement droit calculé et borné
  (en avant après un accostage arrière)
  sous cette même lease si la pose courante manque de dégagement pour tourner ;
  nouvelle pose observée avant les waypoints. Attentes bornées, nettoyage sur
  exception et annulation, expiration indépendante puis récupération explicite
  si le transport est perdu. Aucun contournement : devant un adversaire, la
  perception arrête le robot (ADR-038). Une autorité refusée est attendue au
  plus 1 s avant de répondre `HAL_REJECTED`.
- **Permissions indépendantes** : les sources configurées doivent toutes fournir
  un accord frais ; le bringup simulation requiert `match` et `perception`.
- **Cycle de match** `galileo_match` (ADR-029) : préparation, armé, match,
  fin. Seule autorité de la couleur ; source de permission `match` du HAL, qui
  refuse le mouvement une fois armé et après la fin, et laisse le robot
  s'arrêter en moins d'une demi-seconde si le match se tait. Armer exige HAL
  prêt, pas d'arrêt d'urgence, tirette insérée et fraîche, pose valide et
  enveloppe de position de 3 cm au plus, que seule une séquence de départ
  réussie atteint. Départ sur la tirette tirée, fin après les 100 s de
  `field.yaml` en temps simulé, ou sur arrêt d'urgence pendant le match.
  Tirette publiée par le HAL (`match_io/start_cord`), tenue en simulation par
  `sim/start_cord`. L'écran opérateur arme, affiche le temps restant, se fige
  une fois armé et, en simulation seulement, tire la tirette. Acceptation
  Gazebo : mouvement refusé armé, désarmement, départ, fin au bout de la
  durée réglementaire en temps simulé, mouvement refusé après, nouveau match ;
  et, dans l'acceptation de la séquence de départ, robot posé au coin refusé
  puis accepté une fois recalé. Aucune stratégie ne joue encore pendant le
  match.
- **Perception** `galileo_perception` (ADR-038) : retours du LiDAR sur la
  table groupés en obstacles (`perception/obstacles`), et source de
  permission `perception` retirée quand le robot roule ou tourne vers un
  retour plus proche que sa distance d'arrêt, jamais à l'arrêt. Un mouvement
  ainsi interrompu finit `PREEMPTED`, lu `blocked` par l'arbre. Scan ou
  odométrie périmés : plus rien ne roule. Les actionneurs ne sont pas retenus
  par la perception seule. Acceptation Gazebo : un adversaire sur la route
  est vu à sa place, le robot lancé à 0,4 m/s s'arrête avant lui avec
  `PREEMPTED`, relancé aussitôt s'arrête de nouveau sans le toucher, puis
  passe une fois l'adversaire écarté.
- **Actionneurs** (ADR-033) : déclarés et nommés dans `robot.yaml` avec
  leurs positions, en boucle fermée (`feedback: true`, mesure dans une
  tolérance) ou ouverte ; action HAL `actuators/move` servie en simulation
  par `can_actuators` sur le firmware de la carte (ADR-070), sur la
  permission de mouvement du HAL ; feuille
  `MoveActuator` vérifiée au démarrage.
- **Préhenseur** (ADR-044, ADR-060, ADR-068, ADR-075) : la pince à tiroir de la CAO, en
  simulation seulement. Ascenseur `lift` (0–104 mm, mesuré ; `down`, `carry`,
  `stand`, `rotate`, `lintel`, `up`, `turn_pair`, `pillars`), plaque basse `plate` tournée
  par l'AX-12 (0–90°, mesurée ; `horizontal`, `vertical`), tiroir `drawer` mené par le
  2ᵉ AX-12 (0–140 mm, mesuré ; `in`, `out`) et six circuits de ventouse
  `vacuum_{low,middle,high}_{left,right}` (`release`, `hold`, `suction`,
  boucle ouverte), commandés un par un ou par rangée (groupes `vacuum_low`,
  `vacuum_middle`, `vacuum_high`, `gripper.rows`). Verrous dans
  `galileo_hal_core` (`gripper_guard.py`, ADR-075) : la plaque ne tourne qu'avec
  le tiroir en fin de course et l'ascenseur entre 38 et 93 mm (82 à 93 mm quand une
  rangée de la plaque tient), le tiroir ne rentre que plaque à 0, l'ascenseur attend
  une plaque qui tourne, et ni
  ascenseur au-dessus de 18 mm ni aspiration là-haut tant qu'un circuit
  aspire ou maintient (pile sous 350 mm), sauf vers une position de
  construction nommée (`gripper.construction_lift`, ADR-072). Le tiroir ne bouge qu'à
  l'arrêt, et le HAL refuse tout mouvement tant qu'il n'est pas rentré. Modèle et visuels
  exportés de la CAO (`software/description/export_ros.py`, ADR-074 : tête du linteau
  fixe, plaque basse sur le tiroir ; porte en un voyage, ADR-076). Dans
  Gazebo, par défaut (`firmware:=false`, ADR-075), la carte émulée de `galileo_hal_sim`
  mène ascenseur, plaque et tiroir, qu'elle mesure sur les liaisons de Gazebo ;
  `firmware:=true` (le firmware de la carte, ADR-070) est refusé tant qu'il ne porte pas
  le tiroir. Mesures publiées sur `joint_states` pour le TF ;
  `galileo_simulation::Suction`
  prend une pierre par circuit qui aspire, la garde en maintien, la lâche à
  la mise à l'air. Acceptation Gazebo `test_actuators` passée sur la VM
  (Lyrical, carte émulée, ADR-075) : tiroir, plaque, groupes, circuit par circuit, refus des verrous,
  pile de carrière prise (`TakeStack`) puis posée sur le mur avant
  (`BuildWall`) sous les plafonds en charge. Elle prouve l'enchaînement et la
  prise simulée, pas la tenue sur le carton.
- **Carte actionneurs** (ADR-069) : catalogue CAN (nœud `actuators`),
  firmware G0B1 (`software/firmware/actuators_g0b1` : ascenseur référencé
  sur son fin de course, plaque AX-12, six circuits aux pompes échelonnées,
  vie du Pi par `vacuum_set`) et nœud `can_actuators` de `galileo_hal_can`
  (`CanMechanisms` sous `MoveActuator`). Testés sur PC : 37 tests du
  firmware, 12 du Pi contre une fausse carte, et `lib/core` du firmware face
  au Pi de bout en bout (`test_actuators_vcan.py` sur `vcan`, hors CI) ;
  jamais sur la carte ni sur un vrai bus.
- **Carte actionneurs dans Gazebo** (ADR-070) : `galileo_sim_actuators`
  héberge `lib/core` du G0B1 au pas de la simulation, sous `can_actuators`
  (`galileo_hal_can`), sur son propre bus simulé ; `sim_actuators` est
  retiré. Ascenseur référencé au premier goal (l'écran, l'éditeur et les
  acceptations remettent la pince au départ avant d'armer), pompes
  échelonnées, mise à l'air de 500 ms, vie du Pi. Le 11 novembre 2026,
  `test_actuators`, `test_strategy`, `test_wall_south`, `test_sim_contract`
  et les autres passent sur le firmware ; `test_lidar`,
  `test_start_calibration` et `test_match` (contact nord non confirmé après le
  match) échouent comme sur le commit d'avant.
- **Réarmer l'ascenseur** (ADR-071) : bouton de la page Recalage de l'écran,
  goal `MoveActuator` avec `home` ; compteur `home` de `lift_target`, écho
  dans `lift_state`. Firmware (39 tests), Pi et écran testés ; acceptation
  `test_actuators` dans Gazebo : refusé plaque tournée, référencé depuis le
  bas puis `REACHED`, refusé pour la plaque et les circuits.
- **Châssis pour l'ascenseur du Graal** (ADR-060) : `robot.yaml` v4 avance le
  mât et le LiDAR à x = +0,06 m, pose le bouton d'arrêt à côté du mât et
  remplace la roulette arrière par une paire de part et d'autre de la baie ;
  `robot.grail_lift` décrit la baie, les cliquets, la palette, les dents et le
  chariot. Refusé au chargement : des cliquets à 300 mm ou moins, des dents
  trop épaisses pour la palette ou qui entrent dans la table, un chariot au-
  dessus de 350 mm, une baie qui atteint la plaque ou les flancs, une
  roulette, une roue, le mât ou le bouton dans la baie ; un bouton sur le mât ;
  une roulette hors de l'empreinte ou sur une roue motrice. L'URDF porte les
  trois roulettes.
- **Graal sur le toit** (ADR-060, C5) : `robot.grail` décrit le Graal sur sa
  palette, contrôlé contre la règle PAMI F.7 ; `grail_pose` (`field.yaml`) le
  pose dans la salle du trône, la pose de départ jaune passant à
  (0,25 ; 1,085) pour que le robot y pivote et revienne l'enfourcher ;
  l'actionneur `grail_lift` (`down`, `up`, mesuré) monte les dents. Refusé au
  chargement : des cliquets trop courts pour passer sous les pieds au pire
  jeu, ou que la palette ne dépasse pas assez pour qu'ils retombent ; un Graal
  hors de la salle, dans le cercle de pivotement du départ, ou que le robot ne
  peut pas enfourcher en restant dans la salle à la tolérance d'arrivée près.
  Dans Gazebo (`grail:=true`) : la baie découpée dans le châssis, les dents et
  le chariot butée, le Graal porté par contact, et les cliquets par le système
  `galileo_simulation::Pawls`, une approximation (ils ne sont qu'une image ; la
  palette qui les a dépassés est jointe au châssis à leur hauteur). Séquence
  `GrailToRoof` du thème `walls` ; acceptation `test_grail`, jugée sur Gazebo :
  le Graal sur les cliquets à 5 mm près, dans la baie, l'ascenseur redescendu,
  le robot entier dans la salle du trône (5 passages sur 5). Les cliquets
  attendent la FAQ et un essai sur maquette.
  **Choisir une couleur à l'écran remet la table à zéro** : nouveau match si
  le précédent est fini (désarmé s'il était armé), couleur, chaque actionneur
  à sa position initiale (pompes d'abord), puis, dans Gazebo, les mains
  simulées reposent le robot au coin de cette couleur, les pierres et le
  Graal, décroché des cliquets (service `/model/<robot>/pawls/release` du
  système `Pawls`), dans la salle du trône de la couleur. Essayé : `castle`
  en jaune, Graal sur les cliquets, puis bleu, puis jaune.
- **Temps des déplacements** (ADR-061) : sur un banc de six trajets dans
  Gazebo, 52 % du temps part en rotations sur place et 0,9 s seulement en
  arrêts entre commandes. `k_lin` passe de 1,5 à 3 : 47,7 → 42,2 s, erreurs
  d'arrivée inchangées, à confirmer sur la mécanique. Les actionneurs
  simulés mesurés jugent leur arrivée sur la liaison Gazebo
  (`sim/joint_states`), plus sur la rampe de la carte simulée. Le 25
  octobre 2026, la suite unitaire passe (913 tests) et toutes les
  acceptations aussi, sauf `test_lidar` ; `test_walls_grail` a échoué une
  fois sur trois (dents bloquées à 40 mm, palette de travers dans la baie).
- **Le Graal dans le match** (ADR-060, C6) : le Graal de la couleur jouée est
  un élément de la table crue (`GameElement.GRAIL`) une fois posé par
  l'opérateur (`grail_placed`, l'argument `grail` dans Gazebo), que la navigation évite
  comme une carrière pleine ; sans cela l'arbre `walls` le poussait de 171 mm
  dès son premier trajet. `GrailToRoof` recule dessus au contact
  (`NavigateTranslate.contact` en arrière, borné par `route.back_contact_reach`
  calculé depuis `robot.yaml`) et le déclare pris (`TakeStones place="grail"`).
  L'arbre `walls` rentre par le Graal les mains vides, sinon à `start`, et
  chargé à `home_loaded`, en partie dans la salle. Chaque étape du tour ne
  commence que si sa durée mesurée dans Gazebo laisse le retour par le
  Graal (gardes de 46 à 61 s) ; une étape qui déborde est coupée à 17 s.
  Le tour enchaîne le mur nord, le mur diagonal sud et le mur avant, posé
  de l'intérieur de la cour avec la pile de la carrière centrale nord ; le
  mur diagonal nord reste libre et le château ouvert. Un seul recalage, sur
  le bord ouest à y = 1,25, précède le Graal s'il reste 28 s. Dans Gazebo
  (profil `HYPOTHESIS` 1 m/s, 3 rad/s), deux matchs : trois murs à 54 s,
  le recalage à 64 s, le Graal monté à 72 s. La séquence de départ part du
  coin nord : le Graal peut rester sur la table, elle n'y passe jamais.
  **Point ouvert** : l'ascenseur
  avant reste parfois collé en bas après une prise (environ un match sur
  trois) ; le robot garde alors sa pile et perd le Graal. La stratégie
  journalise le détail de chaque échec. L'éditeur relit et réécrit ce
  retour sans le modifier à l'écran. Acceptation `test_walls_grail` : un
  match entier avec le Graal, au moins un mur, le Graal déclaré pris et sur
  les cliquets, le robot entier dans la salle. La séquence de départ part du coin nord : le Graal peut
  rester sur la table, elle n'y passe jamais (acceptation avec
  `grail:=true`). Le 25 octobre 2026, la suite unitaire
  passe (912 tests) et toutes les acceptations aussi, sauf `test_lidar`.
  **`test_lidar` échoue** : dès que le LiDAR quitte x = 0 (même à 0,02 m), le
  `gpu_lidar` rendu de Gazebo renvoie la portée minimale sur tous les rayons,
  mât, flèche, visuel du capteur et bouton retirés compris. Cause inconnue, à
  rejouer dans le conteneur ou la CI ; le scan calculé de la perception n'est
  pas concerné.
- **Charge portée** (ADR-047) : dès qu'une pompe aspire, ou relâche encore,
  le HAL publie sur `robot/load` une empreinte élargie à la pile (avant à
  0,245 m, demi-largeur 0,16 m, rayon de pivotement 0,293 m au lieu de
  0,195 m) et des plafonds d'allure (`gripper.carrying` : 0,4 m/s, 1 rad/s,
  0,4 m/s², 2 rad/s², hypothèses), appliqués par son admission et par la
  carte moteurs simulée ; `robot/footprint` les montre dans RViz. La
  navigation garde le rayon et la bande de l'empreinte publiée, la
  perception s'arrête plus loin (pile en avant, freinage plafonné), l'écran
  dessine la pile, l'éditeur trace et chronomètre les trajets chargés, et un
  lieu `at:` d'un mur ou d'une tour est vérifié au chargement avec le rayon
  chargé. Les pompes ne basculent qu'à l'arrêt ; recalage permis en charge,
  par la face arrière (ADR-065).
  Rotations jugées sur l'arc réellement balayé (HAL et rotation finale de la
  navigation). `TakeStack` accoste avant d'aspirer ; `wall_north` (walls)
  passe à x = 0,32 m ; le thème `test` pose son mur à x = 0,24 m en y
  arrivant presque aligné depuis `wall_south_approach`. Acceptation Gazebo :
  charge publiée à l'aspiration, relâche refusée en route, vitesses mesurées
  sous les plafonds pendant tout le trajet chargé, match `walls` complet, et
  match `test` dont l'empreinte, pile comprise, ne passe jamais un bord
  (vérité terrain) et dont la pile finit dans la zone du mur sud.
- **Outils de l'écran opérateur** (ADR-026) : entrée Outils du rail vers la
  Carte, les Séquences (jouer une séquence du thème avec ses lieux, l'arrêter ;
  l'étape Recalage repasse alors « à refaire ») et les Actionneurs (valeur en
  direct, positions nommées, ajustement pas à pas dans les bornes, valeurs à
  recopier dans `robot.yaml`), et le bouton « Réarmer la navigation »
  (`navigation/recover`, réponse affichée). Nœud de l'écran vérifié contre le bringup
  Gazebo ; logique d'affichage et boutons testés hors écran.
- **Commandes de stratégie** (ADR-037) : suivi individuel des résultats et des
  annulations ; conflits de ressources parallèles refusés au chargement et à
  l'exécution. Attentes bornées sur horloge monotone ; une fin de séquence
  attend l'arrêt confirmé de ses enfants, sinon elle échoue et conserve la
  ressource indisponible jusqu'à réconciliation. Tests de transport contre un
  serveur ROS lent, en plus des tests sans ROS du cycle de vie.
- **Stratégie** `galileo_strategy` (ADR-006, ADR-030), premier paquet C++ :
  moteur BehaviorTree.CPP v4 qui joue l'arbre d'un thème pendant le match
  seulement, avec la couleur du match. Thème = `tree.xml` et `points.yaml`
  côté jaune, bleu miroité par `galileo_config`. Feuilles `NavigateTo`,
  `Wait`, `TimeRemainingAbove`, `IsSide`, testées sans ROS avec un robot
  simulé ; chaque thème est chargé par le vrai moteur et ses lieux vérifiés.
  **Raison d'un échec** (ADR-035) : chaque mouvement et chaque actionneur
  écrit `none`, `blocked`, `timeout`, `refused`, `stopped`, `lost` ou `fault`
  dans `{@failure}` ; la condition `FailedBecause` permet à l'arbre de
  réessayer un lieu bloqué et d'abandonner un lieu refusé.
  **Décisions et mémoire du match** (ADR-036) : dans l'éditeur, une étape peut
  ne se jouer que s'il reste assez de temps ou si des drapeaux sont levés ou
  baissés, réessayer quand elle est bloquée, être remplacée par une autre, et
  lever ou baisser des drapeaux en cas de réussite ; une séquence lève ou
  baisse un drapeau (`SetFlag`). Un drapeau lu que rien n'écrit arrête le
  démarrage. Le thème `walls` en utilise quelques-unes.
  Thème `walls` (ADR-044), qui remplace `towers` : murs de Camelot (thème
  E.1). Prendre une carrière entière (`TakeStack`) et la poser telle quelle
  sur une zone de mur (`BuildWall`) : mur diagonal sud, mur avant (carrière
  intérieure sud réessayée si bloquée, sinon centrale sud), mur nord s'il
  reste 40 s. Drapeau `stack_held` pour ne prendre une pile que les mains
  vides, levé avant la première pompe et baissé au lâcher (amendement
  ADR-036) : une prise ratée après l'aspiration ne repart jamais vers une
  autre carrière avec la pile. Retour dans la salle du trône, marge de 15 s, ascenseur levé
  d'abord : interrompu plaque en bas, ventouses sur une pile posée, le robot
  la remonte et la rapporte au lieu d'y rester ancré. Aucun point n'est
  compté ni supposé.
  Thème `door` (ADR-076) : la porte en un voyage avec le tiroir. La pile entière de la
  carrière extérieure nord (`TakeStack`), puis `BuildDoor` devant le mur avant : tiroir
  sorti, paire dressée en piliers et posée au sol, plaque ramenée, tiroir rentré, linteau
  monté, approche au contact, linteau posé. Positions d'ascenseur de construction
  acceptées chargé par leur nom seulement, et seulement dans une séquence qui pose des
  pierres. Acceptation Gazebo `test_door` passée en jaune, avec la carte émulée
  (linteau lâché à 25 s, retour à 33 s) ; bleu jamais joué. Physique réelle non prouvée.
  Thème `door_and_walls` (ADR-073, ADR-076) : le plan de match de la pince à tiroir. La
  porte (`BuildDoor`) sur `wall_front`, puis `wall_south` et `wall_north`, posés depuis
  la cour, et `wall_south_diagonal` depuis l'extérieur s'il reste le temps, puis le
  retour ; une prise ratée avant ses pompes est retentée une fois. L'arbre et toutes ses
  séquences se modifient dans l'éditeur, sauf `LayLintel`, écrite à la main.
  Acceptation Gazebo `test_door_and_walls` passée cinq fois de suite, en jaune, avec la carte émulée :
  linteau lâché à 25 s, murs à 51,5 et 71,4 s, retour à 78,5 s (49 points) ; bleu
  jamais joué.
  Tous les thèmes installés sont chargés et validés au démarrage ; le thème
  joué se choisit sur l'écran opérateur pendant la préparation
  (`strategy/select`), jamais une fois armé.
  **Séquences** (ADR-031) : sous-arbres paramétrés par des lieux, rangés dans
  `themes/<thème>/sequences/`, appelables depuis `tree.xml` et validés au
  démarrage ; `strategy/run_sequence` en joue une seule pendant la
  préparation. Thème `walls` : séquences `BuildWall(place)`, `GoAndBack(place)`,
  `TakeStack(place)` et `WallRecalibration(place)`, toutes éditables : l'éditeur
  sait écrire l'approche au contact (« Jusqu'au contact »). Acceptation
  Gazebo : lieu inconnu refusé, `GoAndBack` jouée jusqu'à `quarry_center_south` et
  retour, séquence refusée une fois armé.
  **Petits mouvements et recalage en match** (ADR-032) : feuilles `Translate`
  et `Rotate` relayées par la navigation sous sa lease, `Recalibrate` depuis
  un lieu qui porte son bord (`wall`, miroité par `galileo_config`),
  orchestré par `localization/recalibrate` qui juge le contact et annule un
  contact incohérent. Acceptation Gazebo : séquence `WallRecalibration` (accostage
  ouest jugé cohérent, dégagement en avant, retour), puis séquence de départ
  rejouée sur place avant d'armer ; panneau à 6 cm du mur, qui appuie les deux
  leviers : contact confirmé par la carte, jugé incohérent, pose d'avant
  restaurée, à moins de 5 cm de la vérité.
  **Recalage à mur choisi** (ADR-055) : `<Recalibrate/>` sans lieu ; la
  navigation (`navigation/approach_wall`) retient le bord accostable de plus
  court trajet sur les pierres crues, dos au bord, refuse sans bord
  (`refused`), puis la localisation accoste et juge comme avant. L'éditeur le
  propose et le chronomètre sur les pierres initiales.
  Acceptation Gazebo : le robot part à la tirette, s'éloigne, et finit le
  match l'empreinte entière dans la salle du trône, jugé sur la vérité
  terrain. Aucune action de jeu, aucun recalage en match, aucun évitement.
- **Éditeur de stratégie** `galileo_strategy_editor` (Qt), utilisable au seul
  trackpad : modes sélection/ajout (bandeau sur la table en mode ajout),
  poignée d'orientation par pas de 15°, grille 1 cm / 5 cm / libre, raccourcis
  clavier, annuler/rétablir, menu au tap à deux doigts, étapes réordonnées par
  glisser-déposer, miroir bleu en transparence, barre de temps sur les 100 s
  (un clic y choisit l'étape), garde avant de perdre des modifications.
  Onglets Lieux → Séquences → Plan de match ; étapes et actions en cartes
  numérotées comme sur la table, l'étape choisie y est surlignée ; une seule
  fenêtre par étape (ce qu'elle fait et ses décisions) et par action ; liste
  des problèmes en continu, un clic mène à l'étape, la séquence ou le lieu. L'enregistrement valide une copie temporaire du thème avec
  le moteur C++ ;
  un XML que le modèle de l'éditeur ne représente pas entièrement garde son
  contenu original, même si quelques fragments sont reconnus.
  **Séquences** (amendement ADR-031) :
  écrites comme des listes d'actions, certaines faites en même temps, avec
  paramètres et description ; appelées depuis le plan avec leurs lieux ;
  vérifiées comme au démarrage du moteur ; comptées dans la barre de temps.
  Celles écrites à la main restent appelables et ne sont pas réécrites.
  **Décisions** par étape (fenêtre de l'étape) et action **Drapeau** dans les
  séquences (ADR-036), relues à l'identique ; la barre de temps grise les
  étapes que le temps ou les drapeaux écarteraient. **Fin de match** : lieu
  et marge du retour, et un actionneur mis en place avant de rouler, même
  quand le temps a coupé une étape (thème `walls` : ascenseur levé) ;
  vérifié, compté dans la barre de temps et dans la charge portée, relu à
  l'identique. Les
  séquences du thème démo sont des sorties de l'éditeur, relues à
  l'identique. Testé hors écran, gestes compris.
  **Gazebo à côté** (ADR-064) : `ros2 run galileo_strategy_editor
  strategy_editor --sim`, depuis le dépôt, lance la simulation sans moteur de
  stratégie (`strategy:=false`) ; l'éditeur le fait tourner sur ses thèmes
  sources et le relance à chaque enregistrement. Sous la table : au départ,
  ▶ séquence (celle de l'onglet au lieu sélectionné, ou l'étape choisie),
  ▶ match, arrêter ; le robot simulé (pose publiée) et sa trace sur la table.
  Essayé dans Gazebo sans rendu : départ, `GoAndBack`, rechargement, match
  lancé puis arrêté, retour au départ. **Importer** des lieux et séquences
  d'un autre thème, la séquence apportant ses lieux. Interface refaite
  (en-tête, cartes, table sur fond sombre, trajets chargé/à vide fléchés,
  noms en pastilles masquables, légende).
- **Stratégie sur la carte de l'écran opérateur**, sur demande : lieux du
  thème choisi et étapes numérotées dans l'ordre de l'arbre, du côté joué,
  publiés par le moteur dans `strategy/state`.
- La carte moteurs ne roule que sous un droit de rouler que le HAL renouvelle
  (150 ms, `command_timeout` de `hal_contract.yaml`) : un HAL qui se tait la
  laisse s'arrêter seule, sans rampe (ADR-048, ADR-050).
- Ponts Gazebo séparés pour horloge, odométrie, commandes, scan et entités :
  aucun flux ne peut bloquer la fraîcheur d'un autre ; avec le LiDAR calculé,
  rien n'est rendu en mode headless.
- **LiDAR simulé** (RPLIDAR C1), publié en `scan` (`sensor_msgs/LaserScan`,
  frame `laser`, préfixés par le namespace). Portée, nombre de rayons, cadence
  et bruit viennent de `robot.yaml`, relevés sur la fiche technique. Un seul
  plan horizontal : les bordures et le châssis sont sous le faisceau, ce que
  `galileo_config` vérifie au chargement. Deux sources (ADR-038) :
  - **calculé**, par défaut (`lidar:=computed`) : `galileo_sim_opponents`
    lance les rayons contre les adversaires posés sur `sim/opponents`, depuis
    la vérité terrain, sans rendu ni pause de la physique. Il ne voit que ces
    adversaires. Testé hors simulateur : relèvement, distance, masquage,
    portée, bruit.
  - **rendu** (`lidar:=rendered`) : `gpu_lidar` Gazebo, qui voit tous les
    modèles mais suspend la physique par moments (voir plus bas).
    Acceptation Gazebo : table vide sans aucun retour, puis un mât posé à une
    position connue vu au bon relèvement et à la bonne distance, à ~10 Hz en
    moyenne.

  Ni l'un ni l'autre ne modélise la réflectivité (les surfaces sombres portent
  moins loin sur le vrai capteur) ni la distorsion due à la rotation pendant le
  mouvement.
- Serveur Gazebo possédé directement par ROS 2 Launch : deux bringups successifs
  dans le même conteneur redémarrent sans processus ni monde orphelin.
- Point d’entrée simulation unique :
  `ros2 launch galileo_sim_bringup robot.launch.py gui:=false`, sur le
  firmware de la carte moteurs.
- Sortie de n’importe quel processus critique — Gazebo, state publisher, ponts
  **et HAL** — coupe le bringup entier. Le spawner est vérifié sur son
  code de sortie et une sonde one-shot borne à 10 s l'atteinte de `HAL READY`.
  Seul le test de contrat, qui tue le HAL
  volontairement pour prouver que la carte s'arrête seule, passe
  `hal_critical:=false`.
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
  (`CALIBRATION_INCONSISTENT`), puis se gare à la pose de départ et y
  redéclare sa pose avec l'enveloppe serrée `calibrated` (ADR-028). Relançable
  depuis l'estimation courante (`KEEP_ESTIMATE`) ou après avoir reposé le robot.
  Acceptation Gazebo sur les deux couleurs, depuis une pose d'apparition tirée
  au hasard dans l'enveloppe déclarée, puis relance : jugée sur la vérité
  terrain, pose atteinte et empreinte entière dans la zone à chaque fois, et
  enveloppe serrée qui contient bien l'erreur réelle.
- **Écran opérateur** `galileo_hmi` (ADR-026), dans une fenêtre en simulation
  (`hmi:=true`) : état du HAL et pose, choix de la couleur, séquence de départ
  depuis le coin ou relance, étape en cours, échec traduit en consigne, arrêt
  logiciel et réarmement, réinitialisation. En simulation, changer d'équipe ou
  réinitialiser repose le robot près du bon coin et les pierres à leur place
  initiale (`sim/place_robot`). Vue de
  dessus de la pose **estimée** (empreinte, cap, enveloppe d'erreur), dessinée
  sur l'image de la table que seul le bringup simulation fournit ; elle
  remplace le client Gazebo pour le travail courant sur machine sans GPU. Logique
  d'affichage testée sans Qt ; boutons testés hors écran. Préparation guidée
  pour un écran 800 × 480 : rail d'étapes numérotées avec leur état (Couleur,
  Stratégie, Recalage, Match, forcé une fois armé), outil Carte, arrêt toujours
  au même endroit ; thème sombre imposé, indépendant du bureau. Pas encore de cycle de match ni de lancement sur le robot réel.
- Dev Container Lyrical multiarchitecture, testé nativement en `arm64` sur
  les Mac Apple Silicon. CI sur un runner `amd64` auto-hébergé (ADR-056) :
  qualité, firmware (tests PC, compilation croisée, Renode), puis acceptance
  headless ; elle archive
  l’ID de l’image et son inventaire de paquets. Ni l'`arm64` ni le Pi n'y sont
  testés.
- Bringup paramétrable par namespace, frames préfixées et partition Gazebo
  isolée ; test live d’expiration de propriété dans un namespace imbriqué.

## Défini mais volontairement indisponible

| Capacité | État courant | Phase prévue |
|---|---|---|
| `SetLeds` | Interface générée, aucun service | Phase 5 |
| Actionneurs réels | Pince de la CAO simulée dans Gazebo (ADR-068) ; firmware, catalogue CAN et nœud `can_actuators` de la carte actionneurs écrits et testés sur PC (ADR-069), jamais sur la carte ; le firmware ne tourne pas encore dans Gazebo ; vitesses, effort de l'ascenseur, poulie, zéro de l'AX-12, `cup_reach` et masses à mesurer | Phase 4–5, avec la carte G0B1 |
| Prise mesurée | Aucun vacuostat : une rangée `COMMANDED` ne prouve pas qu'elle tient sa pierre ; la charge portée (ADR-047) est déduite des pompes commandées (`measured` faux) | Avec la carte G0B1 |
| Rotation finale chargée dans l'éditeur | La navigation refuse (`NO_ROUTE`) une cible dont la rotation finale, depuis le cap d'arrivée, balaierait un bord avec la pile (ADR-047) ; l'éditeur ne le signale pas encore : un lieu près d'un bord sans lieu d'approche aligné n'échoue qu'au match | Avec la prochaine évolution de l'éditeur |
| Objets 2027 mesurés | La table n'est que crue, d'après les actions déclarées : ni pierre prise par l'adversaire, ni prise ratée ne sont vues : Gazebo tient réellement les pierres, mais rien ne le mesure au-dessus du HAL | Phase 5, avec les mécanismes et un capteur de prise |
| HAL CAN | Carte moteurs écrite (ADR-049), testée contre une fausse carte, face au firmware compilé pour le PC sur `vcan` (ADR-051, hors CI) et face au firmware dans Gazebo (ADR-054, en CI) ; `Mechanisms` de la carte actionneurs (ADR-069) testé contre une fausse carte et face à son firmware compilé pour le PC ; pas de tirette ; jamais lancé sur un vrai bus ; bringup robot en échec explicite tant que la chaîne n'est pas validée | Phase 4 |
| Localisation au-delà du départ | `galileo_localization` ne sert que la séquence de départ ; en match, qui recale et quand appartient encore à l'appelant | Phase 3, avec la stratégie |
| Contournement d'adversaire | Détour autour des pierres initiales seulement ; devant un adversaire, le robot s'arrête (ADR-038), il ne contourne pas | Phase 3, si le thème l'exige |
| Perception sur le robot | Pilote `sllidar_ros2` et perception non lancés par le bringup robot ; distance d'arrêt et latence à mesurer | Phase 4 |
| Détection des PAMI adverses | Le LiDAR haut voit les mâts des robots principaux ; aucun moyen complémentaire validé pour les PAMI bas | Avant homologation |
| Firmware et e-stop matériel | Carte moteurs : bring-up, EKF, mouvement 3 temps et boucle de vitesse testés sur PC et sous Renode, jamais exécutés sur une vraie carte ; réglages provisoires ; recalage, autres cartes et e-stop non implémentés ; catalogue CAN parlé (ADR-050), constantes de l'enveloppe provisoires, échelle du gyro non couverte avant ses premiers tours | Phase 4 |

Les anciens scaffolds générés et vides ont été retirés : ils ne gonflent pas
artificiellement un build vert avant de contenir une vraie implémentation. Aucun
stub ne doit annoncer une capacité absente.

## Mesuré en simulation

Ces chiffres viennent de l'acceptation headless, sur le firmware de la carte
moteurs dans Gazebo (image `galileo-ci`, OrbStack, arm64, 14 cœurs), et se
recalculeront le jour où les profils provisoires de `robot.yaml` et les
erreurs simulées de `sensors.yaml` seront remplacés par des mesures du robot
réel. Ils ne sont pas une spécification. Les routines de waypoints sont
relevées avec le profil `stress`, la séquence de départ avec le profil
étalonné.

| Grandeur | Valeur observée |
|---|---|
| Routine **sans** recalage, à l'arrivée | 0,093 – 0,094 m, 0,068 – 0,070 rad |
| Routine **avec** recalage et recul automatique | 0,015 – 0,017 m, 0,041 – 0,049 rad |
| Séquence de départ depuis le coin, puis relance | 0,006 – 0,007 m, 0,010 – 0,031 rad |
| Cap après un accostage à 0,08 rad de travers | 0,0015 rad (le robot s'aligne contre le bord) |

Le cap se trompe sur l'échelle des rotations (π × r par demi-tour, l'EKF de
la carte ne pouvant l'apprendre quand gyro et roues folles se trompent
d'autant). Deux bornes en sont au bord : la séquence de départ (demi-tour du
garage à 0,5 % : 0,016 rad, plus le résidu du contact) a fini une fois à
0,031 rad pour une borne `calibrated` de 0,03, que l'enveloppe publiée, déjà
élargie, couvrait encore ; la routine recalée (demi-tour du dernier tronçon à
1,5 % : 0,046 rad) finit entre 0,041 et 0,049 rad pour 0,05. Si l'une devient
intermittente, on revoit d'abord l'erreur de rotation du profil `stress`
(ADR-057).

| Acceptance | Durée |
|---|---|
| `test_sim_contract` (2 couleurs) | 70 s |
| `test_namespace_lease` | 29 s |
| `test_lidar` | 11 s |
| `test_waypoint_routine` (4 variantes) | 226 s |
| `test_start_calibration` (2 couleurs) | 116 s |
| `test_match` | 136 s |
| `test_strategy` | 178 s |
| `test_wall_south` | 110 s |
| `test_recalibration` | 28 s |
| `test_actuators` | 42 s |
| `test_perception` | 18 s |
| `test_firmware_slow` | 27 s |
| `test_grail` | 20 s |
| `test_walls_grail` | 108 s |
| **Suite** | **≈ 17 min** (16,6 min le 21 octobre 2026) |

## Limite externe observée : LiDAR et rendu logiciel

Gazebo Jetty ne produit un LiDAR que par le rendu (`gpu_lidar`), et son système
de capteurs **suspend la physique** tant que le scan précédent n'est pas rendu.
Dans le conteneur, le rendu est logiciel (llvmpipe). Mesures sur un hôte six
cœurs :

| Situation | Plus long silence de l'odométrie |
|---|---|
| Sans LiDAR | ≈ 110 ms |
| LiDAR, robot immobile, régime établi | 75 – 120 ms |
| LiDAR, premier rendu (compilation des shaders) | ≈ 800 ms |
| LiDAR, robot en mouvement sous la charge des tests | > 250 ms par moments |

Le bringup limite le rendu à deux threads et ne démarre la pile robot qu'après
le premier scan, ce qui supprime le gel du démarrage. Les pauses en mouvement
restent : le HAL (fraîcheur 250 ms) et la navigation (0,5 s) les rejettent à
juste titre comme une odométrie périmée, et sur trois exécutions complètes, la
routine de waypoints comme la séquence de départ ont chaque fois échoué. Les
seuils de sûreté ne sont **pas** relâchés pour compenser : le scan est
**calculé** par défaut (ADR-038), et le capteur rendu (`lidar:=rendered`) ne
sert qu'à vérifier la géométrie à l'arrêt. À revoir avec un GPU réel ou une
version de Gazebo qui ne bloque plus la physique.

## Limite externe observée : arrêt des ponts

Sur ROS 2 Lyrical, un processus `ros_gz_bridge/parameter_bridge` peut
occasionnellement terminer avec `SIGSEGV` après avoir reçu le `SIGINT` de l'arrêt
global. Cela arrive après la mise à zéro et n'empêche ni l'arrêt du serveur ni le
redémarrage suivant. Les trois ponts restent isolés pour qu'une défaillance en
exécution coupe immédiatement le bringup sans contaminer les autres flux. Ce
comportement de terminaison de la dépendance doit être revalidé à chaque mise à
jour de `ros_gz` ; il n'existe pas dans l'image robot, qui n'embarquera pas
Gazebo.

## Limite externe observée : machine chargée

Les acceptations Gazebo supposent une machine sans autre charge. Sur un Mac
(OrbStack, 14 cœurs), un conteneur Renode voisin à 200 % de CPU et environ
500 Mo/s d'écritures disque dans la même VM gelait des processus de 0,1 à
1,3 s, une boucle Python qui ne fait que dormir comprise. Ce conteneur était le
visualiseur de la carte moteurs (`renode/viewer.py`), dont l'historique du
moniteur Renode grossissait et se réécrivait en entier à chaque commande ;
corrigé, il n'écrit plus sur le disque et garde environ 130 % de CPU, le coût
de l'émulation en temps réel sous Rosetta. Chaque gel tombe sur
un test différent, toujours avec un motif de sûreté légitime :
« perception withheld motion » (permission de la perception expirée côté HAL,
ou scan vu trop vieux), « safety permit expired », « odometry age 0.27 s
exceeded 0.25 s », « localization is stale ». Le même conteneur arrêté, la
routine de waypoints, la séquence de départ et les actionneurs passent, sans
aucun trou de plus de 100 ms sur l'horloge, l'odométrie ni le scan. Les seuils
ne sont **pas** relâchés : une perception, un HAL ou une pose figés plus d'un
tiers de seconde doivent arrêter le robot. Avant de conclure à une régression,
vérifier que rien d'autre ne tourne (`docker stats`, `vmstat 1` dans la VM).

## En échec connu : suites du robot de la CAO (ADR-067)

Constaté le 9 novembre 2026 sur la VM, suite colcon complète ; sans rapport
avec la pince :

- **Séquence de départ** (`test_start_calibration`, `test_strategy`,
  `test_match`) : après le contact nord, le robot de la CAO (rayon de
  pivotement ≈ 0,22 m, face arrière à 0,113 m de l'axe) est trop près du
  mur pour pivoter vers le relais ouest ; le HAL refuse le `GoToPose`
  (`goto_has_clearance`). `field.yaml` tel que commité est même refusé au
  chargement (pas la place de pivoter près des murs).
- **LiDAR rendu** (`test_lidar`) : le plan du scan (380 mm) traverse le
  visuel du RPLIDAR C1 de la CAO (350 à 391 mm), à 25 mm, sous `range_min` :
  le `gpu_lidar` est aveuglé par son propre boîtier presque partout. Le scan
  calculé par défaut (ADR-038) n'est pas concerné.
- **Graal** : `galileo_game` (`test_table`, deux tests) et
  `Themes.WallsSetsTheGrailOnTheRoofWhenItComesHomeEmptyHanded`
  (`galileo_strategy`) attendent encore un Graal que le robot de la CAO n'a
  plus.

## Données provisoires

Les dimensions de table, la pose de départ, la salle du trône et les
accostages de la séquence de départ vivent dans `field.yaml`, relevés sur le plan
du règlement officiel 1.0. La section `game_map` décrit aussi les marquages et
les pierres initiales avec leurs sources et hypothèses. La simulation physique
et la navigation ne les exploitent pas encore. Voir la [revue du règlement](../reference/reglement-2027.md). La
géométrie du châssis, des roues motrices, des roues d’odométrie et des capteurs
vit dans `robot.yaml` ; la distance de contact du recalage y est explicite
(`footprint.front_contact_offset`) et n’est répétée nulle part. Les cotes tirées
du règlement restent à confirmer par la FAQ et les cotes mécaniques par la
validation du châssis. Elles constituent déjà l’unique entrée runtime des launches
et des modèles générés.


## Passage v0.1 → v0.2

Reconstruire tous les packages et redémarrer les participants ROS. Les schémas
`field.yaml` et `robot.yaml` passent à la version 2 : zones d'accostage, garde au
sol et face de contact deviennent explicites. Les nouveaux champs d'action et
services sont détaillés dans le [contrat HAL](../reference/hal-contract.md).
Les garanties validées et les limites actives restent consignées ici ; les
rapports ponctuels appartiennent à l’historique Git.
