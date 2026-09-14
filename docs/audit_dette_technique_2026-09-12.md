# Audit de dette technique — Galileo CDR 2027

Date : 12 septembre 2026. Révision examinée : `8334f1dcd42cac56eda890ed8f1b51ffb71e8eda`.

> Ce document décrit l'état avant remédiation. Les corrections réalisées à sa
> suite sont suivies dans `remediation_dette_technique_2026-09-12.md`.

## Conclusion

L'architecture générale est adaptée au stade du projet. Les neuf packages ont des rôles compréhensibles, la navigation ne dépend pas du backend, la mécanique est centralisée, et plusieurs algorithmes sont déjà séparés de ROS. Une réarchitecture générale apporterait peu de valeur.

La dette principale se concentre dans **les invariants de sûreté et de configuration du HAL**, puis dans **la force des preuves apportées par les tests**. Le durcissement récent a ajouté des protections utiles, mais certaines règles restent réparties entre plusieurs variables, horloges et chemins d'exécution. Des défauts concrets subsistent malgré une suite verte.

Cet audit retient **16 constats regroupés par cause**, dont **6 Importants, 8 Moyens et 2 Faibles**. Aucun défaut n'est classé Critique dans le périmètre actuel, qui est exclusivement simulé et refuse explicitement le bringup matériel. Les constats importants touchant au mouvement doivent être réglés avant de transposer ce comportement au HAL CAN.

## Périmètre et méthode

Lecture de tous les modules d'exécution Python, des interfaces `.msg/.srv/.action`, des deux launches, des YAML et schémas, de l'URDF et du monde SDF, des manifestes et fichiers de packaging, des tests fonctionnels et des points d'entrée qualité, du Dev Container, de la CI et de la documentation d'architecture/contrat. Les usages ont été recherchés dans l'ensemble de `ros2_ws/src`, sans limitation aux modifications récentes.

Les fichiers CAO sont inventoriés, mais cet audit logiciel ne constitue pas une revue électronique des schémas, routages ou modèles 3D. Aucun firmware ni HAL CAN n'existe à examiner. Les dossiers générés `build/install/log` ne sont pas considérés comme des sources ; les vérifications utilisent une reconstruction propre.

Vérifications exécutées dans l'image ROS existante, avec le dépôt monté en lecture seule, copie des sources dans un workspace temporaire et domaine ROS séparé pour les sondes :

- Build Release des neuf packages : réussi.
- Suite `colcon test` complète : **159 tests, 0 erreur, 0 échec, 0 ignoré**, contrôles qualité inclus. Durée agrégée : environ 4 min 22 s.
- Contrat Gazebo sur jaune/bleu, namespace imbriqué et routine de waypoints : réussis.
- Sondes supplémentaires exécutant les classes/méthodes réelles pour les paramètres, l'admission, le réarmement, les horloges, la géométrie et les enveloppes d'erreur. Ces sondes ne constituent pas des essais physiques ni, pour les entrelacements forcés, des reproductions aléatoires sous charge DDS.
- Aucun code d'exécution, test ou fichier de configuration du projet n'a été modifié. Le présent rapport est le seul ajout au dépôt.

Image : `sha256:1a3ec45b6e7a319a7dcbe04a872cebd1052e50bdb98ebf81a6264b593767bd3d`, Linux ARM64, Python 3.14.4, ROS 2 Lyrical. Ce résultat local ne prouve pas l'état de la CI GitHub ni l'exécution sur AMD64.

Les logs contiennent aussi des `SIGSEGV` de `ros_gz_bridge` pendant l'arrêt global, déjà documentés par le projet. Ils ne font pas échouer la suite ; « tests verts » ne signifie donc pas « tous les processus terminent proprement ».

Preuves temporaires de cette exécution : [build](/private/tmp/galileo-audit-20260912/build.log), [tests](/private/tmp/galileo-audit-20260912/test.log), [résultat colcon](/private/tmp/galileo-audit-20260912/results.log), [sondes](/private/tmp/galileo-audit-20260912/probes.py), [sortie des sondes](/private/tmp/galileo-audit-20260912/probes.log). Ces fichiers sont hors du dépôt et peuvent être supprimés par le nettoyage du répertoire temporaire.

## Cartographie et appréciation ROS

| Ensemble | Responsabilité actuelle | Appréciation |
|---|---|---|
| `galileo_interfaces` | Contrats de mouvement, navigation, propriété, permissions et état | Frontière utile ; pas besoin d'une autre couche d'API |
| `galileo_config` | Géométrie, configuration validée, projections vers ROS/Xacro | Bonne source canonique ; imports et immutabilité à améliorer |
| `galileo_hal_sim` | Contrôle simulé, pose, actions, sûreté, watchdog séparé | Bon package ; node principal trop chargé |
| `galileo_navigation` | Planification pure et exécution transactionnelle | Séparation pertinente ; aucun import HAL ni accès privé simulation |
| `galileo_description`, `galileo_simulation` | Modèles générés | Simples ; quelques invariants de géométrie ne sont pas vérifiés |
| `galileo_sim_bringup` | Composition et supervision de la simulation | Architecture défendable ; démarrage partiel insuffisamment traité |
| `galileo_robot_bringup` | Refus explicite du backend inexistant | À conserver tant que le matériel n'est pas implémenté |
| `galileo_hal_contract_tests` | Observateur et scénarios communs | Bonne intention ; couverture encore liée au POC courant |

Aucun cycle de dépendances métier n'a été trouvé. Les dépendances runtime pointent vers les interfaces et la configuration. La dépendance de test de `galileo_config` vers les interfaces sert à vérifier les constantes de murs ; elle ne crée pas une dépendance runtime vers le HAL.

Les actions conviennent aux mouvements longs et annulables ; les services conviennent aux changements courts d'autorité/e-stop ; les topics conviennent à l'état. Le watchdog dans un processus séparé est justifié. Les QoS privées best-effort/profondeur courte, et les états reliable/transient-local, ont une raison concrète. Les copies de quelques profils QoS ne justifient pas un package utilitaire supplémentaire.

Les callback groups exclusifs pour les flux, et réentrants pour les actions, permettent aux callbacks de sûreté de continuer pendant l'exécution d'un mouvement. Les exécuteurs à 8 et 4 threads ne prouvent pas une garantie temps réel, mais aucun deadlock structurel évident n'a été établi dans la configuration actuelle. Il faut conserver les tests d'entrelacement plutôt que remplacer immédiatement les boucles par un ordonnanceur générique.

L'ownership TF est clair : HAL pour `map → odom → base_footprint`, `robot_state_publisher` pour les liens fixes. La séparation entre odométrie continue et correction globale est cohérente avec [REP-105](https://github.com/openrobotics/reps/blob/main/_posts/rep-0105.md). Les namespaces runtime sont correctement propagés ; la limite concerne surtout la suite de contrat. Les mondes Gazebo séparés par partition ne prétendent pas être une simulation multirobot dans un monde partagé.

## Constats détaillés

### D01 — Un acquittement de défaut peut laisser reprendre le mouvement antérieur

**Priorité : Important. Types : robustesse, ROS, architecture.**

**Emplacements :** [HalSim._record_fault](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1202), [_on_emergency_stop](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1083), [_run_controller](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1024), [_publish_command](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1236).

**Observation et conséquence.** L'e-stop et la perte d'autorité disposent d'une génération qui invalide le mouvement courant. Un défaut ordinaire ne fait que renseigner `_fault_detail` et publier zéro. Si `EmergencyStop(engage=false)` efface ce défaut avant que la boucle d'action le constate, la réservation et les générations restent valides. Le log annonce pourtant que le mouvement reste inactif.

Entrelacement reproduit : mouvement réservé → `_record_fault` → acquittement sans engagement préalable d'e-stop → ancienne commande. La commande finale vaut **0,4 m/s**, avec réservation conservée et génération inchangée. Un callback odométrique peut produire un défaut pendant qu'une action est active ; ce n'est donc pas limité à une exception qui terminerait déjà l'action.

**Solution minimale.** Faire de toute interruption par défaut une invalidation durable de la génération du mouvement, sous le verrou existant. Réarmer autorise un nouveau goal, jamais l'ancien. Conserver le verrouillage spécifique des resets de source. Pas besoin d'un nouveau node ni d'une nouvelle API ROS.

**Impact et régression.** Changement local, mais sensible : vérifier défaut/acquittement entre deux itérations, publication concurrente et annulation. Tester aussi qu'un nouveau goal reste possible après acquittement d'un défaut récupérable. Le comportement actuel d'e-stop explicite doit être préservé.

### D02 — Les paramètres ROS peuvent mentir sur la configuration effective

**Priorité : Important. Types : configuration, ROS, robustesse.**

**Emplacements :** [déclaration/chargement HAL](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:229), [Navigation._load_parameters](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:112), [CommandWatchdog.__init__](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/watchdog_node.py:33).

**Observation et conséquence.** Les paramètres sont déclarés modifiables, puis copiés une fois dans des attributs/configurations. Aucun callback ne valide et n'applique les mises à jour. Deux sondes sur un vrai `HalSim` le montrent :

- changement de `control.v_max` accepté et relu à **0,1**, tandis que le contrôleur conserve **0,4** ;
- changement de `safety.required_permits` accepté et relu à **[match]**, tandis que l'autorité conserve **zéro source obligatoire**.

Un opérateur ou futur outil de configuration peut croire avoir imposé une protection qui n'existe pas effectivement.

**Solution minimale.** Déclarer les paramètres applicatifs chargés au démarrage en lecture seule, avec description explicite. Le mécanisme standard existe dans [ParameterDescriptor de Lyrical](https://raw.githubusercontent.com/ros2/rcl_interfaces/lyrical/rcl_interfaces/msg/ParameterDescriptor.msg). N'ajouter une mise à jour dynamique atomique que pour un besoin avéré ; ne pas l'implémenter pour tous les réglages.

**Source canonique.** Configuration validée au démarrage, exposée fidèlement par ROS. Les overrides au lancement restent utilisables.

**Impact et régression.** Faible à moyen : trois nodes et leurs déclarations. Les outils qui comptaient sur des modifications pourtant inopérantes recevront désormais un refus explicite. Vérifier les overrides initiaux et le refus des modifications runtime, notamment pour les permissions.

### D03 — Le HAL vérifie l'ordre des mesures, mais pas leur âge source

**Priorité : Important. Types : ROS, robustesse.**

**Emplacements :** [HalSim._on_raw_odom](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:414), [_pose_snapshot](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1215), [_reserve_if](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:702). Comparaison : [Navigation._snapshot](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:158).

**Observation et conséquence.** Le rejet des doublons/réordonnancements fonctionne, mais une mesure strictement croissante renouvelle toujours `_pose_monotonic`, même si sa date est très ancienne par rapport à l'horloge ROS. La navigation possède le double contrôle source/réception ; le HAL ne l'a pas.

Sonde : mesures datées de 1 puis 2 secondes, reçues récemment alors que l'horloge ROS est très en avance → `Rotate` accepté. La même lacune s'applique à un retard beaucoup plus court mais supérieur au budget de fraîcheur. Une file de mesures retardées peut ainsi maintenir l'admission de primitives directes ou un contrôle fondé sur une ancienne pose. La protection de la navigation ne couvre pas tous les clients du HAL.

**Solution minimale.** Contrôler la date source dans le domaine ROS correct, avec tolérance explicite au décalage entre pont horloge et pont odométrie, en plus du watchdog de réception monotone. Une horloge non initialisée doit empêcher l'admission. Utiliser la même décision de fraîcheur pour l'admission, le contrôle et l'état publié.

**Impact et régression.** Moyen : le pont `/clock` est indépendant et peut arriver après la mesure. Tester démarrage, retard croissant, pause/reprise, mesure future, doublons et reset. Ne pas comparer une date simulée à l'heure UTC.

### D04 — La liberté de rotation après docking repose sur la discipline des appelants

**Priorité : Important. Types : architecture, robustesse.**

**Emplacements :** [admission des primitives HAL](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:630), [séquence de recalage](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:886), [recul explicite de la routine](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/test/waypoint_routine_runner.py:98).

**Observation et conséquence.** `Rotate` valide seulement un angle fini avant les gardes communes. `GoToPose` valide la cible mais peut commencer par tourner depuis une pose au contact du mur. Le recalage laisse justement le centre à 0,125 m du bord, alors que le rayon nécessaire pour tourner librement vaut environ 0,1665 m. La routine de test connaît cette contrainte et recule ; l'API ne l'impose pas.

Une sonde d'admission confirme qu'une rotation de π/2 depuis cette pose est acceptée. Cela établit une admission géométriquement risquée, pas un dommage physique mesuré. Les coins du châssis peuvent rencontrer le bord avant la fin du mouvement ; le simple résultat ultérieur `BLOCKED` ne remplace pas cette précondition.

**Solution minimale.** Vérifier la place nécessaire avant une phase de rotation significative, pour `Rotate`, `GoToPose` et l'orientation du recalage. Réutiliser la géométrie existante ; refuser explicitement et laisser l'appelant reculer, comme le fait déjà la routine. Préserver les translations de dégagement depuis une pose hors des bornes conservatrices.

**Impact et régression.** Moyen : quelques goals acceptés aujourd'hui seront refusés. Tester « docking → rotation refusée → recul → rotation acceptée » sur les deux côtés. Commencer par une règle conservative claire ; ne pas introduire un planificateur complet d'empreinte balayée pour ce seul cas.

### D05 — Le délai d'action possède plusieurs autorités et deux horloges

**Priorité : Moyen. Types : duplication, ROS, complexité.**

**Emplacements :** [MotionController](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/controller.py:154), [HalSim._execute_action](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:741), [_run_controller](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1065), [_run_recalibration](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:895).

**Observation et conséquence.** Le HAL établit `_motion_deadline` en monotone. Le contrôleur établit une seconde `_deadline` à partir du temps ROS transmis par le HAL. Le recalage calcule encore un budget monotone local et le convertit en durée de phase sur le contrôleur ROS. Une action peut donc expirer par la première de plusieurs échéances différentes. La sûreté monotone reste présente ; le défaut est une sémantique dépendante de la vitesse de simulation et une logique dupliquée.

De plus, le suivi de progression utilise `get_clock().now()` avec la dernière pose disponible, plutôt que la date du même échantillon. Le code dispose pourtant de cette date. ROS distingue explicitement les horloges simulée et steady, notamment pour les pauses et sauts : [Clock and Time](https://design.ros2.org/articles/clock_and_time.html).

**Solution minimale.** Une seule échéance monotone de manœuvre, utilisée aussi pour l'expiration de la commande. Garder le temps de mesure pour la progression du contrôleur. Supprimer son timeout redondant si le HAL en devient l'unique propriétaire, et réutiliser l'échéance de manœuvre pour toutes les phases du recalage.

**Impact et régression.** Moyen : API interne du contrôleur et tests de timeout, aucun changement requis des actions publiques. Tester indépendamment vitesse de `/clock`, date des mesures et temps monotone. Le watchdog indépendant doit rester indépendant.

### D06 — L'enveloppe d'erreur ne couvre pas tous les déplacements que l'odométrie intègre

**Priorité : Moyen. Types : robustesse, ROS.**

**Emplacements :** [DriftingOdometry.update](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/odometry.py:50), [mise à jour des bornes](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:452), [ErrorBounds.advance](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/uncertainty.py:36).

**Observation et conséquence.** Le modèle intègre les incréments x et y, mais les bornes reçoivent seulement `sample.linear * elapsed`, correspondant à l'incrément x. Un déplacement latéral, possible lors d'un contact/glissement ou d'un déplacement externe, ne contribue donc pas à la borne de position.

Contre-exemple numérique exécuté : 1 m latéral, échelle 1,02 → erreur de position de 0,02 m, borne publiée restant à 0,01 m. Cette sonde est un contre-exemple mathématique du modèle accepté, pas une mesure d'un glissement de cette amplitude dans Gazebo. Les bornes dites conservatives ne le sont pas pour tout leur domaine d'entrée.

La covariance de pose est également lue après le snapshot de pose, sous un second verrou : elle peut correspondre à un échantillon plus récent. L'état `LocalizationState` est mieux regroupé.

**Solution minimale.** Transporter dans l'échantillon l'incrément plan utile, ou sa norme, et utiliser ce déplacement pour les bornes. Capturer covariance/pose/date ensemble. Garder explicitement le statut « modèle provisoire », sans ajouter d'EKF simulé.

**Impact et régression.** Faible à moyen : odométrie, bornes et publication. Ajouter des cas latéraux/diagonaux et vérifier les bornes contre l'erreur connue du modèle. La navigation actuelle ne prend pas ses décisions à partir de ces bornes ; l'enjeu est surtout de rendre le contrat fiable avant ses futurs consommateurs.

### D07 — Certains tests d'intégration prouvent moins que leur description

**Priorité : Important. Types : testabilité, robustesse, autre — validité des mesures.**

**Emplacements :** [tests de sûreté simulée](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/test/sim_contract_runner.py:140), [comparaison des routines](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/test/waypoint_routine_runner.py:216), [ancrage de la vérité terrain](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/test/simulation_probe.py:68).

**Observation et conséquence.** Trois limites de preuve :

1. Le crash réel du HAL est bien provoqué, mais le test final mesure le zéro sur `/sim/cmd_vel`, avant le pont de commande Gazebo. L'obstacle du scénario `BLOCKED` est toujours présent. Le test prouve l'émission du zéro par le watchdog, pas l'arrêt effectif d'un robot roulant librement après perte du HAL.
2. Les routines « avec » et « sans » recalage ne partent pas du même état. La première démarre au spawn ; la seconde hérite de sa pose finale, de sa correction, de sa dérive et du temps écoulé. Les waypoints principaux sont identiques, mais les conditions initiales et les déplacements de staging diffèrent. Le facteur deux mesuré n'est donc pas une comparaison contrôlée du seul effet du recalage.
3. La première vérité terrain reçue est réalignée sur le départ configuré. Cela convient aux déplacements relatifs, mais masque une erreur de spawn ou un mouvement antérieur au premier échantillon dans une vérification de pose absolue.

Ces tests restent utiles ; leurs résultats actuels ne doivent simplement pas être interprétés plus largement que leurs assertions.

**Solution minimale.** Mesurer l'arrêt sur des échantillons frais de vérité terrain, en espace libre, après commande zéro/crash. Exécuter les deux variantes de routine depuis deux simulations réinitialisées au même état ; expliciter les différences de trajectoire. Ajouter un contrôle distinct de pose de spawn dans un repère Gazebo vérifié. Conserver les mesures de commande pour localiser la latence du watchdog.

**Impact et régression.** Moyen : runners de simulation uniquement, temps de CI augmenté. Les chiffres de référence devront être remesurés ; ne pas ajuster les tolérances pour préserver artificiellement les résultats actuels. Les essais négatifs physiques de docking restent aussi à ajouter avant de généraliser les garanties de contact.

### D08 — Le node HAL concentre trop de règles et d'état transversal

**Priorité : Important. Types : architecture, complexité, testabilité.**

**Emplacements :** [HalSim](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:80), particulièrement déclaration/validation (229–412), publication de pose (464–583), actions (741–1081), état et commandes (1117–1259). Fichier : 1 328 lignes.

**Observation et conséquence.** Le problème n'est pas la taille seule. Une même classe possède configuration, admission, génération de sûreté, état de défaut, estimation, correction, publication, diagnostics, orchestration de quatre actions et contrôle périodique. Des invariants exigent de suivre `_state_lock`, `_pose_lock`, les générations, la réservation et plusieurs deadlines.

`_publish_health` publie aussi une commande d'arrêt ; `_status_message` interroge une autorité dont les méthodes de lecture déclenchent des expirations et changent la génération. Le diagnostic a donc des effets de commande et d'état. Les tests recréent des ensembles d'attributs privés dans des `SimpleNamespace`, signe d'une frontière de test difficile à utiliser. D01 et D05 montrent déjà les conséquences concrètes de cette dispersion.

**Solution minimale, par étapes.** Sortir d'abord chargement/validation dans un module local produisant des configurations explicites. Clarifier ensuite deux responsabilités existantes : état de mouvement/sûreté, et snapshot de localisation. Le node garde le transport ROS et leur orchestration. Rendre l'émission du zéro d'inactivité explicite et conditionnée à l'état courant, au lieu de la cacher dans les diagnostics.

Ne pas créer de classe de base HAL générique, de registre de commandes ou de nouveau package métier. Conserver `_execute_action`, qui factorise réellement le nettoyage des quatre actions. Ne pas déplacer la logique du simulateur vers la navigation.

**Impact et régression.** Structurel, moyen à élevé : plusieurs chemins concurrents du même node. Traiter d'abord les défauts de comportement et figer leurs tests, puis extraire sans changer l'API ROS. Tester publication/e-stop, défaut/réarmement, expiration de lease et barrière de correction après chaque extraction.

### D09 — Des réglages importants ont encore plusieurs sources ou des defaults divergents

**Priorité : Moyen. Types : duplication, configuration.**

**Emplacements :** [hal_sim.yaml](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/config/hal_sim.yaml:1), [expiration privée codée](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1254), [RecalibrationConfig](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/recalibration.py:31), [paramètres navigation](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:102), [world SDF](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_simulation/worlds/table.sdf:24).

**Observation et conséquence.**

| Information | Définitions actuelles | Source canonique recommandée |
|---|---|---|
| Expiration commande | `0.15` dans le HAL et `command_timeout: 0.15` dans le YAML watchdog | Un réglage simulation partagé aux deux ; la réduction par lease/permission reste calculée |
| Fenêtre normale de contact | `0.18` dans le YAML, `0.12` dans la déclaration ROS et la dataclass | YAML du backend ; dataclass sans default concurrent |
| Timings navigation | Certains dans le YAML, d'autres uniquement dans le node | YAML navigation pour les réglages opérationnels ; déclaration typée/validation locale |
| Limite de lease/permit | 1 s dans l'autorité, l'adaptateur de permit et la validation navigation | Constante de contrat identifiée, avec vérification de cohérence ; pas un réglage de mission |
| Cadence simulation | Pas physique 0,02, update rate 50, publication odom 50 ; contrôle 0,02 ailleurs | Profil simulation explicite ; dériver les fréquences lorsqu'elles doivent correspondre, valider les autres relations |

Le décalage 0,12/0,18 signifie notamment que certains tests de logique utilisent un autre profil que le bringup. Les tests avec fixtures indépendantes restent légitimes, mais un test du profil réellement installé est nécessaire.

**Solution minimale.** Centraliser uniquement les informations qui représentent le même engagement. Une table locale de déclaration peut éviter de recopier noms/types/validations dans le HAL ; elle ne doit pas devenir un système de configuration générique. Valider les relations utiles : cadence de commande inférieure à l'expiration, périodes de contrôle compatibles avec les fenêtres.

**Impact et régression.** Moyen : YAML, projections de paramètres, HAL/watchdog, éventuellement mappings Xacro. Conserver d'abord les valeurs effectives du bringup actuel. Ne pas fusionner gains simulation et gains du futur firmware, ni tolérances de mission et tolérances de contrôleur.

### D10 — La configuration validée n'est pas réellement immuable et ne garantit pas toute l'empreinte

**Priorité : Moyen. Types : configuration, robustesse.**

**Emplacements :** [RobotConfig](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_config/galileo_config/configuration.py:70), [validation croisée](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_config/galileo_config/configuration.py:253), [URDF](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_description/urdf/galileo.urdf.xacro:79), [positionnement de l'obstacle](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/test/sim_contract_runner.py:146).

**Observation et conséquence.** Les dataclasses sont `frozen`, mais leurs dictionnaires restent modifiables. Une configuration validée accepte ensuite `footprint['front_contact_offset'] = 10.0` sans contrôle. Aucun usage runtime actuel n'a été trouvé qui fasse cette mutation ; il s'agit d'une garantie trompeuse de l'API, pas d'une corruption observée.

Le rayon conservateur dépend du châssis, tandis que l'URDF ajoute roues et roulettes. La validation vérifie l'écartement des roues mais pas leur extension complète. Une variante acceptée avec `wheel_width = 0.12` place leur bord latéral à 0,17 m, au-delà du rayon calculé de 0,1665 m. La configuration livrée aujourd'hui reste contenue par ce rayon ; le défaut concerne les modifications mécaniques acceptées.

Enfin, le test d'obstacle utilise encore `length_x / 2` au lieu de `front_contact_offset`, alors que le décentrement est devenu une capacité explicite.

**Solution minimale.** Rendre les mappings réellement non modifiables, ou utiliser quelques petits types de données pour les sections importantes. Valider que les géométries de collision sont contenues dans l'enveloppe utilisée, ou dériver cette enveloppe de leur union. Corriger l'obstacle à partir de la face canonique. Ne pas introduire un moteur géométrique générique.

**Impact et régression.** Moyen : bibliothèque de configuration et tests d'assets. Les fixtures utilisant `dataclasses.replace` peuvent être conservées en fournissant de nouveaux mappings. Vérifier géométrie décentrée, roues plus larges et petites roulettes.

### D11 — La logique dite pure reste coûteuse à importer et tester sans ROS

**Priorité : Moyen. Types : testabilité, architecture.**

**Emplacements :** [galileo_config.__init__](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_config/galileo_config/__init__.py:17), [configuration.py](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_config/galileo_config/configuration.py:25), [recalibration.py](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/recalibration.py:24), [tests transactionnels](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/test/test_action_lifecycle.py:48).

**Observation et conséquence.** `from galileo_config.geometry import Pose` exécute l'initialisation du package, qui importe le chargeur et `ament_index_python`. La sonde sur l'hôte sans ROS échoue donc avant même de pouvoir utiliser la géométrie. La logique de classification du recalage importe les messages ROS générés pour deux codes de résultat. Certains tests purs sont en outre mélangés à des tests d'adaptateur important `HalSim`.

Les tests de cycle de vie évitent bien Gazebo, mais doivent reconstruire des morceaux de nodes avec beaucoup d'attributs privés et de `Any`. Cela limite la valeur du typage et rend les extractions internes coûteuses.

**Solution minimale.** Reporter l'import ament dans les fonctions qui cherchent les fichiers installés ; éviter les imports d'infrastructure au chargement de la géométrie. Séparer les fichiers de tests mathématiques et ROS. Lors de D08, tester un objet local d'état par ses opérations, au lieu de reconstruire le node. Pour le recalage, faire la traduction des états de contrôleur vers les résultats ROS au bord du node si cela permet de retirer la dépendance générée ; ne pas créer une seconde grande hiérarchie de résultats.

**Impact et régression.** Faible pour les imports ; moyen pour la frontière de tests. Aucun changement ROS public requis. Garder les tests d'adaptateur et les tests DDS : les unités pures ne vérifient ni les callbacks réels ni les propriétés du transport.

### D12 — La suite de contrat partagée ne couvre pas encore le contrat v0.2 indépendamment du POC

**Priorité : Moyen. Types : testabilité, ROS, architecture.**

**Emplacements :** [ContractProbe](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_contract_tests/galileo_hal_contract_tests/contract.py:128), [run_hal_contract](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_contract_tests/galileo_hal_contract_tests/contract.py:248), [test namespace/lease](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/test/test_namespace_lease.py:49).

**Observation et conséquence.** Le probe emploie des noms absolus et des frames fixes. Il exécute les mouvements en mode diagnostic sans lease et suppose l'absence de producteurs de permissions. La vérification live de propriété est dans le test spécifique au bringup simulation. Le contrat partagé exige aussi l'absence de `SetActuator/SetLeds`, une propriété de la phase actuelle qui deviendra fausse quand ces capacités seront ajoutées légitimement.

Le recalage partagé combine le dernier TF et la dernière odométrie sans vérifier leurs dates correspondantes. Plusieurs attentes de « pose finale » se bornent à vérifier que la pose n'est pas `None`, ce qui est déjà vrai avant le mouvement. Un résultat d'action ne garantit pas la réception ordonnée d'un autre topic.

**Solution minimale.** Faire accepter au probe namespace et préfixe de frames, utiliser des noms relatifs, puis déplacer les assertions de capacités absentes dans l'acceptation du POC. Ajouter aux scénarios communs acquisition/renouvellement/expiration, permissions indépendantes et changement de session. Attendre les états frais et la révision du résultat, en s'appuyant sur `LocalizationState` pour les valeurs qui doivent être cohérentes.

**Impact et régression.** Moyen, limité à l'infrastructure de tests et ses appelants. Cela doit précéder la validation CAN/HIL ; aucun backend futur n'est nécessaire pour améliorer ces scénarios. Conserver un adaptateur simulation pour les injections privées et les mesures de vérité terrain.

### D13 — La supervision couvre les sorties critiques, mais pas complètement l'échec d'initialisation

**Priorité : Moyen. Types : ROS, robustesse, architecture.**

**Emplacement :** [robot.launch.py](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_sim_bringup/launch/robot.launch.py:277), actions `spawn`, `state_publisher` et handlers de processus.

**Observation et conséquence.** Les sorties de Gazebo, HAL, watchdog, navigation et ponts provoquent bien l'arrêt du bringup. L'échec du spawner n'a pas de traitement spécifique, `robot_state_publisher` n'est pas critique, et aucune échéance globale ne conclut « l'initialisation a échoué » si les processus restent vivants sans produire d'odométrie.

Le système reste alors sûr par absence d'admission, mais peut rester indéfiniment partiellement démarré, avec diagnostics dispersés. L'absence du publisher de description empêche notamment le spawn au démarrage.

**Solution minimale.** Vérifier le code de sortie du spawner sans traiter sa fin normale comme une panne. Superviser le publisher de description selon son rôle réel, et borner l'attente du premier état opérationnel. Une petite logique de launch suffit ; des lifecycle nodes pour toute la pile ne sont pas nécessaires.

**Impact et régression.** Faible à moyen : launch et quelques tests d'intégration négatifs. Vérifier modèle non créé, absence de première odométrie, sortie normale du spawner et arrêt global. Ne pas remplacer le lancement direct du serveur Gazebo, dont le contournement est motivé et testé.

### D14 — `arrival_tolerance` n'a aucun effet sur la route générée

**Priorité : Moyen. Types : code mort, configuration, complexité.**

**Emplacements :** [RouteConfig et plan_straight_route](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/planner.py:26), [navigation.yaml](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/config/navigation.yaml:1), chargement du node et `test_planner.py`.

**Observation et conséquence.** La validation impose `arrival_tolerance < max_segment_length`. Lorsque la branche « déjà arrivé » retourne `[target]`, le chemin général aurait lui aussi calculé un seul segment et retourné `[target]`. Le paramètre n'influence donc jamais la route pour une configuration valide.

L'annotation « cap final seul » est également trompeuse : la cible x/y est toujours transmise au HAL. Si elle est à 0,018 m alors que le HAL tolère 0,015 m, celui-ci peut encore translater, même si la navigation déclare une tolérance de 0,02 m. Les sondes à différentes distances confirment l'identité des routes ; la démonstration découle directement de la borne imposée.

**Solution minimale.** Supprimer ce paramètre, la branche et leur validation spécifique. La précision d'arrêt reste celle du HAL ; une vraie tolérance de mission éventuelle devra avoir un contrat explicite, mais aucun besoin n'impose de l'ajouter ici.

**Impact et régression.** Faible : planner, node, YAML et tests. Aucun changement de trajectoire pour les configurations actuellement valides. C'est le meilleur quick win de suppression fonctionnellement neutre identifié.

### D15 — La documentation de référence contient encore des descriptions incompatibles du présent

**Priorité : Faible. Types : duplication, autre — documentation.**

**Emplacements :** [architecture.md](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/docs/architecture.md:43), [architecture_guide.md](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/docs/architecture_guide.md:109), [commentaire d'horloge HAL](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:207), interfaces `NavigateTo.action`, `Pose2D.msg`, et exemples historiques de `decisions.md`.

**Observation et conséquence.** `architecture.md` décrit encore une navigation lisant TF ; le guide a une liste d'interfaces sans lease/permit/localization et une ancienne liste de résultats. Un commentaire du HAL annonce `use_sim_time=false`, alors que le launch le met à true. `NavigateTo` annonce une propagation « telle quelle », alors que la navigation conserve le code HAL mais enrichit le détail et produit ses propres résultats de transport/admission. `Pose2D.msg` contient les dimensions provisoires de table dans les commentaires.

La mise à jour v0.2 est bien documentée ailleurs, mais un nouveau développeur doit arbitrer entre plusieurs descriptions du présent. Les ADR historiques explicitement marquées comme révisées ne sont pas en elles-mêmes un défaut.

**Solution minimale.** Garder les interfaces pour les champs/constants, `hal_contract.md` pour les comportements, `status.md` pour les capacités. Corriger les contradictions et faire pointer les autres documents vers ces sources plutôt que recopier leurs tableaux détaillés. Formuler « code HAL conservé, détail enrichi » si c'est bien le comportement voulu.

**Impact et régression.** Faible, documentation/commentaires ; aucun changement runtime. Ne pas automatiser la génération de toute la documentation pour quelques tableaux.

### D16 — Quelques résidus internes peuvent être supprimés sans nouvelle abstraction

**Priorité : Faible. Types : code mort, complexité.**

**Emplacements :** [MotionController.phase](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/controller.py:149), [_begin_goto_translation](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/controller.py:267), [manifest navigation](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/package.xml:13).

**Observation et conséquence.** La propriété `MotionController.phase` n'a pas de lecteur trouvé : les utilisateurs lisent `ControlStep.phase`. Dans `_begin_goto_translation`, `_translation_start` et `_translation_heading` sont assignés alors que la branche goto recalcule sa direction depuis la cible ; leurs lecteurs utiles appartiennent à la branche translate. Les dépendances directes `geometry_msgs` et `std_msgs` de la navigation n'ont pas d'usage trouvé dans son code ni ses tests.

Ces résidus rendent moins nette la distinction entre état goto et état translate, mais ne justifient pas une hiérarchie de contrôleurs.

**Solution minimale.** Retirer les éléments précisément vérifiés comme inutilisés, puis reconstruire/tester le package. Conserver les champs nécessaires à `Translate` et les phases présentes dans les messages.

**Impact et régression.** Faible, interne au dépôt ; vérifier d'éventuels consommateurs externes avant de retirer une propriété Python réexportée. Ne pas supprimer `SetActuator`, `SetLeds`, les constantes réservées ou les paramètres d'encodeurs sur cette seule logique : leur statut futur est explicite et relève du contrat, pas d'un oubli.

## Sources de vérité à conserver ou clarifier

| Information | Canonique | Consommateurs et traitement |
|---|---|---|
| Table, départ jaune, zones de docking | `galileo_config/config/field.yaml` | Charger/valider ; générer spawn et paramètres ; miroir bleu dérivé |
| Axe de symétrie | Longueur de table / 2 dans le modèle actuel | `symmetry_axis_x` est stocké puis contraint à cette valeur : dérivation possible lors d'une prochaine évolution de schéma, pas une migration urgente |
| Mécanique et face de contact | `robot.yaml` | URDF, rayon, HAL et fixtures d'intégration dépendent des valeurs/projections validées |
| Profil de contrôle et de docking simulé | `hal_sim.yaml` | Configurations HAL sans defaults contradictoires |
| Expiration commande simulée | Réglage unique du profil simulation | Injecté au HAL et au watchdog ; les deadlines d'autorité restent dérivées |
| Segmentation et budgets navigation | `navigation.yaml` | Node/planner ; retirer `arrival_tolerance` sans effet |
| Pose locale et correction | Échantillon odométrique accepté + correction HAL | Pose table dérivée ; snapshot publication cohérent, aucune seconde estimation navigation |
| Codes fil et opérations de lease | `galileo_interfaces` | Mapping explicite vers les types purs ; tests de correspondance, comme ceux déjà présents pour murs/phases |
| Règles comportementales | `hal_contract.md` | Guides et état courant y renvoient ; ADR conservent l'histoire |
| Tolérances d'acceptation d'une mission | Scénario de test/mission | Indépendantes des gains HAL ; elles ne doivent pas être dérivées pour rendre le test automatiquement vert |
| Protocole CAN | Futur catalogue unique, actuellement inexistant | Ne pas générer ni figer les exemples documentaires comme s'ils étaient implémentés |

La duplication des maths dans l'observateur de contrat est volontaire : partager l'implémentation testée rendrait l'oracle moins indépendant. Les tests de correspondance des enums purs aux constantes ROS protègent une autre duplication légitime. Il faut distinguer ces cas des réglages dupliqués en production.

## Ordre recommandé : les dix dettes les plus importantes

| Ordre | Dette | Résultat recherché |
|---|---|---|
| 1 | D01 — Réarmement après défaut | Aucun ancien mouvement ne reprend après interruption |
| 2 | D02 — Paramètres inopérants acceptés | L'état ROS décrit la protection effectivement appliquée |
| 3 | D03 — Fraîcheur source HAL | Aucun mouvement admis ou poursuivi sur un flux retardé |
| 4 | D04 — Rotation au contact | Le HAL refuse une rotation qui exige un dégagement préalable |
| 5 | D07 — Force des preuves d'intégration | Arrêt réellement mesuré et comparaisons de routine contrôlées |
| 6 | D08 — Responsabilités du HAL | Invariants localisés, extractions internes modestes |
| 7 | D05 — Deadlines multiples | Une autorité temporelle par manœuvre |
| 8 | D09 — Configuration dispersée | Aucun réglage significatif à synchroniser manuellement |
| 9 | D06 — Enveloppes d'erreur | Bornes cohérentes avec tous les incréments du modèle |
| 10 | D12 — Contrat partagé | Validation v0.2 réellement réutilisable pour CAN/HIL |

## Quick wins à faible risque

- **D14 : supprimer `arrival_tolerance` et sa branche.** Simplification prouvée sans changement de route pour une configuration valide.
- **D02 : paramètres applicatifs en lecture seule.** Petite modification qui supprime un état trompeur ; vérifier les overrides initiaux. La création d'une reconfiguration dynamique complète est inutile actuellement.
- **D09 : retirer les defaults concurrents du profil de recalage.** Garder les valeurs effectives du YAML ; ajouter une vérification du profil installé.
- **D11 : imports ament au point d'usage.** Permet de tester la géométrie sans charger ROS, sans nouveau package.
- **D15/D16 : corriger les descriptions obsolètes et retirer les résidus vérifiés.** Gain de compréhension immédiat, sans uniformisation stylistique générale.
- **D10 : positionner l'obstacle depuis `front_contact_offset`.** Petite correction de fixture, avant les évolutions mécaniques.

Les correctifs D01/D03 peuvent être courts, mais leur risque de régression impose des tests de sûreté ciblés ; ils ne sont pas présentés comme de simples nettoyages.

## Refactors à planifier séparément

1. **Invariants et structure interne du HAL — D01/D03/D05/D08.** D'abord tests reproduisant les défauts ; ensuite corrections ; enfin extraction de configuration et d'état. Conserver le même node et les interfaces publiques.
2. **Validation expérimentale — D07/D12.** Séparer garanties de transport, garanties physiques et précision de mission. Rendre les scénarios indépendants de leurs prédécesseurs et préparer le passage au backend CAN.
3. **Géométrie/configuration — D09/D10.** Consolider les réglages partagés et les invariants d'empreinte avant de remplacer les dimensions provisoires par la mécanique réelle.
4. **Démarrage et reconnexion — D13.** Tester les pannes de chaque composant requis et la borne d'initialisation. Pour le futur matériel, traiter séparément boot/session/pose connue ; ne pas ajouter d'auto-reprise au POC.

## Complexités justifiées à conserver

- **Frontière HAL et bringups distincts.** Elles empêchent l'installation de Gazebo sur l'image robot et limitent le couplage de navigation.
- **Watchdog indépendant, séquences, sessions et expirations.** Une annulation ROS ou un `finally` local ne suffisent pas à arrêter un backend après perte de processus/transport.
- **Lease sur une manœuvre et permissions indépendantes.** Elles résolvent deux problèmes différents : concurrence des propriétaires et veto de sécurité. Les fusionner détruirait cette distinction.
- **Snapshot `LocalizationState` avec session/révision.** Il évite de reconstruire une pose métier à partir de messages de dates différentes. Son absence de `frame_id` n'est pas un défaut avéré ici : le contrat fixe explicitement le repère table du robot.
- **`Pose2D` custom.** Le type standard correspondant est absent de l'image Lyrical vérifiée et de la [liste officielle des messages construits](https://raw.githubusercontent.com/ros2/common_interfaces/lyrical/geometry_msgs/CMakeLists.txt). Remplacer les trois scalaires par une pose 3D n'apporterait pas de gain clair pour ces actions.
- **Trois ponts Gazebo et lancement direct du serveur.** Les raisons de transport/supervision sont documentées ; leur résolution reste confinée au launch. Conserver les tests de compatibilité plutôt que revenir au wrapper pour raccourcir le fichier.
- **Contrôleur trois phases, petits objets de données, profil de docking dérivé.** La factorisation existe déjà et reste compréhensible. Ni héritage par primitive, ni framework d'actions supplémentaire n'est justifié.
- **Navigation segmentée simple.** Elle correspond au comportement actuellement implémenté ; l'absence d'évitement est une fonctionnalité différée explicite, pas une excuse pour introduire dès maintenant Nav2 ou une costmap.
- **Enveloppes provisoires et contact inféré.** Leur honnêteté est préférable à une covariance EKF artificielle ou à un faux capteur de mur. Corriger D06 sans revendiquer une précision matérielle non mesurée.
- **Absence de paquets vides et refus du robot indisponible.** Ne pas créer localisation, stratégie, match, perception ou CAN pour compléter visuellement l'architecture.

Les tests mathématiques doivent rester majoritairement unitaires. Les changements de paramètres ROS, QoS, sessions, ordre des callbacks et défaillances de ponts exigent quelques tests d'intégration ciblés. L'effort prioritaire consiste à mieux choisir ces assertions, pas à multiplier les mocks ni à imposer Gazebo à chaque fonction.
