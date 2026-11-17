# Audit — code et architecture ROS 2

> Page d'audit vivante, mise à jour sur place lors des prochains passages. Les
> constats corrigés migrent vers les pages canoniques concernées ; l'historique
> détaillé reste dans Git. Instantané : octobre 2026, contre-vérifié point par
> point le 17 octobre 2026 (§ 2, « Contre-vérification »).

## 1. Résumé

L'architecture — contrats d'abord, cœur HAL servi une seule fois, sim-first,
ADR verrouillées — est saine et remarquablement testée. Les défauts relevés ne
sont pas des défauts de conception : ce sont surtout des **dérives et des
duplications aux coutures entre paquets**, plus quelques trous de robustesse
réels. Le risque de durabilité principal est la multiplication des sources de
vérité : loi de mouvement en deux implémentations (Python et C) aux constantes
recopiées, règles de stratégie partiellement redites hors du moteur, logique de
lease en deux copies qui ont déjà divergé, paramètres du contrat hébergés dans
le paquet de simulation.

Deux défauts critiques :

1. la navigation se verrouille **définitivement** sur un incident transitoire
   du HAL (C1) ;
2. la CI ne compile ni ne teste **jamais** les tests unitaires ni la cible du
   firmware (C2).

La suite de contrat ne vérifie pas la chaîne TF `map→odom` (C3) : trou de
couverture réel, rétrogradé en « réel » à la contre-vérification.

Au-delà de ces constats, la **direction générale** — les virages à trancher
avant le robot réel — est en § 7, et le plan de remédiation proposé en § 8.

## 2. Périmètre et méthode

- **Périmètre** : les 22 paquets ROS 2 (~25 000 lignes hors tests, ~17 000
  lignes de tests), le catalogue CAN, la suite de contrat HAL, la CI, le
  firmware `motors_g473` et les outils.
- **Méthode** : exploration systématique paquet par paquet, puis relecture
  directe du code des constats critiques et des principaux problèmes réels.
  Sauf mention contraire, les chemins cités sont relatifs à
  `software/ros2_ws/src/`.
- **Niveaux** : **critique** — peut faire perdre un match ou laisse une chaîne
  non vérifiée ; **réel** — mord en pratique ou coûte à la maintenance ;
  **mineur** — à corriger au passage.
- **Balayage mécanique** en complément de l'exploration : `ruff` (imports et
  variables morts, redéfinitions, code commenté) et `vulture` sur tout le
  workspace — rien de significatif hors accroches de frameworks (handlers Qt,
  `generate_*_description`, callbacks ROS appelés par dispatch) ; chaque
  argument de launch déclaré est utilisé ; chaque clé feuille des YAML est
  référencée par du code — y compris côté firmware pour `wheel_diameter`,
  `encoder_ticks_per_rev` et `motors_offline`, consommés par les outils de
  `motors_g473` et le codec généré ; chaque source ROS et chaque source hôte
  du firmware figure dans un CMake ; chaque action et service déclaré a ses
  clients ou serveurs, sauf `navigation/recover` (C1) et `SetLeds` (O7). La
  recherche reste textuelle : le dispatch dynamique et les accroches de
  framework sont exclus par construction.
- Un constat d'exploration a été **réfuté** en relecture et écarté : la
  divergence « d'accélération au premier pas » entre `controller.py` et
  `motion.c` n'existe pas ; `_reset_command` remet commande et horodatage à zéro
  des deux côtés (`controller.py:373-375`, `motion.c:91-96`).
- **Contre-vérification (17 octobre 2026)** : chaque constat a été relu contre
  le code. Chaque section porte désormais un *Verdict* : **confirmé**,
  **nuancé** (le défaut existe, le mécanisme ou la portée décrits étaient
  inexacts), **rétrogradé** ou **réfuté**. Bilan : C1, C2, R1, R6, R8, O1-O3,
  O5, O7, O9 confirmés ; C3 rétrogradé ; R2, R3, R4, O4, O6, O8 nuancés ; R5 et
  l'essentiel de R7 réfutés. Les points mineurs non relus sont signalés.

## 3. Défauts critiques

### C1 — La navigation se verrouille définitivement sur un incident transitoire

`navigation_node.py:569-575` : `TRANSPORT_LOST` fait basculer `_faulted`, **même
quand `_settle()` a entièrement réconcilié** (annulation acceptée, lease rendue).
Or `TRANSPORT_LOST` est levé par toute expiration d'appel (`_await`,
`:389-402` : acceptation du goal, résultat d'action, renouvellement de lease
`:438-441`). Une seule réponse de renouvellement perdue (0,5 s) condamne donc la
navigation pour toute la vie du processus : `_claim` (`:361-367`) refuse ensuite
tous les goals.

Le seul réarmement est le service `navigation/recover` (`:139`, `:798-822`) —
**sans aucun appelant dans le dépôt** (seule mention :
`docs/reference/hal-contract.md:272`). En match, chaque feuille échoue alors en
`HAL_REJECTED`, en silence. L'intention documentée est pourtant plus étroite :
ne verrouiller que si le dialogue ne peut être réconcilié
(`docs/reference/hal-contract.md:265-273`). Incohérence au passage : un timeout
de route de 90 s (`:418-419`) ne verrouille pas, une réponse perdue si.

*Verdict* : **confirmé**. Le verrou dépend du code de sortie
(`code == TRANSPORT_LOST`, `:573-574`), pas du résultat de `_settle()`. Deux
chemins de plus y mènent : un `TRANSPORT_LOST` renvoyé par le HAL lui-même
(perte de la carte, `hal_node.py:689`) et propagé tel quel (ADR-021), et
l'expiration de renouvellement `:438-441` (`transport_timeout` = 0,5 s,
`navigation.yaml:22`). La localisation, qui porte la même logique (O5), ne
verrouille pas (`start_calibration_node.py:694-716`) : les deux copies ont
divergé sur ce point précis.

*Direction* : ne verrouiller que si `_settle()` échoue ; après réconciliation
réussie, répondre `TRANSPORT_LOST` sans verrouiller ; brancher
`navigation/recover` (IHM, et/ou réarmement après une requête d'état fraîche).

*Statut* : **verrou corrigé** — seul `_settle()` en échec verrouille désormais
(`test_action_lifecycle.py`, deux tests sur `_execute`). `navigation/recover`
est appelé depuis l'écran (Outils → « Réarmer la navigation »).

### C2 — La CI ne compile ni ne teste le firmware

`.github/workflows/ros.yml` ne contient que trois jobs (`container-platforms`,
`quality`, `simulation`) ; aucun ne touche `software/firmware`. Les 22 fichiers
de tests gtest du firmware (`software/firmware/motors_g473/tests/CMakeLists.txt:25-48`,
un exécutable `core_tests`) ne compilent jamais ; la compilation croisée
arm-none-eabi et Renode ne sont jamais jouées ; `test_firmware_vcan.py:82` et
`test_transport.py:61` se sautent silencieusement sans `vcan`. Seul `lib/core`
survit, par ré-inclusion de cmake dans `galileo_sim_motors`
(`galileo_sim_motors/CMakeLists.txt:22-25`,
`software/firmware/motors_g473/cmake/motors_core.cmake:43-70`). Le firmware peut
casser `app/`, `bsp/`, la liaison croisée ou un de ses tests et la CI reste
verte ; la première compilation complète se ferait sur une machine de
développeur.

*Verdict* : **confirmé**, avec une précision de portée : `lib/core` est
compilé en CI par `galileo_sim_motors` et **exercé en comportement** par les
acceptances `hal:=firmware` (`ros.yml:92`). Restent hors CI : `core_tests`,
`app/`, `bsp/`, la liaison croisée et les tests `vcan`.

*Direction* : un job CI qui configure et compile le preset `host`, exécute
`core_tests`, et (au choix) la compilation croisée ; épingler les dépendances
externes par empreinte (voir § 6).

### C3 — La suite de contrat ne vérifie pas la chaîne TF `map→odom` (rétrogradé : réel)

`galileo_hal_contract_tests/galileo_hal_contract_tests/contract.py:143-144`
déclare `odom_pose` et `map_from_odom`, remplis par les callbacks (`:185-189`,
`:191-201`) — et jamais lus. Seul `LocalizationState.map_from_odom` est
consommé (`:623-647`), qui est un champ du message, pas la sonde ; la
souscription `tf` (`:160`) n'alimente que ces attributs morts. Conséquence : un
HAL qui cesse de diffuser `map→odom` — le contrat REP-105, ADR-012 — passe la
suite, et l'`odom` publiée n'est jamais comparée à `localization/state`.

*Verdict* : **confirmé, rétrogradé en « réel »**. Les repères de `odom` sont
bien vérifiés (`odom_frames_valid`, `contract.py:181-184,283-287`) ; seules les
**valeurs** (TF `map→odom`, pose `odom`) ne le sont pas. Aucun autre test ne
lit `tf`. C'est un trou de couverture d'une chaîne implémentée, pas un défaut
qui fait perdre un match.

*Direction* : soit vérifier que le TF `map→odom` existe et concorde avec
`LocalizationState` (et que `odom` concorde avec la pose publiée), soit
supprimer la sonde morte.

*Statut* : **corrigé** — `_check_rep105_chain` vérifie au départ, robot
arrêté, que le TF `map→odom` concorde avec `LocalizationState.map_from_odom`
et que `map→odom ∘ odom` redonne la pose publiée.

## 4. Problèmes réels

### R1 — Reset de l'IHM en course : la séquence peut survivre au reset

`operator_node.py:365-383` : `reset()` annule puis lance un fil. Or
`cancel_sequence` (`:523-528`) n'annule que si `self._goal` est renseigné, et
`_goal` n'est posé **qu'à l'acceptation** du goal (`:539-547`). Un reset juste
après un départ (phase `SENDING`) n'annule donc rien : la séquence s'exécute
jusqu'au bout (le robot fait ce que l'opérateur a voulu arrêter), puis se fait
téléporter. Si elle dure plus de `RESET_TIMEOUT` (10 s), `_finish_reset` rend
les armes sans rien nettoyer (`:370-380`) ; l'écran et le robot restent en
place. Des appuis répétés lancent des fils concurrents qui courent vers
`_place_robot` (`:385-393`, appelé hors exécuteur).

*Verdict* : **confirmé**, portée précisée : les séquences ne se jouent qu'en
`PREPARING` (`strategy_node.cpp:443-446`), jamais en match ; l'arrêt d'urgence
reste disponible. `operator_node.py` n'a aucun test (seuls l'écran et le modèle
d'écran en ont).

*Statut* : **corrigé** — une annulation demandée avant l'acceptation est
appliquée dès l'acceptation, et un seul reset tourne à la fois
(`test_operator_node.py`, premiers tests du nœud).

### R2 — Conflits de pierres parallèles validés partout puis mal vécus

`conflicting_resources` (`galileo_strategy/src/leaves.cpp:563-593`) ne connaît
que `MotionLeaf` (« motion ») et `MoveActuator` ; `StoneLeaf` ne déclare aucune
ressource. L'éditeur (`galileo_strategy_editor/galileo_strategy_editor/sequences.py:395-406`)
vérifie déplacements, contact isolé et actionneur double — pas les pierres. Au
runtime, toutes les opérations de pierres partagent la ressource `"game"`
(`galileo_strategy/src/strategy_node.cpp:302`). Une séquence écrite en
parallèle passe le chargement et se dégrade en match.

*Verdict* : **nuancé**. Le mécanisme décrit à l'origine (« la deuxième est mise
en file, la troisième refusée ») est inexact : `Operations::start`
(`operations.cpp:142-147`) ne met en file que derrière une opération **en cours
d'arrêt** (préemption). Deux feuilles de pierres en parallèle : la deuxième est
**refusée immédiatement** (`nullptr` → `kRefused`, `leaves.cpp:241-243`). Le
trou de validation est réel ; l'usage (deux enregistrements de pierres en
parallèle) est peu probable dans un arbre réaliste.

*Statut* : **corrigé** — `conflicting_resources` attribue `"game"` à
`StoneLeaf` ; le chargement refuse deux feuilles de pierres en parallèle,
l'éditeur l'hérite par `--validate-only`. Aucun thème existant n'en avait.

### R3 — Quarantaine d'une ressource : voulue, mais muette et parfois sans issue (nuancé)

`ActionRun::poll` (`operations.cpp:119-122`) pose `kFault` sans `settled_` : le
canal reste occupé et tout `start` ultérieur renvoie `nullptr` (`:135-154`).
Les feuilles rapportent `kRefused` sans jamais nommer la cause réelle ; rien
n'est journalisé à l'expiration (seuls les résultats terminaux le sont,
`strategy_node.cpp:373-375`). Pire : un goal jamais accepté, ou dont l'envoi
lève (`strategy_node.cpp:378`), ne peut plus recevoir d'annulation — la
quarantaine est alors **définitive pour la session**. Le test de transport ne
couvre que le cas favorable (`test/test_action_transport.py:166-189`).

*Verdict* : **nuancé**. La quarantaine est **voulue et testée**
(`test/test_operations.cpp:103-121`,
`LostStopFailsWithinBudgetAndQuarantinesTheResource`) : on ne renvoie pas de
mouvement tant que l'arrêt du précédent n'est pas confirmé. Elle se lève dès
qu'un résultat tardif arrive ; une acceptation tardive est annulée
(`operations.cpp:42-53`). La première feuille rapporte `fault` ; seules les
suivantes rapportent `refused`. En préparation, `run_sequence` refuse avec un
message explicite (`strategy_node.cpp:447-449`). Défauts résiduels réels : un
envoi qui lève ou une réponse d'acceptation qui n'arrive **jamais** rend la
quarantaine définitive, et rien n'est journalisé quand elle commence.

*Statut* : **journalisation corrigée** — `Operations::poll` rend les
ressources qui entrent en quarantaine, et le nœud l'écrit une fois en erreur.
La quarantaine sur un envoi qui lève reste **voulue** : elle est testée
(`TransportExceptionsAreBoundedAndDoNotReleaseUnknownGoals`), car on ne sait
pas si le goal est parti.

### R4 — `galileo_game` peut mourir sans que rien ne le signale (nuancé)

La navigation remplace ses obstacles à chaque message (`navigation_node.py:203-204`)
sans budget d'âge — contrairement à la pose, au statut HAL, au scan. `game`
n'est pas dans la liste `critical` du bringup
(`galileo_sim_bringup/launch/robot.launch.py:704-726`) : s'il meurt, rien ne le
signale et la table gelée continue de router. `MoveStones.srv` n'a ni
identifiant de requête ni révision attendue : un renvoi (séquence relancée,
réponse perdue) compte double. Enfin, `elements.*` vide est accepté
(`game_node.py:36-56`) et désactive silencieusement l'évitement des pierres
(ADR-041).

*Verdict* : **nuancé**. `game/state` est **latché et publié sur changement**
seulement (`game_node.py:90-128`) : un budget d'âge n'a pas de sens sans
battement de cœur, et la navigation s'y abonne en latché
(`navigation_node.py:145`). Le défaut réel est la **vivacité** : `game` absent
de la liste `critical`. Le double comptage suppose un renvoi : la stratégie ne
renvoie jamais un enregistrement (`strategy_node.cpp:307`) ; seul un arbre qui
réessaie après une réponse perdue compterait double. Liste d'éléments vide :
configuration fautive, mineur.

*Statut* : **corrigé** — `game` est critique dans le bringup simulation, et
`load_elements` refuse une table sans élément. Le double comptage reste ouvert.

### R5 — `_superseded` : garde correcte (réfuté)

*Verdict* : **réfuté — ne pas supprimer ce champ.** Le constat d'origine
(« garde inversée, affectation no-op ») est faux. `before` est capturé à la
révision N avant l'accostage (`start_calibration_node.py:472`) ; la correction
d'accostage fait passer la révision à N+1, et `_on_localization` garde alors
dans `_superseded` le **dernier état à la révision N** (`:236-239`). Dans ce
cas nominal, la condition est vraie et l'affectation **n'est pas un no-op** :
l'enveloppe croît avec le chemin parcouru à révision constante
(`galileo_hal_sim/uncertainty.py`, croissance `per_metre * path`), si bien que
le dernier état avant correction porte l'enveloppe et la pose **au moment du
contact** — celles contre lesquelles le contact doit être jugé. Revenir à
`before` resserrerait l'enveloppe et ferait rejeter à tort des contacts
cohérents. Le seul cas où la garde retombe sur `before` (une autre correction
entre la capture et le contact) ne peut pas survenir sous la lease de la
séquence.

Reste un vrai manque : aucun test ne couvre ce chemin. *Statut* : **couvert**
par `test_docking_envelope.py`.

### R6 — `declare_pose` CAN bloque l'exécuteur (borné, assumé)

`MotorBoard.declare` (`galileo_hal_can/galileo_hal_can/board.py:559-593`)
attend jusqu'à `attempts × reply_timeout` (150 ms par défaut) sur une
condition ; `CanBackend.declare_pose` (`backend.py:304-312`) est appelé de
façon synchrone depuis une coroutine d'action, sur l'`EventsExecutor`
mono-thread (`galileo_hal_core/galileo_hal_core/runtime.py:34-37`) : pendant
l'attente, ni odométrie, ni e-stop, ni renouvellement de lease. Le commentaire
du backend l'assume (« the robot stands still meanwhile ») ; à revoir le jour
où la déclaration pourra tomber en mouvement.

*Verdict* : **confirmé** (`reply_timeout: 0.05`, `attempts: 3`), impact faible
tant que la déclaration ne sert qu'à `InitializePose` à l'arrêt ; l'arrêt
d'urgence matériel reste primaire.

### R7 — Renouvellement de permis `match` sur un statut gelé (réfuté pour l'essentiel)

`match._send_permit` (`galileo_match/galileo_match/match_node.py:158-172`) lit
`self._status` sans contrôle de fraîcheur — alors que `_observations` (`:125`)
vérifie `STATUS_MAX_AGE` (0,5 s, dupliqué de `perception_node.py:47`). Un
`hal/status` figé continue donc de renouveler un permis lié à une session
périmée. De plus, perception comme match appellent `SetMotionPermit` sans lire
la réponse (`call_async` sans callback) : un refus de renouvellement reste
invisible tant que la subvention précédente court.

*Verdict* : **réfuté pour l'essentiel, rétrogradé en mineur.** `_send_permit`
ne lit dans le statut que `session_id` ; ce qu'il accorde
(`self._cycle.motion_allowed`) découle des observations **fraîches**
(`_observations`, `:125`). Le HAL juge la session : un permis pour une session
périmée est refusé par lui, et un HAL mort n'a plus de service prêt. Reste
seulement l'observabilité : la réponse n'est pas lue, et
`STATUS_MAX_AGE`/`_to_time` sont dupliqués (§ 6).

### R8 — Une forme valide au schéma fait planter le chargement

`field.schema.json` autorise `polygon` pour toute `team_zones` (`:248-334`) ;
`_shape_value` (`galileo_config/galileo_config/configuration.py:56-61`) suppose
un cercle ou un rectangle et lit `.center/.yaw/.size`. Une zone `wall` ou
`tower` polygonale — légale — lève donc un `AttributeError` au lieu d'un refus
propre, dans `game_parameters()` (`configuration.py:395-411`), appelé au
bringup (`robot.launch.py:594`). Au passage, toute forme non cercle est
étiquetée `'rectangle'` (`configuration.py:408-409`).

*Verdict* : **confirmé, latent** : le schéma accepte `polygon` pour les rôles
`wall` et `tower` (`field.schema.json:235-241,320`) ; `Polygon` n'a ni
`center` ni `size` (`field_map.py:61`). `galileo_game` ne connaît de toute
façon que cercle et rectangle (`game_node.py:47-53`).

*Statut* : **corrigé** — `load_field_map` refuse une carrière, une tour ou un
mur polygonal avec un message clair ; `STONE_HOLDERS` vit désormais dans
`field_map.py` (source unique, réimportée par `configuration.py`).

## 5. Sur-ingénierie et duplication

### O1 — La loi de mouvement existe en deux implémentations aux constantes recopiées

`controller.py` (simulation) et `motion.c` (firmware) implémentent la loi ; les
constantes de `motion.c:8-25` recopient **littéralement** celles de
`hal_sim.yaml:13-25, 51-55` sans aucun test ni génération ne liant les deux —
alors que l'ADR-052 promet « même loi sim et firmware ». Divergence vérifiée :
le firmware borne la vitesse de freinage **par le bas** (`motion.c:218,286`,
plancher SERVO42D 1 rpm), le simulateur non (`controller.py:246-251,312-317`) ;
sim et réel arrivent différemment sur les derniers millimètres de chaque
mouvement. Chaque réglage se décide deux fois et peut être oublié une fois.

*Verdict* : **confirmé**, décompte corrigé : `motion.py` de l'éditeur n'est pas
une troisième copie de la loi mais un **estimateur de durée** optimiste pour la
frise ; il lit ses limites dans `hal_sim.yaml` — donc dans la copie simulation,
pas dans celle du firmware.

### O2 — Deux piles de simulation complètes pour la carte moteurs

`SimBackend` réimplémente côté Pi ce que le firmware possède désormais : loi de
mouvement, odométrie qui dérive, enveloppe d'erreur
(`galileo_hal_sim/galileo_hal_sim/uncertainty.py:109-118`), verdict d'accostage,
déclaration de pose. Or l'ADR-054 (`hal:=firmware`) fait tourner le **vrai**
`lib/core` dans Gazebo : la pile Python n'a plus de contrepartie à laquelle
être confrontée, et `hal:=sim` reste pourtant le défaut. **Question de
conception à trancher explicitement (ADR) avant tout code** : soit `hal:=firmware`
devient le chemin de référence et la pile mouvement/odométrie de `SimBackend`
est gelée ou retirée, soit on la conserve et on l'épingle par des vecteurs de
test partagés avec `motion.c`.

*Verdict* : **confirmé** ; le défaut `hal:=sim` est un choix explicite de
l'ADR-054, donc une décision en attente plutôt qu'un oubli. Elle conditionne
O1 et O3 : à trancher **avant** la phase B (§ 8).

### O3 — Les paramètres du contrat vivent dans le paquet de simulation

`hal_core` déclare ses entrées (`hal_core/configuration.py:37-44`) mais n'a
aucun YAML ; les valeurs n'existent que sous `/**/hal_sim` dans
`hal_sim.yaml:8-64`, et `robot.launch.py:162-175` (`_contract_parameters`) les
extrait à la main pour le chemin CAN, verrouillé par un test
(`galileo_sim_bringup/test/test_sim_assets.py:279-290`). Régler le HAL du
**vrai** robot à l'endroit évident ne fait donc rien ; `galileo_robot_bringup`
n'a aucun chemin propre vers ces valeurs.

*Verdict* : **confirmé**, transitoire assumé : le commentaire de
`_contract_parameters` (`robot.launch.py:164-165`) dit que ces valeurs restent
au HAL simulé « jusqu'au départ de sa partie mouvement (ADR-054) » ; le
bringup robot n'est encore qu'un échec honnête.

### O4 — Des règles de stratégie redites hors du moteur (nuancé)

1. diagnostics rapides de l'éditeur (`galileo_strategy_editor/galileo_strategy_editor/theme.py:538-579`,
   `sequences.py:343-433`) ;
2. contrôle de sauvegarde par le moteur (`validation.py:29-76`) ;
3. `galileo_config.strategy_parameters` (`galileo_config/galileo_config/configuration.py:453-517`) ;
4. règles réimplémentées dans les tests (`galileo_strategy/test/test_themes.py:25-80`).

Chaque nouvelle règle doit être portée deux à quatre fois, en deux langages,
sans rien qui impose aux copies de rester d'accord.

*Verdict* : **nuancé, surestimé**. Le point 2 n'est pas une copie :
`validation.py` lance le moteur lui-même (`strategy --validate-only`) —
c'est déjà la source unique que préconise T4. Le point 3 est le chargeur des
lieux (`points.yaml`), pas une règle d'arbre. Les vraies redites sont les
diagnostics rapides de l'éditeur et une partie de `test_themes.py` (drapeaux,
cibles), qui le dit (« say so before a build »). R2 n'est pas une preuve de
divergence : la règle manque **au moteur** lui-même, donc partout.

### O5 — La logique de lease et de transaction de pose est dupliquée

Navigation et localisation implémentent séparément le même protocole
`/motion/lease`, le même suivi de fraîcheur de pose et le même décodage de
verdicts (~200 lignes : `navigation_node.py:222-265,373-479,523-539,772-796`
contre `start_calibration_node.py:223-265,508-592,676-691`), et les cadences
sont recopiées dans deux YAML (`navigation.yaml:21-23`,
`start_calibration.yaml:33-35`, valeurs identiques). Elles ont **déjà**
divergé : la navigation exige la révision de correction sur toute la route
(`:425-428`), la localisation ne peut vérifier que la session (`:516-518`).
Conventions : « Pas de doublon de logique. »

S'y ajoutent trois petits duplicats de la même famille : le motif « timer de
0,2 s puis publication des serveurs » (`_advertise_when_ready`, copié dans
`galileo_hal_core`, `galileo_localization` et `galileo_navigation` —
`hal_node.py:307`, `start_calibration_node.py:267`, `navigation_node.py:267`),
le callback `_accept_cancel` identique dans les trois mêmes paquets, et la
déclaration de paramètres en lecture seule (`_declare_parameters`) dont la
liste codée en dur côté navigation (`navigation_node.py:157-161`) diverge déjà
du `FLOAT_PARAMETERS` côté localisation (`start_calibration_node.py:142`).

*Verdict* : **confirmé** : `_snapshot`, `_freshness` et `_advertise_when_ready`
sont aux **mêmes lignes** dans les deux fichiers (`:243`, `:251`, `:267`) ;
cadences identiques dans les deux YAML. Nouvelle divergence relevée : la
navigation verrouille après une réconciliation échouée (C1), la localisation
non.

### O6 — `robot.launch.py` (927 lignes) est un quatrième chargeur de configuration

Il lit les YAML d'autres paquets par clés codées en dur (`:149-184`), aligne 24
blocs `Node(...)` presque identiques, et choisit `startup` en trois branches
(`:802-836`) : avec `hal:=firmware lidar:=rendered`, la garde de warm-up
remplace celle du spawn, la correction reposant sur un fait implicite
(« aucun scan ne peut exister avant le spawn »). `world_name` littéral (`:455`)
alors que le monde est généré.

*Verdict* : **nuancé**. Le remplacement n'est pas silencieux : la branche
firmware est explicitement `if firmware and not lidar` ; seul le fait implicite
mérite un commentaire ou un test. Les « bornes de placement littérales »
(`:268-273`) sont les bornes d'un départ exact (0,01) ou inconnu (diagonale,
π), pas une copie de l'enveloppe : retiré.

### O7 — Surface publique sans consommateur

- `perception/obstacles` est publié à chaque scan (`perception_node.py:208-214`,
  groupement quadratique) et son seul abonné est un test
  (`galileo_sim_bringup/test/test_perception.py:78`) — travail mort au rythme
  du LiDAR ;
- `SetLeds.srv` est dans les interfaces (`galileo_interfaces/CMakeLists.txt:33`)
  sans serveur, avec un `uint8 pattern` sans constantes : des nombres magiques
  en perspective ;
- `MotionLease.Response.remaining` produit (`hal_node.py:773`) et lu nulle part ;
- `HalStatus.load` (`galileo_interfaces/msg/HalStatus.msg:21`) duplique
  `LoadState.state`, et les consommateurs se répartissent entre les deux
  (`galileo_hal_core/galileo_hal_core/actuator_node.py:219` contre la
  navigation) ;
- la feuille `IsSide` (`leaves.cpp:404`) n'est utilisée par aucun thème et
  n'est pas authorable dans l'éditeur (`sequences.py:43`) ;
- tout le feedback de `NavigateTo` et `ApproachWall` (`waypoint_index`,
  `waypoint_count`, `waypoint`, `wall`) est rempli
  (`navigation_node.py:641-642`) et lu par personne : surface morte, ou
  affichage promis jamais câblé.

*Verdict* : **confirmé**, sauf le codec `i32` (`catalog.py:53`), retiré de la
liste : c'est une entrée de la table des types entiers, pas une surface
publique. `IsSide` est seulement **réservé** comme nom dans l'éditeur
(`sequences.py:43`), et n'est utilisé que par ses tests.

### O8 — Éditeur : objet-dieu, publication dans l'install d'autrui

`editor_window.py` (1731 lignes) mêle modèle, vues, undo, dialogues, validation
et publication. `_publish_installed` (`:746-770`) écrit dans l'arbre
**installé** d'un autre paquet en devinant la disposition du workspace
(`:736-744`) ; le garde `samefile` couvre `--symlink-install`, mais seuls
`sequences/` sont nettoyés (les fichiers périmés restent), et l'appel depuis
`save()` (`:711`) n'est pas gardé : une `OSError` devient une trace Qt non
capturée avec `_dirty` resté vrai. `dump_points` (`theme.py:196-216`)
réécrit un fichier canonique : les commentaires et la mise en forme d'un
`points.yaml` écrit à la main disparaissent sans avertissement.

*Verdict* : **nuancé**. Pas de perte de **clés** inconnues :
`points.schema.json` interdit les propriétés additionnelles, un fichier valide
n'en a pas ; seuls commentaires et forme se perdent. Les fichiers périmés hors
`sequences/` sont improbables (un thème n'a que `points.yaml` et `tree.xml` à
sa racine). L'`OSError` non capturée et l'objet-dieu (1731 lignes) sont
confirmés.

### O9 — Économie de la CI

Le cache buildx est écrit (`ros.yml:37-38`) mais jamais consommé par les six
autres constructions d'image (`:52`, `:99`). Les budgets de timeout des
acceptances (`galileo_sim_bringup/CMakeLists.txt:24-26`) totalisent 4320 s
(+180 s firmware_slow) contre 45 min de job (`ros.yml:94`), exécutés
séquentiellement (`colcon test` sans `-j`, `:120-121`) : un ralentissement se
termine en job tué sans verdict utile. La construction d'image arm64 sous QEMU
(`:29-30`) recouvre ce que les runners natifs arm font déjà (`:45`, `:89`).

*Verdict* : **confirmé** ; les 4320 s sont la somme des **plafonds** des 11
acceptances d'un job (chaque job ne joue qu'un des deux chemins HAL), pas une
durée typique — le risque est un job tué sans verdict sur un runner lent.

## 6. Points mineurs

*Contre-vérification* : confirmés à la relecture — assertions nues, croissance
de `_retired_sessions` (une entrée par session HAL : négligeable),
commentaires périmés, `STEP_COLOURS`, `MapSource.basis`, branches
`gripper is None`, double prédicat d'accostage (`<` contre `<=`), absence de
test de `operator_node.py`. Non relus : attribution `_expiry_cause`,
covariance, types miroirs, IHM `_notify`/`_jog_target`, regex de l'éditeur.
Corrigés : firmware, perception, `game` (ci-dessous).

- **Assertions nues dans des chemins d'exécution** :
  `navigation_node.py:614,656,693` — disparaissent sous `python -O` et
  deviennent des `INTERNAL_ERROR` opaques.
- **Croissance non bornée** : `watchdog_node.py:55,100-102`
  (`_retired_sessions` ne se vide jamais) ; sur des heures de CI/dev.
- **Attribution d'échec fragile** : `_expiry_cause`/`_grant_bound`
  (`hal_node.py:681-691,756-757`) peuvent attribuer à un mouvement un motif
  resté du précédent ; `MotionState.interrupted` (`motion_state.py:62-67`)
  recalcule des comparaisons de générations déjà faites
  (`hal_node.py:619-630`).
- **Covariance dispersée** : les backends la construisent à la main
  (`uncertainty.py:109-118`, `board.py:53,358-362`) et le cœur **remplace** le
  bloc twist par des littéraux (`hal_node.py:260-264`) — accumulation de
  constantes au même endroit pour deux moitiés du même message.
- **Perception** : le contrôle non-négatif de démarrage couvre toute la pose
  de montage du LiDAR (`lidar.x`, `lidar.y`, `lidar.yaw` ;
  `perception_node.py:49-63,81-85`) — un LiDAR monté en arrière, à droite ou
  tourné dans le sens horaire ferait refuser le nœud. Latent : le montage
  actuel est centré (`robot.yaml`, `x: 0.0`, `y: 0.0`).
- **`game`** : `int(columns['stones'][index])` (`game_node.py:55`) — sans
  objet en pratique : les comptes viennent d'un `Counter` (entiers).
- **Types miroirs** : `guard.Body`/`body_of` (`galileo_perception/galileo_perception/guard.py:27-41`,
  un appelant `perception_node.py:162`) redéclarent `Footprint` ;
  `planner.RouteConfig` (`planner.py:26-48`) enveloppe deux flottants lus une
  fois.
- **Firmware** : googletest et le HAL STM32 sont tirés par **tags de version
  exacts** (`v1.15.2`, `v1.2.7`… ; `tests/CMakeLists.txt:5-8`,
  `cmake/stm32cube.cmake:12-23`) mais sans empreinte de commit : un tag
  déplacé en amont passerait inaperçu. *Corrigé* : archives épinglées par
  SHA-256 (item 13). Le chemin relatif de
  `motors_core.cmake:19-21,38-42` vers `galileo_config` et
  `galileo_can_catalog` n'est **pas** un défaut : c'est le même monorepo,
  et ce sont des variables de cache surchargeables (constat d'origine
  retiré).
- **Commentaires périmés** : `MotionOutcome.msg:16-17` dit `PREEMPTED` réservé
  « Phase 3 » alors que `hal_node.py:635` l'émet ; `software/tools/run_docker.sh:4`
  pointe vers `docs/status.md`, qui n'existe pas.
- **IHM** : `_notify` (`operator_node.py:403-405`) écrit tout refus dans
  `SequenceState.notice`, y compris un refus de match sur la page de
  calibration ; `_jog_target` (`operator_window.py:471,774-775,812,822-827`)
  survit à un changement de session ; règle d'étape suivante calculée dans le
  widget (`operator_window.py:679`) au lieu de `ScreenView`.
- **Code mort** : `STEP_COLOURS` (`galileo_hmi/galileo_hmi/theme.py:46`) ;
  `MapSource.basis`/`object_dimensions_source` lus par les tests seuls
  (`field_map.py:122`) ; branches `gripper is None` inatteignables via
  `load_project_config` (`robot.schema.json:27` rend `gripper` requis).
- **Validation dupliquée** : l'intervalle d'accostage est vérifié avec deux
  prédicats différents (`configuration.py:924-927` contre
  `docking.py:51-57`) — un intervalle de largeur nulle passe l'un et pas
  l'autre. `_to_time`, `STATUS_MAX_AGE` et le contrôle de permis sont dupliqués
  entre perception et match (R7).
- **Permis non lus** (ex-R7) : perception et match appellent
  `SetMotionPermit` sans lire la réponse ; un refus reste invisible.
- ~~**`_superseded` non testé** (ex-R5)~~ : couvert par
  `test_docking_envelope.py`.
- **Couplages de test** : l'éditeur parse ses propres messages d'erreur par
  regex (`editor_window.py:1389-1392,1606,1664-1670`), sans test sur le chemin
  séquence ; `operator_node.py` (583 lignes, R1 compris) n'a aucun test.

## 7. Direction générale

La direction globale est la bonne : sim-first avec le firmware réel dans la
boucle, catalogue CAN unique, contrat HAL servi une fois. Les sept points
ci-dessous ne sont pas des erreurs de conception mais des virages à trancher
maintenant, car ils deviennent beaucoup plus chers une fois la carte branchée.
Ils recoupent les constats détaillés (critiques, réels, sur-ingénierie) et
sont repris en phase E du plan proposé (§ 8).

### T1 — Deux piles de mouvement entretenues, la fausse est le défaut

`hal:=sim` reste le défaut (`galileo_sim_bringup/launch/robot.launch.py:893`) :
au quotidien et en CI, c'est la loi Python de `controller.py` qui est réglée,
pas `motion.c` — et la divergence du plancher de vitesse existe déjà (O1). Or
la loi de mouvement est ce qu'on retouchera en permanence sur le robot : faire
passer `hal:=firmware` en défaut sim dès qu'il tient (ADR), et trancher le
sort de `galileo_hal_sim` (O2), sinon deux vérités moteur pour toujours.

### T2 — Le firmware devient le chemin critique, mais reste hors CI

`lib/core`, le bus simulé et le codec généré peuvent casser sans que la CI le
voie (C2) ; le jour où le firmware tourne par défaut dans Gazebo, le trou est
béant. À traiter avant l'arrivée de la carte.

### T3 — Les paramètres du contrat vivent dans le paquet de simulation

Les valeurs hébergées dans `galileo_sim_bringup` (`robot.launch.py:162-175`,
O3) n'ont pas de chemin propre vers le bringup réel. Trivial à corriger
maintenant, pénible ensuite.

### T4 — Les coutures dupliquées font payer chaque évolution de protocole

L'évolution « le robot choisit son mur » (ADR-055) a touché six paquets en
deux langages d'un coup — configuration, interfaces, navigation, localisation,
strategy C++, éditeur (`d891ba6`) — et une évolution du protocole CAN touche
catalogue, firmware et HAL ensemble (ADR-053). À chaque fois, 2 à 4 copies
divergentes doivent rester d'accord (O1, O4, O5). Directions : session/pose
partagée entre navigation et localisation, validation de stratégie à source
unique (le moteur ; l'éditeur l'appelle), loi de mouvement portée par un seul
artefact. La validation de stratégie a déjà sa source unique (le moteur,
appelé par l'éditeur à l'enregistrement, O4) : il s'agit d'y ajouter les
règles manquantes plutôt que de les redire ailleurs.

### T5 — Le poids est dans les outils, pas dans le robot

`galileo_strategy_editor` (~4 400 lignes hors tests) et `galileo_hmi` (~2 800)
sont les deux plus gros paquets source du dépôt, devant `galileo_hal_core`
(~2 700) : près d'un tiers du code est de l'interface écran — le poste le plus
lourd à transmettre au renouvellement d'équipe et le moins critique en match.
Geler les fonctions des deux écrans, garder la sémantique côté moteur, ne pas
laisser l'éditeur devenir la cinquième implémentation (O4, O8).

### T6 — Pas de politique de temps unique

Trois référentiels d'horloge (temps simulé, monotone du Pi, millisecondes
simulées du firmware), des timeouts dispersés, une attribution d'échec déjà
fragile à la génération (`hal_node.py:681-691`, § 6), `_to_time` dupliqué :
sur le vrai bus (latences, ordonnanceur Linux), c'est le terrain classique des
bugs fantômes. Écrire une page de politique de temps et partager les helpers.

### T7 — Le vrai risque de la transition est le recalage contact

L'architecture isole bien le matériel (contrat, suite partagée, HIL prévu),
mais la carte n'a jamais été branchée : le pari sensorless du recalage
(ADR-022, ADR-053) et la dynamique des moteurs pas-à-pas ne se dé-risquent que
sur du vrai. Brancher la carte tôt — `vcan` puis bus réel — avec
`galileo_hal_contract_tests`, avant de polir stratégie et écran ; les outils
de calibration odo/gyro en sont un prérequis.

## 8. Plan de remédiation proposé

### Phase A — Sûreté et correction (sans changement de conception)

1. ~~Navigation : ne verrouiller que sur réconciliation échouée ; brancher
   `navigation/recover` sur l'IHM (C1)~~ (fait).
2. ~~IHM : rendre l'annulation effective en `SENDING`, un seul fil de reset
   (R1)~~ (fait).
3. Moteur : ~~`StoneLeaf → {"game"}` dans `conflicting_resources` ;
   quarantaine qui journalise son début (R2, R3)~~ (fait). Elle reste en
   place sans levée automatique : elle protège d'un mouvement lancé avant
   l'arrêt confirmé du précédent.
4. ~~`game` critique dans le bringup ; non-vide vérifié (R4)~~ (fait). Pas
   de budget d'âge sur un topic latché publié sur changement.
5. ~~Configuration : validation des formes par rôle (R8) ; test du chemin
   `_superseded` (ex-R5, § 6)~~ (fait).
6. ~~Suite de contrat : vérifier TF `map→odom` et cohérence `odom`/pose
   (C3)~~ (fait).

### Phase B — Sources uniques

L'item 10 conditionne les items 7 et 8 (quelle pile porte la loi et les
paramètres du contrat) : le trancher en premier.

7. ~~`galileo_hal_core/config/hal_contract.yaml` pour les timings du contrat ;
   supprimer le filtre du launch (O3)~~ (fait, ADR-057).
8. ~~Loi de mouvement : une autorité (génération depuis le YAML, sur le
   précédent du catalogue CAN, ou vecteurs de test partagés) ; corriger la
   divergence de vitesse minimale ; réutiliser côté éditeur (O1)~~ (fait,
   ADR-057 : profils dans `robot.yaml`, compilés dans le firmware et lus par
   l'éditeur ; la loi Python et sa divergence ont disparu).
9. Helper de session lease/pose partagé par navigation et localisation (O5).
10. ~~Trancher le sort de la pile mouvement/odométrie de `SimBackend` —
    **discussion ADR explicite requise** (O2, règle CLAUDE.md § 6)~~
    (fait : ADR-057, le firmware seule carte moteurs de la simulation, avec
    les items 7 et 8).
11. Découper `robot.launch.py` en sous-launches ; déplacer les lectures de
    configuration chez les propriétaires (O6).
12. Éditeur : extraire `_publish_installed` avec gestion d'erreur et purge ;
    garde de round-trip `points.yaml` ; découper `editor_window.py` (O8).

### Phase C — CI et firmware

13. ~~Job firmware : preset `host` + `core_tests` + compilation croisée ;
    épingler les dépendances externes (C2)~~ (fait : job `Firmware`, tests PC
    sous ASan/UBSan, compilation croisée et Renode dans l'image
    `.devcontainer/firmware/` ; googletest et CMSIS/HAL épinglés par SHA-256
    d'archive ; restent hors CI les tests `vcan`).
14. Consommer le cache buildx partout, retirer ou restreindre QEMU, budget de
    timeout honnête ou ctest parallèle (O9).

### Phase D — Nettoyage de la surface morte

15. Retirer ou consommer : `IsSide`, `MotionLease.remaining`, sonde TF
    morte, `perception/obstacles` (ou le documenter comme en attente), résoudre
    la duplication `HalStatus.load`/`LoadState`, `SetLeds` (constantes ou hors
    des interfaces), feedback de `NavigateTo`/`ApproachWall`, commentaires
    périmés (O7, § 6).

### Phase E — Trajectoire, avant le matériel

16. ~~Basculer `hal:=firmware` en défaut de simulation dès qu'il est stable
    (ADR) ; figer le périmètre de `galileo_hal_sim` (T1, item 10)~~ (fait,
    ADR-057 : seul chemin ; `galileo_hal_sim` réduit aux cartes sans
    firmware).
17. Geler les fonctions de l'éditeur et de l'écran ; garder la sémantique
    côté moteur (T5).
18. Page de politique de temps et helpers partagés (T6).
19. Brancher la carte moteurs tôt — `vcan` puis bus réel — avec
    `galileo_hal_contract_tests` ; outils de calibration odo/gyro (T7).

## 9. Points contrôlés sans défaut

- **Frontière HAL tenue** : aucun paquet métier ne lit `/sim/*` ni n'importe un
  autre paquet métier (vérifié sur navigation, localisation, perception,
  match, game).
- **Codes et trames exhaustifs** : tous les `MotionOutcome` sont produits et
  consommés quelque part ; toutes les trames du catalogue sont encodées et
  décodées des deux côtés ; listes d'interfaces cohérentes avec le disque.
- **Pas de TODO/FIXME** dans les paquets métier.
- **Balayage mécanique propre** : `ruff` (imports et variables morts,
  redéfinitions, code commenté) et `vulture` ne remontent rien hors accroches
  de frameworks ; aucun argument de launch inutilisé ; aucune clé feuille de
  YAML orpheline ; chaque source référencée par un CMake (les fichiers hôte du
  firmware via `cmake/motors_core.cmake`) ; aucune fonction libre morte dans
  `galileo_strategy` (§ 2).
- **Parité sim/firmware du contrôleur** sur la remise à zéro des commandes
  (constat inverse écarté, § 2).
- **Séparation IHM** : logique d'écran pure, testée sans Qt ; arrêt de l'écran
  sans effet sur le reste.
- **Garde-fous du moteur BT** : halt des enfants, drapeaux lus-sans-écriture
  refusés, ressources parallèles de mouvement et d'actionneurs couvertes par
  les tests existants (pas les pierres, R2) ; quarantaine d'une ressource à
  l'arrêt non confirmé testée (`test_operations.cpp:103-121`).
- **Garde `_superseded` de la localisation** : correcte (R5 réfuté).
- **Validation de stratégie à l'enregistrement** : l'éditeur appelle le moteur
  (`validation.py`, `--validate-only`).
