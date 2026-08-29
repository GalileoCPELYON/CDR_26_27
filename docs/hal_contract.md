# Contrat HAL — fondation v0.1

Ce contrat est la frontière remplaçable entre les couches ROS 2 et le backend
actif. Le POC implémente `sim`; le futur backend `can` devra exposer exactement
les mêmes noms, types et comportements observables.

Les topics `/sim/*` ne font pas partie du contrat public.

## Actions disponibles

### `/motion/go_to_pose` — `GoToPose.action`

Déplacement en repère `map`, en trois phases : rotation initiale, translation
avec maintien de cap, rotation finale.

```text
# Goal
galileo_interfaces/Pose2D target
---
galileo_interfaces/MotionOutcome outcome
---
uint8 phase
float32 distance_remaining
float32 angle_remaining
```

### `/motion/rotate` — `Rotate.action`

Angle relatif au cap courant. Le contrôleur emprunte le chemin court modulo
`2*pi`.

```text
float32 angle
---
galileo_interfaces/MotionOutcome outcome
---
float32 angle_remaining
```

### `/motion/translate` — `Translate.action`

Distance signée le long du cap capturé au démarrage : positive en marche avant,
négative en marche arrière. Le robot ne se retourne pas pour une valeur négative.

```text
float32 distance
---
galileo_interfaces/MotionOutcome outcome
---
float32 distance_remaining
```

### `/motion/recalibrate` — `Recalibrate.action`

Recalage par contact mur. Le goal ne porte que le **bord visé** (ADR-018) ; le
backend oriente le robot face au mur, accoste jusqu'au contact et corrige la
pose table.

```text
# Goal
uint8 WALL_NORTH=0
uint8 WALL_SOUTH=1
uint8 WALL_EAST=2
uint8 WALL_WEST=3
uint8 wall
---
galileo_interfaces/MotionOutcome outcome
---
uint8 phase
float32 distance_remaining
float32 angle_remaining
```

Ce qu'un contact établit, et **seulement** cela (ADR-020) :

| Grandeur | Après contact |
|---|---|
| Coordonnée **normale** au mur | `bord ± bumper_offset`, exacte |
| **Cap** | Normale sortante du bord visé |
| Coordonnée **tangentielle** | **Inchangée** : le mur n'en dit rien |

`bumper_offset` est la distance du point de référence du robot à sa face de
contact ; elle vit dans `robot.yaml` et n'est répétée nulle part. L'intérieur de
la table est exactement `[0, length_x] × [0, width_y]` : les bordures du monde
Gazebo sont posées **à l'extérieur**, donc la face interne d'un mur coïncide
avec la limite de `field.yaml`.

Borner les deux axes demande **deux murs perpendiculaires**. Entre deux
accostages, l'appelant doit reculer : le rayon circonscrit de l'empreinte
dépasse la face de contact, donc un robot resté au mur ne peut pas pivoter sans
le racler.

La correction est écrite **entièrement dans `map → odom`**. `/odom` et
`odom → base_footprint` restent continus : c'est ce qui permet de mesurer, avec
un même échantillon d'odométrie, l'erreur avant et après correction.

Résultats propres à cette action :

- `SUCCEEDED` : contact atteint, pose corrigée et **publiée** avant le retour du
  résultat ;
- `NO_CONTACT` : l'accostage a parcouru tout son budget sans rien toucher. La
  pose **n'a pas** été corrigée. Distinct de `BLOCKED`, qui signale au contraire
  un arrêt de progression.

Rejets propres à cette action : constante de bord inconnue, et **mur plus loin
que le budget d'accostage du backend**. Une poussée à l'aveugle sur toute la
table n'est pas une capacité du contrat.

Un seul mouvement peut être actif. Un second goal est rejeté. Les valeurs non
finies, les cibles hors limites et les goals reçus sans odométrie fraîche sont
également rejetés.

`MotionOutcome` distingue `SUCCEEDED`, `CANCELED`, `BLOCKED`, `TIMEOUT`,
`ESTOPPED`, `ODOM_STALE`, `INTERNAL_ERROR`, `PREEMPTED` et `NO_CONTACT`. Le
statut ROS de l'action reste cohérent : succès, annulation ou abort. Les résultats ne dupliquent ni booléen
`success`, ni pose/erreur finale : la pose publique et les feedbacks restent les
autorités pour ces données.

## Interfaces réservées mais non servies

- `SetActuator.srv` et `SetLeds.srv` restent générés pour la Phase 5 ; aucun
  service POC ne prétend piloter du matériel absent.
- `MotionOutcome.PREEMPTED` est réservé à l'autorité de préemption de
  `galileo_perception` (Phase 3). Aucun backend ne l'émet aujourd'hui. Il existe
  dès maintenant pour que la stratégie puisse distinguer « j'ai annulé » d'« un
  adversaire m'a coupé la route » sans qu'un canal parallèle soit inventé plus
  tard hors du contrat.

## Arrêt logiciel

`/emergency_stop` utilise `EmergencyStop.srv` (`engage -> active`). L'état est
latched dans le HAL :

- `engage=true` stoppe et abort le mouvement actif ;
- tout nouveau goal est rejeté tant que l'état reste actif ;
- `engage=false` réarme sans reprendre le goal interrompu, et **acquitte un
  défaut interne latché** (voir `FAULT` ci-dessous).

`/emergency_stop/active` (`std_msgs/Bool`) diffuse l'état avec QoS reliable,
transient-local, profondeur 1. Cet arrêt logiciel complète mais ne remplace jamais
l'arrêt matériel futur.

## Pose publique

| Topic / TF | Type | Autorité | Sémantique |
|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | HAL actif | Odométrie continue `odom -> base_footprint` ; peut dériver, ne saute jamais |
| `/tf` | `tf2_msgs/TFMessage` | HAL actif | `map -> odom` corrigé et `odom -> base_footprint` continu |
| `/hal/status` | `galileo_interfaces/HalStatus` | HAL actif | État, backend, fraîcheur odométrie et diagnostic courant |

Le HAL simulation intègre une estimation **dérivante** ancrée à l'origine de
`odom`. `map -> odom` porte la pose de départ configurée, puis **saute** à
chaque recalage mur réussi ; c'est le seul transform public autorisé à sauter. Le HAL CAN
publiera l'odométrie continue et la correction table produites par la carte
moteurs. Les timestamps de `/odom` proviennent de la mesure source ; la
covariance décrit l'odométrie continue, jamais la correction globale. Voir
`frames.md`.

## Disponibilité et diagnostics

Le HAL publie un état reliable, transient-local sur `/hal/status`. Il n'annonce
les serveurs d'action qu'après configuration valide et première odométrie fraîche.
Les états publics sont `INITIALIZING`, `READY`, `BUSY`, `DEGRADED`, `ESTOPPED`
et `FAULT`. `/diagnostics` expose au minimum le backend, l'âge de l'odométrie,
l'e-stop, le mouvement actif et la santé du transport sous-jacent. `odom_age`
vaut `-1` avant la première mesure valide ; aucun état public n’emploie NaN/Inf.

`FAULT` est **latché et cohérent avec l'admission des goals** : tant qu'un défaut
interne est présent, tout nouveau goal est rejeté et l'état reste `FAULT`. Le
seul acquittement est `EmergencyStop(engage=false)` ; un backend ne doit jamais
annoncer `FAULT` tout en continuant d'accepter des mouvements, ni exiger un
redémarrage de processus pour sortir de cet état.

Les QoS font partie du contrat et sont testés : état reliable/transient-local,
odométrie source best-effort et données publiques reliable. Le heartbeat privé
`/sim/cmd_vel_raw` utilise best-effort/profondeur 1 pour qu'un client DDS lent ne
puisse jamais bloquer odométrie ou e-stop ; perdre ce flux est sûr puisque le
watchdog force zéro. La sortie watchdog `/sim/cmd_vel` vers le bridge reste
reliable/profondeur 1.

## Garanties de sûreté logicielle du POC

- timeouts monotoniques totaux, jamais réinitialisés à chaque phase ;
- abort sur odométrie trop ancienne ;
- détection de blocage par fenêtre de progression ;
- zéro vitesse sur toute sortie d'action ;
- watchdog simulation indépendant, sous la frontière HAL, qui **maintient** zéro
  tant que le heartbeat manque (un seul message d'arrêt ne suffit pas : la base
  Gazebo, comme un vrai driver moteur, intègre indéfiniment sa dernière consigne).

Toutes ces échéances sont mesurées en **temps mural monotone**, jamais en temps
simulé : le contrat est neutre vis-à-vis du backend, donc la simulation doit
vieillir l'odométrie et expirer les mouvements exactement comme le fera le
backend CAN. `hal_sim` et son watchdog tournent donc volontairement avec
`use_sim_time=false`, alors que les consommateurs de temps simulé
(`robot_state_publisher`, ponts de données) le conservent.

Les valeurs sont configurées dans `galileo_hal_sim/config/hal_sim.yaml` et testées
comme partie du contrat. Le firmware réel devra offrir des garanties équivalentes
ou plus strictes.

## Répartition Pi / STM32

Le STM32G474 exécute le PID, les trois phases, l'EKF, la détection de blocage et
le watchdog moteur. `galileo_hal_can` possède uniquement validation, protocole
transactionnel, annulation, supervision et adaptation vers les interfaces ROS.
Une reconnexion ou un reboot firmware ne reprend jamais un ancien objectif.
