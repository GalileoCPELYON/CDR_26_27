# Contrat HAL — fondation v0.2

Le HAL est la frontière entre ROS 2 et les cartes. Ce contrat est servi une
seule fois par `galileo_hal_core`, au-dessus d'un backend remplaçable : `sim`
et `can` sont implémentés (ADR-034, ADR-049) ; en simulation, `can` peut servir
le contrat face au firmware de la carte moteurs dans Gazebo (ADR-054). Les fichiers
`galileo_interfaces/{action,msg,srv}` sont la référence des champs et constantes.
La v0.2 modifie les types ROS : reconstruire et redémarrer tous les participants.
Ne pas mélanger des binaires v0.1 et v0.2.

Les noms ci-dessous sont relatifs au namespace du robot. À la racine,
`motion/translate` devient `/motion/translate`. Les interfaces `sim/*` sont privées.

## Mouvement et propriété

| Action | Goal métier | Comportement |
|---|---|---|
| `motion/go_to_pose` | `target` en `map` | Rotation initiale, translation avec correction continue du cap vers la cible, rotation finale |
| `motion/rotate` | `angle` relatif | Chemin court modulo `2*pi` |
| `motion/translate` | `distance` signée | Cap capturé au départ ; une distance négative fait reculer |
| `motion/recalibrate` | `wall` | Orientation vers le bord puis accostage lent et borné |

Chaque goal porte aussi `lease_id`, et `GoToPose`, `Rotate` et `Translate`
une allure `pace` : vide pour le profil entier de la carte, sinon une allure
nommée de `robot.yaml` (`robot.paces`, ADR-062), rejetée si inconnue. Un seul
mouvement est réservé à la fois.
Un goal concurrent, non fini, hors limites, sans odométrie fraîche ou sans
permission est rejeté avant exécution. Le HAL annonce les actions après sa
première mesure valide. Un rejet ROS n'identifie pas sa cause : la navigation
rapporte `HAL_REJECTED`, jamais un obstacle inventé.

Sur la ligne droite planifiée, `NavigateTo` envoie un seul `GoToPose` : le HAL
réévalue le cap vers la cible à partir de la pose courante pendant toute la
translation. Il borne les variations des vitesses linéaire et angulaire et
freine vers la cible elle-même ; la tolérance d'arrivée dit seulement s'il y a
un mouvement à faire et si un arrêt (blocage, dépassement) compte comme une
arrivée (ADR-052). Le firmware moteur porte ces propriétés, en simulation
comme sur le robot (ADR-057) ; les nombres de son profil (`robot.motion` de
`robot.yaml`) ne sont que provisoires, à calibrer sur le châssis. Un arrêt de sûreté coupe immédiatement
la commande, sans rampe. Les futurs parcours avec changements de direction
demanderont une primitive de trajectoire continue avant d'ajouter des points
intermédiaires traversants.

`motion/lease` (`MotionLease`) réserve le HAL pour une **manœuvre complète**, y
compris les intervalles entre actions. Le client lit `session_id` dans l'état
public, acquiert un token avec `ACQUIRE`, le renouvelle avec `RENEW` et le libère
avec `RELEASE`. `QUERY` expose l'occupation courante. La durée est bornée à une
seconde et mesurée en temps monotone. Un token expiré ne peut pas être renouvelé.
Une nouvelle session HAL invalide les anciens tokens. La libération ou
l'expiration inhibe le mouvement en cours ; réacquérir ne le fait pas reprendre.

Un `lease_id` vide est accepté uniquement quand personne ne détient le HAL :
c'est le mode diagnostic direct, soumis à l'e-stop, aux permissions et aux
timeouts du backend. Les clients autonomes doivent acquérir et renouveler une
lease. Les identifiants empêchent la concurrence accidentelle ; ils ne sont pas
un mécanisme d'authentification DDS.

## Permissions indépendantes

`safety.required_permits` configure les sources obligatoires, par exemple
`[match, perception]`, la liste du bringup simulation.
Une source configurée absente, expirée ou négative interdit tout mouvement.
`motion/permit` (`SetMotionPermit`) porte la session HAL, la source, une séquence
strictement croissante, la permission et une durée maximale d'une seconde.
Un accord doit aussi porter `issued_at`, en temps **système UTC synchronisé**,
jamais en `/clock` simulée. Le transport consomme sa durée de validité : un
accord périmé ou daté dans le futur est rejeté. Une interdiction n'exige pas
cette fraîcheur pour arrêter, mais reste soumise à la session et à la séquence.

Une source conserve sa séquence à travers ses redémarrages, ou repart dans
une nouvelle session HAL ; un compteur remis à zéro ne réarme pas un ancien
accord. Toutes les sources requises doivent accorder simultanément leur permission.
Réarmer une source ne réarme ni une autre source ni l'e-stop. Une interruption
invalide la génération du mouvement : un nouvel accord n'en reprend pas la
trajectoire. Un mouvement interrompu par la source `perception`, qui retire
sa permission devant un obstacle (ADR-038), se termine `PREEMPTED` ; par toute
autre perte d'autorité, `AUTHORITY_LOST`. Un actionneur n'est pas retenu par
la seule perception. `HalStatus.inhibit_causes` expose les sources bloquantes ;
`motion_permitted` combine celles-ci, les défauts et l'e-stop. Ce champ n'est pas
une garantie de disponibilité : l'admission vérifie aussi la pose et la propriété.
Un accord ou un retrait qui change les sources bloquantes publie `hal/status`
aussitôt, sans attendre la période : les actionneurs et le match y lisent la
permission.

## Accostage par la face arrière, sur deux fins de course

L'appelant rejoint une position d'approche dans une zone configurée de
`field.yaml`, puis demande le bord. La carte tourne **le dos** au bord et recule
lentement sur la distance estimée **plus une marge** (ADR-065). Deux fins de
course, aux deux bouts du bas de la face arrière (`robot.docking.switch_y`,
`switch_z`), l'arrêtent dès qu'ils sont appuyés tous les deux ; un seul appuyé,
elle pivote autour de lui, son point tenu sur le bord, jusqu'à l'autre, dans
deux fois la fenêtre de cap. Ils commutent quand la face est à
`trigger_reach` du bord. Leviers muets, elle s'arrête sur absence de
progression mesurée par les roues libres et l'IMU : la rotation des roues
motrices qui patinent ne suffit pas.

Deux leviers appuyés prouvent un appui plat, pas qu'il s'agit du mur : le flanc
d'un adversaire en donne autant. La fenêtre où le bord doit être reste exigée,
et la localisation juge encore le contact contre l'enveloppe d'avant
(ADR-032). La configuration de zone n'est pas une mesure d'absence d'adversaire.

| Résultat d'accostage | Effet |
|---|---|
| `CONTACT_CONFIRMED` | Deux leviers appuyés dans la fenêtre normale et angulaire ; normale et cap mesurés, pose corrigée, enveloppe ramenée à ce que mesurent les leviers (`switch_tolerance`, et `switch_tolerance / switch_y` en cap) |
| `CONTACT_INFERRED` | Leviers muets, arrêt plausible dans la fenêtre ; pose nominale corrigée, incertitude conservée, leviers signalés en défaut |
| `CONTACT_UNCONFIRMED` | Appui ou arrêt trop loin de la face, cap incompatible, ou un seul levier ; aucune correction |
| `NO_CONTACT` | Tout le budget a été parcouru sans appui ni arrêt de progression ; aucune correction |
| Autre échec | Annulation, timeout, odométrie périmée, e-stop ou perte d'autorité propagés |

La face d'accostage est la face arrière (`robot.dock_offset`, déduit de
l'empreinte) ; un contact confirmé se tient `trigger_reach` plus loin du bord.
Une correction fixe la coordonnée normale au bord et le cap, dos au bord ; elle
conserve la coordonnée tangentielle. Elle est écrite entièrement dans
`map -> odom`. L'odométrie locale reste continue. Inférée, elle agrandit
l'enveloppe du déplacement de la pose nominale pour conserver toutes les
positions admises avant ; un simple blocage ne crée aucune confiance. Seul un
levier vu relâché puis appuyé pendant l'accostage compte : un fil coupé, qui se
lit appuyé, ne confirme jamais rien. `LocalizationState.contact_evidence` dit
lequel des deux a corrigé la pose. Le recalage est permis en charge : la pile
est devant.

Le profil d'accostage de la carte est explicite dans `robot.yaml`
(`robot.docking`) : approche 0,12 m/s, portée maximale 0,50 m plus marge
0,20 m, fenêtre normale 0,18 m et angulaire 0,15 rad. Ces valeurs sont
provisoires ; elles ne constituent pas une calibration du robot réel.

Pour rejoindre un coin : accoster un bord, **s'en dégager en avant
suffisamment pour libérer le rayon de rotation**, rejoindre l'approche du bord
perpendiculaire, puis accoster à nouveau. Cette séquence peut améliorer la pose nominale dans une
zone connue libre ; elle ne certifie pas une position exacte sans observation
indépendante.

Le résultat contient `session_id`, `correction_revision` et `stamp`. Le HAL
attend la publication de la révision avant de répondre. L'appelant doit ensuite
**observer cette révision dans sa propre souscription** avant de consommer la
pose : des topics DDS différents n'offrent pas un ordre global de livraison.

## Approche d'une pile sur les ToF

`Translate.sensed`, en avant seulement (ADR-066) : la carte s'arrête dès
qu'une des trois ToF du préhenseur voit la face à `robot.gripper.tof.stop_distance`,
sans pousser ; rien vu, un blocage l'arrête (`BLOCKED`), comme une approche
au contact sans capteur. Si une pile de carrière (`landmarks.*`) est droit
devant, d'aplomb, et l'axe du robot dans sa largeur, le HAL la donne comme
repère : la carte corrige alors la coordonnée qui traverse sa face, **un seul
axe, jamais le cap**, quand les trois rangées concordent et que l'écart tient
dans l'enveloppe plus `landmarks.tolerance` ; l'enveloppe de cet axe devient
au plus cette tolérance et la révision est publiée avant la réponse. Sinon,
rien n'est corrigé. Le résultat reste `SUCCEEDED` (arrêt sur les capteurs ou
distance parcourue) ou `BLOCKED`.

## Déclaration de pose

`localization/initialize` (`InitializePose`) déclare la pose table d'un robot
posé à la main, avec l'enveloppe d'erreur que l'opérateur garantit. La séquence
de départ s'en sert aussi, une fois garée, pour garantir la pose qu'elle vient
de construire sur deux bords (ADR-028). Toute la
correction est réécrite dans `map -> odom` ; l'odométrie locale reste continue.
La révision de correction est incrémentée, et le HAL ne répond qu'une fois la
pose déclarée publiée. Comme après un recalage, l'appelant observe cette
révision dans sa propre souscription avant de consommer la pose.

Une déclaration n'est pas une mesure : l'enveloppe publiée devient exactement
celle déclarée, et aucun contact n'est mémorisé (`contact_evidence` revient à
`CONTACT_NONE`). Seul le point de référence doit être sur la table : un robot
posé contre un bord est plus près que son rayon de rotation, et l'admission des
mouvements continue d'exiger ce dégagement avant de pivoter.

La déclaration est refusée pendant un mouvement, pour une pose ou une enveloppe
non finie, hors de l'aire de jeu, après un reset de source, avec une session
périmée, ou sans la lease courante (`lease_id` vide seulement si personne ne
possède le HAL). Les permissions de sécurité ne sont pas exigées : déclarer ne
déplace rien, et l'opérateur pose le robot pendant que le match l'interdit.

## Tirette

Le HAL publie l'état de la tirette sur `match_io/start_cord` (`StartCord`), à
chaque changement et au moins à 1 Hz. Le HAL CAN le lira sur la carte match
I/O ; une carte absente ou muette publie `UNKNOWN`, qui ne vaut jamais
« tirée ». En simulation, `sim/start_cord` (`SimSetStartCord`, privé) tient lieu
des mains de l'opérateur ; la tirette démarre insérée.

Au démarrage, l'enveloppe publiée autour de la pose de départ vient du
bringup (`start_pose.position_bound`, `start_pose.heading_bound`) : seul celui
qui a posé le robot peut en répondre. Une pose inconnue publie une enveloppe à
sa mesure, jamais une précision que personne ne garantit. Le HAL ne décide rien
du match : `galileo_match` interprète la tirette et retire sa permission
`match` pour figer le robot (ADR-029).

## Actionneurs

`actuators/move` (`MoveActuator`, ADR-033) déplace un actionneur déclaré dans
`robot.yaml`, vers une position nommée ou une valeur dans ses bornes. Pas de
lease : un actionneur bouge pendant que le robot roule. La permission est
celle du mouvement : refus sans permission fraîche (armé, match fini, arrêt
d'urgence), `INTERRUPTED` si elle tombe en route. En boucle fermée, `REACHED`
exige la mesure dans la tolérance, sinon `BLOCKED` au-delà d'une fois et demie
la course plus 0,5 s, l'actionneur tenu là où il est. En boucle ouverte,
`COMMANDED` dit seulement que la commande a été tenue le temps de la course.
Avec `home`, la carte référence d'abord l'actionneur sur sa butée (l'ascenseur
sur son fin de course), puis le mène à la position (ADR-071) : aucun verdict
tant que le référencement n'est pas fini, et l'échéance compte de sa fin. Refusé
pour un actionneur que sa carte ne référence pas, et par les verrous de la pince
pour le trajet jusqu'au bas de la course.
Un nouveau goal sur le même actionneur finit le précédent `PREEMPTED`. Le HAL
publie tous les actionneurs sur `actuators/state` (`ActuatorStates`, 10 Hz) :
valeur, mesurée ou seulement commandée, mouvement en cours, et `in_place` :
mesuré à sa consigne à la tolérance près, ou en boucle ouverte course finie.
Le match n'arme pas tant qu'un actionneur n'est pas en place (ADR-063) :
l'ascenseur, lu en haut de course tant qu'un premier goal ne l'a pas
référencé, ne l'est pas au démarrage (ADR-069). Sur le robot comme dans
Gazebo, `can_actuators` sert l'action depuis le firmware de la carte
actionneurs (ADR-070) ; dans Gazebo, par défaut (`firmware:=false`, ADR-075),
`sim_actuators` la sert depuis la carte émulée de `galileo_hal_sim`, qui porte
aussi le tiroir et ne référence rien.

Exception pour les pompes du préhenseur (`robot.gripper`, ADR-047 ; une par rangée, ADR-060) : elles ne
basculent qu'**à l'arrêt**. Une pompe à allumer ou couper pendant qu'un
mouvement est actif attend au plus 0,5 s que la base s'arrête, puis finit
`REFUSED`. Une pompe allumée ne répond `COMMANDED` qu'une fois que
`hal/status.load` vaut `CARRYING` (au plus 1 s, sinon `INTERRUPTED`) : ce qui
suit roule déjà avec l'encombrement et les plafonds de la charge.

Le tiroir de la pince (`gripper.drawer`, ADR-075) ne bouge, lui aussi, qu'**à
l'arrêt**, hors de toute route (même attente, puis `REFUSED`). Sorti, il dépasse
l'empreinte : le HAL **rejette tout mouvement** (`GoToPose`, `Rotate`,
`Translate`, `Recalibrate`) tant que `actuators/state` ne le rapporte pas rentré,
à sa tolérance près, et immobile ; non rapporté, il compte comme sorti.

## Charge portée

Le HAL est la seule autorité de ce que le robot occupe et de son allure
(ADR-047). Il le déduit des pompes publiées sur `actuators/state` : une rangée
commandée allumée, ou encore en mouvement (elle relâche), peut tenir une
pierre, donc le robot **porte**. Il publie `robot/load` (`LoadState`, latched,
à chaque changement) : état (`EMPTY`, `CARRYING` ; zéro `UNKNOWN` réservé),
révision, `measured` (faux tant qu'aucun vacuostat ne prouve la prise),
empreinte convexe en `base_footprint`, et plafonds `MotionLimits` (vitesses et
accélérations linéaire et angulaire, freinage compris). L'empreinte chargée et
les plafonds viennent de `galileo_config` : une pile en travers de la plaque,
jusqu'à `cup_reach` de la face, et `gripper.carrying` de `robot.yaml`. La même
empreinte part sur `robot/footprint` (`geometry_msgs/PolygonStamped`) pour
RViz ; aucun nœud Galileo ne la lit.

- Admission : une rotation n'est admise que si l'arc que balaie l'empreinte
  **courante** reste sur la table, pas son cercle entier ; un `GoToPose` est
  jugé sur sa rotation initiale, sa translation et sa rotation finale depuis
  le cap d'arrivée. L'arrivée d'un `Translate` garde le rayon entier.
  `Recalibrate` est refusé en charge : la pile, pas la plaque, toucherait le
  bord, et la pose inférée serait fausse de sa profondeur.
- Exécution : `begin(motion, limits)` reçoit le profil de la carte abaissé aux
  plafonds de la charge et à ceux de l'allure demandée (ADR-062) ; un plafond
  n'élève jamais une limite. Une charge qui
  change entre l'admission et la fin d'un mouvement le termine
  `INTERNAL_ERROR`, la base arrêtée.
- Démarrage : `READY` n'est annoncé qu'une fois les pompes entendues ; jusque-là,
  la charge inconnue compte comme portée.

## Pose publique et fraîcheur

| Interface | Sémantique |
|---|---|
| `odom` (`nav_msgs/Odometry`) | Pose locale continue et covariance indicative de cette estimation |
| TF `map -> odom -> base_footprint` | Correction globale puis odométrie continue |
| `localization/state` (`LocalizationState`) | Pose table, correction, session, révision, date source et enveloppes d'erreur dans un message cohérent |
| `hal/status` (`HalStatus`) | Backend, session, occupation, permissions, âge d'odométrie, e-stop, défaut et charge appliquée |
| `robot/load` (`LoadState`) | Charge portée, empreinte et plafonds d'allure appliqués à tout mouvement (ADR-047) |
| `match_io/start_cord` (`StartCord`) | État de la tirette ; `UNKNOWN` si la carte ne répond pas |
| `diagnostics` | Diagnostic opérationnel du HAL |

`localization/state`, `hal/status`, `robot/load`, `emergency_stop/active` et `match_io/start_cord` utilisent reliable,
transient-local, profondeur 1. Les données d'odométrie publiques sont reliable ;
la source simulation est best-effort. Une donnée latched n'est pas nécessairement
fraîche. Les consommateurs contrôlent **la date source et l'âge de réception**.

`odom`, la TF et `localization/state` partent ensemble, à `publication.period`
(`hal_contract.yaml`, 25 Hz : une estimation de la carte sur deux), distincte
de `control.period` qui cadence les mouvements (ADR-058). Elle reste plus
courte que `safety.odom_stale_timeout`, vérifié au chargement. Une correction
part à l'échéance suivante, et l'action ne répond qu'une fois sa correction
publiée.

Le HAL ignore les doublons et les mesures réordonnées avant de rafraîchir son
watchdog ou d'intégrer un incrément. Une quaternion invalide est refusée. Un
retour d'horloge source de plus de 0,5 s verrouille un défaut de session ; le
redémarrage du backend et une initialisation explicite de la pose sont requis.
Un simple réarmement d'e-stop ne peut pas transformer ce reset en pose fiable.

Les enveloppes de simulation dépendent de l'erreur d'échelle et de cap
configurée, avec marge provisoire. Elles grandissent avec le déplacement et le
temps. Les diagonales de covariance ne sont plus nulles ; les axes hors du plan
non observés ont une variance élevée. Ce sont des enveloppes indicatives, **pas
une covariance EKF calibrée**. Une future fusion probabiliste devra recevoir des
incertitudes mesurées ; les limites de précision d'une mission doivent être
vérifiées par son appelant.

## Navigation transactionnelle

`navigation/navigate_to` planifie une ligne droite, ou un détour autour des
pierres initiales de la carte (ADR-041), et délègue les mouvements au HAL.
Elle n'évite pas les adversaires : la perception arrête le robot (ADR-038).
Une cible trop proche des pierres ou sans trajet termine en `NO_ROUTE`. Le goal porte `expected_session_id`,
`min_correction_revision` et un `timeout` total monotone (0 utilise la valeur
configurée). La navigation lit `localization/state`, acquiert une lease pour
toute la route et ne possède jamais plus d'un renouvellement en attente.

Après un contact mur, si la pose actuelle est encore trop proche du mur
mémorisé pour pivoter, la navigation calcule un recul droit borné vers
l'intérieur. Elle vérifie que ce recul éloigne du mur de contact, ne rase pas
un autre bord, et reste sous `route.max_departure_length`. Elle exécute alors
`Translate` sous la même lease, attend une nouvelle pose publique avec une
marge de rotation, puis planifie les waypoints depuis cette pose. Le mur
mémorisé n'est qu'un indice : aucun état « collé au mur » n'est verrouillé. En
l'absence de recul géométriquement admissible, le HAL conserve son autorité
d'admission ; la navigation n'essaie jamais de forcer un virage refusé. Cette
géométrie ne remplace pas la perception d'obstacles (ADR-038).

Le budget du goal borne l’exécution ; le résultat peut arriver ensuite pendant
l’arrêt et la réconciliation, eux aussi bornés. Chaque attente d’admission, de
résultat, de renouvellement et de nettoyage est
bornée. Annulation ou exception conserve les handles nécessaires à l'arrêt du
mouvement délégué. Si le dialogue ne peut être réconcilié, le client cesse les
renouvellements et attend la borne d'expiration indépendante avant de libérer
son slot. Il rapporte `TRANSPORT_LOST` et verrouille les nouvelles routes.
Une réponse perdue dont le mouvement a été arrêté et la lease rendue échoue
le seul mouvement en `TRANSPORT_LOST`, sans verrouiller.
`navigation/recover` (`std_srvs/Trigger`) ne réarme qu'après pose fraîche et
confirmation HAL sans mouvement ni lease ; il ne reprend jamais une route.
L'opérateur l'appelle depuis l'écran (Outils → « Réarmer la navigation »).

Une pose périmée arrête la route. Une session ou révision qui change pendant
l'exécution produit `POSE_CHANGED`. Les résultats HAL sont conservés ; les
échecs de transport et d'admission ont leurs propres codes.

## Arrêt, délais et résultats

`emergency_stop` (`EmergencyStop`) verrouille l'arrêt logiciel. La vérification
finale et la publication de commande sont sérialisées avec l'e-stop : une
commande positive ne peut pas dépasser son acquittement. `engage=false` réarme
sans reprendre un mouvement et acquitte les défauts récupérables, mais pas un
reset de source. L'arrêt matériel futur reste distinct.

Les timestamps publics et le détecteur de progression utilisent l'horloge de
mesure ROS ; le HAL et la navigation utilisent donc `use_sim_time=true` en
simulation. Les
budgets d'action et de route, leases, watchdogs et âges de réception utilisent
le temps monotone indépendant. Une pause de Gazebo n'arrête pas ces protections.

La carte moteurs ne roule que sous un droit de rouler (`drive_grant`) de
durée relative, compté depuis sa réception : 150 ms (`command_timeout` de
`hal_contract.yaml`), réduits à l'expiration de la lease, des permissions et du
mouvement. Un HAL qui se tait laisse la carte s'arrêter seule (ADR-048,
ADR-050), en simulation comme sur le robot.

Toute sortie d'action publie zéro. `SUCCEEDED` et `CONTACT_INFERRED` terminent
avec le statut ROS succeeded ; `CANCELED` avec canceled ; les autres échecs avec
aborted. `PREEMPTED` reste réservé, sans producteur actuel. Les causes
d'admission et de transport ont leurs propres codes : `HAL_REJECTED`,
`AUTHORITY_LOST`, `TRANSPORT_LOST`, `CONTACT_UNCONFIRMED` et `POSE_CHANGED`.

`MotionOutcome.UNKNOWN` occupe la valeur **zéro** et n'est jamais émis
délibérément (ADR-023). Un message ROS non renseigné arrive à zéro : tant que
`SUCCEEDED` valait 0, un résultat d'action livré vide — goal terminé par la
couche action sans que le backend ait écrit son verdict — se lisait « mouvement
réussi ». Tout consommateur doit traiter `UNKNOWN` comme un échec, ainsi qu'un
`SUCCEEDED` que le statut ROS du goal contredit : deux autorités qui décrivent
le même événement et se contredisent ne sont dignes de confiance ni l'une ni
l'autre.

## Frontière matérielle

Le futur STM32G473 possède PID, phases de mouvement, estimation, détection de
blocage et watchdog moteur. Le Pi adapte le protocole transactionnel, les
horloges et les diagnostics. Reboot ou reconnexion ne reprend aucun ancien goal.

Sous `galileo_hal_core`, un backend implémente `MotionBackend` (carte moteurs)
et `Mechanisms` (carte actionneurs), définis dans
`galileo_hal_core/backend.py` et `galileo_hal_core/actuators.py` :

| Frontière | Ce que la carte fournit |
|---|---|
| `estimate()` | Pose locale continue, correction `map -> odom`, révision, enveloppe, dernier contact, datés à la mesure et cohérents entre eux |
| `nominal_limits` | Profil propre de la carte (vitesses, accélérations), que le cœur ne peut qu'abaisser |
| `begin(motion, limits)` puis `step()` | Un mouvement à la fois, sous `limits` freinage compris, avancé à chaque période jusqu'à son `MotionOutcome` ; une correction retournée n'est répondue qu'une fois publiée |
| `grant(session, valid_until, allowed)` | Droit de rouler jusqu'à une échéance monotone, que la carte applique seule ; `allowed=false` arrête tout de suite. Une carte arrêtée faute de droit répond `TRANSPORT_LOST` ; le cœur le lit `AUTHORITY_LOST` ou `TIMEOUT` quand c'est la lease, une permission ou le budget de l'action qui bornait ce droit, puisque la carte s'arrête un peu avant que le cœur ne voie l'échéance passer |
| `declare_pose(pose, bounds)` | Correction réécrite, enveloppe déclarée, contact oublié, révision incrémentée |
| `admission_error(motion, estimate)` | Limites propres à la carte, par exemple la portée d'accostage |
| `Mechanisms.command` / `measure` | Cible d'un actionneur, position mesurée en boucle fermée |

Tout le reste (propriété, permissions, e-stop, fraîcheur, échéances, statut,
verdicts des actionneurs) appartient au cœur et n'est jamais réécrit par un
backend. `galileo_hal_can` implémente `MotionBackend` sur le catalogue CAN
(ADR-049) ; la carte y juge elle-même un recalage (ADR-053). Il n'a pas encore
de `Mechanisms`.
Les exigences de protocole et les extensions futures sont dans le
[catalogue CAN](can-catalog.md) et la [roadmap](../project/roadmap.md).
`SetLeds` est généré mais non servi ; le bringup robot échoue explicitement tant que CAN et firmware
ne sont pas implémentés.
