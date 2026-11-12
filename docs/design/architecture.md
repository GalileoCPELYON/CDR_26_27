# Guide de l’architecture logicielle

Ce document est la vue d’ensemble canonique pour un développeur qui ne connaît
pas encore le projet. Il complète le [journal des décisions](decisions.md), le
[contrat HAL](../reference/hal-contract.md) et
[l’état courant](../project/status.md), seule source de vérité sur les capacités
réellement implémentées.
Les exigences propres au thème 2027 et les écarts restant à traiter sont dans la
[référence du règlement](../reference/reglement-2027.md).

Les blocs en pointillés dans les diagrammes représentent la cible future. Ils ne
doivent pas être interprétés comme des composants déjà disponibles.

## 1. Idée directrice

Tout ce qui se trouve au-dessus du HAL doit fonctionner sans savoir si le robot
est dans Gazebo ou physiquement connecté au Raspberry Pi.

```mermaid
flowchart TB
    subgraph LAYERS["Couches métier"]
        MATCH["Match<br/>tirette, couleur, timer"]
        STRATEGY["Stratégie<br/>Behavior Tree"]
        PERCEPTION["Perception<br/>obstacles, arrêt devant"]
    end

    NAV["galileo_navigation<br/>pose cible → waypoints"]
    MATCH --> STRATEGY --> NAV

    SCAN["scan<br/>LaserScan · frame laser"]
    SCAN --> PERCEPTION

    subgraph CONTRACT["Contrat ROS 2 public et stable"]
        ACTIONS["Actions mouvement<br/>GoToPose · Rotate · Translate · Recalibrate"]
        STATE["État public<br/>odom · TF · diagnostics · HAL status"]
        ESTOP["E-stop logiciel"]
    end

    HALCORE["galileo_hal_core<br/>contrat servi une seule fois"]

    subgraph SIM["Simulation — actuel"]
        HALCANSIM["galileo_hal_can<br/>bus simulé sim:&lt;bus&gt;"]
        BOARD["galileo_sim_motors::MotorBoard<br/>firmware lib/core au pas de Gazebo"]
        ACTBOARD["galileo_sim_actuators::ActuatorBoard<br/>firmware G0B1 au pas de Gazebo"]
        HALSIM["galileo_hal_sim<br/>tirette émulée"]
        GAZEBO["Gazebo"]

        HALCANSIM <--> BOARD --> GAZEBO
        HALCANSIM <--> ACTBOARD --> GAZEBO
        HALSIM --> GAZEBO
        OPPONENTS["galileo_sim_opponents<br/>adversaires · scan calculé"]
        GAZEBO -.->|"gpu_lidar (rendered)"| SCAN
        OPPONENTS --> SCAN
    end

    subgraph REAL["Backend réel — futur"]
        HALCAN["galileo_hal_can<br/>backend SocketCAN"]
        CAN["Bus CAN"]
        MOTOR["STM32G473 moteurs<br/>PID · EKF · watchdog"]
        ACT["STM32G0B1<br/>actionneurs"]
        IO["STM32G0B1<br/>tirette · LEDs · match I/O"]

        DRIVER["Pilote sllidar_ros2<br/>RPLIDAR C1 en USB"]
        DRIVER -.-> SCAN
        HALCAN --> CAN
        CAN <--> MOTOR
        CAN <--> ACT
        CAN <--> IO
    end

    NAV --> CONTRACT
    MATCH -->|"permission match"| CONTRACT
    PERCEPTION -->|"permission perception"| CONTRACT
    CONTRACT <--> HALCORE
    HALCORE <--> HALCANSIM
    HALCORE <--> HALSIM
    HALCORE <-. "sur le robot" .-> HALCAN
    HALCORE --> STATE

    classDef future fill:#f5f5f5,stroke:#888,stroke-dasharray:5 5;
    class HALCAN,DRIVER,CAN,MOTOR,ACT,IO future;
```

Le simulateur n’est donc pas l’architecture. Il est une implémentation actuelle
d’un contrat destiné à être aussi implémenté par le matériel réel.

## 2. Frontière HAL

Le HAL (*Hardware Abstraction Layer*) sépare ce que le robot veut faire de la
manière dont le mouvement est exécuté.

```text
Couches métier
      │
      │ actions, services et état public
      ▼
┌──────────────────── HAL ────────────────────┐
│  galileo_hal_core : le contrat, une fois     │
│        │ MotionBackend · Mechanisms          │
│  galileo_hal_can (+ galileo_hal_sim en sim)  │
└──────────────────────────────────────────────┘
      │
      ▼
Gazebo ou matériel réel
```

En simulation comme sur le robot, `galileo_hal_can` parle au firmware des
cartes moteurs et actionneurs ; dans Gazebo, `galileo_sim_motors` et
`galileo_sim_actuators` les hébergent (ADR-054, ADR-057, ADR-070), chacune sur
son bus simulé, et `galileo_hal_sim` n'émule que la carte qui n'a pas encore de
firmware (la tirette de la carte match I/O).

Le contrat (propriété, permissions, admission, e-stop, échéances, pose publique,
statut, verdicts des actionneurs) est servi **une seule fois** par
`galileo_hal_core`. Un backend ne représente que les cartes : il estime la
pose, exécute un mouvement à la fois, s'arrête dès qu'il n'est plus autorisé,
et déplace les actionneurs. Ce qui traverse cette frontière est exactement ce
que le catalogue CAN devra transporter (ADR-034).

Les consommateurs utilisent uniquement :

- `/motion/go_to_pose` ;
- `/motion/rotate` ;
- `/motion/translate` ;
- `/motion/recalibrate` ;
- `/motion/lease` et `/motion/permit` ;
- `/emergency_stop` ;
- `/localization/state`, `/odom`, `/tf`, `/hal/status`,
  `/emergency_stop/active` et `/diagnostics`.

Les interfaces `/sim/*` sont privées. Les utiliser depuis une couche métier
couplerait cette couche à Gazebo et détruirait l’interchangeabilité du backend.

Un seul backend est actif à la fois. Comme le cœur est commun, les noms, types,
règles d’acceptation, résultats et comportements de sûreté sont identiques par
construction ; les tests de contrat le vérifient en boîte noire.

## 3. Organisation des paquets

```mermaid
flowchart LR
    INTERFACES["galileo_interfaces<br/>contrats publics"]
    CONFIG["galileo_config<br/>configuration validée"]
    DESCRIPTION["galileo_description<br/>URDF / Xacro"]
    SIMULATION["galileo_simulation<br/>assets Gazebo"]
    HALCORE["galileo_hal_core<br/>contrat commun du HAL"]
    HALSIM["galileo_hal_sim<br/>cartes sans firmware (sim)"]
    NAVIGATION["galileo_navigation<br/>planification actuelle"]
    LOCALIZATION["galileo_localization<br/>séquence de départ"]
    HMI["galileo_hmi<br/>écran opérateur"]
    SIMOPERATOR["galileo_sim_operator<br/>mains de l'opérateur (sim)"]
    CONTRACTTESTS["galileo_hal_contract_tests<br/>tests boîte noire"]
    SIMBRINGUP["galileo_sim_bringup<br/>composition simulation"]
    ROBOTBRINGUP["galileo_robot_bringup<br/>cible matérielle future"]

    INTERFACES --> HALCORE
    HALCORE --> HALSIM
    INTERFACES --> NAVIGATION
    INTERFACES --> LOCALIZATION
    INTERFACES --> HMI
    INTERFACES --> CONTRACTTESTS
    CONFIG --> HALCORE
    CONFIG --> NAVIGATION
    CONFIG --> LOCALIZATION
    CONFIG --> DESCRIPTION
    CONFIG --> SIMULATION
    DESCRIPTION --> SIMBRINGUP
    SIMULATION --> SIMBRINGUP
    HALSIM --> SIMBRINGUP
    NAVIGATION --> SIMBRINGUP
    LOCALIZATION --> SIMBRINGUP
    HMI --> SIMBRINGUP
    SIMOPERATOR --> SIMBRINGUP
    CONTRACTTESTS --> SIMBRINGUP
    CONFIG -.-> ROBOTBRINGUP
    INTERFACES -.-> ROBOTBRINGUP
```

### `galileo_interfaces`

Définit l’API stable : actions, services et messages. Les résultats des actions
utilisent `MotionOutcome`; les fichiers d'interface en définissent les constantes
et le [contrat HAL](../reference/hal-contract.md) en définit les comportements. Cette
source couvre notamment les résultats de transport, propriété, pose et contact
ajoutés en v0.2 sans recopier ici une liste susceptible de dériver.
`NavigateTo` appartient au contrat des couches hautes ; les quatre autres
actions de mouvement appartiennent à la frontière HAL.

### `galileo_config`

Charge et valide les données autoritaires. La table et les poses de départ
vivent dans `field.yaml`, avec la salle du trône et les accostages de la
séquence de départ ; la géométrie mécanique vit dans `robot.yaml`. La pose
bleue, la zone, les waypoints et les murs visés sont générés par symétrie depuis
le côté jaune, dont la pose nominale de coin de la séquence. La géométrie
de contact mur est partagée par tous les backends. Le terrain porte aussi la
[carte initiale](../reference/field-map.md) : zones typées et pierres nominales,
avec sources et symétrie, affichées en SVG par les deux interfaces (ADR-039).
Cette carte ne fournit encore aucun état de jeu, collision ou droit de passage.

### `galileo_description` et `galileo_simulation`

Le premier génère le modèle du robot et ses transformations fixes. Le second
contient le monde et les plugins Gazebo. Tous deux consomment la configuration au
lieu de recopier les dimensions.

### `galileo_hal_core`

Sert le contrat HAL une seule fois, au-dessus de n'importe quel backend :
serveurs d'action, lease et permissions, admission, supervision d'un mouvement
(annulation, e-stop, fraîcheur, échéance), publication REP-105, statut,
diagnostics, déclaration de pose, et `actuators/move` avec ses verdicts. Il
définit les deux frontières qu'un backend implémente : `MotionBackend` (carte
moteurs) et `Mechanisms` (carte actionneurs). Un faux backend en processus le
teste sans simulateur.

### `galileo_hal_sim`

Les cartes sans firmware, émulées en simulation (ADR-057) : la tirette tenue
par l'opérateur. Les cartes moteurs et actionneurs, elles, sont leur firmware
dans Gazebo (`galileo_sim_motors`, `galileo_sim_actuators`, sous
`galileo_hal_can`, ADR-070). Ce qui reste ici part à son tour quand la carte
match I/O aura son firmware.

### `galileo_can_catalog`

Le catalogue CAN (ADR-048) : `config/catalog.yaml` décrit chaque trame entre le
Pi et les cartes. Le paquet le vérifie, l'encode et le décode en Python pour
`galileo_hal_can`, et génère le codec C que les firmwares compilent. Il ne
dépend d'aucun autre paquet Galileo.

### `galileo_hal_can`

Le backend de la carte moteurs (ADR-049) et le nœud `can_actuators` de la
carte actionneurs (ADR-069), sur le robot comme dans Gazebo (ADR-057,
ADR-070) : SocketCAN, ou le bus simulé de chaque carte (`sim:<bus>`), à
travers le catalogue. Il ouvre le lien au démarrage, ou refuse de démarrer ; assemble
l'estimation à partir de ses cinq trames ; suit chaque mouvement par sa
transaction ; transmet le droit de rouler comme une durée. Ses tests font
tourner `HalNode` face à une fausse carte qui parle le catalogue.
`CanMechanisms` sert `MoveActuator` sur la carte actionneurs ; pas encore de
tirette : la carte match I/O n'a pas de firmware.

### `galileo_navigation`

Expose `/navigation/navigate_to`, lit la pose table cohérente dans `localization/state` et
envoie une ligne droite vers la cible en un seul `GoToPose`, sans arrêt intermédiaire,
quand elle reste à l'écart des pierres crues sur la table (`game/state`) ; sinon il les
contourne par un graphe de visibilité, ou répond `NO_ROUTE` (ADR-041, ADR-042).
`/navigation/approach_wall` amène le robot face au bord accostable de plus court trajet,
sur les mêmes obstacles, et dit lequel (ADR-055). Il ne
connaît aucun topic `/sim/*`, ne choisit pas quand recalibrer et propage le
`MotionOutcome` du HAL. Une annulation ou un timeout de waypoint annule puis
réconcilie le goal HAL avant de libérer la route. Si le transport manque, la
lease expire indépendamment et la navigation exige une récupération explicite.

### `galileo_game`

Seule autorité de la **table crue par le robot** (ADR-042) : pierres par
carrière, tour et mur de `game_map`, pierres en main, et Graal de la couleur
jouée debout dans sa salle du trône, si l'opérateur l'y pose, jusqu'à sa
prise (ADR-060). Publie `game/state`
(latched) et sert `game/move_stones`, que la stratégie appelle quand une prise
ou une pose a réussi. Remet la table à son état initial quand le match est
armé. Elle ne mesure rien et ne lit jamais la simulation : une pierre prise par
l'adversaire reste crue en place. La navigation en tire ses obstacles.

### `galileo_localization`

Expose `/localization/calibrate_start`, la séquence de départ annexe
(ADR-025). Elle déclare au HAL la pose nominale du robot posé près du coin de
table, rejoint chaque pose d'approche par `NavigateTo`, accoste par `Recalibrate`, juge
la correction obtenue contre l'enveloppe publiée juste avant, puis rejoint la
pose de départ. Elle n'estime rien : le HAL reste propriétaire de la pose. Elle
prend une lease pour ses propres mouvements HAL et la rend avant chaque route,
que la navigation possède. `/localization/recalibrate` recale en match
(ADR-032) depuis un lieu donné, ou contre le bord que la navigation choisit
(ADR-055), et juge le contact de la même façon.

### `galileo_hmi`

L'écran tactile opérateur (ADR-026), application Qt qui est aussi le nœud
`operator_screen`. Il affiche l'état du HAL et la pose, fait choisir la
couleur, lance ou relance `/localization/calibrate_start`, suit son étape et
traduit son résultat en consigne. Il peut engager et réarmer l'arrêt logiciel.
Il ne parle qu'aux interfaces publiques, ne décide rien que le reste du système
attende, et son arrêt n'arrête rien d'autre. Ce qu'il permet dans chaque état
est une fonction pure, séparée de l'affichage Qt.

### `galileo_sim_operator`

Simulation uniquement : les mains de l'opérateur. Le service privé
`sim/place_robot` téléporte le robot à une pose tirée au hasard près du coin de
sa couleur, dans l'enveloppe que déclare la séquence de départ, et remet dans
la même requête Gazebo chaque pierre à la pose où le monde l'a posée ; il
refuse pendant un mouvement, et tant que le robot peut tenir une pierre. Le launch tire la pose d'apparition avec la même
fonction. Jamais installé sur le robot.

### `galileo_hal_contract_tests`

Teste le HAL comme une boîte noire. Cette suite doit être exécutée sans
modification contre la simulation, puis le CAN/HIL et le robot réel.

### Bringups

`galileo_sim_bringup` compose le système Gazebo. `galileo_robot_bringup` fixe la
future frontière de déploiement réel et échoue explicitement tant que le backend
CAN n’existe pas. Cette séparation évite d’installer Gazebo sur le robot.

## 4. Exécution d’un mouvement en simulation

```mermaid
sequenceDiagram
    participant Client as Navigation ou client
    participant HAL as HAL (cœur + galileo_hal_can)
    participant Board as Carte moteurs (firmware dans Gazebo)
    participant GZ as Gazebo

    Client->>HAL: GoToPose(x, y, theta)
    HAL->>HAL: Valider puis réserver le slot
    HAL-->>Client: Goal accepté
    HAL->>Board: Mouvement, suivi par sa transaction

    loop Toutes les 20 ms
        HAL->>Board: Droit de rouler (150 ms)
        Board->>GZ: Vitesses des roues motrices
        GZ-->>Board: Roues folles et gyro, lus sur le châssis
        Board-->>HAL: Estimation et état du mouvement
        HAL-->>Client: Feedback limité à 4 Hz
    end

    Board-->>HAL: Fin du mouvement, à vitesse nulle
    HAL-->>Client: MotionOutcome
```

Le slot de mouvement est une ressource exclusive réservée atomiquement. Deux
goals simultanés ne peuvent donc pas être acceptés par deux callbacks concurrents.

La loi de mouvement vit dans le firmware (`motion.c`, ADR-052), sans ROS : une
pose et un temps en entrée, un état et une commande en sortie ; c'est la même
dans Gazebo et sur la carte (ADR-057). Les échéances de sûreté du Pi restent
monotoniques et indépendantes de l'horloge simulée. Le cœur
(`galileo_hal_core`) possède les actions, les messages, les QoS et la
concurrence ; à chaque période il vérifie le contrat, fait avancer le mouvement
du backend, puis lui accorde (ou retire) le droit de rouler jusqu'à une échéance.
Cette séparation rend la machine d’état testable sans DDS ni Gazebo.

## 5. Sémantique des mouvements

### `GoToPose`

```mermaid
stateDiagram-v2
    [*] --> RotationInitiale
    RotationInitiale --> Translation : cap vers la cible atteint
    Translation --> RotationFinale : position atteinte
    RotationFinale --> Succes : orientation finale atteinte

    RotationInitiale --> Arret : timeout / blocage / e-stop / annulation
    Translation --> Arret : timeout / blocage / e-stop / annulation
    RotationFinale --> Arret : timeout / blocage / e-stop / annulation

    Succes --> [*]
    Arret --> [*]
```

Le timeout de 25 secondes couvre les trois phases. Il n’est jamais redémarré au
passage à la phase suivante.

### `Rotate`

La rotation est relative au cap courant et suit le chemin le plus court modulo
`2π`.

### `Translate`

La distance est signée. Une valeur négative fait reculer le robot sans le
retourner. Le cap initial est conservé et la progression est calculée par
projection sur cet axe, afin qu’un déplacement latéral ne soit pas interprété
comme un progrès.

### `Recalibrate`

Le goal désigne un bord et porte la lease de la manœuvre. Le HAL vérifie la
zone d'approche configurée, oriente le robot et accoste avec une surcourse bornée.
Un arrêt plausible autorise `CONTACT_INFERRED` : correction nominale de la
normale et du cap dans `map → odom`, sans modifier la tangentielle ni réduire
l'incertitude. Un blocage précoce ou de travers donne `CONTACT_UNCONFIRMED` ;
une approche complète sans blocage donne `NO_CONTACT`.

Le résultat fournit session et révision. Le consommateur attend d'observer cette
révision dans `localization/state` avant d'utiliser la nouvelle pose. Le contrat
courant et les modalités de lease sont détaillés dans le
[contrat HAL](../reference/hal-contract.md) (v0.2).

## 6. Répartition Raspberry Pi / STM32

```mermaid
flowchart LR
    subgraph PI["Raspberry Pi — orchestration"]
        ROS["ROS 2"]
        DECISION["Stratégie · navigation · perception"]
        ADAPTER["HAL CAN<br/>transactions et diagnostics"]
        DECISION --> ADAPTER
    end

    subgraph MCU["STM32G473 — temps réel"]
        MOTION["Machine de mouvement<br/>trois phases"]
        PID["PID et génération des pas"]
        ESTIMATION["Encodeurs · IMU · EKF"]
        SAFETY["Blocage et watchdog moteur"]
        MOTION --> PID
        ESTIMATION --> MOTION
        SAFETY --> MOTION
    end

    ADAPTER <-->|"objectif, feedback, résultat"| MOTION
```

Le Pi choisit où aller. Le STM32 décide précisément comment déplacer les
moteurs. Le Pi ne ferme aucune boucle moteur et ne publie aucun `cmd_vel` public.

Le HAL CAN est un adaptateur transactionnel, pas un second contrôleur. Il gère
identifiants de transaction, réponses, renvois, droit de rouler expirant,
identité de boot et rejet des mesures obsolètes. Les trames de ce dialogue sont
celles du [catalogue CAN](../reference/can-catalog.md).

## 7. Pose et repères

```mermaid
flowchart LR
    MAP["map<br/>repère fixe de la table"]
    ODOM["odom<br/>estimation locale continue"]
    FOOTPRINT["base_footprint<br/>projection au sol"]
    BASE["base_link<br/>châssis"]
    LASER["laser<br/>LiDAR"]

    MAP -->|"correction globale<br/>peut sauter"| ODOM
    ODOM -->|"odométrie locale<br/>ne saute pas"| FOOTPRINT
    FOOTPRINT -->|"fixe"| BASE
    BASE -->|"fixe"| LASER
```

Séparer `map` et `odom` permet de corriger une dérive globale sans rendre
discontinue l’estimation locale utilisée par le contrôleur. Par exemple, une
odométrie à `1,02 m` combinée à une correction `map → odom` de `-0,02 m` donne
une pose table à `1,00 m` sans faire sauter l’état local.

La carte moteurs conserve l’odométrie continue et la correction table, en
simulation comme sur le robot ; le Pi adapte ces états aux conventions ROS sans
réexécuter l’EKF. Dans Gazebo, elle lit des roues folles et un gyro qui se
trompent comme le dit `sensors.yaml` : la vérité terrain n’est jamais publiée
au-dessus du HAL. Un contact mur modifie uniquement `map → odom`.

## 8. Chaîne de sûreté

```mermaid
flowchart TB
    GOAL["Goal reçu"]
    VALIDATE["Validation<br/>fini · dans la table · odom fraîche"]
    ACTIVE["Mouvement actif"]
    ZERO["Publier zéro"]
    RESULT["Résultat terminal"]

    GOAL --> VALIDATE
    VALIDATE -->|"valide et slot libre"| ACTIVE
    VALIDATE -->|"invalide"| REJECT["Rejet"]

    ACTIVE -->|"succès"| ZERO
    ACTIVE -->|"annulation"| ZERO
    ACTIVE -->|"e-stop"| ZERO
    ACTIVE -->|"odom > 250 ms"| ZERO
    ACTIVE -->|"blocage sur 600 ms"| ZERO
    ACTIVE -->|"timeout total"| ZERO
    ZERO --> RESULT

    HALLOSS["Crash ou silence du HAL"] --> WD["Droit de rouler expiré<br/>sur la carte, 150 ms"]
    WD --> ZERO
```

Le HAL arrête le mouvement sur tout chemin terminal. Le dernier filet est sur
la carte moteurs : elle ne roule que sous un droit de rouler que le HAL
renouvelle, et s’arrête seule s’il disparaît complètement, dans Gazebo comme
sur le robot.

L’e-stop logiciel est latched : l’engager arrête le mouvement et bloque les
nouveaux goals ; le libérer ne reprend jamais un goal interrompu. Il complète,
mais ne remplace pas, le futur e-stop matériel.

Les timeouts, l’âge de l’odométrie et le droit de rouler utilisent, côté Pi, un
temps monotonic.
Le temps ROS est réservé aux timestamps et à l’horloge simulée.

## 9. Configuration et génération

```mermaid
flowchart LR
    FIELD["field.yaml<br/>table · symétrie · départ"]
    ROBOT["robot.yaml<br/>châssis · roues · capteurs<br/>profils de la carte moteurs"]
    HALCFG["hal_contract.yaml<br/>périodes et délais du contrat"]

    VALIDATION["Schémas JSON<br/>validation au chargement"]
    XACRO["URDF / Xacro"]
    WORLD["SDF Gazebo"]
    SPAWN["Pose de spawn"]
    HAL["Paramètres du HAL"]
    FIRMWARE["robot_params.h<br/>firmware de la carte moteurs"]

    FIELD --> VALIDATION
    ROBOT --> VALIDATION
    VALIDATION --> XACRO
    VALIDATION --> WORLD
    VALIDATION --> SPAWN
    VALIDATION --> HAL
    HALCFG --> HAL
    ROBOT --> FIRMWARE
```

`field.yaml` et `robot.yaml` sont les sources de vérité du domaine. Le firmware
lit `robot.yaml` pour sa géométrie et ses profils de mouvement et d’accostage
(`robot_params.h`, ADR-057), et `galileo_can_catalog/config/catalog.yaml` pour
son protocole (ADR-048). `galileo_hal_core/config/hal_contract.yaml` porte les
périodes et délais du contrat, les mêmes en simulation et sur le robot.

## 10. Démarrage et supervision

Le bringup simulation lance :

```mermaid
flowchart TB
    LAUNCH["galileo_sim_bringup"]
    SERVER["Serveur Gazebo"]
    RSP["robot_state_publisher"]
    SPAWN["Spawn du robot"]
    CLOCK["Bridge /clock"]
    ODOM["Bridge /sim/odom_raw"]
    COMMAND["Bridge /sim/cmd_vel<br/>commande observée"]
    HAL["galileo_hal_can<br/>sur le bus simulé"]
    BOARDS["galileo_hal_sim<br/>actionneurs · tirette"]
    NAV["Navigation"]

    LAUNCH --> SERVER
    LAUNCH --> RSP
    LAUNCH --> SPAWN
    LAUNCH --> CLOCK
    LAUNCH --> ODOM
    LAUNCH --> COMMAND
    SPAWN -->|"carte moteurs démarrée"| HAL
    LAUNCH --> BOARDS
    LAUNCH --> NAV
```

Les bridges sont isolés : aucun flux ne peut bloquer l’horloge ou la vérité
terrain dans le même processus. Le HAL ne démarre qu’une fois le robot apparu :
il refuse de démarrer sans réponse de sa carte (ADR-049). ROS 2 Launch possède directement
l’identifiant de processus (PID) du serveur Gazebo afin de garantir un arrêt et
un redémarrage propres.

## 11. Stratégie de tests

```mermaid
flowchart TB
    UNIT["Tests unitaires<br/>firmware, géométrie, planification, cycles de vie"]
    CONTRACT["Tests de contrat HAL<br/>interfaces et comportements publics"]
    INTEGRATION["Gazebo headless<br/>physique, obstacle, e-stop, crash HAL"]
    FUTURE["Même contrat<br/>CAN · HIL · robot réel"]

    UNIT --> CONTRACT --> INTEGRATION
    CONTRACT -.-> FUTURE
```

Les tests unitaires couvrent les mathématiques, la machine d’état, le
planificateur et les chemins timeout/annulation sans Gazebo. Le cœur du HAL est
en plus servi en processus au-dessus d'une fausse carte moteurs : un second
backend, même minuscule, empêche le contrat de dépendre en douce de la
simulation, et sert de modèle au backend CAN. Les tests de contrat
ignorent l’implémentation du backend. L’intégration Gazebo ajoute la physique et
vérifie notamment le recalage, la dérive, la routine de waypoints, le blocage,
l’arrêt de la carte et la mort réelle du processus HAL sur les deux couleurs.

Cette structure transforme « les backends devraient être interchangeables » en
une propriété exécutable et réutilisable.

## 12. Remplacement simulation → réel

```mermaid
flowchart LR
    subgraph TODAY["Simulation (ADR-054, ADR-057)"]
        CLIENT3["Couches hautes"] --> API3["galileo_hal_core"]
        API3 --> CANSIM["galileo_hal_can"]
        CANSIM --> BUS["bus de datagrammes → lib/core dans Gazebo"]
    end

    subgraph TOMORROW["Robot réel"]
        CLIENT2["Mêmes couches hautes"] --> API2["Même galileo_hal_core"]
        API2 --> CANHAL["galileo_hal_can"]
        CANHAL --> STM["SocketCAN → STM32"]
    end
```

Ne changent pas :

- les noms et types des interfaces ;
- les résultats et règles d’annulation ;
- les repères publics ;
- les couches métier ;
- le cœur `galileo_hal_core`, qui sert le contrat ;
- les tests de contrat.

Changent uniquement :

- le transport du bus (`sim:<bus>` → SocketCAN) ;
- ce qui entoure le firmware : le robot de Gazebo ou le BSP de la carte ;
- les cartes sans firmware, émulées par `galileo_hal_sim` en simulation.

## 13. Règles pour étendre la base

Avant d’ajouter une fonctionnalité :

1. définir ou confirmer son contrat public dans `galileo_interfaces` ;
2. décider quelle couche possède réellement la responsabilité ;
3. empêcher les topics privés ou détails CAN de traverser le HAL ;
4. coder ce que le contrat promet dans `galileo_hal_core`, jamais dans un
   backend ; un backend n'apporte que ce que fait une carte, derrière
   `MotionBackend` ou `Mechanisms` ;
5. écrire le comportement attendu dans la suite de contrat, que la fausse carte
   en processus et le firmware dans Gazebo partagent ;
6. implémenter une vraie capacité avant de créer ou d’annoncer son paquet ;
7. garder PID, EKF, détection de blocage et watchdog moteur sur le STM32 ;
8. mettre l’état changeant uniquement dans
   [`project/status.md`](../project/status.md).

Ces invariants sont plus importants que l’organisation exacte des fichiers : ce
sont eux qui permettent à la base software-only de devenir un robot réel sans
réarchitecture générale.
