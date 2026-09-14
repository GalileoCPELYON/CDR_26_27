# Architecture

Deux vues complémentaires : la **pile logicielle en couches** (ce qui tourne sur le Pi) et la **topologie matérielle** (le bus CAN et les cartes). Schéma global : `architecture_robot_cdr2027.svg`.

Pour une explication progressive avec les flux runtime et des diagrammes de la
transition simulation → réel, lire [`architecture_guide.md`](architecture_guide.md).

---

## 1. Principe directeur

Trois invariants gouvernent tout :

1. **Les contrats d'abord, les dépendances pointent vers le bas.** `galileo_interfaces` (les `.action/.msg/.srv`) ne dépend de rien ; tout le reste en dépend. Les couches métier communiquent **uniquement** par actions/topics/services — jamais par import de paquet. Aucun cycle, **aucun paquet-dieu** (l'ancien `my_robot_pi` agrégeait 8 paquets et concentrait tout le risque ; on ne refait pas ça).
2. **Sim ↔ réel = un point de swap unique** : le HAL. Implémenté deux fois (`galileo_hal_sim`, `galileo_hal_can`) et sélectionné par un bringup propre à l'environnement. Tout ce qui est au-dessus ignore lequel tourne ; l'image réelle ne dépend pas de Gazebo.
3. **La stratégie est isolée et remplaçable** : le thème 2027 est inconnu, donc la logique de marquage de points vit dans une couche à part (Behavior Tree + arbres XML par thème) qu'on peut réécrire sans toucher au mouvement, à la localisation ou au HAL.

---

## 2. Pile logicielle en couches (du haut vers le bas)

| Couche | Paquet | Rôle | Change avec le thème ? |
|---|---|---|---|
| Orchestration | `galileo_match` | Cycle de match : tirette, couleur/côté, timer, freeze de fin | Non |
| **Stratégie** | `galileo_strategy` | **Behavior Tree** : missions, sélecteur d'objectifs | **Oui (arbres XML)** |
| Navigation | `galileo_navigation` | Pose cible → waypoints, exécutés par les actions publiques du HAL | Non |
| Perception | `galileo_perception` | LiDAR → adversaires/obstacles ; préemption de sécurité | Non |
| Localisation | `galileo_localization` | Paquet volontairement non créé : le HAL possède la pose (ADR-012) et rien n'orchestre encore les recalages | Non |
| **HAL (frontière)** | `galileo_hal_can` / `galileo_hal_sim` | Traduit le contrat ROS2 ↔ matériel/sim | Non |

Au-dessus du HAL = monde ROS2 « pur ». En dessous = matériel (ou simulation).

**Flux de commande (descendant)** : `match` arme/démarre → `strategy` choisit
l'objectif → `navigation` produit des waypoints → appelle l'action **`GoToPose`**
du HAL.

`galileo_navigation` expose **`NavigateTo`** sur `/navigation/navigate_to` :
une pose cible, une route en ligne droite découpée en segments bornés, et le
code `MotionOutcome` du HAL conservé, avec un détail enrichi du contexte de
route (ADR-021). Il lit le snapshot cohérent `localization/state` et n'a aucune
connaissance du backend actif. Il
ne décide **pas** quand recaler : cet arbitrage appartient à l'appelant.
**Flux d'état (montant)** : le HAL publie l'odométrie continue
`odom → base_footprint` sur `/odom`, la correction `map → odom` sur TF, le
snapshot métier `localization/state` et son état sur `/hal/status`. Les futures
couches consomment uniquement cet état
public. En simulation, l'odométrie Gazebo reste privée sous `/sim/*`.

---

## 3. Topologie matérielle (bus CAN)

```
            Raspberry Pi 5 (ROS2 + pont HAL SocketCAN)
                          │  (le Pi est physiquement sur le bus)
        ──────────────────┴───────────────  Bus CAN (classique, FDCAN-ready)
           │                  │                   │
   Carte moteurs (G474)  Carte actionneurs   Carte match I/O
   2 steppers+drivers    (G0B1)              (G0B1)
   2 encodeurs roues     servos, pompes      tirette, LEDs
   IMU/gyro
   PID 3 temps + EKF (local)
```

- Le **Pi est un nœud du bus CAN** (HAT/USB-CAN, SocketCAN sous Linux). Le **pont HAL** (`galileo_hal_can`) est un nœud ROS2 qui mappe le catalogue CAN ↔ les actions/topics du contrat.
- Les cartes **ne font pas tourner micro-ROS** : elles parlent des trames CAN définies dans `firmware/can_catalog/` (cf. `can_catalog.md`).
- La **carte moteurs est un esclave « intelligent »** : elle exécute le PID 3 temps et l'EKF en local sur le G474, et ne dialogue qu'en « objectif reçu / pose / atteint / bloqué ». Le Pi ne connaît jamais le détail du PID.

> **Pourquoi SocketCAN et pas micro-ROS** : voir `decisions.md` ADR-001. En résumé : topologie multi-cartes sur bus partagé + CAN classique sur les MCU → micro-ROS serait à contre-emploi.

---

## 4. Modèle de mouvement (important)

Le STM32 moteurs exécute un **PID en 3 temps** point-à-point : rotation vers la cible → translation → rotation finale. La conséquence architecturale est que **l'interface de mouvement est faite d'actions** (longue durée, annulables, avec feedback), **pas** d'un flux de vitesse `cmd_vel`. C'est pour ça qu'on n'utilise ni Nav2 ni `diff_drive_controller` (cf. ADR-003/004).

- `GoToPose(x, y, θ)` → le STM enchaîne les 3 phases.
- `Rotate(angle)`, `Translate(distance)` → primitives fines.
- `Recalibrate(wall)` → accoste contre un bord connu et corrige la coordonnée
  normale à ce mur ainsi que le cap nominalement (ADR-022). Le goal porte aussi
  la lease de la manœuvre ;
  le profil d'accostage appartient au backend (ADR-018).

En simulation, `galileo_hal_sim` **imite ce comportement 3 temps** pour rester
fidèle au réel. Un watchdog indépendant se trouve sous le HAL et force zéro si
les commandes privées expirent. La pose privée vient du mouvement réel du châssis
Gazebo, pas de l'intégration des roues motrices, afin qu'un contact rende le
blocage observable comme le feront les roues d'odométrie dédiées du robot réel.

---

## 5. Localisation & repères

- **Odométrie** : 2 roues folles (encodeurs 8000 t/tr) pour la distance ; **gyro pour le cap θ (primaire)** ; le différentiel des 2 roues sert de **cap redondant** croisé dans l'EKF.
- **Recalage** : accostage sans capteur de contact, dans une zone configurée
  et avec surcourse bornée. Une perte de progression compatible autorise une
  correction **inférée** de la normale et du cap, jamais de la tangentielle.
  L'incertitude antérieure est conservée ; le blocage seul ne prouve pas le mur.
  Deux bords perpendiculaires demandent un recul entre les accostages (ADR-022).
  `CONTACT_UNCONFIRMED` et `NO_CONTACT` ne corrigent pas la pose.
- **État public** : pose table, correction, session, révision et incertitude
  dans `localization/state` ; la navigation refuse un état périmé et possède
  toute sa route par lease expirante.
- **EKF** : sur le STM32 moteurs. Il conserve une odométrie locale continue et
  une correction table distincte. Le HAL ne refait pas l'EKF : il adapte ces
  états à `odom → base_footprint` et `map → odom`, conformément à REP-105.
- **Pas** d'AMCL/SLAM/balises.

---

## 6. Perception & sécurité

- **LiDAR monté haut** → détecte les **mâts des robots adverses** (et obstacles). **Pas** de localisation par LiDAR.
- Le futur `galileo_perception` produira les positions d’adversaires et une
  permission indépendante requise par le HAL pour **toutes** les primitives.
  Retirer cette permission interrompt le mouvement, quelle que soit la stratégie.
  Il faudra lui fournir une intention publique et une empreinte balayée avant
  activation ; ce composant n’est pas encore implémenté.

---

## 7. Stratégie (Behavior Tree)

- Moteur : **BehaviorTree.CPP** (+ intégration ROS2). C'est ce qu'utilise Nav2, donc bien documenté.
- **Feuilles = primitives agnostiques au thème** : `GoToPose`, `GrabObject`, `DepositAt`, `IsZoneFree`, `TimeLeft>X`… (en C++).
- **Arbres = données** (fichiers XML), **un jeu par thème**. Quand le règlement 2027 sort, on écrit/ajuste l'arbre et les feuilles vraiment nouvelles — **sans toucher** au moteur, au mouvement, à la localisation.
- Au-dessus/dedans : un **sélecteur de missions** (commencer par une simple liste de priorités ; raffiner ensuite). Ne pas sur-construire le scorer dès le départ.

---

## 8. Structure des paquets & dépendances

```
galileo_interfaces       contrat ROS stable, sans dépendance métier
        ▲
        ├── galileo_hal_sim / futur galileo_hal_can
        ├── galileo_navigation
        ├── futures couches perception/match/stratégie
        └── galileo_hal_contract_tests

galileo_config           configuration de domaine, indépendante des backends
        ▲
        ├── galileo_hal_sim
        ├── galileo_navigation
        ├── galileo_sim_bringup
        └── futur galileo_robot_bringup

galileo_description + galileo_simulation
        ▲
        └── galileo_sim_bringup uniquement
```

Règle : `strategy`, `navigation`, `localization`, `perception`, `match` ne
dépendent d'aucun autre paquet métier ; seulement de `galileo_interfaces`, de
`galileo_config` pour la configuration de domaine partagée, et des messages ROS
standards nécessaires. En particulier, aucune de ces couches ne dépend d'un
paquet HAL ni ne lit un topic `/sim/*`. `bringup` compose par **launch**, pas par
import de code. Les bringups simulation et robot sont séparés afin que leurs
dépendances installables le soient aussi. Le bringup robot échoue explicitement
tant que son backend n'existe pas. Les paquets des Phases 2–4 ne sont créés qu’à
leur première implémentation réelle ; aucun scaffold vide n’entre dans colcon.
