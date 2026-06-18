# Architecture

Deux vues complémentaires : la **pile logicielle en couches** (ce qui tourne sur le Pi) et la **topologie matérielle** (le bus CAN et les cartes). Schéma global : `architecture_robot_cdr2027.svg`.

---

## 1. Principe directeur

Trois invariants gouvernent tout :

1. **Les contrats d'abord, les dépendances pointent vers le bas.** `galileo_interfaces` (les `.action/.msg/.srv`) ne dépend de rien ; tout le reste en dépend. Les couches métier communiquent **uniquement** par actions/topics/services — jamais par import de paquet. Aucun cycle, **aucun paquet-dieu** (l'ancien `my_robot_pi` agrégeait 8 paquets et concentrait tout le risque ; on ne refait pas ça).
2. **Sim ↔ réel = un point de swap unique** : le HAL. Implémenté deux fois (`galileo_hal_sim`, `galileo_hal_can`), interchangeables par argument de launch. Tout ce qui est au-dessus ignore lequel tourne.
3. **La stratégie est isolée et remplaçable** : le thème 2027 est inconnu, donc la logique de marquage de points vit dans une couche à part (Behavior Tree + arbres XML par thème) qu'on peut réécrire sans toucher au mouvement, à la localisation ou au HAL.

---

## 2. Pile logicielle en couches (du haut vers le bas)

| Couche | Paquet | Rôle | Change avec le thème ? |
|---|---|---|---|
| Orchestration | `galileo_match` | Cycle de match : tirette, couleur/côté, timer, freeze de fin | Non |
| **Stratégie** | `galileo_strategy` | **Behavior Tree** : missions, sélecteur d'objectifs | **Oui (arbres XML)** |
| Navigation | `galileo_navigation` | Pose cible → waypoints (route autour des obstacles statiques) | Non |
| Perception | `galileo_perception` | LiDAR → adversaires/obstacles ; préemption de sécurité | Non |
| Localisation | `galileo_localization` | `/odom` → pose en repère table ; pilote le recalage mur | Non |
| **HAL (frontière)** | `galileo_hal_can` / `galileo_hal_sim` | Traduit le contrat ROS2 ↔ matériel/sim | Non |

Au-dessus du HAL = monde ROS2 « pur ». En dessous = matériel (ou simulation).

**Flux de commande (descendant)** : `match` arme/démarre → `strategy` choisit l'objectif → `navigation` produit des waypoints → appelle l'action **`GoToPose`** du HAL.
**Flux d'état (montant)** : HAL publie `/odom` → `localization` calcule la pose → consommée par `navigation`/`strategy`. `perception` publie les adversaires → `strategy`/sécurité peuvent **préempter** une action de mouvement en cours.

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
- `Recalibrate(...)` → pousse contre un mur connu, détecte le contact, corrige la pose.

En simulation, `galileo_hal_sim` **imite ce comportement 3 temps** pour rester fidèle au réel.

---

## 5. Localisation & repères

- **Odométrie** : 2 roues folles (encodeurs 8000 t/tr) pour la distance ; **gyro pour le cap θ (primaire)** ; le différentiel des 2 roues sert de **cap redondant** croisé dans l'EKF.
- **Recalage** : par **contact mur** (pas de capteur ; le LiDAR ne voit pas les murs de 5 cm). Une action `Recalibrate` plaque le robot sur un bord connu et corrige x ou y et θ.
- **EKF** : sur le STM32 moteurs. Il publie une **pose corrigée en repère table** ; la couche `localization` côté Pi est donc fine (carte statique + suivi). Pas de split `map→odom` classique imposé (on n'utilise pas Nav2). Une pose qui « saute » au recalage est acceptable car aucun consommateur n'exige un `odom` continu.
- **Pas** d'AMCL/SLAM/balises.

---

## 6. Perception & sécurité

- **LiDAR monté haut** → détecte les **mâts des robots adverses** (et obstacles). **Pas** de localisation par LiDAR.
- `galileo_perception` produit les positions d'adversaires et une **autorité de préemption** : si un obstacle est sur la trajectoire, il peut interrompre l'action `GoToPose` en cours (indépendamment de ce que veut la stratégie).

---

## 7. Stratégie (Behavior Tree)

- Moteur : **BehaviorTree.CPP** (+ intégration ROS2). C'est ce qu'utilise Nav2, donc bien documenté.
- **Feuilles = primitives agnostiques au thème** : `GoToPose`, `GrabObject`, `DepositAt`, `IsZoneFree`, `TimeLeft>X`… (en C++).
- **Arbres = données** (fichiers XML), **un jeu par thème**. Quand le règlement 2027 sort, on écrit/ajuste l'arbre et les feuilles vraiment nouvelles — **sans toucher** au moteur, au mouvement, à la localisation.
- Au-dessus/dedans : un **sélecteur de missions** (commencer par une simple liste de priorités ; raffiner ensuite). Ne pas sur-construire le scorer dès le départ.

---

## 8. Structure des paquets & dépendances

```
galileo_interfaces   ← (dépend de rien sauf std/geometry_msgs)
   ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲
   │  │  │  │  │  │  │  │  └ galileo_bringup        (launch + params globaux)
   │  │  │  │  │  │  │  └─── galileo_simulation     (+ description, hal_sim)
   │  │  │  │  │  │  └────── galileo_match
   │  │  │  │  │  └───────── galileo_strategy
   │  │  │  │  └──────────── galileo_navigation
   │  │  │  └─────────────── galileo_perception
   │  │  └────────────────── galileo_localization
   │  └───────────────────── galileo_hal_sim
   └──────────────────────── galileo_hal_can
galileo_description  (URDF/meshes ; utilisé par simulation + TF)
```

Règle : `strategy`, `navigation`, `localization`, `perception`, `match` **ne dépendent que de `galileo_interfaces`**. `bringup` compose par **launch** (inclusions), pas par dépendance de code. C'est ce qui rend chaque couche réécriture-able isolément et garantit le swap sim↔réel.
