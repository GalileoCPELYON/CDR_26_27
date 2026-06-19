# Contrat HAL (brouillon)

> **Statut : brouillon à raffiner avant implémentation.** C'est l'interface entre les couches hautes (ROS2 pur) et le matériel/sim. Elle vit dans `galileo_interfaces` et est implémentée **deux fois** : `galileo_hal_can` (réel, via le catalogue CAN) et `galileo_hal_sim` (Gazebo). Toute évolution du contrat doit être répercutée des deux côtés.

Principe : ce contrat est la **seule** dépendance « dure » du système. Tant qu'il ne change pas, on peut réécrire n'importe quelle couche au-dessus ou en dessous.

---

## Actions

### `GoToPose.action`
Déplacement point-à-point en **3 temps** (rotation initiale → translation → rotation finale).
```
# Goal
galileo_interfaces/Pose2D target      # x (m), y (m), theta (rad) en repère table
uint8 mode 0                     # 0 = 3 temps standard (réservé pour variantes)
---
# Result
bool success
galileo_interfaces/Pose2D final_pose
uint8 outcome                    # SUCCEEDED | ABORTED | BLOCKED
---
# Feedback
uint8 phase                      # ROTATE_INIT | TRANSLATE | ROTATE_FINAL
float32 distance_remaining
float32 angle_remaining
```

### `Rotate.action`
```
# Goal
float32 angle                    # rad ; relatif (à confirmer : relatif vs absolu)
---
bool success
float32 final_angle_error
---
float32 angle_remaining
```

### `Translate.action`
```
# Goal
float32 distance                 # m ; signé (avant/arrière)
---
bool success
float32 final_distance_error
---
float32 distance_remaining
```

### `Recalibrate.action`
Recalage par contact mur : avance jusqu'au calage, détecte le contact, corrige la pose.
```
# Goal
uint8 wall                       # quel bord (NORTH/SOUTH/EAST/WEST ou identifiant table)
float32 approach_speed
---
bool contact_detected
galileo_interfaces/Pose2D corrected_pose
---
float32 elapsed
```

---

## Services

### `SetActuator.srv`  (carte actionneurs)
```
uint16 actuator_id
float32 value                    # angle servo, ou 0/1 pour pompe, etc.
---
bool ok
```
> Interface **générique** volontairement : les actionneurs réels dépendent du thème 2027.

### `SetLeds.srv`  (carte match I/O)
```
uint8 pattern                    # état/animation
---
bool ok
```

### Arrêt d'urgence
**Tranché (ADR-011)** : service `EmergencyStop` (`bool engage` → `bool active`), qui court-circuite toute action de mouvement en cours. Un topic latché de diffusion d'état pourra être ajouté plus tard si besoin. Prévoir aussi l'**e-stop matériel** côté électronique.

---

## Topics

| Topic | Type | Sens | Notes |
|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | HAL → haut | **Pose corrigée en repère table** (EKF sur le STM32). Peut « sauter » au recalage (accepté). |
| `/match/start` | (à définir : Bool ou service) | match I/O → `galileo_match` | Front tirette = départ. Une **seule** autorité publie l'état tirette. |
| `/match/color` | (à définir) | match I/O → couches | Couleur/côté ; pilote symétrie + recalage. |
| `/match/state`, `/match/progress` | custom | `galileo_match` → dashboard | Pour supervision (souscription propre, pas de CLI relancée). |
| `/perception/opponents` | (à définir) | perception → stratégie/sécurité | Positions adverses ; support de la préemption. |

---

## Règles de cohérence

- **Une seule autorité par topic** (ne pas reproduire le conflit double-publieur de l'ancien repo : tirette GPIO vs dashboard).
- Les couches hautes **n'appellent jamais le CAN directement** : tout passe par ces actions/services/topics.
- Le **simulateur imite le 3 temps** pour que le comportement sim soit fidèle au réel.
- Frames : documenter `map`(table) / `base_link` / `laser` dans `docs/` (un `frames.md` à créer). Décider la politique de saut au recalage (acceptée ici car pas de consommateur exigeant un `odom` continu).
