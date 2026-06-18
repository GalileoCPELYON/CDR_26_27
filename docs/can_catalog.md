# Catalogue CAN (principe + gabarit)

> **Statut : gabarit.** Les IDs et layouts exacts seront définis avec l'électronique. Ce document fige le **principe** et donne une trame de départ.

## Principe : une source unique

Le catalogue CAN est **le HAL au niveau fil**. Pour éviter la dérive entre firmware et pont (un défaut classique), on le décrit dans **un seul fichier** (`firmware/can_catalog/`, au format DBC ou YAML) qui **génère** :
- les structs/parseurs côté **firmware** (G474, G0B1) ;
- le **mapping** côté pont `galileo_hal_can` (trame CAN ↔ action/topic ROS2).

Ainsi, modifier une trame = modifier un seul endroit. C'est ce qui restitue l'avantage « source unique de vérité » qu'aurait offert micro-ROS (cf. `decisions.md` ADR-001).

## Contraintes CAN classique (8 octets)

- Charge utile **8 octets/trame**. Les valeurs multi-octets (pose) s'encodent en **fixed-point compact** : ex. position en **mm (int16)** et cap en **milliradians (int16)** → une pose (x, y, θ) tient dans ~6 octets, soit **une seule trame**.
- Prévoir l'**arbitrage** : IDs faibles = priorité haute. Donner les IDs prioritaires aux messages critiques (e-stop, commande/état moteur).
- FDCAN-ready : si passage au FD, les mêmes signaux tiennent dans des trames plus grandes sans refonte (cf. note bus mixte dans `hardware.md`).

## Gabarit (à compléter)

| ID (hex) | Émetteur | Récepteur | Nom | Charge utile | Périodicité |
|---|---|---|---|---|---|
| `0x010` | Pont (Pi) | Moteurs | `CMD_ESTOP` | flags (1 o) | sur event |
| `0x020` | Pont (Pi) | Moteurs | `CMD_GOTO` | x int16 mm, y int16 mm, θ int16 mrad | sur event |
| `0x021` | Pont (Pi) | Moteurs | `CMD_ROTATE` / `CMD_TRANSLATE` | val int32 | sur event |
| `0x022` | Pont (Pi) | Moteurs | `CMD_RECAL` | wall (1 o), speed | sur event |
| `0x030` | Moteurs | Pont (Pi) | `STATE_POSE` | x, y, θ (fixed-point) | ~50–100 Hz |
| `0x031` | Moteurs | Pont (Pi) | `STATE_MOTION` | phase (1 o), flags atteint/bloqué | sur changement |
| `0x040` | Pont (Pi) | Actionneurs | `CMD_ACTUATOR` | id (2 o), value (4 o) | sur event |
| `0x050` | Match I/O | Pont (Pi) | `STATE_TIRETTE` | état (1 o) | sur changement |
| `0x051` | Match I/O | Pont (Pi) | `STATE_COLOR` | couleur (1 o) | sur changement |
| `0x052` | Pont (Pi) | Match I/O | `CMD_LEDS` | pattern (1 o) | sur event |

> Ces IDs/noms sont **indicatifs**. À arbitrer avec l'électronique, puis à figer dans le fichier source unique et à régénérer firmware + pont.

## Robustesse

- **Heartbeat** par carte (trame périodique) → le pont/watchdog détecte une carte muette.
- **Démarrage tolérant** : une carte absente dégrade sa fonction sans empêcher le robot de partir (ne pas reproduire le `oneshot`/`Requires` bloquant de l'ancien repo).
- Watchdog commande moteur (arrêt si flux interrompu) — à garder.
