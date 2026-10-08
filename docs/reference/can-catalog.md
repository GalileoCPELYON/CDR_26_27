# Catalogue CAN (principe + gabarit)

> **Statut : gabarit.** Les IDs et layouts exacts seront définis avec l'électronique. Ce document fige le **principe** et donne une trame de départ.

> **Important POC :** aucun tableau ci-dessous n'est un protocole implémentable
> ou figé. La conception fil est différée à la Phase 4 ; le bringup robot reste
> indisponible jusque-là.

## Principe : une source unique

Le catalogue CAN est **le HAL au niveau fil**. Pour éviter la dérive entre firmware et pont (un défaut classique), on le décrit dans **un seul fichier** (`software/firmware/can_catalog/`, au format DBC ou YAML) qui **génère** :
- les structs/parseurs côté **firmware** (G473, G0B1) ;
- le **mapping** côté pont `galileo_hal_can` (trame CAN ↔ action/topic ROS2).

Ainsi, modifier une trame = modifier un seul endroit. C'est ce qui restitue l'avantage « source unique de vérité » qu'aurait offert micro-ROS (cf. [`design/decisions.md`](../design/decisions.md), ADR-001).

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
| `0x030` | Moteurs | Pont (Pi) | `STATE_ODOM` | pose locale continue x, y, θ | ~50–100 Hz |
| `0x032` | Moteurs | Pont (Pi) | `STATE_MAP_CORRECTION` | correction table ou pose corrigée | sur changement + périodique |
| `0x031` | Moteurs | Pont (Pi) | `STATE_MOTION` | phase (1 o), flags atteint/bloqué | sur changement |
| `0x040` | Pont (Pi) | Actionneurs | `CMD_ACTUATOR` | id (2 o), value (4 o) | sur event |
| `0x050` | Match I/O | Pont (Pi) | `STATE_TIRETTE` | état (1 o) | sur changement + 1 Hz |
| `0x052` | Pont (Pi) | Match I/O | `CMD_LEDS` | pattern (1 o) | sur event |

> La couleur n'a pas d'interrupteur : `galileo_match` en est la seule autorité,
> réglée depuis l'écran (ADR-029).

> Ces IDs/noms sont **indicatifs**. À arbitrer avec l'électronique, puis à figer dans le fichier source unique et à régénérer firmware + pont.

## Ce que la frontière backend impose

`galileo_hal_can` implémentera `MotionBackend` et `Mechanisms` de
`galileo_hal_core` (ADR-034, tableau dans le [contrat HAL](hal-contract.md#frontière-matérielle)).
Chaque ligne de ce tableau doit avoir ses trames : estimation cohérente et
révisée, lancement d'un mouvement et son issue, autorisation de rouler avec
échéance appliquée par le G473, déclaration de pose, cible et mesure
d'actionneur. Chaque mouvement porte aussi ses plafonds d'allure (vitesses et
accélérations, freinage compris, ADR-047), que le G473 applique sous son
propre profil sans jamais l'élever. Le catalogue n'a rien d'autre à transporter pour le contrat ;
lease, permissions et statut restent sur le Pi.

## Robustesse

- **Heartbeat** par carte (trame périodique) → le pont/watchdog détecte une carte muette.
- **Démarrage selon criticité** : carte moteurs, chaîne d'e-stop et watchdog sont
  obligatoires et bloquent l'activation s'ils manquent. Une carte optionnelle
  (actionneur non utilisé par la stratégie, LEDs) peut dégrader sa fonction sans
  empêcher le démarrage.
- Watchdog commande moteur (arrêt si flux interrompu) — à garder.

Avant de figer ou générer le catalogue Phase 4, ajouter obligatoirement :

- identifiant de transaction/goal pour corréler commandes et réponses ;
- acquittement explicite et politique retry/timeout ;
- commande d'annulation distincte de l'e-stop ;
- identifiant de boot/session pour rejeter un état ancien après redémarrage ;
- version de protocole et négociation de capacités ;
- corrélation des réponses de services actionneurs/LEDs ;
- tests encode/decode, doublons, ordre inversé et réponses obsolètes.

## Exigences transactionnelles v0.2 pour la Phase 4

Les nouveaux services ROS sont exécutables en simulation ; les convertir en
trames reste un travail firmware/Pi à réaliser avant activation matérielle :

- négocier version, identifiant de boot, capacités et empreinte de configuration
  avant d'autoriser les moteurs ; un changement de boot invalide goals et leases ;
- corréler admission, feedback, annulation et résultat par session + transaction ;
  dédupliquer une commande répétée sans exécuter deux fois son effet ;
- associer chaque mouvement à une propriété expirante appliquée **sur le MCU** ;
  les pertes de Pi, de bus et de renouvellement arrêtent sans dépendre de ROS ;
- transporter pose, correction et révision comme un état cohérent (assemblage
  atomique si plusieurs trames), dater à la mesure et détecter pertes/retards ;
- documenter conversion d'horloge, incertitude de synchronisation, wrap des
  compteurs et ordre de priorité arrêt/annulation/commande ; ne pas copier un
  timestamp monotone Python dans une horloge MCU indépendante ;
- servir `InitializePose` : réinitialiser l'état du G473 sur la pose déclarée
  (correction et enveloppe, révision incrémentée), refuser pendant un mouvement
  ou sans la propriété courante, et ne répondre qu'une fois l'état publié ;
- rendre les résultats terminaux consultables après une réponse perdue ;
  une reconnexion réconcilie puis reste arrêtée, sans replay automatique ;
- tester ces propriétés avec pertes, doublons, réordonnancement, reboot et
  saturation du bus avant de déclarer le backend compatible v0.2.
