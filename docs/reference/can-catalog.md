# Catalogue CAN

Le catalogue CAN est **le HAL au niveau fil** : la liste des trames que le Pi
et les cartes s'échangent, et la façon de lire chacune. Décision et
alternatives : ADR-048.

> **Statut : v0, carte moteurs seulement.** Le catalogue est écrit, vérifié et
> testé ; `galileo_hal_can` le sert côté Pi (ADR-049) et le firmware de la
> carte moteurs le parle (ADR-050). Les deux côtés tournent ensemble sur une
> interface `vcan`, le firmware compilé pour le PC (ADR-051), jamais encore sur
> un vrai bus. Le recalage, les cartes actionneurs et match I/O restent à
> ajouter (voir [Hors v0](#hors-v0)).

## Une source, deux codecs

L'unique définition est
[`galileo_can_catalog/config/catalog.yaml`](../../software/ros2_ws/src/galileo_can_catalog/config/catalog.yaml).
Chaque trame y porte son nœud, sa classe, ses champs (type, échelle, unité,
arrondi) et la description de sa sémantique. Pour changer une trame, on
modifie ce fichier et rien d'autre.

| Côté | Comment il obtient le protocole |
|---|---|
| Pi (`galileo_hal_can`, outils) | `galileo_can_catalog` charge et vérifie le YAML, puis encode et décode à l'exécution : `load_catalog().message('drive_grant').encode({...})`, `catalog.decode(can_id, data)` |
| Firmwares STM32 | La compilation lance `can_catalog generate-c <dossier>`, qui écrit `can_catalog.h` et `can_catalog.c` (jamais commités) : une struct, un `encode` et un `decode` par trame, et les bornes physiques `CC_<TRAME>_<CHAMP>_MIN`/`_MAX` des champs à l'échelle |

Les deux codecs quantifient avec la même arithmétique. Un test de la CI compile
le C généré avec les options du firmware (`-Wconversion -Wdouble-promotion
-Werror`) et vérifie qu'il produit et lit les mêmes octets que Python, et qu'il
refuse les mêmes trames.

Pour ajouter le codec à un firmware, on fait comme pour `robot_params.h` : une
commande CMake lance le générateur avec le catalogue du dépôt (voir
`software/firmware/motors_g473/CMakeLists.txt`), par exemple
`python3 -m galileo_can_catalog.cli --catalog <dépôt>/software/ros2_ws/src/galileo_can_catalog/config/catalog.yaml generate-c <build>/generated`,
avec `PYTHONPATH` pointé sur `software/ros2_ws/src/galileo_can_catalog`. Seul
PyYAML est requis.

Outil en ligne de commande :

```sh
ros2 run galileo_can_catalog can_catalog list              # toutes les trames, par identifiant
candump can0 | ros2 run galileo_can_catalog can_catalog decode   # une capture, décodée
```

## Règles du fil

Le chargement refuse un fichier qui enfreint l'une de ces règles :

- **CAN classique**, identifiants 11 bits, 8 octets de données au plus,
  little-endian, champs alignés sur l'octet (`u8`, `i8`, `u16`, `i16`, `u32`,
  `i32`, `bool`, `enum`, `flags8`, `flags16`).
- **Identifiant = classe << 8 | nœud << 4 | index.** L'identifiant le plus bas
  gagne l'arbitrage. La classe donne donc la même priorité aux mêmes rôles sur
  toutes les cartes :

  | Classe | Code | Émetteur | Rôle |
  |---|---|---|---|
  | `grant` | 0 | Pi | droit de rouler |
  | `command` | 1 | Pi | ordres et ouverture du lien |
  | `reply` | 2 | carte | réponses et statut de mouvement |
  | `state` | 3 | carte | estimation de pose |
  | `heartbeat` | 6 | carte | vie, identité, profil, santé |

  Nœuds : `motors` = 1. Le nœud 0 est réservé à une diffusion future vers
  toutes les cartes, et `0x7F0`-`0x7FF` aux trames de diagnostic de bring-up.
- **Valeur physique = entier × échelle**, arrondie comme le déclare le champ :
  `nearest` par défaut, ex æquo loin de zéro. Une **limite** arrondit `down`
  (plafonds, durée du droit de rouler, profil) et une **borne d'erreur**
  arrondit `up` (enveloppes, sigma) : la quantification ne relève jamais une
  limite et ne resserre jamais une incertitude. Une valeur hors plage ou non
  finie est refusée, jamais écrêtée.
- **Zéro réservé** dans chaque énumération (`unknown`) et dans chaque champ
  `nonzero` (`txn`, `req`, `nonce`, `boot_id`). L'émetteur ne l'écrit jamais
  et le récepteur refuse la trame : une charge utile à zéro ne se lit jamais
  comme un verdict ou un identifiant (ADR-023). Une valeur d'énumération non
  déclarée, un `bool` différent de 0 et 1, un bit de drapeau non déclaré et
  une longueur inattendue sont refusés de même.
- **Trames jointes** (`completes`) : quand une commande ne tient pas dans
  8 octets, sa première trame porte la même clé et un identifiant plus bas.
- **Empreinte.** Un CRC-32 du contenu fil (pas des descriptions) identifie le
  catalogue : `CC_FINGERPRINT` en C, `catalog.fingerprint` en Python.

## Ce que la frontière backend impose

`galileo_hal_can` implémente `MotionBackend` de `galileo_hal_core`
(ADR-034, ADR-049). Chaque élément de la frontière a ses trames :

| Frontière | Trames |
|---|---|
| démarrage du backend | `link_open` → `link_ack`, puis `motors_identity` et `motors_profile` |
| `estimate()` | `estimate_pose`, `estimate_twist`, `estimate_bounds`, `estimate_sigma` (même `stamp_ms`), plus `correction` de la révision portée par `estimate_twist` |
| `nominal_limits`, `distance_tolerance`, `angle_tolerance` | `motors_profile`, envoyé par la carte |
| `begin(motion, limits)` | `motion_caps` puis `motion_goto`, `motion_rotate` ou `motion_translate`, même `txn` |
| `step()` | `motion_status` du `txn` : `running` (phase, restes), puis `succeeded`, `blocked`, `stopped`, `rejected` ou `failed`, avec la cause |
| `grant(session, valid_until, allowed)` | `drive_grant(txn, allowed, duration)` ; `allowed=false` arrête et oublie |
| `declare_pose(pose, bounds)` | `pose_bounds` puis `pose_declare`, même `req` → `pose_declared(revision)` |
| défauts et santé | `motors_heartbeat` (vie, `boot_id`, moteurs, IMU), `motors_health` (autotest, batterie) |

La lease, les permissions, l'e-stop logiciel et le statut restent sur le Pi.

## Exigences de protocole

| Exigence | Où elle est tenue |
|---|---|
| Version, identifiant de boot, négociation avant d'autoriser les moteurs | Catalogue : empreinte dans `link_open`, refus `catalog_mismatch` ; `boot_id` dans `link_ack` et le heartbeat |
| Corrélation admission, feedback, résultat | Catalogue : `txn` de `motion_caps` à `motion_status`, `req` de `pose_bounds` à `pose_declared` |
| Commande répétée sans double effet | Catalogue (sémantique) et firmware : un `txn` ou un `req` déjà reçu est répondu, pas réexécuté |
| Annulation distincte de l'e-stop | `drive_grant(allowed=false)` ; l'arrêt matériel reste le BAU |
| Propriété expirante appliquée sur le MCU | `drive_grant.duration`, comptée à la réception ; le firmware arrête seul (lease, ADR-045) |
| Pose, correction et révision cohérentes | Catalogue : quatre trames de même `stamp_ms` et `correction` envoyée avant ; `galileo_hal_can` assemble |
| Conversion d'horloge, dates de mesure, wrap | Catalogue : `stamp_ms` (16 bits) et `uptime_ms` (32 bits) en ms carte ; `galileo_hal_can` convertit en temps ROS, jamais l'inverse |
| Résultat terminal consultable après une perte | Catalogue : `motion_status` répété à 10 Hz |
| Reconnexion sans replay | `link_open` fait tout oublier à la carte ; `galileo_hal_can` ne renvoie aucun ancien goal |
| Watchdog et cartes muettes | Heartbeat à 10 Hz ; `galileo_hal_can` déclare la carte perdue |
| Tests encode/decode, doublons, ordre, obsolescence | Codec : tests du paquet. Doublons, réordonnancement, perte, reboot, silence : tests de `galileo_hal_can` contre une fausse carte. Firmware : tests PC face à un faux Pi et binaire ARM sous Renode (ADR-050). Ensemble : `HalNode` face au firmware sur `vcan` (ADR-051), lien, déclaration, `GoToPose`, droit de rouler expiré, arrêt d'urgence, redémarrage. Saturation du bus et temps à 500 kbit/s : à tester sur un vrai bus |

## Charge du bus

La carte moteurs occupe **7,0 %** du bus à 500 kbit/s, en comptant le pire cas
de bourrage et en supposant le droit de rouler renouvelé en permanence. Il
reste donc largement de quoi accueillir les deux autres cartes. Un test garde
cette charge sous 10 %. La valeur courante est affichée par
`can_catalog list`.

- **Attention bus mixte** : CAN classique et FD ne cohabitent pas sur un même
  bus. Passer au FD imposerait que tous les nœuds soient FDCAN, Pi compris
  ([matériel](hardware.md)).
- Le débit de 500 kbit/s est provisoire, comme celui du bus robot du firmware.

## Hors v0

- **Recalage contre un bord.** Il faut d'abord décider, avec le firmware, qui
  calcule la correction de contact : la carte, à partir d'une géométrie de
  contact envoyée par le Pi, ou le Pi, à partir d'un arrêt sur blocage
  rapporté par la carte. Le profil d'accostage sera documenté ici à ce
  moment-là (ADR-018). D'ici là, `last_contact_*` reste vide côté CAN.
- **Cartes actionneurs et match I/O** (tirette, LEDs), et un arrêt diffusé
  à toutes les cartes pour couper les actionneurs à la fin du match. La
  couleur n'aura pas de trame : `galileo_match` en est la seule autorité,
  réglée depuis l'écran (ADR-029).
- **Empreinte de configuration** : vérifier que le firmware a été compilé avec
  le même `robot.yaml` que le Pi.
- **Démarrage selon criticité** : la carte moteurs est obligatoire ; une carte
  réellement optionnelle pourra dégrader sa fonction sans empêcher
  l'activation.
