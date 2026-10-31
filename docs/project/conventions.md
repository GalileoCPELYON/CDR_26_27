# Conventions & discipline anti-rechute

Ces règles ne sont **pas optionnelles** : chacune répare un défaut concret
observé dans l’ancien dépôt. Les outils de contribution doivent les respecter et
refuser de les contourner sans discussion explicite.

## Code & branches

- **Zéro code mort dans `main`.** Pas de nœud commenté dans un launch, pas de config non référencée, pas de doublon. Le travail non terminé ou dormant vit sur une **branche**, jamais en commentaire dans la ligne principale.
- **Pas de doublon de logique** (ex. ancien : filtre arène en C++ *et* en Python). Une implémentation, une seule.
- **Langues.** Code, commentaires du code, identifiants et fichiers de données (`robot.yaml`, thèmes : lieux, séquences, paramètres, actionneurs, positions) en **anglais**. Documentation, commentaires des contrats de `galileo_interfaces` et textes affichés à l'opérateur (écran, éditeur) en **français**.
- **Pas de dérive commentaire ↔ valeur.** Les valeurs vivent dans le YAML ; on ne laisse pas un commentaire dire « 0.5 » quand la valeur est `1.0`. Si une explication est nécessaire, elle doit rester vraie ou être supprimée.

## Source unique de vérité

- **Configuration de domaine partagée** → un seul paquet `galileo_config`, avec
  `field.yaml` pour la table/pose canonique et `robot.yaml` pour la mécanique.
  La pose bleue et les entrées Xacro sont générées par la bibliothèque validée,
  jamais recopiées dans un launch ou un test.
- Les profils de mouvement et d'accostage de la carte moteurs sont dans
  `robot.yaml` (`robot.motion`, `robot.docking`), compilés dans le firmware et
  lus par l'éditeur ; les périodes et délais du contrat HAL, dans
  `galileo_hal_core/config/hal_contract.yaml` (ADR-057).
- **Protocole CAN** → un seul fichier source (`galileo_can_catalog/config/catalog.yaml`), lu par le pont et compilé dans les firmwares (ADR-048).
- Les topics `/sim/*` sont privés au backend simulation. Aucun paquet métier ne
  doit les consommer ; le remplacement réel reste limité au HAL.

## Topics & autorité

- **Une seule autorité par topic.** Un capteur publie son état ; une commande IHM passe par un **service** dédié, jamais en réémettant le topic capteur. (Ancien défaut : dashboard et GPIO publiant tous deux `/switch_*`.)
- Les couches métier communiquent par **interfaces** (actions/services/topics), pas par import de paquet.

## Manifestes & build

- Chaque `package.xml` a un **vrai** `description`, `license`, `maintainer` (jamais `TODO`) et déclare **toutes** ses dépendances (`exec_depend` inclus). (Ancien défaut : manifestes incomplets/incohérents.)
- Build en `Release`. Surveiller l'OOM sur Pi (limiter les workers si besoin).
- Pas de fichier au nom contenant une espace (ancien défaut réel).

## Tests & CI

- **Tests unitaires** sur la logique pure : symétrie couleur, maths de pose, encode/decode CAN, conditions des feuilles BT, machine d'états du match.
- CI : `colcon build` + `colcon test` + lint **obligatoires** avant merge. (Ancien repo : aucun test custom.)

## Robustesse opérationnelle

- **Watchdog actif** (pas seulement un affichage). Un nœud surveille la liveness (HAL, localisation, heartbeats CAN) et **agit** (arrêt sûr). (Ancien défaut : le dashboard *affichait* seulement, et surveillait un topic inexistant.)
- **Démarrage selon criticité** : moteur, e-stop et watchdog manquants empêchent
  l’activation. Une carte réellement optionnelle peut dégrader uniquement sa
  fonction. Ne jamais masquer l’absence d’un composant de sûreté.
- **Indicateurs corrects** : surveiller les topics qui existent réellement (ancien défaut : santé sur `/odom` inexistant).

## Documentation

- Toute décision d'architecture → entrée dans `docs/design/decisions.md` (ADR), avec alternatives rejetées.
- Tout changement du contrat HAL → mis à jour dans `docs/reference/hal-contract.md` **et** répercuté sim + can.
- Garder `CLAUDE.md` et `docs/README.md` à jour comme points d'entrée.

## Style ROS 2

- Préfixe paquets : `galileo_`.
- Noms, sémantique et autorités de frames documentés dans `docs/reference/frames.md`.
- Python : `ament_python` + docstrings (l'ancien code Python était clair, à conserver comme standard). C++ là où le temps-réel/perf le justifie (perception LiDAR, feuilles BT).
