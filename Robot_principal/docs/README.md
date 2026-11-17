# Documentation

La documentation est organisée par responsabilité. Une information changeante
ne doit avoir qu’une page canonique ; les revues ponctuelles restent dans
l’historique Git une fois leurs conclusions intégrées.

## Commencer ici

1. [État actuel](project/status.md) — ce qui fonctionne vraiment et les limites
   connues.
2. [Architecture](design/architecture.md) — composants, flux d’exécution et
   transition simulation vers robot réel.
3. [Roadmap](project/roadmap.md) — ordre des prochaines capacités.

Le [README du dépôt](../README.md) contient l’installation, la construction et
les commandes de lancement.

## Design

- [Architecture](design/architecture.md) — vue d’ensemble canonique.
- [Décisions](design/decisions.md) — ADR, raisons et alternatives rejetées.
- [Schéma système](design/system-overview.svg) — vue graphique de la cible.

## Référence

- [Contrat HAL](reference/hal-contract.md) — comportements publics, autorité,
  sûreté et résultats.
- [Carte géométrique](reference/field-map.md) — implantation initiale, sources, symétrie et surimpression.
- [Frames](reference/frames.md) — repères, propriété de pose et namespaces.
- [Matériel](reference/hardware.md) — calcul, base, capteurs, cartes et bus.
- [Catalogue CAN](reference/can-catalog.md) — protocole filaire entre le Pi et les cartes : règles, trames, exigences.
- [Règlement 2027 et impact](reference/reglement-2027.md) — règlement officiel (thème 1.0, général 1.4) et FAQ, barème, exigences du thème et travaux à prévoir pour le robot principal.
- [FAQ 2027](reglement/faq-2027.md) — copie datée de toutes les questions et réponses de la FAQ officielle ; le site fait foi.
- [Runner de CI](reference/ci-runner.md) — machine auto-hébergée, provisionnement
  et exploitation de la CI.
- [Tests de la séquence de départ](reference/tests-sequence-depart.md) — commandes
  pour vérifier chaque cas, automatique et manuel.

## Pilotage du projet

- [État actuel](project/status.md) — unique page d’état changeante.
- [Roadmap](project/roadmap.md) — phases, jalons et risques à venir.
- [Conventions](project/conventions.md) — règles de contribution et sources de
  vérité.
- [Audit ROS 2](project/audit-ros2.md) — défauts, duplications et sur-ingénierie
  relevés, avec plan de remédiation ; mis à jour sur place.

## Règles d’entretien

- Mettre les capacités présentes et les mesures courantes uniquement dans
  `project/status.md`.
- Ajouter une ADR seulement pour une décision structurante durable.
- Mettre à jour le contrat HAL et ses deux backends dans le même changement.
- Intégrer les conclusions durables d’un audit aux pages canoniques ; ne pas
  conserver un rapport daté devenu obsolète.
- Vérifier les liens relatifs après tout déplacement.
