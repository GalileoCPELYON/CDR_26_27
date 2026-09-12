# Durcissement de la fondation ROS — v0.2

Cette révision traite les neuf défauts de la
[revue du 11 septembre](architecture_review_2026-09-11.md). Elle conserve les
neuf packages, le contrôleur pur, la frontière HAL et les bringups séparés.
Le [contrat HAL](hal_contract.md) est la référence des comportements courants ;
ADR-022 révise les hypothèses historiques de recalage et de navigation.

## Traçabilité des corrections

| Défaut revu | Correction | Vérification |
|---|---|---|
| E-stop dépassé par une commande en vol | Décision finale et publication sous le même verrou ; commandes privées séquencées et expirantes | Entrelacement forcé de deux threads, e-stop et watchdog Gazebo |
| Tout blocage assimilé au mur | Zones, portée et fenêtres de plausibilité ; `CONTACT_UNCONFIRMED` ou `CONTACT_INFERRED` avec incertitude conservée | Blocage précoce de 37,5 cm, cap incompatible, enveloppe conservée ; routines physiques sur les deux couleurs |
| Attentes de navigation sans borne | Échéances pour chaque RPC, lease expirante sur la route et récupération explicite | Futures qui ne terminent jamais ; expiration de propriété mesurée sur le drive Gazebo |
| Exception laissant un goal enfant actif | Transaction conservant future, handle et résultat jusqu'au nettoyage | Exception après acceptation, annulation et résultat drainé ; admission perdue |
| Doublons rafraîchissant l'odométrie | Date source strictement croissante avant intégration et mise à jour de fraîcheur | Doublons, réordonnancement, quaternion invalide, reset source |
| TF ancien et absence de barrière consommateur | `LocalizationState` cohérent, double contrôle d'âge, session et révision dans le contrat | Donnée ancienne reçue récemment, doublons, goal en avance de révision, routine attendant la révision reçue |
| Tous les rejets traduits en obstacle | `HAL_REJECTED`, codes distincts de transport/autorité/pose | Rejet d'admission sans `BLOCKED` inventé |
| Certitude implicite/covariance nulle | Enveloppes explicites selon le modèle simulé, covariance indicative non nulle, aucune réduction lors d'inférence | Conservation des possibilités avant/après recentrage et axes non observés |
| Géométrie couplée aux hypothèses du simulateur | Garde au sol et face avant explicites, hauteur de caster indépendante, rayon tenant compte de l'axe décentré | Génération URDF/SDF, petite roue porteuse et face de contact décentrée |

Les cas négatifs de contact sont des tests de logique, pas des essais physiques
avec adversaire. La simulation utilise les incréments de pose du châssis pour
émuler l'odométrie indépendante des roues motrices ; son modèle ne reproduit pas
tous les défauts réels de roues libres, sol ou IMU.

## Migration

1. Reconstruire toutes les interfaces et leurs consommateurs ; arrêter les
   anciens nœuds avant d'utiliser la v0.2. Tous les packages passent à `0.2.0`.
2. Migrer les configurations vers `schema_version: 2` : ajouter `docking` pour
   chaque bord, `ground_clearance` et `front_contact_offset`. Les exemples
   fournis sont déjà migrés. Les schémas refusent une ancienne version.
3. Les clients autonomes acquièrent une lease de session pour leur manœuvre et
   la renouvellent avec au plus une requête en vol. Ils transmettent le token à
   chaque primitive et le libèrent à la fin. La navigation le fait déjà.
4. Après recalage, attendre dans `localization/state` la session/révision du
   résultat. Un `NavigateTo` peut exiger ces champs. Traiter explicitement
   `CONTACT_INFERRED` comme une hypothèse de pose, sans précision garantie.
5. Une perte de transport verrouille la navigation. Après retour du HAL et pose
   fraîche, appeler `navigation/recover` ; une réponse négative exige de résoudre
   l'occupation ou la fraîcheur, pas de relancer automatiquement la route.

`namespace:=team/robot` isole noms ROS, frames et partition Gazebo. Il permet
plusieurs mondes indépendants ; partager un monde entre robots demanderait un
autre launch qui possède explicitement ce monde et son horloge.

## Préparer les fonctionnalités suivantes

Ces points définissent les conditions d'intégration ; ils ne sont pas présentés
comme des fonctionnalités déjà implémentées.

| Fonction future | Contrat à respecter avant activation |
|---|---|
| Match, tirette et fin de temps | Configurer une source `match` obligatoire ; aucun accord avant autorisation de départ, échéance monotone et arrêt à la fin, réarmement explicite |
| Perception et adversaires | Source `perception` indépendante ; données périmées retirent l'accord. Ajouter une intention publique pour **toutes** les primitives (direction, rotation, empreinte balayée, session/goal), puis tester marche arrière et accostage. Un simple veto ne remplace pas un planificateur d'évitement |
| Stratégie/BT | Garder une lease pour une séquence indivisible et définir sa politique de récupération. Ne pas interpréter `BLOCKED` comme l'identité d'un adversaire, ni `CONTACT_INFERRED` comme une certification de localisation |
| Actionneurs longs | Introduire un contrat avec acceptation, progression, résultat terminal, annulation, session et ressources occupées. Un service qui acquitte une consigne ne prouve pas son achèvement physique |
| Charge, bras ou mécanisme déployé | Profil géométrique/version explicite ; empreinte, garde au sol, centre de masse et limites de mouvement changent ensemble. Refuser un profil inconnu et empêcher le changement pendant une trajectoire non revalidée |
| Manœuvre de précision | Exprimer une tolérance requise et vérifier l'incertitude avant engagement. Une mesure indépendante ou une validation mécanique est nécessaire pour réduire la confiance après docking |
| Firmware et HAL CAN | Appliquer propriété/expiration et arrêt sur le MCU, négocier session/version/configuration, assembler pose/révision atomiquement et tester reboot/pertes. Voir `can_catalog.md` |

Aucun faux producteur de match/perception, capteur de contact, HAL CAN ou pilote
actionneur n'a été ajouté. Le bringup matériel reste indisponible explicitement.
Le vide dans `safety.required_permits` convient uniquement au POC sans ces
composants ; intégrer le match/perception exige de les rendre obligatoires.

## Validation et limites

La validation locale utilise le conteneur ROS 2 Lyrical `galileo-ci` avec un
workspace de build isolé, et le dépôt monté en lecture seule. Elle comprend
compilation, typage, lint, tests unitaires, contrat Gazebo sur jaune/bleu,
routines avec/sans recalage et test de namespace/lease. Les résultats et versions mesurés sont consignés ci-dessous.

La CI exécute qualité et acceptation sur runners natifs x86-64 et ARM64 ; ces
jobs doivent encore être exécutés par GitHub sur cette révision. Le build local
ne prouve pas leur résultat. L'ID de l'image et l'inventaire apt testés sont
archivés par job. Les paquets apt ne sont pas figés : avant une release robot,
publier et déployer le digest exact d'une image validée, avec le firmware et la
configuration correspondants.

Le `SIGSEGV` occasionnel de `ros_gz_bridge` pendant l'arrêt global reste une
limite externe observée, documentée dans `status.md`. Les tests vérifient l'arrêt
du drive, le crash HAL et le redémarrage du simulateur ; ils ne transforment pas
ce défaut de dépendance en terminaison propre de tous les processus.


### Exécution locale du 11 septembre 2026

- Plateforme : Linux `aarch64`, Python 3.14.4, ROS 2 Lyrical.
- Image testée : `sha256:1a3ec45b6e7a319a7dcbe04a872cebd1052e50bdb98ebf81a6264b593767bd3d`.
- `rclpy` : `10.0.10-1resolute.20260606.032133` ; `ros_gz_bridge` :
  `3.0.9-1resolute.20260731.040925`.
- `rosdep check --from-paths src --ignore-src` : toutes les dépendances satisfaites.
- Compilation des neuf packages et suite complète : **158 tests, 0 erreur,
  0 échec, 0 ignoré**. Après la dernière correction de diagnostic et son test
  de reset source, les 42 tests HAL repassent ; résultat agrégé final :
  **159 tests, 0 erreur, 0 échec, 0 ignoré**.
- Tests de modèles générés, contrat HAL sur les deux côtés, namespace imbriqué
  avec perte de lease, et routines complètes avec/sans recalage : réussis.

| Côté | Erreur finale sans recalage | Erreur finale avec recalage | Cap final avec recalage |
|---|---|---|---|
| Jaune | 0,1263 m | 0,0189 m | 0,0373 rad |
| Bleu | 0,0926 m | 0,0105 m | 0,0029 rad |

Tolérances d'acceptation : 0,035 m et 0,050 rad, avec amélioration minimale d'un
facteur deux. Les nombres mesurés décrivent ces scénarios et ce modèle.
