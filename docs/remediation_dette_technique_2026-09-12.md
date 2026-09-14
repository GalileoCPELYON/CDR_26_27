# Remédiation de la dette technique — 12 septembre 2026

Ce document suit l'implémentation des constats D01 à D16 de
[`audit_dette_technique_2026-09-12.md`](audit_dette_technique_2026-09-12.md).
Les interfaces publiques de mouvement restent compatibles ; les deux services
d'autorité gagnent seulement une constante de durée maximale dans leur contrat.

| Dette | État | Changement réalisé |
|---|---|---|
| D01 | Corrigée | L'état de mouvement mémorise les générations d'e-stop, d'autorité et de défaut. Un acquittement permet un nouveau goal, jamais la reprise de l'ancien. |
| D02 | Corrigée | Les paramètres chargés au démarrage du HAL, du watchdog et de la navigation sont déclarés en lecture seule. Les valeurs de repli opérationnelles ont été retirées du code. |
| D03 | Corrigée | La fraîcheur HAL combine l'âge de réception monotone et l'âge de la date source ROS. Une horloge non initialisée, une mesure future ou ancienne interdit le mouvement. |
| D04 | Corrigée | Toute rotation significative de `Rotate`, `GoToPose` ou du recalage exige la place pour le cercle d'empreinte complet. Les translations de dégagement restent possibles. |
| D05 | Corrigée | Le HAL possède l'unique deadline monotone de la manœuvre. Le contrôleur utilise les dates des mesures pour évaluer la progression et n'a plus de timeout concurrent. |
| D06 | Corrigée | L'incertitude avance avec la norme de l'incrément plan x/y. Pose, correction et covariance sont capturées sous le même verrou. |
| D07 | Corrigée | Le crash HAL est vérifié sur un robot ayant réellement démarré, puis sur sa vitesse et sa pose après stabilisation. Chaque variante waypoint utilise un Gazebo neuf. La pose absolue de spawn est lue directement sur `/world/table/pose/info`. |
| D08 | Corrigée au périmètre utile | La déclaration, le chargement et la validation forment un snapshot de configuration dédié ; les invariants transversaux de mouvement sont regroupés dans `MotionState`. Le node conserve l'adaptation ROS, la localisation simulée et l'orchestration des actions afin d'éviter une couche générique sans second backend. |
| D09 | Corrigée | `command_timeout` n'existe qu'une fois dans le profil YAML partagé. Les durées maximales de lease/permit viennent des interfaces. Les timings navigation vivent dans son YAML et l'axe de symétrie est dérivé de la table. |
| D10 | Corrigée | Les mappings de configuration sont immuables et le rayon conservateur englobe châssis, roues et roulettes. Les fixtures utilisent la face de contact canonique. |
| D11 | Corrigée | L'import Ament est reporté au point d'accès aux fichiers installés. La classification pure du recalage ne dépend plus des messages ROS générés. |
| D12 | Corrigée | Le contrat partagé accepte un namespace, préfixe les frames, vérifie lease et endpoints, attend des états plus récents et mesure le recalage depuis un snapshot `LocalizationState` cohérent. Les capacités absentes restent une assertion propre au POC simulation. |
| D13 | Corrigée | Le state publisher est critique, l'échec du spawner arrête le launch et une sonde one-shot impose l'état `HAL READY` sous dix secondes. La fin normale des processus de préparation n'arrête pas le système. |
| D14 | Supprimée | `arrival_tolerance`, sa branche sans effet et sa validation ont été retirées. |
| D15 | Corrigée | Les documents d'architecture, commentaires d'horloge et descriptions d'interfaces ont été réalignés sur le contrat actuel. |
| D16 | Corrigée | La propriété interne sans lecteur, les affectations mortes et les dépendances navigation inutilisées ont été supprimées. |

## Validation exécutée

- Reconstruction Release des neuf packages : réussie.
- Suite globale ROS 2 : **165 tests, 0 erreur, 0 échec, 0 ignoré** après
  agrégation finale.
- Contrat complet Gazebo : jaune et bleu, réussi.
- Contrat complet dans le namespace imbriqué `isolation/robot`, puis expiration
  de propriété : réussi.
- Waypoints dans quatre simulateurs indépendants : jaune/bleu, avec/sans
  recalage, réussis.
- Erreur de position finale mesurée : 9,60–11,79 cm sans recalage ; 1,17–1,66 cm
  avec recalage, pour une tolérance de mission de 3,5 cm.
- Contrôles `flake8`, `pep257`, XML, CMake, copyright et validation SDF/URDF :
  réussis.
- `git diff --check` : réussi.

## Limite externe conservée

Les processus `ros_gz_bridge/parameter_bridge` de ROS 2 Lyrical peuvent encore
terminer par `SIGSEGV` après réception du `SIGINT` d'arrêt global. Le processus
touché varie entre les exécutions, après l'arrêt du mouvement, et tous les tests
de redémarrage restent verts. Le launch garde donc les ponts séparés et les
traite comme critiques en fonctionnement. Modifier notre architecture pour
masquer ce défaut de terminaison amont ajouterait de la complexité sans améliorer
la sûreté du robot.
