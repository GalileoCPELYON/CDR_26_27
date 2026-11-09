# Galileo — robot principal CDR 2027

Dépôt du robot principal de l'équipe Galileo (CPE Lyon) pour la Coupe de France
de Robotique / Eurobot 2027.

| Dossier | Contenu |
|---|---|
| [`mechanical/`](mechanical/) | CAO SolidWorks du robot (assemblage racine `ROBOT.SLDASM`) |
| [`electronics/`](electronics/) | Projets KiCad, un dossier par carte |
| [`docs/`](docs/) | Règlement 2027 et références matériel |

## Logiciel : reprise de zéro

Le logiciel est repris proprement à partir du 9 novembre 2026. L'ancienne pile
(ROS 2, firmware de la carte moteurs, simulation Gazebo, 67 ADR) est conservée
telle quelle sur la branche `archive/soft-v1` et le tag `soft-v1` :

```bash
git switch archive/soft-v1          # consulter l'ancienne pile
git show soft-v1:software/...       # lire un fichier sans changer de branche
```

Première étape : un URDF détaillé du robot exporté depuis la CAO
(SolidWorks → URDF), voir [`CLAUDE.md`](CLAUDE.md).
