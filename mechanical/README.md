# Mécanique — CAO SolidWorks

Un dossier par sous-ensemble du robot principal :

| Dossier | Contenu |
|---|---|
| `Chassis/` | base roulante, profilés 20×20 |
| `Groupe moteur/` | moteur pas-à-pas, roue, moyeu, support |
| `Encodeurs/` | roues folles d'odométrie, encodeurs, guidage |
| `Actionneurs/` | module ventouses, pompes |
| `Capteurs/` | capteurs fin de course |

Les assemblages (`.SLDASM`) retrouvent leurs pièces par chemin relatif : ne pas
renommer ni déplacer un fichier ou un dossier depuis l'explorateur. Pour
réorganiser, utiliser *Pack and Go* ou *Renommer* dans SolidWorks, qui mettent
à jour les références.

Les dimensions utiles au logiciel ne se lisent pas ici : leur source unique est
`software/ros2_ws/src/galileo_config/config/robot.yaml`.
