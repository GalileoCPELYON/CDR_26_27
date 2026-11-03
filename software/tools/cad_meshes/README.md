# Meshes de l'URDF depuis la CAO

`generate_meshes.py` transforme l'export STEP de `mechanical/ROBOT.SLDASM` en
visuels de `galileo_description` : un STL par lien et par matière, dans le
repère du lien que le xacro place d'après `robot.yaml` (ADR-059).

## Régénérer

1. Dans SolidWorks, ouvrir `ROBOT.SLDASM`, *Fichier > Enregistrer sous*,
   type *STEP AP214*, hors du dépôt (le STEP n'est pas versionné).
2. Reporter dans `robot.yaml` toute cote de la CAO qui a changé (roues, roues
   folles, empreinte, plaque) : les meshes se placent sur ses repères.
3. Dans un environnement Python :

   ```bash
   pip install cadquery-ocp trimesh fast-simplification numpy pyyaml
   python3 generate_meshes.py ROBOT.step \
       ../../ros2_ws/src/galileo_config/config/robot.yaml \
       ../../ros2_ws/src/galileo_description/meshes
   ```

Une pièce nouvelle s'ajoute à `PARTS` (préfixe de son nom, lien, matière),
faute de quoi le script s'arrête. La hauteur de l'ascenseur dans la CAO est
indifférente : elle est lue sur la plaque à ventouses et retirée.
