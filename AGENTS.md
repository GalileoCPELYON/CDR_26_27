# Dépôt Galileo CPE Lyon — Coupe de France de Robotique 2027

Deux projets dans ce dépôt :

- `Robot_principal/` : le robot principal (logiciel ROS 2, firmwares, CAO SolidWorks,
  électronique, documentation). Ses règles et son contexte sont dans
  `Robot_principal/CLAUDE.md` : lis ce fichier en entier avant de travailler dans `Robot_principal/`.
- `PAMI/` : les PAMI, développés par une autre sous-équipe (hors périmètre du robot principal).

Les chemins cités dans `Robot_principal/` (`docs/`, `software/`, `mechanical/`…) sont relatifs à
`Robot_principal/`. Les commandes `docker` se lancent depuis cette racine et montent
`Robot_principal/` sur `/workspace` (section 8 de `Robot_principal/CLAUDE.md`). `.gitattributes`,
`.gitignore`, `.dockerignore`, `.devcontainer/` et `.github/` restent à la racine et couvrent les
deux projets.
