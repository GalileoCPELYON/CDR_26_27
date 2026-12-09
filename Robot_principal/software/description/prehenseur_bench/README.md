# Banc Gazebo du préhenseur mécanique

Ce banc vérifie dans Gazebo que la **tête** (pont, doigt, roulis, ascenseur) et les **tenailles**
de `mechanical/prehenseur` font ce qu'on attend d'elles : prendre une pile de carrière en mur, et
prendre, dresser et poser une pierre en pilier de porte. Il tourne sur le robot de la CAO, à côté
de la simulation du robot : `galileo_description` garde la pince à ventouses (ADR-068 à 076).
Passer le logiciel à ce préhenseur demandera une ADR.

## Chaîne

1. **Extraction** (Windows, SolidWorks ouvert) : `sw2robot-web.exe`, Open… →
   `mechanical/ROBOT.SLDASM`. Sortie dans `%TEMP%\sw2robot\output\ROBOT`.
2. **Modèle** (Windows, Python avec numpy, trimesh et pyyaml) :

   ```powershell
   py software/description/prehenseur_bench/export_bench.py
   py software/description/prehenseur_bench/export_bench.py --butees
   ```

   `model/` est commité : le banc tourne sans SolidWorks. sw2robot fournit les pièces et leurs
   poses, mais son analyse des contraintes ne tient pas ici. L'arbre cinématique est donc posé à
   la main avec les pivots de `mechanical/prehenseur/source/geo.py` :
   - roulage `drive_x`/`drive_y`/`drive_yaw`, comme le ferait la carte moteurs ;
   - ascenseur de la tête `head_lift`, roulis `head_roll` ;
   - pont `bridge` et doigt `finger` ;
   - par tenaille : chariot (`*_carriage`), coulisseau de la mâchoire (`*_clamp`) et biellettes
     suiveuses.

   Les collisions sont des boîtes sur les faces qui touchent les pierres. Masse totale 7,7 kg.
3. **Essais** (conteneur `galileo-ci`, depuis la racine du dépôt) :

   ```powershell
   docker run --rm -v "${PWD}/Robot_principal:/workspace" -w /workspace/software/description/prehenseur_bench galileo-ci bash -lc 'source /opt/ros/lyrical/setup.bash && python3 run_bench.py tout'
   ```

   `prise`, `mur`, `porte` ou `tout`. Ajouter `-e BENCH_MODEL=model_butees -e BENCH_OUT=out_butees`
   pour essayer les butées proposées. Résultats dans `out/` : `<scénario>.csv` (articulations et
   pierres pas à pas), `<scénario>.json` (instantanés et verdicts). La commande sort en erreur si
   un contrôle échoue.
   **Vue Gazebo en direct** (Windows avec Docker Desktop et WSL2, affichage par WSLg) :

   ```powershell
   docker run --rm -e BENCH_GUI=1 -e DISPLAY=:0 -e WAYLAND_DISPLAY=wayland-0 -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir -v /run/desktop/mnt/host/wslg/.X11-unix:/tmp/.X11-unix -v /run/desktop/mnt/host/wslg:/mnt/wslg -v "${PWD}/Robot_principal:/workspace" -w /workspace/software/description/prehenseur_bench galileo-ci bash -lc 'source /opt/ros/lyrical/setup.bash && python3 run_bench.py porte'
   ```

   La fenêtre s'ouvre et la séquence part 20 s plus tard. Le banc attend ensuite qu'on la ferme
   avant de passer au scénario suivant. Le rendu est logiciel : la simulation ralentit, mais elle
   reste en temps simulé, donc les verdicts ne changent pas. Sous Linux, remplacer les montages
   WSLg par `-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix`.
4. **Images** (Windows) : `py render_bench.py out/mur.json` écrit `out/mur.png`, une vue par
   instantané.

## Hypothèses

- Pierre de 320 × 110 × 110 mm et 0,1 kg, comme `galileo_simulation/worlds/stone.sdf`.
- Frottements : carton sur table 0,5, EVA sur carton 0,8.
- Serrage d'une tenaille : STS3032 à 0,44 N·m sur 28 mm, soit 15,7 N.
- Chariot de tenaille tenu à 30 N (N20 et courroie, à mesurer).
- La position mesurée d'un servo suit sa consigne en vitesse, bornée à son effort. Les poses des
  corps du robot se calculent par cinématique directe (`kinematics.py`), car Gazebo ne publie la
  pose d'un lien que par rapport à son parent.

## Résultats (10 déc. 2026)

**Ce que le banc établit.** Ces résultats tiennent à la géométrie, ils ne dépendent pas du
frottement simulé.

- **Prise d'un mur.** Les tenailles sortent autour de la pile et la pile vient en butée sur la
  tête. Les biellettes calent sur la pile à 15,5° : la mâchoire s'arrête 0,5 mm avant sa course
  de 8 mm (16,6°), donc il reste de la réserve de serrage.
- **La pierre du bas n'est poussée par rien.** À L = 200, la tête ne touche que S2 (patin, Y
  188–206) et S3 (pont relevé). Il y a 13 mm de vide entre la face de prise (Z 123,87) et le
  châssis (Z 110,7) à hauteur de S1. En ligne droite, S1 recule de 17 mm et les pierres du dessus
  basculent vers l'avant.
  Avec les **deux butées proposées** (`STOPS` dans `export_bench.py` : |X| 40–150, Y 20–90,
  Z 110,7–123,87), les trois pierres restent à 3 mm près sur les 0,30 m de transport.
- **Le doigt ouvert accroche S3 à l'approche.** Avec le pont à plat et le doigt ouvert à 100°,
  le doigt descend 8 mm sous le plan de contact (L + 8) et son moyeu 3 mm ; ces cotes sont prises
  sur les maillages de la CAO. Le moyeu y reste quel que soit l'angle d'ouverture. À hauteur de
  prise, le doigt pousse donc S3 hors de la pile. Ce n'est plus « au-dessus du plan de contact »
  depuis que l'axe est passé à FAR + 10,5.
  **Séquence retenue** : arriver la tête 12 mm plus haut, s'arrêter au contact sans appuyer
  (seule S3 touche le patin), serrer la pile, puis descendre la tête sur S3. Avec cette séquence,
  le doigt cale sur S3, S3 suit la tête levée de 3 mm et le robot qui recule, et S1 et S2 restent
  en place.

**Ce que le banc ne peut pas juger.** Ces résultats dépendent du frottement simulé par DART.

- **Quart de tour chargé** et **roulis de la pierre dans la tête** : la pierre glisse dans tous
  les essais. Les efforts calculés sont pourtant faibles : environ 1,5 N de frottement de S1 sur la
  table, contre au moins 8 N de prise ; pour le roulis, environ 0,05 N·m de couple de pesanteur
  contre environ 0,15 N·m de frottement de torsion des patins.
- **Les preuves que c'est un artefact du simulateur :**
  - le quart de tour décroche encore sur une table **sans frottement**, avec des patins à
    μ = 2, alors que rien ne tire alors sur la pile ;
  - le test de traction (`prise`) passe de 0 à 12 mm de glissement quand on découpe les patins
    en deux boîtes, ce qui ne change pas leur surface.

  DART ne donne qu'un point de contact par paire de boîtes et ne modélise pas le frottement de
  torsion. Ces deux points se jugent sur des pierres en carton : serrer une pile et tourner sur
  place, dresser une pierre avec la tête.
- **Point à vérifier sur le prototype : la pile flotte entre les tenailles.** Les deux servos
  poussent à leur calage, à efforts égaux, donc la pile ne résiste à un effort latéral que par le
  frottement interne des servos. Commander la consigne juste au-delà du contact mesuré, au lieu
  de 22°, garderait de la réserve de couple de chaque côté.
