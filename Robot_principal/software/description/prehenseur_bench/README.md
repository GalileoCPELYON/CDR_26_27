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

   `prise`, `mur`, `porte`, `page_mur`, `page_porte`, `porte_rapide`, `prise_mur` ou `tout` (tous sauf `page_mur`). Ajouter
   `-e BENCH_MODEL=model_butees -e BENCH_OUT=out_butees` pour essayer les butées proposées, et
   `-e BENCH_OFFSET=0,10,3` pour décaler la pile (dx et dy en mm, lacet en degrés ; x vers l'avant
   du robot, y à sa gauche). `python3 run_bench.py balayage page_porte prise_mur` rejoue chaque
   scénario pour les 17 décalages de `SWEEP` (environ 20 min pour la porte) et résume dans
   `out/balayage_<scénario>.md` ; `-e BENCH_SWEEP="0,0,0;0,5,0"` n'en joue qu'une partie. Résultats dans `out/` : `<scénario>.csv` (articulations et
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

## Séquences de la page 3D (10 déc. 2026)

`page_mur` et `page_porte` rejouent `wallSeq` et `doorSeq` de
`mechanical/prehenseur_mecanique/index.html`, aux positions et vitesses de la page (une durée
n'est allongée que si le profil dépassait la vitesse d'une articulation). La porte se fait en un
voyage, depuis une seule pile :
1. tenaille sur S1 et S2, tête sur S3 ;
2. recul de 450 mm jusque dans la cour, où S1 et S2 sont posées ;
3. S3 dressée par un roulis de +90°, posée en pilier A ;
4. S2 reprise, roulis de −90°, posée en pilier B ;
5. S1 reprise, roulis de 180°, posée en linteau.

**Pierres soudées.** Une pierre prise est soudée à la tête par la liaison détachable de Gazebo, à
sa pose du moment. Elle n'est soudée que si la prise mesurée est valide, et lâchée à l'ouverture :
- par la tête : doigt calé avant sa butée, pierre à moins de 3 mm du patin et du pont, moins de 3°
  de travers ;
- par la tenaille : biellettes calées avant 22°, pierres alignées à 3 mm près.

Une prise ratée arrête la séquence. DART ne sait pas tenir une pierre par frottement sur un long
trajet : S1 glissait de 55 mm dans la tenaille sur le recul de 450 mm, alors que le serrage en
tient 8 fois plus. Le banc juge donc la géométrie de la séquence, pas la tenue :
- les prises ;
- les collisions avec les pierres posées ;
- les hauteurs et les poses.

Trois limites de la soudure :
- **Soudure à la tête.** La pile tenue par la tenaille est aussi soudée à la tête, immobile pendant
  ce transport. Soudée au châssis, qui n'a aucun jeu vertical, elle rendait le contact avec la
  table insoluble et DART divergeait.
- **Pas de contact avec le robot.** Une pierre soudée ne touche plus le robot : le banc vérifie à
  part qu'elle n'entre pas dans le bloc du châssis (`pierres_tenues` du JSON).
- **S3 décollée de 1 mm.** Soudée là où DART la laissait, 0,5 mm dans S2, S3 plaquait la pile sur
  la table. Elle est relevée de 1 mm après la prise.

**Écarts à la page.** Trois des quatre viennent du doigt qui, ouvert, reste 8 mm sous le plan de
contact. Chacun est désactivé par `BENCH_PAGE_STRICTE=1`, sauf l'approche haute :
- **Approche de la tête.** Elle arrive 12 mm au-dessus de la pierre, au lieu de 2 mm, puis
  descend (séquence retenue plus haut).
- **Départ d'un pilier.** Sur un pilier, le plan de contact est vertical, et le doigt est derrière
  la pierre. Reculer tout droit, comme la page, l'accroche et traîne le pilier : 77 mm au banc.
  Le banc recule de 6 mm (11 mm de jeu derrière la face), pivote de 3° pour écarter le doigt du
  pilier, puis recule.
- **Approche du mur.** Pont relevé, le doigt ouvert dépasse encore de 6 à 8 mm la face de prise et
  passe 1 mm au-dessus de S3 : il en accroche l'arête et la pousse de 8 mm. La tête est montée de
  5 mm (`WALL_LIFT`) : le patin reste sur S2 et le doigt passe 6 mm au-dessus de S3.
- **Pivot vers la porte.** La page pivote en montant le linteau. Avec une pile prise à 2° de
  travers, le linteau, encore sous 320 mm, balaie le pilier A et le renverse. Le banc monte
  d'abord, puis pivote.

Le linteau, lui, se dégage comme dans la page : la tête descend de 12 mm sous lui avant de reculer.

**Résultat, pile à sa place : les deux séquences passent.**

| | Mur | Porte |
|---|---|---|
| Durée | 15,4 s | 40,9 s (35,9 s en `porte_rapide`) |
| Pose | mur debout, 2 mm de la cible | piliers debout à 160 mm, écart 50,0 mm (cible 50) |
| Linteau | — | à plat à 375 mm, centré à 0,1 mm, 5 mm en profondeur |
| Châssis | aucune pierre tenue n'y entre | idem |

La durée court du départ, pince prête, au robot reculé de la porte. Elle ne compte pas l'attente
d'une seconde qui laisse la porte se poser avant la mesure.

**Hauteurs.** S3 touche 352 mm pendant son roulis (354 mm en `porte_rapide`). La tête suit sa
consigne, bornée à 348 mm, avec un temps de retard. Le linteau monte à 434 mm  avant d'atteindre la porte. Les deux
restent dans la cour : les éléments de jeu peuvent y dépasser 350 mm, puisqu'elle
est à l'intérieur du château (E.1.b). Le linteau dépasse de 4 mm les 430 mm que l'arbitre conseille
(FAQ 360). C'est inévitable avec des piliers de 320 mm et 4 mm de garde.

**Garde du linteau : 4 mm seulement.** L'ascenseur s'arrête à L 334, soit 2 mm de plus. Le doigt,
tête retournée, atteint alors les 350 mm permis aux actionneurs (FAQ 106). Une prise de S1 basse
de 2,3 mm et de travers de 2,3° suffit pour que le linteau accroche le haut des piliers : c'est
arrivé une fois au balayage, avant la correction du pivot.

**Artefact au démarrage.** Avec des liaisons détachables dans le monde, Gazebo soude les pierres
au démarrage. Après les avoir lâchées, la tête ne tient plus L 200 : elle redescend en butée basse
à pleine vitesse, alors qu'elle suit une consigne haute. La porte monte sa tête tout de suite et
n'est pas touchée. Le mur complet (`page_mur`) en dépend : il est passé une fois quand la tête
tenait, et le contrôle de départ l'arrête désormais. `prise_mur` juge la même prise sans liaison
détachable.

## Porte plus rapide (`porte_rapide`)

Ce sont les mêmes gestes, aux mêmes vitesses, avec les mêmes écarts à la page. Mais des gestes qui
ne se gênent pas sont menés ensemble, et la base ne tourne et n'avance jamais à la fois
(différentiel). Le JSON garde la chronologie de chaque geste (`chronologie`) : durée,
articulations, ligne de la séquence.

| Gestes menés ensemble | Gain |
|---|---|
| La tête descend sur S3 pendant que la tenaille serre S1-S2 ; le doigt se ferme pendant que ses servos calent | 0,9 s |
| La tête se dégage de 3 mm pendant que la tenaille lâche S1-S2 dans la cour | 0,2 s |
| Chaque pilier se dresse pendant que le robot pivote vers la porte | 2 × 1,0 s |
| Chaque pilier descend se poser pendant le dernier trajet | 2 × 0,3 s |
| Le linteau se retourne pendant le trajet face à la porte | 0,9 s |
| La tête descend sous le linteau pendant que le doigt s'ouvre | 0,3 s |

Résultat : la porte passe en **35,9 s au lieu de 40,9**, et le linteau est lâché à 34,1 s. Les
contrôles sont les mêmes que pour `page_porte`.

La tolérance d'arrivée n'a pas changé : dy ±5 mm, lacet ±2°, dx +5 mm et (dy 10 mm, lacet 3°)
passent ; dy 10 mm échoue à la prise, comme pour `page_porte`. Pour la jouer :
`python3 run_bench.py porte_rapide`, ou avec `BENCH_GUI=1` pour la voir.

Ce qui a été essayé et écarté :
- **Préparer la pince pendant l'approche.** La tête monte moins vite que le robot n'avance : à
  mi-course, elle est encore sous le haut de la pile et fait tomber S3. En match, ce geste
  (1,5 s) se fait pendant le trajet vers la carrière, ce qui donne 34,4 s depuis l'arrivée.
- **Monter le linteau pendant son retournement.** Le roulis borne la pierre tenue sous 348 mm ;
  monter et pivoter ensemble renverse le pilier A (voir plus haut).

Ce qui reste : 23 mouvements de la base après l'approche, dont 9 pivots, avec 0,4 à 0,5 s de
temps mort chacun, soit environ 10,6 s. Ce sont les temps morts de la page. Si la carte moteurs enchaîne ses mouvements plus
vite, le gain se mesurera sur le vrai robot.

## Tolérance à l'arrivée (balayage du 10 déc. 2026)

La pile est décalée par rapport à la pose que le robot croit, ce que l'odométrie peut laisser en
arrivant sur une carrière. Le robot joue la séquence sans le savoir : dx est compté vers l'avant
du robot (pile plus loin), dy à sa gauche. 17 décalages par scénario ; les tableaux complets sont
dans `out*/balayage_*.md`.

| Décalage | Porte (`page_porte`) | Prise du mur (`prise_mur`) | Prise du mur avec butées |
|---|---|---|---|
| dy ±5 mm | OK | OK | OK |
| dy ±10, ±15, +20 mm | échec | échec | échec |
| lacet ±2° | OK | OK | OK |
| lacet ±5° | échec | échec | échec |
| dy +10 mm et lacet +3° | OK | OK | OK |
| dx −5 mm (le robot pousse la pile) | échec | échec | OK |
| dx −10 mm | échec | échec | OK |
| dx +5 mm (le robot s'arrête court) | OK | OK | OK |
| dx +10 mm | échec | OK | OK |

Avec les butées, la porte donne les mêmes verdicts que sans.

Ce qui limite :
- **Côté : ±5 mm.** Ouvertes, les mâchoires n'ont que 7,5 mm de jeu de chaque côté de la pile
  (patins à 167,5 mm de l'axe, pile de 320). À 10 mm, une mâchoire arrive sur le bout de la pile
  et la fait tourner de 20° : les biellettes vont à 22° sans toucher.
  Le décalage combiné de 10 mm et 3° passe, parce que la pile entre en biais.
- **Lacet : ±2°.** Rien ne remet la pile d'équerre : le patin de la tête ne fait que 30 mm de
  large. À 5°, les mâchoires calent sur les coins à 7° et la pile reste de travers de 4,8°.
- **Distance, porte : de 0 à +5 mm.** Trop près, le patin ne touche que S3 et la fait glisser
  sur S2 : la pile est désalignée. Trop loin (10 mm), S3 n'arrive pas au patin.
- **Distance, mur :** trop loin passe jusqu'à 10 mm, la pile n'a pas besoin d'être en butée. Trop
  près, il faut les butées : sans elles, S1, que rien ne pousse, reste 7 à 12 mm en arrière.

**Pour que ce soit fiable :**
1. **Élargir la capture latérale.** Chanfreiner l'entrée des mâchoires (un entonnoir de 15 à
   20 mm) pour qu'une mâchoire arrivant sur le bout de la pile la ramène au centre, ou les ouvrir
   davantage, dans la limite du périmètre.
2. **Remettre la pile d'équerre.** Une face d'appui large sur toute la hauteur de la pile, contre
   laquelle le robot pousse avant de serrer.
3. **Arrêter l'approche sur la pile, pas sur l'odométrie.** C'est indispensable pour la porte, dont
   la fenêtre n'est que de 0 à +5 mm : ToF ou contact, comme le repère sur une pile de l'ADR-066.
4. **Monter l'axe du doigt d'environ 10 mm,** ou l'ouvrir davantage, pour que le doigt ouvert
   passe au-dessus du plan de contact. Trois des quatre écarts à la page disparaissent.
5. **Dessiner les butées** de la pierre du bas.

Le banc mesure des poses de prise. La tenue par frottement ne se juge que sur des pierres en carton.
