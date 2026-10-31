# Carte géométrique du jeu

La carte initiale est la section `game_map` de
[`field.yaml`](../../software/ros2_ws/src/galileo_config/config/field.yaml), chargée par
`galileo_config`. Elle décrit des marquages et des positions initiales nominales.
Elle n'est ni un état observé du match, ni une carte d'accès ou de collisions.

## Repère et sources

Le repère est `map` : x suit les 3 m de longueur, y les 2 m de largeur, z monte.
Les longueurs sont en mètres et les angles en radians. Les centres et sommets
se lisent dans ce repère ; l'affichage convertit y vers le bas pour les pixels.

Les données proviennent du [règlement bêta 0.4](../reglement/Eurobot2027_Rules_FR.pdf) :
D.3 p. 7 (salle du trône), D.4 p. 8 (zones et pierres), G.1 figure 8 p. 16
(implantation), G.2 p. 17 (dimensions des pierres). Chaque élément référence une
entrée `sources` indiquant sa provenance et ses limites :

- `written` : dimension donnée explicitement par le texte ;
- `written_size_plan_position` : dimension écrite, centre relevé sur la grille ;
- `plan` : contour relevé graphiquement, sans prétendre à une cote contractuelle ;
- `assumption` : convention nominale nécessaire à l'affichage, à confirmer.

**La bêta contient un écart entre certains contours et le texte.** Les murs sont
modélisés à 400 × 150 mm comme écrit en D.4 ; les traits de plusieurs rectangles
sur la figure 8 dessinent des zones plus grandes. Les centres sont conservés
au relevé de grille. La surimpression rend cet écart visible ; elle ne doit pas
être élargie pour masquer le problème. Les tours utilisent le diamètre écrit
de 200 mm. Aucune précision de mesure ni tolérance de fabrication n'est inventée.

Les dix carrières contiennent chacune trois pierres d'après D.4 (« disposées
verticalement ») : une **pile** de trois pierres couchées dans leur longueur,
l'une sur l'autre, haute de 330 mm, dont l'empreinte de 320 × 110 mm est celle
dessinée sur le plan. Centres et orientations sont relevés sur la grille ; le
centrage exact est une **hypothèse d'implantation** explicite. Le rectangle
`quarry` est l'empreinte de la pile. Les dimensions de chaque pierre sont
données par le texte ; `InitialObject.level` donne son étage (0 sur la table).
Les Graals et PAMI, placés librement par les équipes dans leurs zones, n'ont pas
de pose initiale inventée dans cette carte.

Les zones d'écurie représentent le marquage **sur la surface de table**. L'extension
autorisée sur la bordure extérieure en E.4 n'est pas représentée ; cette carte
ne constitue donc pas un validateur d'homologation ou de placement des PAMI.
La salle du trône réutilise `start_zone` et sa validation de départ existante.

## Noms des éléments

Les rôles reprennent les éléments de jeu du règlement (D.2, figure 2 ; D.4) ;
les identifiants sont en anglais comme le reste du code :

| Rôle | Règlement | Éléments côté jaune |
| --- | --- | --- |
| `start` | salle du trône | `start` |
| `courtyard` | cour du château | `courtyard` |
| `stable` | écurie (départ PAMI) | `stable_south`, `stable_north` |
| `wall` | rempart, mur | `wall_south`, `wall_south_diagonal`, `wall_front`, `wall_north_diagonal`, `wall_north` |
| `tower` | rempart, tour | `tower_south`, `tower_south_front`, `tower_north_front`, `tower_north` |
| `moat` | douve | `moat_south`, `moat_front`, `moat_north` |
| `quarry` | carrière de pierre | `quarry_{south,north}_{outer,inner}`, `quarry_center_{south,north}` |

`south` et `north` suivent l'axe y, `front` regarde le centre de la table,
`outer`/`inner` distinguent les carrières de bord les plus proches ou éloignées
de la salle du trône jaune. Développées, les zones d'équipe deviennent
`yellow_…`/`blue_…` et les carrières de bord miroitées `…_mirror`.

Un thème désigne ces éléments par leur nom **côté jaune** ; le même nom vaut
l'élément miroité pour le bleu (`FieldMap.element(nom, côté)`). Un lieu de
`points.yaml` qui sert un élément le déclare par `at:` et porte son nom
(ADR-040). Dans l'éditeur, poser un lieu sur un élément lui donne ce nom.

## Modèle et validation

`FieldMap`, `MapZone`, `InitialObject` et les formes sont immuables. Les zones
acceptent rectangle orienté, cercle ou polygone simple. Une zone porte un rôle,
une équipe, un identifiant et une source ; aucun rôle ne signifie « obstacle »
ou « passage interdit ». Les pierres ont une pose et trois dimensions séparées.

Les zones d'équipe sont écrites du côté jaune et développées une seule fois pour
les deux côtés. La symétrie est x → longueur − x, avec le cap π − θ ; le sens de
parcours des sommets des polygones est préservé. Les carrières partagées peuvent
être miroitées, mais celles sur l'axe central doivent être déclarées une seule fois.
Les identifiants des pierres restent stables lors de la symétrie.

Le chargeur refuse schéma incorrect, valeur non finie, dimension nulle ou négative,
polygone dégénéré ou auto-intersecté, forme débordant de la table, identifiant
répété après développement, source absente et chevauchement de pierres initiales.
Les marquages peuvent se recouvrir : la salle du trône appartient à la cour.

`field.yaml` passe au **schéma 3** et exige `game_map`. `robot.yaml` et les thèmes
restent au schéma 2. Une ancienne configuration de terrain doit être migrée
explicitement ; le chargeur ne lui substitue pas une carte implicite. Les valeurs
runtime de déplacement, départ et chrono ne changent pas.

## Affichage et vérification

`galileo_config.field_svg.initial_layout_svg` produit un SVG transparent en
coordonnées métriques, sans dépendre de Qt ou de ROS. L'éditeur et l'écran le
rendent avec le même `QSvgRenderer`, à la même emprise que l'image de table :

- **Éditeur** : case « Plan initial », activée au départ, indépendante de
  « Montrer le côté bleu » qui concerne les lieux de stratégie. Les deux
  moitiés du terrain sont toujours représentées.
- **Écran opérateur → Outils → Carte** : bouton « Plan initial », désactivé par
  défaut. La surimpression disparaît quand on quitte cette page, notamment en
  match, pour ne pas présenter les pierres initiales comme leur position actuelle.
- Contours jaune/bleu pour les zones ; pierres claires en pointillés violets.
  La même géométrie se dessine en l'absence du fond JPEG.

Les tests vérifient comptages et dimensions écrites, unicité, géométrie invalide,
symétrie de toutes les zones et pierres, absence de duplication de `start_zone`,
coordonnées SVG, dessin Qt réel et activation des deux interfaces. La revue
visuelle superpose aussi les contours au fond de la figure 8, sur les deux couleurs.

## Navigation et simulation

Les empreintes des carrières (`FieldMap.stone_groups`) sont les obstacles de la
navigation : le robot en garde son rayon de pivotement, contourne par un détour
si la ligne droite les touche (`galileo_config.routes`, que l'éditeur dessine et
chronomètre aussi), et un lieu de thème trop proche est refusé au chargement. Gazebo pose les 30 pierres, dynamiques, à leur place initiale
(`galileo_simulation/worlds/stone.sdf`). Détails et limites : ADR-041.

## Pendant le match

`initial_objects` reste l'implantation de départ. Ce que le robot croit de la
table ensuite vit dans `galileo_game` (`game/state`, ADR-042), déduit de ses
propres actions : la navigation contourne les carrières non vides et les tours
et murs construits. La vérité terrain Gazebo reste privée à la simulation. Un
lieu de recalage qui accosterait à travers des pierres adossées au bord est
refusé au chargement.
