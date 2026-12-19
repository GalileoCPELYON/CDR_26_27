# Mécanique — CAO SolidWorks

CAO du robot principal, au format **SolidWorks 2026** : un fichier enregistré en
2026 ne s'ouvre plus en 2025 ou avant. Toute l'équipe ouvre et enregistre donc
en **SolidWorks 2026** (décidé en équipe, octobre 2026) ; changer de version se
décide en équipe et se fait d'un coup sur tout le dossier.

`ROBOT.SLDASM` est la racine : tout fichier du dossier doit en être atteint (voir « À faire »).

| Chemin | Contenu |
|---|---|
| `ROBOT.SLDASM` | assemblage général : châssis, 2 groupes moteur, ascenseur, 2 modules d'odométrie ; plan `Avant` et repère `base_footprint` |
| `squelette.SLDPRT` | plans et esquisses de référence, cotés depuis `robot.yaml` (voir plus bas) |
| `chassis/` | base roulante, profilés 20×20 ; appuis au sol (`patins/`) : billes porteuses CY-12H à l'avant (`appuis_billes_avant`), patins réglables à microswitch de recalage à l'arrière |
| `moteur/` | groupe moteur : pas-à-pas, driver MKS, roue et moyeu Banebots, berceau imprimé |
| `encodeurs/` | roues folles d'odométrie : `encodeur.SLDASM` = module complet (portique imprimé, rail MGN12 de 70 mm, ressort, et `encodeur_mobile` : support, chariot, Omron, roue Ø80 à joint torique) |
| `actionneurs/` | module ventouses : structure, pompes, ventouses PIAB B35 ; électrovanne de la pince (`electrovanne_5v_generique`, cotes de la vanne NF 12 V achetée), ventouse `jxd_b20_2` et raccord `raccord_coude_m5_cannele` de la pince v2 ; servomoteur `feetech_sts3215` (voir « Servomoteurs ST3215 ») |
| `capteurs/` | capteur fin de course, microswitch, ToF Pololu 3692 (VL53L4CD) |
| `ascenseur/` | ascenseur (rail MGN9, courroie GT2, moteur et poulies) et son module ventouses (`ventouse_ascenseur` : pince v2 sur l'AX-12, voir « Pince ventouses v2 »), repris de l'ancien `CAO/` |
| `alimentation/` | `alimentation_einhell.SLDASM` (dans `ROBOT`) : batterie **Einhell Power X-Change 18 V 4 Ah** (`einhell_4511396`, reconstituée d'après photos, script `source/`), son plateau et son dock, le Pi 5 et sa batterie externe (voir « Batterie Einhell » et « Implantation de l'alimentation ») ; ancien bloc d'Ewen (`alimentation.SLDASM` : batterie Bosch, `bloc_batterie`, tour `support_batterie`), désactivé dans `ROBOT` |
| `enveloppe/` | capot plexi, mât lidar/balise, écran, BAU, interrupteur (voir « Enveloppe extérieure ») ; `dxf/` découpe laser, `stl/` impression, `source/` script CadQuery qui génère tout |
| `pince_tiroir.md` | cahier des charges CAO de la pince à tiroir (porte en un voyage) : exigences, états à contrôler, livrables |
| `ascenseur_graal.md` | étude de l'ascenseur du Graal (novembre 2026) : règlement, audit de l'ascenseur actuel, espace libre mesuré, concepts comparés, concept retenu (fourche sur un axe qui reste sous le Graal, Graal entièrement dans le robot), questions FAQ |
| `graal/` | ascenseur du Graal (`monte_graal.SLDASM`, dans `ROBOT` à la place de `ascenseur/ascenseur_graal`, désactivé) et le Graal (voir « Ascenseur du Graal ») |
| `_templates/` | modèles de pièce, d'assemblage et de mise en plan A3 (MMGS) |

## Couleurs

Pièces imprimées en **noir** (PETG noir), au niveau de la pièce (pas de surcharge
d'apparence dans les assemblages). Une seule couleur de filament pour tout le robot, pour
n'acheter qu'une sorte de bobine et ne jamais changer de filament en cours d'impression ;
seule exception, l'anneau LED en PETG naturel (translucide), imprimé à part. Toute la couleur
de la livrée (orange du club, jaune en liseré, nom GALILEO en Nasalization vectorisé) est en
**vinyle découpé** collé sur le plexi. Décidé en novembre 2026 (DA fusée / F1, à la place du
thème château). Dans la CAO, chaque pièce imprimée porte **une seule apparence au niveau de la
pièce** : plastique texturé (`white-pw-mt11050.p2m`, délié du fichier) teinté RGB (28, 28, 30),
dans toutes les configurations, et la même couleur de pièce ; l'anneau LED garde la sienne. Une
pièce imprimée nouvelle reçoit la même apparence.

## Conventions

- **Noms** : minuscules, sans espace ni accent, `_` entre les mots, sans
  préfixe d'année ni de projet (`cdr2026_…`). Une pièce du commerce porte son
  nom de base : `<fabricant>_<référence>` (`piab_b35`, `omron_e6b2_cwz1x`).
  Seule exception : `ROBOT.SLDASM`, la racine.
- **Renommer, déplacer** : jamais depuis l'explorateur. Les assemblages
  retrouvent leurs pièces par chemin relatif ; utiliser *Pack and Go* ou
  *Renommer* dans SolidWorks, qui mettent à jour les parents.
- **Pas de lien externe** : pas de pièce dérivée ou d'édition dans le contexte
  vers un fichier hors de ce dossier ; un STEP s'importe **sans** 3D
  Interconnect, en pièces SolidWorks enregistrées ici.
- **Nouveau fichier** : à partir des modèles de `_templates/` ; renseigner les
  propriétés Auteur, Matériau, Procédé, Référence fournisseur.
- **Avant de pousser** : `python3 tools/solidworks/audit_references.py mechanical`
  ne doit signaler aucun problème (références hors de `mechanical/`, fichiers
  manquants, noms non conformes).
- **Renommage en masse** : macro `tools/solidworks/renommer_references.bas`
  pilotée par `tools/solidworks/renommage_mechanical.tsv`.

## Git

Les fichiers SolidWorks sont binaires : git ne les fusionne jamais
(`.gitattributes`). On se prévient avant de modifier un fichier, on fait
`git pull` avant d'ouvrir SolidWorks et on pousse dès la modification finie.
En cas de conflit, garder une des deux versions (`git checkout --ours` ou
`--theirs`) et refaire l'autre modification à la main.

## Repère du robot

Dans `ROBOT.SLDASM`, le robot est posé comme SolidWorks l'attend :
**+Y SolidWorks = haut** (z ROS), **+Z SolidWorks = avant** (x ROS),
**+X SolidWorks = gauche** (y ROS). L'origine est `base_footprint` : au sol, sous
le milieu de l'axe des roues. Les vues standard disent donc ce qu'elles montrent
(`Face` = l'avant du robot, `Dessus` = le robot vu d'en haut) et les trois plans
d'origine ont un sens :

| Plan | Sens |
|---|---|
| `Top Plane` | le sol, Y = 0 : roues motrices et roues d'odométrie y sont tangentes |
| `Right Plane` | plan de symétrie gauche/droite |
| `Front Plane` | plan vertical de l'axe des roues |

Toutes les cotes ci-dessous sont dans ce repère. `chassis.SLDASM` et
`moteur.SLDASM`, ouverts seuls, gardent leur repère d'origine (décalé de 1 m) :
seul `ROBOT.SLDASM` fait foi.

| Élément | Hauteur (Y) ou position |
|---|---|
| Dessous / dessus de la plaque | 2,5 / 7,5 mm |
| Bas des appuis | 0,5 mm : sommet des billes porteuses à l'avant, patins à l'arrière |
| Axe des roues motrices | Y = 36,5, Z = 0, voie 180 mm |
| Axe des roues d'odométrie | Y = 40, Z = 0, voie 323 mm (milieu du joint) |
| Haut du robot (profilés) | 337,5 mm |

La ligne d'axe (Z = 0) est celle que la plaque définit déjà : encoches, fentes,
perçages M4 et M5 sont tous centrés dessus, à 0,67 mm vers l'arrière du milieu
de la plaque.

- Plan `Avant` : face avant des deux profilés avant (`profile_2020_330-6` et `-7`).
- Système de coordonnées `base_footprint` : sur l'origine, X ROS vers +Z,
  Y ROS vers +X, Z ROS vers +Y.

L'ascenseur (`ascenseur/ascenseur_module_ventouse`) est contraint sur les faces
intérieures des profilés avant : rail MGN9 en appui sur la face intérieure de
`profile_2020_330-7`, bas du rail au bas du profilé, rail centré sur le profilé.
Les faces d'appui des deux rails sont à 220 mm, l'écart entre les faces
intérieures des profilés.

## Squelette

*Non inséré dans `ROBOT.SLDASM`. Y haut comme lui, mais son X est l'avant du
robot, pas son Z ; ses cotes ci-dessous ne suivent plus le robot réel : à
réaligner ou à retirer.*


Origine = `base_footprint` : au sol, à l'aplomb du milieu de l'axe des roues.
Axes : X SolidWorks = x ROS (avant), Y SolidWorks = z ROS (haut),
−Z SolidWorks = y ROS (gauche).

| Élément | Cote | Clé de `robot.yaml` |
|---|---|---|
| Plan bas chassis | 35 mm au-dessus du sol | `robot.footprint.ground_clearance` |
| Contour chassis | 250 × 300 mm, face avant à 125 mm | `robot.footprint.length_x`, `width_y`, `front_contact_offset` |
| Axe des roues | 220 mm d'entraxe, à 35 mm du sol | `robot.drive.wheel_separation`, `wheel_radius` |
| Plan LiDAR | 380 mm au-dessus du sol | `robot.drive.wheel_radius` + `robot.sensors.lidar.z` |
| Face plaque ventouses | x = 125 mm | `robot.footprint.front_contact_offset` |

`software/ros2_ws/src/galileo_config/config/robot.yaml` reste la source unique
des dimensions utiles au logiciel : une cote qui change là change ici.

## Réglages SolidWorks par poste

*Options du système* :
- *Importer* : désactiver 3D Interconnect.
- *Références externes* : cocher « Rechercher les références externes dans les
  emplacements de fichiers ».
- *Emplacements des fichiers* :
  - *Documents référencés* : ajouter `<dépôt>\Robot_principal\mechanical`.
  - *Modèles de document* : mettre `<dépôt>\Robot_principal\mechanical\_templates` en premier.

## Fabrication

Le robot sort de l'imprimante 3D, sauf les pièces du commerce et la plaque. Pièces
imprimées en PETG noir (voir « Couleurs »), 100 % de remplissage ou 6 périmètres pour celles qui portent.

| Pièce | Qté | Procédé | Note |
|---|---|---|---|
| `moteur/moteur_berceau` | 2 | PETG | **posé sur un flanc** : les couches suivent les efforts |
| `encodeurs/encodeur_portique` | 2 | PETG | **posé sur la face latérale intérieure** (z = 4, sans poches) : l'arche reste d'un seul tenant dans les couches, poches et bossage vers le haut, sans support |
| `encodeurs/encodeur_support_mgn12` | 2 | PETG | |
| `encodeurs/roue_odometrie` | 2 | PETG | + joint torique |
| `chassis/patins/support_patin_reglable` | 2 | PETG | arrière |
| `chassis/patins/patins` | 2 | POM ou PETG + ruban PTFE | arrière ; ne porte qu'au freinage |
| `chassis/patins/support_bille_avant_gauche`, `_droit` | 1 + 1 | PETG | 6,4 cm³ ; posé sur la face de la semelle, sans support ; bille CY-12H serrée dans l'alésage |
| `ascenseur/ventouse_ascenseur_structure` | 1 | PETG | 244 × 240 mm, **face avant à plat**, sans support : plateau de 256 mm |
| `ascenseur/bloc_pompes` | 1 | PETG | face avant (Z = 8,6) à plat ; ponts sur le dos, supports sous les semelles ; 4 périmètres, 30 % gyroïde ; + 6 inserts M3 |
| `ascenseur/capot_avant_pompes`, `capot_arriere_pompes` | 1 + 1 | PETG | à plat ; + 4 inserts M3 (carte) |
| `ascenseur/soutien_profile_horizontal` | 2 | PETG | (`support_dynamixel` et `ventouse_ascenseur_structure` ne servent plus : pince à tiroir) |
| `ascenseur/support_moteur_ascenseur` | 1 | PETG | 18,7 cm³ ; **posé sur la semelle** : flasque et gousset debout, sans support |
| `ascenseur/support_poulie_haute` | 1 | PETG | 35,5 cm³ ; posé sur la semelle arrière (remplace la traverse, ses entretoises et `poulie_haute_support`) |
| `ascenseur/accroche_courroie_bloc`, `accroche_courroie_machoire` | 1 + 1 | PETG | 13,5 + 1,9 cm³ ; bloc posé sur la face arrière (tenon en haut) ; mâchoire posée sur le dos, rainures GT2 vers le haut ; + 2 inserts M3 |
| `ascenseur/fin_course_ascenseur_support` | 1 | PETG | 7,0 cm³ ; posé sur la face arrière |
| `ascenseur/tiroir_chariot` | 1 | PETG | 92,3 cm³ ; **couché sur le flanc** (dents de la crémaillère dans le plan des couches), supports sous la semelle et le talon |
| `ascenseur/tiroir_berceau` | 1 | PETG | 24,5 cm³ ; dos de la paroi sur le plateau, supports sous l'assise et la patte |
| `ascenseur/tiroir_pignon` | 1 | PETG | 18,6 cm³ ; voile sur le plateau, sans support |
| `ascenseur/tiroir_butee` | 1 | PETG | 9,4 cm³ ; sur le flanc, sans support |
| `ascenseur/plaque_basse_structure` | 1 | PETG | 106,7 cm³, 204 × 136 mm ; face avant à plat, sans support |
| `ascenseur/tete_linteau_structure` | 1 | PETG | 32,0 cm³, 244 × 30 mm ; face avant à plat ; + 4 inserts M3 |
| `ascenseur/tete_linteau_montant` (`droite`, `gauche`) | 1 + 1 | PETG | 19,8 / 19,0 cm³ ; couchés sur le flanc |
| `graal/porte_tablette_graal` | 1 | PETG | 22,5 cm³ ; **à l'envers, dessus de la tablette sur le plateau**, sans support ; 100 % ou 6 périmètres (voir « Monte-Graal, variante C ») |
| `graal/machoire_graal` | 1 | PETG | 1,5 cm³ ; sur la face des écrous, rainures GT2 vers le haut |
| `graal/support_moteur_graal` | 1 | PETG | 16,5 cm³ ; sur la face d'appui du servo, tenon et bloc vers le haut ; 100 % ou 6 périmètres |
| `graal/support_poulie_haute_graal` | 1 | PETG | 5,2 cm³ ; couché sur la face X 76 ; 100 % ou 6 périmètres |
| `graal/poulie_motrice_graal`, `poulie_folle_graal` | 1 + 1 | PETG | 2,2 + 1,5 cm³ ; 100 %, buse 0,4, couches 0,12 ; 2 MR105ZZ chassés dans la folle |
| `graal/graal_c_socle` + `graal_c_coupe` | 1 + 1 | PETG noir + PLA soie or | le Graal (élément de jeu, hors nomenclature) ; socle couché sur le dos, 3 périmètres, 10 % gyroïde (≈ 105 g) ; coupe à l'envers, insert M3 |
| `chassis/chassis_base` | 1 | **aluminium EN AW-5754 (ou 6082), découpe à commander** | 330 × 220 × 5 mm, seule pièce non imprimable ; DXF de découpe `chassis/dxf/chassis_base.dxf` ; encoche arrière du Graal (`Encoche du Graal`, X ±34 sur 50 mm, coins R2) ouverte en entonnoir (`Entonnoir du Graal`, bouche ±73, 45°) ; fixations des montants (voir « Plaque du châssis ») |

La plaque reste en aluminium : en PETG, il faudrait 16 mm d'épaisseur pour la même
raideur (5 mm × ∛33), et le robot est à 2,5 mm du sol. Elle se fait découper
(laser ou jet d'eau), puis les M5 et les M4 se taraudent et les fraisures se font à la main.

### Plaque du châssis (novembre 2026)

Repère de la pièce `chassis_base`, ouverte seule : x = X `ROBOT`, y = Z `ROBOT` − 0,67,
z = 7,5 − Y `ROBOT` (face z = 0 dessus, z = 5 dessous, côté table).

| Trous | Position (`ROBOT`, X ; Z) | Usage | Dans le DXF | À la main |
|---|---|---|---|---|
| 4 × Ø5,5 fraisés | ±120 ; −96,33 et +97,67 | un montant 2020 par trou, **M5 × 16 DIN 7991** par le dessous dans le bout taraudé du profilé | Ø5,5 | fraisure 90° Ø10,4 par le dessous ; tarauder M5 le bout bas des 4 montants |
| 1 × Ø5,5 fraisé | 98 ; −95 | colonne du monte-Graal (`Fixation colonne du Graal`, `Fraisure colonne du Graal`, décembre 2026), même vis | Ø5,5 en (−98 ; −95) | fraisure Ø10,4 × 90° par le dessous ; tarauder M5 les deux bouts de la colonne |
| 8 × M5 | ±69,8 et ±25,8 ; ±47 | berceaux des moteurs (M5 × 10 + rondelle, voir « Groupe moteur ») | Ø4,2 (perçage du taraudage) | tarauder M5 |
| 10 × M4 | portiques (8), support du moteur d'ascenseur (2) | — | Ø3,3 | tarauder M4 |
| 2 × Ø24 | ±142,5 ; 95 | passage de la collerette des billes porteuses avant (`Passages billes avant`) ; les fenêtres de 20 × 20 des anciens patins avant sont retirées de `Esquisse4`, seules les arrière restent | cercle Ø24 | — |

- Fraisure Ø10,4 × 90° sur Ø5,5 : profondeur 2,45 mm ; la tête d'une DIN 7991 M5 (Ø10 × 2,8)
  reste 0,2 mm sous la face du dessous : rien ne dépasse vers la table (2,5 mm). 11 mm de vis
  dans le profilé. Les quatre trous sont dans l'axe des alésages des profilés (écart 0,00 mm,
  mesuré dans `ROBOT`).
- **Entonnoir du Graal** (8 décembre 2026, `ascenseur_graal.md` § 13) : l'encoche arrière
  s'ouvre en V, bouche X ±73 au bord arrière (Z −109,33), flancs à 45° jusqu'à X ±34 à
  Z −70,33, puis l'encoche droite d'avant (fond à Z −59,35, coins R2). Il centre un Graal posé
  dos à la bordure et décalé jusqu'à ±40 mm. Fonction `Entonnoir du Graal` (enlèvement à travers
  tout, deux triangles figés dans `Esquisse Entonnoir du Graal`, 7 605 mm³ retirés). Le trou
  fraisé de la colonne du monte-Graal (59 ; −95) tombait sur le flanc du V : il est retiré des
  esquisses de fixation, renommées `Fixation montants` et `Fraisures montants`.
- Tenue de la plaque entaillée **[calculé]** : le V ne retire de la matière qu'en arrière de
  Z −70,3. Largeur de matière, trous et fenêtres déduits : 243 mm au lieu de 262 à Z −80, 159 au
  lieu de 206 au droit des montants arrière (Z −96,33), 145 au plus étroit (Z −106). Ces
  sections ne portent que ce qui est derrière elles : montants arrière, patins et leviers
  arrière, dos. 100 N sur les deux oreilles (choc) ne font que 1,6 MPa à Z −80 (bras de 16 mm) ;
  l'aluminium 5754 en tient 80.
- **Pas d'arrêt en rotation des montants** pour l'instant : une fois montés, joues, flancs, dos
  et toit les empêchent de tourner, en plus du serrage de la M5. Si l'essai de l'ascenseur montre
  qu'un montant avant tourne (rails MGN9 qui vrillent, voir `audit_cao.md`, CH-2 et AS-1), un trou
  de pion ou une équerre se perce à la main après la découpe.
- DXF (`chassis/dxf/chassis_base.dxf`) : contour et trous lus sur la face du dessus, vue de dessus,
  avant en haut, origine sur `base_footprint` (u = −X, v = Z), mm, calque unique `DECOUPE`. Les M5
  y sont à Ø4,2 (la pièce modélise le filetage à Ø5) ; contour fermé vérifié. À régénérer après
  toute modification de la plaque.
- Esquisses : toutes entièrement contraintes. Les quatre esquisses qui n'en avaient pas assez
  (`Esquisse2`, `Esquisse9`, `Sketch3`, `Sketch5`) sont **figées par des relations Fixe**, sans
  cote nouvelle : pour en modifier une, retirer ses relations Fixe puis la coter. Quatre esquisses
  sans fonction (`Esquisse5` à `Esquisse8`) sont supprimées.
- Contrôle (`ROBOT` rouvert en lecture seule) : aucune erreur de reconstruction ; 159
  interférences, ni nouvelles ni disparues par rapport à l'état d'avant.
- Contrôle de l'entonnoir (`ROBOT` rouvert en lecture seule, reconstruit) : aucune erreur, ni
  dans les fonctions ni dans les contraintes. Le DXF régénéré ne diffère de l'ancien que par les
  deux flancs du V et le cercle Ø5,5 de la colonne ; contour fermé.
- **Colonne du monte-Graal** (décembre 2026, variante C) : replacée hors du V, à X 88 à 108,
  Z −105 à −85, et vissée par un cinquième trou fraisé (98 ; −95), même vis et même fraisure
  que les montants (−118,8 et −67,3 mm³, mesuré) ; DXF : cercle Ø5,5 en (−98 ; −95). Le modèle
  `ascenseur/profile_2020` a un alésage central de Ø5,5, un vrai profilé a Ø4,2 à tarauder.

Calculs SolidWorks Simulation sur la pièce seule, réactions contrôlées à chaque fois.
Matière supposée pleine : ne pas descendre sous le remplissage indiqué. Repères pour le
PETG (limite ≈ 50 MPa, moins entre les couches) : viser moins de 15 MPa en choc et
moins de 5 MPa sous charge permanente, à cause du fluage.

| Pièce | Cas | Contrainte max | Flèche max |
|---|---|---|---|
| `moteur_berceau` | 90 N sur la roue (choc) | 3 à 12 MPa | 0,05 à 0,23 mm |
| `moteur_berceau` | 30 N (usage normal) | 1 à 4 MPa | 0,02 à 0,08 mm |
| `support_patin_reglable` | 60 N sur le patin (choc) | 3,2 MPa | 0,03 mm |
| `encodeur_support_mgn12` | 30 N sur l'Omron (choc) | 3,3 MPa | 0,05 mm |
| `encodeur_portique` (ancien, tétons) | 30 N sur la traverse (tétons en butée) | 2,5 MPa | 0,08 mm |
| `encodeur_portique` (ancien) | 20 N latéral sur le rail | 3,7 MPa | 0,14 mm |
| `encodeur_portique` (ancien) | 20 N avant/arrière sur le rail | 2,8 MPa | 0,14 mm |

Le portique en arche n'a **pas** été recalculé (étude Simulation lancée par l'API sans
résultat exploitable) ; à refaire dans l'interface avec les trois cas ci-dessus. Calcul à
la main de la traverse seule, poutre encastrée de 66 mm, 30 N au milieu, section 23 × 8 mm
affaiblie au droit du lamage : ≈ 1,4 MPa et ≈ 0,02 mm.

Fourchette du berceau : pied tenu par ses seules vis, ou pied entièrement encastré. La
réalité est entre les deux. L'ascenseur n'est pas calculé : il n'est pas figé.

## Groupe moteur

`moteur/moteur_berceau` : berceau en PETG imprimé, 97 g, un par moteur, identique à
gauche et à droite. Le moteur est logé dans un U (flasque, deux flancs de 7 mm, fond)
qui travaille en caisson, parce qu'une équerre mince ne convient pas à un plastique :
la même pièce en 3 mm de PETG aurait fléchi de 1,5 à 3 mm sous le poids du robot, et
monté à 54 MPa en choc.

- Le moteur est tenu par sa **face avant** (4 × M3 fraisées, carré de 31 mm, centrage
  Ø22,5) et le berceau sur la plaque par **4 M5 × 10 + rondelle** dans les taraudages déjà
  faits (X ±69,8 et ±25,8, Z ±47). La tête porte à Y 12,5 (pied de 5 mm) : avec la rondelle, la
  pointe s'arrête 1 mm au-dessus du dessous de la plaque, avec 4 mm de filet en prise. Une
  M5 × 12 dépasserait de 1 à 2 mm sous la plaque, à 0,5 à 1,5 mm de la table.
- La charge de la roue suit un trajet droit : sol, roue, arbre, face du moteur,
  flasque, flancs, pied, plaque.
- Le flasque fait 5 mm, pour laisser de la matière sous les têtes fraisées : la face du
  moteur est à X = ±73, la face roue du flasque à X = ±78, le bord de la fente. La roue,
  centrée dans sa fente, passe à 1,3 mm.
- L'axe du moteur est à 29 mm au-dessus de la plaque. Le fond passe sous le moteur à
  0,5 mm : seul le flasque le tient. Rien ne touche le MKS, qui dépasse à l'arrière, et
  le pied est ouvert dessous pour ses fils.
- Arbre, moteur, MKS et roue sont coaxiaux, sur la ligne d'axe.
- Roue en prise directe, à 17 mm de la face. Le point faible n'est pas le berceau mais
  l'arbre et le roulement du moteur : effort nominal 15 à 25 N, contre 28 N à 20 mm
  annoncés par les vendeurs de NEMA 17 de 40 mm ; à 90 N, environ 160 à 205 MPa dans
  l'arbre Ø5 (calcul à la main), acceptable en choc seulement. Fiche du moteur à vérifier.
- Après quelques heures, resserrer les M3 et les M5 : le PETG se tasse un peu sous les
  têtes.

Pour démonter : les 4 M5 par le dessus, et le groupe (moteur, MKS, berceau, roue) sort
d'un bloc par le haut, la roue passant dans sa fente.

## Contact au sol

Le robot est bas : plaque à 2,5 mm de la table. Il porte sur ses deux roues motrices ;
**deux billes porteuses à l'avant** et deux patins à l'arrière l'empêchent de basculer
(novembre 2026 : les billes remplacent les patins avant).

Les appuis sont à **0,5 mm au-dessus du sol**, pas au contact. Si les six appuis étaient à la
même hauteur, le robot reposerait sur une partie seulement d'entre eux, et une roue motrice
pourrait se retrouver peu chargée. Avec deux roues sur un même axe, le robot repose toujours
sur une paire d'appuis : son centre de gravité est devant l'axe dans tous les états (≈ +9 mm à
vide, ≈ +36 mm avec une pile, ≈ +55 mm pendant la porte, bilan de masse supposé de
`audit_cao.md`, MO-4), donc **il penche en permanence sur ses appuis avant**, de 0,3°
(0,5 / 97). Le recentrer n'est pas possible avec une pile, et nuirait à vide (le robot
basculerait d'une paire à l'autre à chaque accélération). D'où des billes à l'avant : avec une
pile, elles portent ≈ 39 N et freinent de ≈ 1 N, là où des patins freineraient de ≈ 10 N, autant
que l'accélération. Les patins arrière ne portent qu'au freinage. Sous 0,3 mm, les défauts de la
table et de la plaque mangent le jeu ; plus de 1 mm, le robot bascule pour rien.

**Billes avant** (`chassis/patins/appuis_billes_avant.SLDASM`, repère `ROBOT`, fixe dans `ROBOT`) :
- `bille_porteuse_cy12h` : bille Ø12, collerette Ø23 × 3,2, corps Ø18, hauteur 16 (plan du vendeur,
  achat : `achats.md`), charge 7 kg (10 admissible) ; ≈ 30 N par bille au pire (porte), marge ≥ 2,3 ;
- centrées en X ±142,5, Z 95 (3 mm plus en dehors et 2,7 mm plus en arrière que les anciens patins,
  pour ne mordre ni sous le pied du montant ni sous la joue) ; sommet à Y 0,5, collerette de Y 6,5 à
  9,7, dans le passage Ø24 de la plaque (0,5 mm de jeu tout autour) ;
- `support_bille_avant_gauche` / `_droit` (PETG) : logement X ±131,5 à ±153,5, Y 9,7 à 22,5,
  Z 84 à 106, alésage Ø18,2 × 7 où la bille appuie par sa collerette ; semelle de 5 mm sur la face
  extérieure du montant avant, 2 lumières 5,5 × 10 (Y 24–34 et 36–46, Z 97,67) pour 2 × M5 et
  écrous marteaux dans la rainure : le réglage en hauteur est gardé ;
- jeux mesurés dans `ROBOT` : support à 2,2 mm de la plaque (marge de réglage vers le bas), 1,7 mm
  de la joue avant, 2,3 mm du coin de l'enveloppe ; collerette à 1,0 mm du montant ; aucune
  interférence (les patins et microswitchs avant, sans usage logiciel, sont retirés de
  `chassis.SLDASM`).

**Patins arrière** : réglage d'origine, chaque support glisse le long de son profilé, 2 vis à
desserrer ; marge vers le bas 4 à 5 mm, le levier du microswitch (recalage, ADR-065) vient ensuite
sur la plaque. Patin de 3 mm + 0,5 mm de jeu, dépassant la plaque de 2 mm ; matériau glissant (POM,
ruban PTFE), à essayer sur la table.

**Pour le logiciel** : `robot.yaml` (`robot.skids`) décrit quatre patins identiques ; les appuis
avant sont désormais des billes en x 0,095, y ±0,1425 (au lieu de x 0,0977, y ±0,1395).

## Odométrie

Deux modules `encodeurs/encodeur.SLDASM` identiques, sur la ligne d'axe, roue
vers l'extérieur ; le droit est le gauche tourné de 180° (rail vers l'avant à
gauche, vers l'arrière à droite). Seule la roue traverse la plaque ; rien ne
dépasse du périmètre.

La roue coulisse sur un **rail vertical** : une translation pure, donc la hauteur
ne se lit pas sur l'encodeur. Un bras oscillant, plus simple et plus bas, y
ajouterait 0,67 mm de lecture par mm de hauteur : il a été écarté pour cette raison.
Le point à mesurer est le frottement du chariot : force de glissement à la balance,
rail vertical, à comparer aux ≈ 5 N d'appui.

- `roue_odometrie` **Ø78**, gorge Ø74 × 3,4 pour un joint torique 72 × 3 (extérieur
  Ø80), moyeu Ø14 vers l'**intérieur**, vis pointeau M3. Le joint seul touche,
  au milieu du flanc : voie fixe de 323 mm. Le diamètre est imposé : l'Omron (Ø40)
  est coaxial à la roue, et pour qu'il reste au-dessus de la plaque l'axe doit être
  à ~30 mm du dessous de la plaque.
- `encodeur_support_mgn12` (imprimé) : palier qui reçoit l'Omron (alésage Ø41,
  3 × M3 × 8 par l'avant, paroi de 4 mm) et se visse **directement** sur un chariot
  MGN12C (4 × M3 × 8 tête basse DIN 7984, mises par l'intérieur de l'alésage, sur
  4,5 mm de matière, c'est-à-dire la limite permise par l'Omron juste derrière).
  Lamage Ø10 × 5 sur le dessus pour le ressort (plus de téton) ; le dessus plat est la
  face de butée haute. Quatre chanfreins à 45° sur les coins pour l'alléger, imprimables
  sans support. Le dessous garde un plat, qui sert de butée basse.
- `encodeur_portique` (imprimé, ≈ 90 g, 85 mm de haut au bossage) : **arche d'un seul
  tenant** fermée par la plaque, autour de la partie mobile ; esquisses entièrement
  définies (contour polygonal coté sommet par sommet). Repère = repère de
  `encodeur.SLDASM` (plaque à Y −25,44).
  - Montants effilés (avant : X −40 → −34, arrière : X 55 → 47, du pied au sommet), raccordés
    aux pieds par des congés R8 ; angles extérieurs du haut en R10 ; angles intérieurs R6
    (avant) et R4 (arrière : R6 mordait de 0,2 mm sur le bout du rail).
  - Traverse de 8 mm, **dessous à Y 48,96 = butée haute** : le support s'y pose après
    +9,9 mm. Lamage Ø10 × 6,04 pour le ressort sous un bossage Ø14 × 3 (bossage en retrait
    de 1 mm de la face, pour ne pas lui être tangent). Elle est tenue aux deux bouts, là où
    un bras en porte-à-faux pliait de plus de 2 mm à 30 N.
  - Passage du câble de l'Omron : la traverse s'arrête à z = 27 sur X −20,5 à 33,5, fond de
    lumière en R3.
  - Montant arrière : face d'appui du rail MGN12 de **70 mm** à X 39,5, 3 inserts M3 à chaud
    Ø4 à 10, 35 et 60 mm du bas.
  - Pieds : 4 × M4 dans la plaque (mêmes trous qu'avant), bouts arrondis R6 vus de dessus,
    nez R3 ; **lamages Ø8** au droit de chaque vis, du pied jusqu'en haut : appui plat de la
    tête et accès de la clé à travers les raccords.
  - Poches de 2 mm sur la face extérieure (z = 34) des deux montants, bord de 2 mm qui suit
    l'effilement, coins R1,5 ; chanfreins de 0,8 mm sur toutes les arêtes des deux faces
    latérales.
- Ressort de compression entre le support et la traverse (`ressort_odometrie`
  n'est qu'une représentation), à acheter : **fil 0,6 × Ø ext. 9 × 40 mm**
  (à défaut Ø ext. 8), inox 304 ou acier 65Mn, lot de 10 sur AliExpress
  (« compression spring 0.6 × 9 × 40 »). Monté à 21 mm : ≈ 0,15 N/mm,
  ≈ 2,9 N de précharge plus le poids de la partie mobile (≈ 2,1 N, avec un Omron de
  100 g et un chariot de 25 g, à peser), soit ≈ 5 N au sol ; longueur à bloc
  ≈ 8,5 mm, jamais atteinte : logé dans les deux lamages (5 + 6,04 mm), il est encore à
  11,04 mm quand le support touche la traverse.
- `chassis_base` : `Passage encodeurs` + `Debattement odometrie`, une encoche de
  72 mm ouverte sur le bord par roue. À 62 mm, la roue Ø80 touchait les extrémités de
  l'encoche dès 0,2 mm de descente. `Fixation portique` : 4 trous de plus ; les 8 trous
  M4 sont percés Ø3,3 et **taraudés** : avec 2,5 mm sous la plaque, un écrou (3,2 mm)
  frotterait sur la table.
- Course : au repos, le chariot est déjà 7 mm plus haut sur le rail, parce que la
  plaque est descendue et pas la roue. Il reste **+9,9 mm** (le dessus du support se
  pose sous la traverse) et **−10,5 mm** (le support se pose sur la plaque). Le chariot
  reste sur le rail aux deux butées (4 mm sous le haut du rail en butée haute).
  Vérifié dans `encodeur.SLDASM` à +9,9 / +5 / −5 / −10,5 mm et dans `ROBOT` au repos :
  aucune interférence entre pièces rigides. Le ressort est un cylindre figé : il rentre
  dans le support (et touche l'Omron au-delà de +5 mm), ce que le vrai ressort, comprimé,
  ne fait pas.

Le rail reste à 34 mm de l'axe de la roue, 2 mm plus loin qu'à l'origine pour épaissir
le support, et le ressort à sa place. Les rapprocher de la roue réduirait le jeu de la
roue d'environ 0,015 mm et le couple sur le chariot d'un quart, sans effet notable sur
le frottement.

Rail de **70 mm** : pas une longueur standard (100, 150, 200 mm…) ; le commander coupé à
70 mm avec des bouts égaux (règle des fabricants, E = (70 − 2 × 25) / 2 = 10 mm), soit
des perçages à 10, 35 et 60 mm, MGN12 (12 mm de large), chariot MGN12**C**. Un rail de
100 mm recoupé d'un seul côté aurait ses trous à 12,5 / 37,5 / 62,5 : dans ce cas,
déplacer les inserts du portique (`Inserts M3 rail`). `mgn12_rail` : configuration
`70 mm` ajoutée à la main ; le modèle, comme en 80 mm, ne porte que les trous d'extrémité.

Liste d'achat (ressort, rail, visserie) : [`achats.md`](achats.md).

Montage, dans l'ordre :

1. Inserts M3 dans le montant arrière du portique ; rail vissé (M3 × 8), chariot dessus.
2. Support vissé sur le chariot depuis l'alésage (clé coudée de 2,5) : il entre dans
   l'anneau par le côté.
3. Omron dans l'alésage (3 × M3 × 8), puis la roue et son joint.
4. Ressort dans les deux lamages, module posé sur la plaque, 4 × M4 × 10 sans écrou,
   clé passée par les lamages Ø8.

Pour voir la suspension travailler : la partie mobile (`encodeur_mobile` : support,
chariot, Omron, roue, joint) coulisse sur le rail dans `encodeur.SLDASM`, et les deux
modules sont **flexibles** dans `ROBOT` ; glisser la roue à la souris. Rien
n'arrête le mouvement aux butées : dans *Déplacer le composant*, activer *Détection
de collision* et *Arrêter à la collision*, ou rester entre −10 et +9,9 mm. Les limites
de distance créées par l'API figeaient la glissière : il n'y en a pas. Le ressort
n'est qu'un cylindre fixé au portique : il rentre dans le support quand la roue monte,
sans se comprimer. Remettre la roue au repos (annuler, ou Y = 40 mm dans `ROBOT`)
avant d'enregistrer : `ROBOT` garde la position enregistrée.

## Support de l'AX-12 (pince ventouses)

`ascenseur/support_dynamixel` : équerre imprimée posée **sur le dessus** du profilé
horizontal de l'ascenseur, et non plus vissée devant lui. La plaque ventouses
recule de **25 mm** (face des ventouses à Z = 146,4 dans `ROBOT`, contre 171,4) ;
le périmètre au départ passe d'environ 1169 à 1135 mm (≤ 1200).

- Semelle 80 × 25 × 5 mm, avant affleurant la face avant du profilé, 2 × M5 dans la
  rainure du dessus (X ±30) ; tenon de 5,8 × 1,5 mm dans la rainure pour l'alignement.
- Dos de 5 mm derrière l'AX-12, affleurant la face arrière du profilé + 5 mm ; 10 trous
  Ø2,4 au motif du dos de l'AX-12 (vis M2). Deux joues de 4,5 mm de part et d'autre.
- AX-12 **palonnier en bas** : son axe est à 16,84 mm au-dessus du profilé. Le chariot
  de l'ascenseur a été descendu d'autant (contrainte limite, aujourd'hui `Course ascenseur` : voir « Mouvements et
  contrôles ») pour que plaque et ventouses gardent leur hauteur dans `ROBOT`.
- Reculer davantage ne sert à rien : le dos de la plaque est à 15 mm de la face avant
  du profilé, ses tétons arrière à 6 mm, et les raccords des ventouses passent là.
- L'AX-12 est retourné : c'est un décalage du zéro du servo, pas un changement de pièce.
- 32 g de PETG ; imprimé posé sur le dos, sans support.

## Pince ventouses v2 (plaque sur l'AX-12, pompes au-dessus)

Deux ensembles :

- **La plaque** `ascenseur/ventouse_ascenseur_structure`, qui tourne avec l'AX-12 : six
  ventouses et quatre ToF, rien d'autre. 244 × 240 mm, 160,1 cm³ (≈ 203 g de PETG). Plaque,
  ventouses et ToF forment le sous-assemblage rigide `ascenseur/plaque_ventouses.SLDASM`,
  dans `ascenseur/ventouse_ascenseur`.
- **Le bloc pompes** `ascenseur/pompes_pince.SLDASM`, **fixe sur le châssis** depuis
  novembre 2026 (voir « Porte en deux voyages ») : un bloc imprimé `bloc_pompes` avec
  6 pompes couchées (3 étages × 2), 6 électrovannes à l'arrière et la carte de la pince
  (fictive) sur le capot arrière, posé par ses deux pieds sur une traverse 2020 de 174 mm
  (`profile_2020`, configuration `174mm`) fixée entre les deux montants droits (X −120).
  Il ne monte plus avec l'ascenseur. Bloc 105 cm³ (≈ 135 g), capots 36 g.

Structure de `ventouse_ascenseur` : l'AX-12 (`ax12-1`) et `support_tuyaux_pince` y sont
**fixes** ; `plaque_ventouses` est libre autour de l'AX-12 (palonnier coaxial à
`Axe rotation`, face contre la plaque, angle limite 0 à 90°). La plaque ne doit pas être
fixe : c'est ce qui empêchait la rotation dans les versions précédentes.

Macros : `tools/solidworks/pince/` (à importer dans l'éditeur VBA, fichiers en Windows-1252).

### Plaque

Repère : origine sur l'axe de l'AX-12, x = X `ROBOT` (latéral), y vers le haut, z vers
l'avant ; z = 0 ↔ Z `ROBOT` 123. Dans la pièce : X pièce = −y, Y pièce = x, Z pièce = z.

| Élément | Cote |
|---|---|
| Voile | 244 × 240 mm (bords à y ±120, x ±122), z 5 à 8,15 (3,15 mm), coins R35 ; dos (z = 5) contre le palonnier, face avant plate |
| Dégagement raccords coins | rebord (3,5 mm, z −1 à 5) ôté dans les 4 coins sur |y| 105 à 115, |x| 87 à 105, pour les raccords des rangées haute et basse (rebord ramené à y ±116,5, coins R35 : le raccord y entrait de 10,8 mm³) ; feature `Degagement raccords coins` |
| Ventouses | x ±100, y −110 / 0 / +110 ; rangée du milieu : JXD B20-2 (`actionneurs/jxd_b20_2`, lèvre Ø24) ; rangées haute et basse : `actionneurs/ventouse_soufflet_d20` (lèvre Ø20, même col Ø14,5 × 5, même alésage Ø5, même hauteur 19 mm, référence **à choisir**), bord de lèvre à y ±120, dans le contour ; col Ø14,5 au fond d'un lamage Ø14,8 × 1 de la face (z 7,15), tenu par un raccord coudé cannelé M5 (`actionneurs/raccord_coude_m5_cannele`) vissé par l'arrière à travers un trou Ø5,3 dans l'alésage Ø5 de la ventouse (≈ 2,8 mm de filet dans le caoutchouc) ; corps du raccord contre le dos du voile (z 5 à −3, comme l'ancien raccord), cannelure vers le centre ; lèvres à z 26,15 (Z `ROBOT` 149,2) |
| Course des ventouses | libre : rien devant la face (z 8,15) ; écrasement de la B20-2 non publié : à mesurer (la pierre s'arrête au plus tard à z 14,15, sur le col) |
| ToF | colonne x = −55, y 110 / 0 / −110, plus un 4e en x = +55, y −110 (rangée du bas) : la paire du bas, 110 mm d'entraxe, donne le cap de la pile, θ = atan((d₊ − d₋) / 110) ; le 4e est le symétrique du ToF du bas par x = 0, tourné de 180° pour garder la lumière des fils côté extérieur ; Pololu au fond d'un logement de la face (fond à z = 6), capteur affleurant (z 8,2) ; 2 vis M2 autotaraudeuses, fils par une lumière |
| Ajour de la case du bas, colonne centrale | ramené à x ±43 (au lieu de −43 à +64) pour laisser la semelle du 4e ToF |
| Passages tuyaux | fentes des nervures horizontales x ±77 à 89 (deux tubes), et des nervures verticales : x = −68 pour y −61 à −78 (tubes de gauche), x = +68 pour y −79,5 à −96,7 (tubes de droite) ; nervure conservée sur 1,5 mm côté voile (z 3,5 à 5) ; features `Passages tuyaux` et `Passages tuyaux sortie cut` |
| Sortie des tuyaux | pont imprimé derrière la case centrale du bas : x −63 à −53, y −58 à −99,5, z −14 à −8, sur deux pieds (sur la nervure y = −58 et en y −97,5 à −99,5, jusqu'au voile) ; 6 trous Ø4,4 suivant z en x = −58, y −62,5 / −68,9 / −75,3 (tubes de gauche, haut → bas) puis −81,7 / −88,1 / −94,5 (tubes de droite) ; chaque tube court dans la plaque, se courbe (r 10) entre la nervure et le pont et sort vers l'arrière ; features `Pont sortie tuyaux`, `Pieds pont sortie`, `Trous pont sortie cut`, `Amincissement pont sortie` |
| Gravure | mot GALILEO (lettrage du club seul), 92 × 15 mm, 0,6 mm en creux sur la face avant ; centré en x = 0, y = +30 (entre l'axe de l'AX-12 et la rangée du haut), lisible robot vu de face ; contours dans l'esquisse `Esquisse gravure GALILEO` |
| Arrière | rebord, nervures (y ±58, x ±68) et anneau r 46 à 50 autour de l'AX-12, z −1 à 5 ; passages de tuyaux dans les nervures ; seul le pont de sortie dépasse derrière z = −1 |
| Ajours | 13 grandes fenêtres arrondies, une par case, voiles de 4 mm le long des nervures |
| Palonnier | 4 × M2 × 6 par l'avant (carré de 8 mm à 45°), dégagement Ø9 du moyeu ; axe de référence `Axe rotation` |

Impression : face avant à plat sur le plateau (256 mm), sans support.

### Bloc pompes

Repère de `pompes_pince` : l'ancienne origine du corps de l'AX-12 (pieds à Y −16,8, sur le
dessus du profilé), X latéral, Y haut, Z avant. Dans `ROBOT`, le bloc est **fixe**, tourné de
−90° autour de Y (avant du bloc vers −X, largeur suivant Z) : origine en (−129 ; 136,84 ;
−1,5), soit X −139,6 à −78,9 (carte comprise), Y 120,1 à 267,6, Z −83,5 à 80,5. Il pose sur
`profile_2020-1` (configuration `174mm`, X −130 à −110, Y 100 à 120, Z −86,3 à 87,7), entre les
faces intérieures des montants droits avant (`profile_2020_330-6`) et arrière (`-5`).
**Fixation de la traverse : assemblage caché par les bouts taraudés** (décidé en novembre
2026, rien à dessiner). Les équerres et les plaques de jonction ne passent pas : au-dessus, le
bloc ne laisse que 2,8 et 7,2 mm ; à l'avant, la face intérieure du montant porte le rail
MGN9 de l'ascenseur (X −110 à −103,5) sur toute sa hauteur ; dessous à l'arrière, le portique
de l'encodeur arrive à 7 mm sous la traverse (vérifié sur les boîtes dans `ROBOT`). Montage :
tarauder M5 l'alésage central (Ø 4,2) des deux bouts de la traverse ; visser dans chaque bout
une vis M5 × 10 à tête bombée (ISO 7380), tête à 4 mm du bout ; percer Ø 6 chaque montant
dans l'axe de la vis (X −120, Y 110), par sa face opposée à la traverse : face avant
(Z 107,67) du montant avant, derrière la joue avant en plexi, et face arrière (Z −106,33) du
montant arrière, derrière le dos ; glisser les têtes dans les rainures tournées vers la
traverse, serrer par ces trous avec une clé de 3, joue et dos démontés. Jeux : 2,8 mm au montant arrière,
7,2 mm au montant avant, ≈ 2,2 mm (calcul sur les boîtes) au soutien du profilé mobile qui
passe à côté, 15 mm sous le BAU, 13 mm sous la traverse du Graal ; aucune interférence sur
toute la course.

| Élément | Cote |
|---|---|
| Encombrement | X ±82, Y −16,8 à 130,8 (au-dessus de l'axe), Z −36,5 à 10,6 (carte jusqu'à −50,1) : rien sous le profilé, 16 mm seulement derrière lui ; angles arrondis |
| Allègements | pieds en U, ajours dans le dos (au-dessus et au-dessous de la ligne d'appui des pompes) et dans les étagères (de part et d'autre de la ligne d'appui) ; parois et étagères de 2 mm |
| Pompes | couchées (axe X), 2 par étage, embout vers l'arrière ; fils par six passages 5 × 8 mm dans le dos (X ±4,3 à 9,3), à côté des cosses ; logements de 27,6 × 73,1 mm (5 mm pour les fils côté cloison centrale) ; tenues entre le dos et le capot avant |
| Électrovannes | derrière le dos, une par pompe, entre deux nervures, butée côté centre ; logement de 13,5 mm (Z −34,5 à −21) pour la vanne NF de 20 × 15 × 13, corps à X ±10 à 30 (embout à 5 mm de l'embout IN de la pompe) ; calées côté centre par deux plots aux coins du corps (X ±5,5 à 9,6), le milieu restant libre pour la mise à l'air et les fils ; tenues par le capot arrière ; embout Ø3 × 7 vers celui de la pompe (le T se loge entre les deux) |
| Pieds | X ±44 à 56, posés au-dessus du profilé de part et d'autre du support de l'AX-12 ; 2 × M5 dans la rainure du dessus (écrous marteaux), à X ±63 |
| Capot avant | 2 mm, 4 × M3 dans des inserts (oreilles du bloc) ; une barre par étage appuie sur l'axe des pompes |
| Capot arrière | 2 mm (Z −36,5 à −34,5, reculé de 1,5 mm pour la vanne de 13 mm), 2 × M3 dans le montant central ; six fentes 5,3 × 12 mm (X ±4,3 à 9,6) en face du bout des vannes pour les fils des vannes et des pompes vers la carte ; 4 bossages à inserts pour la carte (26 × 64 mm, composants jusqu'à Z `ROBOT` 56,5) |
| Échappement | une lumière dans chaque paroi d'extrémité |

Montage : visser le bloc sur la traverse, glisser les pompes par l'avant (face −X, côté flanc
droit : 22 mm jusqu'au plexi, démonter le flanc), poser le capot avant ; glisser les vannes
par l'arrière, raccorder, poser le capot arrière et la carte.

### Support de tuyaux et tracé

`ascenseur/support_tuyaux_pince` (dans `ventouse_ascenseur`, fixe, à l'ancienne position de
`pompes_pince` ; il monte avec l'ascenseur) :
bras de 20 × 7,2 mm sous le profilé 2020, d'avant en arrière (Z `ROBOT` 33 à 107,7),
vissé dans la rainure du dessous (1 × M5 × 12 + écrou marteau, X 0, Z `ROBOT` 97,7 ;
tenon de 5,8 × 1,5 mm dans la rainure contre la rotation), et peigne de 56 × 55 × 6 mm
(X −12 à 44, Y `ROBOT` 66 à 121, Z 33 à 39) percé de 6 trous Ø4,2 en diagonale. 29 cm³.

| Tube (ventouse) | Sortie plaque (x, y) | Trou du peigne (X, Y `ROBOT`) |
|---|---|---|
| gauche haut | −58, −62,5 | −6,3 ; 117,1 |
| gauche milieu | −58, −68,9 | 1,9 ; 109,0 |
| gauche bas | −58, −75,3 | 10,0 ; 100,8 |
| droite haut | −58, −81,7 | 18,2 ; 92,7 |
| droite milieu | −58, −88,1 | 26,3 ; 84,6 |
| droite bas | −58, −94,5 | 34,5 ; 76,4 |

Chaque trou du peigne est la position de sa sortie à 45° de rotation, écartée de 1,8 × autour
de (15 ; 67) puis remontée de 27 mm : à mi-course les tubes libres sont presque droits, et la
plaque ne fait que les cisailler de ±45° autour de cette position. Sorties et peigne restent
sous le profilé (Y `ROBOT` ≤ 113) sur toute la course 0 → 90°, c'est ce qui rend les 90°
possibles : un tracé qui sort au-dessus de y = −44 passe devant le profilé (15 mm entre la
plaque et sa face avant) et se coince ; dans les deux sens (±90°) aucun tracé ne tient.

- Tube libre (pont → peigne) : longueur droite + 90 mm de mou, soit 191 / 189 / 190 /
  196 / 202 / 209 mm (gauche haut → droite bas). Couper à la longueur, repérer les tubes.
- **Obsolète depuis que le bloc est sur le châssis** (novembre 2026) : les deux puces
  suivantes décrivent l'ancien côté fixe (peigne → té, bloc sur l'ascenseur). Le nouveau
  tracé, peigne (mobile) → tés du bloc (fixe, X −79 à −95), avec une boucle de service de
  104 mm de course, **n'est ni dessiné ni réservé** : voir « À faire ».
- Côté fixe (peigne → té), **tubes de gauche** : du té, le tube part vers l'arrière dans
  l'axe de l'embout de la pompe (X −45,1), rejoint son couloir derrière le bloc (X −40,5 /
  −45,5 / −50,5 pour haut / milieu / bas, Z `ROBOT` 56 à 60), descend sous le profilé,
  repart vers l'arrière jusqu'à Z 23, passe derrière le peigne et y entre par l'arrière.
  Le tube qui descend le plus bas est le plus à l'extérieur : aucun ne croise un autre.
  Rayon de courbure ≥ 10 mm (PU 4 × 2,5). Ce passage est réservé dans la CAO par
  `zone_tuyaux_gauche_pince` (voir « Zone réservée aux tubes »). Colliers sur le bras.
- Côté fixe, **tubes de droite** : symétriques de la gauche (couloir X +40,5 / +45,5 / +50,5
  derrière le bloc, Z 56 à 60), sauf en bas : le peigne s'étend jusqu'à X +44, donc les
  tubes repartent vers l'arrière **au-dessus du peigne** (Y `ROBOT` 1,6 mm au-dessus de son
  bord haut, 1,7 mm sous le profilé), puis redescendent derrière lui jusqu'à leurs trous.
  L'ancien tracé (couloirs X +88 à +100 à Z 23, puis retour vers l'avant jusqu'aux tés)
  traversait la traverse haute de l'ascenseur (Z 33 à 53) en haut de course : abandonné.
  Réservé par `zone_tuyaux_droite_pince`.
- Le volume derrière la pince, sous le profilé (Z `ROBOT` 20 à 110, Y 40 à 120), doit rester
  libre : à vérifier quand le Pi, la batterie et les cartes seront dessinés.

Simulation (page « Pince Galileo — tubes en rotation ») : forme d'équilibre de chaque tube
(courbe lisse de longueur imposée, encastrée au pont et au peigne, qui minimise la flexion et
évite pièces et autres tubes), recalculée tous les 3° de 0 à 96°. Avec 90 mm de mou : jeu
≥ 0,3 mm avec les pièces, ≥ 0,1 mm entre tubes, rayon de courbure ≥ 9,6 mm jusqu'à 96°
(PU 4 × 2,5 : 10 mm annoncé, donc à la limite). De 50 à 90 mm de mou : aucun contact avec une pièce jusqu'à 90°, les tubes se
touchent entre eux. En sens inverse : tubes tendus et 5,6 mm d'interférence. Obstacles sur
une grille de 2 mm (±1 mm), pas de gravité, pas de frottement.

### Mouvements et contrôles

Pour vérifier les mouvements dans `ROBOT.SLDASM` (glisser à la souris) :

- **Ascenseur** : contrainte limite `Course ascenseur` (chariot ↔ rail, dans
  `ascenseur_module_ventouse`) de **68,77 à 172,77 mm** (cote 120,77, variation ±52), soit
  l'axe de l'AX-12 de **123 mm** (bas de course : plaque et lèvres basses à 3,06 mm du sol)
  à **227 mm** (haut de course : bord haut de la plaque et des lèvres hautes à 347,06 mm,
  sous les 350 mm). Axe = cote + 54,23 mm. Position enregistrée : 120,77 mm, axe à 175 mm
  (hauteur de rotation). Prise d'une pile à 165 mm (rangées à 55 / 165 / 275 mm).
- **Rotation de la plaque** : contrainte limite `Rotation plaque` de 0 à 90°, dans
  `ventouse_ascenseur` : glisser `plaque_ventouses` (ou une ventouse).
- **Sens imposé** par les tuyaux : de 0 à +90° dans le sens trigonométrique vu de face
  (le pont de sortie, en bas à x < 0 au repos, part vers +X). Plage sûre −10° à +93° ;
  au-delà de −15° le pont touche le soutien du profilé (`soutien_profile_horizontal`),
  au-delà de +96° le soutien ou le chariot MGN9. À borner dans l'AX-12 (limites d'angle
  CW/CCW en EEPROM) et pas seulement dans le code. Le sens de la contrainte limite
  SolidWorks n'a pas été vérifié par macro : en glissant la plaque, le pont doit partir vers +X.
- `ascenseur_module_ventouse` (dans `ROBOT`) et `ventouse_ascenseur` (dans le module) sont
  **flexibles** : glisser la plaque la fait monter ou tourner.
- La rotation n'est sûre qu'avec l'axe entre 169 et 181 mm du sol (ventouses à 167,1 mm
  de l'axe, pierre à 169,3 mm, 350 mm en haut) : aucune contrainte ne lie les deux
  mouvements, c'est à la stratégie de le garantir. À 169 mm, le coin d'une pierre unique
  passe 0,3 mm sous le sol (rayon 169,3) : prendre 170 mm. Deux pierres tenues (rangées du
  milieu et du haut) balaient jusqu'à 229,8 mm de l'axe : à 169 à 181 mm, la pierre du haut
  monte à 399 à 411 mm, ce qui n'est permis que dans une zone de construction (pierre hors
  château ≤ 350 mm, FAQ 281). Voir « Porte en deux voyages ».
- Le **sens** obtenu par la contrainte `Rotation plaque` n'est pas garanti : selon la
  position de départ, le solveur résout +89° ou −89° (vérifié par macro, novembre 2026).
  Contrôler qu'à 89° la ventouse basse gauche (`ventouse_soufflet_d20-5`) est passée à
  X ≈ +108 ; sinon, glisser la plaque depuis 45°.
- **Transmission** (`ascenseur_transmission`, voir plus bas) : rigide, elle ne bouge pas ;
  l'accroche, liée au profilé mobile, glisse le long du brin avant de la courroie, qui
  reste une pièce figée (représentation : dans le vrai robot, c'est la courroie qui défile).
- Une contrainte limite laisse la pièce n'importe où dans sa plage : changer la cote
  nominale de `Course ascenseur` ne fait **monter** le chariot que si la nouvelle cote est
  au-dessus de la position courante. Pour redescendre, glisser à la souris.

Contrôles de novembre 2026 (porte en deux voyages) : voir « Porte en deux voyages ». Plus
ancien, contrôlé par `pince_verification.bas` : aucune interférence de la pince dans `ROBOT` à
l'axe 165 mm (0°) et 175 mm (0°, 45°, 90°) ; 215 mm contrôlé avant l'allègement (on n'a
fait qu'enlever de la matière depuis). Rien de la plaque derrière z = −1, sauf le pont de
sortie des tuyaux (z −14, sous le profilé de 0 à +90° : voir le sens imposé ci-dessus)
(le profilé et ses soutiens commencent à −10,3) ni à moins de 46 mm de l'axe derrière le
voile (corps de l'AX-12). Le capot avant du bloc est à 2,7 mm des raccords des ventouses.
Recontrôlé après le passage aux ventouses B20-2 et à la vanne de 13 mm (détection
d'interférences de `ventouse_ascenseur`, plaque à 0°, ±45° et ±90°) : aucune interférence ;
`pompes_pince` seul : aucune.
Périmètre : 1179 mm au départ ; 1399 mm avec une pile au contact des lèvres, 1380 mm
ventouses écrasées (≤ 1400 mm déployé).

Limites :

- Le palonnier de l'AX-12 porte la plaque en porte-à-faux (≈ 0,4 kg avec les ventouses)
  et tout l'effort quand le robot pousse une pile : approche à faible effort, ou palier
  de reprise si l'AX-12 prend du jeu. Aucun calcul de résistance.
- Le bloc pompes, fixe, occupe X −140 à −79, Y 100 (traverse) à 268, Z −86 à 88, côté
  droit du robot : le vérifier quand le Pi, la batterie et les cartes seront dessinés. Le
  volume au-dessus de l'AX-12 est libre.
- Les tuyaux ne sont pas dessinés dans SolidWorks ; leur tracé est fixé par le pont de
  sortie (plaque) et le peigne de `support_tuyaux_pince` (fixe), et vérifié en simulation
  (voir « Tuyaux et rotation »).
- Pompe, vanne et ventouse aux cotes des vendeurs (`fiches_achats/`), à relever à
  réception ; la pompe CAO (`pompe_12v_generique`) a déjà les cotes de la pompe 370
  achetée (Ø27, 58 mm hors embouts). Cotes Pololu approchées.
- **Hypothèses à vérifier à réception** : hauteur du col de la B20-2 (5 mm) et forme du
  soufflet, que le vendeur ne cote pas ; raccord cannelé M5 modélisé en cube de 8 avec
  5 mm de filet et une cannelure Ø4 × 8 (pas de plan vendeur). Si le filet est plus court,
  la ventouse ne tient que par 2 mm de caoutchouc : la coller ou passer à un raccord
  plus long.

### Porte en deux voyages (novembre 2026)

But : une porte (deux pierres debout collées, une couchée dessus, dessous à 320 mm, dessus à
430 mm) avec la pince actuelle, sans nouvel axe. Voyage 1 : les deux pierres du haut d'une
carrière, tenues par les rangées du milieu et du haut, dressées ensemble par l'AX-12. Voyage 2 :
la pierre du haut d'une autre carrière, prise par sa bande basse avec la rangée haute (axe à
123 mm, lèvres hautes à 233 mm, pierre de 220 à 330 mm), montée de 104 mm jusqu'à l'axe 227 mm :
dessous du linteau à 324 mm, 4 mm au-dessus des piliers.

| Modification | Avant | Après |
|---|---|---|
| Course (`Course ascenseur`) | 110,77 à 160,77 mm, axe 165 à 215 mm | **68,77 à 172,77 mm, axe 123 à 227 mm** |
| Fin de course (`Distance79`) | 110,5 mm, bascule à l'axe 165 mm | **68,5 mm** (−42), bascule à l'axe 123 mm |
| Plaque | 244 × 254 mm, 162,5 cm³ | **244 × 240 mm** (bords à ±120 de l'axe), 160,1 cm³ ; rebord dégagé aux 4 coins |
| Ventouses haute et basse | JXD B20-2, lèvre Ø24 (bord à ±122) | **`ventouse_soufflet_d20`**, lèvre Ø20 (bord à ±120), référence **à choisir** |
| Bloc pompes | sur l'ascenseur, haut à axe + 130,8 (357,8 mm à l'axe 227) | **fixe sur le châssis**, traverse 2020 de 174 mm, haut à 267,6 mm |

Dans la plaque de 240 mm : logements des ToF des rangées ±110 jusqu'à y ±119,15 (paroi de
0,85 mm au bord, à surveiller à l'impression), carte Pololu jusqu'à ±118,9 ; lamages des
ventouses à ±117,4 ; pont de sortie des tuyaux (y −58 à −99,5) et nervures inchangés, dans
le contour ; fenêtres de la case centrale haute et basse raccourcies de 7 mm (paroi de 4 mm
gardée) ; semelles des ToF ramenées à ±119,5.

Le bloc ne pouvait pas descendre à axe + 120 en gardant les pompes Ø27 : haut du corps de
l'AX-12 à axe + 38,5, trois étages de 27 mm, donc axe + 119,5 sans aucune paroi (≈ 124 avec
des étagères de 1 mm). Options présentées : pompes plus petites, moins de pompes, bloc sur le
châssis ; l'équipe a choisi le châssis. `support_tuyaux_pince` (peigne) reste sur la pince.

Contrôles dans `ROBOT` (macro, détection d'interférences de tout l'assemblage, moteur compris ;
plus de zone réservée aux tubes, voir « À faire ») :

| Axe (mm) | Plaque | Point haut / bas de ce qui monte | Interférences nouvelles |
|---|---|---|---|
| 123 | 0° | 243,1 / **3,06** (plaque et lèvres basses) | aucune |
| 165 | 0° | 285,1 / 45,1 | aucune |
| 175 | 0° | 295,1 / 55,1 | aucune |
| 175 | 45° | 333,6 / 16,6 | aucune |
| 175 | 89° | 298,5 / 51,6 | aucune |
| 169 | 89° | 292,5 / 45,6 | aucune |
| 181 | 89° | 304,5 / 57,6 | aucune |
| 227 | 0° | **347,06** / 107,1 | aucune |

À 89°, sens vérifié : la ventouse basse gauche passe à X +108 (pont vers +X). Restent les
221 interférences déjà présentes avant ce travail, toutes hors de la pince : modèles internes
du microswitch (patins et fin de course), pince et ascenseur du Graal, écran et cadre dans le
flanc, servo42d, rails MGN12 des encodeurs (< 0,001 mm³), corps multicorps des pompes.

Jeux mesurés (outil Mesurer par macro) : à l'axe 123 mm, plaque à 11,3 mm de `chassis_base`,
peigne à 2,2 mm du moteur de l'ascenseur, 4,2 mm du berceau du moteur de roue gauche et 12,5 mm
du droit, 22,8 mm de `support_moteur_ascenseur` ; fin de course : voir « Transmission ». À
l'axe 227 mm : plaque à 69,1 mm et `support_dynamixel` à 35,0 mm de la traverse haute, peigne
à 92,3 mm, bloc d'accroche à 76,0 mm de la poulie haute, plaque à 14,3 mm du toit.

Périmètre au départ : **1156 mm** (enveloppe convexe, en plan, des points extrêmes de toutes
les pièces de `ROBOT`, tous les 5°, pince du Graal sortie) ; méthode différente de celle qui
donnait 1179 mm, non recoupée, mais aucune pièce ne sort plus qu'avant (lèvres Ø20 au lieu de
Ø24, bloc à l'intérieur).

Points ouverts :

- **Tubes** : le tracé peigne (mobile) → tés du bloc (fixe) n'est ni dessiné ni réservé ; il
  faut une boucle de service sur 104 mm de course, à réserver dans la CAO (comme les anciennes
  zones) et à simuler avec la rotation. Tubes plus longs, volume mort plus grand : temps de
  prise à mesurer.
- **Marge au sol** : 3,06 mm à l'axe 123 mm pour 3 mm exigés ; le robot bascule de ±0,3°
  (±0,8 mm à la plaque, voir « Contact au sol »). Régler la butée logicielle basse à 124 mm
  ou accepter le risque ; la relation 123 → 227 (104 mm) fixe la hauteur du linteau.
- **Ventouse Ø20** : `ventouse_soufflet_d20` est une pièce de principe (profil de la B20-2
  ramené à une lèvre Ø20) ; choisir la référence (JXD B15-2 ou équivalent, lèvre ≤ Ø20, col
  Ø14,5, M5), recoter la pièce et la propriété « Référence fournisseur ». Force théorique à
  −50 kPa ≈ 11 à 13 N par ventouse, contre ≈ 19 N pour la B20-2 : le linteau, tenu par sa
  bande basse avec deux ventouses seulement et en porte-à-faux de 55 mm, est à essayer sur
  une vraie pierre.
- **Hauteur des pierres** : le dressage de deux pierres et le linteau dépassent 350 mm
  (≈ 400 mm pendant la rotation, 434 mm pour le linteau) : seulement au-dessus d'une zone de
  construction (règlement E.1.b, FAQ 281). L'actionneur, lui, reste à 347 mm.
- **Logiciel** (`robot.yaml`, URDF, `gripper_guard`) : course 0–104 mm au lieu de 0–50,
  nouvelles positions, bloc pompes fixe ; à reprendre par l'équipe logiciel.
- `zone_tuyaux_gauche_pince` et `zone_tuyaux_droite_pince` ne sont plus utilisées.

### Contraintes de l'ascenseur (corrigées en novembre 2026)

- `ascenseur_module_ventouse` était sur-contraint : les deux chariots étaient guidés chacun sur
  leur rail (Coïncidente10, Coïncidente11, Largeur2 sur `mgn9h_chariot-2`, en plus de
  `mgn9h_chariot-1`) alors qu'ils sont liés rigidement par le profilé, et `Distance1` cotait
  l'écart entre les deux rails, tous deux fixes. Ces quatre contraintes sont **supprimées**
  (désactivées, pas effacées) : seul `mgn9h_chariot-1` guide le profilé, borné par `Course ascenseur`.
- `ascenseur_graal` dans `ROBOT` : `Coïncidente12` (arête du moteur sur l'arête du berceau du
  moteur de roue) contredisait `Coïncidente8` (support posé sur la plaque) de 1,71 mm. Elle est
  supprimée et remplacée par `Position graal avant-arriere` (plan de face du sous-assemblage à
  961,51 mm du `Front Plane`, position inchangée). Plus aucune erreur de contrainte à l'ouverture.
- La pince graal n'a pas de contrainte de course : rien ne l'arrête quand on la glisse.

## Pince à tiroir (novembre 2026)

Pince qui construit la porte en un seul voyage (`pince_tiroir.md`) : la tête du linteau, fixe
sur le profilé mobile de l'ascenseur, tient la pierre du haut (S3) ; la plaque basse, sur
l'AX-12 porté par un tiroir de 140 mm, tient la paire (S1, S2), la sort de dessous S3 et la
dresse. `ascenseur/pince_tiroir.SLDASM` (flexible) remplace `ventouse_ascenseur` et
`support_dynamixel` dans `ascenseur_module_ventouse` (désactivés, pas effacés).

**Servos : depuis le 25 novembre 2026, les deux AX-12 du tiroir sont des ST3215** (voir
« Servomoteurs ST3215 »), posés au même axe et à la même face de palonnier. Les mentions de
l'AX-12 ci-dessous décrivent la conception et les calculs d'origine (D7 compris), faits avec lui.

**Ce qui n'est pas vérifié ou ne tient pas** (détail dans « Rapport de contrôle ») :

- **Raideur du tiroir sorti (D7) : tenue en simulation, pas au banc, marge faible.**
  SolidWorks Simulation (statique linéaire, chariot PETG E 2000 MPa, rail acier tenu sous le
  patin) : **0,42° de tangage, 0,23° de roulis, 0,95 mm au plus aux lèvres** (D7 : 0,5° et
  1,5 mm). Le chariot d'avant ne tenait pas (0,78°, 2,05 mm) : tout tenait par la face de
  5 × 12,3 mm entre le pont et la bande ; il est renforcé (voir « Raideur »). Hors du modèle :
  raideur angulaire du patin, jeu du palonnier et du boîtier de l'AX-12, vis M3 dans le PETG,
  souplesse de la plaque basse, module du PETG **imprimé** (à 1700 MPa, le tangage monte à
  ≈ 0,49°). À vérifier au banc avant d'imprimer la plaque basse.
- **Contrôles avec les pierres non faits en CAO** : `jeu/pierre.SLDPRT` et
  `ascenseur/essai_porte.SLDASM` ne sont pas créés, les positions nommées E1 à E11 ne sont pas
  enregistrées. Les jeux avec S3 et la paire sont **calculés sur les cotes**, pas mesurés.
- **E3** : la paire glisse sous S3 **en contact**, et c'est voulu : la tête et la plaque
  montent ensemble, S3 ne peut pas être décollée avant. La contradiction était dans la
  rédaction du contrôle 7.1 de `pince_tiroir.md`, corrigée (**à confirmer en équipe**).
  Efforts, calculés avec une pierre de 0,5 kg supposée : frottement carton sur carton
  (μ 0,3 à 0,5) de 1,5 à 2,5 N vers l'avant, qui tire S3 hors de ses ventouses ; 2 D20 à
  −58 kPa (catalogue de la pompe, pas mesuré) tiennent ≈ 36 N en théorie. Couple sur le
  pignon : 0,08 N·m, pour 1,5 N·m à l'AX-12. **Le vrai risque vient après s = 110** : S3 ne
  tient plus que par 2 soufflets, en porte-à-faux de 55 mm (0,27 N·m), jusqu'à la pose (E10).
  Si elle pique du nez d'un angle φ, son arête avant descend de 110·φ, et φ ≈ 2° mange les
  4 mm de marge au-dessus des piliers en E10. Critère proposé au banc (vraies pierres, vraie
  pompe) : **φ ≤ 1°**. Même hypothèse que la porte en deux voyages (ADR-072).
- **P5** : la structure de la plaque basse reste devant Z 123, mais les raccords coudés et les
  tubes descendent à Z 120 (comme sur la plaque actuelle). Ils restent à 89 mm au plus
  au-dessus de l'axe pendant la rotation, S3 commence à 97 mm : jeu ≥ 8 mm, calculé.
- **Tubes** : passage réservé (`zone_tuyaux_tiroir`), pas simulé ; le support de la boucle
  du tiroir derrière le profilé (goulotte ou colliers) n'est pas dessiné.
- **Masses et centre de gravité** : les pièces de `ROBOT` n'ont pas de matériau ; masses
  estimées (volume × 1,27 g/cm³ pour le PETG, catalogue pour le commerce), centre de gravité
  du robot non calculé.
- **Ascenseur** : il porte maintenant ≈ 0,73 kg (pince à tiroir) au lieu de ≈ 0,38 kg ; ni la
  courroie ni le pas-à-pas ne sont recalculés.
- **Périmètre** : mesuré par un majorant (coins des boîtes englobantes), jusqu'à 60° de
  rotation ; tenu pince du Graal rentrée (1379,7 au plus), **dépassé (1421) si la pince du
  Graal est sortie** pendant que le tiroir est sorti.
- **Jeu de la zone des tubes ≥ 1 mm** : non mesuré (seulement l'absence d'interférence).
- **Impression** : contrôlée sur les boîtes englobantes (toutes les pièces < 256 mm), rien
  n'est encore imprimé.

Points ouverts, à trancher en équipe :

- masse d'une pierre (carton, non pesée) : **0,5 kg supposé** partout (T4, D7) ;
- position des trous du rail acheté : premier trou à 10 mm et pas de 25 mm **supposés** ;
- tags ArUco des pierres par rapport aux ventouses à X ±85 : non vérifié ;
- le pignon passe sous la traverse haute de l'ascenseur : **8,17 mm** mesurés (et non
  2,1 mm, valeur de la zone réservée, qui était une boîte) ;
- « limites du château » : la porte ne se construit que depuis la cour (FAQ n° 281), et les
  pierres dépassent 350 mm pendant le dressage et la pose du linteau (pièces du robot, elles,
  ≤ 346,76 mm).

### Pièces et repère

Repère commun des pièces du tiroir et de la tête : origine à X 0, sur le **dessus** du
profilé mobile, au milieu de sa profondeur ; axes de `ROBOT` (X gauche, Y haut, Z avant). Dans
`ROBOT`, ce repère est à Y 106,22 + L, Z 97,67 : l'axe de l'AX-12 de la plaque est à
**Y 123,06 + L** (le « 123 » des documents est arrondi ; d'où les 3,06 mm sous la plaque en
bas de course). Repère de la plaque basse : origine sur l'axe de l'AX-12, z = 0 à l'arrière
de la plaque (Z 122,97 dans `ROBOT`, tiroir rentré). Toutes les esquisses sont entièrement
cotées.

| Fichier | Matière | Volume, masse | Rôle |
|---|---|---|---|
| `tiroir_berceau` | PETG | 24,5 cm³, 31 g | fixe sur le profilé : patin, 2ᵉ AX-12, poteau de butée, patte arrière |
| `tiroir_chariot` | PETG | 92,3 cm³, 117 g | mobile, vissé sur le rail : crémaillère, AX-12 de la plaque, talon de butée, renforts (D7) |
| `tiroir_pignon` | PETG | 18,6 cm³, 24 g | 40 dents, module 1,5, sur le palonnier du 2ᵉ AX-12 |
| `tiroir_butee` | PETG | 9,4 cm³, 12 g | butée d'indexage de la plaque basse |
| `plaque_basse_structure` | PETG | 106,7 cm³, 136 g | plaque basse |
| `plaque_basse.SLDASM` | — | ≈ 167 g | structure, 2 B20-2, 2 D20, 4 raccords, 3 ToF (rigide) |
| `tete_linteau_structure` | PETG | 32,0 cm³, 41 g | bandeau de la tête |
| `tete_linteau_montant` | PETG | 19,8 / 19,0 cm³, 25 / 24 g | configurations `droite` / `gauche` |
| `tete_linteau.SLDASM` | — | ≈ 105 g | bandeau, 2 montants, 2 D20, 2 raccords, 1 ToF (rigide) |
| `tiroir.SLDASM` | — | — | berceau, patin, rail 200 mm, chariot, 2 `ax12`, pignon, butée, plaque basse |
| `zone_tuyaux_tiroir` | — | — | passage réservé aux tubes et câbles, orange, exclu de la nomenclature, configurations E1, E4, E6, E9 |
| `pince_tiroir.SLDASM` | — | ≈ 0,73 kg | tiroir (flexible), tête, zone des tubes |

Masses du commerce prises : AX-12A 54,6 g, rail MGN12 0,65 kg/m (130 g), patin MGN12H 45 g ;
ventouses (≈ 4 à 5 g), raccords (≈ 3 g) et ToF (0,5 g) estimés. Partie mobile du tiroir (sans
pierres) : **≈ 0,47 kg** (chariot, rail, AX-12, plaque basse). Tiroir sorti avec la paire
(2 × 0,5 kg), le centre de gravité de l'ensemble mobile avance de 140 mm : sur un robot de
≈ 5,4 kg (`robot.yaml`), ≈ 12 mm à vide et ≈ 32 mm avec la paire ; le robot s'appuie alors sur
ses patins avant (0,5 mm de jeu), sans basculer.

### Tiroir : guidage, transmission, butées

- **Guidage** : un rail MGN12 de 200 mm **mobile** (X 66 à 78), chariot du tiroir vissé
  dessus (7 × M3 auto-formeuses par-dessous le rail), un patin MGN12H **fixe** sous le rail,
  sur l'assise du berceau. Le patin est centré à **Z −2,5** (et non sur le milieu du profilé) :
  tiroir rentré, le raccord coudé de la ventouse du milieu gauche le touchait de 0,16 mm ; il
  en reste 1,04 mm. Contrainte `Course tiroir` : limite de 0 à 140 mm (bout arrière du rail ↔
  plan de face du berceau, 176,67 à 36,67 mm), refaite par `CreateMateData` (celle d'origine
  bloquait le tiroir).
- **Transmission** (D5, option A) : crémaillère de 32 dents taillée dans la bande du chariot
  (X 66 à 78, sommet Y 24,4, de Z −155,97 à −6,33), flancs droits à 20°, épaisseur au primitif
  2,206 mm ; pignon de **40 dents, module 1,5** (Ø primitif 60, tête Ø 63, pied Ø 56,25), flanc
  en arc unique (R 9,114, écart à la développante 0,02 mm), épaisseur 2,206 mm : jeu total de
  0,3 mm au primitif. Pignon sur le palonnier du 2ᵉ AX-12 (axe X à Y 52,9, Z −11,17), face à
  X 66,1 : 4 × M2 à r 8, voile de 4 mm, dégagement Ø 9 du moyeu. Contrainte `Cremaillere
  pignon` (Ø 60, sens inversé). **Mesuré** : 139,7 mm de course → −266,81° (théorie 266,81°),
  donc **140 mm → 267,4°** ; aucune interférence entre dents à 0,3 / 35 / 70 / 105 / 139,7 mm.
- **Butées** (D6) : limites EEPROM de l'AX-12 n° 2 à s = 0 et s = 140 (la contrainte de la
  CAO) ; butées mécaniques à 0,5 mm au-delà. Rentré : la plaque basse vient sur la **butée
  d'indexage** à s = −0,5 (secours : la poutre du chariot touche la paroi du berceau à
  s = −3,5). Sorti : le **talon** du chariot (X 78 à 92, Y 14 à 21, au bout arrière de la
  bande) vient sur le **poteau** du berceau (X 86,5 à 92, face Z −14) à s = 140,5.
- **Servo du tiroir** (ST3215, `feetech_sts3215-2`) : debout sur le berceau, dos sur la `Cale
  ST3215` de 2,5 mm de la paroi, 4 × M2 par l'arrière de la paroi, axe suivant +X. **Servo de la
  plaque** (`feetech_sts3215-1`) : sur la `Cale ST3215` du dos du chariot, axe à Y 16,84 au-dessus
  du profilé ; semelle et poutre basse du chariot abaissées de 5,4 à **4,9 mm** (pour le dessous
  arrondi de l'AX-12 d'origine).

### Butée d'indexage (`tiroir_butee`)

Sur le dessus du profilé, côté droit (X −70 à −50) : semelle (Y 0 à 5), tenon dans la
rainure, 1 × M5 + écrou marteau à X −60 ; un appui de 20 × 25 mm (Y −20 à 5) descend devant la
face avant du profilé, sur laquelle il porte. Sa face avant est à **Z 24,8**, où vient le
méplat arrière de la plaque basse (z 0, x −72 à −48, y −37 à −13) à s = −0,5. L'appui ne monte
pas devant le ToF du milieu ni sa lumière. Effort de poussée sur une pile : plaque → butée →
face avant du profilé, sans passer par le palonnier.

### Plaque basse (`plaque_basse_structure`, `plaque_basse.SLDASM`)

- Voile 204 × 136 mm (x ±102, y −120 à +16), 3,15 mm (z 5 à 8,15), **coins R20**, face avant
  plate ; rebord de 3,5 mm (z 0 à 5), anneau r 46 à 50 autour de l'AX-12 (arasé au bord haut),
  nervures y −55, x ±68 et x 0 (sous l'anneau), méplat d'appui sur la butée.
- Ventouses : rangée du milieu (y 0) 2 × B20-2, rangée basse (y −110) 2 × D20, à **x ±85** ;
  lamages Ø 14,8 × 1, raccords coudés M5 par l'arrière (comme la plaque actuelle) ; lèvres à
  z 26,15, soit **Z 149,12** tiroir rentré (−0,03 mm par rapport à la plaque actuelle : l'AX-12
  porte maintenant sur le dos du chariot).
- ToF : (−55, 0), (−55, −110), (+55, −110), logement de 18,2 × 13,1 au fond à z 6, 2 vis M2
  autotaraudeuses dans des bossages de l'arrière, lumière des broches.
- Palonnier : 4 × M2 à r 8 (à 45°), dégagement Ø 9 du moyeu, axe `Axe rotation`.
- **Rien derrière z 3,7 à moins de 44 mm de l'axe** (`Degagement corps AX-12`) : le corps de
  l'AX-12, fixe, est à z 2,7 ; le haut du rebord le touchait (189 mm³).
- Tubes et fils : ils courent au dos du voile dans des passages entaillés dans les nervures
  (z 0 à 3,5) et quittent la plaque vers l'arrière dans une **fenêtre de sortie x −44 à −22,
  y −14 à +8**, à droite de l'AX-12. Les tubes de gauche passent sous l'axe à y −34 / −40 :
  plus haut, la rotation les amènerait dans le corps de l'AX-12.
- Rotation : contrainte `Rotation plaque basse`, limite 0 à 90° **avec axe de référence**
  (`Axe AX-12 plaque`), ce qui fixe le sens trigonométrique vu de face (la paire part vers
  +X). Contrôlé à 30° par une contrainte d'essai.
- Impression : face avant à plat, sans support (ponts de 13 mm sur les logements des ToF).

### Tête du linteau (`tete_linteau`)

- Bandeau : x ±122, Y 106,84 à 136,84 (ROBOT Y 213 à 243 à L = 0), voile Z 30,3 à 33,45 (même
  plan que la plaque basse), rebord de 3,5 mm, coins R5 ; 2 D20 à **X ±100** (T2 inchangé),
  Y 126,84 ; ToF à (−55 ; 126,84) ; sortie des tubes par une encoche du rebord bas à X −74 à
  −62.
- **Montants (T3, écart)** : colonnes de 10 × 16 mm (Z 5 à 21), bloc de tête jusqu'à
  Z 25,3 vissé dans le bandeau (2 × M3 × 12 + inserts par montant).
  - **droit à X −80** : sur la rainure du dessus du profilé, entre son bout (X −90) et la
    butée d'indexage (X −70) ; M5 + écrou marteau, tenon 5,8 × 1,5 ;
  - **gauche à X +91,5** : le pied (5 mm) se pose sur la semelle du berceau et partage sa
    vis M5 (M5 × 16).
  Raison : le profilé s'arrête à X ±90 et ses bouts sont pris dans les soutiens
  (X ±75 à ±100, dessous et faces) ; à gauche, la semelle du berceau occupe le dessus jusqu'à
  X 97 et le chariot MGN9 commence à X 100,3 : aucun pied ne tient à X 95 à 105.
- Impression : bandeau face avant à plat ; montants couchés sur le flanc.

### Tubes et câbles (`zone_tuyaux_tiroir`)

Le bloc pompes reste fixe sur le châssis, **ni le bloc ni son support ne changent** : le
tracé arrive sur sa face intérieure (X −79) sans le toucher. Tout passe à droite (côté bloc
pompes), loin de la crémaillère (X 66 à 78). Huit corps réservés (repère du tiroir) :

| Corps | X | Y | Z | Ce qu'il réserve |
|---|---|---|---|---|
| `Boucle du tiroir` | −48 à −20 | 2 à 28 | −89 à 25,3 (rentré) ; −19 à 165,3 (sorti) | sortie de la plaque, puis boucle en U **horizontale** (4 tubes et 4 câbles empilés, rayon 12) pour les 140 mm |
| `Brin fixe` | −77 à −48 | 6 à 28 | −25 à 5 | du point fixe de la boucle vers l'arrière, au-dessus de la butée et devant la courroie |
| `Couloir arriere` | −77 à −65 | 2 à 28 | −95 à −25 | entre la courroie (X −63) et le bloc (X −79) |
| `Boucle ascenseur` | −77 à −65 | selon L | −110 à −80 | boucle en U **verticale** de 104 mm jusqu'aux tés (Y ROBOT 190 à 255) |
| `Descente tete` | −74 à −62 | 6 à 110 | −11 à 30,3 | 2 tubes et câble ToF de la tête, derrière le montant droit |
| `Cable AX-12 tiroir` (3 corps) | 21 à 25,5 puis −56 à 25 | 10 à 76 | −33 à −12 | câble du 2ᵉ AX-12, par-dessus l'AX-12 de la plaque |

Configurations : E1 (s 0, L 0), E4 (s 140, L 87), E6 (s 140, L 37), E9 (s 0, L 104).
Longueurs : boucle du tiroir 218 mm, boucle de l'ascenseur ≈ 180 mm ; tube ≈ 0,6 à 0,8 m par
ventouse de la plaque basse. Le peigne `support_tuyaux_pince` disparaît avec
`ventouse_ascenseur`. Reste à dessiner : une goulotte ou des colliers qui portent la boucle du
tiroir derrière le profilé (elle y est en porte-à-faux sur 80 mm).

### Intégration et montage

- `ascenseur_module_ventouse` : `support_dynamixel-1` et `ventouse_ascenseur-3` **désactivés**,
  `pince_tiroir-1` inséré, **flexible**, par trois coïncidences sur le profilé (`Pince tiroir
  avant-arriere`, `hauteur`, `lateral`, mêmes plans que l'ancienne zone : transformations
  identiques). `zone_tiroir` : ses 7 volumes sont devenus des pièces réelles, fonctions
  désactivées dans la pièce et composant désactivé dans le module.
- `tiroir` est flexible dans `pince_tiroir` ; `zone_tuyaux_tiroir` exclu de la nomenclature.
- Montage : (1) patin sous le berceau (4 × M3 fraisées), poser le berceau (2 × M5, la vis de
  gauche plus longue avec le pied du montant gauche), patte arrière (M5 dans la rainure
  arrière) ; (2) rail sur le patin, chariot sur le rail ; (3) AX-12 de la plaque sur le dos du
  chariot ; (4) tiroir sorti, 2ᵉ AX-12 par l'arrière de la paroi, puis le pignon (servo en
  position s = 0, plaque contre la butée) ; (5) butée d'indexage, montant droit, bandeau ;
  (6) plaque basse sur le palonnier ; (7) tubes et câbles, boucles réglées tiroir rentré,
  ascenseur en bas.

### Rapport de contrôle

Méthode : `ROBOT` ouvert **en lecture seule** ; pour chaque état, `ascenseur_module_ventouse`,
`pince_tiroir` et `tiroir` rendus rigides **en mémoire** (jamais enregistrés), L placé dans le
module, s et θ dans `tiroir` (contraintes de positionnement ; θ par une contrainte d'angle
signée provisoire), puis lecture dans `ROBOT`. Ascenseur à 0,3 mm de ses butées (L 0,3 et
103,7).

**Interférences** (détection de tout `ROBOT`, moteurs et zones compris). Avant la pince :
**221** interférences hors de la pince, déjà connues (`chassis` 94, `ascenseur_graal` 50,
encodeurs 2 × 20, `pompes_pince` 18, module 9, moteurs 2 × 3, enveloppe 2, Graal/châssis 1,
Graal/moteur 1). Ajoutées par la pince, en plus du contact patin-rail du modèle (< 0,01 mm³)
et des recouvrements des corps de la zone entre eux : **aucune** dans les 17 états
ci-dessous, après une correction (le tenon du berceau dépassait le bout du profilé dans le
soutien gauche : 31 mm³ ; il s'arrête maintenant à X 89,5). La zone des tubes est comptée
dans les états où sa configuration correspond (E1, E4, E6, E7, E9, E10).

| État | L | s | θ | Point haut (mm) | Point bas pince (mm) | Interférences |
|---|---|---|---|---|---|---|
| E1 | 0,3 | 0 | 0 | 243,36 | **3,36** (lèvre D20) | aucune |
| E2 | 15 | 0 | 0 | 258,06 | 18,06 | aucune |
| E3 | 15 | 70 / 140 | 0 | 258,06 | 18,06 | aucune |
| E4 | 87 | 140 | 0 | 330,06 | 90,06 | aucune |
| E5 | 87 | 140 | 45 / 89,7 | 330,06 | 61,37 / 107,54 | aucune |
| E6 | 62 / 37 | 140 | 89,7 | 305,06 / 280,06 | 82,54 / 57,54 | aucune |
| E7 | 37 | 140 | 89,7 | 280,06 | 57,54 | aucune |
| E8 | 50 | 140 | 89,7 / 45 / 0 | 293,06 | 70,54 / **24,37** / 53,06 | aucune |
| E9 | 50 / 103,7 | 0 | 0 | 293,06 / **346,76** | 53,06 / 106,76 | aucune |
| E10 | 103,7 | 0 | 0 | 346,76 | 106,76 | aucune |
| E11 | 100 | 0 | 0 | 343,06 | 103,06 | aucune |

E1, E3 (140), E5 (89,7), E8 (45) et E9 (103,7) refaits après les renforts du berceau et du
chariot : aucune interférence. Le point haut est toujours la lèvre des ventouses de la tête.

**Exigences** :

| N° | Valeur | Statut |
|---|---|---|
| R1 | point le plus haut d'une pièce : **346,76** à L 103,7 (lèvres de la tête), 3,24 mm sous 350 | tenu (mesuré) |
| R2 | périmètre tiroir rentré, **majorant** (enveloppe convexe en plan des coins des boîtes englobantes de toutes les pièces, pince du Graal rentrée) : **1125,8** ; 1167,1 avec la pince du Graal dans sa position enregistrée (sortie) | tenu (≤ 1200) |
| R3 | même majorant, tiroir sorti (s 140, L 87), plaque tous les 5° : 1347,5 à 0°, **maximum 1379,7 à 40°**, 1368,5 à 60° ; 65 à 90° non calculés (décroissant) | tenu (≤ 1400, 20 mm de marge) **pince du Graal rentrée** ; 1421 avec la pince du Graal sortie |
| R4 | point le plus bas d'une pièce de la pince : **3,36** (E1, L 0,3) ; 3,06 à L 0 exactement | tenu de 0,06 mm à L 0 (mesuré) ; le basculement de ±0,3° du robot (±0,8 mm) reste |
| P1 | 204 × 136, coins R20 (écart) | voir `pince_tiroir.md` |
| P2, P3, P4 | ventouses, ToF, palonnier : voir « Plaque basse » | dessinés |
| P5 | structure ≥ z 0 ; raccords et tubes à z −3 (écart) | voir l'encadré |
| P6 | redessinée (écart) | — |
| T1, T2 | bandeau X ±122, Y 213 à 243, Z 128 à 131,1 ; D20 à ±100, Y 233 | dessinés |
| T3 | montants à X −80 et +91,5 (écart) ; jeu aux montants avant du châssis **13,50 mm** sur toute la course | tenu (mesuré, ≥ 3) |
| T4 | 10 N à 55 mm devant les lèvres : colonnes 10 × 16 × 99 mm, PETG E 2000 MPa : **0,63 mm** | tenu par le calcul, pas simulé |
| D1 | 1 rail MGN12 mobile, course 140 (écarts) | — |
| D2 | AX-12 à X 0, axe 16,84 au-dessus du profilé ; semelle du chariot à **1,0 mm** au-dessus du profilé | tenu |
| D3, D4 | voir le tableau des jeux | tenu (mesuré) |
| D5 | option A, module 1,5 × 40 dents ; 140 mm en 267,4° | mesuré |
| D6 | butées à s = −0,5 et 140,5, EEPROM 0 et 140 | dessinées ; garde de 0,5 mm par construction |
| D7 | 0,42° de tangage, 0,23° de roulis, 0,95 mm aux lèvres (voir « Raideur ») | **tenu en simulation**, marge faible, banc à faire |
| D8, C1 à C4 | boucles réservées (zone), sorties par l'arrière de la plaque à droite de l'AX-12, tubes R ≥ 10 dans les boucles (R 12) | réservé, pas simulé |

**Jeux mesurés** (outil *Mesurer* entre composants, minimum sur toutes les pièces de la
pince, tiroir rentré, L = 0,3 / 52 / 103,7) :

| Couple | Jeu | Exigence |
|---|---|---|
| pince ↔ courroie | 18,35 (butée d'indexage) | ≥ 2 |
| pince ↔ accroche de la courroie | 5,85 (montant droit) | ≥ 2 |
| pince ↔ bloc pompes | 35,76 / 33,00 / 29,56 (montant droit) | ≥ 2 |
| pince ↔ traverse haute | 74,43 / 47,93 / **8,17** (pignon) | ≥ 2 |
| montants de la tête ↔ montants avant | 13,50 (montant gauche) | ≥ 3 |
| `zone_tuyaux_tiroir` ↔ toute pièce | **non mesuré** ; aucune interférence en E1, E4, E6, E9 ; 1 à 2 mm par construction | ≥ 1 |

**Jeux calculés sur les cotes** (pas de pierres dans la CAO) :

| Couple | Jeu | Exigence |
|---|---|---|
| plaque basse tournante ↔ S3 (E4 à E8) | 3,85 (dos de la plaque à Z 165,3, face de S3 à 161,45) ; raccords et tubes ≥ 8 | ≥ 3 |
| paire ↔ sol (E5, L 87) | 123,06 + 87 − 201,8 = **8,26** | ≥ 3 |
| paire ↔ tête (E4 à E9) | ≥ 30 (paire devant Z 191,45, S3 et tête derrière Z 161,45) | — |
| S3 ↔ paire (E3, s de 0 à 110) | **0, contact** (glissement voulu, 1,5 à 2,5 N de frottement) | permis (7.1 corrigé), voir l'encadré |

**Raideur** (D7). Charge : paire 2 × 0,5 kg à 55 mm devant les lèvres, plaque basse 0,167 kg,
AX-12 0,055 kg, soit 11,99 N en (X 0, Y −0,34, Z 91,85) dans le repère du tiroir, tiroir
sorti, plaque à 0° (le cas le plus excentré par rapport au rail).

*Berceau et patin* (calcul à la main) : moment sur le patin 2,99 N·m (statique catalogue
≈ 25 N·m) ; la semelle du berceau, d'abord trop souple (0,68°, 2,3 mm aux lèvres), est tenue
par une nervure de 8 mm sous l'assise et la patte arrière vissée dans la rainure arrière du
profilé : négligeable.

*Chariot et rail* (**SolidWorks Simulation**, statique linéaire, maillage solide de 2 mm, qualité
haute, ≈ 125 000 éléments) : copie de `tiroir_chariot` en PETG (matériau ABS de la
bibliothèque : E 2000 MPa, ν 0,394, comme le PETG massif) + rail en acier de 200 mm collé sous
la bande (vis M3 serrées) ; le rail est encastré sur la longueur du patin à s = 140 (dessous et
flancs, Z −165,2 à −119,8) ; l'AX-12 est une liaison rigide sur le dos et l'assise, qui reçoit
la charge. Rotations déduites par moindres carrés sur des points de chaque section :

| Section (repère du tiroir) | Chariot d'avant : tangage / roulis | Chariot renforcé : tangage / roulis |
|---|---|---|
| rail au bord avant du patin | 0,01° / 0,00° | 0,01° / 0,00° |
| bande, bout avant (X 72) | 0,12° / 0,08° | 0,09° / 0,07° |
| pont (X 60) | 0,47° / 0,51° | 0,27° / 0,18° |
| poutres (X 36) | 0,57° / 0,52° | 0,37° / 0,19° |
| **dos de l'AX-12** | **0,78° / 0,55°** | **0,42° / 0,23°** |
| lèvres, pire ventouse (basse droite, X −85) | **−2,05 mm** | **−0,95 mm** |
| contrainte de von Mises maximale dans le PETG | — | 5,5 MPa |

Le saut entre la bande et le pont venait de la seule face qui les reliait (5 × 12,3 mm à
X 66 : la rehausse s'arrête à X 64,5 pour le pignon). Renforts ajoutés au chariot (volumes
fusionnés, esquisses entièrement cotées) :

- `Bloc avant` : X 64,5 à 79,5, Y 21 à 28, Z 11 à 20,8, sur la bande devant les dents ; il relie
  la rehausse au voile gauche sous le pignon (au moins 1,5 mm du cercle de tête du pignon).
- `Voile gauche bas` (X 78 à 85, Y 14 à 20) et `Voile gauche haut` (X 79,5 à 85, Y 20 à 40), sur
  toute la bande (jusqu'à Z 20,8) : la bande devient une cornière. Jeux : 1,5 mm au flanc du
  pignon (X 78), au poteau du berceau et au montant gauche de la tête (X 86,5) ; 1,0 mm au-dessus
  du patin (Y 13), comme le pont ; 0,68 mm sous le point le plus bas du pignon.
- `Gousset gauche AX-12` : X 17 à 19,8, Y 1,5 à 45, Z −12 à 11 ; il ferme le cadre dos,
  semelle et poutre haute (il entre de 2 mm dans le dos : au contact face à face, la fusion
  échouait). 1 mm de la paroi du berceau.
- Tout reste derrière Z 20,8 : les raccords coudés de la plaque basse descendent à Z 22,3 et
  tournent avec elle, d'où 1,5 mm de jeu quel que soit θ.

Contrôles faits après renfort : aucune interférence nouvelle dans `tiroir` à s = 0 ; 13,6 ;
30 ; 48,3 ; 83,3 ; 100 ; 118,3 ; 133,3 et 139,7 mm, ni dans `pince_tiroir` tiroir rentré ; dans
`ROBOT`, seuls le profilé mobile et ses soutiens approchent le volume balayé (test sur les
boîtes), et ils montent avec l'ascenseur, sous le tiroir. Rotation de la plaque (E5, E8) non
rejouée : séparée des renforts par le plan Z 20,8 / 22,3.

Pas dans le modèle : raideur angulaire du patin MGN12H (précharge), jeu du palonnier et du
boîtier de l'AX-12, souplesse des vis M3 auto-formeuses dans le PETG, flexion de la plaque
basse, module du PETG imprimé (anisotrope, plus bas que 2000 MPa : le tangage du chariot
varie comme 1/E, ≈ 0,49° à 1700 MPa). Imprimer le chariot plein (100 % ou 6 périmètres).
Masse : 78 → 117 g (+39 g portés par l'ascenseur).

**Impression** (plateau de 256 mm, sur les boîtes) : chariot 110,5 × 64,4 × 183,3, couché sur
le flanc (dents de crémaillère dans le plan des couches), supports sous la semelle et le
talon ; berceau sur le dos de la paroi, supports sous l'assise et la patte ; pignon voile en
bas, sans support ; butée sur le flanc, sans support ; plaque basse 204 × 136 et bandeau
244 × 30, face avant à plat ; montants sur le flanc.

### Pour le logiciel (à transmettre, `robot.yaml` non modifié)

- Positions de l'ascenseur : `down` 0, `carry` 15, `pillars` 37, `turn_pair` 87, `lintel`
  100, `up` 104 (inchangées).
- Fenêtres de rotation recalculées pour la plaque réduite : **82 à 104 avec la paire** (coin
  de la paire à 201,8 mm de l'axe ; la plaque ne monte qu'à 102 mm au-dessus de l'axe, la
  limite haute n'est plus la plaque), **30 à 104 plaque vide** (coin et lèvres à 149,3 mm).
- Actionneur `drawer` : 0 à 140 mm, `in` 0, `clear` 140, `out` 140 (plus de 150) ; 140 mm =
  267,4° de pignon ; limites EEPROM de l'AX-12 n° 2 à s = 0 et 140, butées à −0,5 et 140,5.
- Verrous : la plaque ne tourne que si s ≥ 139,5 ; le tiroir ne rentre sous 140 que si θ = 0.
- AX-12 de la plaque : sens trigonométrique vu de face, 0 à 90°.
- Liaison pour l'export : `drawer_joint`, prismatique +x ROS, parent chariot de l'ascenseur,
  enfant `tiroir_chariot`.
- Masses : partie mobile du tiroir ≈ 0,47 kg, plaque basse ≈ 0,17 kg, tête ≈ 0,10 kg.

## Transmission de l'ascenseur

`ascenseur/ascenseur_transmission.SLDASM` (dans `ascenseur_module_ventouse`) : pas-à-pas
en bas, courroie GT2 de 6 mm **ouverte**, poulie folle en haut ; les deux bouts de la
courroie sont pincés sur le profilé mobile par l'accroche
(`accroche_courroie_bloc` + `accroche_courroie_machoire`, dans le module).

Repère de l'assemblage = repère `ROBOT` (X gauche, Y haut, Z avant, origine au sol) ;
il est posé sur le rail gauche par trois distances (`mgn9_rail-2` : 97,7 / 132,5 /
105,3 mm), ce qui met les entretoises exactement contre les montants (Z 87,67). Ses
30 contraintes le définissent entièrement, sans pièce fixée.

| Élément | Cote (`ROBOT`) | Raison |
|---|---|---|
| Plan de la courroie | **X −60** | laisse entre le bloc pompes (capot à X −38) et la courroie le couloir des tubes de gauche (X −52,5 à −38,5) ; courroie à 4,5 mm de la zone réservée |
| Axe des poulies | Z 63 | brin avant Z 67,8 à 69,3, brin arrière Z 56,7 à 58,2 ; courroie à 16,4 mm du bloc pompes, 19,0 mm du capot arrière |
| Poulie motrice | Y 36, sur l'arbre (moyeu côté extérieur) | moteur à 1,7 mm et support à 1,0 mm du berceau du moteur de roue gauche (pièces fixes) |
| Poulie haute | Y 292,5, sur `support_poulie_haute` | entraxe 256,5 mm (`courroie_moteur`) |
| Support de poulie | X −128 à −65,5, Y 272 à 312, Z 52,8 à 107,7 | **plus de traverse** (novembre 2026) : la poulie tient sur un support imprimé vissé dans l'angle arrière-intérieur du montant avant droit, ce qui libère le haut de l'arrière pour la batterie (voir « Implantation de l'alimentation ») |
| Accroche | bloc Z 69,3 à 87,7 sous la hauteur du profilé mobile, mâchoire Z 62,8 à 67,8 | rien au-dessus du profilé : `support_dynamixel` et le bloc pompes restent libres |

Pièces :

- `support_moteur_ascenseur` (PETG) : flasque de 5 mm à la face du moteur (centrage Ø23,
  4 × M3 au pas de 31), semelle sur la plaque **reculée à Z ≥ 56,5** pour passer devant
  les berceaux des moteurs de roue, gousset à Z 86,8–91,8 hors du moteur ; 2 × M4 dans la
  plaque (`chassis_base` : `Fixation support moteur ascenseur`, 2 trous Ø3,3 à tarauder,
  X −42,6 et −25,6, Z 95,97).
- `stepper_st4118m1206a` : import STEP du moteur (surfaces, masquées) + **enveloppe
  volumique** aux cotes du STEP (corps 43,6 × 38,05, centrage Ø21,6, arbre Ø5), sans quoi
  la détection d'interférences ignore le moteur.
- `support_poulie_haute` (novembre 2026, remplace la traverse 2020 de 260 mm, ses deux
  `entretoise_traverse` et `poulie_haute_support`, retirés de l'assemblage ; environ 150 g
  remplacés par 45 g) : équerre en L sur l'angle arrière-intérieur du montant avant droit,
  2 × M5 dans la rainure arrière (X −120, Y 280 et 304) et 2 × M5 dans la rainure intérieure
  (Z 97,7, libre au-dessus du rail qui s'arrête à Y 257,5) ; bras 46,5 × 30 × 17,7 jusqu'à
  l'oreille de 7,9 mm qui porte l'axe, **lumière de ±3 mm** en Y pour tendre la courroie.
  Calcul simple : 60 N sur la poulie, bras de 45 mm : flèche ≈ 0,02 mm, ≈ 1 MPa. Inséré par 3
  coïncidences sur les plans de l'assemblage ; poulie et axe **fixés** (la lumière n'est pas
  contrainte). Le haut des deux montants avant n'est plus relié que par le toit : ne pas faire
  tourner l'ascenseur toit démonté.
- `vis_m5x25_din7984` : axe de la poulie haute en porte-à-faux, tête côté intérieur (3,9 mm
  de la zone réservée aux tubes, 13,3 mm du capot arrière) ; empilage `rondelle_m5_iso7089` (Ø10 × 1), poulie, rondelle, oreille,
  `ecrou_m5_iso4032` (8 sur plats × 4,7) ; la vis dépasse de l'écrou de 1,3 mm.
- `accroche_courroie_bloc` : X −73 à −30 (2 mm du soutien du profilé), 2 × M5 côté
  intérieur (X −45 et −35) dans la rainure arrière du profilé (lamés, 6 mm de paroi), tenon
  de 5,8 × 1,5 dans la rainure ; `accroche_courroie_machoire` (X −71 à −49) serre le brin
  contre le bloc par 2 × M3 **à tête fraisée** (DIN 7991, fraisures Ø6,3 à 90°) dans des
  inserts à X −67 et −53 : rien ne dépasse derrière elle, dans le couloir des tubes (2,8 mm).
  Sa face de serrage porte **10 rainures GT2**
  (pas 2 mm, 1,2 × 0,8 mm, en travers de la courroie) où viennent les dents ; la courroie
  CAO reste une bande lisse de 1,5 mm, d'où le jeu de 1,5 mm entre mâchoire et bloc, que les
  vis referment au montage.
- **Fin de course bas** (homing du pas-à-pas, qui tourne en boucle ouverte) :
  `capteurs/microswitch` (même modèle que les patins) sur `fin_course_ascenseur_support`,
  platine de 5 mm vissée dans la rainure arrière du montant gauche (1 × M5 + écrou marteau,
  tenon dans la rainure, cale de 1 mm contre le montant). Le **galet** est actionné par le
  dessous du bloc d'accroche. **Support descendu de 42 mm en novembre 2026** (`Distance79`
  de `ascenseur_transmission` : 110,5 → 68,5 mm) : au repos, le sommet du galet affleure le
  bloc à l'axe **123 mm** (Y 86,2), bas de la nouvelle course. Microswitch tenu par 2 × M2
  dans deux **lumières de ±3 mm** : le remonter au montage pour que le contact bascule
  juste avant 123 mm, sans écraser le levier. Jeux mesurés à l'axe 123 mm : languette à
  0,9 mm du bloc d'accroche, corps à 5,5 mm ; platine à 1,0 mm derrière le chariot MGN9,
  2,2 mm sous le soutien du profilé ; platine à 18,4 mm du moteur `stepper_st4118m1206a`
  et 13,4 mm de `support_moteur_ascenseur`, microswitch à 20,8 mm du moteur ; microswitch
  entièrement à X ≤ −63,6, hors du passage des tubes de la plaque (X ≥ −63). Tenon et
  lumières inchangés (la pièce n'a pas changé, seule sa position).

### Zone réservée aux tubes

**Retirées de `pompes_pince` en novembre 2026** (le bloc est fixe, le tracé qu'elles
réservaient n'existe plus) ; les fichiers restent dans `ascenseur/`, plus atteints depuis
`ROBOT` : à supprimer ou à refaire pour le nouveau tracé. Description d'origine :

`ascenseur/zone_tuyaux_gauche_pince` (dans `pompes_pince`, monte avec le bloc, ne tourne
pas ; orange translucide, **exclue de la nomenclature**) : le volume où passent les trois
tubes de gauche, côté fixe, et où **aucune pièce ne doit entrer**. Ce n'est pas un tube
dessiné : un tube souple prend sa forme au montage ; la CAO garantit seulement sa place.
Boîtes nommées : sorties des tés (de l'embout à Z 60, chacune vers son couloir), couloir en
escalier derrière le bloc (3 tubes de large sous le té du bas, 2 puis 1 au-dessus, pour ne
réserver que ce qui est occupé), retour vers l'arrière sous le profilé, passage derrière
le peigne. `support_tuyaux_pince` est désormais inséré dans `pompes_pince` (il y manquait).
`ascenseur/zone_tuyaux_droite_pince` : même principe à droite, passage au-dessus du peigne
puis descente derrière lui ; le haut du couloir passe à 3,1 mm devant la traverse haute.
Jeux contrôlés sur les cotes : l'outil *Mesurer* ne lit qu'un corps d'une pièce
multicorps ; la détection d'interférences, elle, prend tous les corps.

Contrôlé dans `ROBOT` (détection d'interférences, moteur et zones réservées compris) : aucune
interférence de l'ascenseur à l'axe 165 / 175 / 190 / 215 mm (plaque à 0°), 175 mm (45°,
89°) et 169 / 181 mm (89°). La limite de 90° de `Rotation plaque` arrête le solveur à 89°.
Le modèle du microswitch a ses propres interférences internes (axe, languette, corps), déjà
présentes sur les patins. Jeux mesurés à 175 mm : zone réservée à 4,5 mm de la courroie,
2,8 mm de la mâchoire, 3,9 mm de la vis-axe, 8,4 mm de la poulie haute ; support de poulie
haute à 16,2 mm du bloc pompes ; peigne à 18,3 mm du moteur (8,3 mm à 165 mm).
`ascenseur_transmission` et `pompes_pince` seuls : aucune interférence.

Pas de calcul de résistance ni de tension de courroie. Un pas-à-pas non alimenté ne
retient pas la charge : sur arrêt d'urgence, la pince redescend jusqu'en bas de course.

## Batterie Einhell (novembre 2026)

Batterie retenue par l'équipe : kit Einhell 4512112 (2 batteries 18 V 4,0 Ah Power X-Change,
réf. **4511396**, et le double chargeur 3 A). `alimentation/einhell_4511396.SLDPRT` est
**reconstituée d'après photos** : aucune cote officielle n'est publiée (les 162 × 84 × 77 mm des
boutiques sont l'**emballage**, fiche Einhell). Elle sert à réserver la place, pas à dessiner le
dock : pour le rail et le verrou, partir d'un adaptateur à imprimer éprouvé.

| Cote | Valeur | D'où elle vient |
|---|---|---|
| Longueur du boîtier | 120,2 (+ 0,8 de panneau à l'arrière) | batteries compatibles cotées 120,7 × 77 × 66,7 et 119 × 76 × 64 ; rapport longueur / hauteur du boîtier 1,88 sur la vue de face |
| Largeur | 75,4 (+ 2 × 0,8 de panneaux) = 77 | boutiques et batteries compatibles |
| Hauteur du boîtier, du rail | 65, 78 | rapports 1,88 et 1,55 sur la vue de face |
| Joint bas / haut | 42 | rapport 0,645 sur la même vue |

Erreur attendue : environ 3 mm sur la longueur et la hauteur, 1 à 2 mm sur la largeur, plus sur
les détails (bouton, jauge, verrou, rail). Repère de la pièce : origine au centre du dessous, X en
travers, Y vers le haut, Z le long de la batterie, +Z côté bouton de déverrouillage (la batterie
sort de l'outil par là), −Z côté contacts.

**Source** : `alimentation/source/einhell_4511396.py` (et son module `swpart.py`) construit la pièce
dans SolidWorks par COM : esquisses entièrement cotées, chaque fonction vérifiée par le volume
qu'elle ajoute ou enlève. Une fois la batterie mesurée, changer `DIM` en tête du script et le
relancer (`python einhell_4511396.py`, SolidWorks ouvert) : la pièce est régénérée et réenregistrée.

À faire : mesurer une batterie à réception (longueur, largeur, hauteur du boîtier et du rail) et
régénérer ; choisir l'adaptateur à imprimer pour le dock (fusible au plus près). Place : voir
« Implantation de l'alimentation ».

## Implantation de l'alimentation (novembre 2026)

`alimentation/alimentation_einhell.SLDASM`, dans `ROBOT` à l'origine (fixe), à la place de
l'ancien `alimentation` d'Ewen (désactivé : sa batterie traversait le tiroir). Toutes les
pièces sont dans le repère `ROBOT` et fixes. La place a été cherchée sur la géométrie réelle de
`ROBOT` (triangles, cases de 3 mm) avec les volumes balayés par l'ascenseur (±52 mm), le tiroir
(140 mm) et le monte-Graal, et 3 mm de marge ; la batterie devait aussi pouvoir **sortir sans
démonter le toit**.

| Élément | Position (`ROBOT`, mm) | Note |
|---|---|---|
| Batterie `einhell_4511396` | X 28,5 à 149,5, Y 258 à 335, Z −28 à 50 | couchée sur le flanc, longueur selon X, **bouton côté flanc gauche**, rail vers l'arrière ; glisse vers +X et sort par la trappe du flanc gauche ; 4,3 mm sous le pignon du tiroir (ascenseur en haut), 5 mm de la dent gauche de la fourche, 2,5 mm sous le toit |
| `support_batterie_einhell` (PETG, 114 cm³) | X 28,5 à 149,5, Y 252,5 à 321,5, Z −42 à 50 | plateau sous la batterie (elle glisse dessus), voile et dock derrière le rail ; mâchoires **simplifiées** (rail à reprendre d'un adaptateur à imprimer éprouvé) ; échancré à l'arrière gauche (X < 36) pour la fourche et le Graal |
| Poutre `profile_2020` 174 mm | X 110 à 130, Y 232,5 à 252,5, Z −86,3 à 87,7 | entre les deux montants gauches, porte le plateau ; à couper à **173,5** (l'écart entre montants vaut 173,97 : 0,03 mm d'interférence avec la longueur du catalogue) |
| `zone_raspberry_pi` | X 106 à 146, Y 155 à 220, Z −48 à 47 | volume réservé 95 × 65 × 40 (Pi 5, carte CAN, refroidissement), debout derrière l'écran (câble HDMI court) |
| `support_raspberry_pi` (PETG) | X 103 à 130, Y 152 à 232,5 | platine suspendue sous la poutre ; entretoises M2,5 à placer selon la carte |
| `zone_batterie_externe` | X 31 à 61, Y 131 à 241, Z −32 à 38 | volume réservé 110 × 70 × 30, debout au centre sous le plateau (ancienne place de la tour) ; câble USB-C vers le Pi au-dessus de la crémaillère du tiroir (Y 235 à 252) |
| `support_batterie_externe` (PETG) | X 29 à 59, Y 128 à 252,5 | fond et joue gauche, vissé sous le plateau ; sangle velcro (pas de joue droite : la crémaillère passe à X 66) |

Changements ailleurs pour la sortie de la batterie : **traverse de la transmission remplacée**
par `support_poulie_haute` (voir « Transmission de l'ascenseur ») ; **trappe dans le flanc
gauche** (z −54 à 54, de y 256 au bord haut, coins R3) et **écran descendu** (centre y 173,5,
cadre y 135 à 212), tous deux revus le 16 novembre (voir « Volet de la trappe ») ; bague orange
et liseré jaune coupés sur la trappe (pièces et SVG). L'interrupteur reste en place (5,5 mm du
dock).

Contrôle (`ROBOT` rouvert en lecture seule, ascenseur en bas, au milieu, en haut avec la fourche et
le Graal en haut) : seule interférence des nouvelles pièces, les 0,03 mm de la poutre ci-dessus.
Le chemin de sortie (X 149,5 à 162) est libre.

À faire : trous et inserts de fixation (plateau sur la poutre, équerres de la poutre, berceau
sous le plateau, platine du Pi) ; masse et centre de
gravité (la batterie, 0,67 kg, est à 300 mm de haut) ; relier les masses du Pi et du robot (bus
CAN) ; rallonge USB-C de recharge de la batterie externe accessible de l'extérieur ; mettre la
batterie mesurée, le vrai Pi et la vraie batterie externe à la place des volumes réservés.

## Volet de la trappe (novembre 2026)

La trappe de la batterie (flanc gauche) est fermée par un **volet à charnière** qui s'ouvre vers
l'extérieur et tient fermé par des aimants. Il **se fond dans le flanc** : panneau dans le même
plexi fumé, au ras, 0,5 mm de jeu, la bague orange et le liseré jaune passent dessus. On ne voit
que deux traits de 0,5 mm, la lumière de prise et, côté arrière, la ligne noire des nœuds de la
charnière, comme les arêtes noires des coins.

**Implantation** (revue du 16 novembre 2026, [`revue_cao.md`](revue_cao.md)) : la trappe va de
z −54 à 54. Elle est **centrée sur l'axe des roues** et a la largeur de la fenêtre de l'écran
(108 mm), qui est sur le même axe, comme le passage de roue. La **charnière est à l'arrière**
(axe x 163, z −46,5), dans la partie de l'ouverture que la batterie n'occupe pas (z −54 à −28) :
ouvert, le volet reste derrière la batterie, qui sort devant lui. L'écran est descendu au milieu
du flanc, entre le haut du passage de roue (y 93) et le bas de la trappe (y 256) : fenêtre de
y 141 à 206, 48 mm au-dessus du passage de roue et 50 mm sous la trappe. Le cache de la partie
vide de la trappe et son logement d'étiquette sont **supprimés** : le montant de la charnière
prend leur place (l'Einhell est clairement identifiée, le règlement général F.4 ne demande rien
de plus).

Pièces natives dans le repère `ROBOT` (dessinées fermées). **Source** :
`enveloppe/source/trappe_batterie.py` (SolidWorks par COM, même module `swpart.py` que la
batterie : esquisses entièrement cotées, chaque fonction vérifiée par son volume ; cotes en
travers du flanc données en u = −z). Il construit aussi les assemblages et leurs liaisons, le
DXF du panneau, le SVG du vinyle du volet et les STL. Avec `--flanc`, il règle le flanc gauche
(trappe, trous du montant, fenêtre et trous de l'écran), la coupe de la bague et du liseré du
flanc (`vinyle_orange`, `vinyle_jaune`), et retouche le DXF du flanc. Il refuse de tourner si
`ROBOT` ou une pièce de l'enveloppe est ouvert, et ne ferme que ses propres documents.

**Assemblages et liaisons** : `volet_trappe.SLDASM` (panneau, charnière, vinyles, 2 aimants,
fixes entre eux : le volet est un seul solide) dans `trappe_batterie.SLDASM` (montant, tige et
2 aimants fixes) avec trois liaisons :
- `Pivot sur la tige` : coaxiale entre la tige et le perçage des nœuds de la charnière ;
- `Hauteur du volet` : coïncidence des faces hautes (y 337) de la charnière et du montant ;
- `Butee d'ouverture` : angle limite entre la face extérieure du volet et la face du montant
  tournée vers l'arrière (−z), de 90° (fermé) à 0° (**ouvert à 90°**) ; vers l'intérieur l'angle
  dépasserait 90° : le volet ne peut pas rentrer dans le robot (en vrai, il repose sur la butée).

`trappe_batterie` est **flexible** dans `enveloppe.SLDASM`, et `enveloppe` l'est dans `ROBOT` :
le volet se fait tourner à la souris dans ROBOT, entre fermé et 90°. Enregistré fermé.
Attention : un parent garde ses propres positions des pièces d'un sous-assemblage flexible.
Après une pièce ajoutée ou déplacée dans `trappe_batterie` ou `enveloppe`, il faut le repasser en
rigide puis en flexible (le script le fait), sinon la pièce reste à l'origine ou à son ancienne
place.

| Élément | Position (`ROBOT`, mm) | Note |
|---|---|---|
| `trappe_volet` (plexi fumé 3, laser) | X 162 à 165, Y 256,5 à 337, Z −42,8 à 53,5 | panneau **au ras du flanc**, 96,3 × 80,5, découpé dans la même plaque (dans la chute ; `dxf/enveloppe_trappe_volet.dxf`, même convention que le flanc), 0,5 mm de jeu dans la trappe (0,4 sous le toit), coins R2,5 ; **lumière de prise** 22 × 10 R4,5 (z 26 à 48, y 296 à 306, 6 mm au-dessus de la bague) près du bord libre, au-dessus de la batterie : 12,5 mm de profondeur pour le doigt jusqu'à son bout (x 149,5) |
| `trappe_charniere` (PETG, 6,5 cm³) | X 159 à 165, Y 256,5 à 337, Z −49,7 à −20 | **collée à l'époxy** derrière le bord arrière du panneau (semelle de 3 mm, z −42,8 à −20 : 18 cm² de collage), 3 pattes et 3 nœuds ; **2 trous Ø8,2** dans la semelle où les aimants du volet se collent sur le panneau |
| `vinyle_trappe_orange`, `_jaune` | x 165 à 165,1 | bague (y 280 à 290) et liseré (y 275 à 277,5) sur toute la largeur du volet, dans le prolongement des morceaux du flanc ; `vinyle/vinyle_trappe.svg` (les deux couleurs, un groupe chacune) |
| `trappe_montant` (PETG, 27,1 cm³) | X 152 à 165, Y 256,2 à 337, Z −76 à −31 | **corps** dans le bord arrière de la trappe (z −53,8 à −46,5, au ras du flanc, chanfrein de 3 au coin bas pour le congé R3 du plexi), 3 nœuds ; **semelle** de 7 mm derrière le flanc (z −76 à −50,5), 2 vis M3 × 8 à travers le flanc dans des inserts M3 × 5,7 (z −70, y 268 et 326, au-dessus du mot GALILEO) ; **butée** de 7 mm (x 152 à 159, z −52 à −31, à 3 mm du passage de la batterie), sur laquelle la charnière du volet vient se fermer, avec 2 logements d'aimant Ø8,2 × 3,3 |
| Charnière | axe vertical x 163, z −46,5 | 6 nœuds Ø6,4 alternés (montant y 256,2–265,5, 274–291,5, 315–326 ; volet 266–273,5, 292–314,5, 326,5–337), **rabotés à x 165** : rien ne dépasse du flanc ; dégagement R3,7 et 0,5 mm en bout ; le nœud du montant y 274–291,5 porte la bague et le liseré du flanc (aucun nœud mobile sous le vinyle) ; `trappe_tige` : **tige acier Ø2 × 81** serrée dans le montant (Ø2), libre dans le volet (Ø2,2), posée sur le bord bas de la trappe et retenue en haut par le toit (0,4 mm de jeu) |
| Fermeture | z −36,9, y 268 et 325 | 2 paires d'aimants `aimant_8x3` (Ø8 × 3 N52) : sur le volet (x 159 à 162, collés au panneau dans les trous de la charnière) et noyés dans la butée (x 155,7 à 158,7) ; 0,3 mm entre eux, volet fermé. Ils sont à 9,6 mm de l'axe, la seule place libre derrière la batterie, d'où des aimants plus gros qu'avant. Couple estimé ≈ 0,3 N·m, soit ≈ 3,5 N au doigt dans la lumière : environ trois fois ce qu'un choc de 5 g demande au volet (≈ 40 g). **Estimé, non mesuré** |

**Ouverture** : on tire le volet par la lumière de prise ; il tourne librement jusqu'à 90° (butée
de la liaison). Détection d'interférences de SolidWorks dans `trappe_batterie` tous les 15° de 0
à 90° (volet, charnière, aimants et vinyle contre le montant, la tige et les aimants de la
butée) : aucune. Le flanc, le toit et le cadre de l'écran sont hors de portée : près de l'axe,
le volet ne balaie que 5,5 mm autour de lui (jusqu'à z −41), et le reste part vers l'extérieur.
Ouvert à 90°, le volet est à z −48,5 à −45,5, à 17 mm derrière le passage de la batterie
(z ≥ −28) ; la batterie sort par +X comme avant, le bouton de déverrouillage est à portée.

**Montage** : coller les aimants de la butée au fond de leurs logements, puis poser ceux du volet
dessus, **qui s'attirent** (marquer leur face libre) ; percer les nœuds (Ø2 montant, Ø2,2
charnière) ; enfiler la tige sur l'établi, charnière sur le montant ; descendre l'ensemble par le
haut de la trappe, **toit déposé**, semelle derrière le flanc ; visser les 2 M3 ; poser le panneau
dans la trappe (le flanc le centre, cales de 0,5 mm) et le coller sur la charnière et les deux
aimants d'un coup (époxy) ; coller la bague et le liseré sur le volet fermé, puis couper au cutter
le long des deux traits du volet ; reposer le toit, qui retient la tige.

Contrôle (`ROBOT` rouvert en lecture seule, volet fermé, détection d'interférences de
SolidWorks) : aucune interférence des pièces neuves ou déplacées (montant, volet, aimants, écran,
cadre, vinyles) ; seules restent les interférences connues ailleurs (poutre de 0,03 mm, détails
internes des microswitchs et des MKS). Les aimants ne gênent rien : pas de magnétomètre sur le
robot (cap = gyro).

À faire : un essai de la force des aimants (Ø8 × 2 si le volet est trop dur, une troisième paire
au milieu s'il s'ouvre seul) et du collage de la charnière sur le plexi ; mesurer la batterie
(±3 mm aujourd'hui) avant de découper le flanc.

## Enveloppe extérieure

`enveloppe/enveloppe.SLDASM` (dans `ROBOT`, fixe, origine sur `base_footprint`) : capot
plexi **fumé** (gris transparent) 3 mm, pièces imprimées PETG noir, mât lidar + support de balise, écran, BAU,
interrupteur. DA fusée / F1 (novembre 2026, à la place du thème château) : panneaux lisses,
**sans gravure ni découpe décorative**, arêtes verticales noires arrondies aux 4 coins, anneau
LED translucide au pied du mât ; toute la couleur est en vinyle (voir « Livrée »). Créneaux,
meurtrières, écus et lettrages gravés sont retirés : dans la CAO, gravures et meurtrières sont
comblées par des extrusions cotées sur les imports (`Comblement des gravures`,
`Comblement des meurtrieres`), les trois pièces des créneaux sont supprimées.

Les pièces sont des **imports STEP sans historique**. La source paramétrique est
`enveloppe/source/enveloppe.py` (CadQuery, mêmes cotes, repère `ROBOT`) ; `export.py`
régénère le STEP d'assemblage, les DXF et les STL. Une cote qui change se change là, puis on
réimporte (3D Interconnect désactivé, voir « Réglages SolidWorks par poste »).

| Pièce | Qté | Procédé | Note |
|---|---|---|---|
| `enveloppe_flanc_gauche` | 1 | plexi fumé 3, laser | 200 × 330 ; **passage de roue serré** (novembre 2026) : U de rayon 43 centré à y 49,9, jambes droites jusqu'au bas du flanc, soit 3 mm de jeu tout autour de la roue et de son joint (Ø80, axe à y 40) en butée haute (+9,9) ; l'ancienne arche R50 à y 50 est comblée sur l'import (`Comblement passage de roue`, puis `Passage de roue bas` et `haut`), script et DXF suivent ; fenêtre écran 108 × 65 **centrée à y 173,5** (z 0), trous du cadre à ±66, ±30 (`Fenetre ecran`, `Trous ecran`) ; **trappe de la batterie** z −54 à 54 (`Trappe batterie`), de y 256 au bord haut, coins R3, et 2 trous Ø3,4 du montant de la charnière à z −70, y 268 et 326 (`Trous montant trappe`) (voir « Volet de la trappe ») |
| `enveloppe_flanc_droit` | 1 | plexi fumé 3, laser | même contour que le gauche sans fenêtre d'écran ni trappe (même passage de roue serré) ; le bloc pompes se voit au travers |
| `passage_roue_gauche`, `passage_roue_droit` | 2 | PETG | **habillage intérieur** du passage de roue, pièces natives (repère `ROBOT`, pas d'import) : bande en U de 2 mm (R43 à R45, jambes à \|z\| 43 à 45) sur 12 mm de profondeur derrière le flanc (\|x\| 150 à 162), au ras de l'arche, plus une lèvre de 1,5 mm (R45 à R49) collée VHB sur la face intérieure du flanc ; cache le berceau et l'encodeur vus par l'arche. Imprimé posé sur la lèvre, sans support. Bande libre vérifiée sur tout le débattement de la roue (distance 41 à 49 mm de l'axe balayé, voxels de 3 mm) et sans interférence dans `ROBOT` |
| `trappe_volet` | 1 | plexi fumé 3, laser | volet de la trappe batterie, au ras du flanc gauche, dans la chute de la plaque (`dxf/enveloppe_trappe_volet.dxf`) ; dans `volet_trappe.SLDASM` / `trappe_batterie.SLDASM` (liaisons : voir « Volet de la trappe ») |
| `trappe_charniere` | 1 | PETG | charnière du volet, collée à l'époxy derrière le panneau ; imprimée **face collée sur le plateau** ; percer les nœuds à Ø2,2 ; 2 trous Ø8,2 des aimants du volet |
| `trappe_montant` | 1 | PETG | montant de charnière du volet avec sa butée aimantée, pièce native ; imprimé **semelle sur le plateau** ; percer les nœuds à Ø2 ; 2 inserts M3 × 5,7, 2 aimants Ø8 × 3 collés ; voir « Volet de la trappe » |
| `enveloppe_dos` | 1 (2 demi-panneaux) | plexi fumé 3, laser | 310 × 330 ; fente du Graal x −40 à +42 **ouverte jusqu'en haut** (`Fente du Graal jusqu'en haut` sur l'import) : deux demi-panneaux de 113 et 115 mm, chacun tenu par ses 2 vis M5 ; **passage du Graal** x ±73 du bas jusqu'à y 172, coins R6 (`Passage du Graal`, décembre 2026 : le Graal décalé de ±40 mm entre avant d'être centré par le V) ; **trou Ø6,2 de la tirette à x −90**, y 300 (l'ancien, à x +90, est derrière la colonne du monte-Graal : comblé, `Comblement de l'ancien trou de la tirette`) ; encoches des patins |
| `enveloppe_joue_avant` | 2 | plexi fumé 3, laser | 43 × 330, devant les profilés avant (x 112 à 155, z 107,7 → 110,7), 2 × M5 dans la rainure avant ; encoche pour le levier du microswitch de patin. Même pièce retournée à droite. Le pont de la plaque ventouses reste à \|x\| ≤ 103 sur −10 à 93° : 10,4 mm de jeu mini (rotation simulée tous les 3°, axe 169 à 181) |
| `enveloppe_toit` | 1 | plexi fumé 3, laser | 330 × 220, posé sur les 4 profilés (y 337,5 → 340,5) ; **plein à l'avant** : l'ancienne découpe x ±88, z > 58 du bloc pompes est refermée depuis que le bloc est sur le châssis (novembre 2026), de même que les 8 trous des créneaux ; **encoche arrière du Graal** x ±25, de l'arrière à z −57,5, coins R3 (`Encoche du Graal` sur l'import, `GRAAL_TOIT_*` dans le script, DXF retouché) ; trou Ø5,5 fraisé Ø10,5 de la colonne du monte-Graal en x 98, z −95 (`Fixation colonne du Graal`, décembre 2026) ; **fraiser à la main** les 5 trous M5 et les 3 trous M3 du puits BAU |
| `entretoise_flanc` | 8 | PETG | 32 mm, tenon dans la rainure ; M5 noyée vers le profilé, insert M3 pour le flanc (12,7 mm en dedans de l'axe) ; angle extérieur R7 |
| `coin_arriere_gauche`, `_droit`, `coin_avant_gauche`, `_droit` | 4 | PETG | quart de tube R7-R10 sur l'arrondi de la plaque, toute la hauteur (330 mm : imprimé couché en diagonale du plateau), collé VHB |
| `anneau_led` | 1 | PETG naturel (translucide) | Ø112 × 6,5 ; lèvre prise sous le pied du mât ; ruban WS2812 5 mm (≈ 33 cm) collé sur la paroi intérieure, fils par le trou Ø4 du toit |
| `cadre_ecran` | 1 | PETG | à l'intérieur du flanc gauche (x 155 à 162, écran x 152 à 162), serre l'écran contre le flanc, 4 × M3 traversantes |
| `puits_bau` | 1 | PETG | sous le toit, BAU encastré de 10 mm |
| `mat_base`, `mat_chapeau` | 1 + 1 | PETG | chapeau : 15 % de remplissage suffit |
| `vinyle_orange` | 1 | vinyle orange, plotter | 22 corps de 0,1 mm : GALILEO verticaux des flancs, bague (flancs, joues, dos), bague du mât ; voir « Livrée » |
| `vinyle_jaune` | 1 | vinyle jaune, plotter | 8 corps : liseré de la bague (coupé sur la trappe), anneau du BAU |
| `vinyle_trappe_orange`, `vinyle_trappe_jaune` | 1 + 1 | vinyle, plotter | bague et liseré sur le volet de la trappe (pièces du sous-assemblage du volet : elles tournent avec lui), `vinyle/vinyle_trappe.svg` |

Les DXF (`enveloppe/dxf/`) sont la face extérieure vue de l'extérieur, un seul calque
`DECOUPE` (diamètres de perçage), sans gravure. Les six panneaux tiennent sur une plaque de
800 × 600 (joues dans la chute). Ils ont été retouchés directement (calque de gravure, meurtrières
et découpe du toit retirés, contours vérifiés fermés), comme le script : CadQuery n'étant pas
installé sur le poste qui a fait la retouche, **le script n'a pas été réexécuté** ; le relancer
une fois (`export.py`) et comparer les DXF avant la découpe.

### Livrée

Piste **« Lanceur »** (novembre 2026, retenue parmi cinq maquettes) : le nom écrit à la
verticale comme sur le corps d'une fusée, une seule bague horizontale qui fait le tour du robot,
rien d'autre. Deux éléments seulement, pour que le robot noir reste sobre.

`enveloppe/vinyle/` : fichiers de découpe à l'échelle 1 (mm), une couleur par fichier.
`vinyle_orange.svg` : les deux GALILEO verticaux, les six morceaux de la bague (flancs 200,
joues 43, dos 114 et 112 de part et d'autre de la fente du Graal) et la bague du mât ;
`vinyle_jaune.svg` : les morceaux du liseré et l'anneau du BAU (vu de dessus). Pas de liseré autour des passages de roue (essayé puis retiré, novembre 2026). Le mot
GALILEO y est en **contours** (police Nasalization, licence bureau Typodermic : la police n'est
pas dans le dépôt). L'ordre des éléments dans les SVG est lu par la reconstruction.

Dans la CAO, deux pièces, une par rouleau : `enveloppe/vinyle_orange` et `vinyle_jaune`, dans
`enveloppe.SLDASM` à l'origine et fixes. Elles sont dessinées **dans le repère `ROBOT`** (pas
de repère propre : elles n'existent que collées sur l'enveloppe), un corps de **0,1 mm** par
morceau, posé sur la face extérieure de son panneau. Leur géométrie est **lue dans les SVG**
(contours, courbes de Bézier exactes du mot, esquisses entièrement contraintes par des
relations fixes) : une forme qui change se change dans le SVG, puis on reconstruit le contenu
des deux pièces (mêmes documents, pour garder les références de l'assemblage). Placement
(repère `ROBOT`, mm) :

| Morceau | Face | Position |
|---|---|---|
| Bague orange, 10 de haut | flancs (x ±165), joues (z 110,7), dos (z −109,35) | y 280 à 290, toute la largeur de chaque panneau ; au flanc gauche, coupée au bord libre de la trappe de la batterie (z 54) et 1,5 mm avant l'axe de la charnière (z −45 : le morceau arrière couvre le montant et son nœud fixe), continuée sur le volet (z −42,8 à 53,5, `vinyle_trappe.svg`) ; au dos, coupée sur la baie du Graal (x −41 et +43, fente x −40 à +42) ; interrompue aux angles par les coins noirs. Seule hauteur libre tout autour : 7 mm sous les vis M3 des flancs (y 300), 5,2 sous les M5 du dos (y 300), 1,9 sous le trou de la tirette, 25 sous les M5 des joues (y 320) |
| Liseré jaune, 2,5 de haut | mêmes faces | y 275 à 277,5, 2,5 mm sous la bague |
| GALILEO vertical, 165,3 × 26 | flancs | y 95 à 260,3, côté arrière (z −88 à −62) ; se lit de bas en haut, le haut des lettres vers l'avant à gauche et vers l'arrière à droite (non inversé vu de dehors) ; 8 mm de la fenêtre de l'écran (z −54), 12 au-dessus des vis basses |
| Bague du mât, 302 × 8 | chapeau, R48 | y 407 à 415, au milieu du chapeau (392,5 à 430) |
| Anneau du BAU, jaune, Ø44 à Ø75 | toit, y 340,5 | centré sur le BAU (x −115, z −50) : rouge sur fond jaune, la convention des arrêts d'urgence (ISO 13850 ; le règlement n'impose que le rouge, F.4.c) ; 3 trous Ø8 au droit des vis fraisées du puits (R28 à 45, 165 et 285°) pour démonter sans décoller ; 2 mm de jeu radial au champignon Ø40, 3,8 mm à la vis M5 du toit la plus proche |

**Zone d'autocollant** (règlement général, « Visibilité » : 100 × 70 mm laissés libres sur une
face verticale, pour l'autocollant de l'organisation) : flanc droit, z −50 à 50, y 190 à 260,
entre le nom (z ≤ −62) et la bague (y ≥ 275). Rien ne s'y colle.

Le vinyle ajoute 0,1 mm par face : 0,4 mm au plus sur le périmètre, rien en hauteur.
Contrôle dans `ROBOT` (boîtes englobantes, novembre 2026) : chaque corps ne touche que le
panneau qui le porte, et les coins au bout des morceaux de bague (contact aux arêtes) ; aucun mécanisme à
moins de 0,5 mm. Détection d'interférences de SolidWorks sur `enveloppe.SLDASM` (géométrie
réelle) : aucune pour le vinyle, BAU compris.

### Règlement (vérifié sur l'export de `ROBOT`, script `source/`)

- **Périmètre** : l'enveloppe reste dans le contour de la plaque (coins R10 suivis par le toit
  et les coins arrière, flancs arrêtés à z −99,3 / +100,7, dos à x ±155) : 1165 mm pince graal
  sortie, 1111 rentrée, **inchangé** ; le déployé (pile aux ventouses) l'est aussi.
- **Hauteur** : toit 340,5 ; anneau LED 347,0 ; interrupteur **347,5** (point le plus
  haut sous 350 : 2,5 mm de marge, à mesurer, le plexi coulé 3 mm fait ± 0,3) ; BAU **360,5** (≤ 375).
- **Plexi fumé et détection** : le PMMA laisse passer une partie de l'infrarouge (lidars, ToF
  adverses). Le règlement ne fait que *recommander* de fermer les espaces vides ; le mât (PETG
  opaque) et la méca derrière restent visibles. À essayer face à un lidar avant la coupe.
- **Mât** : Ø96 (≥ 70, ≤ 100), centré x 0, z 0, à 16 mm du centre de l'emprise ; dessus plat
  à **430,0** (velcro crochets). Fente du lidar de **19,4 mm** (< 20, exception des dispositifs
  tournants), la tête du lidar la bouche ; trois piliers 5 × 6,5 font chacun ~6° d'ombre.
- **Lidar** (RPLIDAR C1, datasheet v1.0) : dessous à 350, **plan laser à 379,8** (= `robot.yaml`),
  au-dessus du BAU et de tout le robot.
- Interférences (`ROBOT`, ascenseur ventouses au repos et +40 mm, pince graal +165 mm) : aucune
  hors appuis voulus (flancs et dos sur la plaque, toit et entretoises sur les profilés).
  **Corrigé en novembre 2026** : le cadre et l'écran étaient en fait montés à l'extérieur du
  flanc gauche (x 162 à 169, à travers le plexi : 8 990 et 6 891 mm³ d'interférence). Leur
  matrice de placement dans le script était une symétrie (déterminant −1) que le STEP ne porte
  pas ; remplacée par une rotation, composants replacés dans `enveloppe.SLDASM`. Détection
  d'interférences de SolidWorks sur `enveloppe.SLDASM` : **0** ; dans `ROBOT`, rien à moins de
  1 mm du cadre ni de l'écran hors du flanc (boîtes englobantes ; profilés à 22 mm).
- **Toit refermé** (novembre 2026, boîtes englobantes dans `ROBOT`, ascenseur à sa position
  enregistrée, axe à 175 mm, puis +52 mm jusqu'au haut de course) : sous l'ancienne découpe
  (x ±88, z 58 à 107,7), le plus haut de ce qui monte est la tête de linteau, montants à
  **331,7** en haut de course, 5,8 mm sous le toit (337,5) ; le reste (poulie haute et son
  support, à 302,5) est fixe. La plaque et ses lèvres (347,1 en haut de course) passent
  devant le toit.

### Montage

1. Tarauder M5 les 4 bouts hauts des profilés (les bouts bas le sont déjà pour la plaque, voir « Plaque du châssis ») ; inserts M3 dans les entretoises, le pied du
   mât (3) et la bride du puits BAU (3).
2. Entretoises sur les profilés (M5 × 30 + écrou marteau, tête noyée), flancs dessus (M3 × 8).
3. Dos sur les profilés arrière (4 × M5 × 10 + écrou marteau) ; les 4 coins au VHB.
4. À l'établi : mât sous le toit (3 × M3 × 10 par-dessous, têtes sous le toit) ; lidar sur les
   plots (4 × M2,5 × 10 par le trou Ø76 du toit, **≤ 4 mm** dans le lidar), câble vers le bas ;
   anneau LED glissé sous le pied du mât avant de le visser ; chapeau sur les piliers
   (3 × M3 × 16) ; puits BAU (3 × M3 fraisées par-dessus), BAU, interrupteur clipsé.
5. Toit sur les profilés (4 × M5 × 10 fraisées).
6. Livrée vinyle, plexi dégraissé (alcool isopropylique), après le dernier montage.

### À vérifier / limites

- Écran 5" HDMI : modélisé 121 × 77 × 10 (zone active 108 × 65) sans relevé : vérifier à réception
  et corriger `ECR_*` dans le script. Le cadre ne tient que la dalle par les coins.
- BAU (tête Ø40, 33 mm au-dessus de la face) et interrupteur KCD4 (découpe 29 × 22) : cotes
  génériques, à relever ; le BAU doit couper la puissance (moteurs, pompes), le Pi peut rester.
- `slamtec_rplidar_c1` est simplifié d'après la datasheet : remplacer par le STEP officiel Slamtec.
- La fente du dos est ouverte jusqu'en haut pour que le Graal posé ressorte par l'arrière
  (voir « Monte-Graal, variante C ») : les deux demi-panneaux ne se tiennent plus entre eux.
- Décembre 2026 : `enveloppe_dos`, `enveloppe_toit` et leurs DXF retouchés directement (passage
  du Graal, tirette à x −90, trou de la colonne) ; **`enveloppe.py` ne les porte pas encore** :
  reporter ces trois changements dans le script avant de le relancer, sinon il les efface.
- Aucun calcul de résistance ; le plexi 3 mm casse au choc net sur un angle : percer à 3,4 / 5,5
  sans forcer, pas de serrage fort.

## Ascenseur du Graal (novembre 2026, première CAO, remplacé)

> **Remplacé en décembre 2026** par le monte-Graal de la variante C (section suivante) :
> `monte_graal-1` est **supprimé dans `ROBOT`, pas effacé** (ses fichiers restent dans
> `graal/`, à retirer avec l'accord de l'équipe). Le texte ci-dessous décrit cet état ancien.

Concept E d'`ascenseur_graal.md` : une fourche sur un axe vertical, qui monte le Graal à 310 mm
et reste sous lui ; le Graal tient entièrement dans le robot. `graal/monte_graal.SLDASM` est
**inséré dans `ROBOT`** (`monte_graal-1`, fixe, rigide, à l'origine, transformation
identité) ; l'ancien `ascenseur_graal-1` d'Ewen y est **désactivé** (pas supprimé : ses
fichiers restent dans `ascenseur/`). Aucune contrainte en erreur à l'ouverture. Encoches
faites dans la plaque et le toit, fente du dos ouverte jusqu'en haut.

Toutes les pièces neuves sont dessinées **dans le repère de `ROBOT`** (origine
`base_footprint`, fourche en bas, Graal au sol où le robot le prend), sauf la poulie (axe X,
centrée sur son origine) ; esquisses entièrement cotées, une fonction par volume, fusionnées
en un corps. `monte_graal` s'insère donc à l'origine de `ROBOT`, sans transformation.

| Fichier | Matière | Volume | Rôle |
|---|---|---|---|
| `graal` | PETG | 557,6 cm³ plein | Graal 64 × 61 × 170 : pied, corps (cube de 60), gorges h 85 à 115, coupe ; exclu de la nomenclature |
| `fourche_graal` | PETG noir | 12,8 cm³ | dents X ±27 à 31 (Y 96 à 104, Z −100 à −42,35), pont Z −43,35 à −40,35, patte sur le chariot, oreille de courroie |
| `support_poulie_graal` | PETG noir | 9,5 cm³ | poulie de renvoi (axe en Y 75, Z −66) et butée basse du chariot |
| `support_ax12_graal` | PETG noir | 7,0 cm³ | butée haute du chariot et `Paroi ST3215` (servo vissé par son dos, 4 × M2) |
| `poulie_gt2_30t` | commerce | — | modèle simplifié, deux exemplaires (Y 315 et 75, Z −66) |
| `courroie_graal` | commerce | — | GT2 6 mm, tracée fourche en bas (fausse en haut) |
| `monte_graal.SLDASM` | — | — | colonne `profile_2020` 300 mm (X 49 à 69, Z −105 à −85), rail `mgn9_rail` 250 mm (Y 54 à 304), `mgn9h_chariot`, `feetech_sts3215` (ST3215, axe vers −X, Y 315, Z −66, palonnier à X 44), pièces ci-dessus |

Contraintes de `monte_graal` : tout est fixe sauf la fourche, le chariot (verrouillé sur la
fourche) et le Graal. `Course fourche` : 0 à 206 mm (dents de Y 104 à 310) ; `Hauteur Graal` :
0 à 195 mm (posé de Y 195 à 365). Les deux butées sont au contact du chariot aux deux bouts.

Contrôle (détection d'interférences de SolidWorks, coïncidences non comptées, sur `ROBOT`
rouvert en lecture seule ; position haute obtenue en changeant les deux contraintes de
`monte_graal`, sans l'enregistrer) :

| Position | Interférences du monte-Graal avec `ROBOT` |
|---|---|
| fourche 0, Graal au sol | aucune (avant l'encoche de la plaque : Graal ↔ `chassis_base`, 14,4 cm³) |
| fourche 206, Graal posé | aucune (avant l'encoche du toit : Graal ↔ `enveloppe_toit`, 6,3 cm³) |

Rien d'autre : ni mât, ni anneau LED, ni support de batterie, ni tiroir, ni berceaux (tiroir
et ascenseur principal à leur position enregistrée ; ils ne vont que vers l'avant ou
au-dessus). Dans `monte_graal` seul, la courroie traverse l'oreille de la fourche en haut (66 mm³,
tracé figé en bas).

À faire :

- Avec Ewen : supprimer pour de bon `ascenseur_graal` (désactivé dans `ROBOT`) et ses pièces
  si plus rien ne s'en sert.
- Encoches de la plaque (X ±34, Z −109,3 à −59,35, R2) et du toit (X ±25, Z −109,3 à −57,5,
  R3), fente du dos jusqu'en haut : faites (pièces, script, DXF) ; le script de l'enveloppe n'a
  toujours pas été réexécuté (CadQuery absent), comparer les DXF au premier `export.py`.
- Graal dos à la bordure (`ascenseur_graal.md` § 13) : entonnoir de la plaque fait le
  8 décembre 2026 (voir « Plaque du châssis ») ; la colonne, qui a perdu son trou, est pour
  moitié au-dessus du V et le guide entier est dans le volume balayé par le Graal : à redessiner
  dans la zone libre (X 72 à 108). Fente du dos à élargir à ±73 jusqu'à Y 172.
- Détails : trous (rail sur la colonne, chariot M3, axe M5 de la poulie basse), serrage
  de courroie dans l'oreille, adaptateur poulie sur le palonnier du ST3215 (4 trous à r 7, lamage
  Ø7 × 2,5 pour la vis centrale : elle entre aujourd'hui de 43,8 mm³ dans la poulie), équerres de la
  colonne sur la plaque, profilé de tenue en haut vers le montant arrière gauche, coque du Graal
  (≤ 100 g), chanfreins d'entrée sur la fente du dos.
- Balayer tiroir sorti et ascenseur principal en haut dans `ROBOT`.

## Monte-Graal, variante C (décembre 2026)

Étude, comparaison et calculs : [`ascenseur_graal.md`](ascenseur_graal.md) § 14. Le Graal,
ouvert en C (fenêtre h 85 à 115 ouverte devant et sur les côtés), est posé dos à la bordure ;
le robot recule contre la bordure sur ses leviers (ADR-065), le V de la plaque le centre, une
tablette entre dans sa fenêtre, puis monte de 198 mm : Graal posé sur la tablette à 310, de
195 à 365. Un axe, un servo.

`graal/monte_graal_c.SLDASM` est **inséré dans `ROBOT`** (`monte_graal_c-1`, fixe, rigide, à
l'origine) ; il se reconstruit entièrement par `graal/source/monte_graal_c.py` (cotes dans
`cotes_graal_c.py`, source unique ; `--only=<pièce>`, `--resave`, `--no-save`). Toutes les pièces
neuves sont dans le repère de `ROBOT` (position basse), esquisses entièrement contraintes,
fonctions nommées en français, propriétés remplies (matière, procédé, référence, description).
Plaque, toit, dos et DXF : `graal/source/integration_graal_c.py`.

| Pièce | Qté | Matière, procédé | Rôle |
|---|---|---|---|
| `porte_tablette_graal` | 1 | PETG, imprimé | semelle sur le MGN9H, bras, tablette X ±20 × Z −95 à −62 × 8, oreille de courroie, butées ; logement de 1 mm de la plaquette d'appui |
| `plaquette_appui_graal` | 1 | acier inox 1 mm, débité et percé à la main | 24 × 6 × 1 (X 74 à 75, Y 80 à 104, Z −105 à −99), 2 trous Ø3,4 à 16 mm d'entraxe : appui des deux vis basses du patin, à fleur dans la semelle ; percée à travers la semelle imprimée |
| `machoire_graal` | 1 | PETG, imprimé | serre les deux bouts de la courroie contre l'oreille, 8 rainures GT2 |
| `poulie_motrice_graal` | 1 | PETG, imprimé | GT2 28 dents (primitif 17,83 mm, 56 mm par tour) sur le palonnier du ST3215 : 4 tétons Ø2,3, vis M3 × 10 au centre |
| `poulie_folle_graal` | 1 | PETG, imprimé | GT2 28 dents sur 2 × MR105ZZ |
| `support_moteur_graal` | 1 | PETG, imprimé | ST3215 (4 × ST2,2 × 9,5) sur la face avant de la colonne (2 × M5 × 12 + écrous marteau, tenon dans la rainure) ; butée basse ; réglage de la tension |
| `support_poulie_haute_graal` | 1 | PETG, imprimé | renvoi (vis-axe M5 × 20 DIN 7984 + écrou marteau, cale 5 × 8 × 1, rondelle), butée haute |
| `courroie_graal_c` | 1 | GT2 6 mm ouverte | ≈ 568 mm au primitif, coupée à la dent |
| `roulement_mr105zz`, `vis_m5x20_din7984`, `cale_m5_5x8x1` | 2 + 1 + 1 | commerce | modèles simplifiés |
| `chassis/profile_2020_330`, `ascenseur/mgn9_rail` (250), `mgn9h_chariot`, `actionneurs/feetech_sts3215`, `ascenseur/rondelle_m5_iso7089` | 1 de chaque | commerce | colonne X 88 à 108 × Z −105 à −85 (Y 7,5 à 337,5) ; rail Y 66 à 316 sur sa face gauche ; servo axe X 98, Y 68 |
| `graal_c_socle`, `graal_c_coupe` | 1 + 1 | PETG noir, PLA soie or | le Graal (élément de jeu, exclu de la nomenclature du robot) |

Contraintes de `monte_graal_c` : tout est fixe sauf le porte-tablette (avec la mâchoire et le
patin) et le Graal. `Course de la tablette` : 0 à 198 mm ; `Hauteur du Graal` : 0 à 195 mm.

Visserie (achats : [`achats.md`](achats.md), « Monte-Graal ») : colonne par 2 × M5 × 16 DIN 7991
(plaque et toit) ; rail MGN9 sur la colonne (M3 + écrous marteau M3 de 2020, au pas du rail) ;
porte-tablette 4 × M3 × 6 DIN 7984 à 0,3 N·m (les deux basses à travers la plaquette
d'appui : la semelle n'a que 0,8 mm de matière entre ces trous et son bord) ; mâchoire 2 × M3 × 14 ISO 10642 + écrous ; support du servo
2 × M5 × 12 DIN 912 + écrous marteau ; servo 4 × ST2,2 × 9,5 DIN 7982 ; renvoi M5 × 20 DIN 7984,
cale 5 × 8 × 1, rondelle M5 ; poulie motrice M3 × 10 DIN 912 ; coupe M3 × 18 DIN 912 dans un insert
M3 × 4.

**Montage** (non essayé) : 1. tarauder M5 les deux bouts de la colonne, la visser sous la plaque ;
2. rail sur la colonne, patin, porte-tablette (plaquette d'appui posée dans son logement et percée à travers la semelle, 4 vis à 0,3 N·m) ; 3. ST3215 sur son support **avant** la courroie,
poulie motrice sur le palonnier ; 4. support du servo sur la colonne, à mi-réglage ; 5. renvoi
(roulements chassés, cale, rondelle, vis-axe à 0,5 N·m) sur le support haut, serré contre le haut
de la colonne ; 6. courroie dans la mâchoire, à la dent ; 7. **tension** : faire glisser le
support du servo vers le bas (0 à 5 mm de réglage) puis serrer ses 2 M5 ; 8. toit (M5 fraisée
dans la colonne). Le servo se démonte par la mâchoire puis le support du servo, sans toucher au
reste.

**Butées** : basse sur le support du servo (sous l'aile du porte-tablette, Y 81) ; haute sur le
support du renvoi (Y 310) ; le patin reste à 5,7 mm de chaque bout du rail. Origine prise au
démarrage par calage lent sur la butée basse à 10 % de couple (≤ 33 N sur les butées).

Contrôles (MESURÉ, `ROBOT` rouvert en lecture seule, sous-assemblage rendu souple en mémoire,
jamais enregistré ainsi) :

| Contrôle | Résultat |
|---|---|
| Reconstruction de `ROBOT` et de `monte_graal_c` | 0 erreur ; à l'ouverture, seul l'avertissement « à reconstruire » |
| Interférences du monte-Graal, tablette en bas (Graal au sol) | aucune (refait le 19 décembre avec la plaquette d'appui) |
| Interférences, tablette en haut (198), Graal levé (195) | aucune (idem) |
| Interférence vis du palonnier ↔ poulie (43,8 mm³ avec l'ancien) | 0 |
| Ascenseur principal et tiroir (triangles, X −40 à 120, Z −115 à −20) | plus près : rail du tiroir ↔ semelle du porte-tablette, 2,0 mm ; chariot du tiroir à 69 mm au-dessus du servo ; la plaquette d'appui, à fleur, reste dans l'enveloppe de la semelle |
| Batterie Einhell et sa sortie vers +X | ≥ 34 mm |
| Reconstruction des 12 pièces par le script, sans enregistrer (18 décembre) | volumes et boîtes identiques à ceux enregistrés ; le 19, porte-tablette (logement) et plaquette d'appui reconstruites et enregistrées : 22 469,7 et 125,8 mm³, la plaquette remplit exactement son logement |

Les 112 autres interférences de `ROBOT` sont antérieures et hors du mécanisme (microrupteurs,
servo42, encodeurs, poutre du support Einhell : voir `audit_pince_v2.md`, P07).

Vues : `graal/vues/` (`robot_arriere_bas.png`, `robot_arriere_haut.png`, `robot_dos_bas.png`,
`robot_dos_haut.png`, `monte_graal_c_bas.png`, et en SVG la coupe de prise et la carte de
capture, régénérées par `graal/source/vues_graal_c.py`).

Constats d'`audit_pince_v2.md` traités par cette variante et retirés de l'audit (19 décembre 2026) :

- **G02, G11, G14** : la fourche et ses deux contacts simultanés disparaissent ; la tablette ne
  touche rien pendant le centrage, qui se fait en bas par le V (contact à 2,5–7,5 mm du sol) ;
  bras de la tablette à 0,6 MPa sous le Graal (CALCULÉ). La variante à pion est abandonnée.
- **G03** : coupe ronde Ø36 dans l'encoche ±25 du toit : 7 mm de jeu de chaque côté au centrage
  final (MESURÉ), au lieu de 0,06 mm au coin de la coupe carrée.
- **G04** : vis du palonnier ↔ poulie : 0 mm³ (MESURÉ) ; couple par 4 tétons dans le palonnier.
- **G05, G06** : mâchoire à 8 rainures sur les deux bouts ; renvoi sur 2 MR105ZZ et vis-axe,
  cale sur la bague intérieure ; tension au support du servo (le support haut est contre le toit).
- **G07, S03** : colonne de 330 mm vissée aux deux bouts, hors du V, trou (98 ; −95) dans la
  plaque et le toit ; pas d'antirotation : le couple autour de la colonne à 0,8 m/s² est
  d'environ 0,013 N·m, très en dessous de ce que tient le serrage d'une M5 (CALCULÉ).
- **G08** : butées imprimées sur les supports, patin à 5,7 mm des bouts du rail (MESURÉ), couple
  du servo limité à 10 % (≤ 33 N, CALCULÉ).
- **G15** : les deux vis basses du patin sont à 2,5 mm du bord de la semelle (0,8 mm de matière
  autour du trou Ø3,4), que le dos empêche d'élargir. Une **plaquette d'appui** en acier de
  24 × 6 × 1, logée à fleur dans la semelle (`Logement de la plaquette`, −125,84 mm³, MESURÉ),
  reprend leurs têtes. À 0,3 N·m, une M3 serre ≈ 500 N (K 0,2, SUPPOSÉ) : 34 MPa sous une tête
  posée sur le PETG, dont une partie sur les 0,8 mm du bord ; sous la plaquette, 8 MPa en moyenne
  sur 126 mm², 12 à 13 au plus sous la tête (poutre acier sur 3 mm de PETG élastique, module de
  1 500 à 2 500 MPa, SUPPOSÉ) (CALCULÉ). Les vis restent des M3 × 6 (1 mm d'acier + 3 de PETG).

Restent dans l'audit : capture à essayer (G01), commande et tenue (G09, G10), arbitrage (G12),
Graal à peser (G13), S05, M01, M04.

À faire : banc d'essai (`ascenseur_graal.md` § 14.11 : capture, 100 cycles, tenue hors tension,
retrait, robot) ; réponse des arbitres sur la niche ; peser le Graal ; reprise du logiciel
(§ 14.13) ; reporter dos et toit dans `enveloppe.py`.

## Servomoteurs ST3215 (novembre 2026)

Les trois servos de la CAO (plaque basse, tiroir, monte-Graal) sont des **ST3215 12 V**
(Waveshare, boîtier Feetech STS3215) à la place des AX-12A : ≈ 2,9 N·m de calage sous 12 V contre
≈ 1,5 N·m, codeur magnétique 4096 pas sur 360°, ≈ 17 à 22 $ pièce contre ≈ 57 € (achat :
[`achats.md`](achats.md), « Servomoteurs »). Les XL-320 du stock (0,39 N·m, 7,4 V) ne tiennent pas
la paire de la plaque basse (≈ 0,22 N·m en permanence).

`actionneurs/feetech_sts3215.SLDPRT` : STEP communautaire (FreeCAD) importé sans 3D Interconnect,
enregistré en pièce de 21 corps (boîtier en trois parties, deux palonniers métal, connecteurs,
vis). Cotes relevées sur le modèle :

| Élément | Cote (repère de la pièce) |
|---|---|
| Origine | sur l'axe de sortie (axe Y), au milieu du boîtier |
| Boîtier | X −10,1 à 35,1, Y −18,6 à 17,2, Z ±12,4 : **45,2 × 35,8 × 24,8 mm** ; l'axe est à 10,1 mm du bout du boîtier |
| Palonnier menant | métal Ø19,2, face à Y 19,2 (2 mm devant le boîtier), 4 trous Ø2,5 à r 7 mm (à 0° et 90°), vis centrale M3 |
| Palonnier fou | côté −Y, même motif, face à Y −18,1 |
| Fixation du boîtier | 4 avant-trous Ø1,6 par face (vis M2 autotaraudeuses) : face +Y à X 8,3 et 29,0, Z ±10,2 ; face −Y à X 8,3 et 32,8, Z ±10,2 |
| Connecteurs | 2 × Molex SPOX 3 broches (chaînage), comme l'AX-12 ; brochage à vérifier |

Comparé au modèle `ascenseur/ax12` (boîtier ≈ 32 × 50 × 38, axe à 11,8 mm du bout, palonnier à
4 × M2 sur r 8 à 45°), le ST3215 tient entièrement dans l'encombrement de l'AX-12 quand il est posé
au même axe, à la même face de palonnier et le corps du même côté. C'est la règle suivie pour les
trois remplacements (25 novembre 2026) : les pièces menées (plaque basse, pignon, poulie) n'ont pas
bougé.

| Servo | Où | Pose (repère de l'assemblage, mm) | Tenue | Pièces reprises |
|---|---|---|---|---|
| plaque basse | `tiroir`, `feetech_sts3215-1` | axe Z, palonnier sur la plaque à Z 30,3 | blocage sur `tiroir_chariot` (suit le tiroir) | chariot : `Cale ST3215` 2,5 mm sur le dos (Z −10 → −7,5, X ±12,4, Y 6,74 à 51,94, dégagement Ø8 sur l'axe pour la vis du palonnier fou), `Trous M2 ST3215` (X ±10,2, Y 25,14 et 49,64) ; plaque basse : `Trous palonnier ST3215` (4 × Ø3,4 à r 7 sur les axes, Ø7 au centre, traversants) |
| tiroir | `tiroir`, `feetech_sts3215-2` | axe X, palonnier sur le pignon à X 66,1 | blocage sur `tiroir_berceau` | berceau : `Cale ST3215` 2,5 mm sur la paroi (X 25,8 → 28,3), `Trous M2 ST3215` (Y 20,1 et 44,6, Z −0,97 et −21,37) ; pignon : `Trous palonnier ST3215` (mêmes trous que la plaque) |
| monte-Graal (ancien, remplacé) | `monte_graal`, `feetech_sts3215-1` | axe −X, palonnier à X 44,0 contre la poulie, dos à X 81,8 | fixe, comme l'ancien | `support_ax12_graal` : `Paroi ST3215` (X 81,8 à 85, Y 278 à 310, Z −85 à −53,6) et `Trous M2 ST3215` (Y 282,2 et 306,7, Z −76,2 et −55,8) |
| monte-Graal C | `monte_graal_c`, `feetech_sts3215-1` | axe X 98, Y 68, Z −51,33 (palonnier vers −Z) | 4 × ST2,2 × 9,5 dans `support_moteur_graal` | poulie motrice à tétons sur le palonnier (voir « Monte-Graal, variante C ») |

Les anciens trous de l'AX-12 (`Trous M2 AX-12`, `Trous M2 servo`, `Trous palonnier`) sont
supprimés ; chaque fonction neuve est vérifiée par le volume qu'elle ajoute ou enlève. Le palonnier
de l'AX-12 en configuration `Simplifier_0.3` portait 0,4 mm plus en retrait que sa boîte : la face
d'appui réelle (plaque Z 30,3, pignon X 66,1) a été mesurée, d'où des cales de 2,5 mm. Les vis
centrales des deux palonniers dépassent de 2,3 mm : celle du palonnier fou passe dans le
dégagement Ø8 des cales, à 0,2 mm du fond ; celle du palonnier menant, dans le trou Ø7 de la plaque
et du pignon.

Contrôles : interférences du `tiroir` (rentré) : aucune hors contacts patin–rail du modèle ;
`ROBOT` rouvert en lecture seule : aucune erreur de contrainte, 160 interférences, une seule
nouvelle (vis du palonnier du Graal ↔ poulie, 43,8 mm³, adaptateur à dessiner). Positions du tiroir
propagées dans `pince_tiroir`, `ascenseur_module_ventouse` et `ROBOT` (rigide puis flexible). Non
rejoué : tiroir sorti et rotation de la plaque (le ST3215 et les cales restent dans le volume de
l'ancien AX-12, contrôlé dans ces états). À vérifier au montage : accès d'un tournevis aux 4 vis M2
derrière le dos du chariot et la paroi du berceau, filetage des trous du palonnier (M3 supposé),
brochage du connecteur. `ascenseur/ax12` n'est plus utilisé par `ROBOT`.

## À faire

- **Servomoteurs** : ST3215 en place (voir « Servomoteurs ST3215 ») ; adaptateur poulie du
  monte-Graal fait (variante C) ; restent la limite de couple à 10 % et le mode multitours du
  monte-Graal (firmware), l'URDF (`export_ros.py`), `robot.yaml` et la carte actionneurs côté logiciel.
- **Monte-Graal C** : banc, arbitres, logiciel (voir « Monte-Graal, variante C », À faire).
- **Revue de la CAO de novembre 2026** : trappe de la batterie, écran, Graal, Raspberry Pi,
  moteurs. Un chantier par point dans [`revue_cao.md`](revue_cao.md).

- **Pince à tiroir** : dessinée et insérée dans `ROBOT` (voir « Pince à tiroir »). Restent :
  banc de raideur du tiroir sorti (D7, simulé seulement) et banc de S3 tenue par 2 D20
  (frottement en E3, piqué du nez ≤ 1° jusqu'à E10), confirmation en équipe du contrôle 7.1
  corrigé, `jeu/pierre` et `essai_porte` avec les positions E1 à E11, support de la boucle des
  tubes derrière le profilé, recalcul de l'ascenseur (0,73 kg portés), reprise de
  `robot.yaml` et de l'URDF par l'équipe logiciel.

- Pince v2 : mettre à jour `robot.yaml` (`robot.gripper` : 6 circuits de vide au lieu
  de 3, `cup_reach` = 9,5 mm de course, rotation, ToF ; `robot.mass`) et l'ADR-044, qui
  décrit encore 3 pompes, pas de rotation, et pompes sur la plaque.
- Pince : rotation dans un seul sens (0 → +90°, trigonométrique vu de face) ; borner
  l'AX-12 en EEPROM à −10° / +93° autour du zéro, et le noter dans le contrat (ADR-044).
- Hauteur : la CAO borne la course (`Course ascenseur`, axe 123 à 227 mm, haut de la
  plaque à 347,06 mm), mais le vrai ascenseur monte plus haut : butée logicielle ou
  mécanique à prévoir au même endroit (axe de l'AX-12 ≤ 227 mm du sol).
- Porte en deux voyages : voir la liste en fin de « Porte en deux voyages » (tubes du bloc
  sur châssis, ventouse Ø20 à choisir, logiciel, marge de 0,06 mm au sol, hauteur des
  pierres pendant le dressage).

- Rotation de la plaque ventouses (AX-12, axe au centre de la rangée du milieu) :
  ventouses à ±100 mm de l'axe ; plaque, ventouses et pierre restent dans un
  rayon de 169 mm (la pierre). Ne retourner qu'**une** pierre, tenue par la
  rangée du milieu, avec l'axe entre 169 et 181 mm du sol (350 mm et sol) :
  monter de 4 à 16 mm depuis la position de prise (axe à 165 mm).
- Squelette : le réaligner sur le repère de `ROBOT.SLDASM` (Z haut, avant +Y)
  et l'insérer, ou le retirer.
- Ascenseur : ouvert seul, `ascenseur_module_ventouse` reste incliné de 17° (rails
  fixes) ; il n'est vertical que dans `ROBOT.SLDASM`.
- Transmission : poulie haute à remplacer par le modèle de la poulie folle achetée (à
  choisir). Tracé des tubes à valider au montage avec les zones réservées (gauche et droite).
  Point de bascule du fin de course à régler sur le robot (lumières) ; le logiciel doit
  s'arrêter sur le contact : rien n'arrête mécaniquement le chariot sous 123 mm (plaque
  à 3 mm du sol à 123 mm).
- Ascenseur et contrat : `robot.yaml` décrit encore un servo sur crémaillère avec retour de
  position et 20 mm de course ; la CAO a un pas-à-pas en boucle ouverte, un fin de course
  bas et 104 mm de course. Choisir la carte et le driver du pas-à-pas, puis reprendre
  `robot.actuators.lift` (`feedback`, course) et l'ADR-044.
- `actionneurs/pompe_12v` est une pièce symétrique figée : son parent,
  une pompe générique 2026, a disparu ; lien cassé. `robot.yaml` prévoit des
  pompes 5 V du kit robot-maker 605 : remplacer par le modèle réel.
- Ventouses : `piab_b35` (Ø 35 mm) retenues par l'ADR-060
  (`robot.gripper.cup_diameter`), trois rangées de deux à y = ±90 mm sur une
  plaque pleine ; refaire `ventouse_module` en conséquence.
- Pièces figées sans historique, liens cassés : `encodeurs/encodeur_rail` et
  `encodeur_chariot` (découpés dans `encodeur_guidage_source`, un guidage de
  type MGN15), les imports `moteur/banebots_*` et les pièces `capteurs/fin_de_course_*`
  et `actionneurs/piab_b35_*`. À modifier, repartir d'une pièce neuve.
- `moteur/moteur_support` et `moteur_support_v2` : remplacés par `moteur_berceau`,
  plus utilisés ; à supprimer.
- `robot.yaml` suit la CAO depuis ADR-059 : une cote qui change ici (roues, roues
  folles, patins, empreinte, plaque à ventouses) s'y reporte, puis on régénère les
  meshes de l'URDF (`software/tools/cad_meshes`).
- `ROBOT.SLDASM` n'atteint pas encore `actionneurs/` ni
  `capteurs/fin_de_course*` : les insérer.
- Deux modules ventouses coexistent : `actionneurs/ventouse_module` (PIAB B35)
  et `ascenseur/ventouse_ascenseur` (ventouse verte, AX-12) : trancher.
- Portique en arche : recalcul Simulation (30 N en butée, 20 N latéral et 20 N
  avant/arrière sur le rail), à comparer aux valeurs de l'ancien portique.
- `encodeurs/mgn12h_chariot` sert de nouveau (patin du tiroir, dans `ascenseur/tiroir`) :
  ne pas le supprimer.
- `encodeurs/` : `encodeur_guidage` (MGN15, figé), `mgn12_guidage` et
  `mgn12h_chariot` et `encodeur_support` (support de Maxime, remplacé par
  `encodeur_support_mgn12`) et `encodeur_cadre` (remplacé par `encodeur_portique`) ne
  servent plus : supprimer.
- Les esquisses de `moteur_berceau` sont placées, pas entièrement cotées : les coter avant
  de les faire évoluer.
