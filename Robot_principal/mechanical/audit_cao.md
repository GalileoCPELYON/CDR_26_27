# Audit mécanique de la CAO du robot principal (novembre 2026)

Audit de `mechanical/ROBOT.SLDASM` avant fabrication, fait le 24 novembre 2026. Le but n'est pas de
valider le modèle mais de dire ce qui tiendra et ce qui ne tiendra pas. Le fichier suit la règle de
[`revue_cao.md`](revue_cao.md) : quand un constat est traité, sa conclusion passe dans le
[README](README.md) et le constat sort d'ici. Ni le README ni `revue_cao.md` n'ont été modifiés.

**État audité.** Commit `32b1569` (branche `cao/batterie-einhell`, 33 commits devant `main`). Les
branches `cao/*` locales et distantes (`origin/cao/*`, `origin/feat/pince-cao`, `origin/feat/robot-cao`)
n'ont **aucun** commit absent de cet état : rien n'a été audité à côté.

**Méthode.** SolidWorks 2026 piloté en Python (COM). Personne n'avait `ROBOT` ouvert (aucun document
en mémoire au départ). `ROBOT` a été ouvert **en lecture seule** ; trois sous-documents
(`ascenseur_module_ventouse`, `pince_tiroir`, `monte_graal`) ont été modifiés **en mémoire** pour
bouger l'ascenseur et la fourche du Graal, puis fermés un par un **sans enregistrement** ; à la fin,
aucun document en mémoire et `git status` propre. Mesures : boîtes englobantes de toutes les pièces
(majorants), géométrie réelle (faces cylindriques, triangles), outil *Mesurer* entre composants,
détection d'interférences de tout `ROBOT`, volumes et centres de chaque corps. Les pièces n'ont
presque pas de matériau : les masses sont des volumes CAO multipliés par des densités supposées
(voir § 3.12).

**Niveaux de preuve.** **MESURÉ** : relevé dans la CAO, méthode donnée. **CALCULÉ** : calcul à la
main sur des cotes, montré. **SUPPOSÉ** : repose sur une hypothèse, nommée. **AVIS** : jugement
d'ingénieur, à discuter.

Repère `ROBOT` : X vers la gauche, Y vers le haut, Z vers l'avant, origine au sol sous le milieu de
l'axe des roues ; L = course de l'ascenseur (0 à 104 mm), s = course du tiroir, θ = rotation de la
plaque basse. Cotes en mm.

---

## 1. Les constats les plus importants

Traités depuis l'audit (conclusions dans le README, « Plaque du châssis » et « Groupe moteur ») :
CH-1 (perçages des montants et de la colonne du Graal), MO-3 (vis M5 × 10 aux berceaux), la plaque
dans MD-2 et MD-3 (esquisses figées, matériau 5754), le 24 novembre 2026, branche `cao/plaque-chassis` ;
PT-5 (servos tenus par 4 vis M2 au lieu de 10 M2 et écrous : ST3215 à la place des AX-12, README
« Servomoteurs ST3215 »), le 25 novembre 2026.

| Rang | ID | Constat (une ligne) | Preuve |
|---|---|---|---|
| 1 | MO-2, SW-1 | Le robot pèse **≈ 9,3 kg** (≈ 10,8 kg avec une pile), pas 5,9 kg (`robot.yaml`) ni 7,18 kg (URDF) ; chargé, un NEMA 17 de 40 mm n'a plus de marge de couple au profil de `robot.yaml`. | CALCULÉ, SUPPOSÉ |
| 2 | AS-2 | **Aucune butée basse d'ascenseur** : au BAU ou à 100 s, le pas-à-pas non alimenté laisse tomber 0,9 à 2,4 kg sur le seul fin de course, puis la plaque sur la table. | MESURÉ, CALCULÉ |
| 3 | AS-4, MO-4 | Le CdG est toujours devant l'axe des roues : le robot repose sur ses patins avant et la plaque basse descend à **≈ 2,4 mm** du sol au lieu de 3,06 (ADR-063 : ≥ 3) ; la marge de 10 mm de l'ADR-063 a disparu de `robot.yaml`. | CALCULÉ, MESURÉ |
| 4 | EL-1 | **Aucune carte, aucun convertisseur, fusible, relais de BAU ni faisceau** dans la CAO ; la carte actionneurs fictive (26 × 64) n'a pas la taille de la vraie (72 × 50). | MESURÉ |
| 5 | CA-1, CA-2 | Les deux leviers de recalage arrière sont **décalés de 1,00 mm** (modèle `patins_switch_oppose` faux) et, au contact sans capteur, c'est **le dos en plexi** (0,02 mm devant la plaque) qui pousse la bordure. | MESURÉ |
| 6 | AL-1, AL-2, AL-3 | Batterie : **2,6 mm** entre chariot du tiroir et plateau en haut de course, poutre réglée à la main et chargée en torsion, dock non dessiné, batterie reconstituée à ± 3 mm. | MESURÉ, CALCULÉ |
| 7 | GR-1, GR-2 | Monte-Graal : le centrage ne ferme pas (encoche ± 2 mm, dents ± 1 mm) et les fins de course se font **par calage sur le corps du chariot MGN9H**. | CALCULÉ, MESURÉ |
| 8 | SW-2, SW-8, EN-1 | Sources de vérité divergentes : URDF d'avant la batterie et le Graal, `achats.md` sans rails MGN9, profilés, Graal, Einhell ni électronique, DXF de l'enveloppe retouchés à la main que plus aucune source ne régénère. | MESURÉ |

### Ce que je ferais cette semaine

1. **Plaque** : faite (perçages, esquisses, matériau, DXF) ; reste à la commander, c'est la pièce
   au plus long délai. L'arrêt en rotation des montants (CH-2) est reporté.
2. **Peser et figer** (MO-2, SW-1) : peser ce qui est déjà là (moteurs, batterie, pompes, AX-12),
   refaire le bilan de masse du § 3.12 et choisir le moteur de propulsion (chantier 5 de
   `revue_cao.md`) avec le calcul de couple de MO-2 ; mettre `robot.mass` à jour.
3. **Commande AliExpress** (SW-8) : rails et chariots MGN9 (2 + 1), profilés 2020, pièces du
   monte-Graal, 3ᵉ AX-12, convertisseurs, fusibles : 2 à 4 semaines de délai.
4. **Corrections d'une heure** : microswitch du `patins_switch_oppose`
   (CA-1), deux tampons arrière (CA-2), `down` de l'ascenseur à 1 mm (AS-4), encoche du Graal et
   pointes des dents (GR-1), butées du Graal sur la fourche (GR-2), position de la tirette (EL-4).
5. **Une séance « électronique » en CAO** (EL-1) : volumes des trois cartes, des convertisseurs, du
   fusible et du relais de BAU, avant que l'intérieur soit plein.

---

## 2. Tableau des constats

Gravité : **fab** = bloque la fabrication ; **match** = risque en match (homologation comprise) ;
**dette** ; **confort**. Effort : temps estimé, et qui (CAO, logiciel, achat, électronique).

### Châssis et squelette

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| CH-2 | mal pensé | Un montant tenu par une vis centrale en bas et une en haut (toit) ne tient en rotation autour de son axe que par frottement, alors que les rails MGN9 de l'ascenseur sont vissés sur les faces intérieures des montants avant. | Un montant qui tourne fait vriller le rail ; les deux chariots sont liés rigidement (AS-1) : ascenseur dur, pas perdus non vus jusqu'au prochain référencement. | AVIS | match | ½ j, après la découpe | **Reporté** (README « Plaque du châssis ») : les panneaux tiennent les montants en rotation ; si l'essai 10 montre le contraire, trou de pion ou équerre percé à la main. |
| CH-3 | difficile à monter | Traverses 2020 de 174 mm (bloc pompes et poutre batterie) entre des faces distantes de 174,00 mm ; la poutre batterie touche le montant avant (2 × 1,39 mm³). Leur **hauteur** se règle à la main dans les rainures (assemblage caché, tête M5 dans la rainure). | Coupe à ± 0,3 mm : soit elle ne rentre pas, soit elle flotte ; la hauteur de la poutre batterie conditionne un jeu de 2,6 mm (AL-1). | MESURÉ (interférence) | dette | < 1 h | Coter 173,5 ± 0,2 ; une cale imprimée sous chaque bout fixe la hauteur par construction. |
| CH-4 | non vérifié | Plaque de 5 mm encochée de partout (Graal 68 × 50 à l'arrière, deux encoches d'odométrie de 72 mm sur l'axe, fentes de roues, fenêtres des patins). Raideur non vérifiée (déjà noté dans `ascenseur_graal.md`). | Faible : la plaque est surtout raidie par les montants et le plexi. | AVIS | confort | — | Un calcul de flexion sur la section Z = 0 suffira. |
| CH-5 | modèle CAO | `squelette.SLDPRT` périmé (repère et cotes faux), non inséré. | Un squelette faux est pire qu'aucun. | MESURÉ (README) | dette | < 1 h | Le supprimer. |

### Groupe moteur et contact au sol

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| MO-1 | sous-dimensionné | Charge par roue motrice **≈ 44 N à gauche, 38 N à droite** à vide (91 % des ≈ 91 N, CdG à X +6,4), contre 15–25 N supposés dans le README (berceau, arbre). Mis à l'échelle, le berceau monte à 1,5–5,9 MPa sous charge permanente (critère du README : 5 MPa, fluage) et 5–18 MPa en choc à 135 N. | Fluage du PETG sous la roue, critères du README dépassés dans la fourchette haute. L'arbre Ø 5 tient (≈ 61 MPa en flexion rotative à 44 N × 17 mm) et le roulement aussi. | CALCULÉ (bilan de masse § 3.12, résultats Simulation du README × 44/30) | dette | ½ j CAO | Refaire l'étude du berceau à 45 N et 135 N ; resserrer les vis après rodage (déjà au README). |
| MO-2 | sous-dimensionné | Couple de propulsion. Avec une pile (10,8 kg), 0,8 m/s² (`carrying`) et des patins avant chargés à 39 N (μ 0,25 → ≈ 10 N de traînée), il faut ≈ 18 N à la jante, soit **≈ 0,34 N·m par moteur** ; à vide, ≈ 0,17 N·m. Un NEMA 17 de 40 mm donne ≈ 0,40–0,45 N·m de maintien et ≈ 0,30–0,35 N·m à 2,6 tr/s (0,6 m/s) sous 18 V. | Pas de marge chargé (un pas-à-pas, même en boucle fermée, veut × 1,5 à 2) : MKS en défaut, glissement de cap, profil de `robot.yaml` intenable. | CALCULÉ ; couples moteur SUPPOSÉS (moteur non figé), μ des patins SUPPOSÉ | match | décision d'équipe | NEMA 17 de 48 mm (≈ 0,55 N·m) ; ou accélération chargée à 0,5 m/s² ; ou patins avant roulants (MO-4). Recalculer avec la masse pesée. |
| MO-4 | mal pensé | Le CdG est devant l'axe des roues dans tous les états : Z +8,7 à vide, +15 tiroir sorti, **+36 avec une pile**, +55 pendant la porte. Le robot repose donc **en permanence sur ses patins avant** (9 %, 37 %, 56 % du poids). À vide, l'accélération (a·h/g = 12,6 mm) le fait basculer sur les patins arrière, le freinage le ramène devant. | Traînée qui mange le couple (MO-2), roues déchargées, choc de ± 0,3° à chaque accélération (plaque ± 0,8 mm, ToF). Le « jeu de 0,5 mm » du README ne vaut que pour le couple de patins non chargé. | CALCULÉ (CdG du § 3.12, h = 155 mm) | match | ½ j CAO + essai | Billes porteuses à l'avant (roulement, μ ≈ 0,02) ; à défaut PTFE ; mesurer μ (essai 5). |
| MO-5 | non vérifié | Écrasement du pneu Banebots (bande souple) sous 44 N non compté : jeu des patins (0,5) et hauteur de plaque (2,5) supposent 36,5 mm de rayon sous charge. | Si le pneu s'écrase de 0,5 mm, les six appuis portent et une roue peut se décharger : exactement ce que le README voulait éviter. Il réduit aussi la garde de la pince (AS-4). | SUPPOSÉ | match | 10 min | Essai 3 : roue chargée à 4,5 kg, mesurer l'écrasement. |
| MO-6 | difficile à monter | « Le groupe sort d'un bloc par le haut » n'est plus vrai : au-dessus du groupe gauche se trouvent le rail et le chariot du tiroir (X 66–78), le support de la batterie externe (X 29–59, Y 128–252) et le plateau batterie ; au-dessus du droit, le chariot du tiroir. | Changer un moteur = déposer batterie externe, voire module ascenseur : hors des délais entre deux matchs. | MESURÉ (boîtes au-dessus de l'emprise, majorant) | dette | — | Vérifier sur la géométrie réelle ; prévoir un démontage par le bas (roue et moteur par la fente) et le documenter. |
| MO-7 | modèle CAO | `moteur.SLDASM` : les 4 composants sont **fixés** (aucune contrainte) ; `moteur_berceau` 8/8 esquisses non contraintes ; `stepper_42` est un faux moteur. | Rien ne suit si la plaque ou le moteur change. | MESURÉ | dette | ½ j | Contraindre sur la plaque ; coter le berceau (déjà au README). |

### Odométrie

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| OD-1 | fragile | Roue d'odométrie de X 152,5 à **164,5**, à 0,5 mm en retrait de la face extérieure du flanc (165), dans le passage de roue (rien entre Y 0 et 93 sur Z ± 43). | Un frottement latéral (bordure, adversaire, PAMI) entraîne directement la roue : erreur d'odométrie, joint torique qui sort de sa gorge. | MESURÉ (boîtes) | match | ½ j | Rentrer le module de 2 à 3 mm (voie 318, `robot.yaml`) ou laisser une lèvre du `passage_roue` dépasser la roue. |
| OD-2 | non vérifié | Frottement du chariot MGN12C face aux ≈ 5 N d'appui ; portique en arche non recalculé. | Déjà noté au README, bien posé. | MESURÉ (README) | dette | — | Essai à la balance (déjà prévu). |
| OD-3 | modèle CAO | `encodeur_support_mgn12` 8/9 et `roue_odometrie` 5/5 esquisses non contraintes, sans propriété Procédé ; 5 contraintes de distance dans `encodeur.SLDASM`. | Pièces à imprimer non reproductibles ; une distance peut basculer. | MESURÉ | dette | ½ j | Coter, propriétés. |

### Ascenseur et transmission

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| AS-1 | mal pensé | Guidage **hyperstatique** : deux chariots MGN9H liés par le profilé de 180 mm et deux soutiens imprimés, sur deux rails portés par deux montants distincts. Aucune cote ni réglage n'absorbe le défaut de parallélisme ; le haut des montants n'est tenu que par le toit en plexi de 3 mm (« ne pas faire tourner l'ascenseur toit démonté »). | Coupe d'équerre à ± 0,3° → ± 1,3 mm sur 250 mm : chariots contraints, ascenseur dur, pas perdus non détectés (boucle ouverte). | MESURÉ (structure) + AVIS | match | 1–2 j | Le moins cher : un rail qui guide, l'autre chariot sur un soutien flottant en X (lumière) ; sinon un cadre d'ascenseur autonome (R2). |
| AS-2 | fragile | **Aucune butée basse** : sous le bloc d'accroche, seul le microswitch (galet à 0,9 mm, corps à 5,5 mm) ; au BAU ou à la coupure de fin de match, le pas-à-pas non alimenté (couple de détente ≈ 0,02 N·m, soit ≈ 4 N sur la poulie de 16 dents) et la courroie réversible laissent tomber l'ensemble mobile (0,91 kg, 2,4 kg avec une pile). | Le fin de course est écrasé (ascenseur aveugle au match suivant) ; plaque, ToF et ventouses tapent la table ; une pile tombe. | MESURÉ (rien d'autre sous l'accroche) + CALCULÉ | match | ½ j CAO | Butée élastomère à L = −1 mm qui protège le switch. Option : ressort à force constante ≈ 9 N qui équilibre la pince vide (elle ne tombe plus). |
| AS-3 | règlement | Le règlement général (F.4) demande « l'arrêt immédiat du système » au BAU. Un ascenseur qui descend de 104 mm après l'appui sera-t-il jugé conforme ? Lecture non explicite. | Refus possible à l'homologation. | AVIS | match | mail | Question à la FAQ ; la solution AS-2 (ressort) règle le cas à vide. |
| AS-4 | écart logiciel | Garde au sol de la pince : 3,06 mm en CAO (robot horizontal), mais le robot penche sur ses patins avant (MO-4) : −0,63 mm au bas de la plaque basse (Z ≈ 123), soit **≈ 2,4 mm**, moins encore si le pneu s'écrase (MO-5). L'ADR-063 voulait une butée mécanique à 3 mm et `down` 10 mm au-dessus ; `robot.yaml` met `bottom_z` = `floor_clearance` = 3,1 mm, `down` = 0, et la CAO n'a pas de butée. | La règle de l'ADR-063 (≥ 3 mm) n'est pas tenue et sa marge a disparu en silence. | CALCULÉ + MESURÉ (CAO) | match | < 1 h logiciel | `down` à 1 mm (rangées à 14 mm du pied des pierres) ; réécrire l'ADR-063 (butée = celle d'AS-2). |
| AS-5 | sous-dimensionné | Pas-à-pas ST4118M1206-A : 24 N avec une pile, 0,12 N·m sur la poulie de 16 dents (r 5,09 mm). Marge ≈ 3 en statique. | Correct, à refaire avec le frottement réel des chariots (AS-1). | CALCULÉ (couple du moteur SUPPOSÉ) | confort | — | Rien. |
| AS-6 | non vérifié | Pas de butée haute mécanique ; le haut de course (347,06 à L 104) ne tient que par le comptage de pas depuis le fin de course bas. | Un arbitre peut vouloir voir la butée ; perte de pas = plus bas, jamais plus haut, donc risque faible. | AVIS | confort | < 1 h | Butée haute à L 104,5 (déjà dans le « À faire » du README). |

### Pince à tiroir

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| PT-1 | mal pensé | Engrènement pignon–crémaillère **sans réglage d'entraxe** : jeu de 0,3 mm dessiné, au bout d'une chaîne berceau imprimé → AX-12 et palonnier → pignon imprimé, et chariot imprimé → rail → patin (± 0,5 mm). | Coincement, ou 0,8 mm de jeu (tiroir à ± 0,4 mm, chocs sur les dents). | CALCULÉ | dette | ½ j | Lumières verticales de ± 0,5 mm pour l'AX-12 n° 2, ou cales. |
| PT-2 | difficile à fabriquer | `tiroir_chariot` : la propriété Procédé dit « dessus (face Y 21) sur le plateau », le README « couché sur le flanc (dents dans le plan des couches) ». | À plat, les dents et le tangage (D7) travaillent entre les couches. | MESURÉ (propriété) | match | < 1 h | Garder le flanc et corriger la propriété. |
| PT-3 | non vérifié | Raideur D7, tenue de S3 en E3 à E10, pierre à 0,5 kg : simulés ou calculés seulement. | Déjà au README, bien posé ; c'est le plus gros risque de la porte. | MESURÉ (README) | match | banc | Essais 7 et 8. |
| PT-4 | écart logiciel | Masse portée par l'ascenseur ≈ **0,91 kg** (tiroir mobile 0,43, pince fixe 0,30 avec la zone des tubes, profilé, chariots, accroche 0,17) contre 0,73 au README et `gripper: 0.4` dans `robot.yaml`. | Profil de l'ascenseur, chute au BAU (AS-2), simulation. | CALCULÉ (§ 3.12) | dette | < 1 h | Reporter dans `robot.yaml` et ADR-075. |

### Bloc pompes, tubes et câbles qui suivent les mouvements

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| PO-1 | non vérifié | Boucles de service (tiroir : U horizontal R12 sur 140 mm ; ascenseur : U vertical sur 104 mm) réservées par une pièce à **configurations statiques** ; non simulées ; support non dessiné. Dans `ROBOT` enregistré, la zone est en E1 (L 0) alors que L = 52 ; en haut de course elle traverse le toit (1080 mm³). Passer `pince_tiroir` en E9 en mémoire n'a pas été suivi dans `ROBOT`. | Une boucle horizontale sans guide s'affaisse et se pince sous le chariot ; un PU 4 × 2,5 plié sous R10 ferme le circuit. Une réservation qui ne suit pas l'état ne protège rien. | MESURÉ | match | 1–2 j | Maquette avec de vrais tubes sur toute la course ; mini chaîne porte-câbles ou rappel par ressort ; une seule zone balayée correcte. |
| PO-2 | modèle CAO | `bloc_pompes` 17/17, capots 7/7, `carte_pince` 6/6 esquisses non contraintes ; `pompes_pince` sans aucune contrainte (tout fixé) ; pompe et vanne aux cotes vendeurs. | Pièce de 106 cm³ non reproductible ; refaire une cote = refaire la pièce. | MESURÉ | dette | 1 j | Coter avant toute retouche. |
| PO-3 | mal pensé | Aucun capteur de vide : la prise est commandée, jamais mesurée (`robot.yaml` : « nothing proves a stone is held »). | Une ventouse qui fuit fait tomber une pierre sans que la stratégie le sache. | AVIS | match | électronique + logiciel | Un capteur de pression par rangée (3 × ≈ 3 €) sur la carte actionneurs ; à chiffrer dans le catalogue CAN. |
| PO-4 | difficile à monter | Pompes changées par l'avant du bloc, flanc droit déposé ; traverse accessible joue et dos déposés. | Acceptable, à chronométrer. | AVIS | confort | — | — |

### Ascenseur du Graal

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| GR-1 | mal pensé | Chaîne de centrage ouverte : l'encoche de la plaque laisse ± 2 mm au pied (X ± 34 pour ± 32), les dents n'ont que ± 1 mm dans les gorges (dents X 27–31, fond de gorge 26), la fente du dos ± 9 mm ; dents de 4 × 8 mm sans chanfrein d'entrée. | Au recul, la pointe d'une dent tape le Graal : 5 N latéraux sur une dent de 57 mm ≈ 13 MPa, entre les couches si elle est imprimée debout (orientation non donnée). | CALCULÉ (cotes CAO, boîtes MESURÉES) | match | < 1 h | Encoche à ± 32,5 avec chanfreins d'entrée ; pointes de dents en biseau ; fourche imprimée dents à plat. |
| GR-2 | fragile | Fins de course **par calage du chariot MGN9H** : en bas il touche `support_poulie_graal`, en haut `support_ax12_graal` (contacts relevés par la détection d'interférences, fourche à 0 et à 206). | Les flasques plastique du chariot et ses billes encaissent le calage du servo : avec le ST3215 (25 novembre 2026), jusqu'à ≈ 300 N à couple maxi (≈ 2,9 N·m / 9,55 mm), deux fois plus qu'avec l'AX-12. | MESURÉ + CALCULÉ | match | < 1 h | Butées sur la patte de la fourche ; limite de couple du servo ≤ 30 % (≈ 90 N). |
| GR-3 | non vérifié | Profilé de tenue haute de la colonne, serrage de courroie, adaptateur poulie–palonnier : pas dessinés. Courroie figée qui traverse l'oreille (66 mm³) en haut. | Déjà au README. | MESURÉ | dette | 1 j | — |
| GR-4 | règlement | Gorges « libres de tout contrôle » (FAQ 318/339 sans réponse sur le glissement latéral), hauteur minimale (FAQ 300). | Déjà au README, bien posé. | MESURÉ (README) | match | mail | Mail aux arbitres (déjà prévu). |

### Alimentation (batterie, trappe, volet)

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| AL-1 | fragile | En haut de course (L 103,7), **2,58 mm** entre `tiroir_chariot` et `support_batterie_einhell` (≈ 2,3 à L 104), alors que la place a été cherchée avec 3 mm de marge. La hauteur de la poutre se règle à la main (CH-3). | ± 1 mm de pose et le chariot frotte sous le plateau à chaque montée. | MESURÉ (outil Mesurer, ascenseur monté en mémoire) | match | < 1 h | Cale de hauteur imprimée (CH-3) ; ou plafond logiciel de l'ascenseur à 102 mm hors porte. |
| AL-2 | sous-dimensionné | La poutre de 174 mm porte la batterie (0,67 kg, CdG X 89), la batterie externe suspendue (≈ 0,25 kg, X 29–59) et le Pi, tous **excentrés** de 30 à 90 mm de son axe (X 120), par deux assemblages cachés (une tête M5 par bout). | ≈ 0,45 N·m permanent, ≈ 2,2 N·m sous 5 g : du même ordre que le couple de frottement des deux têtes M5 serrées dans leurs rainures (≈ 3 à 5 N·m). La poutre peut tourner et la batterie descendre vers le tiroir (AL-1). | CALCULÉ (masses SUPPOSÉES) | match | ½ j | Second appui du plateau (béquille sur la plaque, ou sur la colonne du Graal) ; ou deux équerres. |
| AL-3 | bloquant | Dock non dessiné (mâchoires « simplifiées »), batterie reconstituée d'après photos (± 3 mm sur la hauteur, qui est la direction du pignon à 5,00 mm), fusible non placé, fixations du plateau à faire. | Le support ne peut pas s'imprimer ; la batterie doit être verrouillée contre les chocs et le règlement (F.4) conseille un fusible au plus près. | MESURÉ (pignon ↔ batterie 5,00, ↔ plateau 5,43) | fab | 1–2 j | Mesurer une batterie (essai 1), adaptateur éprouvé, fusible sur le dock. |
| AL-4 | mal pensé | Le câble USB-C batterie externe → Pi passe, d'après le README, « au-dessus de la crémaillère (Y 235 à 252) ». En haut de course le chariot du tiroir monte à 2,6 mm sous le plateau (Y ≈ 250) sur toute sa bande X 66–92. Aucun couloir n'est réservé. | Câble cisaillé par l'ascenseur. | MESURÉ (jeu chariot ↔ plateau) | match | — | Supprimer la batterie externe (R1) ou réserver un couloir qui ne croise pas la course. |
| AL-5 | sur-dimensionné | Batterie externe pour le Pi : deuxième chargeur, deuxième charge à surveiller, masse à relier (CAN) ; un Pi 5 sur 5 V 3 A limite l'USB à 600 mA alors que LiDAR et écran s'y alimentent. | Complexité et 0,28 kg (support compris) pour un service (Pi qui reste allumé au changement de batterie) qu'un démarrage de 30 s pendant les 3 min de préparation rend aussi. | AVIS | dette | voir R1 | R1. |
| AL-6 | non vérifié | Volet aimanté : force des aimants et collage PETG–PMMA à l'époxy (le PETG se colle mal). | Déjà au README. | MESURÉ (README) | confort | — | Essai prévu. |

### Électronique (Pi, cartes CAN, faisceaux, BAU)

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| EL-1 | bloquant | Aucune des trois cartes (moteurs 79 × 53 avec l'IMU, actionneurs 72 × 50, match I/O), ni convertisseurs 18 → 12 / 5 V, fusible, relais de BAU, borniers ou faisceaux dans `ROBOT`. La seule carte, `carte_pince` sur le capot arrière du bloc pompes, fait 26 × 64 mm ; la vraie carte actionneurs fait 72 × 50 (`electronics/README.md`). | L'intérieur est plein : la place peut ne plus exister. L'IMU, source primaire du cap (ADR-005), doit être fixée rigide et à plat. | MESURÉ (arbre de `ROBOT`, boîte de `carte_pince`) | fab | 1–2 j CAO + électronique | Platine électronique réservée (R3). |
| EL-2 | non vérifié | Les ToF de la pince sont lus par la **carte moteurs** (ADR-066, I2C4) : ≈ 0,8 à 1 m de câble à travers les deux boucles mobiles, près des drivers de pas et des pompes. | Un I2C long et bruité donne des lectures fausses : approche non arrêtée, pile poussée. | AVIS | match | électronique | Câble torsadé ou blindé, 100 kHz, tampon I2C ; placer la carte moteurs près de l'ascenseur. |
| EL-3 | règlement | BAU LA38 à câbler sur 18–20 V : son pouvoir de coupure en continu face aux pointes des MKS, des pompes et des AX-12 n'est pas vérifié. | Contacts qui collent : BAU inopérant. | AVIS | match | électronique | BAU dans le circuit de commande d'un relais ou contacteur de puissance ouvert au repos ; fusible au plus près de la batterie (F.4). |
| EL-4 | mal pensé | Trou Ø 6,2 de la tirette à **X 90, Y 300** du dos : sur le profilé de tenue haute prévu pour la colonne du Graal (X 69–110, Y 285–305, Z −105…−85) et à ≈ 5 mm de `support_ax12_graal` (X ≤ 85, Y 276–310, Z −104…−82). Le jack n'est pas modélisé. | Collision au montage : l'un des deux doit bouger. | MESURÉ (trous du dos) | fab | < 1 h | Tirette à X −90 (côté droit : ≈ 10 mm derrière le bloc pompes, à vérifier) ; modéliser le jack. |
| EL-5 | non vérifié | Anneau LED : 53 WS2812 (160 LED/m × 33 cm), jusqu'à 3,2 A sous 5 V en blanc plein ; alimentation non prévue. | Sur le 5 V du Pi, c'est une coupure. | CALCULÉ | confort | — | Luminosité plafonnée, 5 V dédié. |
| EL-6 | sous-dimensionné | Six pompes, trois servos ST3215 (2,7 A chacun au calage ; le Graal s'arrête par calage) et le 5 V sur le régulateur 12 V de la carte actionneurs (3,67 A) : `pince_tiroir.md` comptait 3,6 A avec deux AX-12. | Chute du 12 V, servo qui décroche. | CALCULÉ (README) | match | logiciel + banc | Ne jamais caler le Graal pompes allumées ; mesurer au banc. |

### Capteurs (LiDAR et mât, ToF, fins de course)

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| CA-1 | modèle CAO | Leviers de recalage arrière à **Z −112,99** (gauche, `patins_switch-2`) et **−111,99** (droit, `patins_switch_oppose-1`) : 1,00 mm d'écart. Même écart à l'avant (114,33 / 113,33). Dans la version `oppose`, le microswitch entre de 1,09 mm³ dans son support. | Telle que dessinée, la version `oppose` ne se monte pas ; recopiée, elle donne un biais de cap de 3,4 mrad (0,2°) au recalage, que `robot.yaml` (une seule `switch_y`, un seul `trigger_reach`) ne sait pas corriger. | MESURÉ (boîtes, détection d'interférences) | match | < 1 h | Corriger la contrainte du `patins_switch_oppose` ; étalonner chaque levier au banc. |
| CA-2 | fragile | Dos en plexi à Z −109,35, **0,02 mm devant** le bord de la plaque (−109,33) et les coins (−109,30) ; leviers 2,6 et 3,6 mm devant. Au contact sans capteur (repli ADR-065) ou en dépassement, c'est le plexi de 3 mm qui pousse la bordure ; la surcourse des leviers n'est pas connue. | Plexi fendu aux trous M5, levier écrasé ; `trigger_reach` (2 mm) supposé. | MESURÉ | match | < 1 h | Deux tampons POM ou PETG sur le bord arrière de la plaque, 0,5 à 1 mm devant le dos, entre Y 10 et 60 ; essai 4. |
| CA-3 | sur-dimensionné | Deux microswitchs sur les patins avant, sans usage logiciel (ADR-065 : seule la face arrière recale), leviers 3,7 mm devant les coins avant. | Pièces, câbles et entrées pour rien. | AVIS | confort | — | Les retirer ou les garder en réserve, sans câblage. |
| CA-4 | mal pensé | Piliers du mât à **± 60° et 180°** de l'avant (`PILIERS = (30, 150, 270)` du script, retrouvés à ± 58–62° et 178–180° sur la pièce), r 43,5–46 mm, ≈ 6,5° d'ombre chacun. Un mât adverse de Ø 70 y disparaît au-delà de 0,62 m, soit la distance d'arrêt à 1 m/s et 0,8 m/s². Le pilier arrière aveugle la marche arrière. | Adversaire invisible pile quand il faudrait freiner. | MESURÉ (triangles de `mat_base`) + CALCULÉ | match | ½ j | Deux piliers à ± 90° (les côtés comptent le moins pour un différentiel) ; ou masquer ces secteurs dans la perception et y ralentir. |
| CA-5 | règlement | Rien n'est prévu pour voir les PAMI (150 à 175 mm, sous le plan du LiDAR) ; `reglement-2027.md` en fait un P0 avant homologation. Que F.6 l'exige pour les PAMI est une lecture à confirmer. | Homologation. | AVIS | match | à décider | Réserver dès maintenant la place de capteurs bas (ToF ou ultrasons) dans les joues et le dos ; question à la FAQ. |
| CA-6 | écart logiciel | 4ᵉ ToF de la plaque (bas gauche) non lu par le firmware. | Déjà documenté. | MESURÉ | confort | — | — |

### Enveloppe et livrée

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| EN-1 | modèle CAO | Trois sources pour les panneaux : script CadQuery non réexécuté, fonctions SolidWorks de comblement et d'encoches sur des imports sans historique, DXF retouchés à la main (plus `trappe_batterie.py --flanc`). | Le DXF découpé ne sort plus d'aucune source : la prochaine régénération perdra une retouche (règle « une seule source de vérité » de `CLAUDE.md`). | MESURÉ (imports, fonctions, README) | match (à la découpe) | 1 j | Choisir une source (CadQuery réexécuté, ou SolidWorks natif) et régénérer tous les DXF avant la découpe. |
| EN-2 | règlement | Interrupteur à **347,5** et anneau LED à 347,0 (MESURÉ). Chaîne : profilé 330 ± 0,5, plaque ± 0,1, roue ± 0,3, plexi coulé ± 0,3, robot penché (+0,26 à Z −50) : pire cas ≈ 349,0, plus l'erreur des cotes génériques de l'interrupteur. | Refus à l'homologation pour 1 mm. | CALCULÉ | match | < 1 h | Encastrer l'interrupteur dans le toit (comme le BAU) ou le mettre sur un flanc. |
| EN-3 | fragile | Plexi de 3 mm ; dos coupé en deux demi-panneaux non reliés (fente du Graal ouverte jusqu'en haut), chacun tenu par 2 vis M5. | Un choc net sur un angle fend le plexi ; le demi-dos fléchit autour de ses deux vis. | AVIS | confort | — | Rondelles larges, pas de serrage fort (déjà au README). |
| EN-4 | sur-dimensionné | ≈ 0,97 kg de plexi (≈ 10 % du robot), sans exigence du règlement. | Levier de masse pour MO-2. | CALCULÉ (§ 3.12) | dette | — | Plexi de 2 mm (≈ −0,3 kg) si la masse devient critique. |

### Robot entier : modèle CAO et cohérence logicielle

| ID | Catégorie | Constat | Pourquoi c'est un problème | Preuve | Gravité | Effort | Proposition |
|---|---|---|---|---|---|---|---|
| MD-1 | modèle CAO | Dans `ROBOT`, **10 composants sur 11 sont fixés** (moteurs, encodeurs, châssis, traverse, monte-Graal, alimentation, pompes, enveloppe) ; seul le module ascenseur est contraint. Contraintes de distance : 4 dans `ROBOT` (dont `Position graal avant-arriere`, qui vise le composant désactivé), 14 dans la transmission, 7 dans le module, 8 dans le châssis, 5 dans l'encodeur. | Rien ne suit une modification de la plaque ; une distance bascule de côté quand l'assemblage bouge (mémoire SolidWorks du projet). | MESURÉ | dette | 1 j | Contraindre moteurs, encodeurs et traverse sur la plaque ; coïncidences sur plans décalés. |
| MD-2 | modèle CAO | Esquisses non contraintes dans des pièces à fabriquer : `bloc_pompes` 17/17, capots 7/7, `moteur_berceau` 8/8, `encodeur_support_mgn12` 8/9, `roue_odometrie` 5/5. Aucune fonction en erreur nulle part. | Pièces non reproductibles, cote qui bouge au premier glissement. | MESURÉ (`ISketch.GetConstrainedStatus`) | dette | 1–2 j | Coter avant toute retouche. |
| MD-3 | modèle CAO | Propriétés : sur 102 pièces, 31 ont un Procédé, 26 un Auteur, 8 une Référence fournisseur ; 9 seulement ont un matériau SolidWorks. | Aucune propriété de masse exploitable ; nomenclature incomplète. | MESURÉ | dette | 1 j | Matériau et propriétés sur les pièces à fabriquer et du commerce. |
| MD-4 | modèle CAO | Composants désactivés conservés : `ascenseur_graal-1` et `alimentation-1` (ROBOT), `support_dynamixel-1`, `zone_tiroir-1`, `ventouse_ascenseur-3` (module) ; contraintes désactivées. | L'équivalent du code mort (`CLAUDE.md`, règle 4). | MESURÉ | dette | < 1 h | Supprimer, la trace reste dans Git. |
| MD-5 | modèle CAO | **159 interférences** à l'état enregistré (et non 221 : l'ancien ascenseur du Graal est désactivé). Seules deux sont réelles (`patins_switch_oppose`, CA-1 ; poutre de 174 mm, CH-3) ; le reste : intérieurs des microswitchs (5 ×), MKS (2 × 3), rails et chariots (< 0,01 mm³), contacts chariot–butée du Graal. | Une vraie collision se noie dans le bruit. | MESURÉ | dette | ½ j | Réparer le modèle du microswitch et du MKS, ou les exclure par un dossier « ignorées ». |
| MD-6 | modèle CAO | Le README impose `tools/solidworks/audit_references.py` avant de pousser, et cite `tools/solidworks/pince/` et `renommer_references.bas` : `tools/solidworks/` ne contient qu'un dossier `_tmp` vide. | Convention impossible à appliquer. | MESURÉ | dette | — | Remettre les outils ou retirer la règle. |
| MD-7 | modèle CAO | `monte_graal` : `Course fourche` et `Hauteur Graal` sont des distances simples à 0, pas des limites (le README parle de plages). | On ne peut pas glisser la fourche ; documentation inexacte. | MESURÉ | confort | < 1 h | Limites par `CreateMateData`, ou corriger le README. |
| SW-1 | écart logiciel | Masse : **≈ 9,3 kg** estimée (§ 3.12) ; URDF 7,18 kg ; `robot.yaml` 5,9 kg (`base` 5,0 + 2 × 0,2 + LiDAR 0,1 + `gripper` 0,4). | Profil de mouvement, détection de blocage, Gazebo et ADR-060 (temps des murs) calés sur un robot plus léger d'un tiers. | CALCULÉ (SUPPOSÉ densités) | match | < 1 h logiciel | Peser, puis `robot.mass` ; refaire l'URDF. |
| SW-2 | écart logiciel | URDF (exporté le 14 novembre) **périmé** : il contient la traverse de 260 mm, ses `entretoise_traverse` et `poulie_haute_support` supprimées ; il n'a ni `support_poulie_haute`, ni monte-Graal, ni batterie, ni trappe, ni passages de roue. | Gazebo simule un autre robot (masse, centre de gravité, visuels). | MESURÉ (noms de liens et de maillages) | dette | < 1 h logiciel | Relancer `export_ros.py` une fois la CAO stabilisée. |
| SW-3 | écart logiciel | Le Graal existe en CAO (monte-Graal, fourche de 206 mm) ; `robot.yaml` dit « no Graal » (ADR-067) ; `hardware.md` décrit encore la palette et les cliquets (ADR-060). | Trois descriptions incompatibles du même mécanisme. | MESURÉ | dette | ½ j logiciel | ADR du concept E (déjà prévu dans `ascenseur_graal.md`). |
| SW-4 | écart logiciel | `hardware.md`, préhenseur : « six B20-2 », bloc pompes « au-dessus de l'AX-12 », plaque qui tourne « entre 46 et 58 mm » ; rien de la pince à tiroir. | Doc de référence fausse. | MESURÉ | dette | < 1 h | Réécrire la section. |
| SW-5 | écart logiciel | Fenêtres de rotation : `robot.yaml` 38–93 vide, 82–93 avec la paire ; README (« Pour le logiciel ») 30–104 et 82–104. | Côté sûr, mais deux vérités. | MESURÉ | confort | < 1 h | Trancher. |
| SW-6 | écart logiciel | `footprint.height_z` 0,335 (haut des montants, 337,5) sert au contrôle de hauteur ; le vrai point haut non exempté est l'interrupteur (347,5), et la pince monte à 347,06. | Le contrôle au chargement est optimiste de 10 mm. | MESURÉ | confort | < 1 h | Une clé `max_body_height` lue dans la CAO. |
| SW-7 | écart logiciel | Recalage : CA-1 (leviers à 1 mm près) face à un `switch_y`, un `switch_z` et un `trigger_reach` uniques. | Biais de cap au recalage. | MESURÉ | match | logiciel | Un `trigger_reach` par levier, mesuré. |
| SW-8 | délais d'achat | `achats.md` se dit « robot complet » mais n'a ni rails ou chariots MGN9 (2 pour l'ascenseur, 1 pour le Graal), ni profilés 2020 (4 × 330, 180, 2 × 174, 300), ni pièces du monte-Graal (poulies de 30 dents, 3ᵉ AX-12), ni Einhell, Pi, convertisseurs, fusibles, ni moteurs de propulsion et roues motrices ; il a encore la traverse de 260 mm et les vis de ses entretoises. | On achète faux, ou en retard (2 à 4 semaines). | MESURÉ | fab | ½ j | Compléter depuis la nomenclature de `ROBOT`. |
| SW-9 | écart logiciel | README : le moteur d'ascenseur est à 1,7 mm du berceau **droit** (moteur à X −71,6…−9,6), pas gauche ; « 221 interférences » ; démontage moteur « par le haut » (MO-6) ; « À faire » obsolètes (`ventouse_module` PIAB, rotation −10°/+93°, axe 169–181 mm, deux modules ventouses). | Le README sert de référence aux contrôles. | MESURÉ | confort | < 1 h | Nettoyer à la prochaine passe. |

---

## 3. Par sous-ensemble

Grille : 1 fonction, 2 cinématique, 3 chaînes de cotes, 4 efforts, 5 fabrication, 6 montage et
maintenance, 7 défaillances, 8 juste dimensionnement, 9 modèle, 10 vérification. Courte quand il
n'y a rien à dire.

### 3.1 Châssis et squelette

1. Porter tout, encaisser les chocs. Bonne exigence ; l'alu de 5 mm est justifié (le README le montre).
2. Quatre montants encastrés dans une plaque et un toit : en pratique, une boîte dont les panneaux
   de plexi sont les voiles de contreventement. Montants vissés par le dessous de la plaque (README,
   « Plaque du châssis ») ; leur rotation propre n'est tenue que par les panneaux (CH-2).
3. Jeux des traverses de 174 mm : 0 (CH-3).
4. Choc latéral de 50 à 100 N sur un flanc : il passe par les entretoises dans les montants ; tenue
   correcte si la base est vissée et serrée (une M5 précontrainte à 2–3 kN ne décolle qu'au-delà
   de ≈ 25 N·m). CALCULÉ.
5. Plaque en 5754 ou 6082 (README), découpe sous-traitée, taraudages à la main.
6. Montants accessibles par le dessous de la plaque : à faire avant de poser le reste.
7. Montant qui tourne → ascenseur dur (CH-2, AS-1).
8. Rien à retirer.
9. MD-1, CH-5.
10. Aucun contrôle de raideur de la plaque encochée (CH-4).

### 3.2 Groupe moteur et contact au sol

1. Rouler à 1 m/s et 0,8 m/s² (`robot.motion`, HYPOTHESIS), chargé à 0,6 m/s. Exigence à revoir
   avec la masse réelle (MO-2).
2. Deux roues sur un axe, quatre patins à 0,5 mm : isostatique en roulis, **instable en tangage
   par construction**, le robot tombe sur un couple de patins. Avec le CdG devant, c'est toujours
   l'avant (MO-4) ; les patins avant sont donc un appui permanent qui frotte.
3. Garde des patins 0,5 mm = rayon de roue sous charge (MO-5) + planéité de plaque + table ; plaque
   à 2,5 mm.
4. 44 N par roue (MO-1) ; arbre Ø 5 en flexion rotative 44 N × 17 mm = 0,75 N·m, σ ≈ 61 MPa (Ø 5
   plein), ≈ 84 MPa au méplat : acceptable. Couple : MO-2.
5. Berceau imprimé sur le flanc : bonne orientation.
6. Démontage : MO-6.
7. Défaillance : décrochage du pas-à-pas chargé (MO-2), patin qui accroche une jonction de table.
8. Le berceau est bien dimensionné pour la charge qu'il voit, le moteur peut-être pas.
9. MO-7.
10. Essais 3 (pneu), 5 (patins), 6 (couple).

### 3.3 Odométrie

1. Distance par deux roues folles sur l'axe des roues : la bonne exigence, et la bonne position
   (aucun ripage en rotation sur place).
2. Glissière verticale + ressort : une translation pure, la hauteur ne pollue pas la lecture. Bien.
3. Voie de 323 mm au milieu du joint ; étalonnage nécessaire de toute façon.
4. ≈ 5 N d'appui ; frottement du chariot à mesurer (OD-2).
5. Portique imprimé couché, sans support : bien.
6. Montage documenté, clé passée par les lamages : bien.
7. Roue entraînée par un contact latéral (OD-1) ; joint qui sort de sa gorge.
8. Rien.
9. OD-3.
10. Interférences contrôlées par le README à cinq positions ; je n'ai pas rejoué la course.

### 3.4 Ascenseur et transmission

1. Monter la pince de 104 mm (axe de 123 à 227), avec pierres. Exigence tenue en CAO :
   **346,76 mm** au point haut à L 103,7 (MESURÉ en montant l'ascenseur en mémoire ; 347,06 à L 104).
2. Deux rails, deux chariots liés : hyperstatique sans réglage (AS-1). Le défaut est absorbé par la
   souplesse des soutiens imprimés et par le toit, ce qui ne se règle pas.
3. Plaque au sol : 3,06 (CAO) − 0,63 (robot penché) − 0,3 (impression) − 0,2 (bascule du fin de
   course) − 0,1 (courroie) ≈ **1,8 mm au pire**, ≈ 2,4 nominal (AS-4).
4. 24 N avec une pile ; courroie GT2 de 6 mm largement dimensionnée ; moteur, marge ≈ 3 (AS-5).
5. Pièces imprimées sans difficulté ; `support_poulie_haute` peu chargé (≈ 1 MPa, README).
6. Tension de courroie par lumière de ± 3 mm ; fin de course à régler sur lumières. Accès à la
   traverse du bloc pompes : joue et dos déposés.
7. Chute libre au BAU (AS-2, AS-3) ; pas perdus si l'ascenseur force (AS-1).
8. Rien à retirer ; il manque deux butées (AS-2, AS-6).
9. 14 contraintes de distance dans la transmission (MD-1).
10. Interférences en haut de course : **aucune nouvelle** (détection de tout `ROBOT` à L 103,7,
    hors zone des tubes restée en configuration E1).

### 3.5 Pince à tiroir

1. Porte en un voyage (23 points, ADR-076) et murs. Exigence lourde mais choisie en équipe ; elle
   ajoute 0,43 kg mobile sur l'ascenseur.
2. Tiroir : rail mobile sur patin fixe, isostatique (bien) ; à s = 140 le rail dépasse encore de
   10,4 mm derrière le patin (MESURÉ sur les boîtes : rail Z −79 + 140 = 61, patin à partir de
   71,4) : le patin reste entièrement sur le rail. Engrènement sans réglage (PT-1).
3. Jeux mesurés au README (E1 à E11). Je n'ai rejoué que le haut de course.
4. Rotation de la paire : couple de pesanteur ≈ 0,22 N·m (paire 1 kg à 13 mm de l'axe, plaque
   0,17 kg à 55 mm) pour 1,5 N·m de calage de l'AX-12 : bien. Tiroir : 0,08 N·m (README).
5. PT-2 ; plaque basse face avant à plat : bien.
6. Servos ST3215 tenus par 4 vis M2 chacun (README, « Servomoteurs ST3215 »).
7. Tangage du tiroir (D7, simulé), tenue de S3 (banc) : PT-3.
8. AVIS : la porte coûte une pince complexe pour 23 points une fois par match ; c'est une
   décision d'équipe déjà prise, je ne la remets pas en cause sans le banc de S3.
9. Esquisses entièrement cotées sur toutes les pièces du tiroir et de la tête : bien.
10. PT-3 (essais 7, 8).

### 3.6 Bloc pompes, tubes et câbles

1. Six circuits indépendants (ADR-068) : une ventouse qui fuit ne fait pas lâcher sa voisine.
   **Bonne décision** ; ce qui manque, c'est la mesure (PO-3).
2. Bloc fixe sur le châssis : bien, il sort 0,6 kg de l'ascenseur.
3. Tubes : rayon ≥ 10 mm réservé à 12 dans la zone, non simulé (PO-1).
4. Rien.
5. Bloc à 30 % de remplissage : suffisant pour des pompes de 65 g.
6. PO-4.
7. Tube pincé ou arraché dans une boucle (PO-1).
8. Rien.
9. PO-2.
10. PO-1.

| Liaison mobile traversée | Tubes et câbles | Mouvement | Réservé | Rayon mini | Guidage |
|---|---|---|---|---|---|
| Ascenseur | 2 tubes de la tête, câble du ToF de la tête | L 104 | `Descente tete`, `Boucle ascenseur` | 12 (réservé) | aucun dessiné |
| Ascenseur + tiroir + rotation | 4 tubes de la plaque basse, 3 câbles ToF, câble de l'AX-12 de la plaque | L 104, s 140, θ 90° | `Boucle du tiroir`, `Brin fixe`, `Couloir arriere`, `Boucle ascenseur` | 12 (réservé) | aucun dessiné (« goulotte ou colliers » à faire) |
| Ascenseur | câble de l'AX-12 du tiroir | L 104 | `Cable AX-12 tiroir` (3 corps) | non donné | aucun |
| Roues folles | câbles des Omron | ± 10 mm | lumière de la traverse | non donné | le portique |
| Volet de trappe | rien | — | — | — | — |
| Monte-Graal | rien (l'AX-12 est fixe) | — | — | — | — |

### 3.7 Ascenseur du Graal

1. +20 points en fin de match ; concept E (un axe, fourche qui reste sous le Graal) : la solution la
   plus simple étudiée, à garder.
2. Glissière MGN9 sur une colonne 2020 en porte-à-faux tant que la tenue haute n'existe pas (GR-3).
3. Centrage : GR-1.
4. Charge ≈ 1,4 N ; seul effort notable, le calage en butée (GR-2).
5. Pièces simples ; orientation de la fourche à donner (GR-1).
6. Colonne vissée sur la plaque par une M5 fraisée ; elle flotte à 0,2 mm au-dessus dans la CAO.
7. Dent cassée au recul ; chariot abîmé par le calage.
8. Bien dimensionné.
9. MD-7.
10. Détection d'interférences de tout `ROBOT`, ascenseur en haut **et** fourche à 206 (Graal posé de
    Y 195 à 365) : aucune nouvelle, hors contacts chariot–butée (MESURÉ). Fourche à Y 322 au plus,
    sous 350.

### 3.8 Alimentation (batterie Einhell, trappe, volet)

1. Changer la batterie sans déposer le toit : exigence tenue, et c'est la meilleure idée de
   l'implantation (trappe, bouton côté trappe, glissement par +X).
2. Batterie posée sur un plateau, porté par une poutre tenue par deux assemblages cachés (AL-2).
3. Pignon ↔ batterie **5,00** ; pignon ↔ plateau 5,43 ; chariot ↔ plateau **2,58** ; chariot ↔
   batterie 8,08 ; chariot ↔ volume batterie externe 5,00 ; chariot ↔ support Pi 12,95 (MESURÉ à
   L 103,7). La batterie est connue à ± 3 mm.
4. AL-2.
5. Plateau imprimé à 114 cm³ ; dock à reprendre (AL-3).
6. Batterie : excellent ; Pi derrière l'écran : accès à la carte SD à vérifier.
7. Poutre qui tourne, frottement du tiroir, câble USB-C cisaillé (AL-1, AL-2, AL-4).
8. AL-5.
9. Toutes les pièces fixées, dessinées en place : acceptable pour un ensemble sans mécanisme.
10. Essai 1 (mesure de la batterie).

### 3.9 Électronique

Rien n'est dessiné (EL-1) : la grille ne s'applique pas encore. Exigences à porter dans la CAO
avant de figer l'intérieur : IMU rigide et à plat, accès aux connecteurs USB-C de programmation des
cartes, fusible au plus près de la batterie, BAU qui coupe la puissance par un relais (EL-3), câble
I2C des ToF court ou protégé (EL-2), câbles AX-12 en chaîne (Graal : troisième identifiant).

### 3.10 Capteurs

- **LiDAR et mât** : plan à 379,8 (README) ; mât Ø 96, haut à 430,0 (MESURÉ) ; piliers mal placés
  (CA-4).
- **ToF** : retrait de 17,95 mm en CAO (lèvres à z 26,15, capteur à 8,2), 0,018 dans `robot.yaml` :
  cohérent. Câblage : EL-2.
- **Fins de course de recalage** : CA-1, CA-2. **Fin de course de l'ascenseur** : seul obstacle
  sous l'accroche (AS-2).
- **PAMI** : CA-5.

### 3.11 Enveloppe et livrée

1. Habiller, porter mât, BAU, écran, tirette. Pas d'exigence du règlement hors mât, BAU et zone
   d'autocollant (laissée libre sur le flanc droit : bien).
2. Panneaux fixés sur entretoises ; volet pivotant entre 0 et 90° (contrôlé au README).
3. Hauteur : EN-2.
4. EN-3.
5. Laser + impression ; une seule couleur de filament : bien.
6. Livrée collée en dernier : bien.
7. Plexi fendu, demi-dos qui bat.
8. EN-4.
9. EN-1.
10. Le script CadQuery n'a pas été réexécuté (README) : à faire avant la découpe.

### 3.12 Robot entier : contrôles globaux

**Règlement** (rejoué dans `ROBOT`, état enregistré puis ascenseur en haut et fourche du Graal en
haut ; boîtes englobantes, donc majorants) :

| Exigence | Valeur | Limite | Preuve | Verdict |
|---|---|---|---|---|
| Point haut hors mât et BAU | interrupteur 347,5 ; anneau LED 347,0 ; toit 340,5 | 350 | MESURÉ | tenu, chaîne serrée (EN-2) |
| Point haut d'un actionneur | 346,76 (lèvres de la tête, L 103,7) ; 347,06 à L 104 ; fourche du Graal 322 | 350 | MESURÉ | tenu |
| BAU | dessus à 360,5, Ø 40, toit arrière droit | ≤ 375, ≥ Ø 20, au sommet | MESURÉ | tenu |
| Mât | Ø 96, dessus à 430,0, centré | 70 à 100, 430 ± 5 | MESURÉ | tenu ; piliers : CA-4 |
| Périmètre au départ | ≤ 1125,5 (enveloppe convexe des coins des boîtes) | 1200 | MESURÉ | tenu, 74 mm de marge |
| Périmètre déployé | 1379,7 au README (tiroir sorti, plaque à 40°) | 1400 | non rejoué | 20 mm de marge (l'ancienne pince du Graal, qui le faisait dépasser, est désactivée) |
| Tirette | Ø 6,2 à X 90, Y 300 du dos | cordon ≥ 500 | MESURÉ | collision prévue (EL-4) |
| Graal posé | Y 195 à 365, sous le LiDAR (379,8) | > 300, ≤ 430 | MESURÉ | tenu, au-dessus de 350 seulement dans le château |
| Fusible près de la batterie | absent | conseillé (F.4) | MESURÉ | EL-3, AL-3 |

**Interférences** (détection de SolidWorks sur tout `ROBOT`, coïncidences non comptées) :

| État | Total | Nouvelles par rapport à l'état enregistré | Réelles |
|---|---|---|---|
| Enregistré (L 52, s 0, θ 0, fourche en bas) | 159 | — | 2 : `patins_switch_oppose` (CA-1), poutre de 174 mm (CH-3) |
| Ascenseur en haut (L 103,7) | 160 | zone des tubes ↔ toit, 1080 mm³ | 0 (la zone est restée en E1) |
| Ascenseur en haut + fourche à 206 + Graal posé | 161 | zone ↔ toit ; courroie ↔ oreille (66 mm³, courroie figée) ; chariot MGN9H ↔ butée haute (0 mm³) | 0 ; GR-2 |

**Masses et centre de gravité.** Volumes de chaque corps × densités supposées : PETG 1,27 × 0,85
(0,55 pour le bloc pompes, 0,3 pour le chapeau du mât), plexi 1,19, alu 2,7, acier 7,85 ; masses
catalogue pour le commerce (NEMA 17 0,28 kg, ST4118 0,33, AX-12A 0,055, pompe 0,065, Omron 0,10,
LiDAR 0,11, écran 0,10, Einhell 0,67, Pi et HAT 0,10, batterie externe 0,25) ; hors CAO 0,57 kg
(cartes, faisceaux, convertisseurs, visserie, dock). **SUPPOSÉ**, incertitude ≈ ± 0,8 kg.

| Groupe | Masse (kg) | CdG X / Y / Z |
|---|---|---|
| Enveloppe (plexi ≈ 0,97, mât, LiDAR, écran, BAU) | 1,74 | 8 / 243 / −13 |
| Châssis (plaque 0,84, montants 0,63, patins) | 1,53 | 0 / 75 / 3 |
| Alimentation (batterie, plateau, poutre, Pi, batterie externe) | 1,28 | 83 / 256 / 8 |
| Bloc pompes | 0,61 | −117 / 220 / −2 |
| Ascenseur fixe (rails, moteur, transmission) | 0,61 | −26 / 88 / 76 |
| Hors CAO | 0,57 | 0 / 165 / −4 |
| Groupes moteur (2) | 0,93 | ± 57 / 34 / 0 |
| Ascenseur mobile + pince (dont tiroir mobile 0,43) | 0,91 | 21 / 173 / 86 |
| Odométrie (2) | 0,65 | ± 131 / 44 / ± 10 |
| Monte-Graal (dont fourche 0,04) | 0,36 | 52 / 179 / −87 |
| Traverse du bloc pompes | 0,08 | −120 / 110 / 1 |
| **Total** | **≈ 9,3** | **+6,4 / 155 / +8,7** |

| État | Masse | CdG Z | Patins avant | Roue G / D | Patins avant au freinage à 0,8 m/s² |
|---|---|---|---|---|---|
| À vide, tiroir rentré (L 0 à 104 : Y 150 à 160) | 9,3 | +8,7 | 9 % (8 N) | 44 / 38 N | 22 % ; à l'accélération, bascule sur les patins arrière |
| À vide, tiroir sorti (L 87) | 9,3 | +15 | 16 % | 41 / 36 N | 29 % |
| Pile de 3 × 0,5 kg (L 15) | 10,8 | +36 | 37 % (39 N) | 35 / 31 N | 50 % |
| Porte : paire sortie et S3 (L 87) | 10,8 | +55 | 56 % (59 N) | 25 / 22 N | robot à l'arrêt |

Basculement sur les patins avant (roues qui décollent) : à vide au-delà de 5,6 m/s², avec une pile
au-delà de 3,9 m/s² ; en virage, la roue intérieure décolle au-delà de 5,7 m/s² (les patins latéraux
rattrapent ensuite). **Aucun risque au profil de `robot.yaml`**
(CALCULÉ). Adhérence : μ ≈ 0,6 donne ≥ 13 N par roue dans le pire cas, plus que le couple moteur.
Le vrai sujet est la traînée des patins et le couple (MO-2, MO-4). Si la pierre pèse 0,3 kg au lieu
de 0,5 (hypothèse de tout le dépôt), la pile n'ajoute que 0,9 kg et le CdG chargé passe à ≈ +26 mm :
MO-2 et MO-4 s'adoucissent sans disparaître.

**Chaînes de cotes.**

| Jeu | Maillons et tolérances | Nominal | Pire cas | Marge |
|---|---|---|---|---|
| Plaque basse ↔ sol (L 0) | CAO 3,06 ; robot penché −0,63 ; impression ± 0,3 ; bascule du fin de course ± 0,2 ; courroie 0,1 ; pneu −0 à −0,5 | 2,4 | ≈ 1,3 | ne tient pas 3 (AS-4) |
| Point haut ↔ 350 (interrupteur) | profilé ± 0,5, plaque ± 0,1, roue ± 0,3, plexi ± 0,3, penché +0,26, cotes génériques | 2,5 | ≈ 1,0, moins l'erreur des cotes génériques | serrée (EN-2) |
| Pince ↔ 350 (L 104) | référencement ± 0,2, impression ± 0,3 ; le robot penché la fait descendre | 2,94 | ≈ 2,4 | tient |
| Chariot du tiroir ↔ plateau batterie (L 104) | mesure 2,28 ; hauteur de poutre réglée à la main ± 1 ; impression ± 0,3 ; torsion de poutre | 2,3 | ≈ 1 ou contact | fragile (AL-1) |
| Pignon ↔ batterie | mesure 5,00 ; batterie ± 3 ; dock ± 0,5 | 5,0 | ≈ 1,5 | à mesurer (AL-3) |
| Dents ↔ gorges du Graal | encoche ± 2 ; dents ± 1 | — | − 1 (contact) | ne ferme pas (GR-1) |
| Leviers de recalage | 2,64 et 3,64 devant le dos ; surcourse inconnue | — | — | CA-1, CA-2 |
| Entraxe pignon–crémaillère | 4 pièces imprimées ± 0,5 ; jeu dessiné 0,3 | 0,3 | 0 à 0,8 | PT-1 |
| Parallélisme des rails MGN9 | coupe d'équerre ± 0,3° ; trous de plaque (absents) et du toit ± 0,1 | — | ± 1,3 mm toit déposé | AS-1 |

**Petite AMDEC des fonctions vitales.**

| Fonction | Mode de défaillance | Cause | Vu avant le match ? | Effet | IDs |
|---|---|---|---|---|---|
| Rouler | décrochage chargé | couple, traînée des patins | non (seulement en charge) | pile lâchée en route, match perdu | MO-2, MO-4 |
| Rouler | patin ou vis qui accroche | pneu écrasé | oui, à la main | robot dévié | MO-5 |
| Se localiser | biais de cap au recalage | leviers à 1 mm près | non | dérive des poses | CA-1, SW-7 |
| Se localiser | plexi fendu, levier écrasé | contact sans capteur | oui (visuel) | recalage faux ou impossible | CA-2 |
| Se localiser | roue d'odométrie entraînée | contact latéral | non | dérive | OD-1 |
| Prendre | ascenseur dur, pas perdus | rails non parallèles | non | pile ratée, hauteurs fausses | AS-1, CH-2 |
| Prendre | tube pincé, ToF muet | boucles non guidées, I2C long | non | rangée perdue, pile poussée | PO-1, EL-2 |
| Poser | linteau qui pique | S3 sur 2 D20 | non | porte ratée (−23) | PT-3 |
| Poser | Graal mal enfourché | centrage ouvert | non | −20 | GR-1, GR-2 |
| S'arrêter d'urgence | ascenseur en chute libre | pas de butée, pas-à-pas | oui (essai) | fin de course détruit ; homologation ? | AS-2, AS-3 |
| S'arrêter d'urgence | BAU qui ne coupe pas | contacts sous-dimensionnés | oui (essai) | homologation refusée | EL-3 |

**Cohérence CAO, `robot.yaml`, URDF.** Tenus (MESURÉ) : empreinte −113 / +149,1 × 330, voie
180 et rayon 36,5 des roues, voie 323 et Ø 80 de l'odométrie, patins (centres ± 139,5, +97,7 /
−96,3, 19 × 19), plan LiDAR 379,8, mât, BAU (x −0,05, y −0,115), rangées à 13 / 123 / 233 mm,
retrait des ToF, course 0–104 et 0–140, `gripper.depth_x` 26,2. Écarts : SW-1 à SW-7, AS-4, PT-4.

---

## 4. Réorganisations à l'échelle du robot

| Réf. | Proposition | Gain | Coût | Statut |
|---|---|---|---|---|
| R1 | **Une seule batterie** : convertisseur 18 → 5 V 5 A (USB-PD ou entrée 5 V du Pi) branché avant le BAU, à la place de la batterie externe. | −0,28 kg, 110 × 70 × 30 libérés, un chargeur de moins, plus de câble USB-C qui croise l'ascenseur (AL-4), USB du Pi à 1,6 A. | ≈ 15 €, platine du Pi revue ; le Pi redémarre à chaque changement de batterie (≈ 30 s dans les 3 min). Remet en cause un choix du 15 novembre (README, « Batterie Einhell »). | AVIS, à trancher en équipe |
| R2 | **Cadre d'ascenseur autonome** : les deux rails MGN9 sur deux montants propres reliés en haut et en bas (ou un rail guidant + un flottant), monté et réglé à l'établi, vissé au châssis comme un module. | Hyperstatisme fermé en atelier, toit libre, ascenseur et pince déposables d'un bloc. | ≈ 1–2 j CAO, ≈ +100 g, soutiens et supports à reprendre ; aucun logiciel. | AVIS |
| R3 | **Platine électronique** : les trois cartes, les convertisseurs, le fusible et le relais de BAU sur une platine unique (par exemple côté droit, sous la traverse du bloc pompes, ou contre le dos), avec les connecteurs face à une trappe ou au dos. | Câblage court, maintenance, place réservée avant qu'elle disparaisse. | 1–2 j CAO + électronique. | à faire |
| R4 | **Patins avant roulants** (billes porteuses Ø 12–16 sur la plaque, à 0,3–0,5 mm du sol). | Traînée chargée de ≈ 10 N à ≈ 1 N : marge de couple retrouvée (MO-2), pas de raclage. | ≈ 4 × 3 €, fenêtres de plaque revues (à décider avant la commande de la plaque). | AVIS |
| R5 | **Visserie standard** : M5 × 10 partout sur les profilés (y compris berceaux), M3 × 8 dans les inserts, M2 seulement pour les AX-12 ; aujourd'hui une quinzaine de références (M2 × 6/8/12, M3 × 6/8/10/12/16, M4 × 10, M5 × 10/12/16/25/30, ISO 7380, DIN 7984, DIN 7991). | Une boîte de rechange, moins d'erreurs au montage. | ½ j de nomenclature. | à faire |
| R6 | **Modèle CAO assaini** : moteurs, encodeurs et traverses contraints sur la plaque ; anciens composants supprimés ; modèles de microswitch et de MKS sans interférence ; une zone de tubes balayée. | La détection d'interférences redevient un contrôle. | 1–2 j CAO. | à faire |
| R7 | **Une source pour l'enveloppe** (EN-1). | Les DXF découpés sont reproductibles. | 1 j. | à faire avant la découpe |

---

## 5. Essais et bancs, du moins cher au plus cher

| N° | Essai | Matériel | Ce qu'il tranche |
|---|---|---|---|
| 1 | Mesurer une batterie Einhell (pied à coulisse) et régénérer la pièce | batterie reçue | AL-3, jeu au pignon (5,00 mm) |
| 2 | Peser une pierre, les moteurs, pompes, AX-12, batterie | balance | SW-1, MO-2, PT-3 (toutes les hypothèses à 0,5 kg) |
| 3 | Écrasement d'une roue Banebots sous 4,5 kg | roue, masse, comparateur ou réglet | MO-5, AS-4, jeu des patins |
| 4 | Course d'un levier de microswitch : point de bascule et surcourse avant blocage | microswitch, pied à coulisse | CA-2, `trigger_reach` |
| 5 | μ d'un patin POM et d'un patin PTFE sur une planche peinte | dynamomètre, masse de 4 kg | MO-4, R4 |
| 6 | Couple réel du moteur de propulsion à 2,6 et 4,4 tr/s sous 18 V (frein à ficelle ou robot qui tire un dynamomètre) | moteur, MKS, alimentation | MO-2, choix du moteur (chantier 5) |
| 7 | Tenue de S3 sur deux D20, piqué du nez ≤ 1° jusqu'à E10 ; frottement en E3 | pierres, pompe, plaque imprimée | PT-3 (déjà au README) |
| 8 | Raideur du tiroir sorti, paire au bout | tiroir imprimé, rail, patin | D7 (déjà au README) |
| 9 | Monte-Graal en maquette : centrage au recul, entrée des dents, calage | fourche, Graal, rail MGN9, ST3215 | GR-1, GR-2 |
| 10 | Ascenseur complet : chute au BAU avec et sans pile, effort de glissement sur toute la course toit posé et déposé | ascenseur monté | AS-1, AS-2, AS-3 |
| 11 | Boucles de tubes sur toute la course (vrais tubes PU, rotation comprise) | maquette tiroir | PO-1 |

---

## 6. Contrôles que je n'ai pas pu faire

- **Tiroir sorti, rotation de la plaque basse, états E2 à E11** : non rejoués (il faut des contraintes
  de positionnement dans des sous-assemblages flexibles) ; je reprends les valeurs du README.
- **Périmètre déployé** : non rejoué, valeur du README.
- **Zone des tubes en configuration E9** : changée dans `pince_tiroir` en mémoire, la nouvelle
  configuration n'a pas été suivie dans `ROBOT` ; les jeux de la zone ne sont donc pas contrôlés.
- **Masses** : aucune pièce pesée, presque aucun matériau dans la CAO ; tout le § 3.12 est SUPPOSÉ.
- **Électronique, câbles, tubes** : rien n'est modélisé, donc rien de mesurable.
- **Calculs de structure** : aucune simulation ; seulement les calculs à la main donnés ici.
- **Géométrie réelle sous les moteurs** (MO-6) : jugé sur les boîtes englobantes (majorant).
- **Pièces du commerce** (moteurs, pompes, vannes, ventouses, écran, interrupteur, jack) : cotes
  génériques ou de vendeurs, non relevées.
- **Course de l'odométrie et des patins** : non rejouée.
- Aucun logiciel n'a été modifié, donc aucune suite de tests lancée.

---

## 7. Ce qui est bien conçu et ne doit pas bouger

- Roues d'odométrie sur l'axe des roues motrices, en glissière verticale : pas de ripage, pas de
  couplage hauteur–lecture.
- Batterie qui sort par une trappe sans déposer le toit, bouton côté trappe.
- Bloc pompes fixe sur le châssis, six circuits indépendants.
- Poussée sur une pile reprise par la butée d'indexage, pas par le palonnier ; butées mécaniques du
  tiroir à 0,5 mm au-delà des limites EEPROM.
- Concept E du Graal (un axe, rien ne dépasse, recalage et périmètre intacts).
- Mât, LiDAR et BAU conformes, BAU encastré dans un puits.
- Fin de course d'ascenseur NF (fil coupé détecté) et lumières de réglage.
- Une seule couleur de filament ; couleur en vinyle.
- Discipline du README : les valeurs y sont mesurées et datées, ce qui a rendu cet audit possible.

---

## 8. Constats qui deviendraient des chantiers de `revue_cao.md`

Proposés, non ajoutés :

1. **Plaque avant commande** : faite ; restent CH-2 (reporté), CH-3 et R4 (fenêtres des patins, à décider avant la commande).
2. **Masse et propulsion** : SW-1, MO-1, MO-2, MO-4, MO-5 (rejoint le chantier 5 « moteurs »).
3. **Ascenseur sûr** : AS-1, AS-2, AS-3, AS-4, AS-6 (et l'ADR-063 à réécrire côté logiciel).
4. **Recalage arrière** : CA-1, CA-2, SW-7.
5. **Électronique dans la CAO** : EL-1 à EL-6, R3 (rejoint le chantier 4 « Raspberry Pi »).
6. **Batterie et alimentation** : AL-1 à AL-5, R1.
7. **Monte-Graal, détails** : GR-1, GR-2, GR-3, EL-4 (rejoint le chantier 3).
8. **Tubes et câbles mobiles** : PO-1, PO-3, EL-2.
9. **Sources de vérité** : EN-1, SW-2, SW-3, SW-4, SW-8, SW-9, MD-1, MD-3 à MD-7.
10. **LiDAR et PAMI** : CA-4, CA-5.
