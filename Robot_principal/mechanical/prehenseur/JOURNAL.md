# Journal — préhenseur mécanique (tenaille + tête de redressement) dans SolidWorks

> **But** (demande du 9 décembre 2026) : sur la branche `cao/prehenseur-mecanique`, remplacer dans
> `ROBOT.SLDASM` la pince à ventouses par le préhenseur mécanique étudié dans
> `mechanical/prehenseur_mecanique/index.html` (page Three.js : géométrie, séquences mur et porte en
> un voyage, contrôles 350 mm / 3 mm / périmètre), **avec toutes les contraintes**, robot prêt à
> fabriquer ; nomenclature avec les pièces **AliExpress les moins chères** qui conviennent.
>
> **Ce journal est la source pour reprendre.** Tout agent qui reprend : lire ce fichier en entier,
> puis `git log --oneline cao/prehenseur-mecanique`, puis la section « Où on en est ». Mettre à jour
> ce fichier **à chaque étape terminée** (et committer sur la branche).

## Règles de travail

- Branche : `cao/prehenseur-mecanique` (partie de `main` au commit `29b4b92`). Ne pas pousser sans
  accord de l'utilisateur. Commits fréquents, un par étape.
- SolidWorks **2026**, piloté en Python par COM (pywin32) : `py -I <script>`.
  Type library : `gencache.EnsureModule('{83A33D31-27C5-11CE-BFD4-00400513BB57}', 0, 34, 0)`.
  Les paramètres de sortie (`Errors`, `Warnings`) se passent en `0` et reviennent dans un tuple.
- Conventions de `mechanical/README.md` : noms en minuscules sans accent, pièces du commerce
  `<fabricant>_<référence>`, modèles de `_templates/`, PETG noir (RGB 28, 28, 30), esquisses
  entièrement contraintes, pas de référence externe hors de `mechanical/`.
- Repère `ROBOT` : **X gauche, Y haut, Z avant**, origine `base_footprint` (au sol, milieu de
  l'axe des roues). Repère de la page Three.js : x avant, y gauche, z haut ⇒
  `X_sw = y`, `Y_sw = z`, `Z_sw = x` (mêmes mm).
- Ne rien effacer dans `ROBOT` : l'ancienne pince est **désactivée** (supprimée au sens SolidWorks).

## Fichiers

| Chemin (`Robot_principal/mechanical/`) | Rôle |
|---|---|
| `prehenseur_mecanique/` | étude : page Three.js `index.html`, GLB du robot épuré, `cad_to_glb.py` |
| `prehenseur/JOURNAL.md` | ce journal |
| `prehenseur/source/inspect_robot.py` | inventaire de `ROBOT` (composants, état, boîtes) |
| `prehenseur/source/*.py` | scripts de génération des pièces et assemblages (à venir) |
| `prehenseur/*.SLDPRT, *.SLDASM` | pièces et assemblages du préhenseur (à venir) |
| `prehenseur/achats.md` | nomenclature et liens AliExpress (à venir) |

## État de `ROBOT` relevé (9 décembre 2026, `inspect_robot.py`)

Composants de premier niveau (boîtes en mm, repère ROBOT, `supp=0` = désactivé, `2` = actif) :

| Composant | État | Boîte X / Y / Z |
|---|---|---|
| `chassis-2` | actif, fixe | X ±165, Y 0,4–337,5, Z −113–110,7 |
| `enveloppe-4` | actif, fixe | X ±165,1, Y 7,5–430, Z −109,4–110,8 |
| `moteur-1`, `moteur-2` | actifs | X ±17–100,7, Y −14–87, Z ±55 |
| `encodeur-8`, `-9` | actifs | X ±105,5–164,5, Y 0–93, Z −74–74 |
| `appuis_billes_avant-1` | actif | X ±154, Y 0,5–48, Z 83,5–106,5 |
| `alimentation_einhell-1` | actif | X 28,5–149,5, Y 128–335, Z −86–88 |
| `monte_graal-1` | actif | X −32–85, Y 0–326,5, Z −105–−40 |
| `ascenseur_module_ventouse-1` | actif → **à désactiver** | X −130–122, Y −41–376, Z −151–231 |
| `pompes_pince-1` | actif → **à désactiver** (plus de pompes) | X −140–−79, Y 120–268, Z −84–81 |
| `profile_2020-1` (traverse du bloc pompes) | actif → **à désactiver** | X −130–−110, Y 100–120, Z −86–88 |
| `ascenseur_graal-1`, `alimentation-1` | déjà désactivés | — |

Montants avant 2020 : X ±110 à ±130, Z 87,67–107,67 (rails MGN9 de l'ancien ascenseur sur leurs
faces intérieures X ±110). Face avant de l'enveloppe : Z 110,8.

## Conception à reproduire (résumé de la page, repère ROBOT)

**Tête de redressement** (centrale, X 0) :
- cloison alu 4 mm Z 57–61, X ±55, Y 8–336 ; rail MGN12 300 mm Z 61–69, Y 14–334 ;
  NEMA 17 en haut (Y 292–334), poulies GT2 Y 313 et 28, courroie ouverte ; fin de course bas.
- chariot MGN12H + platine alu 4 mm Z 76–80 ; servo de roulis STS3215 Z 80–111, axe suivant Z ;
  axe de roulis à la hauteur `Lz` (50 à 332 mm du sol).
- groupe roulis (axe Z, origine Z 112) : flasque alu 4 mm (Z 112–116, X ±24, Y Lz−14…Lz+10),
  patin EVA 4 mm (Z 116–120) = face de prise à **Z 120** ; 2 micro-servos SCS0009 derrière le
  flasque, **sous le plan du pont** ; 2 ToF VL53L4CD (hauteur, distance).
- pont inox 2 mm (charnière Z 116, Y Lz+10), 115 mm de long ; doigt alu 3 mm au bout (Z 233),
  articulé, patin EVA ; ouvert 90–100°, serré 0°.
**Tenaille** (×2, symétriques, sur les flancs) :
- rail MGN7 X ±165,5–170,3, Y 106,5–113,5, Z −40–118 ; contre-plaque PETG à l'intérieur du flanc ;
  équerre avant ; servo STS3215 dans la caisse (Z −75–−40, X ±128–152, Y 96–128), courroie GT2.
- chariot MGN7H ; came alu 4 mm : serrage 8 mm puis levée 4 mm en fin de course (chariot Z 98→118) ;
  bras = dos alu 10 × 6 + mâchoires alu 2,5 mm (basse Y 10–98, haute Y 128–326), patins EVA 9 mm
  (un par pierre : Y 16–94, 134–206, 236–318).

Valeurs, contrôles et séquences : `prehenseur_mecanique/index.html` (tableaux DIMS, BOM, HYP).

## Plan

1. [x] Branche, journal, inventaire de `ROBOT`.
2. [x] Pièces du commerce : neuves dans `commerce/` (`parts_commerce.py`) ; réutilisées :
       `ascenseur/poulie_bas` (poulies GT2), `encodeurs/mgn12_rail` (configuration « 300 mm »),
       `encodeurs/mgn12h_chariot`, `ascenseur/stepper_st4118m1206a`, `actionneurs/feetech_sts3215`,
       `capteurs/pololu_3692`.
3. [x] Pièces fabriquées de la tête (alu découpé, inox, PETG).
4. [x] Pièces fabriquées de la tenaille (`parts_tenaille.py`).
5. [x] Assemblages (`source/assemble.py`) : `tete_fixe`, `tete_chariot`, `tete_roulis`,
       `tete_pont`, `tete_doigt`, `tenaille_<côté>_fixe`, `tenaille_<côté>_chariot`,
       `tenaille_<côté>_bras`, et `prehenseur.SLDASM` (42 contraintes, glissières, pivots, limites).
6. [x] Insertion dans `ROBOT` (`source/robot_insert.py`) : ancienne pince désactivée (pas supprimée),
       préhenseur contraint par ses 3 plans, **flexible** (ses mouvements se manipulent dans ROBOT).
7. [x] Contrôles : interférences (positions clés des séquences), hauteur ≤ 350, garde au sol ≥ 3,
       périmètre ≤ 1200 au départ / ≤ 1400 déployé, découpes de l'enveloppe nécessaires.
8. [x] Nomenclature AliExpress (`achats.md`) : moins cher qui convient, lien, prix, date.
9. [x] Fichiers de fabrication (DXF alu, STL PETG), README mécanique mis à jour.
10. [x] Revue « tout dessiné, tout montable, robot joli » : tringleries des micro-servos et
        palonniers dessinés, vis et accès revus, perçages faits dans le châssis et l'enveloppe,
        apparence PETG du README, contrôles repris (préhenseur rigide), rendus.

## Où on en est

- **9 déc. 2026** — étape 1 faite (commit `f043e6e`).
- **9 déc. 2026** — outillage : `source/swlib.py` (accès SolidWorks), `source/fab.py` (pièce dans le
  repère ROBOT : prismes esquissés à mi-épaisseur, extrusion « plan milieu », esquisses entièrement
  cotées par `alimentation/source/swpart.py`, contrôle du volume et d'un seul corps),
  `source/geo.py` (**toutes les cotes**, source unique), `source/reset_sw.py` (ferme les pièces
  neuves non enregistrées, coupe la boîte « Modifier »).
- **9 déc. 2026** — étape 3 (tête) : `source/parts_tete.py` a produit les 13 pièces de la tête
  dans `prehenseur/` : `tete_cloison`, `tete_pied`, `tete_cale_montant`, `tete_platine`,
  `tete_bride_courroie`, `courroie_tete`, `tete_flasque`, `tete_patin`, `tete_oreille_pont`,
  `tete_berceau_microservo`, `tete_pont`, `tete_doigt`, `tete_patin_doigt` (boîtes vérifiées).
  Relancer une pièce : `py -I source/parts_tete.py <fonction>` (ex. `pont`).
- **9 déc. 2026** — `source/parts_commerce.py` : `commerce/mgn7_rail`, `mgn7h_chariot`,
  `feetech_sts3032` (aussi pour les 2 micro-servos de la tête, au lieu du SCS0009 trop faible),
  `n20_moteur_codeur`, axes `axe_d3_l40`, `axe_d3_l8`, `axe_pont`, `axe_doigt`.
  `source/parts_tenaille.py` : `tenaille_biellette`, `courroie_tenaille`, et par côté
  `tenaille_base_*`, `tenaille_chape_*`, `tenaille_machoire_*`, `tenaille_patin_*`.
- **9 déc. 2026** — étape 5 : `source/swasm.py` (classe `Asm` : insertion, plans, axes, contraintes
  qui essaient chaque alignement et refusent celle qui déplace une pièce), `source/assemble.py`
  (`py -I source/assemble.py [noms]`, sous-assemblages puis `prehenseur`), `source/boxes.py`
  (boîtes des composants), `source/pose.py` (contraintes, essai de poses).
- **9 déc. 2026** — étape 6 : `py -I source/robot_insert.py` (ré-exécutable). Désactivés :
  `ascenseur_module_ventouse-1`, `pompes_pince-1`, `profile_2020-1` (l'ancien `ascenseur_graal-1`
  l'était déjà). Préhenseur `prehenseur-1` à l'origine (base_footprint).
- **9 déc. 2026** — étape 7 : `py -I source/checks.py [pose]` (une pose ≈ 1 à 2 min, rien
  d'enregistré, ROBOT rouvert depuis le disque à chaque pose). Corrigé grâce à lui : N20 derrière
  la batterie et entre flanc et montant 2020 (réducteur court, poulie arrière à Z −92), NEMA 17 sur
  entretoises de 9 mm (arbre suivant +Z, face à Z 48), alésages Ø3,2 des charnières du pont et du
  doigt, dégagement Ø8 dans la platine pour le bossage arrière du STS3215.
  Résultat (7 poses : départ, prise d'un mur serré au bout de la course, tête en haut, roulis ±90°
  et 180°, tête en bas pont à plat et doigt ouvert) : **aucune interférence** avec ROBOT, sommet
  ≤ 346,9 (tête en haut), garde au sol 7,7, périmètre ≤ 1151 au départ et ≤ 1378 déployé
  (majorants : enveloppe convexe des boîtes des pièces). Les contraintes d'essai se posent dans le
  préhenseur ouvert en mémoire, que ROBOT reprend (flexible) ; ordre : serrage, course, pont,
  doigt, hauteur, roulis.
- **9 déc. 2026** — étape 8 : `achats.md` (AliExpress bloqué dans le navigateur du poste : liens et
  prix relevés par recherche web, à vérifier avant commande).
- **9 déc. 2026** — étape 9 : `py -I source/export_fab.py` → `fab/stl` (10 pièces PETG),
  `fab/dxf` (5 plaques alu 4 mm, en mm), `fab/step` (+ pont inox plié et doigt usiné) ;
  README mécanique (tableau des dossiers et « Fabrication »).
- **9 déc. 2026** — étape 10 (revue) :
  - **Pièces ajoutées** : `commerce/palonnier_sts3032` (palonnier fourni avec le servo, bras
    r 13,5, trous à r 6 et r 12) ; `tete_levier_pont` (vissé sous le pont par 2 M2 fraisées),
    `tete_bielle_pont` (entraxe 23,3) : parallélogramme palonnier du micro-servo (r 12, 258°) →
    bielle → levier ; `tete_support_servo_doigt` : le STS3032 du doigt est sur le pont, coaxial à
    la charnière du doigt ; `tete_doigt` devient un **crochet PETG** (palonnier dans une poche,
    vissé par −X, axe Ø3 × 12 chassé dans le doigt, libre dans la patte du pont) ;
    `tenaille_biellette_motrice` (2 trous M2 pour le palonnier vissé dessous).
  - **Pièces revues** : un seul micro-servo et un seul berceau sur la tête (le second servait la
    tringle du doigt, remplacée) ; berceau = cadre qui tient le servo par ses oreilles, vissé
    derrière le flasque par 2 M2 ; pont à une seule patte (−X) ; servo de tenaille **inséré par
    dessous**, vissé dans les semelles par dessous, passage du palonnier dans la barre ;
    **axes Ø3 chassés** (trou Ø2,9) côté fixe, libres (Ø3,1–3,2) côté mobile : plus de circlips.
  - **Défauts trouvés par les contrôles et corrigés** : `tete_patin` prenait l'épaisseur des patins
    de tenaille (même nom de constante `PAD_Z1`, 15,9 mm au lieu de 4 : renommé `GRIP`) ; poulies
    de tenaille dans le flanc de 1 mm (`PULLEY_X` 168,5 → 170,5) ; tête en haut (L > 325) dans le
    toit : **fente de 128 mm** à l'avant du toit (`percages.py toit`).
  - **Perçages** (`source/percages.py`, reportés dans les DXF) : 2 × Ø3,3 dans `chassis_base`
    (pied de la tête) ; dans chaque flanc 9 × Ø2,4 (rail MGN7), Ø3,4 (poulie folle), Ø5 + 2 × Ø1,8
    (N20) ; coins avant : vis de la poulie et du rail dans la lèvre ; coins arrière : encoche pour
    la face du N20 ; toit : fente de la tête. Mêmes trous ajoutés à `enveloppe/source/enveloppe.py`
    (**non exécuté** : CadQuery absent du poste) ; STL des 4 coins régénérés depuis SolidWorks.
  - **Apparence** : les 15 pièces PETG ont la règle du README (`white-pw-mt11050.p2m` teinté
    28, 28, 30) ; `fab.textured()` l'applique à chaque reconstruction.
  - **Contrôles** (7 poses, préhenseur rendu rigide dans ROBOT le temps du contrôle) : **aucune
    interférence**, y compris avec l'enveloppe (17 ajustements serrés d'axes, voulus, comptés à
    part) ; sommet 349,6 (STS3032 du doigt, tête en haut), garde au sol 7,7 ; périmètre ≤ 1152 au
    départ, ≤ 1384 déployé.
  - **Fabrication** réexportée (15 STL PETG, 5 DXF + STEP alu, STEP du pont) ; `rendu_robot.jpg`
    (départ, prise d'un mur, tête en haut).
- **Toutes les étapes du plan sont faites.** Suite : voir « Problèmes ouverts ».

## Pièges SolidWorks rencontrés

- `AddDimension2` ouvre la boîte « Modifier » et bloque le script : `SetUserPreferenceToggle(10,
  False)` (fait par `fab.app()` ; si un script reste bloqué, l'arrêter puis `py -I source/reset_sw.py`).
- `py -I` n'ajoute pas le dossier du script à `sys.path` : chaque script l'ajoute lui-même.
- Le premier lancement génère le cache pywin32 (`EnsureModule`), un peu long.
- `FeatureByName` est sur IAssemblyDoc/IPartDoc ; `InsertRefPlane` ne rend pas un IFeature :
  repérer le nouveau plan par différence des noms (`Asm.names`), jamais par position dans l'arbre.
- Deux axes : contrainte COINCIDENT (CONCENTRIC refusée). Les limites d'angle sont **signées** :
  plan médian + limites ±, sinon la pièce part du mauvais côté.
- Une contrainte posée au bord exact d'une limite est insoluble (erreur 46/47) : viser 0,05 dedans.
- Dans ROBOT, une contrainte entre deux pièces du même sous-assemblage est refusée : rapporter les
  poses d'essai aux plans de ROBOT ; poser les tenailles avant la tête.
- `SaveAs3` échoue (err 1) si le document cible est encore chargé : `reset_sw.py` ferme tout le
  préhenseur ; `CompConfigProperties6(2, 1, …)` rend un sous-assemblage flexible.
- **Flexible, ROBOT ne reprend pas un serrage des tenailles** : aucune erreur, les pièces restent où
  elles étaient (contrôles faussement verts). `checks.py` rend le préhenseur **rigide** le temps du
  contrôle (`CompConfigProperties4(2, 0, …)`, rien n'est enregistré) : ROBOT reprend alors la pose
  résolue dans le préhenseur ouvert.
- Apparence : `CreateRenderMaterial` + `PrimaryColor` donne une texture **blanche** tant que
  `ColorForm` n'est pas mis à 2 ; ancienne apparence retirée par `GetMaterialIds` puis
  `DeleteDisplayStateSpecificRenderMaterial`.
- Après une longue série de contrôles, un export peut produire des STL de composants d'assemblage
  (« pièce - composant.STL ») ou échouer : `sw.CloseAllDocuments(True)` avant d'exporter. SolidWorks
  peut aussi se fermer seul : le relancer, `GetActiveObject` ne le démarre pas.
- Pièces de l'enveloppe : les flancs sont dans un repère propre (x = ∓Z, y = Y, épaisseur en z) ;
  les coins sont des imports multi-corps translatés (pièce = ROBOT − (±155 ; 7,5 ; 100,7 ou −99,3)) :
  une coupe y doit garder le nombre de corps (`percages.cut_multi`).

## Décisions et écarts par rapport à la page Three.js

- L'ancien ascenseur est **entièrement remplacé** par l'ascenseur central de la tête (course
  utile 90 → 334 mm d'axe ; l'ancien n'a que 104 mm).
- **Bloc batterie** (X 28,5 à 149,5, Z ≤ 50, Y ≥ 128) : la tête passe devant (cloison à Z 57).
  Le **NEMA 17 passe à droite** (axe X −29, Y 314, derrière la cloison), poulie folle en bas
  (Y 20) ; courroie dans le plan Z 62–68, brins à X −22 et −36 ; bride sur la platine.
- Cloison en T : fût X ±55, bande haute X ±128 (Y 296–336) vissée par 2 cales PETG
  (`tete_cale_montant`, X 110–128, Z 61–87,67) sur la face arrière des montants avant ;
  `tete_pied` sur la plaque (2 trous M4 à tarauder dans `chassis_base`, à faire).
- Chaîne de la tête recotée sur les vraies pièces : chariot MGN12H dessus à Z 74,07, platine
  74,07–78,07, STS3215 dos sur la platine, **palonnier à Z 115,87**, flasque 115,87–119,87,
  patin → **face de prise à Z 123,87** (120 dans la page : +3,9 mm, périmètre ≈ +8 mm).
- **Micro-servos** : dans la page ils heurtaient le corps du servo de roulis à −90° (rayon
  37,2 mm) ; ils sont à X 41–66 (rayon ≥ 41), axe vers l'extérieur, sur des berceaux PETG ; le
  second = le premier tourné de 180° autour de l'axe de roulis (au-dessus du plan du pont, mais
  derrière le flasque, jamais au-dessus d'une pierre). **Révisé à l'étape 10** : un seul
  micro-servo (le pont, par parallélogramme palonnier–bielle–levier) ; le servo du doigt est porté
  par le pont, coaxial à la charnière du doigt (plus de tringle).
- Pont : charnière Ø5 à (Y L+9, Z 122,87), oreilles PETG X ±17–21 ; patin de tête X ±15,
  Y L−12…L+6 (dégage la charnière) ; pont jusqu'à Z 234,37, pattes du doigt X ±10,5–12,5 ;
  doigt X ±10, axe (Y L+9,5, Z 238,37), ouvert il reste au-dessus du plan de contact.
- Pièces mobiles modélisées à L_REF = 200 (axe de roulis), pont à plat, doigt fermé.

## Tenaille, conception révisée (servo par bras, choisie par l'équipe le 9 déc. 2026)

La tenaille de la page Three.js ne tenait pas : came et galet à l'extérieur du bras (X ≈ 190–194,
**périmètre de départ > 1200 mm**), came fixe impossible à tenir sans couper le passage du bras, et
bras poussé en un seul point à l'arrière, donc qui pivote au lieu de serrer à plat. Retenu :
- Rail MGN7 sur le flanc (X 165–169,8, Y 106,5–113,5, Z −47…118 : 165 mm depuis l'ajout du fin de
  course, 150 mm avant), chariot MGN7H ;
  courroie GT2 au-dessus du chariot (poulies Y 127,5 : N20 à codeur à Z −92 dans la caisse,
  poulie folle à Z 96 sur une vis M3 dans le flanc) ; bride de courroie dans `tenaille_base`.
- `tenaille_base` (PETG) vissée sur le chariot : chape fixe des pivots A, montant, barre basse,
  appuis du servo, bride de courroie.
- **Deux biellettes parallèles** (`tenaille_biellette`, PETG, entraxe 28 mm suivant Z, pivots
  verticaux A à Z −22 et B à Z 6, X 176 et 186, axes Ø3) : la mâchoire **translate** de 8 mm
  (16,6°) en restant parallèle. La biellette X 176 est montée sur la cannelure d'un **Feetech
  STS3032** (4,5 kg·cm, bus TTL) logé sous la base : serrage ≈ 15 N, prise détectée par la
  position et la charge lues sur le bus.
- `tenaille_chape` (PETG) relie les pivots B à `tenaille_machoire` (alu 4, X 176,5–180,5,
  Y 10–326, Z 14–108) ; trois `tenaille_patin` EVA 9 mm (Y 20–90, 136–206, 240–310, chanfreins).
- **Plus de levée de 4 mm** : la pile reste posée et glisse légèrement (≈ 2 N de frottement).
- Largeur au départ : mâchoire à X 180,5 sur toute sa longueur, chape/base/biellette folle jusqu'à
  X 190 sur 60 mm seulement : périmètre à vérifier dans la CAO (étape 7).
- Une version de chaque pièce fabriquée par côté (`_gauche`, `_droite`, symétrie X → −X par
  `parts_tenaille.py`) ; biellette, courroie, servo, rail, chariot, N20 et poulies : même pièce,
  placée par transformation.
- **Position de la tenaille** (ajouté le 9 déc. 2026) : le codeur du N20 ne mesure qu'un
  déplacement ; un **microswitch à galet** par tenaille (`capteurs/microswitch`, le modèle de
  l'ascenseur, dans `tenaille_*_fixe`) donne le zéro. Corps vissé contre le flanc sous le rail
  (2 × M2 traversants, X 165–171,2, Y 76–98,5, Z −67,8…−52,2), galet à Y 96 ; la **came** de
  `tenaille_base` (X 166–170,5, Y 78–100, sous le rail) appuie dessus en reculant : galet touché à
  xc = +1, enfoncé de 2 mm à XC_MIN (départ). Au-delà, la came bute sur le corps (xc ≈ −5,2) :
  le rail est allongé de 15 mm vers l'arrière (165 mm, 11 trous au pas de 15) pour que le chariot
  reste dessus. Fils par un Ø6 du flanc (Y 86, Z −73,4). Câblage NF, comme l'ascenseur (ADR-069).
  Référencement : reculer lentement jusqu'au déclic, prendre ce point pour zéro du codeur, puis
  tout en position codeur ; blocage = codeur immobile sous commande (le N20 ne pousse qu'environ
  8 N sur la courroie : la came peut buter sans rien casser).
  **Capot** `tenaille_capot_*` (PETG, X 165–173,6, Y 74–98,4, Z −79…−52,2, coins arrondis r 2) :
  cache le corps, les cosses et le trou des fils, ouvert côté flanc et vers l'avant (levier, galet,
  came), affleure le dessus du corps (butée commune), tenu par les 2 M2 du microswitch (M2 × 16).
  Came prolongée sur toute la hauteur du montant (Z −47…−29) et chanfreinée 3 mm en bas.
  Contrôles (7 poses) : toujours **aucune interférence** ; au départ et aux poses à XC_MIN, le galet
  et le bout du levier (rigides dans le modèle) entrent dans la came : comptés comme voulus.

## Banc Gazebo (10 déc. 2026)

`software/description/prehenseur_bench` : ROBOT extrait par sw2robot. L'arbre cinématique de la
tête et des tenailles est posé depuis `geo.py` et joué dans Gazebo (conteneur `galileo-ci`). Les
scénarios sont la prise d'un mur et le pilier de porte. Détail et commandes dans son README.
- Prise du mur conforme : les biellettes calent sur la pile à 15,5° (course de 8 mm à 16,6°).
- **La pierre du bas n'est poussée par rien** : à L = 200, la tête ne touche que S2 et S3, et il
  y a 13 mm de vide jusqu'au châssis (Z 110,7). En transport, S1 recule et le haut de la pile
  bascule. Deux **butées fixes** à la face de prise (|X| 40–150, Y 20–90) le règlent dans le banc.
  Elles restent à dessiner.
- **Doigt ouvert sous le plan de contact** : pont à plat, doigt à 100°, il descend 8 mm sous L + 8
  et son moyeu 3 mm, quel que soit l'angle (axe à FAR + 10,5 ; la note de l'étape 10 ne tient
  plus). Séquence retenue : approche la tête 12 mm plus haut, arrêt au contact sans appui, serrage,
  puis descente sur S3. Ainsi, S3 est prise, levée et suit le robot.
- Quart de tour chargé et roulis de la pierre dans la tête : non jugeables dans DART (un point de
  contact par patin, pas de frottement de torsion ; la pile décroche même sur une table sans
  frottement). À essayer sur des pierres en carton.

## Séquences de la page 3D dans Gazebo, tolérance à l'arrivée (10 déc. 2026)

Le banc rejoue le mur et la porte en un voyage de `prehenseur_mecanique/index.html`. Les pierres
prises y sont soudées par une liaison détachable, seulement si la prise mesurée est valide. Le
détail et les commandes sont dans le README du banc.
- **Pile à sa place, les deux passent.** Mur posé à 2 mm de la cible en 15,4 s. Porte en 41,8 s :
  piliers debout, écart de 50,0 mm, linteau à plat à 375 mm.
- **Le doigt ouvert sous le plan de contact coûte trois écarts à la page :**
  - approche de la tête 12 mm plus haut ;
  - au départ d'un pilier, recul de 6 mm puis pivot de 3°, sinon le doigt traîne le pilier
    (77 mm au banc) ;
  - tête montée de 5 mm à l'approche du mur, sinon le doigt pousse S3 de 8 mm.
- **Un écart de séquence :** monter le linteau avant de pivoter vers la porte. Pivoter en montant
  renverse le pilier A dès que la pile a été prise à 2° de travers.
- **Garde du linteau au-dessus des piliers : 4 mm.** Ce n'est que 2 mm de plus à L_MAX, où le
  doigt touche les 350 mm des actionneurs.
- **Tolérance mesurée à l'arrivée sur la pile :**
  - ±5 mm de côté (les mâchoires n'ont que 7,5 mm de jeu par côté) ;
  - ±2° de lacet (rien ne remet la pile d'équerre) ;
  - en distance, de 0 à +5 mm pour la porte ; pour le mur, de −10 à +10 mm avec les butées, de 0
    à +10 mm sans.

  C'est trop juste pour une arrivée à l'odométrie seule.
- **Porte plus rapide (`porte_rapide`) : 35,9 s au lieu de 40,9.** Ce sont les mêmes gestes et
  les mêmes vitesses, mais menés ensemble quand ils ne se gênent pas :
  - chaque pilier se dresse pendant que le robot pivote ;
  - le linteau se retourne pendant le trajet face à la porte ;
  - la tête descend sur S3 pendant le serrage de la tenaille.

  La tolérance d'arrivée ne change pas. Il reste environ 10,6 s de temps morts entre les 23
  mouvements de la base (valeurs de la page), à mesurer sur le vrai robot. En match, la
  préparation de la pince (1,5 s) se fait pendant le trajet vers la carrière.

## Problèmes ouverts

- **Capture latérale de ±5 mm et de ±2° seulement** (banc du 10 déc.) : chanfreiner l'entrée des
  mâchoires ou les ouvrir davantage ; prévoir une face d'appui large qui remette la pile
  d'équerre ; arrêter l'approche sur la pile (ToF ou contact), indispensable pour la porte.
- **Axe du doigt trop bas** : ouvert, le doigt reste 8 mm sous le plan de contact. Le monter
  d'environ 10 mm, ou l'ouvrir davantage, supprime trois contournements de séquence.

- **Alimentation des servos** : les STS3032 (6 V au plus) et les ST3215 (12 V) partagent la ligne
  de données mais pas l'alimentation : abaisseur 12 → 6 V prévu dans `achats.md`, à câbler.
- **Serrage interdit tant que la tenaille est rentrée** (xc < ≈ 95 mm) : la mâchoire serrerait sur
  le flanc plexi. À verrouiller dans le HAL comme les verrous de la pince (ADR-068).
- **Mâchoire gauche devant l'écran et la trappe batterie au départ** (mâchoire Z 14–54 sur le
  flanc) : prévoir une **position de service** (tenaille sortie, xc ≈ 60) commandée depuis l'écran
  ou le HAL ; elle ne peut pas être la position de départ (périmètre).
- **Palonniers** : ceux livrés avec les STS3032 (cannelure) sont modélisés et percés à r 6 / r 12 ;
  les garder, ne pas les remplacer par des palonniers génériques.
- **Ordre de montage de la tenaille** : visser le palonnier sous la biellette motrice (2 M2 × 35
  par le dessus) avant de la mettre en place, puis glisser biellette et palonnier par l'avant dans la
  fente de la barre, enfin le servo par dessous.
- **Poulie arrière de tenaille** : décalée de 2 mm vers l'extérieur (X 166–175), l'arbre du N20 n'y
  entre plus que d'environ 6 mm sur 9 : vis de pression côté flanc, à vérifier à réception.
- **Tenailles côté logiciel** : la carte actionneurs (G0B1) doit piloter les deux N20 (pont en H,
  PWM), lire leurs codeurs (deux timers en mode codeur, 4 broches) et les deux fins de course ;
  ni le catalogue CAN, ni le firmware, ni le HAL ne les portent encore. Zéro réglé par le déclic,
  décalage déclic → XC_MIN à mesurer une fois sur le robot.
- **`enveloppe.py` non exécuté** : les perçages et la fente du toit y sont reportés mais la source
  CadQuery n'a pas pu tourner sur ce poste ; les pièces SolidWorks, DXF et STL sont à jour.
- **À vérifier au banc** : lacet et raideur de la mâchoire (biellettes PETG), effort de serrage réel
  (≈ 15 N calculé), glissement de la pile sans levée.
- **Logiciel non suivi** : `robot.yaml`, l'URDF, le HAL et le catalogue CAN décrivent toujours la
  pince à ventouses ; passer à ce préhenseur demande une ADR (actionneurs, verrous, séquences).
- Le N20 retenu doit tenir en 31 mm (réducteur court) : à mesurer à réception.
- **Butées de la pierre du bas** (banc Gazebo) : à dessiner sur le châssis à la face de prise.
- **Pile qui flotte entre les tenailles** : les deux servos poussent à leur calage, donc un effort
  latéral la déplace. Mesurer le frottement interne du STS3032 ; sinon, consigne au contact
  mesuré + 1° au lieu de 22°.
- **ROBOT.SLDASM s'ouvre avec l'avertissement 32** (reconstruction demandée) malgré trois cycles
  reconstruire + enregistrer ; aucune erreur, toutes les références trouvées.
