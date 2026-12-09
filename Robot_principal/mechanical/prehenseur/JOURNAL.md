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
  derrière le flasque, jamais au-dessus d'une pierre). Biellettes et tringle **pas encore dessinées**.
- Pont : charnière Ø5 à (Y L+9, Z 122,87), oreilles PETG X ±17–21 ; patin de tête X ±15,
  Y L−12…L+6 (dégage la charnière) ; pont jusqu'à Z 234,37, pattes du doigt X ±10,5–12,5 ;
  doigt X ±10, axe (Y L+9,5, Z 238,37), ouvert il reste au-dessus du plan de contact.
- Pièces mobiles modélisées à L_REF = 200 (axe de roulis), pont à plat, doigt fermé.

## Tenaille, conception révisée (servo par bras, choisie par l'équipe le 9 déc. 2026)

La tenaille de la page Three.js ne tenait pas : came et galet à l'extérieur du bras (X ≈ 190–194,
**périmètre de départ > 1200 mm**), came fixe impossible à tenir sans couper le passage du bras, et
bras poussé en un seul point à l'arrière, donc qui pivote au lieu de serrer à plat. Retenu :
- Rail MGN7 150 mm sur le flanc (X 165–169,8, Y 106,5–113,5, Z −32…118), chariot MGN7H ;
  courroie GT2 au-dessus du chariot (poulies Y 127,5 : N20 à codeur à Z −80 dans la caisse,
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

## Problèmes ouverts

- **Alimentation des servos** : les STS3032 (6 V au plus) et les ST3215 (12 V) partagent la ligne
  de données mais pas l'alimentation : abaisseur 12 → 6 V prévu dans `achats.md`, à câbler.
- **Serrage interdit tant que la tenaille est rentrée** (xc < ≈ 95 mm) : la mâchoire serrerait sur
  le flanc plexi. À verrouiller dans le HAL comme les verrous de la pince (ADR-068).
- **Tringlerie des micro-servos** (pont, doigt) non dessinée : palonniers, biellettes, tringle.
- **Perçages à faire** : 2 × M4 dans `chassis_base` pour `tete_pied` ; dans les flancs plexi :
  fixations du N20 (M1,6), axe M3 de la poulie folle, rail MGN7 (M2). `chassis/dxf` et
  `enveloppe/dxf` ne sont pas encore mis à jour.
- **À vérifier au banc** : lacet et raideur de la mâchoire (biellettes PETG), effort de serrage réel
  (≈ 15 N calculé), glissement de la pile sans levée.
- **Logiciel non suivi** : `robot.yaml`, l'URDF, le HAL et le catalogue CAN décrivent toujours la
  pince à ventouses ; passer à ce préhenseur demande une ADR (actionneurs, verrous, séquences).
- Le N20 retenu doit tenir en 31 mm (réducteur court) : à mesurer à réception.
