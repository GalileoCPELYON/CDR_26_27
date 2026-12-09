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
2. [~] Pièces du commerce manquantes : rail MGN7 + chariot MGN7H, SCS0009, roulement 623,
       poulies/courroie GT2 (réutiliser `ascenseur/poulie_bas`, `courroie_moteur` si possible),
       rail MGN12 300 (configuration de `encodeurs/mgn12_rail`), NEMA 17
       (`ascenseur/stepper_st4118m1206a`), STS3215 (`actionneurs/feetech_sts3215`),
       ToF (`capteurs/pololu_3692`).
3. [x] Pièces fabriquées de la tête (alu découpé, inox, PETG).
4. [ ] Pièces fabriquées de la tenaille.
5. [ ] Assemblages `tete_redressement.SLDASM`, `tenaille.SLDASM` (gauche/droite),
       `prehenseur.SLDASM`, avec contraintes de mouvement (glissières, pivots, limites).
6. [ ] Insertion dans `ROBOT` : ancienne pince désactivée, préhenseur contraint sur le châssis.
7. [ ] Contrôles : interférences (positions clés des séquences), hauteur ≤ 350, garde au sol ≥ 3,
       périmètre ≤ 1200 au départ / ≤ 1400 déployé, découpes de l'enveloppe nécessaires.
8. [ ] Nomenclature AliExpress (`achats.md`) : moins cher qui convient, lien, prix, date.
9. [ ] Fichiers de fabrication (DXF alu, STL PETG), README mécanique mis à jour.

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
- **Prochaine action** : `source/parts_tenaille.py` (pièces du commerce neuves + tenaille, voir
  « Tenaille, conception révisée »), puis les assemblages (étape 5).

## Pièges SolidWorks rencontrés

- `AddDimension2` ouvre la boîte « Modifier » et bloque le script : `SetUserPreferenceToggle(10,
  False)` (fait par `fab.app()` ; si un script reste bloqué, l'arrêter puis `py -I source/reset_sw.py`).
- `py -I` n'ajoute pas le dossier du script à `sys.path` : chaque script l'ajoute lui-même.
- Le premier lancement génère le cache pywin32 (`EnsureModule`), un peu long.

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

## Tenaille, conception révisée (à modéliser)

La page dessinait une plaque de came dans un plan vertical : elle peut lever le bras, **pas le
serrer** (le serrage est suivant X). Et un coulisseau entre chariot et bras heurte le chariot dès
que le bras rentre. Retenu :
- **Guidage du bras par 4 cordes à piano Ø1** (X 177/181, Y 101,5/124,5, de Z −23 à +26 par
  rapport au bout du chariot) entre un bloc PETG sur le chariot (`tenaille_coulisseau`,
  X 173–183, Y 100–126, Z −28…−18) et le dos du bras (déplacé à Z 22–30) : souple en X et en Y,
  ≈ 2 N/mm en tout, rappel naturel à l'ouverture ; à 8 mm, ≈ 1300 MPa dans la corde (acier à
  ressort ≈ 2000 MPa) : à vérifier au banc.
- **Galet** 623 d'axe Y sur un bras alu (`tenaille_bras_galet`, au-dessus du galet) ; **rampe de
  serrage** (8 mm sur 20 mm de course) et **rampe de levée** (4 mm, glissement sous le galet) sur un
  bloc PETG fixe `tenaille_rampe`, porté par une barre alu `tenaille_came` X 192–196 tenue à
  l'arrière par `tenaille_patte_came` (X 165–192, Y 135–143, Z −38…−33, au-dessus de la courroie).
- Rail MGN7 de 150 mm (Z −32 à 118), chariot MGN7H dessus à X 173 ; courroie au-dessus du chariot
  (poulies Y 126) ; plus d'équerre avant (elle heurtait le coin plexi avant) ; contre-plaque
  intérieure limitée à Z ≤ 92.
- Côté droit : les pièces planes extrudées suivant X sont reprises telles quelles (translation) ;
  les autres sont tournées de 180° autour de Z avec un décalage en Y (pièces symétriques en Y).

## Problèmes ouverts

- (aucun pour l'instant)
