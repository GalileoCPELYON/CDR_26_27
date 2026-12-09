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
2. [ ] Pièces du commerce manquantes : rail MGN7 + chariot MGN7H, SCS0009, roulement 623,
       poulies/courroie GT2 (réutiliser `ascenseur/poulie_bas`, `courroie_moteur` si possible),
       rail MGN12 300 (configuration de `encodeurs/mgn12_rail`), NEMA 17
       (`ascenseur/stepper_st4118m1206a`), STS3215 (`actionneurs/feetech_sts3215`),
       ToF (`capteurs/pololu_3692`).
3. [ ] Pièces fabriquées de la tête (alu découpé, inox, PETG).
4. [ ] Pièces fabriquées de la tenaille.
5. [ ] Assemblages `tete_redressement.SLDASM`, `tenaille.SLDASM` (gauche/droite),
       `prehenseur.SLDASM`, avec contraintes de mouvement (glissières, pivots, limites).
6. [ ] Insertion dans `ROBOT` : ancienne pince désactivée, préhenseur contraint sur le châssis.
7. [ ] Contrôles : interférences (positions clés des séquences), hauteur ≤ 350, garde au sol ≥ 3,
       périmètre ≤ 1200 au départ / ≤ 1400 déployé, découpes de l'enveloppe nécessaires.
8. [ ] Nomenclature AliExpress (`achats.md`) : moins cher qui convient, lien, prix, date.
9. [ ] Fichiers de fabrication (DXF alu, STL PETG), README mécanique mis à jour.

## Où on en est

- **9 déc. 2026** — étape 1 faite. Prochaine action : étape 2.

## Décisions et écarts

- L'ancien ascenseur (rails MGN9 sur les montants, profilé mobile) est **entièrement remplacé**
  par l'ascenseur central de la tête : sa course (104 mm) ne suffit pas (il faut 50 → 332 mm).
  Le NEMA 17, les poulies et la courroie sont réutilisés (mêmes pièces CAO).

## Problèmes ouverts

- (aucun pour l'instant)
