# Pince à tiroir : cahier des charges CAO

Spécification pour concevoir dans SolidWorks la pince qui construit la **porte en un seul
voyage** : une seule carrière, une seule visite de la zone de mur. Ce document dit **quoi**
dessiner, **où**, avec **quelles cotes**, et **comment prouver** que c'est juste. Il ne
remplace pas `README.md` : lire d'abord ses sections *Conventions*, *Repère du robot*,
*Pince ventouses v2*, *Mouvements et contrôles* et *Transmission de l'ascenseur*.

Statut : **dessinée** (novembre 2026), non validée au banc. Elle remplace la porte en deux
voyages (`README.md`, « Porte en deux voyages » ; ADR-072 côté logiciel). Rendu 3D et
séquence animée : page « Pince à tiroir Galileo » (artifact claude.ai de l'équipe). La CAO
réelle et le rapport de contrôle sont dans `README.md`, section « Pince à tiroir ».

### Écarts retenus par rapport à ce cahier des charges

Le dessin s'écarte des exigences ci-dessous ; chaque écart est justifié dans `README.md`.
Les valeurs des tableaux suivants restent celles de la proposition d'origine.

| Exigence | Ici | Retenu |
|---|---|---|
| D1, D3 | 2 rails MGN12 fixes, \|X\| ≤ 36 | **1 rail MGN12 mobile** de 200 mm à X 66–78, 1 patin MGN12H fixe (la courroie du Graal ne laisse que 172 mm derrière la plaque dans l'axe) |
| D1, R3 | course 150 mm | **course 140 mm** (périmètre pendant la rotation) |
| P1 | plaque 244 × 208, ventouses à X ±100, coins R35 | plaque **204 × 136** (y −120 à +16 autour de l'axe), ventouses à **X ±85**, **coins R20** : avec R35 le lamage des ventouses du bas sortait du contour ; la plaque ne monte qu'à 102 mm au-dessus de l'axe, R1 ne dépend plus des coins |
| P5 | rien de ce qui tourne derrière Z 123 | tenu par la structure ; les raccords coudés (comme sur la plaque actuelle) et les tubes descendent à Z 120, mais seulement à moins de 89 mm au-dessus de l'axe : 8 mm sous S3 pendant toute la rotation |
| P6 | *Enregistrer sous* depuis `ventouse_ascenseur_structure` | plaque **redessinée** : les 20 esquisses de la source n'ont aucune cote |
| T3 | montants à X ±95 à ±105 | **X −80** (rainure du profilé) et **X +91,5** (sur la semelle du berceau, serré par sa vis M5) : le profilé s'arrête à X ±90, ses bouts sont pris dans les soutiens, la semelle du berceau occupe le dessus jusqu'à X 97 et les chariots MGN9 commencent à \|X\| 100,3 |
| D5 | pignon module 1, 60 dents | **module 1,5, 40 dents** (Ø primitif 60) : 140 mm en 267,4° |
| D6 | butées à s = 0 et 150 | rentré : la plaque basse sur la butée d'indexage à s = −0,5 (secours : chariot sur la paroi du berceau à s = −3,5) ; sorti : talon du chariot sur le poteau du berceau à s = 140,5 ; limites EEPROM à s = 0 et 140 |

## 1. Principe

Les trois pierres d'une carrière sont prises ensemble, comme aujourd'hui. La pince est
coupée en deux :

- **la tête du linteau**, un bandeau **fixe** sur le chariot de l'ascenseur, porte la
  rangée haute (2 ventouses) et tient la pierre du haut (S3) ;
- **la plaque basse**, sur l'AX-12 actuel, porte les rangées basse et milieu (4 ventouses)
  et tient la paire (S1, S2). L'AX-12 et la plaque basse sont montés sur un **tiroir** qui
  avance de 150 mm.

Devant la zone de mur : le tiroir sort la paire de dessous S3, hors de son plan. La plaque
basse dresse la paire en deux piliers et l'ascenseur les pose au sol. Le tiroir rentre, le
robot avance de 146 mm et l'ascenseur pose S3 sur les piliers.

Pourquoi un tiroir : la paire (320 × 220 mm) balaie en tournant un disque de 388 mm de
diamètre. S3, tenue par des ventouses qui ne dépassent jamais 350 mm, a son pied à 324 mm
au plus. La paire ne peut donc pas tourner sous S3 : il faut l'écarter de son plan. Les
autres solutions (tourner les trois pierres, un second ascenseur, écarter S3 sur le côté
ou vers l'arrière) sont impossibles ; les calculs sont dans la page de rendu.

## 2. Repère, variables et pierres

Repère de `ROBOT.SLDASM` (`README.md`, « Repère du robot ») : **X gauche, Y haut, Z avant**,
origine `base_footprint` au sol. Cotes en mm.

| Variable | Sens | Plage | 0 = |
|---|---|---|---|
| L | course de l'ascenseur (`Course ascenseur`) | 0 à 104 | bas de course : axe de l'AX-12 à Y 123 |
| s | course du tiroir, vers +Z | 0 à 150 | tiroir rentré |
| θ | rotation de la plaque basse, trigonométrique vu de face (sens imposé par les tuyaux, comme aujourd'hui) | 0 à 90° | rangées horizontales |

Pierres : 320 (X) × 110 (Z) × 110 (Y) couchées. À la prise (L = 0, s = 0, contact) :

| Pierre | X | Y | Z |
|---|---|---|---|
| S1 (bas) | ±160 | 0 à 110 | 149,2 à 259,2 |
| S2 (milieu) | ±160 | 110 à 220 | idem |
| S3 (haut, linteau) | ±160 | 220 à 330 | idem |

Créer `mechanical/jeu/pierre.SLDPRT` (bloc 320 × 110 × 110, propriété « élément de jeu »,
exclue de la nomenclature) pour les contrôles de la section 7. Ne pas l'insérer dans `ROBOT`.

## 3. Ce qui ne change pas

Ne pas modifier, sauf écart justifié et noté dans `README.md` :

- l'ascenseur et sa transmission (`ascenseur_module_ventouse`, `ascenseur_transmission`,
  fin de course, `Course ascenseur` 68,77 à 172,77 mm) ;
- l'AX-12 de la plaque : **axe à Y 123 + L**, X 0, palonnier côté plaque ; il est
  simplement porté par le tiroir au lieu de `support_dynamixel` ;
- les lèvres des ventouses au plan **Z 149,2** (tiroir rentré) et leurs positions :
  X ±100, rangées à Y 13 / 123 / 233 (L = 0) ;
- les six circuits de vide, le bloc pompes fixe sur le châssis, les ventouses (B20-2 au
  milieu, `ventouse_soufflet_d20` en haut et en bas), les raccords et les ToF Pololu 3692 ;
- le haut de la pince à **347 mm** au plus (L = 104).

## 4. Exigences

Chaque exigence porte un numéro, repris dans le rapport de contrôle (section 8).

### Règlement et sol

| N° | Exigence |
|---|---|
| R1 | Aucune pièce du robot au-dessus de **Y 350** pour tout état atteignable de la section 6 (général F.3, FAQ n° 106), sauf le BAU (375) et le mât de balise, déjà conformes. |
| R2 | Périmètre de l'enveloppe convexe de la projection au sol, tiroir **rentré** : ≤ 1200 mm (aujourd'hui 1156). |
| R3 | Même périmètre, tiroir **sorti** (s = 150), plaque à 0° et à 90° : ≤ **1400 mm**, pierres exclues (FAQ n° 5). Mesurer avec la méthode de `README.md` (points extrêmes de toutes les pièces, tous les 5°). Si R3 échoue, réduire la course à 140 mm et refaire R7. |
| R4 | Aucune pièce sous **Y 3** (ADR-063), pour tout état de la section 6. |

### Plaque basse (`ascenseur/plaque_basse`)

| N° | Exigence |
|---|---|
| P1 | Voile 244 × 208 mm : X ±122, Y 3 à 211 (L = 0), soit de −120 à +88 autour de l'axe. **Coins R35** obligatoires : avec des coins vifs, R1 ne tient à aucune hauteur de rotation (section 6). |
| P2 | Rangée basse (Y 13) et rangée milieu (Y 123), ventouses à X ±100, lèvres à Z 149,2. Même montage que la plaque actuelle : lamage, raccord coudé M5 par l'arrière (`README.md`, « Plaque »). |
| P3 | ToF : colonne X −55 aux rangées basse et milieu, plus le ToF X +55 de la rangée basse (cap de la pile). Même logement que la plaque actuelle. |
| P4 | Montage sur le palonnier de l'AX-12 comme aujourd'hui (4 × M2, `Axe rotation`). |
| P5 | **Rien de ce qui tourne derrière Z 123** (tiroir rentré). Le pont de sortie des tuyaux actuel (z −14, soit Z 109) n'est plus permis : les tubes sortent par les côtés ou vers le bas (section 5). C'est ce qui garantit R7. |
| P6 | Repartir de `ventouse_ascenseur_structure` (*Enregistrer sous* `plaque_basse_structure`, sans lien externe) : couper au-dessus de Y 211, refaire le rebord et les coins R35 en haut, retirer la rangée haute, son ToF et ses passages de tubes. |

### Tête du linteau (`ascenseur/tete_linteau`)

| N° | Exigence |
|---|---|
| T1 | Bandeau fixe sur le chariot de l'ascenseur (il ne tourne pas, ne glisse pas) : voile X ±122, Y 213 à 243 (L = 0), même épaisseur et même plan que la plaque actuelle (Z 128 à 131,15). Le jeu de 2 mm avec la plaque basse (Y 211) est un minimum. |
| T2 | Rangée haute : 2 × `ventouse_soufflet_d20` à X ±100, Y 233, lèvres à Z 149,2 ; ToF à X −55, Y 233. Le firmware ignore ce ToF quand il voit la pierre tenue (ADR-072). |
| T3 | Deux montants de la tête au profilé mobile, à **X ±95 à ±105** (5 mm des faces intérieures des montants avant, X ±110), derrière la plaque basse (**Z ≤ 121**), de la rainure du dessus du profilé (Y 106,16) jusqu'au bandeau. Fixation : 1 × M5 + écrou marteau par montant dans la rainure du dessus, tenon de 5,8 × 1,5. |
| T4 | Raideur : S3 (masse **inconnue, supposer 0,5 kg**) en porte-à-faux de 55 mm devant le bandeau, tenue par 2 ventouses Ø20. Flèche du bandeau ≤ 1 mm sous 10 N au bout (Simulation ou calcul simple, noté dans le rapport). |

### Tiroir (`ascenseur/tiroir`)

| N° | Exigence |
|---|---|
| D1 | Course **150 mm** suivant +Z (ou 140, voir R3), guidée par **2 rails MGN12** (ou 1 rail MGN12 et un patin anti-rotation) sur le chariot de l'ascenseur ; chariots MGN12C. Attention : la configuration `200 mm` de `mgn12_rail` donne un rail de 50 mm (`README.md`, « À faire ») : la corriger ou créer la bonne configuration. |
| D2 | Le tiroir porte l'AX-12 de la plaque (axe à **Y 123 + L**, X 0, comme aujourd'hui) et la plaque basse. L'AX-12 glisse au-dessus du profilé mobile (semelle ≥ 0,5 mm au-dessus de Y 106,16). |
| D3 | Rails et tout ce qui est fixe pour le tiroir à **\|X\| ≤ 36** : la courroie de l'ascenseur est à X −60 et l'accroche de courroie à X −73 à −30 (sous le profilé). Les couloirs de tubes d'aujourd'hui (X ±38 à ±52) sont libérés si le nouveau tracé les évite (section 5). |
| D4 | Volume du tiroir rentré, derrière le profilé mobile : à réserver dans toute la course de l'ascenseur. Il doit éviter la traverse haute de l'ascenseur (X ±130, Y 282,5 à 302,5, Z 32,9 à 52,9), le bloc pompes (X −140 à −79), le peigne actuel (`support_tuyaux_pince`, X −12 à 44, Y 66 à 121, Z 33 à 39), **qui disparaît** (section 5), et tout ce qui est à l'arrière (ascenseur du Graal, futur emplacement du Pi et de la batterie). |
| D5 | Entraînement : **un 2ᵉ AX-12A** (`ax12-2`, ID 2, même bus, connecteur J15 de la carte actionneurs). Option A, recommandée : pignon module 1 à 60 dents (Ø primitif 60) et crémaillère sur le tiroir, 150 mm en 287° sur les 300° de l'AX-12. Option B : manivelle de 75 mm et bielle de 120 mm ou plus, avec les deux fins de course aux points morts. Pièces de transmission en PETG. Choisir selon la place laissée par D3 et D4, et noter le choix dans le rapport. |
| D6 | Butées mécaniques aux deux bouts de course (s = 0 et s = 150), avec 0,5 mm de garde par rapport aux limites EEPROM de l'AX-12 n° 2. |
| D7 | Raideur : tiroir sorti, la paire (supposer 2 × 0,5 kg) au plus loin. Flèche verticale au plan des lèvres ≤ 1,5 mm et rotation du chariot ≤ 0,5° (moment sur les chariots MGN12C : vérifier la charge admissible du fabricant). |
| D8 | Le câble de l'AX-12 de la plaque et ceux des 3 ToF de la plaque basse suivent le tiroir : boucle de service sur 150 mm de course, réservée comme les tubes (section 5). |

### Tubes et câbles

| N° | Exigence |
|---|---|
| C1 | 4 tubes de la plaque basse (`vacuum_low_*`, `vacuum_middle_*`) : course L (104) + s (150) + θ (0 à 90°). 2 tubes de la tête (`vacuum_high_*`) : course L seulement. Tous vont au bloc pompes fixe (tés à X −79 à −95). |
| C2 | Rayon de courbure ≥ 10 mm (PU 4 × 2,5). |
| C3 | Réserver le passage par une pièce `ascenseur/zone_tuyaux_tiroir` (orange translucide, exclue de la nomenclature) sur le modèle de `zone_tuyaux_gauche_pince` (`README.md`, « Zone réservée aux tubes »), une configuration par état significatif si sa forme change avec s ou L. |
| C4 | Aucune sortie de tube vers l'arrière de la plaque basse (P5). Proposition : les tubes sortent par le bas de la plaque, près de l'axe, longent le tiroir et forment une boucle en U horizontale dans le volume D4. |

## 5. Fichiers à créer

Noms conformes à `README.md` (« Conventions »). Créer à partir de `_templates/`, en
renseignant Auteur, Matériau, Procédé et Référence fournisseur.

| Fichier | Contenu |
|---|---|
| `ascenseur/plaque_basse_structure.SLDPRT` | voile de la plaque basse (P1, P5, P6) |
| `ascenseur/plaque_basse.SLDASM` | sous-assemblage rigide : structure, 2 B20-2, 2 D20, 4 raccords, 3 ToF |
| `ascenseur/tete_linteau_structure.SLDPRT` | bandeau (T1) |
| `ascenseur/tete_linteau_montant.SLDPRT` | montant (T3), symétrique gauche/droite par configuration |
| `ascenseur/tete_linteau.SLDASM` | bandeau, 2 montants, 2 D20, 2 raccords, 1 ToF |
| `ascenseur/tiroir_berceau.SLDPRT` | pièce fixe sur le profilé mobile, qui porte les rails et l'AX-12 n° 2 |
| `ascenseur/tiroir_chariot.SLDPRT` | pièce mobile sur les chariots, qui porte l'AX-12 de la plaque et la crémaillère |
| `ascenseur/tiroir_cremaillere.SLDPRT`, `ascenseur/tiroir_pignon.SLDPRT` | option A (ou manivelle et bielle pour l'option B) |
| `ascenseur/tiroir.SLDASM` | berceau, rails, chariots, chariot du tiroir, `ax12` ×2, transmission, butées ; plaque basse liée au palonnier |
| `ascenseur/pince_tiroir.SLDASM` | `tiroir` + `tete_linteau` + `zone_tuyaux_tiroir` : il remplace `ventouse_ascenseur` dans `ascenseur_module_ventouse` |
| `ascenseur/zone_tuyaux_tiroir.SLDPRT` | C3 |
| `jeu/pierre.SLDPRT` | section 2 |
| `ascenseur/essai_porte.SLDASM` | assemblage de contrôle : `ROBOT` + 3 pierres + esquisse de la zone `wall_front` (section 7) ; jamais inséré dans `ROBOT` |

Dans `ascenseur_module_ventouse` : **supprimer** (désactiver, ne pas effacer) le composant
`ventouse_ascenseur` et `support_dynamixel`, puis insérer `pince_tiroir`. Les anciens
fichiers restent dans `ascenseur/` (ils ne sont plus atteints depuis `ROBOT`). Les supprimer
se décide en équipe.

### Contraintes et mouvements

| Contrainte | Où | Plage |
|---|---|---|
| `Course ascenseur` | `ascenseur_module_ventouse` (existe) | 68,77 à 172,77 (L 0 à 104) |
| `Course tiroir` | `tiroir` : chariot du tiroir ↔ rail, contrainte limite | 0 à 150 (s) |
| `Rotation plaque basse` | `tiroir` : `plaque_basse` ↔ `Axe rotation` de l'AX-12, contrainte limite | 0 à 90° (θ) ; vérifier le sens comme aujourd'hui (le côté qui monte doit être celui des tubes, voir « Mouvements et contrôles ») |
| Rotation du pignon | `tiroir` : contrainte d'engrenage ou de crémaillère, si l'option A est choisie | — |

`pince_tiroir` et `tiroir` doivent être **flexibles** dans leurs parents, comme
`ventouse_ascenseur` aujourd'hui. Ne pas sur-contraindre : un seul chariot guide le tiroir,
l'autre suit (voir la correction de l'ascenseur, `README.md`, « Contraintes de l'ascenseur »).

## 6. États à vérifier (la séquence)

Chaque ligne est un état de la séquence de la porte. Les transitions comptent aussi : une
rotation est contrôlée à 0°, 45° et 90°.

| N° | Étape | L | s | θ | Pierres tenues |
|---|---|---|---|---|---|
| E1 | prise de la pile | 0 | 0 | 0 | — puis S1, S2, S3 |
| E2 | transport | 15 | 0 | 0 | S1, S2, S3 |
| E3 | tiroir sorti, la paire sous S3 glisse vers l'avant | 15 | 0 → 150 | 0 | idem |
| E4 | ascenseur à la hauteur de rotation | 87 | 150 | 0 | idem |
| E5 | **rotation de la paire** | 87 | 150 | 0 → 45 → 90 | idem |
| E6 | piliers posés au sol | 87 → 37 | 150 | 90 | idem, puis S3 seule |
| E7 | ventouses décollées des piliers | 37 | 140 | 90 | S3 |
| E8 | plaque basse ramenée | 50 | 140 | 90 → 45 → 0 | S3 |
| E9 | tiroir rentré, linteau en haut | 50 → 104 | 0 | 0 | S3 |
| E10 | le robot avance de 146 mm ; S3 au-dessus des piliers, pied à 324 | 104 | 0 | 0 | S3 |
| E11 | linteau posé à 320 | 100 | 0 | 0 | — |

Fenêtres qui fixent ces hauteurs (plaque basse de P1, coins R35) :

- avec la paire : la rotation exige L entre **82 et 93**. En dessous, le coin le plus bas de
  la paire, à 202 mm de l'axe, passe à moins de 3 mm du sol. Au-dessus, le coin de la plaque
  à 45°, à 134 mm au-dessus de l'axe, dépasse 350. L = 87 laisse 5 à 6 mm de chaque côté ;
- plaque vide : L ≥ 38 pour la plaque (coin à 157 mm sous l'axe à 45°). Les lèvres de la
  rangée basse descendent à 158 mm sous l'axe : d'où L = 50 en E8 ;
- piliers au sol : pied des piliers = Y 123 + L − 160 = 0, soit L = 37.

Après rotation, les piliers sont centrés à X +13 (13 mm à gauche du robot) : la paire n'est
pas centrée sur l'axe (centre à Y 110, axe à Y 123). Le linteau, lui, est centré en X 0. Ce
décalage est accepté (débord du linteau : 37 et 63 mm). Le supprimer demanderait de
descendre l'AX-12 de 13 mm, ce qui est impossible sur le profilé.

## 7. Contrôles obligatoires

Dans `ascenseur/essai_porte.SLDASM` (`ROBOT` + pierres) et dans `ROBOT` seul :

1. **Interférences** (*Détection d'interférences*, toutes les pièces, zones réservées et
   moteur compris), pour chaque état E1 à E11 : aucune nouvelle interférence. Avec les
   pierres, pour E3 à E9 : aucun contact entre S3 et une pièce du robot autre que ses deux
   ventouses, ni entre la paire et la tête ; entre S3 et la paire, le contact de glissement
   de E3 est voulu tant que S2 est sous S3 (s de 0 à 110 mm), puis plus aucun contact
   (jeu ≥ 3 mm dès E4). *Rédaction corrigée en novembre 2026 : l'ancienne interdisait tout
   contact de S3 dès E3, ce qui contredisait E3 ; à confirmer en équipe.* Les 221
   interférences déjà présentes hors de la pince (`README.md`) ne comptent pas, mais il
   faut les lister.
2. **Jeux minimaux** (*Mesurer*, un corps à la fois, voir la limite de l'outil dans
   `README.md`) :

   | Couple | Exigence | États |
   |---|---|---|
   | toute pièce tournante ↔ S3 | ≥ 3 mm | E4 à E8 |
   | paire ↔ sol | ≥ 3 mm | E5 |
   | plaque basse et ventouses ↔ sol | ≥ 3 mm | E1 à E11 |
   | point le plus haut d'un actionneur ↔ Y 350 | ≥ 2 mm | tous |
   | tiroir ↔ courroie, accroche, bloc pompes, traverse haute | ≥ 2 mm | toute la course L |
   | montants de la tête ↔ montants avant du châssis (X ±110) | ≥ 3 mm | toute la course L |
   | `zone_tuyaux_tiroir` ↔ toute pièce | ≥ 1 mm | E1, E4, E6, E9 |

3. **Périmètre** R2 et R3, méthode du `README.md`.
4. **Masses** (*Propriétés de masse*) : partie mobile du tiroir (sans pierres), plaque
   basse, tête ; centre de gravité du robot, tiroir rentré et sorti.
5. **Impression** : chaque pièce PETG tient sur un plateau de 256 mm. Noter
   l'orientation et indiquer s'il faut des supports.

Sauver chaque état comme **position d'assemblage nommée** (`E1` à `E11`) dans
`essai_porte`, pour que l'équipe puisse rejouer les contrôles.

## 8. Livrables

- Les fichiers de la section 5. `python3 tools/solidworks/audit_references.py mechanical`
  ne doit rien signaler (si l'outil est présent dans le dépôt).
- Une section **« Pince à tiroir »** dans `mechanical/README.md` :
  - cotes réelles et choix faits (D5, course finale) ;
  - montage ;
  - rapport de contrôle : chaque exigence R, P, T, D et C avec sa valeur mesurée, les jeux
    du point 7.2 par état, le périmètre, les masses ;
  - limites et hypothèses.
- `mechanical/achats.md` : 2ᵉ AX-12A, 2 rails MGN12 (longueur choisie) et 2 chariots
  MGN12C, visserie, tube PU en plus (boucles de service), câble AX-12 plus long.
- Pour le logiciel, à transmettre et **pas** à écrire dans `robot.yaml` (c'est l'équipe
  logiciel qui reprend `robot.yaml`, l'URDF par `software/description/export_ros.py` et
  le contrat) :
  - positions de l'ascenseur : `down` 0, `carry` 15, `pillars` 37, `turn_pair` 87,
    `lintel` 100, `up` 104 ;
  - fenêtres : 82 à 93 avec la paire, 38 à 93 plaque vide ;
  - nouvel actionneur `drawer` (mesuré, 0 à 150, `in` 0, `clear` 140, `out` 150, vitesse) ;
  - verrous : la plaque ne tourne que si s ≥ 140, et le tiroir ne descend sous 140 que si
    θ = 0 ;
  - limites EEPROM des deux AX-12 ;
  - masses ;
  - nom de la liaison prismatique pour l'export : `drawer_joint`, parent du chariot du
    tiroir, enfant du chariot de l'ascenseur, axe +x ROS.
- Ne pas pousser une CAO dont un contrôle échoue sans le dire en tête de la section
  « Pince à tiroir ».

## 9. Hypothèses à lever

| Hypothèse | Conséquence si fausse | Comment la lever |
|---|---|---|
| Masse d'une pierre ≤ 0,5 kg | T4, D7 à refaire | peser une pierre du jeu |
| 2 ventouses Ø20 tiennent S3 pendant que la paire glisse dessous en frottant (E3) : 1,5 à 2,5 N de frottement (μ carton 0,3 à 0,5, calculé) pour ≈ 36 N de tenue théorique (−58 kPa catalogue) | le linteau tombe | banc avec de vraies pierres |
| Après s = 110, S3 seule sur 2 soufflets D20 en porte-à-faux de 55 mm (0,27 N·m) pique du nez de **φ ≤ 1°** jusqu'à la pose | φ ≈ 2° mange les 4 mm au-dessus des piliers (E10) : linteau qui accroche | même banc, mesurer φ ; sinon ventouses plates ou appuis rigides sur le bandeau |
| Raideur du tiroir sorti hors du modèle de simulation (patin, palonnier, vis, PETG imprimé) ≤ 0,08° | tangage au-delà de 0,5° (D7) | banc : paire au bout, mesurer la flèche aux lèvres |
| Les MGN12C tiennent le moment de la paire sortie | flèche, jeu | données du fabricant, puis banc |
| Le volume D4 est libre derrière l'ascenseur | tiroir à replacer | CAO, quand le Pi et la batterie seront dessinés |
| Pierres au-dessus de 350 mm permises dans la cour, devant la zone (E4 à E10) | changer l'ordre : monter seulement au-dessus de la zone | question à la FAQ Eurobot |
| Courant : 6 pompes + 2 AX-12 + 5 V ≈ 3,6 A pour 3,67 A permis | chute du 12 V | ne jamais démarrer pompes et servos ensemble (logiciel) ; mesurer au banc |
| Les piliers posés tiennent debout, collés, lâchés à 0 mm | porte ratée | banc |
