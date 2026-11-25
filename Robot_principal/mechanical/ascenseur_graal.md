# Ascenseur du Graal : étude de conception

Étude de novembre 2026 (14 et 15), reprise par une session Claude Code et Maxime. Elle remplace
l'ascenseur du Graal dessiné dans `ascenseur/ascenseur_graal.SLDASM` (Ewen, 8 et 11 novembre)
par un concept plus simple, et sert de cahier des charges de la CAO. **Première CAO dans
`graal/` (15 novembre, `monte_graal.SLDASM`), insérée dans `ROBOT` à la place de l'ancien
ascenseur (désactivé)** : voir
`README.md`, « Ascenseur du Graal ». Elle a précisé le § 5.5 (rail MGN9, poulies de 30 dents,
colonne en profilé 2020).

Révision du 15 novembre (après-midi) : deux faits ont changé le concept du matin (cliquets au
niveau du toit, Graal qui dépasse de 23 mm à l'arrière) :

- la FAQ a répondu (n° 318 et 339, § 1) : un Graal posé sur une plateforme actionnée est valide
  tant que l'arbitre peut le bouger. **Les cliquets ne servent plus** : la fourche reste sous
  le Graal ;
- le puits de 44 mm venait de la **boîte englobante** du chariot du tiroir. Mesurée sur sa
  géométrie, la colonne du Graal a **69 mm** de profondeur libre (§ 3.2) : **le Graal tient
  entièrement dans le robot**, sans toucher à la pince.

Les pages « Monte-Graal » et « Monte-Graal 3D » (jamais publiées, restées dans le dossier
temporaire d'une session) montrent le concept du matin : elles sont dépassées.

Marques utilisées :

- **[mesuré]** : relevé dans `ROBOT.SLDASM`, à la position enregistrée, soit par les boîtes
  englobantes des composants dans le repère `ROBOT`, soit par la **géométrie réelle**
  (triangles des faces coupés dans une colonne), soit par la détection d'interférences ;
- **[calculé]** : déduit de cotes, sans CAO ;
- **[hypothèse]** : à confirmer par un essai, une mesure ou la FAQ.

Repère `ROBOT` : X vers la gauche, Y vers le haut, Z vers l'avant, origine au sol sous le milieu
de l'axe des roues (`base_footprint`). Unités : mm. L'arrière du robot est en Z négatif.

---

## 0. Pour reprendre ce travail

- Lire en entier : ce document, puis `mechanical/README.md` (sections « Enveloppe extérieure »,
  « Pince à tiroir », « Bloc pompes »), `mechanical/pince_tiroir.md`, et l'ADR-060, l'ADR-065,
  l'ADR-067 dans `docs/design/decisions.md`.
- Règlement : `docs/reglement/Eurobot2027_Rules_FR.pdf` (thème, § D.3, D.4, E.2, E.3),
  `Eurobot_General_Rules_SR_FR.pdf` (général, F.3 à F.7), `faq-2027.md` (copie de la FAQ au
  11 novembre ; la n° 339 a reçu sa réponse depuis, voir § 1). Le PDF se lit avec
  `pdftotext -layout` (installé).
- SolidWorks 2026 se pilote en Python par COM (pywin32). Les pièges connus sont dans la mémoire
  Claude Code du projet (`solidworks-api.md`). Toutes les mesures ont été faites sur
  `ROBOT.SLDASM` **ouvert en lecture seule** (`OpenDoc6(..., 2, 1 | 2, ...)`) et fermé sans
  l'enregistrer : un ROBOT réenregistré par erreur pollue le dépôt (11 assemblages réenregistrés
  ont dû être jetés le 15 novembre).
- **Une boîte englobante ne prouve pas qu'un volume est occupé** : c'est l'erreur qui a coûté le
  concept du matin (§ 3.2). Pour une place libre, couper la géométrie réelle : triangles de
  `IFace2.GetTessTriangles` passés dans le repère `ROBOT` par `IComponent2.Transform2` (vecteur
  ligne × rotation + translation), découpés dans la colonne voulue.
- Le dépôt, à la rédaction : branche `cao/pince-tiroir`, `main` intégrée (merge `1c902ab`). Le
  bloc batterie d'Ewen est complet depuis le 15 novembre (§ 2.4).

---

## 1. Ce que le règlement impose

| Règle | Source | Conséquence pour le mécanisme |
|---|---|---|
| Le Graal est fabriqué par l'équipe, déposé dans la salle du trône pendant la préparation, entièrement dans la zone, **sans être sous le contrôle du robot** | thème E.2.b | Il part du **sol**, à un endroit que l'équipe choisit dans la salle du trône. Le robot ne peut pas le tenir au départ. |
| Mêmes contraintes de construction qu'un PAMI, sauf la taille minimale : **plus grand qu'un cube de 60 mm** | E.2.b | Lecture prudente retenue : le Graal **contient** un cube de 60 mm (la FAQ 10, sur la forme des PAMI, va dans ce sens : un PAMI à moitié creux n'est pas « plus gros que le cube »). |
| Hauteur minimale d'un PAMI (150 mm) héritée par le Graal ? | FAQ 300 | **Sans réponse officielle** (un avis non officiel dit 60 mm). Graal de **170 mm** : valide dans les deux lectures. |
| Contraintes PAMI reprises dans `robot.yaml` (`rules`) | général F.7 | Périmètre ≤ 600 mm, masse ≤ 1,5 kg, hauteur ≤ 175 mm. |
| Le Graal peut être inerte | FAQ 304 | Pas d'électronique, pas de BAU sur le Graal. |
| Niveau 4 = **dépose sur le toit du robot (> 30 cm), libre de tout actionneur et moyen de fixation** | E.2.b, FAQ 183, 235 | Support à plus de 300 mm. La hauteur se mesure **sur le support** (FAQ 234). |
| « Le toit du robot peut être **n'importe quelle surface** sur le robot au-dessus de 30 cm » | FAQ 318 | Le support n'a pas à être le plexi du toit : les dents d'une fourche à 310 mm conviennent. |
| « L'arbitre essaiera de bouger ou de retirer le Graal ; s'il ne peut pas, le Graal sera considéré comme contrôlé par le robot » | FAQ 318 | Le critère est **pratique** : l'arbitre doit pouvoir le bouger librement. |
| « Tant que le Graal peut être bougé par l'arbitre sur la plateforme, il n'est pas sous contrôle d'un actionneur » | FAQ 339 (réponse arrivée après notre copie du 11 novembre) | **Une plateforme actionnée peut rester sous le Graal** en fin de match. Plus besoin de le transférer sur un support passif. |
| « Rien ne doit fixer le Graal sur le robot, que l'on puisse le bouger sans contrainte » | FAQ 223 | Pas de logement qui l'emprisonne : il doit pouvoir glisser hors du robot (§ 5.4). Un rebord qui empêche seulement de glisser de côté : FAQ 318 n'a pas répondu à cette partie. |
| « Doit être sur le toit » ; entièrement ou partiellement ? | FAQ 306 | Sans réponse nette, mais **sans objet** : le Graal est entièrement au-dessus du robot (§ 5). |
| Points : 5 si le Graal est dans le château, + 5 par niveau | E.2.c | Niveau 4 = 25 points au total, soit **+20** par rapport au Graal laissé au sol dans la salle du trône. |
| La **cour du château comprend la salle du trône** | thème D.4 | Le Graal laissé sur place vaut déjà 5 points, sans rien faire. **[vérifié]** dans le PDF. |
| Le Graal peut dépasser 350 mm **seulement** dans les zones de construction et les limites du château, sans bloquer une balise adverse | E.2.b | Le monter **à la fin**, une fois rentré dans la salle du trône, et rester sous 430 mm. |
| Le Graal ne sort jamais de la cour ; celui de l'adversaire ne se touche pas | E.2.b | Prise et dépose dans la salle du trône. |
| **Actionneurs sous 350 mm à tout moment** ; robot sous 350 mm hors mât (430) et BAU (375) | thème E.1.b et E.2.b, général F.3 | La fourche reste sous 345 mm. |
| Périmètre ≤ 1200 mm au départ, ≤ 1400 mm déployé, **hors éléments de jeu** | général F.3, FAQ 5 | Le Graal ne compte pas dans le périmètre ; le robot, si. |
| Robot **entièrement** dans la salle du trône à la fin : 10 points (partiellement : 5) | E.3.b, E.3.c | Rien ne doit sortir du robot à l'avant pour monter le Graal (le concept ne bouge pas le tiroir). |
| Niveau 3 = 3 pierres couchées ou 1 debout ; Graal sur une porte = niveau 3 | E.2.b, FAQ 303 | Voir § 4, option I. |

---

## 2. L'existant

### 2.1 Dans la doc

L'ADR-060 et `docs/reference/hardware.md` (« Ascenseur du Graal, à réaliser ») décrivent une
**palette** dans une **baie arrière** de 110 mm, montée par un servo à câble jusqu'à des
**cliquets passifs à 305 mm** qui retombent sous elle. Ce concept n'a jamais été dessiné, et
l'ADR-067 a retiré le Graal du logiciel (`robot.yaml` v5 suit la CAO, sans `grail_lift`).

### 2.2 Dans la CAO : `ascenseur/ascenseur_graal.SLDASM` (Ewen) [mesuré]

Un NEMA 17 (`stepper_st4118m1206a`) en bas, une courroie GT2 verticale (Y 29,7 à 298,9, X −7,5
à −1,5, Z −66,6 à −53,9), une poulie haute sur une traverse en profilé 2020 (X −78,6 à +101,4,
Y 280,6 à 300,6, Z −50,4 à −30,4). Le chariot est l'accroche de courroie de l'ascenseur
principal (bloc et mâchoire, Y 67 à 87) ; il porte `assemblage_pince_graal` : un corps imprimé
(117 cm³, ≈ 148 g), deux SG90 et deux pales, **derrière** le robot (pales Z −184 à −114, le dos
est à −109,35), à 2 mm du sol.

### 2.3 Pourquoi on ne le garde pas

1. **Il n'atteint pas le toit.** Le bloc d'accroche bute sur la traverse après **193,7 mm** de
   course [mesuré] : la base du Graal monte au plus à **196 mm**, toujours derrière le robot. Ni
   niveau 4 (toit), ni niveau 3 (330 mm).
2. **Pas de guidage.** Le chariot ne tient que par la courroie, pince à ≈ 90 mm en porte-à-faux
   derrière elle. Il va basculer, la courroie travailler en torsion et sauter de dent.
3. **La traverse haute ne s'appuie sur rien** : elle ne touche pas les montants (X ±110 à 130)
   et elle reprend la tension de la courroie. Sa seule « liaison » est une interférence avec le
   support de batterie (**1946 mm³**) [mesuré].
4. **Collisions** [mesuré] : en bas, le corps de la pince traverse la plaque du châssis
   (**819 mm³**) ; le support du NEMA 17 touche le berceau du moteur de roue droit (**152 mm³**).
5. **Saisie fragile** : deux pales de 14 mm de haut, en bas du Graal, par frottement ; SG90 à
   pignons plastique.
6. **Périmètre** : la pince dépasse de 75 mm à l'arrière en permanence ; avec le tiroir sorti,
   1421 mm (> 1400) d'après `README.md` (R3).

Bon point à garder : les pièces sont imprimables et reprennent celles de l'ascenseur principal.

### 2.4 Le bloc batterie (Ewen, `alimentation/`), qui touche la même zone

- `bloc_batterie.SLDASM` : batterie `bosch_gba_18v_4ah` et `connecteur_batterie_bosch_18v`,
  poussées par Ewen le 15 novembre (`CDR2026_Bosh18V4AhBatteryEvo`,
  `CDR2026_Connecteur_Batterie_BOSCHEvo`, `BlocBatterieEvo`), puis renommées aux conventions du
  dépôt ; références remises dans le dépôt (elles pointaient vers son OneDrive), positions et 6
  contraintes inchangées [mesuré].
- `support_batterie` : une tour de 330 mm au centre (X −17 à 13, Y 7,5 à 337,5, Z −37 à 33)
  [mesuré, géométrie réelle : Z −37 en bas et en haut, −24,7 entre les deux]. Elle traverse la
  traverse haute de l'ancien ascenseur (1946 mm³) et touche celle de la transmission de
  l'ascenseur principal (2 × 20,7 mm³). Retirer l'ancien ascenseur règle la première ; la seconde
  reste à traiter avec Ewen.
- **C'est désormais elle qui borne le Graal vers l'avant** (§ 3.2) : sa face arrière doit
  rester à Z ≥ −37 au centre. À dire à Ewen avant qu'il la reprenne.

---

## 3. Contraintes du robot actuel

### 3.1 Le budget de hauteur

[calculé] Le Graal monte au-dessus de 350 mm, ce qui n'est permis que dans le château : on le
monte à la fin, robot arrêté dans la salle du trône. La pièce qui le porte est un actionneur :
elle reste sous 350 mm à tout moment. Le support (FAQ 234, 318) doit être au-dessus de 300 mm.
La fourche porte donc le Graal entre 300 et 350 mm, **par-dessous** : par des gorges sur ses
flancs (§ 5.2).

Plafonds au-dessus du toit, à respecter par le Graal posé : plan du LiDAR à 379,8 mm (un Graal
plus haut le masquerait, sans conséquence robot arrêté, mais autant l'éviter), plateau de la
balise adverse à 430 mm.

### 3.2 L'espace libre à l'arrière [mesuré, 15 novembre]

**Correction.** La version du matin bornait le puits au chariot du tiroir, Z ≥ −62,33, d'après
sa **boîte englobante** (X −18,5 à 92). Coupée dans la colonne |X| ≤ 65, la géométrie réelle du
chariot ne descend **jamais sous Z +25,5** : ce qui atteint Z −62 est la **crémaillère**,
taillée dans la bande X 66 à 78, avec le rail MGN12 (X 66 à 78, Z ≥ −79). Le tiroir ne sort que
vers l'avant (+Z) : c'est vrai à toutes ses positions et à toutes les hauteurs de l'ascenseur
principal.

Colonne du Graal, **X ±34, de la face intérieure du dos (Z −106,35) vers l'avant**, géométrie
réelle (ancien ascenseur du Graal exclu, puisqu'il est retiré) :

| Voisin | Où | Limite avant |
|---|---|---|
| **Support de batterie** | X −17 à 13, Y 7,5 à 337,5 | **Z −37** : borne la colonne |
| Berceaux des moteurs de roue | X ±17 à 78, **Y 7,4 à 20** (Z ≥ −28,5 de 20 à 30) | Z −55, au ras du sol seulement |
| Plaque du châssis | Y 2,4 à 7,7, toute la colonne | encochée (§ 5.3) |
| Anneau LED | Y 340,5 à 347 | Z −55,9 |
| Mât (base et chapeau) | Y 340,5 à 430 | Z −48 |
| Toit | Y 337,5 à 340,5 | encoché (§ 5.3) |
| Dos | Z −109,35 à −106,35 ; fente X −40 à +42 ouverte par le bas jusqu'à Y 292 | — |

Rien d'autre n'entre dans la bande X ±40, Z −112 à −30 (boîtes englobantes de toutes les pièces
de `ROBOT`) : ni la zone des tubes du tiroir (Z ≥ −12,3), ni le berceau du tiroir (Z ≥ 68), ni
les AX-12.

**Profondeur libre : 69,35 mm** (de −106,35 à −37) sur toute la hauteur sous le toit. Le Graal
(> 60 mm dans chaque dimension) **tient entièrement dans le robot**.

Les **coins arrière** sont pleins [mesuré] : montants 2020 (X ±110 à 130, Z −106,3 à −86,3, toute
la hauteur), entretoises de flanc (Y 70 à 90 et 290 à 310), patins à microswitch, portiques
d'encodeur, coins imprimés ; à droite, le bloc pompes (Z ≥ −83,5) et le puits du BAU ; à gauche,
l'interrupteur (X 99 à 131, Z −62,5 à −37,5). Le côté gauche entre X 40 et 60 reste libre pour la
colonne de l'axe (§ 5.5).

### 3.3 Le recalage arrière (ADR-065)

Deux microswitches aux coins arrière : leviers en X ±143 à 147, **jusqu'à Z −113**, Y 11,7 à 32
[mesuré]. Ils dépassent de 3,7 mm le plan du dos ; les bordures de la table font 70 mm. **Rien
ne doit dépasser au-delà de Z ≈ −110 sous 70 mm de haut.** Le concept retenu ne fait rien
dépasser du dos.

### 3.4 Périmètre

- Départ ≤ 1200 : 1125,8 mm, majorant sans l'ancienne pince du Graal (README, R2).
- Déployé ≤ 1400 : 1379,7 mm, tiroir sorti, plaque à 40° (R3) : 20 mm de marge seulement.
- Le concept retenu n'ajoute rien hors du robot : périmètres inchangés.

### 3.5 Autres

- Vinyle : bague orange Y 280 à 290 et liseré jaune 275 à 277,5 sur le dos, coupés à X −41 et +43
  (fente actuelle −40 à +42) ; une fente ouverte jusqu'en haut ne change rien au vinyle.
- Dos actuel : fente X −40 à +42 ouverte **par le bas**, jusqu'à Y 292. L'ouvrir jusqu'en haut
  coupe le dos en deux demi-panneaux (§ 5.4 dit pourquoi c'est nécessaire).

---

## 4. Concepts étudiés

Décomposition de la fonction : (a) **acquérir** le Graal au sol à un endroit connu ; (b) le
**monter** d'environ 200 mm ; (c) le **laisser** sur un support à plus de 300 mm, que l'arbitre
peut le bouger dessus.

Avec la FAQ 339, (c) n'exige plus de transfert : le support peut être la pièce qui l'a monté.
Un seul degré de liberté (Y) suffit, sans cliquets.

| | Concept | Axes | Points | Pour | Contre |
|---|---|---|---|---|---|
| A | Ascenseur actuel (Ewen) | 1 + pince | 0 (n'atteint pas) | pièces simples | § 2.3 |
| B | ADR-060 : palette dans une baie, cliquets à 305 | 1 | +20 | un axe, passif | baie de 110 mm : n'existe pas ; palette = un deuxième objet à fabriquer et à poser |
| C | Puits et **balcon** de 19 mm à l'arrière, cliquets à 320 (14 novembre) | 1 | +20 | un axe | balcon du sol au toit : **casse le recalage arrière** |
| D | Puits de 44 mm, Graal qui dépasse de 23 mm, cliquets au niveau du toit (15 novembre matin) | 1 | +20 | un axe | reposait sur une mesure fausse (§ 3.2) ; cliquets = pièces mobiles et précision de 1,5 mm ; FAQ 306 |
| **E** | **Retenu : fourche sur un axe, qui reste sous le Graal ; Graal à gorges, entièrement dans le robot** | **1** | **+20** | une seule pièce mobile, aucun capteur, aucune précision en haut, rien ne dépasse, recalage et périmètre intacts | gorges à juger « sans contrainte » (§ 5.4) ; support de batterie à figer avec Ewen |
| F | Fourche horizontale qui recule sous un toit plein | 2 | +20 | Graal sur le plexi | deuxième axe ; devenu inutile (FAQ 339) |
| G | La pince principale pose le Graal | 0 en plus | +20 | pas de mécanisme | la pince ne recule pas au-dessus du toit et sa plaque dépasserait 350 |
| H | Graal motorisé qui monte seul | 0 sur le robot | +20 | FAQ 282 : un Graal peut bouger | grimper 340 mm : un robot à part entière |
| I | Graal sur notre porte | — | +15 (niveau 3, FAQ 303) | | le Graal à 430 mm sous un plafond d'actionneurs de 350 : non |
| J | Ne rien faire | 0 | +0 (les 5 du château sont acquis) | gratuit | 20 points laissés |
| K | Avancer le tiroir de 25 mm en fin de match pour libérer le puits | 0 en plus | +20 | | devenu inutile : le chariot n'est pas dans le passage (§ 3.2) |

---

## 5. Le concept retenu (E)

### 5.1 Principe et séquence

Le robot recule sur le Graal ; deux dents horizontales entrent dans deux gorges sur ses flancs ;
un seul axe vertical le monte jusqu'à ce que les dents soient à 310 mm, et s'arrête en butée. La
fourche reste là. Plus rien ne bouge.

| État | Graal | Dents de la fourche (dessus) |
|---|---|---|
| G0 | au sol, posé par l'équipe dans la salle du trône avec un gabarit, à un endroit fixe hors de la séquence de départ | en bas, Y 104, pendant tout le match |
| G1 | le robot recule (allure `approach`) ; la fente du dos et ses chanfreins centrent le Graal ; les dents entrent dans les gorges par l'avant du Graal | Y 104 |
| G2 | son pied bute sur le fond de l'encoche de la plaque du châssis (Z −59,35) : Graal de Z −105,35 à −44,35, entièrement dans le robot | Y 104 |
| G3 | les dents touchent le haut des gorges (Y 115) et le soulèvent | Y 104 → 310 |
| G4 | posé : bas à Y 195, haut à Y 365 ; la fourche est en butée haute et y reste | Y 310 |

[calculé] Course des dents : de 104 à 310, soit **206 mm**. Plus haut point d'un actionneur :
chariot et dents ≤ 345 (≥ 5 mm sous 350). Graal posé de 195 à 365 : sous le LiDAR (379,8) et la
balise adverse (430), au-dessus de 350 **seulement dans la salle du trône**.

### 5.2 Le Graal (on le dessine avec le mécanisme)

Cotes en hauteur **depuis le bas du Graal** (h), posé à Y = 195 + h.

| Partie | h | X | Z (posé dans le robot) | Rôle |
|---|---|---|---|---|
| Pied | 0 à 22 | ±32 | −105,35 à −60,35 (45 mm) | pose sur la table dans l'encoche de la plaque ; laisse les berceaux (Z ≥ −55, Y ≤ 20) devant lui ; butée du recul, au ras du sol (pas de basculement) |
| Corps | 22 à 85 | ±32 | −105,35 à −44,35 (**61 mm**) | contient le **cube de 60 mm** (64 × 61 × 63) ; au sol, il passe au-dessus des berceaux |
| **Gorges** | 85 à 115 | flancs creusés de 6 mm : ±26 | pleine profondeur, **ouvertes devant et derrière** | les dents y entrent (8 mm d'épaisseur, 22 mm de jeu vertical) et portent sur le haut (h 115) |
| Haut du corps | 115 à 135 | ±32 | −105,35 à −44,35 | posé : Y 310 à 330, sous le toit (337,5) |
| Coupe | 135 à 170 | ≤ ±23 | ≤ 46 mm : −105,35 à −59,35 | traverse l'encoche du toit ; 3,4 mm devant elle l'anneau LED (−55,9), 11 mm le mât (−48) |

- Hors tout : **64 (X) × 61 (Z) × 170 (Y)** mm [à figer]. Périmètre 250 mm (≤ 600), hauteur
  170 (≤ 175, et ≥ 150 si la FAQ 300 l'exige).
- Creux, PETG, **≤ 100 g** ; centre de gravité sous le corps : au sol entre les bords du pied
  (Z −105 à −60), posé entre les deux dents et le long de leur portée.
- Le haut en coupe, couleur selon la DA. **Inerte** (FAQ 304).
- [hypothèse] 61 mm de profondeur pour « plus de 60 » : une impression à ±0,3 mm reste au-dessus.

### 5.3 Encoches dans le robot

- **Plaque du châssis** : encoche arrière X ±34, de Z −109,3 à **−59,35** (fond = butée du
  pied). Elle s'arrête 4,35 mm avant l'empreinte des berceaux (Z −55). **À vérifier** : rigidité
  de la plaque d'aluminium encochée sur 50 × 68 mm, et ce qu'elle porte à cet endroit (rien
  d'autre que la plaque dans ce volume [mesuré]).
- **Toit** : encoche arrière pour la coupe seulement, X ±25, de Z −109,3 à −57,5 (anneau LED à
  −55,9 : son appui sur le toit est gardé).
- **Dos** : la fente actuelle (X −40 à +42, jusqu'à Y 292) laisse entrer le Graal (X ±32, 170 de
  haut) ; on la **prolonge jusqu'en haut** pour qu'il puisse ressortir (§ 5.4) : deux
  demi-panneaux. Chanfreins d'entrée sur les chants, sans rien faire dépasser du plan du dos.

### 5.4 Libre de tout contrôle : comment l'arbitre le bouge

Posé, le Graal repose sur les dents par le haut de ses gorges. L'arbitre peut :

- le **soulever** de 7 mm (le haut du corps bute ensuite sous le toit, les dents dans les gorges
  laissent 22 mm) ;
- le **faire glisser vers l'arrière** et le **retirer** : les gorges sont ouvertes derrière,
  les dents ne retiennent rien dans ce sens, la fente du dos est ouverte jusqu'en haut et
  l'encoche du toit débouche sur le bord arrière.

C'est le critère des FAQ 318 et 339 (« s'il peut le bouger »). Les dents dans les gorges
l'empêchent de glisser de côté (1 mm de jeu) : la FAQ 318 n'a pas répondu sur ce point.
**[hypothèse]** que l'arbitre l'accepte ; à confirmer par un mail (§ 8). Sans la fente du dos
ouverte jusqu'en haut, le Graal serait prisonnier (ni par-dessus, à cause du toit et du mât, ni
par l'arrière) : **c'est elle qui rend le Graal libre**.

### 5.5 La fourche et son axe

- **Dents** : deux lames de 4 (X) × 8 (Y) mm, en X ±27 à 31, de Z −43,35 vers l'arrière jusqu'à
  Z −100 (elles portent le Graal sur 56 mm, centre de gravité compris). Les dents ne quittent
  jamais l'intérieur du robot.
- **Pont** : 3 mm devant le Graal, Z −43,35 à −40,35, de X −31 à 31, 20 mm de haut (Y 96 à
  116 en bas). 1 mm du Graal, **3,35 mm du support de batterie** (Z −37) sur toute la course.
  Dans la CAO, la fourche est une seule pièce imprimée (dents, pont, bras, patte, oreille,
  12,8 cm³) ; un pont en tôle d'aluminium reste possible si le PETG fléchit.
- **Colonne** : profilé 2020 de 300 mm (X 49 à 69, Z −105 à −85, Y 7,7 à 307,7), sur la plaque,
  derrière le rail du tiroir (Z ≥ −79) : elle peut aller jusqu'à X 69 sans le toucher.
- **Rail MGN9 de 250 mm** (Y 54 à 304) sur la face X 49 de la colonne, chariot **MGN9H**
  (X 39 à 47, Z −105 à −85, 40,6 mm de long) : les pièces de l'ascenseur principal. La patte
  de la fourche (X 35 à 39) est vissée sur le chariot, qui est sous les dents (Y 55,7 à 96,3 en
  bas, 261,7 à 302,3 en haut). Voisins [mesuré] : rail du tiroir, berceau du moteur gauche.
- **Tenue en haut** : un court profilé 2020 de la colonne au montant arrière gauche (X 69 à 110,
  Z −105 à −85, Y ≈ 285 à 305), hors des entretoises de flanc et de l'interrupteur [pas encore
  dessiné].
- **Motorisation : un AX-12A en rotation continue** (mode roue), axe vers −X en Y 315, Z −66
  (corps X 46,7 à 84,7, Y 276,5 à 326,8, Z −82 à −50), poulie GT2 de **30 dents** sur le
  palonnier (X 34 à 44), renvoi de 30 dents en Y 75, courroie de 6 mm (X 36 à 42) dont les deux
  bouts sont serrés sur l'**oreille** de la fourche (brin arrière, Z −76). Il se branche **en
  chaîne** sur le bus de la plaque et du tiroir (troisième identifiant). Vitesse ≈ 59 mm/s à
  vide (59 tr/min × 60 mm), ≈ 45 en charge : **≈ 4,6 s** de montée [calculé]. Des poulies de 40
  dents ne passent pas : la flasque haute toucherait l'oreille en haut de course ou le toit.
- **Fins de course : deux butées mécaniques, aucun capteur**, portées par les deux supports
  (`support_poulie_graal`, `support_ax12_graal`) et touchées par le chariot. Le firmware commande la montée et
  conclut quand la vitesse lue sur l'AX-12 tombe à zéro (couple limité pour caler sans forcer),
  avec une durée maximale en garde ; même chose à la descente. Pas de connecteur à ajouter : la
  carte actionneurs v1.1 n'a qu'une entrée de fin de course (J7, ascenseur principal).
- Tenue : le réducteur 254:1 de l'AX-12 ne se laisse pas entraîner par 140 g sur une poulie de
  9,6 mm de rayon (0,013 N·m) : la fourche reste en haut même couple coupé.
- **Repli** si l'arrêt par calage ne convainc pas au banc : deux microswitches (révision de la
  carte actionneurs) ou un étage de réduction pour rester en mode position.

### 5.6 Électronique et logiciel (rien de fait)

- Carte actionneurs : un AX-12 de plus en chaîne (identifiant 3) ; rien d'autre.
- Firmware : mode roue et arrêt sur calage de l'AX-12 (nouveau), consigne et écho dans le
  catalogue CAN.
- `robot.yaml` : actionneur `grail_lift` (`down`, `up`), `grail` aux cotes du § 5.2 ; le modèle
  v4 (palette, cliquets, baie) de l'ADR-060 est à remplacer, le système Gazebo `Pawls` devient
  inutile. HAL `MoveActuator`, séquence de fin de match, Graal porté par contact dans Gazebo.
  Un ADR nouveau acte ce concept (révise ADR-060 et ADR-067).

---

## 6. Agencement : ce qui change et ce qui touche

| Changement | Effet | Vérifié ? |
|---|---|---|
| Retirer `ascenseur_graal` (et `assemblage_pince_graal`) de `ROBOT` | supprime 3 interférences (support batterie 1946 mm³, plaque 819, berceau 152) | **fait : désactivé** (15 novembre) ; suppression des fichiers à voir avec Ewen |
| Dos en deux demi-panneaux, fente X −40 à +42 jusqu'en haut | DXF du dos, script `enveloppe.py`, import `enveloppe_dos` ; vinyle inchangé | **fait** (15 novembre) |
| Encoche du toit X ±25, Z ≤ −57,5, R3 | DXF du toit, script, import ; anneau LED appuyé | **fait** (15 novembre) ; plus d'interférence en haut [mesuré] |
| Encoche de la plaque X ±34, Z ≤ −59,35, R2 | `chassis_base` (`Encoche du Graal`) ; rien d'autre dans ce volume | **fait** (15 novembre) ; plus d'interférence en bas [mesuré] ; rigidité [hypothèse] |
| Colonne, rail, chariot, fourche, AX-12, butées | `graal/monte_graal.SLDASM` | dessinés ; aucune interférence avec `ROBOT` en bas ni en haut [mesuré] |
| Graal | `graal/graal.SLDPRT`, non compté dans le robot | dessiné (plein, coque à faire) |
| Support de batterie | figé à Z ≥ −37 au centre | à convenir avec Ewen |
| Tiroir, pince, ascenseur principal | inchangés | [mesuré] |
| Recalage arrière, périmètre | inchangés : rien ne dépasse du dos | [calculé] |

Ordre de vérification une fois dessiné : détection d'interférences de SolidWorks sur `ROBOT`
(pas seulement les boîtes) à la fourche en bas, au milieu et en haut, tiroir rentré et sorti,
ascenseur principal en bas et en haut, Graal au sol et posé ; hauteur maximale des pièces
mobiles (≤ 350) ; course réelle du chariot ; trajet de sortie du Graal vers l'arrière.

---

## 7. Temps, points et stratégie

- **+20 points**, ≈ 6 s en fin de match : marche arrière sur le Graal (intégrée au retour),
  4,6 s de montée. Le retour dans la salle du trône (10 points) est compatible : robot arrêté,
  entièrement dans la zone, rien ne sort à l'avant.
- Le Graal est posé, à la préparation, à un endroit fixe de la salle du trône (500 × 500)
  **qui n'est pas sur le chemin de la séquence de départ** (ADR-025). Un gabarit de pose rend sa
  position connue au millimètre ; le robot y revient après son recalage. Centrage à l'entrée :
  ≈ ±8 mm de côté (fente du dos), à valider sur maquette.
- Monter le Graal **seulement dans la salle du trône** (il dépasse 350).

---

## 8. Ce qu'il reste à décider, dans l'ordre

1. **Mail aux arbitres** (referee@planete-sciences.org, comme le conseille la FAQ 277), avec un
   croquis : « Graal posé sur une fourche à 310 mm, entièrement au-dessus du robot ; ses gorges
   l'empêchent de glisser de côté, mais il se soulève et se retire librement vers l'arrière :
   est-ce le niveau 4 ? » Si non : flancs lisses et deux appuis simples (le Graal glisse de
   côté), le cube de 60 mm se loge alors autrement.
2. **Avec Ewen** : retirer l'ancien ascenseur du Graal ; figer le support de batterie à
   Z ≥ −37 au centre ; mettre les pièces de la batterie dans le dépôt.
3. **Maquette** : imprimer un Graal et une fourche, monter à la main sur un rail ; valider le
   centrage au recul, l'entrée des dents dans les gorges, l'arrêt de l'AX-12 en butée.
4. **CAO** : première version faite (`graal/`) et insérée dans `ROBOT` ; restent les
   les détails (`README.md`, « Ascenseur du Graal », À faire).
5. **ADR** et logiciel (§ 5.6).

## 9. Points ouverts

- Jeu du pont avec le support de batterie : 3,35 mm, à garder en dessinant.
- Rigidité de la plaque encochée.
- Lecture exacte de « plus grand qu'un cube de 60 mm » (le Graal en contient un) et FAQ 300.
- Arrêt de l'AX-12 en butée par calage : à mesurer au banc.
