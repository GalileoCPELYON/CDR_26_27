# Ascenseur du Graal : étude de conception

> **État au 19 décembre 2026 : variante C retenue et dessinée** (§ 14) : une tablette sous un
> Graal ouvert en C, centré par le V de la plaque en un seul recul contre la bordure.
> `graal/monte_graal_c.SLDASM` est dans `ROBOT` ; la fourche `monte_graal` (§ 5 et README,
> « Ascenseur du Graal ») y est supprimée et conservée. Les §§ 1 à 13 sont l'historique de
> l'étude ; leurs conclusions qui tiennent encore sont reprises au § 14.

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
| Dimensions minimales du Graal | E.2.b et [réponse d’arbitre à la FAQ 300](https://www.eurobot.org/faq/300/clarification-regarding-sima-and-grail-height-requirements) | Le minimum de 150 mm concerne les PAMI. Pour le Graal, l’arbitre renvoie aux dimensions propres à l’action E.2. La variante courte est étudiée au § 10. |
| Contraintes PAMI reprises dans `robot.yaml` (`rules`) | général F.7 | Périmètre ≤ 600 mm, masse ≤ 1,5 kg, hauteur ≤ 175 mm. |
| Le Graal peut être inerte | FAQ 304 | Pas d'électronique, pas de BAU sur le Graal. |
| Niveau 4 = **dépose sur le toit du robot (> 30 cm), libre de tout actionneur et moyen de fixation** | E.2.b, FAQ 183, 235 | Support à plus de 300 mm. La hauteur se mesure **sur le support** (FAQ 234). |
| « Le toit du robot peut être **n'importe quelle surface** sur le robot au-dessus de 30 cm » | FAQ 318 | Le support n'a pas à être le plexi du toit : les dents à 310 mm respectent le critère de hauteur. La dépose en niche reste à confirmer (§ 5.4). |
| « L'arbitre essaiera de bouger ou de retirer le Graal ; s'il ne peut pas, le Graal sera considéré comme contrôlé par le robot » | FAQ 318 | Le critère est **pratique** : l'arbitre doit pouvoir le bouger librement. |
| « Tant que le Graal peut être bougé par l'arbitre sur la plateforme, il n'est pas sous contrôle d'un actionneur » | FAQ 339 (réponse arrivée après notre copie du 11 novembre) | **Une plateforme actionnée peut rester sous le Graal** en fin de match. Plus besoin de le transférer sur un support passif. |
| « Rien ne doit fixer le Graal sur le robot, que l'on puisse le bouger sans contrainte » | FAQ 223 | Pas de logement qui l'emprisonne : il doit pouvoir glisser hors du robot (§ 5.4). Un rebord qui empêche seulement de glisser de côté : FAQ 318 n'a pas répondu à cette partie. |
| Le Graal peut-il être partiellement sur le toit ? | [FAQ 306](https://www.eurobot.org/faq/306/est-ce-que-le-graal-doit-entierement-etre-sur-le-toit-du-robot) | L’arbitre répond « Le règlement demande à ce que le Graal soit sur le toit du robot. » La relance sur une pose partielle reste ouverte. Dans la niche arrière, les dents sont à 310 mm, le Graal s’étend de 195 à 365 mm et seuls 24,5 mm dépassent du plexi (§ 8). |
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
  170 (≤ 175).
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
  ≈ ±8 mm de côté (fente du dos), à valider sur maquette. **Corrigé le 8 décembre (§ 13) :**
  les dents entrent dans les gorges dès le plan du dos avec 1 mm de jeu par côté, c'est donc
  ±1 mm qu'il faut à l'entrée.
- Monter le Graal **seulement dans la salle du trône** (il dépasse 350).

---

## 8. Ce qu'il reste à décider, dans l'ordre

1. **Avis des arbitres sur le niveau 4 en niche.** Joindre au [brouillon de mail](mail_arbitres_graal.md)
   une coupe arrière cotée montrant le bas à 195 mm, les dents à 310 mm, le dessus du plexi à
   340,5 mm et le sommet à 365 mm. Indiquer les gorges latérales et la sortie libre vers l’arrière.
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
- Vérifier sur la forme finie que le cube de 60 mm tient dans le Graal court, décors et tolérances compris (E.2.b, § 10).
- Arrêt de l'AX-12 en butée par calage : à mesurer au banc.

## 10. Graal court posé entièrement au-dessus du toit

### Hauteur et emplacement de dépose

**[calculé]** Avec un appui sous le pied à la cote Y, le sommet est à Y + hauteur du Graal.
Pour viser le plan nominal de la balise à 430 mm ou plus bas, la hauteur disponible vaut
430 − Y, soit **89 mm à 341**, **85 mm à 345** et **80 mm à 350**. Un Graal de 85 mm sur un
appui à **343 mm** culmine à **428 mm**, avec 2,5 mm entre le bas du Graal et le plexi.
Cet appui ferait office de plateforme dans l’ouverture. Pour une dépose directement sur
le plexi existant, le pied serait à **340,5 mm** et le sommet à **425,5 mm**. Il faudrait
alors prévoir un transfert depuis l’ouverture vers une partie porteuse du toit, ou un
appui qui se referme sous le pied avant le retrait de la fourche.
Ces cotes sont nominales. La cible de 430 mm est un choix de conception. Dans le château,
le texte officiel impose de préserver la visibilité de la balise adverse et de respecter
la limite des actionneurs pendant toute la montée. La cote finale seule ne valide ni la
visibilité ni le débattement du mécanisme. [Règlement officiel, E.2.b, p. 12](https://www.eurobot.org/wp-content/uploads/2026/10/Eurobot2027_Rules_FR.pdf)

**[mesuré]** Dans l’empreinte initiale de 64 × 61 mm, X +29 à +93 et Z −109 à −48,
aucun triangle de pièce ne pénètre le volume entre Y 341 et 430. Le coin avant le plus
proche du mât passe toutefois à **environ 0,1 mm** de l’anneau LED en projection horizontale.
En décalant le Graal de **4 mm vers la gauche** (X +33 à +97), on obtient **environ 2,3 mm**
côté anneau et **2,0 mm** côté interrupteur. Distances sur les contours triangulés projetés,
arrondies au dixième. **[hypothèse]** Cette seconde position mérite un essai avec les jeux
de guidage, les tolérances d’impression et la flexion en charge.

### Trajet vertical depuis le sol

**[mesuré]** Assemblage `ROBOT.SLDASM` de la révision `52c253b`, configuration `Default`,
pose enregistrée. Ouverture en lecture seule. SolidWorks a signalé une reconstruction demandée
(avertissement 32) ; la mesure porte sur la géométrie chargée. Sur 188 occurrences de pièces
actives, 23 ont passé le préfiltre par boîte englobante avec marge de 1 mm. Les triangles des
faces solides, transformés dans le repère du robot, ont été découpés suivant les six plans du
prisme X [29, 93], Y [0, 430], Z [−109, −48]. Le tableau donne les bornes **de la portion
interceptée** pour chaque pièce, en mm. Une même ligne peut regrouper plusieurs zones disjointes.

| Pièce dans le trajet initial | X | Y | Z |
|---|---:|---:|---:|
| Plaque `chassis_base` | 29 à 93 | 2,50 à 7,50 | −109 à −48 |
| Berceau moteur gauche | 29 à 78 | 7,50 à 12,50 | −55 à −48 |
| Panneau de dos | 42 à 93 | 7,50 à 337,50 | −109 à −106,35 |
| Plexi du toit | 29 à 93 | 337,50 à 340,50 | −109 à −48 |
| Rail mobile MGN12 du tiroir | 66,02 à 77,98 | 166,22 à 174,22 | −79 à −48 |
| Chariot du tiroir | 66 à 92 | 172,22 à 198,22 | −62,33 à −48 |
| Colonne 2020 du monte-Graal | 49 à 69 | 7,70 à 307,70 | −105 à −85 |
| Rail MGN9 du monte-Graal | 42,50 à 49 | 54 à 304 | −99,50 à −90,50 |
| Chariot MGN9H | 39 à 47 | 55,68 à 96,32 | −105 à −85 |
| Fourche | 29 à 42 | 56 à 105 | −105 à −48 |
| Support de poulie basse | 39 à 69 | 44 à 90 | −104 à −54 |
| Poulie basse | 34 à 44 | 63,50 à 86,50 | −77,50 à −54,50 |
| Courroie | 36 à 42 | 64,37 à 325,63 | −76,68 à −55,32 |
| Support haut `support_ax12_graal` | 39 à 85 | 276 à 310 | −104 à −53,60 |
| Servo ST3215 | 41,65 à 84,09 | 279,89 à 325,11 | −78,36 à −53,64 |
| Poulie haute | 34 à 44 | 303,50 à 326,50 | −77,50 à −54,50 |
| Graal actuel, au sol (pièce remplacée dans la variante) | 29 à 32 | 0 à 135 | −105,35 à −48 |

**[calculé à partir des triangles]** Une avance de **40 mm** du tiroir amène l’arrière du rail
de Z −79 à −39, soit **9 mm** devant la limite du passage. Pour le chariot, la marge est de
25,67 mm. Une seconde coupe sur X [33, 97], avec ces deux pièces translatées numériquement
de +40 mm en Z, conserve les obstacles de la plaque, du berceau, du dos, du toit et du
monte-Graal. Cette vérification porte sur les deux pièces et leur position finale. Le balayage
de la pince complète, de ses câbles et du futur support reste à faire.

**[hypothèse de conception]** Pour une montée rectiligne à cet endroit, il faudrait ouvrir
la plaque, le dos et le toit, reprendre l’appui bas pour dégager le berceau, et déporter le
guidage et la transmission du monte-Graal. Une avance temporaire du tiroir pourrait éviter
de déplacer son rail. Il faudra réserver l’appui du pied en haut de course, vérifier que
l’arbitre peut retirer le Graal, puis vérifier la rentrée du tiroir et la projection du robot
dans la salle du trône. La position de dépose est disponible. Le mécanisme qui y amène le
Graal reste à concevoir si l’équipe choisit cette variante.

## 11. Dépose sur le plexi fixe avec un Graal compact

**Proposition pour le robot principal.** Lever le Graal à l’extérieur du dos, le tirer vers
l’avant juste au-dessus du plexi, le poser puis continuer à tirer les dents à vide. Le toit
existant porte le poids. Le Graal se retire verticalement à la main. Cette trajectoire garde
le tiroir rentré et évite d’ouvrir un puits de la taille du Graal à travers le robot.

### Graal et fourche

**[hypothèse de fabrication]** Enveloppe de **61,5 × 61,5 mm en plan et 66 mm de haut**.
Une coque carrée évoquant un petit reliquaire donne une face identifiable au public.
Le décor peut être affleurant. Sous la base, deux rainures ouvertes vers l’avant ont
4,5 mm de hauteur et environ 9 mm de largeur. Les bandes de semelle de part et d’autre
portent sur la table puis sur le plexi. Deux dents en acier de 6 × 2 mm entrent par l’avant.
Un bossage de 0,7 mm sur une dent entre dans une empreinte de 0,9 mm lorsque la fourche
prend le poids. Il entraîne le Graal pendant la translation et se dégage à la dépose.
Une entrée chanfreinée et un gabarit de placement au départ sont à essayer.

Au-dessus de l’empreinte la plus profonde, il reste **60,6 mm de hauteur** sur 61,5 mm de côté.
Préserver le cube dans la silhouette extérieure après arrondis, retrait d’impression et décor.
La FAQ 300 renvoie aux dimensions de l’action E.2. Le minimum de 150 mm des PAMI est levé
pour ce choix de forme. [Règlement du thème, E.2.b](https://www.eurobot.org/wp-content/uploads/2026/10/Eurobot2027_Rules_FR.pdf) · [FAQ 300, réponse de Droop](https://www.eurobot.org/faq/300/clarification-regarding-sima-and-grail-height-requirements)

### Cycle et mobilités

Le robot garde la fourche rangée pendant le jeu des pierres et le recalage arrière.
Dans la salle du trône, à distance du Graal, il ramène à vide la fourche en position basse.
Il recule ensuite pour engager les dents sous le Graal et s’arrête. Tout le cycle chargé se
déroule robot immobile. Les cotes ci-dessous sont des consignes nominales dans le repère ROBOT.
Le dessus de dent exclut le bossage. X du centre du Graal vaut +66,2 mm.

| Étape | Centre Z du Graal | Bas du Graal Y | Dessus des dents Y | Pointe des dents Z |
|---|---:|---:|---:|---:|
| Engager par recul | −143 | 0 | 3,5 | −160 |
| Prendre le poids puis lever derrière le dos | −143 | 0 → 343 | 4,5 → 347,5 | −160 |
| Rentrer horizontalement de 66,4 mm | −143 → −76,6 | 343 | 347,5 | −160 → −93,6 |
| Descendre à Z constant | −76,6 | 343 → **340,5** | 347,5 → **343,8** | −93,6 |
| Retirer les dents vers l’avant de 51,6 mm | −76,6 | **340,5** | 343,8 | −93,6 → **−42** |

**[calculé]** Le Graal franchit le bord avec 2,5 mm de jeu dessous. Le point haut de la
fourche proposée est à 348,2 mm, bossage compris. Le Graal touche le plexi quand le dessus
des dents atteint 345 mm. La course supplémentaire de 1,2 mm dégage le bossage. Pendant le
retrait, les dents passent à 1,3 mm au-dessus du plexi et le bossage à 0,5 mm sous le plafond
de la rainure. À la fin, les pointes sont 3,85 mm devant la face avant du Graal. Son sommet
est alors à **406,5 mm**, après un maximum de **409 mm** pendant le transfert.

**Deux translations guidées, une seule coordonnée motrice possible.** Les glissières Y et Z
gardent les dents horizontales. Une commande mécanique commune peut imposer leurs positions
successives, avec un palier de hauteur pour la rentrée et un palier de profondeur pour la dépose.
Une réalisation à étudier utilise le ST3215 existant, deux cames à rainure sur un arbre commun,
deux galets et des transmissions par câbles en traction opposée. Exemple de loi sur un aller
de l’arbre, avec accélération et décélération à chaque transition :

| Angle de l’arbre | Sortie Y de la fourche | Sortie Z |
|---|---|---|
| 0 à 175° | monter de 344 mm | fixe |
| 175 à 245° | palier haut | avancer de 66,4 mm |
| 245 à 275° | descendre de 3,7 mm | fixe |
| 275 à 330° | palier bas de dépose | avancer de 51,6 mm |

L’arbre reste en fin d’aller pendant le match. La course inverse se fait à vide avant la
prise suivante, après enlèvement du Graal. Les 206 mm du chariot actuel exigent une nouvelle
transmission pour atteindre 344 mm en sortie (par exemple un étage télescopique mouflé 2:1
sur 172 mm). Un chariot simple sur le rail actuel ne couvre pas la course. Les cames, rapports,
rails, renvois, butées et fixation des gaines restent à implanter. Une variante à deux moteurs
commande directement les mêmes glissières et permet de régler chaque cote au banc.
La version à cames minimise le nombre d’axes commandés pour ce cycle imposé. Le choix industriel
entre les deux dépend du jeu mesuré et du volume réel des transmissions.

**[calculé, première estimation du couple]** Avec une loi de levée douce
`3u² − 2u³` sur 175° et 250 g de masse verticale équivalente en sortie **[hypothèse]**,
le couple gravitaire maximal ramené à l’arbre vaut
`0,25 × 9,81 × 0,344 × 1,5 / (175π/180) ≈ 0,41 N·m`. Mesurer la masse mobile réelle,
le rendement, le frottement et le courant avant de dimensionner le moteur et les cames.
Le guidage télescopique doit garder tous ses éléments sous 350 mm, à la prise comme au sommet.

### Contrôles sur le robot

**[mesuré sur triangulation]** Même assemblage et avertissement d’ouverture qu’au § 10.
Balayages par volumes continus, bornes incluses, sur les occurrences de pièces actives
dans la configuration enregistrée. Pour la pose, test 0,01 mm au-dessus du plexi pour
distinguer le contact voulu d’un obstacle. Le rectangle final a pour bornes X [35,45 ; 96,95],
Z [−107,35 ; −45,85]. La face supérieure du plexi est présente sous les 3 721 points d’une
grille de pas 1 mm centrée sur cette empreinte (±30 mm). En recherchant le meilleur jeu minimal
dans la fenêtre arrière gauche au pas de 0,1 mm, avec anneau Ø112, interrupteur à X 99 et dos à
Z −109,3, on obtient **environ 1,95 mm** de jeu minimal au placement retenu.

| Volume balayé | Résultat |
|---|---|
| Graal derrière le dos pendant toute la levée, Z −173,75 à −112,25 | Libre. La face du Graal la plus proche du dos est à environ 2,9 mm du panneau. |
| Graal pendant les 66,4 mm de translation puis la descente sur le toit | Libre jusqu’au contact prévu. Le mât, l’anneau LED et l’interrupteur restent hors du volume. |
| Dents et pont pendant le transfert et le retrait sur le toit, majorant X 57 à 81, Y 341,8 à 348,2, Z −160 à +17 | Libre dans la CAO existante. |
| Dents et pont pendant la levée, majorant X 57 à 81, Y 1,5 à 348,2, Z −160 à −101 | Recoupe le dos, ses vinyles, les bords de plaque et de toit et le profilé de l’ancien monte-Graal. Prévoir des passages locaux pour la fourche et reprendre la colonne. La forme exacte des passages dépend du pont et de sa liaison au guidage. |

**[calculé sur la CAO]** Enveloppe convexe en plan des boîtes des pièces de ROBOT, ancien
monte-Graal exclu, tiroir en position enregistrée. En ajoutant le rectangle de la nouvelle
fourche, le majorant vaut **1 125,5 mm rangée** et **1 144,7 mm** sur toute la séquence de
dépose (Graal exclu, général F.3 et FAQ 5). Dans cette séquence, le rectangle englobant
mesure 330,2 × 309,2 mm hors Graal. Le positionnement dans la salle du trône doit aussi
contenir le Graal pendant l’approche. Les limites de départ et déployée restent à contrôler
avec tous les éléments du nouveau mécanisme et la pince principale dans ses autres positions.

### Ce qui décide du prototype

1. **Prise au sol.** Mesurer l’erreur relative à l’entrée puis essayer le centrage décrit
   ci-dessous avant de figer la fourche ou les cames.
2. **Transfert sous charge.** Reproduire le dernier tronçon à l’échelle 1 avec le plexi de 3 mm
   et le Graal imprimé. Vérifier sur les semelles la reprise du poids par le toit, le
   dégagement du bossage et le retrait complet sans entraîner le Graal. Les 0,5 mm de jeu
   vertical et ~2 mm latéraux incluent le jeu des glissières, la flèche et les tolérances.
3. **Implantation.** Vérifier la course du guidage, les câbles, le pont et ses découpes, la
   tenue des appuis de toit et le centre de gravité par rapport aux dents. Refaire le balayage
   de l’ensemble, le périmètre, les efforts et la hauteur de chaque pièce mobile sous charge.
4. **Perception et fin de match.** Le Graal traverse le plan LiDAR à 379,8 mm. Vu du centre
   du robot, son rectangle final sous-tend environ **46°** (de 18° à 65° depuis l’arrière
   vers la gauche, calcul sur les coins). Mesurer le masque réel du capteur avec le Graal posé
   et contrôler séparément la visibilité de la balise adverse.
   La séquence chargée se termine après le retour, dans le château (thème E.2.b et E.3).

### Tolérance de prise et position du Graal sur la fourche

**[calculé]** Une dent de 6 mm centrée dans une rainure de 9 mm laisse **1,5 mm par côté**.
La pointe entre d’environ 48 mm depuis la face avant du Graal. Avec les axes alignés à
l’entrée et 2° de lacet relatif, l’écart atteint déjà 1,7 mm en bout d’engagement. Dans
l’ancienne stratégie, un recalage trop tôt dans le tour avait laissé **24 mm latéraux**
à l’enfourchage en simulation et le robot avait poussé la palette (ADR-060, amendement du
29 octobre). Le premier relevé sur table doit porter sur l’écart **entre le Graal et la
fourche au moment du recul**, après la pose au gabarit et le dernier recalage. Un seul mur
donne une référence de cap et de distance normale. La position le long du mur reste à établir.

**[hypothèse pour le banc]** Essayer **±25 mm de décentrage et ±5° de lacet combinés**.
Pour le carré de 61,5 mm, l’ouverture libre minimale à l’entrée vaut alors
`2 × 25 + 61,5 × (cos 5° + sin 5°) = 116,6 mm`. Retenir **120 mm entre les joues**
pour la maquette. Cette cote laisse passer les coins au premier contact. La profondeur
de guidage et le frottement sur le tapis déterminent si le Graal s’aligne ou fuit devant le robot.

Placer les pointes en retrait dans deux joues évasées. Les joues prennent d’abord les flancs
bas du Graal, puis une face latérale de référence et une butée de profondeur donnent son
orientation et sa position par rapport aux dents. Une joue légèrement souple peut appliquer
la pièce contre la référence. Tester aussi une prise avec le Graal préparé dos à la bordure,
qui fournit une réaction au recul. Cette variante demande de vérifier la place pour les joues,
la rotation de départ dans les deux camps et le retrait vertical sans coincement.
Après centrage, la fourche doit conserver la position et le cap jusqu’au toit. Un contact
de fond de prise déclenché par le Graal peut autoriser la levée après vérification au banc
qu’une prise de travers ou sur une seule dent ne donne pas le même signal.

**[budget d’essai]** Viser une erreur de centre dans le plan ≤ 0,5 mm et un lacet résiduel
≤ 1° sur la fourche. À 1°, un coin se déplace d’au plus 0,76 mm par rotation. Avec 0,5 mm de
translation, environ 0,69 mm des 1,95 mm de jeu nominal au toit restent pour les autres écarts
dans le plan. Le jeu vertical au dégagement du bossage se vérifie séparément.

Sur tapis réel, filmer de dessus les retours au Graal et mesurer décentrage, cap et profondeur.
À la maquette, croiser les décalages (0, ±25 mm) et les angles (0, ±5°), répéter chaque cas
dans les deux sens, puis lever de quelques millimètres. Relever les prises franches, les
pièces poussées, les engagements sur une seule dent et la pose relative après la levée.
Si le Graal fuit, revoir d’abord la butée ou son emplacement de départ. Si la capture réussit
mais que la dispersion consomme le jeu du toit, rechercher une surface de dépose plus dégagée.
Les guides élargis demandent leur propre contrôle de balayage, de périmètre et de recalage arrière.

## 12. Audit de la prise à pion circulaire et tête flottante

**Décision du 25 novembre 2026 : prototyper la prise et le lâcher sur table.** La géométrie
corrigée admet le transfert d’un Graal tourné à n’importe quel angle autour de la verticale
et sa dépose sur le plexi fixe. Trois points conditionnent le passage en CAO détaillée :
l’engagement du pilote malgré les jeux, le centrage sur le tapis avec un Graal léger et
le rangement des joues avant le recalage arrière. La fiabilité sur le robot reste à mesurer.

L’audit porte sur cette variante du § 11. Il distingue les dimensions **proposées**, les
résultats **calculés sur la CAO chargée** et les essais **à faire**. Toutes les cotes sont
en mm, dans le repère ROBOT du § 0. La hauteur locale `h` part du dessous de la semelle.

### 12.1 Corrections apportées à la proposition initiale

| Vérification | Résultat de l’audit | Cote ou disposition retenue pour la maquette |
|---|---|---|
| Centrage avant emboîtement | Un col Ø12 poussé au fond d’un U de 15 peut finir à **1,5** du centre. Un pilote Ø20 n’entre dans Ø22 qu’à **1,0** du centre au plus. Le contact de fond peut donc être vrai pendant que le pilote monte sur la lèvre. | Garder une entrée évasée. Finir par une gorge de **13,2** et un fond demi-circulaire R6,6 concentrique au lamage. |
| Retrait complet | Sur l’axe initial X 72, le flanc gauche de la selle de 34 de large descend à X 55. En fin de retrait, **la matière du flanc coupe l’anneau LED** dans la bande X [55, 56], Y [342,7, 344,7], Z [−2, 10]. Le Graal seul passait. | Axe de levée et de dépose à **X 74**, selle de **30** de large, X [59, 89] une fois centrée. Garder les grandes joues en bas. |
| Erreur de cap pendant le recul | Sur 62 de guidage, un écart relatif de trajectoire de 5° peut ajouter 5,42 latéralement. Avec un décentrage de 25 à la bouche, on atteint **30,42**, au-delà de la course ±30 envisagée. | Glissière à **±34 utiles**, à vérifier après montage des butées. Conserver ±25 et ±5° combinés comme cible d’essai. |
| Liaison au robot | Une liaison qui traverserait le dos en suivant tout le débattement latéral empiète aussi sur un montant 2020 du châssis. | Étudier un passage centré dans le dos et porter le débattement X côté extérieur. Dessiner la fixation et le rangement avant de découper. |

### 12.2 Interface du Graal et de la selle

**[hypothèse de fabrication]** Conserver le Graal compact. Son cube supérieur de 61,5 de
côté commence à h 10,5, pour une hauteur totale de **72**. Arrondis, décors et retrait
d’impression doivent préserver le gabarit du cube de 60. Toutes les surfaces qui orientent
la prise sont circulaires. Le lacet du Graal est libre ; le cap du robot intervient encore
dans sa trajectoire d’approche.

| Pièce | Géométrie et fonction |
|---|---|
| Semelle | Disque Ø44, h 0 à 1,3, revêtement antidérapant sec **compris**. Seule surface portant le Graal sur le tapis puis le toit. |
| Col, pilote et épaulement | Col Ø12 de h 1,3 à 5,2. Pilote Ø20 de h 5,2 à 6,2, entrée légèrement chanfreinée. Épaulement Ø32, face porteuse à h 6,2. Mesurer masse et position du centre de gravité avec le décor fini. |
| Selle | Épaisseur 2, largeur extérieure 30, convention de balayage Z relatif [−22, +16] autour du centre du lamage. Entrée ouverte vers l’arrière, gorge terminale de 13,2 sur au moins les 12 derniers mm avant son centre, puis fond R6,6. Lamage Ø22 profond de 1,25 sur la face supérieure, concentrique au fond du U. |
| Guides bas | Bouche de 80 au niveau du col. Pour le tracé d’essai, bords intérieurs du V de (±40, −62) à (±14, −20) en (X, Z) relatifs. Les joues passent entre semelle et pilote. Leur bord le plus proche de la semelle centrée se trouve à 24,4 de son axe, pour un rayon de semelle de 22. |

**Budget d’emboîtement proposé pour la pièce réelle.** Avec gorge 13,2 ±0,1 et col 12 ±0,1,
le décalage maximal au contact du fond arrondi vaut 0,70. Avec pilote 20 ±0,05 et lamage
22 ±0,05, la désaxation admissible minimale vaut 0,95. Allouer au plus **0,10 au total**
aux défauts radiaux de concentricité col/pilote et U/lamage. Il reste **0,15** pour la
déformation et les autres écarts à l’emboîtement. Ce calcul suppose un col arrivé au fond.
Relever les diamètres et les centres réels, y compris après ébavurage. Si ce budget est
inaccessible à l’impression, essayer un pion rapporté usiné et une selle usinée avant
d’augmenter le jeu de toute la prise.

La charge verticale doit passer de l’épaulement à la **face supérieure** de la selle.
Le pilote haut de 1 laisse 0,25 au fond du lamage. À titre de budget, pilote 1 ±0,05,
profondeur 1,25 ±0,05 et épaisseur 2 ±0,05 donnent **0,15 minimum** au fond et **0,65
minimum de matière** sous le lamage là où subsiste la lèvre. Contrôler au bleu le contact
sur les deux plages porteuses, la lèvre après cycles et la hauteur utile du pilote après
chanfrein. Sa retenue horizontale suppose l’épaulement en appui. Un choc vertical ou un
appui sur une seule lèvre peut déchausser la pièce.

### 12.3 Cycle, mobilités et jeux verticaux

| État | Position et action | Preuve attendue |
|---|---|---|
| Jeu et recalage | Selle centrée, guides rangés. Sortir la station seulement pour la prise, tiroir rentré. | Les deux leviers arrière atteignent la bordure avant toute pièce de la station. |
| Capture au sol | Recul lent. La bouche reçoit le col, la tête coulisse en X, le col atteint le fond du U. Selle entre h 2,2 et 4,2. | Contact de fond puis arrêt dans la course disponible. Vérifier qu’un choc sur une joue ne donne pas le même verdict. |
| Prise de poids | Monter de 2 jusqu’à l’appui à h 6,2, puis faire un bref levage de contrôle à Z −157. | Confirmer que le pilote est engagé et le Graal porté, y compris lors d’un essai de faux siège. Choisir le témoin de présence/assise au banc. |
| Recentrage et levée | Conserver le décalage X au décollage. Quand le bas de la semelle dépasse les joues (cible Y ≥ 6 si leur sommet est à 4,2), les rampes ramènent la selle à X 74. Monter jusqu’à **Y 342,5 sous la semelle**. | Le centrage atteint une butée connue avant la translation Z. La semelle traverse l’ouverture malgré les erreurs de centrage. |
| Transfert | À hauteur constante, centre Z −157 → −64 (**93**). Dessus de selle à **348,7**, sommet du Graal à **414,5**. | Vérifier toutes les pièces mobiles et leurs fixations sous 350 en charge. |
| Dépose | Descendre de **4** à Z constant. Après les 2 premiers mm, le pied porte à **340,5** sur le plexi et le sommet est à **412,5**. Descendre encore de 2 pour dégager le pilote. | Interdire le retrait horizontal tant que le pilote peut accrocher. |
| Retrait et fin | Selle entre Y **342,7 et 344,7**. Avancer le centre du lamage de −64 à **+4**, soit **68**. La pointe finit à Z −18, à 2,51 devant le corps, même tourné à 45°. | Graal immobile, soulevable à la main, fourche libre et en position stable après extinction des actionneurs. |

**[calculé]** À la prise et au retrait, les jeux nominaux sont **0,9 au-dessus de la semelle**
et **1,0 sous le pilote**. Durant le transfert, le pied franchit le plexi avec **2,0** de jeu
et la selle atteint **1,3 sous 350**. Affecter séparément à chaque jeu les variations du
tapis ou du toit, l’assiette du robot, les tolérances, le jeu des glissières et la flèche en
charge. À 157 du centre, **0,33° de tangage représente à lui seul 0,9** de variation
verticale. Mesurer aux deux extrémités du débattement X et sur le robot chargé. Si nécessaire,
référencer la hauteur d’entrée localement par un patin suiveur limité à la prise basse.

La selle parcourt **344,5** verticalement depuis sa position d’entrée. Un mouflage 2:1
demanderait 172,25 de course primaire, à comparer aux 206 disponibles dans la CAO actuelle.
La tête a deux translations Y/Z séquencées et une translation X passive. Il faut aussi
réaliser le maintien du décalage de départ, le centrage et le réarmement des joues rangées.
Un seul moteur pour l’ensemble reste une hypothèse d’architecture. Mesurer les efforts,
le jeu de transmission, la vitesse et la tenue hors tension avant de dimensionner les cames.

**Efforts à mesurer.** Pour une masse verticale équivalente de 250 g et la loi de levée du
§ 11 (344,5 mm sur 175°), la contribution maximale de la seule pesanteur à l’arbre commun
serait de **0,415 N·m**. Ajouter frottements, accélération, rendement du mouflage et effort
de recentrage. Pendant la phase de rampe, une résistance latérale mesurée `Fx` ajoute à la
levée une force idéale `Fx × |dX/dY|`, avant frottement au galet. Comparer le couple et
la durée en charge au fonctionnement continu mesuré du ST3215. Vérifier que le poids
ne peut pas entraîner la descente lors d’une coupure. Au sol, une force horizontale `F`
appliquée à la hauteur `h` doit conserver `F × h < m × g × (22 − e)`, avec les longueurs
en mm et `e` le décentrage du centre de gravité vers le bord. En levée, utiliser le
polygone d’appui réel de l’épaulement sur la selle et vérifier le basculement sous freinage.

**Exemple de freinage [hypothèse].** À 40 mm/s, 50 ms de latence et 300 mm/s² de
décélération, le robot parcourt encore **4,7 mm** après le signal
(`v × latence + v²/(2a)`). Un simple contact déclenché en butée rigide reporterait cet
effort sur le pion. Mesurer la latence réelle puis choisir une détection en amont, une
course amortie ou une vitesse d’approche compatible avec la distance disponible.

### 12.4 Vérification spatiale sur l’assemblage

**[mesuré sur triangulation, 25 novembre]** `mechanical/ROBOT.SLDASM`, révision
`52c253b`, configuration `Default`, pose enregistrée, ouverture silencieuse en lecture seule.
Avertissement 32 (reconstruction demandée). Inventaire des **188 occurrences de pièces
actives**, boîtes englobantes pour le préfiltre. Extraction de 35 353 triangles de 33
occurrences dans les deux régions d’intérêt (arrière du robot et toit). Aucune erreur de
lecture. Conserver les composants masqués actifs. Exclure l’ancien `monte_graal` du test de
la variante et signaler séparément les pièces à remplacer. Les liaisons neuves, câbles,
déformations et positions non enregistrées restent à modéliser.

**Méthode pour refaire le contrôle.** Transformer les triangles dans ROBOT (§ 0). Pour un
corps de révolution, couper suivant les hauteurs extrêmes, projeter en XZ, puis soustraire
le rayon à la distance minimale entre les faces projetées et le segment parcouru par le
centre. Le rayon **43,49 = 61,5/√2** enveloppe le carré à tout lacet. Pour la selle et les
guides, couper les faces contre les six plans du prisme balayé. Un résultat libre sur un
majorant continu couvre les positions intermédiaires du volume décrit.

| Test, avec les cotes corrigées | Résultat nominal |
|---|---|
| Graal à Z −157, centre X de 40 à 108, toute la levée | Le carré garde **4,06** devant le vinyle du dos, la partie basse majorée par Ø44 garde **25,55**. Le mouvement X est couvert même avant le recentrage. |
| Transfert et dépose à X 74, Z [−157, −64] | Corps carré, Y [351, 414,5] : **6,29** du vinyle du mât. Pied majoré par Ø44, Y [340,51, 353] : **3,04** de l’interrupteur. Le seuil 340,51 écarte le contact voulu avec le plexi. |
| Surface porteuse, centre (74, −64) | Centre dans une face triangulée à Y 340,5. Sur l’union des faces supérieures coplanaires, l’arête de bord la plus proche est à **26,67**. Le disque entier Ø44 porte sur le plexi existant avec **4,67** de marge au bord ou à un évidement. Refaire le test après toute découpe. |
| Selle mobile en levée, X [25, 123], Y [2,2, 348,7], Z [−179, −141] | Aucun triangle intercepté, pour toute la course X. |
| Selle centrée sur le toit, X [59, 89], Y [342,7, 348,7], Z [−179, +20] | Aucun triangle intercepté. Jeu latéral au moins **3,02** côté anneau LED et **10** côté interrupteur dans cette bande. La selle initiale de 34 à X 72 heurtait l’anneau. |
| Joues déployées au sol, majorant X [−3, 151], Y [2,2, 4,2], Z [−221, −176] | Libre vis-à-vis du robot existant. La sortie du pied entre les joues et le rangement à vide doivent être testés dans le nouvel assemblage. |
| Liaison de principe entre selle et dos, Z [−141, −96] | Si la liaison suit X dans [35, 113] sous Y 55, le majorant intercepte le dos, la plaque et le montant arrière gauche. Avec un passage centré X [69, 79], sur toute la levée, restent le dos et ses vinyles, la plaque et le toit, ainsi que la colonne de l’ancien monte-Graal à reprendre. |
| Volume pour étudier le coulisseau transversal bas à l’extérieur, X [−3, 151], Y [1,8, 8,5], Z [−134, −116] | Libre vis-à-vis des pièces existantes. Il reste à vérifier les attaches, la rigidité, le recouvrement avec les nouvelles pièces et la position repliée. |

Le décalage améliore le retrait au prix de 2 mm côté pied/interrupteur (5,04 à X 72).
Conserver **au moins 1 mm** après cumul des défauts en plan est une cible de banc :
l’erreur totale de position et de forme doit alors rester sous **2,0** environ dans la
direction critique. Inclure le jeu pilote/lamage sous traction, le centrage par rampe,
le positionnement de l’interrupteur et le jeu du guidage. Mesurer le centre effectif du
Graal après la translation chargée.

### 12.5 Contraintes de match et intégration

- **Règles.** E.2.b donne les dimensions minimales propres au Graal et la dépose sur le toit
  au-dessus de 300, libre de contrôle ou de fixation. La selle quitte entièrement la prise.
  Le Graal peut dépasser 350 dans les zones prévues si la balise adverse reste dégagée ;
  les actionneurs restent sous 350. Peser la pièce finie et vérifier sa forme et les autres
  contraintes de construction applicables (général F.7). [Thème officiel, E.2](../docs/reglement/Eurobot2027_Rules_FR.pdf) · [FAQ 300](https://www.eurobot.org/faq/300/clarification-regarding-sima-and-grail-height-requirements) · [FAQ 318](https://www.eurobot.org/faq/318/actuator-contact-passive-recess-and-roof-definition)
- **Périmètre, départ et recalage.** Enveloppe convexe des coins des boîtes en plan des
  188 occurrences, ancien monte-Graal exclu, tiroir rentré. Avec la seule selle rangée
  (X [59, 89], Z [−18, 20]), le majorant vaut **1 125,5**. Avec le majorant déployé des
  organes étudiés X [−3, 151], Z [−221, 20], il vaut **1 257,9**. Les limites sont 1 200
  au départ et 1 400 déployé. Le guide bas atteint Z −221 alors que les palpeurs arrière
  travaillent vers −113 : il doit se ranger pour le recalage. Refaire les périmètres avec
  la station complète, ses fixations et les combinaisons accessibles du tiroir. [Général F.3](../docs/reglement/Eurobot_General_Rules_SR_FR.pdf)
- **Placement.** Empreinte englobante pendant la dépose, dans la pose étudiée : **330,2 ×
  370,1**, à placer dans la salle de 500 × 500. Le bout des guides descend en plan jusqu’à
  64 derrière le centre du Graal. Laisser ce dégagement vers la bordure, plus la course de
  freinage et les erreurs d’approche. Un Graal posé directement dos à la bordure empêcherait
  ces guides longs d’atteindre le pion. Vérifier pour les deux camps le gabarit de préparation,
  le dégagement de la séquence de départ, le recul et le retour complet (thème D.3, E.2 et E.3).
- **Perception.** Le carré traverse le plan LiDAR à 379,8. Depuis le centre du mât,
  son disque circonscrit à la pose sous-tend **52,8°** autour d’une direction à **49,1°**
  de l’arrière vers la gauche. C’est un majorant du secteur occulté selon le lacet. Mesurer
  le scan en charge et la visibilité de la balise adverse indépendamment. Effectuer la levée
  après le retour, robot arrêté dans le château. [Règles et références F.6/E.2](../docs/reference/reglement-2027.md)
- **Commande.** Le `robot.yaml` courant (schéma 7) décrit encore le robot sans ce mécanisme.
  Prévoir les états rangé, prise confirmée, recentré, posé et retiré. Conserver le temps
  d’arrêt et d’extinction à 100 s. Une prise manquée ne doit pas entraîner une levée à
  l’aveugle ni compromettre le retour. Vérifier le comportement sur perte d’alimentation
  ou arrêt d’urgence en haut et en cours de levée. [Configuration du robot](../software/ros2_ws/src/galileo_config/config/robot.yaml)

### 12.6 Essais de décision

| Risque | Essai, mesure à conserver | Critère proposé |
|---|---|---|
| Le pion pousse ou renverse le Graal | Mesurer sur le tapis l’effort de mise en glissement du Graal le plus léger et l’effort au pion pour déplacer la tête jusqu’aux deux butées, ressort, guides et câbles montés. Filmer le recul et l’arrêt. | L’effort transmis au Graal reste sous son seuil de glissement et de basculement avec la dispersion observée. Aucun déplacement qui empêche l’assise. |
| Faux contact de fond ou coincement en Y | Mesurer les jeux d’entrée robot chargé sur le tapis. Essayer col à fond, pion sur une lèvre, contact sur une seule joue et arrivée en butée de X. Enregistrer contact, position de levée et présence réelle du Graal. | Seul un engagement complet autorise la montée au-delà du petit levage de contrôle. Arrêt et dégagement sur défaut, temps borné. |
| Capture insuffisante ou freinage trop long | Combiner −25, 0, +25 de décentrage avec −5°, 0°, +5° de cap, angles du Graal 0°, 22,5° et 45° puis orientations libres. Répéter en changeant sens du jeu, pose au gabarit, masse et état du tapis. Comparer tête libre et bloquée. | Succès = prise, levée, recentrage, transfert et libération au premier passage. Consigner les échecs par phase. Mesurer la course à partir du déclenchement, y compris latence et freinage, et la comparer à la course réellement disponible. |
| La semelle accroche une joue, la rampe force ou le pilote saute | Partir des deux butées X, mesurer l’altitude de sortie des joues, la position X finale, le courant, la flèche et les accélérations. Vérifier aussi la descente de réarmement à vide. | Sortie libre avant correction X, engagement conservé en charge, arrivée en butée de centrage avant rentrée Z. |
| Selle déformée, lamage maté, Graal traîné au retrait | Cycles avec la masse maximale réelle sur un plexi de 3, outil de mesure de hauteur et gabarit 350. Relever le jeu résiduel, la portée de l’épaulement, la répétabilité finale et l’usure des lèvres. | Le toit reprend tout le poids, le pilote se dégage, la selle sort, la pièce reste en place et se retire librement à la main. Tous les mobiles respectent la hauteur pendant tout le cycle. |
| Mécanisme incompatible avec le reste du robot | Balayage de la CAO reconstruite guides rangés/déployés, X aux limites et recentré, Y/Z chargés et retour à vide, tiroir et câbles dans leurs positions accessibles. Essai chronométré dans les deux salles, avec recalage et coupure de courant. | Périmètres, détection, libre accès au BAU, placement et délai de fin de match tenus avec le mécanisme complet. |

**Validation de « quasiment toujours ».** Mesurer d’abord la distribution des poses d’arrivée
sur le robot. Si l’équipe fixe la cible à **99 % au premier passage**, 299 cycles indépendants
et représentatifs sans échec donnent une borne inférieure unilatérale à 95 % de 99 %
(`0,05^(1/299)`). Les essais aux limites servent à faire apparaître les défauts et doivent
être consignés séparément de cette campagne. Aucun essai physique de cette variante n’a
encore été effectué.

## 13. Graal dos à la bordure : vérification sur la CAO (8 décembre 2026)

**Idée vérifiée.** Prendre le Graal sans dépendre de l'odométrie. L'équipe le pose dos à la
bordure ouest de la salle du trône (x de 0 à 0,5 m). En fin de match, le robot recule jusqu'à
ce que ses deux leviers arrière touchent la bordure (recalage de l'ADR-065). La bordure fixe
x, le cap du robot et l'orientation du Graal. Il ne reste que le décalage le long du mur,
qu'un entonnoir en V dans l'encoche de la plaque doit absorber. Le monte-Graal du concept E
reste à un seul axe.

**Mesures.** `ROBOT.SLDASM` tel que dans la révision `69bac78` (dernière modification de
ROBOT, branche `cao/graal-pose-toit`), configuration `Default`, ouvert en lecture seule
(avertissement 32), jamais enregistré. 122 pièces actives dont la boîte touche l'arrière du
robot. Triangles dans le repère ROBOT, découpés dans des boîtes (méthode du § 0). Les
proximités sont relevées à environ 2 mm près.

### 13.1 Ce qui marche

| Contrôle | Résultat |
|---|---|
| Graal contre la bordure | **[mesuré]** Leviers jusqu'à Z −113,0 (gauche, X > 0) et −112,0 (droit), dos à −109,35 : le Graal occupe Z [−113 ; −52] à [−109,35 ; −48,35] selon l'enfoncement des leviers. Le pied (45 de profondeur) s'arrête de 5 à 8,65 mm avant le fond de l'encoche (−59,35) : il ne bute plus dessus, c'est la bordure qui le positionne. Le corps commence à h 21, au-dessus de la semelle des berceaux moteur (Y 7,5 à 12,5) : 8,5 mm. |
| Entonnoir en V dans la plaque | **[calculé]** Bouche ±73 au bord arrière (Z −109,3), flancs à 45°, ±34 dès Z −70,3, puis l'encoche actuelle. Il capture un Graal décalé jusqu'à **±40 mm** (24 mm vus en simulation, amendement de l'ADR-060). Le contact se fait entre 2,5 et 7,5 mm du sol : il pousse le pied sans le faire basculer. |
| Volume balayé par le Graal dans l'entonnoir (décalage ±40, pied, corps, coupe) | **[mesuré]** Libre, sauf la plaque (le V à découper), le panneau de dos et le monte-Graal (§ 13.2). Pas de vinyle du dos sous 172 mm. Le V de la plaque ne coupe que le trou fraisé de la colonne du monte-Graal (59 ; −95), retiré avec le V. |
| Panneau de dos | **[mesuré]** Fente à élargir à ±73 jusqu'à Y 172. Les vis (X ±117 à 123, Y ≈ 80 et 300) et le trou de la tirette (X ≈ 90, Y ≈ 300) restent hors de la fente. En bas, chaque demi-panneau garde 54 mm de large entre la fente et l'encoche du patin (X 127). |
| Montée du Graal poussé contre le mur (course de E, Graal posé de 195 à 365) | **[mesuré]** Libre. La coupe passe à environ 2 mm des bords de l'encoche du toit (±25), comme dans E ; son dos dépasse de 3,65 mm derrière le dos, par la fente ouverte jusqu'en haut. L'anneau LED n'est pas approché. |
| Fourche et Graal de E en haut de course, depuis l'arrivée de la batterie Einhell | **[mesuré]** Aucun contact avec le support de batterie ni avec les autres pièces. |
| Robot à la bordure en fin de match | **[calculé]** Robot de x 0 à 0,262 et de y 0,835 à 1,165 : entièrement dans la salle (10 points), tiroir rentré. |

### 13.2 Ce qui bloque

1. **La fourche de E ne tolère que ±1 mm.** **[mesuré]** Dents à X ±27 à 31, Y 96 à 104,
   pointes à Z −105 (gauche) et −100 (droite), pont avant à Z −44,35 à −40,35 ; gorges du
   Graal à ±26 (h 85 à 115). Les dents s'engagent dès que la face avant du Graal passe le
   plan du dos, 7 à 12 mm **avant** que le pied ne touche le V, et le centrage par le V ne
   s'achève qu'au contact de la bordure. Le V ne peut donc pas centrer le Graal à temps.
   **[calculé] Correction à un seul axe : deux passes.**
   - Passe 1 : fourche garée au-dessus du Graal (dents à Y ≥ 172, plus de marge vaut mieux).
     Le robot recule jusqu'aux leviers ; le V centre le Graal à ±2 mm (pied de ±32 dans
     l'encoche de ±34).
   - Passe 2 : le robot avance tout droit de 70 mm (le Graal sort de la poche à partir de
     65 mm), descend la fourche à Y 104, recule à nouveau jusqu'aux leviers, puis monte.
     Sur 70 mm en ligne droite d'équerre au mur, l'écart latéral reste sous le millimètre
     (0,6 mm pour 0,5° de cap).
   - Gorges élargies : dents à X ±23 à 27 et cou du Graal à ±18 donnent **±5 mm** de jeu,
     en gardant les épaulements à ±32. Le Graal posé bouge alors sur les dents, ce qui
     renforce l'argument « libre de toute fixation ». Avec ce jeu, élargir l'encoche du toit
     à environ ±29.
   - Coût **[hypothèse]** : environ 5 s de plus que les 6 s de E.
2. **Le guide du monte-Graal est dans le volume balayé.** **[mesuré]** Colonne (X 49 à 69),
   rail, chariot, support de la poulie basse, poulie et courroie sont entre X 34 et 69, en plein
   dans l'entonnoir. Place libre sur toute la hauteur, pour Z −109 à −85 : **X 72 à 108**
   (à gauche) et X −72 à −108 (à droite). Une simple translation ne suffit pas : à +30 et
   +32 mm, le support de la poulie basse reste de 4 et 2 mm dans le balayage, le support haut
   heurte le profilé de coin (X 110), le ST3215 l'interrupteur KCD4, et la courroie le rail
   et le chariot du tiroir (X 66 à 72, Y 172 à 183). À refaire : colonne vers X 85 à 105,
   transmission derrière ou à côté de la colonne, servo ailleurs (en bas par exemple).
3. **La séquence de départ recale à l'endroit du Graal.** **[mesuré]** Son contact ouest part
   de (0,40 ; 1,0 ; 0) et touche la bordure à y = 1,0, là où le Graal doit être pour que le
   robot finisse entièrement dans la salle. Deux possibilités : poser le Graal après la
   séquence, dans les 76 mm laissés derrière le robot à sa pose de départ (avec un gabarit) ;
   ou le poser avant, fourche garée, et laisser le contact ouest le centrer, ce qui le place
   exactement là où le robot reviendra. **[calculé]** Rayon de pivotement 0,2224 m (coins
   avant) : à la pose de départ (0,25 ; 1,0), un pivot balaierait jusqu'à x 0,028 et toucherait
   le Graal (jusqu'à x 0,061). Il faut partir tout droit vers l'est sur au moins 34 mm avant de
   tourner. `galileo_game` connaît le Graal une fois posé (`grail_placed`) ; non vérifié que
   la navigation interdise ce pivot. En fin de match, la pose d'approche (0,40 ; 1,0 ; 0)
   laisse le pivot à x ≥ 0,178.

### 13.3 À faire, dans l'ordre

1. Maquette sur table : planche découpée en V (bouche ±73, 45°), Graal imprimé, une bordure.
   Décalages 0, ±20, ±40 mm et caps 0, ±5° ; vérifier que le Graal glisse sans basculer ni
   coincer contre la bordure.
2. ~~Le V dans `chassis_base` et son DXF, avant la commande de la plaque~~ : **fait le
   8 décembre 2026** (fonction `Entonnoir du Graal`, DXF régénéré, `ROBOT` sans erreur). Trou de
   la colonne retiré, tenue calculée : 1,6 MPa au plus dans les oreilles arrière (README,
   « Plaque du châssis »).
3. ~~Guide du monte-Graal redessiné dans la zone libre~~ : **fait en décembre 2026** avec la
   variante C (§ 14) : colonne à X 98, nouveau trou dans la plaque et le toit, fente du dos
   élargie à ±73 jusqu'à Y 172 ; une tablette au lieu d'une fourche, en **une** passe.
4. Logiciel : § 14.13 (séquence en une passe, avance de 80 mm à la fin, Graal remis dans
   `robot.yaml`, départ sans pivot près du Graal).

## 14. Variante C retenue : une tablette, un Graal ouvert en C (décembre 2026)

Reprise du 18 et 19 décembre 2026 (session Claude Code, branche `cao/graal-tablette`, partie de
`main` `29b4b92` plus l'entonnoir `362f1c9`). Elle répond à l'audit `audit_pince_v2.md` et
remplace le concept E (fourche) par la **variante C** : le Graal, ouvert en C, est pris par une
seule tablette qui entre dans sa fenêtre, après centrage par l'entonnoir de la plaque, en un
seul recul contre la bordure. Un seul axe, un seul servo, aucune pièce mobile de plus.

Marques de ce chapitre : **MESURÉ** (relevé sur la CAO par l'API : volumes, boîtes, triangles,
détection d'interférences), **CALCULÉ** (reproductible à partir des cotes, scripts cités),
**ESSAYÉ** (essai physique : **aucun** à ce jour), **SUPPOSÉ** (donnée non mesurée, à
confirmer), **AVIS** (recommandation). Elles remplacent ici [mesuré], [calculé] et [hypothèse].

### 14.1 La fonction en 13 étapes

| # | Étape | Exigence | Critère retenu |
|---|---|---|---|
| 1 | Pose en préparation | Graal dos à la bordure ouest de la salle du trône, sans gêner la séquence de départ | gabarit de pose ; le robot ne le touche pas au départ |
| 2 | Départ | quitter la pose sans heurter le Graal | partir droit vers l'est ≥ 34 mm avant de pivoter (§ 13.2, point 3) |
| 3 | Approche de fin de match | revenir face à l'est, au droit du Graal | pose d'approche (0,40 ; y du Graal ; 0) |
| 4 | Recul au contact | recalage arrière ADR-065 sur les deux leviers | verdict `CONTACT_CONFIRMED` |
| 5 | Capture latérale | ramener un Graal décalé dans l'axe | ±25 mm et ±5° exigés, ±40 mm explorés |
| 6 | Centrage final | Graal dans l'axe de la tablette | \|g\| ≤ 2 mm |
| 7 | Engagement | organe porteur sous le Graal, sans le pousser ni le basculer | aucun contact avant la fin du centrage |
| 8 | Levage | 195 mm de levée, Graal stable | centre de gravité au-dessus de l'appui, pas de coincement |
| 9 | Passage du toit | coupe dans l'encoche du toit | jeu ≥ 5 mm |
| 10 | Position finale | support ≥ 300 mm, tenue jusqu'à 100 s | butée mécanique, position lue |
| 11 | Dégagement d'une prise ratée | repartir sans emporter, coincer ni renverser le Graal | tablette en bas, avancer |
| 12 | Retrait par l'arbitre | Graal bougé et retiré sans commande du robot | jeu vertical, sortie libre vers l'arrière |
| 13 | Préparation suivante | remise en place rapide, répétable | homing au démarrage, rien à régler |

### 14.2 Comparaison des architectures

| | A fourche (E, `monte_graal`) | B V + deux passes (§ 13.2) | **C tablette + Graal en C** | D col rond + selle en U | E pion + tête flottante (§ 12) | F autres |
|---|---|---|---|---|---|---|
| Capture (étapes 5 et 6) | ±1 mm (MESURÉ § 13.2) | ±40 par le V, ±5 aux dents | **145 cas sur 153 centrés à ±2 mm sur ±40 mm et ±5°** (CALCULÉ, § 14.4) | comme A : la selle engage avant la fin du centrage | ±0,9 à l'entrée (audit G14) | mâchoires : ±10 à ±20 selon l'ouverture (AVIS) |
| Engagement (7) | dents engagées 7 à 12 mm avant que le pied touche le V (MESURÉ) | après centrage, au 2e recul | **aucun contact** : la tablette passe dans la fenêtre ouverte devant et sur les côtés, 3 mm sous le plafond | contact haut : voir ci-dessous | cames et joues | contact latéral haut |
| Passes et temps | 1 | 2 (+≈ 5 s, SUPPOSÉ) | **1** | 1 ou 2 | 1 + transfert 161 mm | 1 |
| Actionneurs | 1 | 1 | **1** | 1 | 2 à 3 | 2 (axe + mâchoires) |
| Retrait (12) | glissement sur les dents | idem | glissement sur la tablette puis levée, une fois le robot avancé de 80 mm | glissement | complexe (joues) | mâchoires à ouvrir avant 100 s |
| Verdict | **rejeté** : ne centre pas | possible, plus lent | **retenu** | rejeté (même défaut que A) | rejeté (sur-dimensionné, G14) | rejetée (plus de pièces et de modes de défaillance) |

Pourquoi le centrage doit se faire **en bas** (CALCULÉ) : un Graal de 64 mm de large basculerait
avant de glisser si on le poussait latéralement plus haut que w / (2 μ_sol) = 32 / μ_sol, soit
107 mm pour μ_sol = 0,3 et 64 mm pour 0,5 (SUPPOSÉ). Le V de la plaque le pousse entre 2,5 et
7,5 mm du sol ; une selle, une fourche ou des mâchoires prendraient le Graal vers 100 mm, à la
limite du basculement. C'est ce qui disqualifie A et D en une passe, et ce que C évite : la
tablette ne touche rien tant que le V travaille.

### 14.3 Le Graal C (`graal_c_socle`, `graal_c_coupe`)

- Socle 64 × 61 mm (arêtes R3) : pied 64 × 47 × 21 (h 0 à 21) dans la gorge du V (±34), cube
  plein h 21 à 85 (**contient un cube de 60**), **fenêtre h 85 à 115 ouverte devant et sur les
  côtés**, seule une paroi arrière X ±20 × 6 mm relie le bas au chapiteau (h 115 à 135). Coupe
  tournée Ø36, h 135 à 170 (**170 ≤ 175**), en PLA soie or, vissée M3 × 18 dans un insert par le
  plafond de la fenêtre, tenon hexagonal (orientation).
- Masse ≈ 105 g (CALCULÉ : 397 cm³ de volume plein, 3 périmètres, 10 % gyroïde ; à peser).
  Centre de gravité bas (le pied et le cube plein en portent l'essentiel).
- Paroi arrière (CALCULÉ) : 40 × 6 mm, imprimée couchée sur le dos, couches dans son plan ;
  elle ne porte que le socle en traction (≈ 0,7 N) une fois levé.
- **Ruban PTFE** sur le dos et les flancs du pied (capture, § 14.4) ; **pas** sous le plafond de
  la fenêtre (c'est le frottement sur la tablette qui le retient en roulant).
- Sens (AVIS) : posé à l'envers (paroi côté robot), la capture marche encore mais la coupe
  (axe à 24 mm du dos) arrive 3,15 mm devant le fond de l'encoche du toit et la levée cale
  vers 170 mm : défaut détecté (§ 14.7), Graal laissé au sol (5 points). Marquer le dos
  (« MUR ») et poser au gabarit.

### 14.4 Capture : carte décalage × cap (`graal/source/capture_graal_c.py`)

Modèle (CALCULÉ) : plan, quasi statique ; le robot recule au cap θ jusqu'à commutation d'un
levier (1 mm d'enfoncement, SUPPOSÉ) puis pivote dessus jusqu'au cap 0 (ADR-065) ; le Graal,
dos à la bordure, décalé de e le long du mur, est poussé par le V (bouche ±73, 45°, gorge ±34,
fond −59,35, MESURÉ dans `chassis_base`). Classement : **G** centré pour tout frottement
jusqu'à 0,5 ; **F** centré si le frottement pied/plaque reste sous μ_adm = tan(45° − α/2) ;
**X** impossible (coincement, collision, ou pas centré à ±2,6 mm). Cotes lues dans
`cotes_graal_c.py` (source unique de la CAO).

Graal contre la bordure (écart 0) :

```
cap \ e    -40  -30  -25  -20  -15  -10   -5   -2    0    2    5   10   15   20   25   30   40
   -5°       X    F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F
   -3°       X    F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F
   -2°       X    F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F
   -1°       X    F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F
    0°       F    F    F    F    F    F    F    G    G    G    F    F    F    F    F    F    F
    1°       F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F    X
    2°       F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F    X
    3°       F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F    X
    5°       F    F    F    F    F    F    F    G    G    F    F    F    F    F    F    F    X
```

- **145 cas sur 153** centrés, |g final| ≤ 2,00 mm ; μ_adm de 0,36 à 0,41 dans tous les cas F.
  Avec du PETG sur de l'aluminium (μ ≈ 0,3 à 0,5, SUPPOSÉ), la marge est mince : d'où le ruban
  PTFE (μ ≈ 0,1 à 0,2, SUPPOSÉ) sur le pied.
- Échecs à e = ±40 seulement : coincement contre la bordure quand le cap éloigne le flanc
  (−40 et −2 à −5°, +40 et +2 à +5° : le flanc pousse le Graal perpendiculairement au mur), ou
  socle qui frôle le bord de l'ouverture du dos (±73) à ±1° (Graal pourtant centré).
  Carte en couleur : [`graal/vues/carte_capture.svg`](graal/vues/carte_capture.svg).
  **Exigence ±25 mm et ±5° tenue ; ±30 tenu partout.**
- Graal posé à 5 mm du mur : mêmes 145 cas sur 153, mêmes 8 échecs ; quatre cases passent de G à
  F ; jeux réduits (paroi–tablette 5,4 mm, pied–berceaux 4,4 mm).
- Jeux mini sur toute la carte : paroi du Graal–tablette 8,0 ; socle–porte-tablette 2,0 ;
  pied–semelles des berceaux 7,0 ; socle–dos 1,0 mm.
- Limites : pas de dynamique, pas de basculement, Graal glissant sans frottement sur la
  bordure (un mur qui frotte réduit μ_adm : PTFE au dos). À confirmer au banc (§ 14.11).

### 14.5 Levage, tenue et dépose

- **Engagement** (CALCULÉ) : tablette X ±20, Y 104 à 112, Z −95 à −62 ; dans la fenêtre
  (h 85 à 115) du Graal posé, 3 mm sous le plafond et 19 mm au-dessus du bas. Premier contact
  après 3 mm de course, puis le Graal pend par son chapiteau.
- **Course** 198 mm : tablette de Y 104–112 à 302–310, Graal posé de Y 195 à 365 (coupe
  24,5 mm au-dessus du plexi, 14,8 mm sous le plan du LiDAR à 379,8).
- **Stabilité** (CALCULÉ) : le centre de gravité (X 0, Z ≈ −82) est au-dessus de la tablette
  (X ±20, Z −95 à −62) tant que |g| < 20 mm ; la capture laisse |g| ≤ 2. Basculement borné à
  ≈ 9° par le toit ; jeux latéraux 7 mm (coupe Ø36 dans l'encoche ±25) et 8 à 10 mm (socle
  ±32 dans la fente du dos −40 à +42).
- **En roulant** (CALCULÉ) : vers l'avant, la paroi bute sur la tablette après 8,35 mm ; vers
  l'arrière, le frottement PETG/PETG (μ ≈ 0,3, SUPPOSÉ) tient ≈ 2,9 m/s², 3,6 fois
  l'accélération maximale (0,8 m/s²). Aucun patin silicone (la FAQ 318 n'a pas répondu sur
  les surfaces antidérapantes).
- **Retrait** (CALCULÉ) : robot à la bordure, le Graal se soulève de **7,5 mm** seulement (le
  chapiteau, X ±32, bute sous le toit de part et d'autre de l'encoche ±25 : 337,5 − 330), bouge
  de 7 mm de côté et de 8 mm vers l'avant, mais **le mur l'empêche de sortir par l'arrière**
  (0,8 mm derrière son dos). D'où la fin de séquence : **lever, puis avancer de 80 mm**. Le
  Graal glisse alors vers l'arrière : à 46,7 mm il quitte la tablette (qui sort de la fenêtre par
  l'avant), à **61 mm** son chapiteau dépasse le bord arrière du toit (Z −109,33) et il se lève
  librement (la coupe suit l'encoche, ouverte vers l'arrière ; le socle, la fente du dos,
  ouverte jusqu'en haut). Le mur est alors à 80,8 mm derrière le dos : 19,8 mm de marge. Le
  robot reste entièrement dans la salle (x ≈ 0,08 à 0,34 m pour une salle de 0,5 m, depuis
  l'empreinte −113/+146,4 de `robot.yaml`).
  Une avance de 60 mm ne suffirait pas (60,8 mm de place pour 61 nécessaires). Variante, si
  les arbitres veulent un Graal qui se lève tout droit dès qu'il quitte la tablette : élargir
  l'encoche du toit à ±35 (AVIS, non dessiné ; le basculement ne serait plus borné à 9°).

### 14.6 Guidage et transmission (`graal/monte_graal_c.SLDASM`)

| Élément | Choix | Pourquoi |
|---|---|---|
| Colonne | profilé 2020 de 330 mm (X 88 à 108, Z −105 à −85), M5 fraisée dans la plaque et dans le toit | hors du volume balayé par le Graal (X 72 à 108 libre, § 13.2) ; tenue aux deux bouts (audit G07) |
| Guidage | rail MGN9 250 mm (Y 66 à 316) sur la face gauche de la colonne, patin MGN9H | patin à 5,7 mm de chaque bout de rail aux butées : jamais sur les embouts (G08) |
| Porte-tablette | PETG, semelle sur le MGN9H (4 × M3 × 6 DIN 7984, les deux basses par une plaquette d'appui acier 24 × 6 × 1 logée à fleur), bras, tablette, oreille de courroie | une pièce, imprimée tablette sur le plateau ; la plaquette reprend les têtes au bord de la semelle (0,8 mm de matière, audit G15) |
| Courroie | GT2 6 mm ouverte, bouts serrés dans l'oreille par une mâchoire à 8 rainures (2 × M3 × 14 ISO 10642 + écrous) | serrage réel des deux bouts (G05) |
| Poulie motrice | imprimée, 28 dents (primitif 17,83, 56 mm par tour), sur le palonnier du ST3215 : **4 tétons Ø2,3** dans les trous du palonnier (couple) et M3 × 10 à la place de sa vis | interférence de 43,81 mm³ supprimée (MESURÉ : 0) ; couple transmis par formes (G04) |
| Renvoi | poulie folle imprimée sur **2 MR105ZZ**, vis-axe M5 × 20 DIN 7984, cale acier 5 × 8 × 1, rondelle ; appui imprimé de la bague intérieure | rotation sur roulements, flasque libre (G06) |
| Alignement | deux poulies sur l'axe X 98, denture Z −79,7 à −73,1, courroie Z −79,4 à −73,4 | même plan de courroie par construction |
| Tension | **faire glisser le support du servo vers le bas** (0 à 5 mm) puis serrer ses 2 M5 ; la longueur se règle à la dent dans la mâchoire | le support haut est déjà contre le toit (Y 337 pour 337,5) |

Butées réelles (pas les embouts du rail) : **basse** sur le support du servo (Y 70 à 81, sous
l'aile du porte-tablette) ; **haute** sur le support du renvoi (Y 310, au-dessus de l'aile et de
l'oreille).

### 14.7 ST3215 12 V : vérifications (calage 2,94 N·m sous 12 V, fiche Waveshare)

| Point | Valeur | Marque |
|---|---|---|
| Charge levée | Graal ≈ 105 g, porte-tablette 29 g, mâchoire 2 g, MGN9H ≈ 26 g (catalogue) : ≈ 0,16 kg, 1,6 N | CALCULÉ / SUPPOSÉ |
| Couple utile | 1,6 N × 8,91 mm = 0,015 N·m, ≈ 0,04 N·m avec frottements et marge : **1,4 % du calage** | CALCULÉ |
| Limite de couple | **10 %** (0,29 N·m) : effort sur les butées ≤ 33 N au lieu de 308 N (audit G08) ; ≈ 0,27 A au calage au lieu de 2,7 A (≈ 1,08 N·m/A) | CALCULÉ |
| Course | 198 mm = **3,54 tours** : mode multitours de la série STS (plage à confirmer sur le servo reçu) | CALCULÉ / SUPPOSÉ |
| Durée | 3,54 tours ; à 40 tr/min, 5,3 s (vitesse en charge à mesurer) | SUPPOSÉ |
| Origine | à chaque démarrage, descente lente à 10 % de couple jusqu'au calage sur la butée basse, zéro posé là ; le compte de tours est perdu à la coupure | AVIS |
| Haut | « arrivé » = position à ±2 mm du haut **et** calage sur la butée haute ; calage ailleurs = défaut, redescente, Graal abandonné (audit G09) | AVIS |
| Tenue à 100 s | servo alimenté : maintien en position contre la butée haute. Hors tension : tenue du réducteur **inconnue** (≈ 0,015 N·m à retenir) | SUPPOSÉ, banc § 14.11 |
| Détection de prise | pas de capteur : le Graal ajoute ≈ 0,5 % de charge, à essayer sur la lecture de charge du servo avant d'ajouter un microrupteur | AVIS |

### 14.8 Intégration dans `ROBOT` (`graal/source/integration_graal_c.py`)

| Pièce | Changement | Contrôle |
|---|---|---|
| `chassis_base` | `Fixation colonne du Graal` Ø5,5 et `Fraisure colonne du Graal` Ø10,4 × 90° par le dessous, à (98 ; −95) ; DXF : cercle Ø5,5 en (−98 ; −95) | volumes −118,8 et −67,3 mm³ (MESURÉ) |
| `enveloppe_toit` | même trou en (98 ; −95), fraisure Ø10,5 par-dessus ; DXF en (98 ; 95) | −71,3 et −70,3 mm³ |
| `enveloppe_dos` | `Passage du Graal` : ouverture X ±73 de bas en Y 172, coins R6, fente −40/+42 gardée au-dessus ; **tirette déplacée de X +90 à X −90** (`Comblement de l'ancien trou de la tirette`, `Trou de la tirette`) : la colonne masque l'ancienne place | −31 537,7 mm³ = l'aire calculée × 3 ; DXF : contours fermés |
| `ROBOT` | `monte_graal-1` **supprimé, conservé** ; `monte_graal_c-1` inséré à l'origine, fixe, rigide | 0 erreur de reconstruction ; ouverture sans autre avertissement que « à reconstruire » |

Contrôles (MESURÉ, `ROBOT` en lecture seule, jamais enregistré pendant les contrôles) :

- **Interférences** du monte-Graal avec tout `ROBOT` : **aucune**, tablette en bas (Graal au sol)
  et en haut (tablette Y 270–310, Graal levé de 195), le sous-assemblage rendu souple en mémoire.
  Les 112 interférences restantes sont internes aux autres sous-ensembles (microrupteurs, servo42,
  encodeurs) ou connues (poutre du support Einhell, 2 × 1,39 mm³, audit P07).
- **Ascenseur principal et tiroir** (triangles réels, tranche arrière X −40 à 120, Z −115 à −20) :
  depuis l'état enregistré (L 0, tiroir rentré), ils ne vont que vers le haut et l'avant ; le
  plus près est le rail du tiroir (Z ≥ −79, X 66 à 78) face à la semelle du porte-tablette
  (Z ≤ −81) : **2,0 mm**. Chariot du tiroir (Y ≥ 172) au-dessus du servo (Y ≤ 103) : 69 mm.
  Plaque basse : ne tourne que tiroir sorti, 140 mm plus en avant : hors de portée (CALCULÉ).
- **Batterie Einhell** : Z ≥ −28 (support Z ≥ −42), sortie vers +X ; monte-Graal à Z ≤ −62 :
  ≥ 34 mm sur tout le chemin de sortie.
- **Recalage arrière** : leviers à X ±145 inchangés ; l'ouverture ±73 du dos ne les approche pas.
- **Tirette** : à X −90, Y 300 ; derrière le dos, de X −110 à −70 et de Y 280 à 320, rien
  d'autre que le BAU, à X −110 et au-delà (MESURÉ, triangles) ; le faisceau change de côté.
- **Hauteur et périmètre** : rien du mécanisme au-dessus de 337 ; tout est dans le contour de
  la plaque ; le Graal, élément de jeu, ne compte pas.
- **Couleurs** : même géométrie relative au robot dans les deux camps ; la carte vaut pour les
  deux (le cap change seulement de signe).
- **Masse** (CALCULÉ) : ≈ 0,43 kg (PETG 63 g, ST3215 ≈ 55 g, profilé 165 g, rail ≈ 95 g,
  patin, courroie, vis) à X 98, Z −95 : centre de gravité du robot déplacé d'environ 5 mm vers
  la gauche et 5 mm vers l'arrière ; à reprendre dans la pesée de l'audit M02.
- **Contraintes** (CALCULÉ) : bras du porte-tablette 0,6 MPa sous le Graal (×10 en choc :
  6 MPa < 15) ; moment sur le MGN9H ≈ 0,1 N·m.

Montage (AVIS, non essayé) : 1. tarauder M5 les bouts de la colonne, la visser sous la plaque ;
2. rail MGN9 sur la colonne, patin, porte-tablette (4 × M3 × 6 à 0,3 N·m, plaquette d'appui sous les deux basses, percée à travers la semelle) ; 3. ST3215 sur son support
(4 × ST2,2 × 9,5) **avant** la courroie (les vis sont derrière les brins), poulie motrice sur le
palonnier ; 4. support du servo sur la colonne (2 × M5 × 12 + écrous marteau) ; 5. renvoi
(roulements chassés, cale, rondelle, M5 × 20 à 0,5 N·m) sur le support haut, serré sur la
colonne ; 6. courroie dans la mâchoire, tension au support du servo ; 7. toit. Démontage du
servo : mâchoire, support du servo (clé courte, à côté de la roue), servo.

### 14.9 Ce qui est fait, ce qui ne l'est pas

| Exigence | État |
|---|---|
| Capture ±25 mm / ±5° | CALCULÉ (145/153 sur ±40) ; ESSAYÉ : non |
| Pièces, assemblage, intégration | MESURÉ : 13 pièces (plaquette d'appui comprise), volumes vérifiés à chaque fonction, reconstruites à l'identique par le script, aucune interférence |
| Interférence servo/poulie (43,81 mm³) | MESURÉ : 0 |
| Butées réelles, homing, haut | dessinées ; logique AVIS |
| Tenue hors tension | SUPPOSÉ : banc |
| Règlement | dépend de la réponse des arbitres (§ 14.12) |
| Logiciel | rien de fait (§ 14.13) |

### 14.10 Points ouverts

1. Réponse des arbitres sur la niche (§ 14.12).
2. Tenue hors tension du ST3215 et vitesse réelle en charge.
3. Frottement réel pied/plaque et dos/bordure (PTFE).
4. Masse réelle du Graal imprimé.
5. ~~Vis basses du patin sous le porte-tablette~~ (audit G15) : **plaquette d'appui acier**
   24 × 6 × 1 logée à fleur dans la semelle, faite le 19 décembre 2026 (README, « Monte-Graal,
   variante C »).

### 14.11 Banc d'essai (dans l'ordre, avant toute fabrication définitive)

1. **Capture** : contreplaqué découpé au contour de la plaque (V, gorge), une bordure, Graal
   imprimé avec et sans PTFE. e = 0, ±10, ±20, ±25, ±30, ±40 ; cap 0, ±2, ±5° ; 10 reculs par
   case (robot ou chariot guidé). Critères : centré à ±2 mm, ni bascule ni coincement ;
   comparer à la carte du § 14.4.
2. **Levage** : module complet sur la colonne, 100 cycles bas-haut avec le Graal. Mesurer durée,
   courant, répétabilité du homing (±0,5 mm), effort sur les butées à 10 % de couple.
3. **Tenue** : Graal en haut, servo coupé 2 min, bac de réception dessous ; dérive ≤ 1 mm.
   Si elle descend : cran passif sous le porte-tablette, libérable à la main.
4. **Retrait** : robot avancé de 80 mm, dynamomètre : effort pour sortir le Graal par l'arrière
   et pour le soulever (≤ 1 N attendu) ; filmer pour les arbitres.
5. **Robot** : séquence complète en fin de match, 20 fois, cap et décalage de départ tirés au
   hasard dans ±25 mm / ±5°.

### 14.12 Règlement (FAQ relue le 18 décembre 2026)

| Source | Ce qu'elle dit (résumé) | Variante C |
|---|---|---|
| E.2.b | niveau 4 : Graal déposé sur le toit du robot (> 30 cm), libre de tout actionneur et de toute fixation | à confirmer (niche) |
| FAQ 318 | le toit peut être n'importe quelle surface du robot au-dessus de 30 cm ; l'arbitre essaie de bouger ou retirer le Graal | tablette à 310 ✓ ; retrait après l'avance de 80 mm ✓ (61 mm de glissement, puis levée) |
| FAQ 339 | une plateforme actionnée peut rester dessous si l'arbitre peut bouger le Graal | ✓ |
| FAQ 377 (2 déc.) | le Graal doit être déposé sur le toit, ce toit à 30 cm au moins ; un commentaire d'équipe (non officiel) pense que c'est le point le plus bas du Graal qui compte | appui à 310 ✓ ; bas du Graal à 195 : **risque** |
| FAQ 397 (8 déc.) | le Graal n'a pas à être entièrement sur le toit ; s'il ne repose que sur lui, même en dépassant, il est valide | ✓ il ne repose que sur la tablette |
| FAQ 412 | le Graal doit être sur le robot, dans son périmètre ou non | ✓ |
| FAQ 306 | relance « entièrement ou partiellement ? » toujours sans réponse sur la page, réglée par la 397 | — |
| FAQ 318, rebord passif | sans réponse | jeux 7 à 10 mm autour du Graal, aucun appui latéral |
| FAQ 360 | Graal ≤ 175 mm, éviter de dépasser 430 mm | 170 mm ; sommet à 365 ✓ |

**Le Graal n'est pas posé sur le plexi du toit** : il pend dans une niche arrière, sur une
tablette à 310 mm, son bas à 195 mm. Le poser sur le plexi n'est pas possible avec C (la
tablette devrait dépasser 350 mm, interdit aux actionneurs) et mettrait un Graal de 170 mm à
510 mm, au-dessus du mât. La question est préparée dans
[`mail_arbitres_graal.md`](mail_arbitres_graal.md) (**brouillon, à envoyer par l'équipe**).
Tant que la réponse manque, ne pas budgéter les 20 points du niveau 4 (AVIS, audit G12).

Points attendus (CALCULÉ) : 5 (Graal dans le château) + 20 × p (niveau 4) ; le robot finit
entièrement dans la salle du trône (10). Coût en temps : recul, levée, avance, ≈ 8 à 10 s
(SUPPOSÉ).

### 14.13 Conséquences pour le logiciel et l'électronique (à faire par les équipes concernées)

Rien n'est modifié dans le logiciel, le firmware ni les ADR par cette étude.

- `robot.yaml` : remettre `grail_lift` (course 198 mm, `down`/`up`, `feedback: true`) et
  `grail` (Graal C : 64 × 61 × 170, appui à 310) ; empreinte arrière inchangée.
- `field.yaml` : Graal dos à la bordure ouest de la salle du trône, au y de la pose finale ;
  départ et séquence de départ revus (pivot interdit près du Graal, § 13.2, point 3 ; audit S01).
- Stratégie : séquence `GrailToRoof` = approche, **recalage arrière**, levée **seulement sur
  verdict `CONTACT_CONFIRMED`**, contrôle du haut (position + calage), **avance de 80 mm**,
  arrêt ; sinon tablette en bas, avancer, Graal laissé (5 points).
- Firmware de la carte actionneurs : ST3215 en multitours, limite de couple 10 %, homing en
  butée basse au démarrage, verdict haut/bas et défaut de calage intermédiaire.
- Électronique : **faisceau de la tirette à X −90** (côté droit vu de face) ; servo sur le bus
  ST, ID à affecter avant chaînage (audit E02).

### 14.14 Fichiers

- `graal/source/cotes_graal_c.py` : cotes (source unique) ; `monte_graal_c.py` : pièces,
  assemblage, STL (`--only=`, `--resave`, `--no-save`) ; `integration_graal_c.py` : plaque,
  toit, dos, DXF, `ROBOT` ; `capture_graal_c.py` : carte de capture ; `vues_graal_c.py` : coupe
  de prise et carte en SVG.
- `graal/vues/` : vues de `ROBOT` (arrière, bas et haut) et SVG.
- `graal/stl/` : les 8 pièces imprimées.
