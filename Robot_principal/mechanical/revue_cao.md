# Revue de la CAO (novembre 2026) : chantiers

Points relevés par Maxime le 16 novembre 2026, après une première vérification à la main de
`ROBOT.SLDASM`. Un chantier par point, à traiter **un par un**. Pour chacun : ce qu'on voit
aujourd'hui, ce qu'on propose, ce qui reste à décider, ce qu'il faut fournir, les étapes.
Quand un chantier est fini, ses conclusions vont dans la section concernée du
[README](README.md) (et dans [`achats.md`](achats.md)), puis on le retire d'ici.

Cotes dans le repère `ROBOT` (mm) : X vers la gauche, Y vers le haut, Z vers l'avant, origine au
sol au milieu de l'axe des roues.

Ordre proposé :

1. **Chantier 5 (moteurs)** dès maintenant, en parallèle de tout le reste : c'est une décision
   d'équipe, et les délais de livraison comptent.
2. **Chantier 4 (Raspberry Pi)** dès que les fichiers et les références sont là.
3. **Chantier 3 (Graal)** : idées ci-dessous, choix en équipe, puis maquette. On ne fige pas sa
   forme avant la réponse des arbitres sur les gorges (voir plus bas).

---

## 1 et 2. Trappe de la batterie et écran : faits (16 novembre 2026)

Implantation C retenue par Maxime. La trappe est centrée sur l'axe des roues (z −54 à 54, la
largeur de la fenêtre de l'écran), avec sa charnière à l'arrière, une butée aimantée sur le
montant, et sans cache ni étiquette. L'écran est descendu de 37,5 mm, au milieu entre le passage
de roue et la trappe. Le détail, les contrôles et ce qui reste à essayer (force des aimants,
batterie à mesurer) sont dans le README, « Volet de la trappe ».

---

## 3. Graal : à redessiner pour qu'il soit beau

### Constat

Aujourd'hui (`graal/graal.SLDPRT`), c'est un bloc de 64 × 61 mm sur 135 mm de haut, surmonté
d'une petite coupe de 46 mm sur 35 mm : un pavé avec un bouton. C'est pourtant l'objet qu'on
lève à la fin du match.

### Ce qui est imposé (le monte-Graal et le règlement)

| Contrainte | Valeur | D'où |
|---|---|---|
| Contient un cube de 60 mm | corps de 64 × 61 sur au moins 60 mm de haut | thème E.2.b, lecture prudente ([`ascenseur_graal.md`](ascenseur_graal.md) § 1) |
| Hauteur | ≤ 175 mm (contraintes d'un PAMI) ; ≥ 150 si la FAQ 300 l'exige | général F.7 |
| Sommet, une fois posé | Y = 195 + hauteur : 365 aujourd'hui, **370 au plus**, sous le plan du lidar (379,8) | sinon il fait de l'ombre à notre lidar vers l'arrière |
| Largeur sous le toit (h < 142) | ≤ 64 (X) × 61 (Z) | fente du dos, encoche de la plaque |
| Largeur au-dessus du toit (h > 142) | **≤ 46 × 46** | encoche du toit x ±25 ; anneau LED à 3,4 mm, mât à 11 |
| Gorges | h 85 à 115, flancs à ±26, ouvertes devant et derrière ; les dents portent sous h 115 | fourche (§ 5.2 de l'étude) |
| Pied | h 0 à 22, ±32 | butée du recul, encoche de la plaque |
| Masse | ≤ 100 g (règlement : 1,5 kg) | AX-12 du monte-Graal |
| Rien qui l'emprisonne | il doit glisser vers l'arrière | FAQ 223, 318, 339 |

Conséquence : au-dessus du toit, rien ne peut dépasser 46 mm. Un calice classique, dont la
coupe s'évase vers le haut, ne rentre donc qu'en tout petit. La forme qui va de soi est un
**trophée sur socle** : un socle carré (le cube et les gorges) et une coupe posée dessus. Trois
choses le rendront beau :

- **les proportions** : faire commencer la coupe dès h ≈ 120 au lieu de 135. Il suffit d'une
  collerette au-dessus des gorges pour l'appui des dents ; on gagne une tige avec un nœud et une
  coupe de 50 mm ;
- **les gorges traitées comme un motif**, et non comme une entaille ;
- **la matière et la couleur** : deux pièces imprimées (socle et coupe) assemblées, donc deux
  couleurs sans imprimante multimatériau.

### Pistes

- **A. Trophée « Lanceur »**, dans la livrée du robot : socle noir lisse, gorges soulignées par la
  même bague orange et le même liseré jaune que sur le robot, coupe en filament soie doré, nœud
  sur la tige. On reconnaît tout de suite notre Graal.
- **B. Reliquaire**, dans le thème château de 2027 : socle en petite chapelle (arcs en relief sur
  les quatre faces, contreforts dans les coins, dans les 2 mm de marge autour du cube), coupe en
  calice gothique avec nœud, doré patiné.
- **C. Facettes (low-poly)** : socle à pans biseautés (dans la même marge), coupe facettée.
  S'imprime net et accroche la lumière.
- **D. Socle translucide éclairé** (PETG naturel, comme l'anneau LED, avec des LED et une pile
  bouton) : l'effet est garanti, mais il y a de l'électronique sur le Graal. La FAQ 304 dit
  seulement qu'il *peut* être inerte : il faudrait vérifier ce qu'une électronique embarquée
  entraîne (contraintes d'un PAMI). S'y ajoutent la masse et la fiabilité. Plutôt pour une
  version de vitrine.
- Détail commun à toutes les pistes : GALILEO ou le logo de CPE en relief sur une face du socle,
  ou un motif de lunette, clin d'œil au nom de l'équipe.

### Étapes

1. L'équipe choisit une ou deux pistes.
2. Croquis et rendus dans SolidWorks, dans l'enveloppe ci-dessus.
3. Attendre la réponse au **mail aux arbitres** sur les gorges (étude, § 8.1) : si les gorges
   sont refusées, le socle change.
4. Imprimer, peser, essayer sur une fourche de maquette (centrage au recul, entrée des dents).
5. Remplacer `graal/graal.SLDPRT` (même repère, mêmes cotes d'interface), puis `robot.yaml`
   (`grail`) pour le logiciel.

---

## 4. Raspberry Pi et batterie externe : vrais modèles et vrai support

### Constat

Deux volumes sont réservés (README, « Implantation de l'alimentation ») : `zone_raspberry_pi`
(95 × 65 × 40, debout derrière l'écran, sur une platine suspendue sous la poutre, entretoises à
placer) et `zone_batterie_externe` (110 × 70 × 30, sur un support à sangle). Ce sont des boîtes,
sans trous ni fixations.

### Ce qu'il me faut

- **STEP du Raspberry Pi 5.** Raspberry Pi le publie : tu me l'envoies, ou je le télécharge avec
  ton accord.
- **La carte CAN** : un HAT (lequel ?) ou un adaptateur USB-CAN, avec son STEP ou ses cotes. Un
  HAT ajoute environ 15 à 20 mm à la pile.
- **Le refroidissement** : Active Cooler officiel, ventilateur du boîtier, ou rien.
- **La batterie externe** : modèle exact (cotes, position des prises USB-C, bouton).
  Attention : pour donner 1,6 A à ses ports USB, le Pi 5 veut du 5 V 5 A (USB-PD 27 W). Sur une
  source de 3 A, il les limite à 600 mA en tout, alors que le lidar C1 et l'écran tactile sont
  alimentés par USB. À choisir avec l'électronique.
- **Les câbles** : micro-HDMI (coudé ?) vers l'écran, USB du tactile, USB du lidar. Leurs rayons
  de courbure fixent la place réelle.

### Étapes

1. Insérer les modèles réels à la place des deux volumes.
2. Platine du Pi : entretoises M2,5 au gabarit de la carte (58 × 49), accès à la carte SD et à
   l'USB-C, passage d'air pour le refroidissement.
3. Support de la batterie externe à ses vraies cotes ; rallonge USB-C de recharge accessible de
   l'extérieur (déjà dans « À faire »).
4. Trous et inserts (plateau, poutre, platine), contrôle d'interférences, masse et centre de
   gravité.
5. Si l'écran descend (chantier 2), vérifier le trajet HDMI.

---

## 5. Moteurs et actionneurs : figer les références avec l'équipe

### Constat : ce que la CAO contient aujourd'hui

| Fonction | Dans la CAO | Pilote | État du modèle |
|---|---|---|---|
| Propulsion (×2) | `moteur/stepper_42` (NEMA 17 générique) dans `servo42d` | MKS SERVO42D, bus CAN privé de la carte moteurs | **faux moteur** : référence inconnue (longueur, couple, arbre) |
| Ascenseur de la pince | `ascenseur/stepper_st4118m1206a` (STEP du fabricant) | pas-à-pas sur la carte actionneurs (TMC2209 ?) | référence dans `achats.md`, achat à confirmer ; couple à recalculer pour 0,73 kg portés |
| Rotation de la plaque | AX-12A (`ascenseur/ax12`, modèle simplifié) | bus Dynamixel, carte actionneurs | modèle fait maison |
| Tiroir | 2ᵉ AX-12A (ID 2) | idem | idem |
| Monte-Graal | 3ᵉ AX-12A (ID 3), en rotation continue, arrêt sur calage | idem | concept, à valider au banc |
| Pompes (×6) | `ascenseur/pompe_12v_generique` | carte actionneurs | cotes des vendeurs |
| Électrovannes (×6) | `actionneurs/electrovanne_5v_generique` | carte actionneurs | cotes des vendeurs |

À nettoyer au passage : `ascenseur/servo_sg90` (plus utilisé ?), `moteur/moteur_support*`
(déjà dans « À faire »).

### Questions à l'équipe (à figer au plus tôt)

1. **Qu'a-t-on déjà en stock ?** NEMA 17 et MKS SERVO42D, nombre d'AX-12A, pas-à-pas.
2. **Propulsion** : référence exacte du NEMA 17. Les calculs de l'arbre supposent un moteur de
   40 mm. Le couple doit suffire à la masse réelle du robot (à estimer avec la batterie) et aux
   accélérations de `robot.motion`.
3. **Ascenseur** : ST4118M1206-A confirmé ? Couple avec 0,73 kg et une pile ? Quel driver ?
4. **AX-12A** : trois sur le même bus (plaque, tiroir, monte-Graal), est-ce OK ? Le monte-Graal
   en rotation continue est-il validé, ou passe-t-on à un petit motoréducteur ou un pas-à-pas ?
5. Une seule personne tient la liste une fois figée.

### Ce qu'il me faut

Les STEP officiels : le NEMA 17 réel de la propulsion, la MKS SERVO42D (MKS les publie),
l'AX-12A (Robotis le publie), et les pompes et vannes si les vendeurs en ont.

### Étapes

1. Réunion d'équipe : tableau ci-dessus rempli et figé.
2. Le tableau figé va dans [`docs/reference/hardware.md`](../docs/reference/hardware.md)
   (fonction, moteur, pilote) et dans [`achats.md`](achats.md).
3. Remplacer les modèles dans la CAO, un par un. Pour chaque modèle remplacé, contrôler son
   berceau ou son support (centrages, trous, longueur du corps) et les interférences.
4. Reporter dans `robot.yaml` ce qui change (masses, courses).
