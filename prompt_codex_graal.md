# Relai Codex : le Graal du robot principal

Tu reprends un travail commencé avec Claude Code le 25 novembre 2026 sur le Graal du robot
principal (Coupe de France de robotique 2027, équipe Galileo, CPE Lyon). Lis ce fichier en
entier avant d'agir. Réponds et écris en français.

## 0. À lire d'abord

- `CLAUDE.md` puis `Robot_principal/CLAUDE.md` : règles du dépôt (conventions, vérification).
- `Robot_principal/mechanical/ascenseur_graal.md` : étude du monte-Graal (concept E, retenu).
- `Robot_principal/mechanical/README.md`, section « Ascenseur du Graal (novembre 2026, première
  CAO) » : pièces de `mechanical/graal/`.
- `Robot_principal/docs/reference/reglement-2027.md` et `Robot_principal/docs/reglement/faq-2027.md`
  (FAQ 5, 183, 184, 223, 234, 235, 300, 304, 306, 318, 339).
- Mémoire SolidWorks (pièges de l'API COM, à lire avant toute commande SolidWorks) :
  `C:\Users\maxime\.claude\projects\C--Users-maxime-developer-CDR-26-27\memory\solidworks-api.md`.

Repère `ROBOT` : X vers la gauche, Y vers le haut, Z vers l'avant, origine au sol sous le milieu
de l'axe des roues. Unités : mm.

## 1. Où on en est

### Le Graal actuel est moche
`mechanical/graal/graal.SLDPRT` est un empilement de cinq boîtes (relevé sur la pièce) :

| h (depuis le bas) | X | Z | Rôle |
|---|---|---|---|
| 0 à 21 | ±32 | −105,35 à −60,35 | pied, butée sur le fond de l'encoche de la plaque (Z −59,35) |
| 21 à 85 | ±32 | −105,35 à −44,35 | corps, contient le cube de 60 du règlement |
| 85 à 115 | ±26 | −105,35 à −44,35 | gorges : passage des dents de la fourche (X ±27 à 31), ouvertes devant et derrière |
| 115 à 135 | ±32 | −105,35 à −44,35 | haut du corps, appui des dents à h 115 |
| 135 à 170 | ±23 | −105,35 à −59,35 | « coupe », traverse l'encoche du toit (X ±25, Z ≤ −57,5) |

### Une proposition de design existe (page 3D, pas encore dans la CAO)
Page three.js publiée : https://claude.ai/artifact/3L6xseaKUan1EWogEoQDK3 (vues Graal, gabarit,
sur le robot, avant/après). Même enveloppe et mêmes interfaces que ci-dessus. Cotes :

- **Axe commun** des parties rondes : X 0, Z −82,85 (axe du pied et de la coupe).
- **Donjon** (PETG mat) : bandeau h 0–3 (±32, Z −105,35 à −60,35) ; talus h 3–9 jusqu'à ±30,75 et
  Z −104,6 (face avant verticale à −60,35, c'est la butée) ; tour h 9–79,5 (±30,75, Z −104,6 à
  −60,35) ; cordon h 79,5–81,5 (±31,5, Z −105,1 à −59,6) ; créneaux h 81,5–85 (merlons 5 mm,
  épaisseur 2,4). **Avant-corps** h 21–81 (±30,25, Z −60,35 à −44,35) sur deux consoles à
  X ±6 à 12 (h 9–21, trois redents), porte en arc brisé (largeur 14, h 24 à 50) avec herse
  dorée, créneaux h 81–83,5. Archères sur les flancs, blason au dos (rubis, étoile à 8 branches
  en or, relief total 0,75 mm, jamais au-delà de Z −105,35). Joints de pierre gravés 0,6 mm :
  assises de 11 mm, pierres de 32 mm, soit les pierres du jeu (320 × 110) à l'échelle 1/10.
  Cube de 60 contenu : X ±30, h 21–81, Z −104,6 à −44,6.
- **Calice** (PETG doré) : pied de tige h 81,5–90 ; **nœud octogonal** h 87,2–112,8, bande
  verticale h 96,5–103,5, octogone étiré de sommets (±26, ±10) et (±12, ±22,5) autour de l'axe :
  ses faces à X ±26 guident les dents (1 mm de jeu, comme l'ancien noyau), 4 cabochons rubis sur
  les facettes diagonales ; tige haute h 110–115 ; **collier** : disque r 22,5 (h 115–123) et deux
  **oreilles** plates h 115–120, X ±13 à ±32, Z axe ±20 (seules faces d'appui des dents, sur
  40 mm au lieu de 56) ; couronne r 20,9–22,5, h 123–132,6, 8 pointes et perles ; coupe en tulipe
  h 123–170, r max 22,5, creuse à partir de h 139,5 ; 8 étoiles en relief 0,45 à h 156,5 (r ≤ 22,9).
- Rien ne change sur le robot (plaque, toit, dos, fourche).

Si le fichier existe encore, la source de la page est dans le dossier temporaire de la session
Claude : `C:\Users\maxime\AppData\Local\Temp\claude\3a527c6a982a93ed\a9fc735c-d3d7-4722-a338-67266ee16ca2\scratchpad\graal\template.html`
(fonction `buildGraal`). Les cotes ci-dessus suffisent sinon.

### Le vrai problème soulevé : le Graal ne monte pas « sur » le toit
Avec le monte-Graal actuel (CAO), les dents s'arrêtent à 310 mm. Le Graal posé va de **195 à
365 mm** ; le toit est à 337,5–340,5. Seuls **24,5 mm** dépassent du toit (86 % de la hauteur est
dans le robot, visible par la fente du dos).

- Règlement : ce qui compte est la hauteur du support (FAQ 183, 234), le toit peut être toute
  surface du robot au-dessus de 300 mm (FAQ 184, 318). Les dents à 310 mm sont donc défendables.
- Mais à la FAQ 306 (« entièrement ou partiellement sur le toit ? »), l'arbitre a répondu
  « Le règlement demande à ce que le Graal soit sur le toit du robot », sans trancher.
- **Erreur dans la doc** : `mechanical/ascenseur_graal.md` lignes 74 et 387 affirment que le Graal
  posé est « entièrement au-dessus du robot ». C'est faux (voir ci-dessus).

Contraintes pour un Graal entièrement au-dessus du plexi :
- actionneurs sous 350 mm à tout moment, donc support entre 341 et 350 mm (fenêtre de 9 mm) ;
- un Graal de 170 mm finirait vers 515 mm, 85 mm au-dessus du support de balise adverse (430 mm,
  sur notre mât) : difficile à défendre avec « sans bloquer une balise adverse » (E.2.b ; le
  plafond chiffré de 430 mm n'existait que dans la bêta) ;
- un Graal court (≈ 64 × 61 × 85, il doit contenir le cube de 60) resterait sous 430, **si** la
  FAQ 300 (hauteur minimale de 150 mm héritée des PAMI ?) répond non ; elle est sans réponse ;
- place sur le toit (boîtes relevées dans `ROBOT`) : mât Ø96 et anneau LED Ø112 au centre
  (53 mm seulement derrière l'anneau, Z −109,35 à −55,9) ; BAU X −135 à −95, Z −70 à −30 ;
  interrupteur X 99 à 131, Z −62,5 à −37,5, dépasse du toit jusqu'à Y 347,5. Place libre
  repérée : **X +29 à +93, Z −109 à −48** (entre l'anneau et l'interrupteur), non vérifiée sous
  le toit, où sont la colonne du monte-Graal (X 49–69, Z −105 à −85) et le rail du tiroir.

L'équipe n'a pas encore choisi entre garder la fourche à 310 mm et étudier un Graal court posé
sur le toit.

## 2. Ce que tu fais, dans l'ordre

1. **Corriger `mechanical/ascenseur_graal.md`** : lignes 74 (FAQ 306 n'est pas « sans objet ») et
   387 (croquis du mail). Décrire la position réelle : Graal dans une niche à l'arrière, porté
   par la fourche à 310 mm, bas à 195, haut à 365, coupe 24,5 mm au-dessus du toit. Ajouter la
   réponse de l'arbitre à la FAQ 306. Ne rien changer d'autre dans le concept.
2. **Rédiger le mail aux arbitres** (adresse : referee@planete-sciences.org, comme le conseille
   la FAQ 277) dans un nouveau fichier `mechanical/mail_arbitres_graal.md` : description exacte
   ci-dessus, croquis à joindre (à faire par l'équipe), deux questions : (a) ce Graal porté à
   310 mm dans une niche est-il au niveau 4 ? (b) relance de la FAQ 300 (hauteur minimale du
   Graal). Ne l'envoie pas : l'équipe l'enverra.
3. **Mesurer dans la CAO** la faisabilité d'un Graal court posé sur le toit, dans la place libre
   X +29 à +93, Z −109 à −48 :
   - ouvrir `ROBOT.SLDASM` **en lecture seule** (`OpenDoc6(..., 2, 1 | 2, ...)`) ou travailler sur
     le document déjà ouvert sans le modifier ; ne jamais enregistrer `ROBOT` ni un
     sous-assemblage (risque de pollution du dépôt, déjà arrivé) ; si l'utilisateur a `ROBOT`
     ouvert, ne modifier aucun fichier qu'il tient en mémoire ;
   - ne pas se fier aux boîtes englobantes pour prouver qu'un volume est libre : couper la
     géométrie réelle (triangles de `IFace2.GetTessTriangles` passés dans le repère `ROBOT`
     par `IComponent2.Transform2`) dans la colonne verticale voulue, du sol au toit ;
   - livrer un tableau des pièces qui occupent cette colonne (nom, bornes X/Y/Z mesurées), ce
     qu'il faudrait déplacer, et la hauteur maximale de Graal qui tient sous 430 mm avec un
     support entre 341 et 350 mm. Ajouter le résultat en section nouvelle de
     `ascenseur_graal.md`, avec les marques [mesuré] / [calculé] / [hypothèse] du document.
4. **Ne pas** redessiner `graal.SLDPRT` ni le monte-Graal tant que l'équipe n'a pas choisi
   (fourche à 310 mm avec le design de la page, ou Graal court sur le toit). Si on te le demande
   ensuite pour la fourche : dessiner le Graal aux cotes de la section 1 dans `graal.SLDPRT`,
   fonctions cotées, vérifier volume et boîte de chaque fonction, puis la détection
   d'interférences de `ROBOT` (rouvert en lecture seule) fourche en bas et en haut.

## 3. Règles

- Travailler sur une branche `cao/graal-...`, jamais sur `main` ; ne pas pousser ni ouvrir de PR
  sans accord.
- Pas de rapport daté à la racine de `docs/` ; les conclusions vont dans `ascenseur_graal.md`.
- Ne rien affirmer sur le règlement sans citer la section ou le numéro de FAQ.
- Pour une valeur non mesurée, l'écrire comme hypothèse.
- Finir par un résumé : fichiers modifiés, mesures faites, ce qui reste à décider.
