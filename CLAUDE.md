# Projet — Robot principal, Coupe de France de Robotique 2027

> Équipe **Galileo, CPE Lyon** — Eurobot / CDR 2027. **Robot principal
> uniquement** (les PAMI relèvent d'une autre sous-équipe).

## 1. Contexte

- Robots **autonomes** sur une table **3000 × 2000 mm**, deux robots adverses
  en même temps (détection et évitement obligatoires), match de **100 s**,
  départ par **tirette**, arrêt d'urgence, côté jaune/bleu par symétrie.
- Règlement officiel dans `docs/reglement/`, impact pour le robot dans
  `docs/reference/reglement-2027.md`. Matériel dans `docs/reference/hardware.md`.

## 2. État du dépôt (9 novembre 2026)

- **Mécanique (`mechanical/`) et électronique (`electronics/`) : à préserver.**
  Ne jamais modifier, renommer ou supprimer un fichier SolidWorks ou KiCad sans
  demande explicite. Les `.SLDPRT`/`.SLDASM` sont binaires : jamais fusionnés
  par git (voir `.gitattributes`).
- **Logiciel : repris de zéro.** L'ancienne pile (ROS 2 Lyrical, HAL, firmware
  STM32G473, simulation Gazebo, 67 ADR) est archivée sur la branche
  `archive/soft-v1` et le tag `soft-v1`. Elle sert de **référence** (on peut y
  reprendre une idée, un calcul, des données comme la carte de la table), pas de
  base : rien n'en revient dans `main` sans être relu et décidé ensemble.
- Les choix matériels de `docs/reference/hardware.md` (Raspberry Pi 5, cartes
  STM32 sur bus CAN, base différentielle à pas-à-pas, deux roues folles
  d'odométrie, gyro, LiDAR) restent ceux de la mécanique et de l'électronique.
  Les choix logiciels (architecture, découpage en paquets, interfaces,
  simulation) sont **à refaire**.

## 3. Description du robot (URDF)

- **Fait (9 novembre 2026)** : URDF détaillé exporté de `ROBOT.SLDASM` par sw2robot,
  dans `software/description/` (voir son README). Seule source à éditer :
  `software/description/ROBOT/ROBOT.joints.yaml`.
- Après une modification de la CAO : réextraire, recopier `graph.json` et
  `meshes/*.3dxml`, reconstruire (procédure dans le README).
- **Prochaine étape** : refaire la pile ROS 2 proprement, à partir de cet URDF.
- **Décidé pour la simulation** : les encodeurs d'odométrie lisent la rotation des
  roues folles **au contact de la table** (physique Gazebo), pas le mouvement du
  châssis. Il faudra donc : le ressort de suspension sur la glissière (≈ 0,15 N/mm,
  ≈ 2,9 N de précharge, README mécanique), une collision de roue fidèle (joint
  torique Ø80) et des frottements réglés, sinon la roue décolle ou glisse.

## 4. Règles de travail

1. Proposer l'option la plus simple d'abord ; une complexité doit se justifier
   par ce qu'elle simplifie ensuite.
2. Une seule source de vérité par constante, pas de code mort ni commenté dans
   `main`, pas de dérive commentaire ↔ valeur, tests avec le code.
3. Décider avant de coder : toute décision structurante est discutée puis
   écrite (format à définir ensemble) avant l'implémentation.
4. Ne pas mentionner Claude dans les commits (ni `Co-Authored-By`, ni lien de
   session).
5. Le dépôt est cloné sous Windows (`core.autocrlf=true`) : depuis un shell
   Linux sur ce même clone, lancer git avec `-c core.autocrlf=true`, sinon
   tous les fichiers texte paraissent modifiés.
