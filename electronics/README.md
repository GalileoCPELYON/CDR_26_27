# Électronique — projets KiCad

Un dossier par carte, autonome : projet, schéma, PCB, bibliothèques locales
(`lib/`, `footprint/`, référencées par `${KIPRJMOD}`), modèles 3D (`3D/`) et
sorties de fabrication (`fabrication_jlcpcb/`).

| Dossier | Carte |
|---|---|
| `Carte_Odometrie/` | carte odométrie v1 |
| `Carte_Odometrie_v2/` | carte odométrie v2 compactée (79 × 53 mm), STM32G473, IMU MPU6050 |
| `Carte_Actionneurs/` | carte pince + ascenseur (72 × 50 mm, 4 couches), STM32G0B1, 6 pompes + 6 électrovannes 12 V, TMC2209 enfiché, AX-12A |

Ne sont pas versionnés (cf. `.gitignore`) : l'historique local KiCad
(`.history/`), les réglages d'affichage (`.kicad_prl`), les verrous (`.lck`) et
les sauvegardes automatiques.
