# Fabrication JLCPCB — carte odométrie v2

| Fichier | Contenu |
|---|---|
| `gerbers_JLCPCB.zip` (= `gerbers/`) | PCB 4 couches, 79,1 × 53,1 mm, 1,6 mm |
| `BOM_JLCPCB_complet.csv`, `CPL_JLCPCB_complet.csv` | **version A** : JLCPCB pose tout (76 composants) |
| `BOM_JLCPCB_CMS.csv`, `CPL_JLCPCB_CMS.csv` | **version B** : JLCPCB pose les CMS + J3 (63 composants) |
| `BOM_LCSC_a_souder.csv` | version B : connecteurs traversants à commander sur LCSC et souder à la main |

Envoyer à JLCPCB les gerbers + **une** paire BOM/CPL de la même version.

En version B, les connecteurs traversants (J1, J4–J11, J14, J15, J20, J21) sont exclus de l'assemblage :
aucun n'existe en pièce *basic*, chacun coûte des frais de pièce étendue et de soudure manuelle.
Pour un seul colis, commander la liste LCSC et la combiner à la commande JLCPCB
(adresse de livraison JLCPCB = entrepôt LCSC de Hong Kong, cf. FAQ LCSC « combine LCSC & JLCPCB orders »).

Source des références : champ `LCSC` des symboles du schéma. Toute modification de pièce se fait dans le
schéma, puis BOM et CPL sont régénérés (positions du CPL inchangées : celles du PCB).
