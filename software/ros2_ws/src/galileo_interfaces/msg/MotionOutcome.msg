# Machine-readable outcome shared by every motion action.
# Zéro est réservé et ne signifie JAMAIS « succès ». Un message non renseigné
# arrive à zéro : si SUCCEEDED valait 0, un résultat d'action livré vide — goal
# terminé par la couche action sans que le backend ait écrit son verdict, ou
# backend qui meurt en cours de route — se lirait « mouvement réussi » et
# l'appelant enchaînerait sur le waypoint suivant en se croyant arrivé. Tout
# consommateur doit traiter UNKNOWN comme un échec (ADR-023).
uint8 UNKNOWN=0
uint8 SUCCEEDED=1
uint8 CANCELED=2
uint8 BLOCKED=3
uint8 TIMEOUT=4
uint8 ESTOPPED=5
uint8 ODOM_STALE=6
uint8 INTERNAL_ERROR=7
# Réservé à l'autorité de préemption de galileo_perception (Phase 3) : un
# obstacle a interrompu le mouvement, la couche stratégie doit replanifier.
uint8 PREEMPTED=8
# Recalibrate seulement : l'accostage a parcouru tout son budget sans jamais
# rencontrer le mur visé. Distinct de BLOCKED, qui signale au contraire un arrêt
# de progression ; ici la pose n'a PAS été corrigée (ADR-020).
uint8 NO_CONTACT=9
uint8 HAL_REJECTED=10
uint8 AUTHORITY_LOST=11
uint8 TRANSPORT_LOST=12
uint8 CONTACT_UNCONFIRMED=13
uint8 POSE_CHANGED=14
# Successful sensorless docking inference; never a confirmed contact measurement.
# Also the fallback when the rear switches stay silent at the wall (ADR-065).
uint8 CONTACT_INFERRED=15
# CalibrateStart seulement : un contact accepté par le HAL contredit la pose
# déclarée ou le contact précédent au-delà des tolérances configurées. La pose
# courante n'est pas digne de confiance ; reposer le robot puis relancer.
uint8 CALIBRATION_INCONSISTENT=16
# Navigation seulement : aucun trajet ne garde le robot à l'écart des pierres
# (ADR-041, ADR-042), ou la cible elle-même y est trop proche ; pour
# ApproachWall, aucun bord ne s'accoste, ou le robot porte (ADR-055).
# Rien n'a bougé ; la stratégie choisit un autre lieu.
uint8 NO_ROUTE=17
# Recalibrate seulement : les deux fins de course arrière appuyés, là où le bord
# doit être ; la normale et le cap sont mesurés et l'enveloppe resserrée
# d'autant (ADR-065).
uint8 CONTACT_CONFIRMED=18

uint8 code
string detail
