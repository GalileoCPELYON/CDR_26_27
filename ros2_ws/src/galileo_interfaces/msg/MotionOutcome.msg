# Machine-readable outcome shared by every motion action.
uint8 SUCCEEDED=0
uint8 CANCELED=1
uint8 BLOCKED=2
uint8 TIMEOUT=3
uint8 ESTOPPED=4
uint8 ODOM_STALE=5
uint8 INTERNAL_ERROR=6
# Réservé à l'autorité de préemption de galileo_perception (Phase 3) : un
# obstacle a interrompu le mouvement, la couche stratégie doit replanifier.
uint8 PREEMPTED=7
# Recalibrate seulement : l'accostage a parcouru tout son budget sans jamais
# rencontrer le mur visé. Distinct de BLOCKED, qui signale au contraire un arrêt
# de progression ; ici la pose n'a PAS été corrigée (ADR-020).
uint8 NO_CONTACT=8
uint8 HAL_REJECTED=9
uint8 AUTHORITY_LOST=10
uint8 TRANSPORT_LOST=11
uint8 CONTACT_UNCONFIRMED=12
uint8 POSE_CHANGED=13
# Successful sensorless docking inference; never a confirmed contact measurement.
uint8 CONTACT_INFERRED=14

uint8 code
string detail
