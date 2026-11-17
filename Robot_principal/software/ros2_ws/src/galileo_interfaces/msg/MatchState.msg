# Cycle de match publié par galileo_match sur match/state, seule autorité de la
# couleur et du chrono (ADR-029). Latched, à chaque changement : le temps restant
# se déduit de started_at et duration avec l'horloge ROS, sans republier.
# Zéro est réservé, comme pour MotionOutcome (ADR-023) : un état non renseigné
# n'autorise ni préparation ni départ.
uint8 UNKNOWN=0
uint8 PREPARING=1                # couleur, séquence de départ ; mouvement accordé
uint8 ARMED=2                    # prêt, tirette insérée ; mouvement refusé (règle H.1)
uint8 RUNNING=3                  # tirette tirée ; mouvement accordé
uint8 FINISHED=4                 # durée écoulée ou arrêt d'urgence ; mouvement refusé (H.3)

uint8 END_NONE=0
uint8 END_TIMEOUT=1
uint8 END_EMERGENCY_STOP=2       # BAU pendant le match : fin du match (règlement F.4.c)

uint8 state
uint8 side                       # constantes side de CalibrateStart
builtin_interfaces/Time started_at   # horloge ROS (simulée en simulation) ; nul avant le départ
float32 duration                 # s, durée réglementaire lue dans field.yaml
uint8 end_reason
string[] arm_blockers            # ce qui empêche d'armer maintenant ; vide si armable
