# Un actionneur de robot.yaml, tel que le HAL le connaît (ADR-033).
string name
float32 value               # mesurée (boucle fermée) ou commandée (boucle ouverte)
bool measured               # vrai quand value vient du capteur de la carte
bool moving                 # un goal MoveActuator est en cours sur lui
# Rendu à sa consigne : mesuré, à la tolérance près ; en boucle ouverte, course
# finie. Le match n'arme pas sans lui (ADR-033, amendement) : un mécanisme qui
# n'a pas rejoint sa position de départ ne joue pas le match.
bool in_place
