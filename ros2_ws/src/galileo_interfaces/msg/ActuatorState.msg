# Un actionneur de robot.yaml, tel que le HAL le connaît (ADR-033).
string name
float32 value               # mesurée (boucle fermée) ou commandée (boucle ouverte)
bool measured               # vrai quand value vient du capteur de la carte
bool moving                 # un goal MoveActuator est en cours sur lui
