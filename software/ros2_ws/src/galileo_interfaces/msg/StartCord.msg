# État de la tirette (cordon de démarrage), publié par le HAL sur
# match_io/start_cord : lu sur la carte match I/O par le HAL CAN, tenu par les
# mains simulées de l'opérateur (sim/start_cord) en simulation. Latched, à chaque
# changement et au moins à 1 Hz, pour que l'âge dise si la carte répond encore.
# Zéro est réservé : une carte absente ou muette publie UNKNOWN, qui ne vaut
# jamais « tirée ». Le match ne démarre que sur un passage INSERTED -> REMOVED
# (ADR-029).
uint8 UNKNOWN=0
uint8 INSERTED=1
uint8 REMOVED=2

builtin_interfaces/Time stamp    # date de la lecture, horloge ROS du HAL
uint8 state
