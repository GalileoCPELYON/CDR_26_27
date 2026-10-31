# Thèmes que galileo_strategy peut jouer et celui qu'il jouera, publié sur
# strategy/state (latched, à chaque changement). Le moteur est la seule
# autorité du thème ; l'écran le règle par strategy/select (ADR-030).
string[] themes                  # thèmes chargés et validés au démarrage
string theme                     # thème joué au prochain départ

# Géométrie du thème joué, pour l'affichage seulement : l'écran la superpose à
# la carte sans lire les fichiers du thème. Les trois tableaux de lieux ont les
# mêmes indices ; le bleu est le miroir calculé par galileo_config.
string[] place_names             # dont `start`, la pose de départ
galileo_interfaces/Pose2D[] yellow_places
galileo_interfaces/Pose2D[] blue_places
string[] route                   # lieux visés par l'arbre, dans l'ordre où il les parcourt

# Séquences du thème joué, que l'écran propose de jouer seules pendant la
# préparation (strategy/run_sequence, ADR-031).
galileo_interfaces/SequenceInfo[] sequences
