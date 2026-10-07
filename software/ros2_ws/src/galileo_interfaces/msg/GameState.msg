# Ce que le robot croit de la table de jeu, publié par galileo_game sur
# game/state (ADR-042). Latched, à chaque changement. Déduit uniquement des
# actions que la stratégie déclare réussies (game/move_stones) : une pierre
# prise par l'adversaire, ou tombée, n'y apparaît pas. La vérité terrain de la
# simulation n'y entre jamais.
builtin_interfaces/Time stamp
# Incrémentée à chaque changement ; remise à zéro de la table comprise.
uint32 revision
# Pierres que le robot croit tenir.
uint8 held
galileo_interfaces/GameElement[] elements
