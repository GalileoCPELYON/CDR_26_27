# Ce que galileo_perception voit à chaque tour de LiDAR (ADR-038).
builtin_interfaces/Time stamp  # instant du scan
# Vrai quand la pose table était assez sûre pour écarter ce qui est hors de la
# table (public, arbitres). Faux : tout ce que voit le LiDAR est gardé, et la
# position table des obstacles n'est qu'indicative.
bool table_filtered
galileo_interfaces/Obstacle[] obstacles
