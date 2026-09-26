# Un élément de la carte qui peut porter des pierres, tel que le robot le croit
# (ADR-042) : carrière, tour ou mur, des deux couleurs. Sa forme est celle de
# game_map (field.yaml), en repère table ; `stones` est ce que le robot a
# déduit de ses propres actions, jamais une mesure.
uint8 UNKNOWN=0
uint8 QUARRY=1
uint8 TOWER=2
uint8 WALL=3

uint8 RECTANGLE=1
uint8 CIRCLE=2

string name        # nom de zone développé de game_map (yellow_tower_south, quarry_center_north…)
uint8 role
uint8 stones       # pierres crues debout là
uint8 shape
float64 x          # m, centre
float64 y          # m
float64 yaw        # rad, RECTANGLE seulement
float64 length     # m, RECTANGLE : le long de yaw
float64 width      # m, RECTANGLE
float64 radius     # m, CIRCLE
