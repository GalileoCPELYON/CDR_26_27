# Plafonds de l'allure de la base (ADR-045), en valeur absolue. Le HAL les
# applique à tout mouvement : le firmware garde son propre profil et ne roule
# jamais au-dessus de l'un ni de l'autre.
float64 linear_speed           # m/s
float64 angular_speed          # rad/s
float64 linear_acceleration    # m/s², freinage compris
float64 angular_acceleration   # rad/s², freinage compris
