# Ce que le robot porte, et ce qui en découle pour toute la pile (ADR-045).
# Publié par le HAL sur robot/load, latched, à chaque changement : la seule
# autorité de l'encombrement et de l'allure du robot. L'empreinte et les
# plafonds changent ensemble, sous la même révision.
uint8 UNKNOWN=0      # zéro réservé (ADR-023) : jamais lu « à vide »
uint8 EMPTY=1
# Une rangée de ventouses aspire, ou relâche encore : une pierre peut tenir.
uint8 CARRYING=2

builtin_interfaces/Time stamp
# Incrémentée à chaque changement d'état.
uint32 revision
uint8 state
# Faux : déduit des pompes commandées. Vrai : un capteur prouve la prise.
bool measured
# Projection au sol du robot, charge comprise, en repère base_footprint ;
# convexe. Le rayon de pivotement est la distance de son sommet le plus
# éloigné de l'origine, l'axe des roues.
geometry_msgs/Polygon footprint
galileo_interfaces/MotionLimits limits
