"""Cotes du monte-Graal variante C, repère ROBOT (X gauche, Y haut, Z avant, mm).

Source unique : lues par `monte_graal_c.py` (CAO) et `capture_graal_c.py` (carte de capture).
"""
import math

SQ3 = math.sqrt(3.0)

# ---------------------------------------------------------------- Graal (au sol, dos à la bordure)
Z_DOS = -109.35          # dos du Graal = plan arrière du robot (bord de la plaque à -109,33)
GR_X, GR_R = 32.0, 3.0   # demi-largeur, arêtes verticales R3
PIED_H, PIED_B = 21.0, 47.0      # pied : hauteur, profondeur depuis le dos (gorge du V : 50)
SOCLE_B = 61.0                   # socle et chapiteau : profondeur (cube de 60 contenu)
FEN_H0, FEN_H1 = 85.0, 115.0     # fenêtre ouverte devant et sur les côtés
PAROI_X, PAROI_B = 20.0, 6.0     # paroi arrière : X ±20, 6 d'épaisseur
CHAP_H1 = 135.0                  # haut du chapiteau
COUPE_Z = Z_DOS + 24.0           # axe de la coupe (-85,35)
# profil de la coupe (rayon, hauteur), tourné autour de son axe : pied, tige, vasque creuse
COUPE = [(0.0, 135.0), (14.0, 135.0), (14.0, 137.0), (5.0, 146.0), (5.0, 150.0), (18.0, 168.0),
         (18.0, 170.0), (16.5, 170.0), (3.5, 152.0), (0.0, 152.0)]
POCHE_AF, POCHE_P = 6.5, 3.0     # logement hexagonal de la coupe dans le chapiteau
TENON_AF, TENON_H = 6.3, 2.8     # tenon hexagonal sous la coupe
VIS_D, LAM_D, LAM_P = 3.4, 6.2, 3.5      # vis M3 x 18 de la coupe, lamage au plafond de la fenêtre
INSERT_D, INSERT_P = 4.0, 5.0            # insert M3 dans le tenon de la coupe
GRAAL_LEVEE = 195.0              # bas du Graal posé (tablette à 310)

# ---------------------------------------------------------------- colonne, rail, chariot
X_AX = 98.0              # axe de la colonne, des poulies et du servo
COL_Z = -95.0            # axe de la colonne
Y_PLAQUE = 7.5           # dessus de la plaque
RAIL_X = 83.3            # origine du rail et du chariot : rail appuyé sur la colonne (X 88)
RAIL_Y = 191.0           # rail de Y 66 à 316
YC_BAS = 92.0            # centre du chariot en bas
COURSE = 198.0           # tablette de 104-112 (bas) à 302-310 (haut)

# ---------------------------------------------------------------- porte-tablette (position basse)
# (x0, x1, y0, y1, z0, z1)
SEMELLE = (74.0, 78.0, 72.0, 112.0, -105.0, -81.0)     # sur le dessus du chariot (X 78)
AILE = (78.0, 80.0, 81.0, 112.0, -85.0, -81.0)         # devant le chariot, vers l'oreille
OREILLE = (80.0, 87.96, 81.0, 112.0, -85.0, -72.5)     # bloc de serrage, brin intérieur à X 87,96
BRAS = (20.0, 74.0, 104.0, 112.0, -95.0, -83.0)
TABLETTE = (-20.0, 20.0, 104.0, 112.0, -95.0, -62.0)
TROUS_CHARIOT = [(y, z) for y in (YC_BAS - 8.0, YC_BAS + 8.0) for z in (COL_Z + 7.5, COL_Z - 7.5)]
# plaquette d'appui acier sous les deux vis basses du chariot (audit G15) : la semelle n'a que
# 0,8 mm entre ces trous (Z -102,5) et son bord (Z -105), le dos (Z -106,35) interdit de l'élargir
PLAQUETTE = (74.0, 75.0, 80.0, 104.0, -105.0, -99.0)  # logée de 1 mm dans la semelle, à fleur
TROUS_SERRAGE = [(92.5, -77.5), (100.5, -77.5)]        # (Y, Z), M3 x 14 fraisées + écrous
MACHOIRE = (89.34, 94.34, 81.0, 112.0, -84.0, -72.5)
RAINURES_Y = (82.0, 84.0, 86.0, 88.0, 105.0, 107.0, 109.0, 111.0)   # GT2 : pas 2, 1,2 x 0,8
D3, CSK3 = 3.4, 6.4      # passage M3, fraisure 90° (ISO 10642)
ECROU_AF, ECROU_P = 5.6, 2.6

# ---------------------------------------------------------------- poulies GT2 28 dents (imprimées)
Y_P, Y_I = 68.0, 324.0           # axes : motrice (servo), folle (haut)
R_EXT = 8.66                     # diamètre extérieur 17,32 (primitif 17,83)
FLASQUE_D = 22.0
Z_FS = (-73.1, -72.1)            # flasque côté servo
Z_DENT = (-79.7, -73.1)          # denture (courroie de 6 mm : Z -79,4 à -73,4)
Z_FC = (-80.7, -79.7)            # flasque côté colonne
GORGE_D, GORGE_R, DENTS = 1.3, 8.56, 28
Z_PALONNIER = -70.53             # face du palonnier du ST3215
MOYEU_D = 16.0
TETON_D, TETON_L, TETON_R = 2.3, 1.8, 7.0
LAM_POULIE_D, LAM_POULIE_P = 6.5, 6.0    # M3 x 10 DIN 912 : 5,8 mm au-delà du palonnier
EVID_D, EVID_P = 6.2, 2.5        # dégagement de la tête de la vis du palonnier modélisée (Ø5,6 x 2,35)
ROULEMENT = (5.0, 10.0, 4.0)     # MR105ZZ
Z_ROULEMENTS = (-78.4, -74.4)    # centres des deux roulements de la poulie folle
Z_TETE_VIS = -70.4               # appui de la tête de la vis-axe M5 x 20 DIN 7984
Z_CALE = -72.4                   # cale acier 5 x 8 x 1 sur la bague intérieure du roulement haut
Z_RONDELLE = -71.4               # rondelle M5 ISO 7089 (Ø10 x 1), 0,7 mm au-dessus du flasque
CALE = (5.3, 8.0, 1.0)
BOSSE_D, BOSSE_Z = 7.5, (-82.0, -80.4)   # appui imprimé de la bague intérieure du roulement bas

# ---------------------------------------------------------------- courroie (position basse)
COURROIE_Z = (-79.4, -73.4)
R_COURROIE = (8.66, 10.04)
COUPURE_Y = (89.0, 104.0)        # bouts serrés dans l'oreille : 81-89 (bas) et 104-112 (haut)

# ---------------------------------------------------------------- ST3215 (repère de la pièce -> ROBOT)
SERVO_Z0 = Z_PALONNIER + 19.2    # -51,33 : origine de la pièce sur l'axe, palonnier à y 19,2
# robot = (98 - z, 68 + x, -51,33 - y)
TROUS_M2 = [(X_AX - z, Y_P + x) for x in (8.3, 29.0) for z in (10.2, -10.2)]
M2_D, M2_CSK = 2.4, 4.6

# ---------------------------------------------------------------- support moteur
# Le dessus du ST3215 n'est pas plan (MESURÉ sur feetech_sts3215) : deux bandes d'appui à y 16,0
# portent les trous M2 (z ±6,96 à ±11,75) ; un plateau central monte à 17,1 et son étiquette à 17,3
# (x 9,57 à 33,68, z ±6,72) ; le palonnier occupe y 14,7 à 19,2. La plaque appuie sur les bandes.
Z_APPUI_SERVO = SERVO_Z0 - 16.0  # -67,33
PLAQUE_SERVO = (76.0, 113.0, 26.0, 106.0, Z_APPUI_SERVO - 3.0, Z_APPUI_SERVO)
PLATEAU = (X_AX - 7.3, X_AX + 7.3, Y_P + 8.5, Y_P + 34.6, 1.5)   # dégagement : plateau et ses dépouilles, y 17,5
# bouts des vis du boîtier (Ø4, x 32,9, z ±10) : 0,07 au-dessus des bandes d'appui
VIS_BOITIER = [(X_AX - 10.0, Y_P + 32.8), (X_AX + 10.0, Y_P + 32.8)]
VIS_BOITIER_D, VIS_BOITIER_P = 4.6, 0.3
BLOC_COLONNE = (86.0, 110.0, 26.0, 55.0, -85.0, Z_APPUI_SERVO - 3.0)
TENON_X = (95.1, 100.9)          # dans la rainure avant de la colonne, 1,5 de profondeur
BUTEE_BAS = (79.0, 84.0, 70.0, 81.0, -84.0, Z_APPUI_SERVO - 3.0)
PASSAGE_PALONNIER = 21.0
TROUS_M5 = (33.0, 48.0)
D5, LAM5_D, LAM5_FOND = 5.5, 9.5, -78.0   # M5 x 12 DIN 912 : 5 mm sous la face (fond de rainure à 6,1)

# ---------------------------------------------------------------- support de poulie haute
PLAQUE_HAUTE = (88.0, 110.0, 310.0, 337.0, -85.0, -82.0)
PLAQUE_INT = (76.0, 88.0, 310.0, 337.0, -84.5, -82.0)
BUTEE_HAUT = (76.0, 85.5, 310.0, 337.0, -82.0, -72.5)
AXE_D = 5.3

