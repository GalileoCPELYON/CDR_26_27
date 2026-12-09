"""Cotes du préhenseur : source unique pour les scripts de pièces et d'assemblages (repère ROBOT, mm).

X gauche, Y haut, Z avant, origine base_footprint. Les pièces mobiles sont modélisées dans leur
position de référence : axe de roulis à Y = L_REF, roulis 0, pont à plat, doigt fermé, chariots de
tenaille à xc = 0 (bout avant du chariot à Z 0), bras desserrés (c = 0), levée nulle.
"""
# ---------------------------------------------------------------- tête : ascenseur
L_REF = 200.0            # hauteur de l'axe de roulis des pièces mobiles telles que modélisées
L_MIN, L_MAX = 90.0, 334.0   # course de l'axe de roulis (au sol) ; 334 = prise de S3 sur une pile de 340
CL_Z0, CL_Z1 = 57.0, 61.0    # cloison alu 4 mm (dos à Z 57)
CL_X = 55.0                  # demi-largeur du fût de la cloison
CL_Y0, CL_Y1 = 7.7, 336.0    # pied sur la plaque du châssis (dessus Y 7,7), haut sous le toit (337,4)
CL_EAR_X, CL_EAR_Y0, CL_EAR_Y1 = 128.0, 296.0, 336.0   # bande haute, vissée aux montants avant
UPRIGHT_Z0 = 87.67           # face arrière des montants avant (X ±110 à ±130)
R12_Y0, R12_Y1 = 36.0, 336.0  # rail MGN12 de 300 mm
R12_H = 8.07                 # hauteur du rail (pièce encodeurs/mgn12_rail : Y −5,57 à 2,5)
CAR12_TOP = CL_Z1 + 13.07    # dessus du chariot MGN12H (13,07 au-dessus du bas du rail)
CAR12_DY = -30.0             # milieu du chariot sous l'axe de roulis (trous du chariot hors de ceux du servo)
PL_Z0, PL_Z1 = CAR12_TOP, CAR12_TOP + 4.0      # platine alu 4 mm
PL_X0, PL_X1 = -44.0, 24.0
PL_DY0, PL_DY1 = -52.0, 12.0
SERVO_BACK = PL_Z1           # dos du STS3215 (Y pièce −18,6) sur la platine
HORN = SERVO_BACK + 18.6 + 19.2   # face du palonnier menant = dos du flasque
# courroie : moteur en haut à droite derrière la cloison, poulie folle en bas
BELT_X = -29.0               # axe des poulies
BELT_Z0, BELT_Z1 = 62.0, 68.0
BELT_PR = 6.37               # rayon primitif d'une poulie GT2 de 20 dents
MOTOR_Y, IDLER_Y = 314.0, 20.0
# ---------------------------------------------------------------- tête : groupe de roulis
FL_Z0, FL_Z1 = HORN, HORN + 4.0      # flasque alu 4 mm
PAD_Z1 = FL_Z1 + 4.0                 # patin EVA 4 mm : face de prise
GRIP = PAD_Z1                        # face proche de la pierre tenue
FL_X = 57.0
FL_DY0, FL_DY1 = -25.0, 10.0
HINGE_DY, HINGE_Z = 9.0, FL_Z1 + 3.0   # axe du pont (suivant X)
BR_X = 16.0                          # demi-largeur du pont
BR_DY0, BR_DY1 = 8.0, 10.0           # pont inox 2 mm ; dessous = plan de contact (L + 8)
STONE = 110.0
FAR = GRIP + STONE                   # face arrière de la pierre tenue
FG_Z = FAR + 4.5                     # axe du doigt
FG_X = 10.0                          # demi-largeur du doigt
MS_X0, MS_X1 = 41.0, 66.25           # micro-servos SCS0009 (sortie d'axe vers l'extérieur)
MS_Z0, MS_Z1 = HORN - 2.0 - 23.2, HORN - 2.0
MS_DY0, MS_DY1 = -10.0, 2.1
# ---------------------------------------------------------------- tenaille (côté gauche, X > 0)
FLANK_X = 165.0              # face extérieure du flanc plexi
R7_Z0, R7_Z1 = -32.0, 118.0  # rail MGN7 de 150 mm
R7_Y0, R7_Y1 = 106.5, 113.5
R7_H = 4.8
C7_L, C7_H, C7_W = 30.8, 8.0, 17.0   # chariot MGN7H (longueur, hauteur depuis le bas du rail, largeur)
XC_MIN, XC_MAX = -1.0, 118.0         # course du bout avant du chariot
JAW_X0 = 176.5                       # dos des mâchoires (face intérieure, bras desserré)
PAD_T = 9.0                          # patins EVA
PAD_X0 = JAW_X0 - PAD_T              # face des patins, bras desserré (167,5) ; serré : −8
CLAMP, LIFT = 8.0, 4.0
CAM_X0, CAM_X1 = 182.5, 186.5        # plaque de came alu 4 mm
PULLEY_Z_REAR, PULLEY_Z_FRONT = -48.0, 112.0
PULLEY_X, PULLEY_Y = 168.5, 126.0    # courroie au-dessus du chariot
BELT_R0, BELT_R1 = 6.5, 7.9          # courroie GT2 représentée en bande lisse autour des poulies (Ø13)
PATTE_Y0, PATTE_Y1 = 134.0, 142.0    # patte de la came, au-dessus de la courroie
PATTE_Z0, PATTE_Z1 = -38.0, -33.0
