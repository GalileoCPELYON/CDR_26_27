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
NEMA_FACE = 48.0             # face du NEMA 17 sur 4 entretoises de 9 mm derrière la cloison : arbre (24 mm) jusqu'à Z 72, sous la platine
# ---------------------------------------------------------------- tête : groupe de roulis
FL_Z0, FL_Z1 = HORN, HORN + 4.0      # flasque alu 4 mm
GRIP = FL_Z1 + 4.0                   # patin EVA 4 mm de la tête : face proche de la pierre tenue
FL_X = 57.0
FL_DY0, FL_DY1 = -25.0, 10.0
HINGE_DY, HINGE_Z = 9.0, FL_Z1 + 3.0   # axe du pont (suivant X)
BR_X = 16.0                          # demi-largeur du pont
BR_DY0, BR_DY1 = 8.0, 10.0           # pont inox 2 mm ; dessous = plan de contact (L + 8)
STONE = 110.0
FAR = GRIP + STONE                   # face arrière de la pierre tenue
FG_Z = FAR + 10.5                    # axe du doigt : servo STS3032 coaxial, boîtier au-delà de la face arrière de la pierre
FS_X0 = 13.75                        # face du boîtier du servo du doigt (cannelure vers −X jusqu'à 10,5)
FG_X = 10.0                          # demi-largeur du doigt
MS_X0, MS_X1 = 41.0, 66.25           # micro-servos SCS0009 (sortie d'axe vers l'extérieur)
MS_Z0, MS_Z1 = HORN - 2.0 - 23.2, HORN - 2.0
MS_DY0, MS_DY1 = -10.0, 2.1
MS_AX_DY, MS_AX_Z = -3.95, 103.52   # axe de sortie du micro-servo du pont (suivant +X, cannelure jusqu'à X 66,25)
CRANK_R, CRANK_PHI0 = 12.0, 258.0   # manivelle du pont (palonnier, trou à 12 mm) : angle dans le plan (z, y), pont à plat
HORN_MS_X0 = 64.75                  # face du palonnier du pont (sur le bossage du micro-servo)
BIELLE_X = (67.5, 70.5)             # bielle du pont (PETG 3 mm), entre palonnier et levier
LEVER_X = (71.0, 74.0)              # jambe du levier du pont
# ---------------------------------------------------------------- tenaille (côté gauche, X > 0)
# Révisée le 9 déc. 2026 (voir JOURNAL.md) : mâchoire sur deux biellettes parallèles d'axes verticaux,
# la biellette avant entraînée par un micro-servo Feetech STS3032 porté par le chariot ; pas de came,
# pas de levée. Cotes Z données chariot au bout arrière (xc = 0 : bout avant du chariot à Z 0),
# bras ouvert (biellettes suivant Z). Serré : biellettes tournées de PHI_CLAMP vers l'intérieur.
FLANK_X = 165.0              # face extérieure du flanc plexi
R7_Z0, R7_Z1 = -47.0, 118.0  # rail MGN7 de 165 mm : 15 mm derrière le chariot à XC_MIN (butée sur le fin de course)
R7_Y0, R7_Y1 = 106.5, 113.5
R7_X1 = FLANK_X + 4.8
C7_X0, C7_X1 = FLANK_X + 1.5, FLANK_X + 8.0      # chariot MGN7H
C7_Y0, C7_Y1 = 101.5, 118.5
C7_Z0, C7_Z1 = -30.8, 0.0
C7_HOLES = [(y, z) for y in (104.0, 116.0) for z in (-21.9, -8.9)]   # M2, B 12 × C 13
XC_MIN, XC_MAX = -1.0, 118.0         # course du bout avant du chariot
# courroie GT2 6 mm : moteur N20 à l'arrière (dans la caisse), poulie folle à l'avant (vis M3 dans le flanc)
PULLEY_X, PULLEY_Y = 170.5, 127.5   # poulies de 9 mm (X 166–175) : 1 mm du flanc
PULLEY_Z_REAR, PULLEY_Z_FRONT = -92.0, 96.0   # N20 derrière le bloc batterie (Z ≥ −86,3)
BELT_R0, BELT_R1 = 6.5, 7.9
BELT_X0, BELT_X1 = PULLEY_X - 3.0, PULLEY_X + 3.0
N20_X0, N20_X1 = 130.9, 161.9        # N20 à codeur court (≤ 31 mm) : entre le flanc et le montant 2020 arrière (X ≤ 130)
# biellettes : pivots fixes A (sur la base), mobiles B (sur la chape), entraxe 28 mm suivant Z
LINK_A_Z, LINK_B_Z = -22.0, 6.0
LINK_X = (176.0, 186.0)              # biellette motrice (sur le servo), biellette folle
LINK_Y0, LINK_Y1 = 63.0, 95.5        # biellettes posées sur le palonnier (LINK_Y0 = HORN_Y1)
LINK_W = 6.0
CLAMP = 8.0
PHI_CLAMP = 16.6                     # degrés : 28 · sin(16,6°) = 8 mm
# servo STS3032 sous la base, axe vertical sur le pivot A de la biellette motrice
SV_TOP = 59.0                        # dessus du boîtier ; cannelure jusqu'à 62,25
HORN_Y0, HORN_Y1 = SV_TOP + 1.75, SV_TOP + 4.0   # palonnier simple du STS3032 (sur le bossage), repère du servo de la tenaille gauche
HORN_L, HORN_W, HORN_HOLES = 13.5, 4.0, (6.0, 12.0)   # bras du palonnier : longueur, largeur, trous (rayons)
# base (PETG) : plaque vissée sur le chariot, chape fixe des pivots A, berceau du servo, bride de courroie
KN_Y0, KN_Y1 = 96.0, 100.0           # chape haute des pivots A
BAR_Y0, BAR_Y1 = 59.5, 62.0          # barre basse (pivot A de la biellette folle, trou du servo)
POST_Z0, POST_Z1 = -47.0, -29.0
BASE_X1 = 190.0
BRIDE = (166.0, 176.0, 117.5, 124.5, -45.0, -31.0)
# fin de course de tenaille (référence du codeur du N20) : microswitch à galet `capteurs/microswitch`, corps
# contre le flanc sous le rail, derrière le chariot (repère de la pièce : X longueur → Y, Y vers le galet → Z,
# Z épaisseur → X). Une came de la base appuie sur le galet en reculant : galet libre touché à xc = +1,
# enfoncé de 2 mm à XC_MIN ; au-delà, la came bute sur le corps (xc ≈ −5) avant que le chariot quitte le rail.
LS_ROLLER_Y = 96.0                    # axe du galet
LS_TOP_Z = POST_Z0 + 1.0              # sommet du galet libre
LS_DX = (16.9, 23.1)                  # épaisseur du corps (Z de la pièce)
LS_T = (FLANK_X - LS_DX[0], LS_ROLLER_Y - 4.281, LS_TOP_Z - 16.448)   # origine de la pièce, côté gauche
LS_BODY_TOP = LS_T[2] + 10.244        # dessus du corps (Z)
LS_HOLES = [(LS_T[1] + x, LS_T[2] + 2.144) for x in (-10.523, -0.523)]   # (Y, Z) : 2 × M2 à travers le flanc
LS_WIRE = (86.0, LS_T[2] - 11.0, 6.0)  # (Y, Z, Ø) : passage des fils dans le flanc
CAM_X = (FLANK_X + 1.0, 170.5)       # came de la base, entre flanc et montant, xc = 0 : profil (Y, Z) chanfreiné
CAM_PTS = [(78.0, POST_Z0 + 3.0), (81.0, POST_Z0), (KN_Y1, POST_Z0), (KN_Y1, POST_Z1), (81.0, POST_Z1), (78.0, POST_Z1 - 3.0)]
# capot PETG du fin de course : cache corps, cosses et passage des fils ; ouvert vers l'avant (levier, galet,
# came) et côté flanc ; tenu par les 2 vis M2 du microswitch (M2 × 16)
CAP_X = (FLANK_X, FLANK_X + LS_DX[1] - LS_DX[0] + 0.4, FLANK_X + LS_DX[1] - LS_DX[0] + 2.4)   # flanc, logement, extérieur
CAP_Y = (74.0, 76.0, 96.4, 98.4)      # dessous, logement, dessus (le corps occupe 76,2–96,2)
CAP_Z = (LS_WIRE[1] - 5.6, LS_WIRE[1] - 3.6, LS_BODY_TOP)   # arrière, logement, avant (affleure le corps : butée)
CAP_ROLLER_Z = LS_BODY_TOP - 2.3      # dessus du capot dégagé devant cette cote (galet enfoncé jusqu'à −53,5)
# chape mobile (PETG) et mâchoire (alu 4)
CH_Y0, CH_Y1 = 59.0, 99.0
JAW_X0, JAW_X1 = 176.5, 180.5
JAW_Y0, JAW_Y1 = 10.0, 326.0
JAW_Z0, JAW_Z1 = 14.0, 108.0
PAD_X0 = 167.5                       # face des patins EVA 9 mm, bras ouvert (159,5 serré)
PADS = [(20.0, 90.0), (136.0, 206.0), (240.0, 310.0)]   # un patin par pierre, entre rail et courroie
PAD_Z0, PAD_Z1 = 14.0, 104.0

# ---------------------------------------------------------------- dérivées, contrôles
import math as _m  # noqa: E402
assert LINK_Y0 == HORN_Y1
assert POST_Z0 + XC_MIN < LS_TOP_Z < POST_Z0 + XC_MIN + 2.5          # galet enfoncé (≤ 2,5 mm) au départ
assert C7_Z0 + (LS_BODY_TOP - POST_Z0) > R7_Z0 + 5.0               # butée sur le corps : chariot encore sur le rail
_a = _m.radians(CRANK_PHI0)
CRANK_PIN = (MS_AX_DY + CRANK_R * _m.sin(_a), MS_AX_Z + CRANK_R * _m.cos(_a))   # (y − L, z) du maneton, pont à plat
LEVER_PIN = (CRANK_PIN[0] + HINGE_DY - MS_AX_DY, CRANK_PIN[1] + HINGE_Z - MS_AX_Z)   # parallélogramme : bielle = entraxe servo–charnière
