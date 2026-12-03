"""Single source of truth for every dimension (mm, deg). Drawings + checks import this.
World frame: origin on ground under REAR axle centre, on chassis centreline.
+X forward (toward flippers), +Y up, +Z outboard (left side shown; right side mirrors).
"""
import math

# ---------------- stairs / envelope ----------------
STAIR_RISE, STAIR_RUN = 178.0, 279.0             # 7 in x 11 in
STAIR_ANG = math.degrees(math.atan2(STAIR_RISE, STAIR_RUN))
NOSING_PITCH = math.hypot(STAIR_RISE, STAIR_RUN)

# ---------------- main track ----------------
AXLE_Y = 115.0            # axle height
WB = 700.0                # rear axle -> front (flipper pivot) axle
DRUM_R = 100.0            # drum radius (belt inner surface)
BELT_T = 15.0             # track belt thickness incl. lugs (modelled solid)
RW_R = 45.0               # road wheel radius
RW_Y = BELT_T + RW_R      # 60
RW_X = (175.0, 350.0, 525.0)
TIP_R = 60.0              # flipper tip pulley radius
FLIP_L = 300.0            # flipper pivot -> tip pulley centre

# ---------------- lateral stack (Z, one side, from centreline) ----------------
Z_IN = 130.0              # inner plate interior face
T_PL = 8.0                # side plate thickness
GAP = 60.0                # between plates = standoff length
Z_INo = Z_IN + T_PL       # 138 inner plate gap face
Z_OUTi = Z_INo + GAP      # 198 outer plate gap face
Z_OUTo = Z_OUTi + T_PL    # 206 outer plate outer face
TRK_W, FLP_W, SEP_W = 70.0, 50.0, 6.0
Z_DRUM0 = Z_OUTo + 4.0    # 210 main drum inboard face
Z_MAIN = (Z_DRUM0, Z_DRUM0 + TRK_W)                  # 210-280
Z_FLIP = (Z_MAIN[1] + SEP_W, Z_MAIN[1] + SEP_W + FLP_W)  # 286-336
Z_ARM = (Z_FLIP[1] + 2.0, Z_FLIP[1] + 12.0)            # 338-348 (2 mm thrust spacer)
ARM_T = 10.0
HUB_PILOT_L, HUB_FL_T, HUB_BODY_L = 10.0, 8.0, 20.0
Z_HUB_END = Z_ARM[1] + HUB_FL_T + HUB_BODY_L           # 376
SPROCKET_Z = 150.0        # chain plane (both chains)

# UCF206 4-bolt flange unit (Schaeffler/FYH catalogue values) - VERIFY vs STEP
UCF_L, UCF_J, UCF_BOLT_HOLE, UCF_A, UCF_A1, UCF_A2, UCF_B = 108, 83, 12, 31, 14, 18, 38.1
UCF_BORE = 30.0
# inner-ring span measured from mounting face, toward housing side
UCF_RING = (UCF_A2 - UCF_B / 2, UCF_A2 + UCF_B / 2)   # (-1.05, 37.05)

SHAFT_D = 30.0
KEY_W, KEY_T1, KEY_T2 = 8.0, 4.0, 3.3                  # DIN 6885 8x7 for 30 mm
BRG_6006 = (30.0, 55.0, 13.0)                          # d, D, B

# chain #40, 12T motor -> 32T shaft, 46 links
CH_P = 12.7
N_SM, N_LG = 12, 32
PD_SM = CH_P / math.sin(math.pi / N_SM)    # 49.07
PD_LG = CH_P / math.sin(math.pi / N_LG)    # 129.57
CH_C = 146.8
MOTOR_R_X = CH_C                   # rear drive motor output shaft x
MOTOR_F_X = WB - CH_C              # flipper motor output shaft x
MOTOR_BOX = (140.0, 110.0, 100.0)  # envelope x, y, z(inward from Z_IN)

# ---------------- side plates ----------------
PL_X = (-80.0, 780.0)
PL_Y = (35.0, 250.0)
PL_R = 15.0
TENSION_SLOT = 8.0                 # +/- travel on rear axle + rear motor
STANDOFFS = [(-60, 228), (250, 75), (250, 195), (450, 75), (450, 195), (760, 228)]   # heads clear belt (r>=121 from axles / y<=201.5) and belly flange (y>=68.5)
XMEM_X = (0.0, 700.0)              # 40x40 cross members (top), centre x
XMEM_Y = 230.0                     # centre y (210-250)
XMEM_LEN = 2 * Z_IN                # 260
TOWER_BOLTS = [(310, 160), (390, 160), (310, 230), (390, 230)]
BELLY_BOLTS = [(120, 50), (330, 50), (540, 50)]
LIGHT_OUT = [(250, 145, 70), (350, 150, 60), (450, 145, 70)]   # outer plate lightening (x,y,dia)
LIGHT_IN = [(240, 135, 50), (460, 135, 50)]                    # inner plate lightening
MOTOR_HOLE_D = 40.0
MOTOR_PCD, MOTOR_BOLT = 70.0, 6.6      # PLACEHOLDER pattern 4x M6 - replace with your motor
RW_HOLE = 13.0                     # M12 clearance (16 mm shoulder seats on face)

# ---------------- seat ----------------
PIV = (350.0, 400.0)               # seat pivot axis (world x,y)
SEAT_HALF_W = 220.0                # outside of 25x25 rails
TUBE = 25.0
FRAME_Y0 = 40.0                    # frame tube bottom above pivot (seat frame CS)
SEAT_HALF_L = 230.0
BACK_H, BACK_RECLINE = 500.0, 8.0
CRANK = 100.0                      # actuator lug arm below pivot
Z_TOWER = (Z_IN - 8.0, Z_IN)       # 122-130
Z_SEATLUG = (109.0, 119.0)
SEAT_RANGE = 35.0
# actuator (e.g. 6 in stroke heavy-duty) - VERIFY vs your actuator datasheet
ACT_RET, ACT_STROKE, ACT_PIN = 318.0, 152.0, 10.0
FOOT_PIV_REL = (245.0, 52.5)
FOOT_DROP = 372.5                  # pivot -> footplate top (seat frame CS)
FOOT_FWD = 120.0

def rot(p, deg, c=(0, 0)):
    a = math.radians(deg)
    x, y = p[0] - c[0], p[1] - c[1]
    return (c[0] + x * math.cos(a) - y * math.sin(a), c[1] + x * math.sin(a) + y * math.cos(a))
