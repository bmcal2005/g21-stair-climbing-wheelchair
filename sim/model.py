"""G21 stair-climbing wheelchair - MuJoCo model built from the CAD parameters (params.py).

Frames: MuJoCo x = CAD X (forward), y = CAD Z (left/outboard), z = CAD Y (up). Units m, kg.
Tracks are modelled the standard way for physics engines: every pulley/road roller is a
hinge, and all rollers on one belt are tied to the drive drum by joint-equality constraints
(q_roller = R_drum/r_roller * q_drum). That makes the whole belt move at one surface speed
and puts ALL of the belt's traction through one drive actuator, like a real track.
"""
import math, sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import params as P

mm = 1e-3

# ---------------------------------------------------------------- MASS BUDGET (edit me)
# Replace with SolidWorks Mass Properties when you have them (Tools > Evaluate > Mass Properties).
MASS = dict(
    chassis=66.0,          # plates, drums, belts, shafts, motors, battery 9 kg, belly pan, tower
    chassis_com=(0.36, 0.0, 0.14),
    flipper=4.0,           # each: arm + hub + tip pulley + belt
    seat=18.0,             # cradle + boards + cushions + footrest
    seat_com=(0.02, 0.0, 0.16),        # from seat pivot
    rider=100.0,           # design rider (ISO 7176 test dummy is 100 kg)
    rider_com=(-0.03, 0.0, 0.39),      # from seat pivot: ~250 mm above the cushion
)

# ---------------------------------------------------------------- CAD mass properties (if present)
# cad_extract.py writes cad_mass.json from your SolidWorks assembly; when it exists it replaces
# the estimates above (masses, centres of mass and inertias). The rider stays a 100 kg dummy.
CAD = None
_cad_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cad_mass.json')
if os.path.exists(_cad_path):
    import json as _json
    CAD = _json.load(open(_cad_path))
    _g = CAD['groups']
    _c = _g['chassis']['com_mm']
    MASS['chassis'] = _g['chassis']['mass_kg']
    MASS['chassis_com'] = (_c[0] / 1000, 0.0, _c[1] / 1000)
    _s = _g['seat']['com_mm']
    MASS['seat'] = _g['seat']['mass_kg']
    MASS['seat_com'] = ((_s[0] - P.PIV[0]) / 1000, 0.0, (_s[1] - P.PIV[1]) / 1000)   # from seat pivot
    MASS['flipper'] = (_g['flipper_L']['mass_kg'] + _g['flipper_R']['mass_kg']) / 2
    _f = _g['flipper_L']['com_mm']
    MASS['flipper_com'] = ((_f[0] - P.WB) / 1000, (_f[1] - P.AXLE_Y) / 1000)          # from pivot, flipper stowed at 0 deg
    def _diag(I):   # drawing (X fwd, Y up, Z left) -> sim (x fwd, y left, z up): xx, zz(sim y)=ZZ, sim z = YY
        return (abs(I[0][0]), abs(I[2][2]), abs(I[1][1]))
    MASS['chassis_I'] = _diag(_g['chassis']['inertia_kgm2_about_com'])
    MASS['seat_I'] = _diag(_g['seat']['inertia_kgm2_about_com'])
    MASS['flipper_I'] = _diag(_g['flipper_L']['inertia_kgm2_about_com'])

# ---------------------------------------------------------------- geometry from params
R_DRUM = (P.DRUM_R + P.BELT_T) * mm        # 0.115 belt outer radius on drums
R_TIP = (P.TIP_R + P.BELT_T) * mm          # 0.075
AX_Z = P.AXLE_Y * mm                       # 0.115
WB = P.WB * mm                             # 0.700
FL = P.FLIP_L * mm                         # 0.300
Y_MAIN = (P.Z_MAIN[0] + P.Z_MAIN[1]) / 2 * mm; HW_MAIN = P.TRK_W / 2 * mm
Y_FLIP = (P.Z_FLIP[0] + P.Z_FLIP[1]) / 2 * mm; HW_FLIP = P.FLP_W / 2 * mm
PIV = (P.PIV[0] * mm, P.PIV[1] * mm)
R_ROLL = 0.030                             # bottom-run rollers (stand-in for road wheels + belt)
R_FROLL = 0.025
N_ROLL = 31                                # bottom-run rollers per side, 20 mm pitch -> belt line ripple < 2 mm
N_FROLL = 13                               # flipper lower-run rollers

# stairs (7 in rise x 11 in run, rounded nosing)
RISE, RUN = P.STAIR_RISE * mm, P.STAIR_RUN * mm
N_STEPS = 7
X_STAIR = 1.40               # world x of first riser
LANDING = 1.6
NOSE_R = 0.012

# footplate in seat frame (from pivot), deployed position (checks.py)
FP_X = ((P.FOOT_PIV_REL[0] + P.FOOT_FWD) * mm, (P.FOOT_PIV_REL[0] + P.FOOT_FWD + 180) * mm)
FP_Z = (P.FOOT_PIV_REL[1] - P.FOOT_DROP - 5) * mm
FOOT_PIV = (P.FOOT_PIV_REL[0] * mm, P.FOOT_PIV_REL[1] * mm)

ACT_BASE = (-0.044, 0.300)    # actuator base pin, chassis frame (x, z)
CRANK = P.CRANK * mm

# ---------------------------------------------------------------- hard points measured from YOUR assembly
# (cad_process.py) replace the drawing values when present. Anything implausible (>40 % off) is ignored.
MESHES = []
if CAD is not None:
    _hp = CAD.get('hardpoints', {})
    def _ok(new, old):
        return old == 0 or abs(new - old) <= 0.4 * abs(old)
    def _set(name, new, old):
        if _ok(new, old): return new
        print(f'[model] ignoring CAD {name} = {new:.4f} (drawing {old:.4f}) - looks wrong'); return old
    if 'drum_r' in _hp: R_DRUM = _set('drum radius', (_hp['drum_r'] + P.BELT_T) * mm, R_DRUM)
    if 'rear_axle' in _hp: AX_Z = _set('axle height', _hp['rear_axle'][1] * mm, AX_Z)
    if 'front_axle' in _hp and 'rear_axle' in _hp:
        WB = _set('wheelbase', (_hp['front_axle'][0] - _hp['rear_axle'][0]) * mm, WB)
    if 'flip_len' in _hp: FL = _set('flipper length', _hp['flip_len'] * mm, FL)
    if 'tip_r' in _hp: R_TIP = _set('tip pulley radius', (_hp['tip_r'] + P.BELT_T) * mm, R_TIP)
    if 'seat_pivot' in _hp:
        PIV = (_set('seat pivot x', _hp['seat_pivot'][0] * mm, PIV[0]), _set('seat pivot y', _hp['seat_pivot'][1] * mm, PIV[1]))
    if 'crank_pin' in _hp:
        _c = math.hypot(_hp['crank_pin'][0] * mm - PIV[0], _hp['crank_pin'][1] * mm - PIV[1])
        CRANK = _set('crank length', _c, CRANK)
    if 'act_base_pin' in _hp:
        ACT_BASE = (_hp['act_base_pin'][0] * mm, _hp['act_base_pin'][1] * mm)
    _here = os.path.dirname(os.path.abspath(__file__))
    MESHES = [dict(m, path=os.path.join(_here, m['file'])) for m in CAD.get('meshes', [])
              if os.path.exists(os.path.join(_here, m['file']))]


def flipper_rollers():
    """Roller centres along the flipper's lower belt run, in flipper frame (x along arm)."""
    s = (R_DRUM - R_TIP) / FL                  # sin of wrap tangent angle (7.66 deg)
    n = (s, -math.sqrt(1 - s * s))              # outward normal of lower run
    p1 = (R_DRUM * n[0], R_DRUM * n[1]); p2 = (FL + R_TIP * n[0], R_TIP * n[1])
    pts = []
    k = N_FROLL
    for i in range(1, k + 1):
        t = i / (k + 1)
        x = p1[0] + t * (p2[0] - p1[0]); z = p1[1] + t * (p2[1] - p1[1])
        pts.append((x - R_FROLL * n[0], z - R_FROLL * n[1]))
    return pts


def build_xml(mu=0.8, mu_edge=1.2, mu_left=None, mu_edge_left=None, rider=None, drive_limit=400.0, flip_limit=600.0):
    """mu: belt on floor/treads/risers. mu_edge: lugged belt on stair nosings.
    *_left: friction on the left half of the stairs (None = same as right)."""
    mu_left = mu if mu_left is None else mu_left
    mesh_assets = ''.join(f'    <mesh name="cad_{i}" file="{m["path"]}" inertia="shell"/>\n' for i, m in enumerate(MESHES))
    def mesh_geoms(body, ind):
        return ''.join(f'{ind}<geom class="cad" mesh="cad_{i}" rgba="{m["rgba"]}"/>\n'
                       for i, m in enumerate(MESHES) if m['body'] == body).rstrip('\n')
    mu_edge_left = mu_edge if mu_edge_left is None else mu_edge_left
    rider = MASS['rider'] if rider is None else rider
    # combined seat + rider body
    ms, mr = MASS['seat'], rider
    cs, cr = MASS['seat_com'], MASS['rider_com']
    mseat = ms + mr
    cseat = tuple((ms * a + mr * b) / mseat for a, b in zip(cs, cr))
    # inertia: rider as 0.45 x 0.45 x 0.75 box, seat as 0.46 x 0.44 x 0.5
    sI = MASS.get('seat_I', (ms * (0.44**2 + 0.5**2) / 12, ms * (0.46**2 + 0.5**2) / 12, ms * (0.46**2 + 0.44**2) / 12))
    Iyy = mr * (0.45**2 + 0.75**2) / 12 + sI[1] \
        + ms * ((cs[0]-cseat[0])**2 + (cs[2]-cseat[2])**2) + mr * ((cr[0]-cseat[0])**2 + (cr[2]-cseat[2])**2)
    Ixx = mr * (0.45**2 + 0.75**2) / 12 + sI[0] + ms*(cs[2]-cseat[2])**2 + mr*(cr[2]-cseat[2])**2
    Izz = mr * (0.45**2 * 2) / 12 + sI[2]

    roll_m = 0.08
    n_rollers = 2 * (2 + N_ROLL) + 2 * (1 + N_FROLL)
    mch = max(5.0, MASS['chassis'] - n_rollers * roll_m)
    L = []
    a = L.append
    a(f'''<mujoco model="G21 stair-climbing wheelchair">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" cone="elliptic" impratio="10" integrator="implicitfast"/>
  <size memory="200M"/>
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5"/></visual>
  <default>
    <geom solref="0.004 1" solimp="0.95 0.99 0.001"/>
    <default class="roll"><geom type="cylinder" contype="2" conaffinity="0" group="{3 if MESHES else 0}" rgba="0.12 0.12 0.12 1" condim="3" friction="{mu} 0.01 0.001"/>
      <joint type="hinge" axis="0 1 0" damping="0.02" armature="0.002"/></default>
    <default class="vis"><geom contype="0" conaffinity="0" group="{4 if MESHES else 1}"/></default>
    <default class="rider"><geom contype="0" conaffinity="0" group="1"/></default>
    <default class="cad"><geom type="mesh" contype="0" conaffinity="0" group="1"/></default>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.82 0.80" rgb2="0.74 0.74 0.72" width="512" height="512"/>
    <material name="floor" texture="grid" texrepeat="8 8"/>
    <material name="stair" rgba="0.72 0.70 0.66 1"/>
    <material name="stairwet" rgba="0.45 0.6 0.78 1"/>
    <material name="alu" rgba="0.70 0.72 0.75 1"/>
    <material name="blue" rgba="0.16 0.36 0.70 1"/>
    <material name="seat" rgba="0.15 0.15 0.18 1"/>
    <material name="skin" rgba="0.85 0.55 0.35 0.9"/>
    <material name="foot" rgba="0.9 0.3 0.2 0.9"/>
{mesh_assets}  </asset>
  <worldbody>
    <light pos="1.5 -2 4" dir="-0.2 0.5 -1" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <geom name="floor" type="plane" size="8 3 0.1" material="floor" friction="{mu} 0.01 0.001" priority="1" contype="1" conaffinity="3"/>''')
    # stairs: left half (y>0) and right half (y<0)
    # Each step = riser strip (below the nosing) + tread block + nosing capsule, so every edge
    # contact lands on the nosing geom and can carry its own friction (lugged belt hooking the edge).
    for side, y0, m_, me in (('L', 0.6, mu_left, mu_edge_left), ('R', -0.6, mu, mu_edge)):
        mat = 'stairwet' if (side == 'L' and mu_left != mu) else 'stair'
        for i in range(1, N_STEPS + 1):
            x0 = X_STAIR + (i - 1) * RUN
            xl = RUN if i < N_STEPS else RUN + LANDING
            h = i * RISE
            r = NOSE_R
            a(f'    <geom name="step{side}{i}" type="box" size="{(xl-r)/2:.4f} 0.3 {h/2:.4f}" pos="{x0+r+(xl-r)/2:.4f} {y0/2:.3f} {h/2:.4f}" material="{mat}" friction="{m_} 0.01 0.001" priority="1" contype="1" conaffinity="3"/>')
            a(f'    <geom name="riser{side}{i}" type="box" size="{r/2:.4f} 0.3 {(h-r)/2:.4f}" pos="{x0+r/2:.4f} {y0/2:.3f} {(h-r)/2:.4f}" material="{mat}" friction="{m_} 0.01 0.001" priority="1" contype="1" conaffinity="3"/>')
            a(f'    <geom name="nose{side}{i}" type="capsule" size="{r} 0.3" pos="{x0+r:.4f} {y0/2:.3f} {h-r:.4f}" euler="1.5708 0 0" material="{mat}" friction="{me} 0.01 0.001" priority="2" contype="1" conaffinity="3"/>')

    # ---------------- chassis
    a(f'''    <body name="chassis" pos="0 0 0.002">
      <freejoint name="root"/>
{mesh_geoms("chassis", "      ")}
      <inertial pos="{MASS['chassis_com'][0]} 0 {MASS['chassis_com'][2]}" mass="{mch:.2f}" diaginertia="{(' '.join(f'{v:.4f}' for v in MASS['chassis_I'])) if 'chassis_I' in MASS else f'{mch*(0.5**2+0.25**2)/12:.3f} {mch*(0.86**2+0.25**2)/12:.3f} {mch*(0.86**2+0.5**2)/12:.3f}'}"/>
      <geom name="belly" type="box" size="0.43 0.130 0.0075" pos="0.35 0 0.043" material="alu" contype="2" conaffinity="0" friction="0.3" group="{3 if MESHES else 0}"/>
      <geom name="xmem" type="box" size="0.40 0.13 0.02" pos="0.35 0 0.23" class="vis" material="alu"/>
      <geom type="box" size="0.12 0.065 0.105" pos="0.35 0 0.155" class="vis" rgba="0.2 0.5 0.25 1"/>''')
    for sgn, s in ((1, 'L'), (-1, 'R')):
        yp_in = sgn * (P.Z_IN + 4) * mm; yp_out = sgn * (P.Z_OUTi + 4) * mm
        for yp in (yp_in, yp_out):
            a(f'      <geom type="box" size="0.43 0.004 0.1075" pos="0.35 {yp:.4f} 0.1425" class="vis" material="blue"/>')
        y = sgn * Y_MAIN
        # top belt run (visual)
        a(f'      <geom type="box" size="{WB/2} {HW_MAIN} 0.0075" pos="{WB/2} {y:.4f} {2*AX_Z-0.0075}" class="vis" rgba="0.1 0.1 0.1 1"/>')
        a(f'      <geom type="box" size="{WB/2} {HW_MAIN} 0.0075" pos="{WB/2} {y:.4f} 0.0075" class="vis" rgba="0.1 0.1 0.1 1"/>')
        # drums (rear = drive)
        for nm, x in (('drumR', 0.0), ('drumF', WB)):
            a(f'''      <body name="{nm}_{s}" pos="{x} {y:.4f} {AX_Z}">
        <joint name="{nm}_{s}" class="roll" armature="{0.3 if nm=='drumR' else 0.01}"/>
        <geom name="g_{nm}_{s}" class="roll" size="{R_DRUM} {HW_MAIN}" euler="1.5708 0 0" mass="{roll_m}"/>
        <geom type="box" size="0.02 {HW_MAIN+0.001} 0.06" class="vis" rgba="0.8 0.6 0.1 1"/>
      </body>''')
        for i in range(N_ROLL):
            x = 0.05 + i * 0.02
            a(f'''      <body name="r{i}_{s}" pos="{x:.3f} {y:.4f} {R_ROLL}">
        <joint name="r{i}_{s}" class="roll"/>
        <geom name="g_r{i}_{s}" class="roll" size="{R_ROLL} {HW_MAIN}" euler="1.5708 0 0" mass="{roll_m}"/>
      </body>''')
        # flipper
        yf = sgn * Y_FLIP
        arm_y = sgn * (P.Z_ARM[0] + P.Z_ARM[1]) / 2 * mm
        a(f'''      <body name="flip_{s}" pos="{WB} 0 {AX_Z}">
        <joint name="flip_{s}" type="hinge" axis="0 -1 0" range="-1.0 2.6" damping="5" armature="0.5"/>
{mesh_geoms("flipper_" + s, "        ")}
        <inertial pos="{MASS.get('flipper_com', (FL*0.55, 0))[0]:.4f} {yf:.4f} {MASS.get('flipper_com', (0, 0))[1]:.4f}" mass="{max(0.3, MASS['flipper'] - (N_FROLL+1)*roll_m):.2f}" diaginertia="{(' '.join(f'{v:.4f}' for v in MASS['flipper_I'])) if 'flipper_I' in MASS else '0.02 0.05 0.05'}"/>
        <geom type="box" size="{FL/2+0.03} 0.005 0.045" pos="{FL/2} {arm_y:.4f} 0" class="vis" material="alu"/>
        <body name="tip_{s}" pos="{FL} {yf:.4f} 0">
          <joint name="tip_{s}" class="roll"/>
          <geom name="g_tip_{s}" class="roll" size="{R_TIP} {HW_FLIP}" euler="1.5708 0 0" mass="{roll_m}"/>
          <geom type="box" size="0.015 {HW_FLIP+0.001} 0.04" class="vis" rgba="0.8 0.6 0.1 1"/>
        </body>''')
        for i, (fx, fz) in enumerate(flipper_rollers()):
            a(f'''        <body name="fr{i}_{s}" pos="{fx:.4f} {yf:.4f} {fz:.4f}">
          <joint name="fr{i}_{s}" class="roll"/>
          <geom name="g_fr{i}_{s}" class="roll" size="{R_FROLL} {HW_FLIP}" euler="1.5708 0 0" mass="{roll_m}"/>
        </body>''')
        a('      </body>')
    # ---------------- seat + rider
    seat_x0, seat_x1 = -0.23, 0.23
    a(f'''      <body name="seat" pos="{PIV[0]} 0 {PIV[1]}">
        <joint name="seat" type="hinge" axis="0 -1 0" range="-0.62 0.62" damping="20" armature="1"/>
{mesh_geoms("seat", "        ")}
        <inertial pos="{cseat[0]:.4f} 0 {cseat[2]:.4f}" mass="{mseat:.1f}" diaginertia="{Ixx:.2f} {Iyy:.2f} {Izz:.2f}"/>
        <geom type="box" size="0.23 0.22 0.0575" pos="0 0 0.0975" class="vis" material="seat"/>
        <geom type="box" size="0.03 0.22 0.25" pos="-0.25 0 0.38" euler="0 -0.14 0" class="vis" material="seat"/>
        <geom type="box" size="0.012 0.22 0.0125" pos="0.245 0 0.04" class="vis" material="alu"/>
        <geom name="crank" type="box" size="0.012 0.03 0.05" pos="0 0.115 -0.05" class="vis" material="alu"/>
        <geom type="box" size="0.012 0.18 {(-FP_Z)/2:.3f}" pos="{FOOT_PIV[0]+0.06:.3f} 0 {(FOOT_PIV[1]+FP_Z)/2:.3f}" class="vis" material="alu"/>
        <geom name="footplate" type="box" size="{(FP_X[1]-FP_X[0])/2:.3f} 0.19 0.0025" pos="{(FP_X[0]+FP_X[1])/2:.3f} 0 {FP_Z+0.0025:.3f}" class="vis" material="foot"/>
        <!-- rider (visual + mass only) -->
        <geom type="capsule" size="0.16 0.17" pos="-0.12 0 0.48" class="rider" material="skin"/>
        <geom type="sphere" size="0.11" pos="-0.12 0 0.92" class="rider" material="skin"/>
        <geom type="capsule" size="0.07 0.19" pos="0.08 0.1 0.22" euler="0 1.5708 0" class="rider" material="skin"/>
        <geom type="capsule" size="0.07 0.19" pos="0.08 -0.1 0.22" euler="0 1.5708 0" class="rider" material="skin"/>
        <geom type="capsule" size="0.055 0.17" pos="0.30 0.1 0.02" class="rider" material="skin"/>
        <geom type="capsule" size="0.055 0.17" pos="0.30 -0.1 0.02" class="rider" material="skin"/>
        <site name="rider_com" pos="{cseat[0]:.4f} 0 {cseat[2]:.4f}" size="0.02" rgba="1 0 0 1"/>
      </body>
      <geom name="tower" type="box" size="0.05 0.01 0.085" pos="{PIV[0]} 0.125 0.315" class="vis" material="alu"/>
      <geom name="tower2" type="box" size="0.05 0.01 0.085" pos="{PIV[0]} -0.125 0.315" class="vis" material="alu"/>
      <site name="act_base" pos="{ACT_BASE[0]} 0.114 {ACT_BASE[1]}" size="0.012" rgba="0.9 0.6 0.1 1"/>
      <site name="imu" pos="0.35 0 0.2" size="0.01"/>
    </body>
  </worldbody>
  <equality>''')
    for s in ('L', 'R'):
        for nm in ['drumF'] + [f'r{i}' for i in range(N_ROLL)]:
            r = R_DRUM if nm == 'drumF' else R_ROLL
            a(f'    <joint joint1="{nm}_{s}" joint2="drumR_{s}" polycoef="0 {R_DRUM/r:.5f} 0 0 0" solref="0.004 1"/>')
        a(f'    <joint joint1="tip_{s}" joint2="drumR_{s}" polycoef="0 {R_DRUM/R_TIP:.5f} 0 0 0" solref="0.004 1"/>')
        for i in range(len(flipper_rollers())):
            a(f'    <joint joint1="fr{i}_{s}" joint2="drumR_{s}" polycoef="0 {R_DRUM/R_FROLL:.5f} 0 0 0" solref="0.004 1"/>')
    a('''  </equality>
  <actuator>''')
    for s in ('L', 'R'):
        a(f'    <motor name="drive_{s}" joint="drumR_{s}" ctrlrange="-{drive_limit} {drive_limit}"/>')
    for s in ('L', 'R'):
        a(f'    <position name="flipper_{s}" joint="flip_{s}" kp="4000" kv="150" forcerange="-{flip_limit} {flip_limit}"/>')
    a('    <position name="seat_act" joint="seat" kp="30000" kv="1500" forcerange="-400 400"/>')
    a('''  </actuator>
  <sensor>
    <framequat name="q_chassis" objtype="body" objname="chassis"/>
    <framequat name="q_seat" objtype="body" objname="seat"/>
  </sensor>
</mujoco>''')
    return '\n'.join(L)


if __name__ == '__main__':
    import mujoco
    xml = build_xml()
    open(os.path.join(os.path.dirname(__file__), 'g21_chair.xml'), 'w').write(xml)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    tot = sum(m.body_mass)
    print('bodies', m.nbody, 'joints', m.njnt, 'total mass %.1f kg' % tot)
    print('flipper rollers', flipper_rollers())
