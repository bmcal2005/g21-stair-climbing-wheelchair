"""Turn the raw SolidWorks dump (cad_raw.json + part STLs) into what the sim uses.

Pure Python + numpy, so you can re-run it on its own after editing the keyword lists below,
without opening SolidWorks again:
    python cad_process.py

Writes
  cad_mass.json   mass / COM / inertia of chassis, flipper_L, flipper_R, seat
                  + hard points measured from your assembly (drums, flipper tip, seat pivot, pins)
                  + the list of render meshes
  cad_parts.csv   one row per part: group, material, mass, position -> check this
  cad_meshes/     your geometry, merged per rigid body and material, in each body's sim frame
"""
import os, json, csv, math, struct, sys
import numpy as np
TOOLS_VERSION = 'v6 (Nov 27)'

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
import params as P

# ------------------------------------------------------------------ keyword lists (edit if needed)
# Names are compared with spaces, '-', '_' and case removed, so 'Seat Actuator Base Bracket<1>'
# becomes 'seatactuatorbasebracket1'. First match wins, in this order:
FORCE_CHASSIS = ['bracket', 'tower', 'actuator', 'standoff', 'tslot', 'beam', '5537t', 'crossmember',
                 'bellypan', 'battery', 'motor', 'sprocket', 'chain', 'bearing', 'ucf']
FLIPPER = ['flipper', 'fliparm', 'fliphub', 'tippulley', 'flippertip', 'flippulley']
SEAT = ['seat', 'cradle', 'cushion', 'board', 'footrest', 'footplate', 'hanger', 'backrest', 'gusset', 'crank']
DRUM = ['drum']
TIP = ['tippulley', 'flippertip', 'tip', 'pulley']
PIN = ['pin', 'clevis', 'shoulderscrew', '93856a']
MIN_MESH_MASS_KG = 0.005        # skip screws/nuts/washers in the render meshes (they still count for mass)
MESH_SKIP = ['screw', 'bolt', 'nut', 'washer', 'standoff', '91292a', '92095a', '92981a', '93856a', '91115a', '91290a']
MESH_CELL_M = 0.002             # simplify render meshes by merging vertices closer than ~2 mm (invisible in the video)

# Density used for any part WITHOUT a SolidWorks material (SolidWorks then assumes 1000 kg/m3).
# mass = your CAD volume x this density, which is exactly what assigning the material would give.
# First keyword match wins; anything unmatched is 6061 aluminium.
DENSITY = [
    (['cushion', 'foam'], 60, 'foam'),
    (['board', 'plywood'], 650, 'plywood'),
    (['belt', 'track'], 1150, 'rubber'),
    (['1485n', 'bearing', 'ucf'], 7200, 'cast iron'),
    (['319', 'motor'], 3500, 'gearmotor (avg)'),
    (['screw', 'bolt', 'nut', 'washer', 'standoff', 'shaft', 'axle', 'pin', 'key', 'sprocket', 'chain',
      'rod', '91292a', '92095a', '92981a', '93856a', '91115a', '91290a'], 7900, 'steel'),
    (['battery'], 2000, 'battery'),
]
DEFAULT_DENSITY = (2700, '6061 aluminium')
MAX_PART_SIZE_M = 1.5           # a part bigger than this is an import/units error -> left out (warned)
# Battery: if no part has 'battery' in its name, add the 9 kg pack from sheet 23 as a point mass.
BATTERY_IF_MISSING = dict(mass_kg=9.0, center_mm=(350.0, 150.0, 0.0), size_mm=(240.0, 210.0, 130.0))
# ------------------------------------------------------------------

MAT_COLORS = [  # (keywords in material name, category, rgba)
    (['rubber', 'neoprene', 'urethane', 'polyurethane', 'silicone'], 'rubber', '0.10 0.10 0.11 1'),
    (['alloy', 'alumin', '6061', '6063', '7075'], 'aluminum', '0.74 0.76 0.79 1'),
    (['steel', 'iron', 'stainless'], 'steel', '0.52 0.54 0.57 1'),
    (['abs', 'nylon', 'pvc', 'acrylic', 'plastic', 'delrin', 'acetal', 'pla', 'foam', 'fabric', 'plywood'], 'plastic', '0.18 0.18 0.21 1'),
]
OTHER_RGBA = '0.20 0.40 0.72 1'


def norm(s):
    return ''.join(ch for ch in (s or '').lower() if ch.isalnum())


def group_of(key):
    if any(w in key for w in FORCE_CHASSIS): return 'chassis'
    if any(w in key for w in FLIPPER): return 'flipper'
    if any(w in key for w in SEAT): return 'seat'
    return 'chassis'


def mat_cat(mat):
    m = (mat or '').lower()
    for words, cat, rgba in MAT_COLORS:
        if any(w in m for w in words): return cat, rgba
    return 'other', OTHER_RGBA


# ------------------------------------------------------------------ STL io
def read_stl(path):
    data = open(path, 'rb').read()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + 50 * n == len(data):
            a = np.frombuffer(data, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n, offset=84)
            return a['v'].astype(np.float64)
    tris, cur = [], []
    for line in data.decode('latin-1').splitlines():
        t = line.strip().split()
        if t and t[0] == 'vertex':
            cur.append([float(x) for x in t[1:4]])
            if len(cur) == 3: tris.append(cur); cur = []
    return np.array(tris, dtype=np.float64).reshape(-1, 3, 3)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True); ln[ln == 0] = 1; n = (n / ln).astype(np.float32)
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rec['n'] = n; rec['v'] = tris
    with open(path, 'wb') as f:
        f.write(b'G21 sim mesh'.ljust(80, b' ')); f.write(struct.pack('<I', len(tris))); f.write(rec.tobytes())


def simplify(tris, cell=None):
    """Vertex-clustering decimation: snap vertices to a grid, drop triangles that collapse, drop duplicates."""
    cell = cell or MESH_CELL_M
    q = np.round(tris / cell).astype(np.int64).reshape(-1, 3)
    verts, vid = np.unique(q, axis=0, return_inverse=True)
    t = vid.reshape(-1, 3)
    keep = (t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])
    t = t[keep]
    if len(t) == 0:
        return tris[:0]
    _, idx = np.unique(np.sort(t, axis=1), axis=0, return_index=True)
    t = t[np.sort(idx)]
    return verts[t].astype(np.float64) * cell


# ------------------------------------------------------------------ main
def process(here=HERE, quiet=False):
    raw = json.load(open(os.path.join(here, 'cad_raw.json')))
    rows = raw['parts']
    problems = list(raw.get('warnings', []))
    nfix = 0
    for r in rows:
        # unit sanity: SolidWorks should report kg / m, but a part can come back in its own document
        # units (g, mm). The part box is always in metres, so use it to detect and fix that.
        bv = float(np.prod(r['box_extent_m'])) if r.get('box_extent_m') else 0
        vol = r.get('volume_m3') or 0
        if bv > 0 and vol > 1.5 * bv and vol / 1e9 <= 1.5 * bv:
            r['volume_m3'] = vol / 1e9; r['mass_kg'] /= 1000.0
            r['com_m'] = [c / 1000.0 for c in r['com_m']]
            r['I_part'] = (np.array(r['I_part']) / 1e9).tolist()
            nfix += 1
    if nfix:
        problems.append(f'{nfix} parts reported mass in g / mm - converted')
    for r in rows:
        r['Rd'] = np.array(r['Rd']); r['Td'] = np.array(r['Td'])       # part (m) -> drawing frame (mm)
        r['com_d'] = r['Rd'] @ (np.array(r['com_m']) * 1000) + r['Td']
        Ip = np.array(r['I_part'])
        r['I_d'] = r['Rd'] @ Ip @ r['Rd'].T
        r['key'] = norm(r['component'] + ' ' + r['file'])
        r['group'] = group_of(r['key'])
        # density fix for parts without a material
        # Only touch parts whose mass is exactly SolidWorks' no-material default (1000 kg/m3).
        # A material you assigned, or a mass you typed in (Mass Properties > Override), is kept as is.
        vol = r.get('volume_m3') or 0.0
        dens_sw = r['mass_kg'] / vol if vol > 0 else 0
        r['density_note'] = (r['material'] or '') + (f' ({dens_sw:.0f} kg/m3 in CAD)' if vol > 0 else ' (CAD mass)')
        if vol > 0 and dens_sw > 25000:
            # denser than any real material: an override typed in grams. e.g. DOGA 319 = 2000 -> 2.0 kg
            f = 1 / 1000.0
            r['mass_kg'] *= f; r['I_d'] = r['I_d'] * f
            r['density_note'] = f"mass override looked like grams ({dens_sw:.0f} kg/m3) -> used {r['mass_kg']:.2f} kg"
            problems.append(f"{r['component']}: mass {r['mass_kg']*1000:.0f} 'kg' is impossible for its size -> treated as grams ({r['mass_kg']:.2f} kg). Fix the override in SolidWorks.")
        elif vol > 0 and abs(dens_sw - 1000) < 20:
            rho, what = DEFAULT_DENSITY
            for words, d_, w_ in DENSITY:
                if any(w in r['key'] for w in words):
                    rho, what = d_, w_; break
            f = rho * vol / r['mass_kg'] if r['mass_kg'] > 0 else 0
            r['mass_kg'] *= f; r['I_d'] = r['I_d'] * f
            r['density_note'] = f'assumed {what} {rho} kg/m3'
        r['outlier'] = max(r['box_extent_m']) > MAX_PART_SIZE_M

    out_l = [r for r in rows if r['outlier']]
    for r in out_l:
        problems.append(f"LEFT OUT: {r['component']} is {max(r['box_extent_m']):.1f} m across (wrong units on import?) - {r['mass_kg']:.0f} kg ignored")
    rows = [r for r in rows if not r['outlier']]
    nodens = sum(1 for r in rows if r['density_note'].startswith('assumed'))
    if nodens:
        problems.append(f'{nodens} parts were at the no-material default (1000 kg/m3) - density assumed by name (see cad_parts.csv)')
    if not any('battery' in r['key'] for r in rows) and BATTERY_IF_MISSING:
        b = BATTERY_IF_MISSING; m_ = b['mass_kg']; sx, sy, sz = (v / 1000 for v in b['size_mm'])
        rows.append(dict(component='battery (not in CAD - added from sheet 23)', file='', config='', material='',
                         mass_kg=m_, volume_m3=0, com_m=[0, 0, 0], Rd=np.eye(3), Td=np.array(b['center_mm']),
                         com_d=np.array(b['center_mm'], float),
                         I_d=np.diag([m_ * (sy**2 + sz**2) / 12, m_ * (sx**2 + sz**2) / 12, m_ * (sx**2 + sy**2) / 12]),
                         box_min_m=[0, 0, 0], box_max_m=[0, 0, 0], box_extent_m=[0, 0, 0], stl='', key='battery',
                         group='chassis', density_note='9 kg pack, point mass', outlier=False, virtual=True))

    # ---- automatic origin alignment from the drums (origin: ground under rear axle, centreline)
    drums = [r for r in rows if any(w in r['key'] for w in DRUM) and r['group'] == 'chassis']
    shift = np.zeros(3)
    hp = {}
    if len(drums) >= 2:
        xs = np.array([d['com_d'][0] for d in drums]); split = (xs.min() + xs.max()) / 2
        rear = [d for d in drums if d['com_d'][0] < split]; front = [d for d in drums if d['com_d'][0] >= split]
        if rear and front:
            rc = np.mean([d['com_d'] for d in rear], axis=0); fc = np.mean([d['com_d'] for d in front], axis=0)
            r_drum = P.DRUM_R          # bounding box would include the guide flange, so use the drawing radius
            ground_y = rc[1] - (r_drum + P.BELT_T)
            zc = np.mean([d['com_d'][2] for d in drums])
            shift = np.array([-rc[0], -ground_y, -zc])
            hp.update(rear_axle=(rc + shift)[:2].tolist(), front_axle=(fc + shift)[:2].tolist())
            if np.linalg.norm(shift) > 2:
                problems.append(f'assembly origin is not the drawing origin: shifted by {np.round(shift, 1).tolist()} mm (automatic)')
    else:
        problems.append('could not find the drive drums by name (keyword "drum") - dimension check and origin alignment skipped')
    for r in rows:
        if r.get('virtual'): continue           # already in the drawing frame
        r['Td'] = r['Td'] + shift
        r['com_d'] = r['com_d'] + shift
    for r in rows:
        if r['group'] == 'flipper':
            r['group'] = 'flipper_L' if r['com_d'][2] > 0 else 'flipper_R'

    # ---- hard points
    if 'front_axle' in hp:
        piv = np.array(hp['front_axle'])
        for side in ('L', 'R'):
            tips = [r for r in rows if r['group'] == 'flipper_' + side and any(w in r['key'] for w in TIP)]
            if tips:
                tc = np.mean([t['com_d'][:2] for t in tips], axis=0)
                hp['tip_' + side] = tc.tolist()
                hp['tip_r'] = float(np.mean([max(t['box_extent_m']) / 2 * 1000 for t in tips]))
                hp['flip_len'] = float(np.linalg.norm(tc - piv))
                hp['flip_angle_' + side] = float(math.degrees(math.atan2(tc[1] - piv[1], tc[0] - piv[0])))
        if 'tip_L' not in hp and 'tip_R' not in hp:
            problems.append('could not find the flipper tip pulleys by name - flipper length not checked')
    pins = [r for r in rows if any(w in r['key'] for w in PIN)]
    def nearest(target, tol=70):
        best = None
        for r in pins:
            d = math.hypot(r['com_d'][0] - target[0], r['com_d'][1] - target[1])
            if d < tol and (best is None or d < best[0]): best = (d, r)
        return None if best is None else best[1]['com_d'][:2].tolist()
    for name, tgt in (('seat_pivot', P.PIV), ('crank_pin', (P.PIV[0], P.PIV[1] - P.CRANK)), ('act_base_pin', (-44, 300))):
        v = nearest(tgt)
        if v is not None: hp[name] = v
    # ---- your assembly has the flippers / seat at some angle: rotate those parts back to the sim's
    #      reference pose (flippers in line with the arm, seat level) before summing mass and meshing
    def unrotate(g, centre, ang_deg):
        a = math.radians(-ang_deg); c, s_ = math.cos(a), math.sin(a)
        Rz = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        for r in rows:
            if r['group'] != g: continue
            ctr = np.array([centre[0], centre[1], 0.0])
            r['com_d'] = Rz @ (r['com_d'] - ctr) + ctr
            r['I_d'] = Rz @ r['I_d'] @ Rz.T
            r['Rd'] = Rz @ r['Rd']; r['Td'] = Rz @ (r['Td'] - ctr) + ctr
    if 'front_axle' in hp:
        for side in ('L', 'R'):
            if 'flip_angle_' + side in hp:
                unrotate('flipper_' + side, hp['front_axle'], hp['flip_angle_' + side])
    piv_c = hp.get('seat_pivot', list(P.PIV))
    if 'crank_pin' in hp:
        dx, dy = hp['crank_pin'][0] - piv_c[0], hp['crank_pin'][1] - piv_c[1]
        seat_ang = math.degrees(math.atan2(dx, -dy))          # crank points straight down when the seat is level
        hp['seat_angle'] = seat_ang
        hp['crank_len'] = math.hypot(dx, dy)
        unrotate('seat', piv_c, seat_ang)
        hp['crank_pin'] = [piv_c[0], piv_c[1] - hp['crank_len']]
    hp = {k: (np.round(v, 2).tolist() if isinstance(v, list) else round(v, 2)) for k, v in hp.items()}

    # comparison table
    draw = dict(rear_axle=[0, P.AXLE_Y], front_axle=[P.WB, P.AXLE_Y], tip_r=P.TIP_R,
                flip_len=P.FLIP_L, seat_pivot=list(P.PIV), crank_pin=[P.PIV[0], P.PIV[1] - P.CRANK],
                act_base_pin=[-44, 300], flip_angle_L=None, flip_angle_R=None, seat_angle=None)
    check = []
    for k, dv in draw.items():
        cv = hp.get(k)
        if cv is None:
            check.append((k, dv, 'not found', 'drawing value used')); continue
        if dv is None:
            check.append((k, '-', cv, 'pose in your assembly (rotated back to 0 for the sim)')); continue
        diff = (np.linalg.norm(np.subtract(cv, dv)) if isinstance(cv, list) else abs(cv - dv))
        check.append((k, dv, cv, 'OK' if diff < 2 else f'DIFFERS by {diff:.1f} mm -> sim uses yours'))

    # ---- mass groups
    groups = {}
    for g in ('chassis', 'flipper_L', 'flipper_R', 'seat'):
        rs = [r for r in rows if r['group'] == g]
        M = sum(r['mass_kg'] for r in rs)
        if M <= 0:
            problems.append(f'group {g} is EMPTY - check the keyword lists in cad_process.py'); continue
        c = sum(r['mass_kg'] * r['com_d'] for r in rs) / M
        It = np.zeros((3, 3))
        for r in rs:
            dv = (r['com_d'] - c) / 1000
            It += r['I_d'] + r['mass_kg'] * (np.dot(dv, dv) * np.eye(3) - np.outer(dv, dv))
        groups[g] = dict(mass_kg=round(float(M), 3), com_mm=np.round(c, 1).tolist(),
                         inertia_kgm2_about_com=np.round(It, 5).tolist(), n_parts=len(rs))

    # ---- meshes, merged per (body, material), in each body's own sim frame (metres, x fwd, y left, z up)
    meshdir = os.path.join(here, 'cad_meshes'); os.makedirs(meshdir, exist_ok=True)
    for f_ in os.listdir(meshdir):
        if f_.endswith('.stl'): os.remove(os.path.join(meshdir, f_))
    piv_f = np.array(hp.get('front_axle', [P.WB, P.AXLE_Y]))
    piv_s = np.array(hp.get('seat_pivot', list(P.PIV)))
    buckets = {}
    nmissing = 0
    for r in rows:
        if r['mass_kg'] < MIN_MESH_MASS_KG or any(w in r['key'] for w in MESH_SKIP): continue
        stl = r.get('stl')
        if not stl or not os.path.exists(os.path.join(here, stl)):
            nmissing += 1; continue
        v = read_stl(os.path.join(here, stl)).reshape(-1, 3)
        # unit / positive-space correction: fit the STL's bounding box to the part box from SolidWorks
        bmin, bmax = np.array(r['box_min_m']), np.array(r['box_max_m'])
        smin, smax = v.min(0), v.max(0)
        ext_s = (smax - smin).max(); ext_b = (bmax - bmin).max()
        if ext_s <= 0 or ext_b <= 0: continue
        sc = ext_b / ext_s
        v = (v - smin) * sc + bmin                                   # part frame, metres
        p = (r['Rd'] @ (v.T * 1000)).T + r['Td']                     # drawing frame, mm
        g = r['group']
        if g.startswith('flipper'):
            p = np.c_[p[:, 0] - piv_f[0], p[:, 1] - piv_f[1], p[:, 2]]
        elif g == 'seat':
            p = np.c_[p[:, 0] - piv_s[0], p[:, 1] - piv_s[1], p[:, 2]]
        sim = np.c_[p[:, 0], p[:, 2], p[:, 1]] / 1000                 # drawing (X, Y, Z) -> sim (x, y=Z, z=Y)
        cat, rgba = mat_cat((r['material'] or '') + ' ' + r.get('density_note', ''))
        buckets.setdefault((g, cat, rgba), []).append(simplify(sim.reshape(-1, 3, 3)))
    meshes = []
    ntri = 0
    for (g, cat, rgba), parts in buckets.items():
        tris = np.concatenate(parts)
        ntri += len(tris)
        CH = 150_000                    # MuJoCo reads at most 200k faces per STL file
        for k in range(0, len(tris), CH):
            fn = f'{g}_{cat}_{k // CH}.stl'
            write_stl(os.path.join(meshdir, fn), tris[k:k + CH])
            meshes.append(dict(file='cad_meshes/' + fn, body=g, rgba=rgba, triangles=int(len(tris[k:k + CH]))))
    if nmissing:
        problems.append(f'{nmissing} parts had no exported STL - the video uses the simple stand-in geometry for those (physics is unaffected)')
    if ntri > 3_000_000:
        problems.append(f'{ntri:,} triangles in total - rendering will be slow; set STL quality to Coarse in SolidWorks')

    out = dict(source=raw.get('source'), total_mass_kg=round(float(sum(r['mass_kg'] for r in rows)), 2),
               groups=groups, hardpoints=hp, origin_shift_mm=np.round(shift, 2).tolist(), meshes=meshes,
               frame='drawing frame: mm, origin ground under rear axle, +X fwd, +Y up, +Z left', warnings=problems)
    json.dump(out, open(os.path.join(here, 'cad_mass.json'), 'w'), indent=1)
    with open(os.path.join(here, 'cad_parts.csv'), 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['component', 'file', 'group', 'material / density used', 'mass_kg', 'x_mm', 'y_mm', 'z_mm', 'stl'])
        for r in sorted(rows, key=lambda r: (r['group'], -r['mass_kg'])):
            w.writerow([r['component'], r['file'], r['group'], r['density_note'], round(r['mass_kg'], 4),
                        *np.round(r['com_d'], 1).tolist(), r.get('stl', '')])
    if not quiet:
        print(f'\ncad_process {TOOLS_VERSION}')
        print(f"{len(rows)} parts, total {out['total_mass_kg']} kg")
        for g, v in groups.items():
            print(f"  {g:10s} {v['mass_kg']:7.2f} kg   COM {v['com_mm']} mm   ({v['n_parts']} parts)")
        print('\nHeaviest parts (check these look right):')
        for r in sorted(rows, key=lambda r: -r['mass_kg'])[:10]:
            ext = 'x'.join(f'{v*1000:.0f}' for v in r['box_extent_m'])
            print(f"  {r['mass_kg']:7.2f} kg  {r['group']:9s}  {r['component'][:50]:50s} {ext:>16s} mm  {r['density_note']}")
        print('\nDimension check (drawing vs your assembly, mm):')
        for k, dv, cv, msg in check:
            print(f'  {k:13s} drawing {str(dv):18s} yours {str(cv):22s} {msg}')
        print(f'\nMeshes: {len(meshes)} files, {ntri:,} triangles -> cad_meshes/')
        for p_ in problems: print('  !!', p_)
        print('\nwrote cad_mass.json, cad_parts.csv, cad_meshes/  - the sim now uses them automatically')
    return out


if __name__ == '__main__':
    process()
