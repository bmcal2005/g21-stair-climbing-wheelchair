"""Closed-loop stair ascent of the G21 chair: flipper sequencing + PID seat leveling + yaw hold.

run(...) returns a log dict (numpy arrays). Optionally renders an MP4.
"""
import math, os, sys
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(__file__))
import model as M

G = 9.81
X0_BACK = 0.30   # rear axle start x for backward ascent (rear drum ~1.0 m from first riser)


def quat_pitch(q):
    """Nose-up pitch (rad) of a body from its world quaternion (w,x,y,z)."""
    R = np.zeros(9); mujoco.mju_quat2Mat(R, q); R = R.reshape(3, 3)
    xa = R[:, 0]
    return math.atan2(xa[2], math.hypot(xa[0], xa[1])), math.atan2(xa[1], xa[0]), R


def act_geom(rel):
    """Seat actuator pin-to-pin length (m) and lever arm (m) for seat angle rel (rad, nose-up)."""
    px, pz = M.PIV
    c, s = math.cos(rel), math.sin(rel)
    sx, sz = px + (0 * c + M.CRANK * s), pz + (-M.CRANK * c + 0 * s)   # crank pin, rotated
    vx, vz = sx - M.ACT_BASE[0], sz - M.ACT_BASE[1]
    L = math.hypot(vx, vz)
    arm = abs((sx - px) * vz / L - (sz - pz) * vx / L)
    return L, arm


class Ctrl:
    def __init__(self, v=0.15, kp=4.0, ki=1.5, kd=0.25, act_speed=0.040, act_force=3500.0,
                 flip_rate=math.radians(30), leveling=True, mode='backward', press_deg=-8.0, mount_lean_deg=-12.0, mount_flip_deg=20.0, crest_rate_deg=15.0, crest_x=0.25, crest_v=0.1):
        self.v = v; self.kp, self.ki, self.kd = kp, ki, kd
        self.act_speed = act_speed; self.act_force = act_force
        self.flip_rate = flip_rate; self.leveling = leveling; self.mode = mode; self.press_deg = press_deg; self.mount_lean = math.radians(mount_lean_deg); self.mount_flip = mount_flip_deg; self.crest_rate = math.radians(crest_rate_deg); self.crest_x = crest_x; self.crest_v = crest_v
        self.ei = 0.0; self.e_prev = 0.0; self.seat_cmd = 0.0
        self.flip_cmd = math.radians(40 if mode == 'forward' else 5); self.phase = 'approach'
        self.done = False; self.t_done = None
        self.wi = {'L': 0.0, 'R': 0.0}; self.kp_w = 400.0; self.ki_w = 2500.0

    def flipper_target(self, x_piv, z_piv, pitch, z_rear, x_rear, x_com=0.0):
        """Returns flipper angle command (rad, + = tip up, 0 = in line with the arm)."""
        top = M.N_STEPS * M.RISE
        ph = self.phase
        if self.mode == 'forward':        # flippers lead uphill (design as first drawn)
            if ph == 'approach' and x_piv > M.X_STAIR - 0.13: ph = 'lift'
            if ph == 'lift' and pitch > math.radians(22): ph = 'climb'
            if ph == 'climb' and z_piv - M.AX_Z > top - 0.04: ph = 'crest'
            if ph == 'crest' and pitch < math.radians(3) and z_rear > top - 0.02: ph = 'landing'
            self.phase = ph
            return {'approach': math.radians(40), 'lift': math.radians(-25), 'climb': 0.0,
                    'crest': math.radians(-30), 'landing': math.radians(25)}[ph]
        # backward ascent: rear of chair goes up first, flippers trail DOWNHILL as outriggers
        if ph == 'approach' and x_rear > M.X_STAIR - 0.30: ph = 'mount'
        if ph == 'mount' and pitch < math.radians(-20): ph = 'climb'
        x_top = M.X_STAIR + (M.N_STEPS - 1) * M.RUN          # top nosing
        if ph == 'climb' and z_rear > top - 0.03: ph = 'top'
        if ph == 'top' and x_rear > x_top + self.crest_x: ph = 'crest'
        if ph == 'crest' and abs(pitch) < math.radians(2): ph = 'landing'
        self.phase = ph
        if ph == 'crest':
            # flippers keep pressing on the lower steps and are slowly lowered, so the chassis
            # rotates over the top nosing at the flipper slew rate instead of slamming down
            return math.radians(-57)
        return {'approach': math.radians(5), 'mount': math.radians(self.mount_flip),
                'climb': math.radians(self.press_deg), 'top': math.radians(self.press_deg), 'landing': math.radians(20)}[ph]


def run(mu=0.8, mu_edge=1.2, mu_left=None, mu_edge_left=None, rider=None, ctrl=None, t_end=45.0, video=None, log_hz=50,
        drive_limit=400.0, flip_limit=600.0, cam='side'):
    ctrl = ctrl or Ctrl()
    m = mujoco.MjModel.from_xml_string(M.build_xml(mu=mu, mu_edge=mu_edge, mu_left=mu_left, mu_edge_left=mu_edge_left, rider=rider,
                                                    drive_limit=drive_limit, flip_limit=flip_limit))
    d = mujoco.MjData(m)
    jid = lambda n: m.joint(n).id
    qadr = lambda n: m.jnt_qposadr[jid(n)]
    vadr = lambda n: m.jnt_dofadr[jid(n)]
    aid = lambda n: m.actuator(n).id
    A = {n: aid(n) for n in ('drive_L', 'drive_R', 'flipper_L', 'flipper_R', 'seat_act')}
    d.qpos[qadr('flip_L')] = d.qpos[qadr('flip_R')] = ctrl.flip_cmd
    d.ctrl[A['flipper_L']] = d.ctrl[A['flipper_R']] = ctrl.flip_cmd
    if ctrl.mode != 'forward':   # start facing away from the stairs: rear of chair toward the first riser
        d.qpos[0] = X0_BACK
        d.qpos[3:7] = [0, 0, 0, 1]          # yaw 180 deg
    mujoco.mj_forward(m, d)
    ch = m.body('chassis').id; seat = m.body('seat').id
    belly = m.geom('belly').id
    floor = m.geom('floor').id
    track_geoms = {}
    for gi in range(m.ngeom):
        nm = m.geom(gi).name
        if nm.startswith('g_'):
            track_geoms[gi] = 'L' if nm.endswith('_L') else 'R'
    stair_geoms = set(gi for gi in range(m.ngeom) if m.geom(gi).name.startswith(('step', 'nose', 'riser'))) | {floor}
    fp_local = [(x, y, M.FP_Z) for x in M.FP_X for y in (-0.19, 0.19)]

    dt = m.opt.timestep
    nlog = int(round(1 / (log_hz * dt)))
    keys = ['t', 'x', 'z', 'pitch', 'yaw', 'roll', 'seat_pitch', 'seat_rel', 'flip_L', 'flip_R', 'flip_cmd',
            'tauF_L', 'tauF_R', 'tauD_L', 'tauD_R', 'Ftr_L', 'Ftr_R', 'v_body', 'slip_L', 'slip_R',
            'seat_tau', 'act_F', 'act_L', 'act_v', 'com_x', 'com_z', 'rear_x', 'front_x', 'margin_back',
            'belly_hit', 'foot_clear', 'Nf_L', 'Nf_R', 'phase']
    log = {k: [] for k in keys}
    phases = []
    frames = []
    renderer = None
    if video:
        renderer = mujoco.Renderer(m, 720, 1280)
        cm = mujoco.MjvCamera()
        opt = mujoco.MjvOption()
        fps = 30; nfr = int(round(1 / (fps * dt)))

    def stair_height(x):
        """Nosing-line / tread height under world x (for footplate clearance)."""
        if x < M.X_STAIR: return 0.0
        i = min(int((x - M.X_STAIR) / M.RUN) + 1, M.N_STEPS)
        return i * M.RISE

    yaw0 = None
    nsteps = int(t_end / dt)
    for k in range(nsteps):
        t = d.time
        pitch, yaw, R = quat_pitch(d.xquat[ch])
        if yaw0 is None: yaw0 = yaw
        roll = math.atan2(R[2, 1], R[2, 2])
        spitch, _, _ = quat_pitch(d.xquat[seat])
        x_piv_w = d.xpos[ch] + R @ np.array([M.WB, 0, M.AX_Z])
        rear_w = d.xpos[ch] + R @ np.array([0, 0, M.AX_Z])
        # ---------- flippers
        tgt = ctrl.flipper_target(x_piv_w[0], x_piv_w[2], pitch, rear_w[2] - M.AX_Z * math.cos(pitch), rear_w[0], d.subtree_com[ch][0])
        step = (ctrl.crest_rate if ctrl.phase == 'crest' else ctrl.flip_rate) * dt
        ctrl.flip_cmd += max(-step, min(step, tgt - ctrl.flip_cmd))
        d.ctrl[A['flipper_L']] = d.ctrl[A['flipper_R']] = ctrl.flip_cmd
        # ---------- drive (yaw hold by differential speed)
        if ctrl.mode == 'forward':
            v = ctrl.v
            if ctrl.phase == 'landing' and rear_w[0] > M.X_STAIR + (M.N_STEPS - 1) * M.RUN + 0.35:
                v = 0.0
                if not ctrl.done: ctrl.done, ctrl.t_done = True, t
            if ctrl.phase == 'lift': v = 0.6 * ctrl.v
        else:
            v = -ctrl.v
            if ctrl.phase == 'top': v = -0.4 * ctrl.v
            if ctrl.phase == 'crest': v = -ctrl.crest_v * ctrl.v
            if ctrl.phase == 'landing' and x_piv_w[0] > M.X_STAIR + (M.N_STEPS - 1) * M.RUN + 0.45:
                v = 0.0
                if not ctrl.done: ctrl.done, ctrl.t_done = True, t
        dyaw = (yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi
        dv = max(-0.05, min(0.05, 1.5 * dyaw))
        # speed-controlled drive motors (PI on drum speed, torque-limited) - like a real motor driver
        for side, vs in (('L', v + dv), ('R', v - dv)):
            w_cmd = vs / M.R_DRUM
            w = d.qvel[vadr('drumR_' + side)]
            err = w_cmd - w
            ctrl.wi[side] = max(-1.0, min(1.0, ctrl.wi[side] + err * dt))
            tq = ctrl.kp_w * err + ctrl.ki_w * ctrl.wi[side]
            d.ctrl[A['drive_' + side]] = max(-drive_limit, min(drive_limit, tq))
        # ---------- seat leveling: PID on platform pitch -> actuator speed command
        rel = d.qpos[qadr('seat')]
        tgt_seat = ctrl.mount_lean if (ctrl.mode != 'forward' and ctrl.phase == 'mount') else 0.0
        e = tgt_seat - spitch
        if not ctrl.leveling and ctrl.phase != 'mount':
            # leveling disabled: seat returns to 0 deg relative to the chassis and stays locked there
            L, arm = act_geom(rel); wmax = ctrl.act_speed / arm
            ctrl.seat_cmd += max(-wmax * dt, min(wmax * dt, 0.0 - ctrl.seat_cmd))
        else:
            ctrl.ei = max(-0.3, min(0.3, ctrl.ei + e * dt))
            de = (e - ctrl.e_prev) / dt if k else 0.0
            ctrl.e_prev = e
            u = ctrl.kp * e + ctrl.ki * ctrl.ei + ctrl.kd * de          # rad/s of seat
            L, arm = act_geom(rel)
            wmax = ctrl.act_speed / arm                                  # actuator speed limit
            u = max(-wmax, min(wmax, u))
            ctrl.seat_cmd = max(-0.60, min(0.60, ctrl.seat_cmd + u * dt))
        d.ctrl[A['seat_act']] = ctrl.seat_cmd
        L, arm = act_geom(rel)
        tlim = ctrl.act_force * arm
        m.actuator_forcerange[A['seat_act']] = (-tlim, tlim)

        mujoco.mj_step(m, d)

        if video and k % nfr == 0:
            cm.type = mujoco.mjtCamera.mjCAMERA_FREE
            if cam == 'side':
                cm.lookat[:] = [d.xpos[ch][0] + 0.35, 0, d.xpos[ch][2] + 0.55]
                cm.distance, cm.azimuth, cm.elevation = 3.0, 90, -8
            else:
                cm.lookat[:] = [d.xpos[ch][0] + 0.35, 0, d.xpos[ch][2] + 0.4]
                cm.distance, cm.azimuth, cm.elevation = 3.4, 125, -18
            renderer.update_scene(d, cm, opt)
            img = renderer.render()
            if callable(video): video(img, t, pitch, spitch, ctrl.phase)
            else: frames.append((img.copy(), t, pitch, spitch, ctrl.phase))

        if k % nlog == 0:
            # contacts: track forces, extreme contact points, belly hit
            xs = []; belly_hit = 0; nf = {'L': 0.0, 'R': 0.0}
            for ci in range(d.ncon):
                c = d.contact[ci]
                g1, g2 = c.geom1, c.geom2
                if belly in (g1, g2) and (g1 in stair_geoms or g2 in stair_geoms): belly_hit = 1
                if (g1 in stair_geoms) != (g2 in stair_geoms):
                    xs.append(c.pos[0])
                    tg = g1 if g1 in track_geoms else g2
                    if tg in track_geoms and 'fr' in m.geom(tg).name or (tg in track_geoms and 'tip' in m.geom(tg).name):
                        f6 = np.zeros(6); mujoco.mj_contactForce(m, d, ci, f6)
                        nf[track_geoms[tg]] += f6[0]
            com = d.subtree_com[ch]
            rear_x = min(xs) if xs else np.nan; front_x = max(xs) if xs else np.nan
            # static tip-back margin measured along the ground (horizontal) direction
            margin = com[0] - rear_x if xs else np.nan
            # footplate clearance above stairs (deployed footrest), worst corner
            Rs = d.xmat[seat].reshape(3, 3)
            fc = min(((d.xpos[seat] + Rs @ np.array(p))[2] - stair_height((d.xpos[seat] + Rs @ np.array(p))[0]))
                     for p in fp_local)
            vb = (R.T @ d.qvel[0:3])[0]
            wL = d.qvel[vadr('drumR_L')] * M.R_DRUM; wR = d.qvel[vadr('drumR_R')] * M.R_DRUM
            sl = lambda w: (w - vb) / w if abs(w) > 0.02 else np.nan
            Lact, arm = act_geom(rel)
            seat_tau = d.actuator_force[A['seat_act']]
            dLdth = (act_geom(rel + 1e-4)[0] - act_geom(rel - 1e-4)[0]) / 2e-4
            vals = dict(t=t, x=d.xpos[ch][0], z=d.xpos[ch][2], pitch=math.degrees(pitch),
                        yaw=math.degrees(dyaw), roll=math.degrees(roll),
                        seat_pitch=math.degrees(spitch), seat_rel=math.degrees(rel),
                        flip_L=math.degrees(d.qpos[qadr('flip_L')]), flip_R=math.degrees(d.qpos[qadr('flip_R')]),
                        flip_cmd=math.degrees(ctrl.flip_cmd),
                        tauF_L=d.actuator_force[A['flipper_L']], tauF_R=d.actuator_force[A['flipper_R']],
                        tauD_L=d.actuator_force[A['drive_L']], tauD_R=d.actuator_force[A['drive_R']],
                        Ftr_L=d.actuator_force[A['drive_L']] / M.R_DRUM, Ftr_R=d.actuator_force[A['drive_R']] / M.R_DRUM,
                        v_body=vb, slip_L=sl(wL), slip_R=sl(wR),
                        seat_tau=seat_tau, act_F=seat_tau / arm, act_L=Lact * 1000,
                        act_v=dLdth * d.qvel[vadr('seat')] * 1000,
                        com_x=com[0], com_z=com[2], rear_x=rear_x, front_x=front_x, margin_back=margin,
                        belly_hit=belly_hit, foot_clear=fc, Nf_L=nf['L'], Nf_R=nf['R'], phase=ctrl.phase)
            for kk in keys: log[kk].append(vals[kk])
        if ctrl.done and t > ctrl.t_done + 1.5:
            break
        if abs(math.degrees(pitch)) > 70 or abs(math.degrees(roll)) > 40:
            log['phase'][-1] = 'TIPPED'; break
    out = {k: (np.array(v) if k != 'phase' else v) for k, v in log.items()}
    out['success'] = bool(ctrl.done)
    out['t_done'] = ctrl.t_done
    out['frames'] = frames
    return out


if __name__ == '__main__':
    import time
    t0 = time.time()
    r = run(t_end=float(sys.argv[1]) if len(sys.argv)>1 else 60)
    print('success', r['success'], 't_done', r['t_done'], 'wall %.1fs' % (time.time() - t0))
    ph = r['phase']
    for i in range(0, len(r['t']), 50):
        print(f"{r['t'][i]:5.1f} x={r['x'][i]:.2f} z={r['z'][i]:.2f} pitch={r['pitch'][i]:6.1f} seat={r['seat_pitch'][i]:5.1f} "
              f"fl={r['flip_L'][i]:6.1f} tauF={r['tauF_L'][i]:6.0f}/{r['tauF_R'][i]:6.0f} tauD={r['tauD_L'][i]:5.0f} "
              f"slip={r['slip_L'][i]:.2f} actF={r['act_F'][i]:6.0f} m={r['margin_back'][i]:.2f} belly={r['belly_hit'][i]} {ph[i]}")
