"""Scenario sweep for the G21 sim. Writes results/sweep.json and results/sweep.csv."""
import os, sys, json, math
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import climb

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
os.makedirs(OUT, exist_ok=True)

CASES = [
    # name, group, run kwargs, ctrl kwargs
    ('Baseline: backward ascent, 100 kg, dry', 'baseline', {}, {}),
    ('Design as drawn: forward ascent', 'direction', {}, {'mode': 'forward'}),
    ('Backward, flippers stowed (no outriggers)', 'direction', {}, {'press_deg': 25}),
    ('No seat lean at first step', 'mount lean', {}, {'mount_lean_deg': 0}),
    ('Seat lean 5 deg at first step', 'mount lean', {}, {'mount_lean_deg': -5}),
    ('Seat lean 20 deg at first step', 'mount lean', {}, {'mount_lean_deg': -20}),
    ('Smooth belt (no lugs): edge mu 0.8', 'friction', {'mu_edge': 0.8}, {}),
    ('Edge mu 1.0', 'friction', {'mu_edge': 1.0}, {}),
    ('Worn/dusty: mu 0.6, edge 1.0', 'friction', {'mu': 0.6, 'mu_edge': 1.0}, {}),
    ('Wet stairs: mu 0.5, edge 0.8', 'friction', {'mu': 0.5, 'mu_edge': 0.8}, {}),
    ('Left half wet, right dry', 'friction', {'mu_left': 0.5, 'mu_edge_left': 0.8}, {}),
    ('Rider 70 kg', 'rider', {'rider': 70}, {}),
    ('Rider 120 kg', 'rider', {'rider': 120}, {}),
    ('Seat actuator 10 mm/s', 'actuator', {}, {'act_speed': 0.010}),
    ('Seat actuator 20 mm/s', 'actuator', {}, {'act_speed': 0.020}),
    ('Leveling OFF (lean still used at mount)', 'actuator', {}, {'leveling': False}),
    ('Drive limited to 120 N*m/side', 'motors', {'drive_limit': 120}, {}),
    ('Flipper limited to 100 N*m/side', 'motors', {'flip_limit': 100}, {}),
]


def metrics(r):
    P = np.array(r['phase'])
    climbing = np.isin(P, ['climb', 'top'])
    steady = climbing.copy()
    if climbing.any():
        i0 = int(np.argmax(climbing)); steady[i0:i0 + 150] = False     # skip 3 s settling after the mount
    on_stairs = np.isin(P, ['mount', 'climb', 'top', 'crest'])
    def mx(a, m=None):
        a = np.asarray(a, float); a = a[m] if m is not None else a
        a = a[np.isfinite(a)]
        return float(np.max(np.abs(a))) if a.size else float('nan')
    # tip-over margin: CoM horizontal distance uphill of the lowest support point, using the
    # lowest contact seen in the last 0.2 s (contacts flicker as the belt rolls over nosings)
    rx = np.array(r['rear_x'], float); rx = np.where(np.isfinite(rx), rx, np.inf)
    roll = np.array([np.min(rx[max(0, i - 10):i + 1]) for i in range(len(rx))])
    mg = r['com_x'] - roll
    ms = mg[climbing]; ms = ms[np.isfinite(ms)]
    return dict(
        success=bool(r['success']), t_climb=(None if r['t_done'] is None else round(float(r['t_done']), 1)),
        end_phase=str(P[-1]),
        max_pitch=round(mx(r['pitch']), 1),
        seat_err_climb=round(mx(r['seat_pitch'], steady), 1),
        seat_err_rms_climb=round(float(np.sqrt(np.nanmean(r['seat_pitch'][steady] ** 2))) if steady.any() else float('nan'), 2),
        seat_err_max=round(mx(r['seat_pitch']), 1),
        drive_peak_L=round(mx(r['tauD_L'], on_stairs), 0), drive_peak_R=round(mx(r['tauD_R'], on_stairs), 0),
        drive_rms=round(float(np.sqrt(np.nanmean(r['tauD_L'][climbing] ** 2))) if climbing.any() else float('nan'), 0),
        flip_peak_L=round(mx(r['tauF_L']), 0), flip_peak_R=round(mx(r['tauF_R']), 0),
        flip_rms=round(float(np.sqrt(np.nanmean(r['tauF_L'][climbing] ** 2))) if climbing.any() else float('nan'), 0),
        act_force_peak=round(mx(r['act_F']), 0), act_speed_peak=round(mx(r['act_v']), 1),
        slip_median=round(float(np.nanmedian(np.abs(r['slip_L'][climbing]))) if climbing.any() else float('nan'), 3),
        yaw_max=round(mx(r['yaw']), 1),
        margin_p5=round(float(np.percentile(ms, 5)), 3) if ms.size else float('nan'),
        foot_clear_min_stairs=round(float(np.nanmin(r['foot_clear'][climbing])), 3) if climbing.any() else float('nan'),
        belly_hits=int(np.sum(r['belly_hit'])),
    )


def one(case):
    name, group, kw, ck = case
    ctrl = climb.Ctrl(**ck)
    r = climb.run(t_end=75, ctrl=ctrl, **kw)
    out = dict(name=name, group=group, run=kw, ctrl=ck, **metrics(r))
    np.savez_compressed(os.path.join(OUT, 'log_' + ''.join(ch if ch.isalnum() else '_' for ch in name)[:60] + '.npz'),
                        **{k: v for k, v in r.items() if k not in ('frames', 'phase', 'success', 't_done')},
                        phase=np.array(r['phase']))
    print(f"{name:42s} success={out['success']} t={out['t_climb']}", flush=True)
    return out


if __name__ == '__main__':
    with Pool(min(8, os.cpu_count() or 2)) as p:
        res = p.map(one, CASES)
    json.dump(res, open(os.path.join(OUT, 'sweep.json'), 'w'), indent=1)
    keys = [k for k in res[0] if k not in ('run', 'ctrl')]
    with open(os.path.join(OUT, 'sweep.csv'), 'w') as f:
        f.write(','.join(keys) + '\n')
        for r in res: f.write(','.join(str(r[k]).replace(',', ';') for k in keys) + '\n')
