"""Presentation figures from the sim logs (results/*.npz, results/sweep.json)."""
import os, json, numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
B, O, GRAY, INK, INK2 = '#257de0', '#f47230', '#b9b9b9', '#1f1f1f', '#6b6b6b'
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#cfcfcf', 'axes.labelcolor': INK2, 'xtick.color': INK2,
                     'ytick.color': INK2, 'axes.grid': True, 'grid.color': '#ececec', 'grid.linewidth': 0.8,
                     'axes.spines.top': False, 'axes.spines.right': False, 'lines.linewidth': 2,
                     'legend.frameon': False, 'axes.titleweight': 'bold', 'axes.titlesize': 11, 'axes.titlelocation': 'left'})
L = lambda n: np.load(os.path.join(D, n), allow_pickle=True)
PH = {'approach': 'Approach', 'mount': 'Mount (lean)', 'climb': 'Climb', 'top': 'Top', 'crest': 'Crest',
      'landing': 'Landing', 'lift': 'Flipper lift', 'TIPPED': ''}

def shade(ax, r, labels=False):
    P = r['phase']; t = r['t']; i = 0
    k = 0
    while i < len(P):
        j = i
        while j < len(P) and P[j] == P[i]: j += 1
        if k % 2: ax.axvspan(t[i], t[min(j, len(t) - 1)], color='#f5f5f5', lw=0, zorder=0)
        if labels and (t[min(j, len(t)-1)] - t[i]) > 1.2:
            ax.text((t[i] + t[min(j, len(t)-1)]) / 2, 0.04, PH.get(P[i], P[i]), transform=ax.get_xaxis_transform(),
                    ha='center', va='bottom', fontsize=8.5, color=INK2, linespacing=0.95)
        i = j; k += 1

def smooth(a, n=5):
    a = np.asarray(a, float); k = np.ones(n) / n
    return np.convolve(np.nan_to_num(a), k, mode='same')

# ---------------- Fig 1: baseline time series
r = L('log_Baseline__backward_ascent__100_kg__dry.npz')
t = r['t']; m = t > 0.4
fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True, gridspec_kw=dict(hspace=0.35))
a = ax[0]; shade(a, r, labels=True)
a.plot(t, -r['pitch'], color=B, label='Chassis pitch (rear up +)'); a.plot(t, r['seat_pitch'], color=O, label='Seat pitch (level = 0)')
a.set_ylabel('deg'); a.set_title('Seat stays level while the chassis climbs 32.5° stairs'); a.legend(loc='upper left')
a = ax[1]; shade(a, r)
a.plot(t[m], smooth(-r['tauF_L'])[m], color=B, label='Left flipper'); a.plot(t[m], smooth(-r['tauF_R'])[m], color=O, lw=1.5, ls=(0, (4, 2)), label='Right flipper')
a.set_ylabel('N·m at pivot'); a.set_title('Flipper pivot torque (+ = pressing down on lower steps)'); a.legend(loc='upper left')
a = ax[2]; shade(a, r)
a.plot(t[m], smooth(-r['tauD_L'])[m], color=B, label='Left track'); a.plot(t[m], smooth(-r['tauD_R'])[m], color=O, lw=1.5, ls=(0, (4, 2)), label='Right track')
a.set_ylabel('N·m at drive shaft'); a.set_title('Drive shaft torque per side (32T shaft; motor = ÷2.67)'); a.legend(loc='upper left')
a = ax[3]; shade(a, r)
a.plot(t[m], smooth(np.abs(r['act_F']), 9)[m] / 1000, color=B, label='Seat actuator force')
a.axhline(3.5, color=GRAY, lw=1, ls='--'); a.text(t[-1], 3.55, '3.5 kN rating', ha='right', va='bottom', fontsize=8.5, color=INK2)
a.set_ylabel('kN'); a.set_xlabel('time (s)'); a.set_title('Seat leveling actuator force')
fig.suptitle('G21 backward stair ascent: 7 steps (7 in × 11 in), 100 kg rider, μ 0.8 belt / 1.2 lugs on nosings', x=0.06, ha='left', fontsize=12.5, fontweight='bold', color=INK)
fig.savefig(os.path.join(D, 'fig1_baseline_timeseries.png'), dpi=180, bbox_inches='tight'); plt.close(fig)

# ---------------- Fig 2: forward vs backward stability
f = L('log_Design_as_drawn__forward_ascent.npz'); b = r
def margin(x):
    rx = np.where(np.isfinite(x['rear_x']), x['rear_x'], np.inf)
    roll = np.array([np.min(rx[max(0, i - 10):i + 1]) for i in range(len(rx))])
    mg = x['com_x'] - roll; mg[~np.isfinite(mg)] = np.nan
    return mg * 1000
fig, ax = plt.subplots(1, 2, figsize=(12, 4.2), gridspec_kw=dict(wspace=0.25))
a = ax[0]
a.plot(f['t'], np.abs(f['pitch']), color=O, label='Forward (as drawn)'); a.plot(b['t'], np.abs(b['pitch']), color=B, label='Backward + flipper outriggers')
a.axhline(32.5, color=GRAY, lw=1, ls='--'); a.text(1, 33.5, 'stair angle 32.5°', fontsize=8.5, color=INK2)
tt = f['t'][-1]; a.annotate('tips over\nbackward', (tt, abs(f['pitch'][-1])), (tt - 9, 58), arrowprops=dict(arrowstyle='->', color=INK2), fontsize=9, color=INK)
a.set_ylabel('|chassis pitch| (deg)'); a.set_xlabel('time (s)'); a.set_title('Chassis pitch'); a.legend(loc='upper right'); a.set_ylim(0, 75)
a = ax[1]
mf, mb = margin(f), margin(b)
pf = np.isin(f['phase'], ['climb', 'lift', 'crest']); pb = np.isin(b['phase'], ['climb', 'top'])
a.plot(f['t'][pf], mf[pf], color=O, label='Forward (as drawn)'); a.plot(b['t'][pb], mb[pb], color=B, label='Backward + flipper outriggers')
a.axhline(0, color=INK2, lw=1)
if pb.any(): a.text(b['t'][pb][0], -25, 'below 0 = CoM behind lowest support → tips', fontsize=8.5, color=INK2, va='top')
a.set_ylabel('mm'); a.set_xlabel('time (s)'); a.set_title('Tip-over margin on the stairs (CoM ahead of lowest support)'); a.legend(loc='upper right')
fig.savefig(os.path.join(D, 'fig2_forward_vs_backward.png'), dpi=180, bbox_inches='tight'); plt.close(fig)

# ---------------- Fig 3: sweep table
res = json.load(open(os.path.join(D, 'sweep.json')))
cols = ['Scenario', 'Result', 'Time (s)', 'Seat err\nsteady (°)', 'Drive peak\nN·m/side', 'Drive RMS\nN·m', 'Flipper peak\nN·m', 'Flipper RMS\nN·m']
rows = []
for x in res:
    ok = x['success']
    why = 'Climbs' if ok else {'TIPPED': 'Tips over', 'mount': 'Stuck at step 1', 'top': 'Stalls at top', 'climb': 'Slips on stairs'}.get(x['end_phase'], 'Fails')
    f_ = lambda v: '–' if v is None or (isinstance(v, float) and np.isnan(v)) else f'{v:.0f}'
    rows.append([x['name'].replace('N*m', 'N·m'), why, '–' if x['t_climb'] is None else f"{x['t_climb']:.0f}",
                 '–' if np.isnan(x['seat_err_climb']) else f"{x['seat_err_climb']:.1f}",
                 f_(max(x['drive_peak_L'], x['drive_peak_R'])), f_(x['drive_rms']),
                 f_(max(x['flip_peak_L'], x['flip_peak_R'])), f_(x['flip_rms'])])
fig, a = plt.subplots(figsize=(12, 0.33 * len(rows) + 0.8)); a.axis('off')
tb = a.table(cellText=rows, colLabels=cols, loc='upper left', cellLoc='center', colLoc='center',
             colWidths=[0.36, 0.13, 0.07, 0.09, 0.09, 0.08, 0.1, 0.08])
tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 1.55)
for (i, j), c in tb.get_celld().items():
    c.set_edgecolor('#e3e3e3'); c.set_linewidth(0.6)
    if i == 0: c.set_text_props(weight='bold', color=INK2); c.set_facecolor('#fafafa'); c.set_height(c.get_height() * 1.7)
    elif j == 0: c.set_text_props(ha='left', color=INK); c._loc = 'left'
    if i > 0 and j == 1:
        okc = rows[i - 1][1] == 'Climbs'
        c.set_text_props(weight='bold', color='#006c10' if okc else '#c0262d')
        c.get_text().set_text(('✓ ' if okc else '✗ ') + rows[i - 1][1])
a.set_title('Scenario sweep: what the climb depends on', loc='left', fontsize=12.5, color=INK)
fig.savefig(os.path.join(D, 'fig3_scenario_sweep.png'), dpi=180, bbox_inches='tight'); plt.close(fig)
print('ok')

# ---------------- Fig 4: does the flipper stabilize the ascent?  (A/B: flippers working vs stowed)
import math, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model as M
off_name = 'log_Backward__flippers_stowed__no_outriggers_.npz'
if os.path.exists(os.path.join(D, off_name)):
    on, off = r, L(off_name)
    # static reach: how far the support extends downhill of the CoM's vertical line, along the stair slope
    a = math.radians(32.5)
    h, up = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
    mr, cr = M.MASS['rider'], M.MASS['rider_com']; ms, cs = M.MASS['seat'], M.MASS['seat_com']
    def com(level_sign):
        hh = (h[0], level_sign * h[1]); uu = (level_sign * up[0], up[1])
        parts = [(M.MASS['chassis'], M.MASS['chassis_com'][0], M.MASS['chassis_com'][2])]
        fc = M.MASS.get('flipper_com', (M.FL * 0.55, 0.0))
        parts.append((2 * M.MASS['flipper'], M.WB + fc[0], M.AX_Z + fc[1]))
        for m_, c_ in ((ms, cs), (mr, cr)):
            parts.append((m_, M.PIV[0] + c_[0] * hh[0] + c_[2] * uu[0], M.PIV[1] + c_[0] * hh[1] + c_[2] * uu[1]))
        T = sum(p[0] for p in parts)
        return sum(p[0] * p[1] for p in parts) / T, sum(p[0] * p[2] for p in parts) / T
    cx, cz = com(+1)                       # backward ascent: front of chair is downhill
    s_star = cx + cz * math.tan(a)
    reach_on = (M.WB + M.FL) - s_star       # downhill end = flipper tip
    reach_off = M.WB - s_star               # downhill end = front drum
    fx, fz = com(-1)                        # forward ascent: rear is downhill, flippers point uphill
    reach_fwd = fx - fz * math.tan(a)
    need = math.hypot(M.RISE, M.RUN)

    fig, ax = plt.subplots(1, 2, figsize=(12.5, 4.4), gridspec_kw=dict(width_ratios=[1.45, 1], wspace=0.28))
    a0 = ax[0]
    a0.plot(on['t'], np.abs(on['pitch']), color=B, label='Flippers working (trailing outriggers)')
    a0.plot(off['t'], np.abs(off['pitch']), color=O, label='Flippers stowed (everything else identical)')
    a0.axhline(32.5, color=GRAY, lw=1, ls='--'); a0.text(0.5, 34, 'stair angle 32.5°', fontsize=8.5, color=INK2)
    tt = off['t'][-1]
    a0.annotate('tips over\ndown the stairs', (tt, abs(off['pitch'][-1])), (tt + 4, 58), fontsize=9, color=INK,
                arrowprops=dict(arrowstyle='->', color=INK2))
    a0.annotate('climbs all 7 steps,\nlevels out on the landing', (37, 1), (22, 8), fontsize=9,
                color=INK, arrowprops=dict(arrowstyle='->', color=INK2))
    a0.set_ylim(0, 75); a0.set_xlabel('time (s)'); a0.set_ylabel('|chassis pitch| (deg)')
    a0.set_title('Same chair, same stairs: only the flippers differ'); a0.legend(loc='center right', bbox_to_anchor=(1.0, 0.62))
    a1 = ax[1]
    names = ['Forward ascent\n(flippers uphill)', 'Backward,\nflippers stowed', 'Backward,\nflippers working']
    vals = [reach_fwd * 1000, reach_off * 1000, reach_on * 1000]
    cols = [GRAY, O, B]
    bars = a1.bar(names, vals, color=cols, width=0.56)
    for b_, v in zip(bars, vals):
        a1.text(b_.get_x() + b_.get_width() / 2, v + 10, f'{v:.0f} mm', ha='center', va='bottom', fontsize=9.5, color=INK)
    a1.axhline(need * 1000, color=INK2, lw=1.2, ls='--')
    a1.text(-0.42, need * 1000 + 12, f'needed: {need*1000:.0f} mm (one nosing pitch)', ha='left', fontsize=8.5, color=INK2)
    a1.set_ylabel('support beyond CoM, along the stairs (mm)')
    a1.set_title('Why: flippers extend the support downhill'); a1.set_ylim(0, max(vals + [need * 1000]) * 1.3)
    a1.grid(axis='x', visible=False); a1.set_axisbelow(True)
    fig.text(0.06, -0.12, 'Support beyond CoM = distance along the stair slope from where the CoM\'s vertical line meets the track to the downhill end of '
             'the support (track end or flipper tip). Below one nosing pitch, the lowest nosing holding the chair can lie past the CoM and it tips.',
             fontsize=8.3, color=INK2, wrap=True)
    fig.savefig(os.path.join(D, 'fig4_flipper_stabilization.png'), dpi=180, bbox_inches='tight'); plt.close(fig)
    print(f'fig4: reach fwd {reach_fwd*1000:.0f}  stowed {reach_off*1000:.0f}  flippers {reach_on*1000:.0f}  need {need*1000:.0f} mm')
