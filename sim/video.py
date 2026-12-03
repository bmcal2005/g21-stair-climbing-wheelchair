"""Render the presentation video: forward ascent (fails) then backward ascent (succeeds)."""
import os, sys, math, subprocess
import numpy as np
if sys.platform.startswith('linux'): os.environ.setdefault('MUJOCO_GL', 'egl')   # Windows/Mac use the default
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from PIL import Image, ImageDraw, ImageFont
import climb

W, H, FPS = 1280, 720, 30
def font(size, bold=False):
    names = (['Inter-Bold.otf', 'segoeuib.ttf', 'arialbd.ttf', 'DejaVuSans-Bold.ttf'] if bold else
             ['Inter-SemiBold.otf', 'segoeui.ttf', 'arial.ttf', 'DejaVuSans.ttf'])
    dirs = ['/usr/share/fonts/opentype/inter/', 'C:/Windows/Fonts/', '/Library/Fonts/', '/System/Library/Fonts/',
            '/usr/share/fonts/truetype/dejavu/', '']
    for n in names:
        for d in dirs:
            try:
                return ImageFont.truetype(d + n, size)
            except OSError:
                pass
    try:
        return ImageFont.load_default(size)
    except TypeError:
        return ImageFont.load_default()
F_B = font(34, True); F_M = font(22); F_S = font(20)
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'G21_stair_climb_sim.mp4')
import shutil
FFMPEG = shutil.which('ffmpeg')
if FFMPEG is None:
    try:
        import imageio_ffmpeg                       # pip install imageio-ffmpeg (bundles its own ffmpeg)
        FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        sys.exit('ffmpeg not found. Run:  pip install imageio-ffmpeg   then run video.py again.')
ff = subprocess.Popen([FFMPEG, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS),
                       '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', OUT],
                      stdin=subprocess.PIPE)
NAMES = {'approach': 'Approach', 'mount': 'Mount step 1: seat leans 12° to unload rear', 'climb': 'Climbing: flippers trail as outriggers',
         'top': 'Top: slow down', 'crest': 'Crest: flippers lower the chassis', 'landing': 'On landing', 'lift': 'Flippers lift the front'}

def card(lines, secs=2.5):
    im = Image.new('RGB', (W, H), (250, 250, 250)); d = ImageDraw.Draw(im)
    y = H // 2 - 30 * len(lines)
    for i, s in enumerate(lines):
        f = F_B if i == 0 else F_M
        w = d.textlength(s, font=f); d.text(((W - w) / 2, y), s, font=f, fill=(30, 30, 30) if i == 0 else (90, 90, 90)); y += 60 if i == 0 else 40
    b = im.tobytes()
    for _ in range(int(secs * FPS)): ff.stdin.write(b)

def make_cb(title, every=1, names=None):
    names = names or NAMES
    n = {'k': 0, 'last': None}
    def cb(img, t, pitch, spitch, phase):
        n['k'] += 1
        if n['k'] % every: return
        im = Image.fromarray(img); d = ImageDraw.Draw(im, 'RGBA')
        d.rectangle([0, 0, W, 92], fill=(255, 255, 255, 215))
        d.text((24, 14), title, font=F_M, fill=(30, 30, 30))
        d.text((24, 52), names.get(phase, phase), font=F_S, fill=(80, 80, 80))
        s = f't = {t:4.1f} s    chassis {abs(math.degrees(pitch)):4.1f}°    seat {math.degrees(spitch):+5.1f}°'
        d.text((W - 24 - d.textlength(s, font=F_S), 52), s, font=F_S, fill=(80, 80, 80))
        if every > 1: d.text((W - 24 - d.textlength(f'{every}× speed', font=F_S), 16), f'{every}× speed', font=F_S, fill=(80, 80, 80))
        b = im.tobytes(); ff.stdin.write(b); n['last'] = b
    return cb, n

import model as _M
_mass = f"masses from the SolidWorks assembly ({_M.CAD['total_mass_kg']:.0f} kg chair)" if _M.CAD and 'total_mass_kg' in _M.CAD else 'estimated masses'
card(['G21 stair-climbing wheelchair: MuJoCo simulation', f'Full-size model, {_mass}, 100 kg rider',
      '7 steps, 7 in rise × 11 in run (32.5°)'], 3.5)
card(['1. Forward ascent (flippers lead uphill)', 'As drawn: seat leveled, flippers lift the front onto step 1'], 2.5)
cb, n = make_cb('Forward ascent: design as drawn', names={'approach': 'Approach: flippers raised 40°', 'lift': 'Flippers press down to lift the front onto step 1', 'climb': 'Climbing: flippers lead uphill', 'crest': 'Crest', 'landing': 'Landing'})
r = climb.run(t_end=20, video=cb, ctrl=climb.Ctrl(mode='forward'))
for _ in range(FPS): ff.stdin.write(n['last'])
card(['Tips over backward at the first step', 'CoM sits ~170 mm up-slope of the rear axle; nosings are 331 mm apart', 'and the footrest hits the steps'], 3.5)
card(['2. Backward ascent (rear goes up first)', 'Flippers trail downhill as outriggers, so the CoM stays ~450 mm from the lowest support'], 3)
cb, n = make_cb('Backward ascent: same CAD, new sequence', every=2)
r = climb.run(t_end=60, video=cb, ctrl=climb.Ctrl())
for _ in range(FPS): ff.stdin.write(n['last'])
try:
    import json
    _b = [x for x in json.load(open(os.path.join(os.path.dirname(OUT), 'sweep.json'))) if x['group'] == 'baseline'][0]
    _end = [f"Climbs all 7 steps in {_b['t_climb']:.0f} s" if _b['success'] else 'Baseline did not finish - see sweep',
            f"Seat within ±{_b['seat_err_climb']:.1f}° on the stairs  ·  drive ≈ {_b['drive_rms']:.0f} N·m RMS per side  ·  flipper ≤ {max(_b['flip_peak_L'], _b['flip_peak_R']):.0f} N·m"]
except Exception:
    _end = ['Backward ascent complete', '']
card(_end, 3.5)
ff.stdin.close(); ff.wait()
print('wrote', OUT, os.path.getsize(OUT) // 1024, 'KB')
