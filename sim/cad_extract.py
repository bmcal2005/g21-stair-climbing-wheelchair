"""Read your G21 SolidWorks assembly for the sim: masses, hard points and geometry.

Run on the Windows machine that has SolidWorks installed:
    pip install pywin32 mujoco numpy matplotlib pillow
    python cad_extract.py "C:\\path\\to\\wheelchair139.SLDASM"

What it does (SolidWorks opens or attaches automatically, nothing in your files is changed):
  1. walks EVERY part in the assembly (subassemblies and McMaster parts included) and reads its
     mass, centre of mass and inertia with its assigned material, plus its placement
  2. exports each distinct part once as STL into cad_parts_stl/ (export only, your parts are untouched)
  3. runs cad_process.py, which groups the parts into the sim's rigid bodies, measures the hard points
     (drum centres, flipper tip, seat pivot and actuator pins), aligns the origin automatically from the
     drums, and merges your geometry into render meshes

Then just run sweep.py / plots.py / video.py as before - they pick everything up.
If a part ends up in the wrong body, edit the keyword lists at the top of cad_process.py and run
    python cad_process.py
(no need to reopen SolidWorks).
"""
import sys, json, math, csv, os
TOOLS_VERSION = 'v6 (Nov 27)'

# ------------------------------------------------------------------ settings you may edit
ORIGIN_OFFSET_MM = (0.0, 0.0, 0.0)   # where the drawing origin is, in YOUR assembly coordinates (mm)
AXES = ('X', 'Y', 'Z')               # which of your axes is (forward, up, left). e.g. ('X','Z','-Y')

# ------------------------------------------------------------------

try:
    import win32com.client, pythoncom
except ImportError:
    sys.exit('Needs pywin32 on Windows with SolidWorks installed:  pip install pywin32')


def get(obj, name, *args):
    """pywin32 exposes some zero-argument SolidWorks methods as properties and others as methods.
    This reads either kind."""
    v = getattr(obj, name)
    if args:
        return v(*args)
    # A COM object handed back by a property (e.g. GetModelDoc2 -> the part document) is also
    # "callable" in pywin32, but calling it fails with 'Member not found' - return it as is.
    if callable(v) and not isinstance(v, win32com.client.CDispatch):
        return v()
    return v


def ax_map(v):
    """Your-axes vector -> drawing frame (forward, up, left)."""
    d = {'X': v[0], 'Y': v[1], 'Z': v[2]}
    out = []
    for a in AXES:
        s = -1 if a.startswith('-') else 1
        out.append(s * d[a.strip('-')])
    return out


def mat3(t):
    """SolidWorks MathTransform ArrayData -> rotation (3x3, row-major as R[i][j]) and translation (m)."""
    a = list(t)
    R = [[a[0], a[3], a[6]], [a[1], a[4], a[7]], [a[2], a[5], a[8]]]   # columns are the rotated axes
    T = [a[9], a[10], a[11]]
    s = a[12] if len(a) > 12 else 1.0
    return R, T, s


def mul(R, v): return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]
def matmul(A, B): return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def tr(A): return [[A[j][i] for j in range(3)] for i in range(3)]


def _try_save(sw, doc, out):
    """Try the different SolidWorks export calls (which one works depends on the SolidWorks version)."""
    tried = []
    def ok(): return os.path.exists(out)
    e1 = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    e2 = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    nothing = win32com.client.VARIANT(pythoncom.VT_DISPATCH, None)
    try:
        get(doc, 'Extension').SaveAs(out, 0, 1, nothing, e1, e2)       # 0 = current version, 1 = silent
        tried.append(f'Extension.SaveAs err={e1.value}')
    except Exception as ex:
        tried.append(f'Extension.SaveAs {ex}')
    if ok(): return tried
    try:
        tried.append(f'SaveAs3 -> {doc.SaveAs3(out, 0, 3)}')
    except Exception as ex:
        tried.append(f'SaveAs3 {ex}')
    if ok(): return tried
    try:
        tried.append(f'SaveAs -> {doc.SaveAs(out)}')                    # export formats don't change the part
    except Exception as ex:
        tried.append(f'SaveAs {ex}')
    return tried


def export_stl(sw, doc, fpath, cfg, out):
    """Export one part as STL. A part that is only loaded inside an assembly often refuses to export,
    so if the first attempt fails, open it in its own window, make it active, export, close it."""
    tried = _try_save(sw, doc, out)
    if os.path.exists(out) or not fpath or not os.path.exists(fpath):
        return '; '.join(tried)
    try:
        e1 = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        e2 = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        d2 = sw.OpenDoc6(fpath, 1, 1, cfg or '', e1, e2)   # 1 = part, 1 = silent
        if d2 is not None:
            try:
                e3 = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
                sw.ActivateDoc3(get(d2, 'GetTitle'), False, 0, e3)
            except Exception:
                pass
            try:
                tried += ['own window:'] + _try_save(sw, d2, out)
            finally:
                try:
                    sw.CloseDoc(get(d2, 'GetTitle'))
                except Exception:
                    pass
    except Exception as ex:
        tried.append(f'open part {ex}')
    return '; '.join(tried)


def axis_matrix():
    """3x3 matrix taking your assembly axes to the drawing frame (forward, up, left)."""
    A = [[0.0] * 3 for _ in range(3)]
    for i, a in enumerate(AXES):
        A[i]['XYZ'.index(a.strip('-'))] = -1.0 if a.startswith('-') else 1.0
    return A


NO_STL = '--no-stl' in sys.argv


def main(path):
    here = os.path.dirname(os.path.abspath(__file__))
    stldir = os.path.join(here, 'cad_parts_stl'); os.makedirs(stldir, exist_ok=True)
    sw = win32com.client.Dispatch('SldWorks.Application')
    sw.Visible = True
    err = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    wrn = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    asm = sw.OpenDoc6(os.path.abspath(path), 2, 1, '', err, wrn)   # 2 = assembly, 1 = silent
    if asm is None:
        sys.exit(f'Could not open {path} (SolidWorks error {err.value})')
    try:
        asm.ResolveAllLightWeightComponents(False)
    except Exception:
        pass
    A = axis_matrix()
    comps = get(asm, 'GetComponents', False)            # every level
    rows, problems, exported = [], [], {}
    print(f'cad_extract {TOOLS_VERSION}')
    print(f'{len(comps)} components - reading parts and exporting STLs (first run can take a few minutes)...')
    for c in comps:
        try:
            if get(c, 'IsSuppressed'):
                continue
            doc = get(c, 'GetModelDoc2')
            if doc is None or get(doc, 'GetType') != 1:    # 1 = part (skip subassembly containers)
                continue
            name = get(c, 'Name2')
            fpath = get(c, 'GetPathName') or ''
            fname = os.path.basename(fpath)
            cfg = get(c, 'ReferencedConfiguration') or ''
            mp = get(get(doc, 'Extension'), 'CreateMassProperty')
            if mp is None:
                problems.append(f'could not read mass properties (skipped): {name}'); continue
            try:
                mp.UseSystemUnits = True             # kg, m
            except Exception:
                pass
            m = float(get(mp, 'Mass'))
            com = [float(x) for x in get(mp, 'CenterOfMass')]          # part frame, m
            I = [float(x) for x in get(mp, 'GetMomentOfInertia', 0)]   # about COM, part axes
            vol = 0.0
            try:
                vol = float(get(mp, 'Volume'))                     # m^3
            except Exception:
                pass
            mat = ''
            for how in ('MaterialIdName', 'GetMaterialPropertyName'):
                try:
                    res = get(doc, how) if how == 'MaterialIdName' else doc.GetMaterialPropertyName2(cfg, '')
                    res = res[0] if isinstance(res, tuple) else res
                    if res:
                        mat = str(res).split('|')[1] if '|' in str(res) else str(res)   # "db|name|id"
                        break
                except Exception:
                    pass
            R, T, s = mat3(get(get(c, 'Transform2'), 'ArrayData'))
            Rd = matmul(A, R)
            Td = [v * 1000 - o for v, o in zip(mul(A, T), ORIGIN_OFFSET_MM)]
            box = [float(x) for x in get(doc, 'GetPartBox', True)]     # part frame, m
            # export geometry once per part file + configuration
            key = (fpath.lower(), cfg)
            if key not in exported and not NO_STL:
                safe = ''.join(ch if ch.isalnum() else '_' for ch in (os.path.splitext(fname)[0] + '_' + cfg))[:80]
                out = os.path.join(stldir, f'{len(exported):03d}_{safe}.stl')
                code = export_stl(sw, doc, fpath, cfg, out)
                if not os.path.exists(out) and len([p for p in problems if p.startswith('STL')]) < 5:
                    problems.append(f'STL export failed for {name}: {code}')
                exported[key] = os.path.relpath(out, here) if os.path.exists(out) else ''
            rows.append(dict(component=name, file=fname, config=cfg, material=mat, mass_kg=m, volume_m3=vol, com_m=com,
                             I_part=[I[0:3], I[3:6], I[6:9]], Rd=Rd, Td=Td,
                             box_min_m=box[0:3], box_max_m=box[3:6],
                             box_extent_m=[box[3] - box[0], box[4] - box[1], box[5] - box[2]],
                             stl=exported.get(key, '')))
        except Exception as e:
            problems.append(f'skipped a component ({e})')
            if len(rows) == 0 and len(problems) >= 5:
                for p_ in problems: print('  !!', p_)
                sys.exit('The first components all failed - paste this output to Claude.')
    json.dump(dict(source=os.path.abspath(path), parts=rows, warnings=problems),
              open(os.path.join(here, 'cad_raw.json'), 'w'), indent=0)
    print(f'read {len(rows)} parts, exported {sum(1 for v in exported.values() if v)} STLs')
    import cad_process
    cad_process.process(here)


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit('usage: python cad_extract.py "C:\\path\\to\\assembly.SLDASM"')
    main(sys.argv[1])
