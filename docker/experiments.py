#!/usr/bin/env python3
"""VBM replication experiments (RA-L 2024, Ibrahim et al.).

E1  free space: VBM vs analytic Euclidean distance; MSFM (1st order, 2nd order,
    2nd order + cross) error on the same grid.
E2  Table I analogue: Moving AI 'AcrosstheCape' (768x768), 12 start->goal paths,
    VBM / MSFM (regular and Anya-compatible) vs exact any-angle ground truth
    (anya_vg: visibility graph, same model as Anya).  Start/goals are random
    (the paper's 12 points are not published).
E3  bundled maps (images/*.png): VBM vs exact any-angle ground truth.
E4  run time vs grid size on empty grids (paper: linear, 0.298 us/cell, R^2 0.998).

Usage: experiments.py [--out DIR] [--quick]
"""
import argparse, json, os, subprocess, sys, tempfile, time
import numpy as np
from scipy import ndimage
from PIL import Image

ROOT = '/vbm'
PROBE = '/usr/local/bin/vbm_probe'
ANYA = '/usr/local/bin/anya_vg'
CAPE = '/data/AcrosstheCape.map'
TMP = tempfile.mkdtemp(prefix='vbm_')


def write_grid(path, free):
    H, W = free.shape
    with open(path, 'w') as f:
        f.write(f'{W} {H}\n')
        for row in free:
            f.write(''.join('1' if v else '0' for v in row) + '\n')


def vbm(free, s, repeats=1, expand=0):
    H, W = free.shape
    g, out = os.path.join(TMP, 'g.txt'), os.path.join(TMP, 'd.bin')
    write_grid(g, free)
    r = subprocess.run([PROBE, g, str(s[0]), str(s[1]), str(repeats), out, str(expand)],
                       capture_output=True, text=True, check=True)
    info = json.loads(r.stdout.strip().splitlines()[-1])
    return np.fromfile(out).reshape(H, W), info


def anya(free, s, goals):
    H, W = free.shape
    txt = f'{W} {H}\n' + '\n'.join(''.join('1' if v else '0' for v in row) for row in free)
    txt += f'\n{len(goals)}\n{s[0]} {s[1]}\n' + '\n'.join(f'{x} {y}' for x, y in goals) + '\n'
    t0 = time.time()
    r = subprocess.run([ANYA], input=txt, capture_output=True, text=True, check=True)
    el = time.time() - t0
    lines = r.stdout.strip().splitlines()
    dist, paths = [], []
    for i in range(0, len(lines), 2):
        dist.append(float(lines[i].split()[2]))
        p = list(map(float, lines[i + 1].split()[2:]))
        paths.append(list(zip(p[0::2], p[1::2])))
    return np.array(dist), paths, el, r.stderr.strip()


def msfm(free, s, second, cross, obstacle_speed=1e-3):
    H, W = free.shape
    sp, out = os.path.join(TMP, 's.bin'), os.path.join(TMP, 't.bin')
    np.where(free, 1.0, obstacle_speed).astype(np.float64).tofile(sp)
    cmd = (f"cd /vbm/docker; msfm_run('{sp}',{W},{H},{s[0]},{s[1]},{int(second)},{int(cross)},'{out}')")
    r = subprocess.run(['octave-cli', '--norc', '--eval', cmd], capture_output=True, text=True, check=True)
    el = json.loads([l for l in r.stdout.splitlines() if l.startswith('{')][-1])['msfm_seconds']
    return np.fromfile(out).reshape(H, W), el


MSFM_VARIANTS = [('MSFM-1st', False, False), ('MSFM-2nd', True, False), ('MSFM-2nd+cross', True, True)]


def anya_compatible(free, path):
    """Mark free every cell touched by the any-angle path (closed cell squares),
    i.e. the obstacle cells an Anya path grazes become traversable (paper Sec. V)."""
    f = free.copy()
    H, W = f.shape
    for (x0, y0), (x1, y1) in zip(path[:-1], path[1:]):
        n = int(np.ceil(np.hypot(x1 - x0, y1 - y0) * 8)) + 2
        t = np.linspace(0, 1, n)
        xs, ys = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        for ox in (0, -1):
            for oy in (0, -1):
                # a point on a grid line also touches the cell on the other side
                cx = np.where(np.abs(xs - np.round(xs)) < 1e-9, np.round(xs) + ox, np.floor(xs)).astype(int)
                cy = np.where(np.abs(ys - np.round(ys)) < 1e-9, np.round(ys) + oy, np.floor(ys)).astype(int)
                ok = (cx >= 0) & (cx < W) & (cy >= 0) & (cy < H)
                f[cy[ok], cx[ok]] = True
    return f


def pick_points(free, n, seed, min_dist):
    lab, _ = ndimage.label(free)  # 4-connectivity (no diagonal squeezing)
    big = np.argmax(np.bincount(lab.ravel())[1:]) + 1
    ys, xs = np.nonzero(lab == big)
    rng = np.random.default_rng(seed)
    i = rng.integers(len(xs))
    s = (int(xs[i]), int(ys[i]))
    goals = []
    while len(goals) < n:
        j = rng.integers(len(xs))
        if np.hypot(xs[j] - s[0], ys[j] - s[1]) >= min_dist:
            goals.append((int(xs[j]), int(ys[j])))
    return s, goals


def e1_free_space(N):
    free = np.ones((N, N), bool)
    s = (N // 2, N // 2)
    y, x = np.mgrid[:N, :N]
    exact = np.hypot(x - s[0], y - s[1])
    d, info = vbm(free, s, repeats=3)
    res = {'grid': f'{N}x{N}', 'VBM': {'max_abs_err': float(np.abs(d - exact).max()),
                                         'mean_abs_err': float(np.abs(d - exact).mean()),
                                         'ms': info['median_ms']}}
    for name, sec, cr in MSFM_VARIANTS:
        T, el = msfm(free, s, sec, cr)
        e = np.abs(T - exact)
        res[name] = {'max_abs_err': float(e.max()), 'mean_abs_err': float(e.mean()),
                     'max_rel_err_pct': float((e[exact > 0] / exact[exact > 0]).max() * 100), 'ms': el * 1e3}
    return res


def table_compare(name, free, s, goals, do_msfm=True, do_ac=True):
    gt, paths, el_anya, anya_log = anya(free, s, goals)
    rows = {'goal': goals, 'Anya(exact)': gt.tolist()}
    d, info = vbm(free, s, repeats=3)
    rows['VBM'] = [float(d[gy, gx]) for gx, gy in goals]
    times = {'VBM_ms': info['median_ms'], 'anya_vg_s': el_anya}
    if do_ac:
        ac = []
        for (gx, gy), p in zip(goals, paths):
            dd, _ = vbm(anya_compatible(free, p), s)
            ac.append(float(dd[gy, gx]))
        rows['VBM-AC'] = ac
    if do_msfm:
        for vname, sec, cr in MSFM_VARIANTS:
            T, el = msfm(free, s, sec, cr)
            rows[vname] = [float(T[gy, gx]) for gx, gy in goals]
            times[vname + '_ms'] = el * 1e3
        if do_ac:
            ac = []
            for (gx, gy), p in zip(goals, paths):
                T, _ = msfm(anya_compatible(free, p), s, True, True)
                ac.append(float(T[gy, gx]))
            rows['MSFM-2nd+cross-AC'] = ac
    summary = {}
    for k, v in rows.items():
        if k == 'goal':
            continue
        v = np.array(v)
        summary[k] = {'avg': float(v.mean()), 'pct_err': float((v.mean() - gt.mean()) / gt.mean() * 100),
                      'max_abs_diff': float(np.abs(v - gt).max()), 'min_diff': float((v - gt).min())}
    return {'map': name, 'size': list(free.shape[::-1]), 'start': s, 'rows': rows,
            'summary': summary, 'times': times, 'anya_vg': anya_log}


def load_movingai(path):
    lines = open(path).read().split('\n')
    H = int(lines[1].split()[1]); W = int(lines[2].split()[1])
    rows = [l for l in lines[4:4 + H]]
    return np.array([[c in '.G' for c in r[:W]] for r in rows])


def load_png(path):
    im = np.asarray(Image.open(path).convert('RGB')).astype(float)
    gray = (0.3 * im[..., 0] + 0.59 * im[..., 1] + 0.11 * im[..., 2]).astype(int)  # Environment::loadImage
    return gray > 128


def e4_scaling(sizes, repeats):
    out = []
    for n in sizes:
        _, info = vbm(np.ones((n, n), bool), (n // 2, n // 2), repeats=repeats)
        out.append({'n': n, 'cells': n * n, 'median_ms': info['median_ms']})
        print(f'  {n}x{n}: {info["median_ms"]:.1f} ms ({info["median_ms"] * 1e3 / (n * n):.3f} us/cell)', flush=True)
    c = np.array([o['cells'] for o in out], float); t = np.array([o['median_ms'] for o in out]) * 1e3
    slope, icpt = np.polyfit(c, t, 1)
    r2 = 1 - ((t - (slope * c + icpt)) ** 2).sum() / ((t - t.mean()) ** 2).sum()
    # log-log exponent
    k = np.polyfit(np.log(c), np.log(t), 1)[0]
    return {'points': out, 'slope_us_per_cell': float(slope), 'intercept_us': float(icpt), 'r2': float(r2),
            'loglog_exponent': float(k)}


def fmt_table(t):
    keys = [k for k in t['rows'] if k != 'goal']
    s = f"\n=== {t['map']} {t['size'][0]}x{t['size'][1]}, start {tuple(t['start'])} ===\n"
    s += 'path ' + ''.join(f'{k:>18}' for k in keys) + '\n'
    for i, g in enumerate(t['rows']['goal']):
        s += f'{i + 1:4d} ' + ''.join(f"{t['rows'][k][i]:18.3f}" for k in keys) + '\n'
    s += ' avg ' + ''.join(f"{t['summary'][k]['avg']:18.3f}" for k in keys) + '\n'
    s += '  %e ' + ''.join(f"{t['summary'][k]['pct_err']:18.3f}" for k in keys) + '\n'
    s += 'times: ' + ', '.join(f'{k}={v:.1f}' for k, v in t['times'].items()) + '\n'
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/vbm/results')
    ap.add_argument('--quick', action='store_true')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    R, checks, text = {}, {}, ''

    print('[E1] free space exactness', flush=True)
    R['E1'] = e1_free_space(301 if a.quick else 501)
    for k, v in R['E1'].items():
        if k != 'grid':
            line = f"  {k:15s} max|err|={v['max_abs_err']:.3e}  mean|err|={v['mean_abs_err']:.3e}"
            print(line); text += line + '\n'
    checks['E1 VBM exact in free space (max err < 1e-9)'] = R['E1']['VBM']['max_abs_err'] < 1e-9
    checks['E1 every MSFM variant has larger error than VBM'] = all(
        R['E1'][n]['max_abs_err'] > 1e3 * max(R['E1']['VBM']['max_abs_err'], 1e-12) for n, _, _ in MSFM_VARIANTS)

    print('[E2] AcrosstheCape (Table I analogue)', flush=True)
    free = load_movingai(CAPE)
    s, goals = pick_points(free, 12, seed=2024, min_dist=300)
    R['E2'] = table_compare('AcrosstheCape', free, s, goals)
    t = fmt_table(R['E2']); print(t); text += t
    sm = R['E2']['summary']
    checks['E2 VBM >= exact any-angle on every path (no shortcut through obstacles)'] = sm['VBM']['min_diff'] > -0.05
    checks['E2 VBM average error < 1% (paper 0.360%)'] = abs(sm['VBM']['pct_err']) < 1.0
    checks['E2 VBM more accurate than every MSFM variant'] = all(
        abs(sm['VBM']['pct_err']) < abs(sm[n]['pct_err']) for n, _, _ in MSFM_VARIANTS)
    checks['E2 VBM-AC within 0.5% of exact (paper -0.174%)'] = abs(sm['VBM-AC']['pct_err']) < 0.5

    print('[E3] bundled maps', flush=True)
    R['E3'] = []
    for img in ['maze_1.png', 'maze_2.png', 'lab_image_edited.png']:
        f = load_png(os.path.join(ROOT, 'images', img))
        s, goals = pick_points(f, 10, seed=7, min_dist=min(f.shape) / 3)
        tb = table_compare(img, f, s, goals, do_msfm=False, do_ac=False)
        R['E3'].append(tb)
        t = fmt_table(tb); print(t); text += t
        checks[f'E3 {img}: VBM within 1% of exact, never shorter by > 0.05 px'] = (
            abs(tb['summary']['VBM']['pct_err']) < 1.0 and tb['summary']['VBM']['min_diff'] > -0.05)

    print('[E4] run time vs grid size (empty grid)', flush=True)
    sizes = [100, 200, 400, 800] if a.quick else [100, 158, 251, 398, 631, 1000, 1414, 2000]
    R['E4'] = e4_scaling(sizes, 3 if a.quick else 5)
    line = (f"  linear fit: {R['E4']['slope_us_per_cell']:.3f} us/cell, R^2={R['E4']['r2']:.4f}, "
            f"log-log exponent={R['E4']['loglog_exponent']:.3f}  (paper: 0.298 us/cell, R^2 0.998)")
    print(line); text += line + '\n'
    checks['E4 run time linear in #cells (R^2 > 0.98)'] = R['E4']['r2'] > 0.98

    R['checks'] = checks
    R['loadavg'] = os.getloadavg()
    json.dump(R, open(os.path.join(a.out, 'experiments.json'), 'w'), indent=1, default=lambda o: list(o))
    open(os.path.join(a.out, 'experiments.txt'), 'w').write(text)
    print('\nchecks:')
    for k, v in checks.items():
        print(f"  [{'OK' if v else 'FAIL'}] {k}")
    print(f'host loadavg during run: {R["loadavg"]}')
    sys.exit(0 if all(checks.values()) else 1)


if __name__ == '__main__':
    main()
