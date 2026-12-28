#!/usr/bin/env python3
"""Sync a real flight session: Betaflight blackbox dump(s), goggles DVR, pilot audio.

Usage: python -I tools/sessions/sync.py SESSION_DIR [SESSION_DIR...]

Writes <work>/<session>/sync.json: per FC boot (one battery plug-in) the maps
    video_t = slope * fc_t + intercept        audio_t = slope * fc_t + intercept
(fc_t = the blackbox "time (s)", seconds since that boot), and every log on every clock.
- DVR: per-frame camera motion (flow_worker.py) cross-correlated with the gyro.
- Audio: the motors' tone (eRPM) matched against a whitened spectrogram.
Intermediate files are cached in <work>/<session>/ (delete them to recompute).
See docs/SESSIONS.md.
"""
import sys, os, re, json, subprocess
import numpy as np, pandas as pd, scipy.signal as ss
from scipy.ndimage import median_filter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (WORK, BBL_EXT, VIDEO_EXT, AUDIO_EXT, HERE, decoder, files, session_work, safe,
                    bbl_headers, flash_used, media_fps)

AHOP = 0.005    # audio fine hop (s)
ASR = 24000     # audio sample rate used here
PAIRS = ((2, 0), (0, 2), (1, 1))  # image rotation ~ roll, image x ~ yaw, image y ~ pitch


# ---------------------------------------------------------------- blackbox
def col(d, name, n=None):
    """A column (or columns name[0..n-1]) if the log has it, else NaN."""
    if n is None:
        return d[name].values.astype(float) if name in d.columns else np.full(len(d), np.nan)
    cols = [f'{name}[{i}]' for i in range(n)]
    return np.stack([d[c].values if c in d.columns else np.full(len(d), np.nan) for c in cols], 1).astype(float)


def first(d, *names):
    for n in names:
        if n in d.columns:
            return d[n].values.astype(float)
    return np.full(len(d), np.nan)


def decode(sess, w):
    """Decode every dump; return the logs, numbered within each dump, with their boot."""
    flights, boot = [], -1
    for bbl in files(sess, BBL_EXT):
        stem = safe(os.path.splitext(os.path.basename(bbl))[0])
        out = os.path.join(w, 'bbl', stem)
        os.makedirs(out, exist_ok=True)
        if not any(f.endswith('.csv') for f in os.listdir(out)):
            subprocess.run(['cp', bbl, os.path.join(out, 'log.bbl')], check=True)
            subprocess.run([decoder(), '--unit-frame-time', 's', os.path.join(out, 'log.bbl')], check=True,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        heads = bbl_headers(bbl)
        used = flash_used(bbl)
        last = None
        csvs = sorted((int(re.search(r'log\.(\d+)\.csv$', f).group(1)), f) for f in os.listdir(out) if re.search(r'log\.\d+\.csv$', f))
        for idx, fn in csvs:
            f = os.path.join(out, fn)
            npz = f[:-4] + '.npz'
            h = heads[idx - 1] if idx - 1 < len(heads) else {}
            if not os.path.exists(npz):
                d = pd.read_csv(f, skipinitialspace=True, low_memory=False)
                d.columns = [c.strip() for c in d.columns]
                np.savez_compressed(
                    npz, t=d['time (s)'].values.astype(float), gyro=col(d, 'gyroADC', 3), rc=col(d, 'rcCommand', 4),
                    sp=col(d, 'setpoint', 4), motor=col(d, 'motor', 4), erpm=col(d, 'eRPM', 4), acc=col(d, 'accSmooth', 3),
                    vbat=first(d, 'vbatLatest (V)', 'vbatLatest'), amp=first(d, 'amperageLatest (A)', 'amperageLatest'),
                    rssi=first(d, 'rssi'), mah=first(d, 'energyCumulative (mAh)'))
            z = np.load(npz)
            t = z['t']
            evf = f[:-4] + '.event'
            ev = [json.loads(l) for l in open(evf)] if os.path.exists(evf) else []
            if last is None or t[0] < last:
                boot += 1          # the FC clock restarted: a new power-up
            last = t[-1]
            flights.append(dict(
                dump=os.path.basename(bbl), log=idx, npz=os.path.relpath(npz, WORK), boot=boot,
                t0=float(t[0]), t1=float(t[-1]), rate=round(len(t) / max(1e-9, t[-1] - t[0])),
                flew=bool(t[-1] - t[0] > 2 and np.nanmax(z['rc'][:, 3]) > 1050),
                clean_end=any(e.get('name') == 'Log clean end' for e in ev),
                events=[e.get('name') for e in ev if e.get('name') != 'Flight mode'],
                mode_flags=sorted({e['data']['flags'] for e in ev if e.get('name') == 'Flight mode'}),
                pole_pairs=int(h.get('motor_poles', 14)) // 2, acc_1g=float(h.get('acc_1G', 2048)),
                firmware=h.get('Firmware revision', ''), craft=h.get('Craft name', ''),
                flash_used=round(used, 4)))
    return flights


def load(fl):
    return np.load(os.path.join(WORK, fl['npz']))


# ---------------------------------------------------------------- DVR
def flows(sess, w):
    out = os.path.join(w, 'flow')
    os.makedirs(out, exist_ok=True)
    vids, procs = files(sess, VIDEO_EXT), []
    for v in vids:
        o = os.path.join(out, safe(os.path.splitext(os.path.basename(v))[0]) + '.npz')
        if not os.path.exists(o):
            procs.append(subprocess.Popen([sys.executable, '-I', os.path.join(HERE, 'flow_worker.py'), v, o]))
            if len(procs) >= 3:
                procs.pop(0).wait()
    for p in procs:
        p.wait()
    res = {}
    for v in vids:
        z = np.load(os.path.join(out, safe(os.path.splitext(os.path.basename(v))[0]) + '.npz'))
        fl = z['flow']
        x = fl[:, :3].copy()
        bad = ~np.isfinite(x).all(1) | (fl[:, 3] < 0.4)
        x[bad] = 0
        if (~bad).sum() < 100:
            continue
        lim = np.percentile(np.abs(x[~bad]), 99.5, 0)
        res[os.path.basename(v)] = dict(x=np.clip(x, -lim, lim), ok=~bad, fps=media_fps(v))
    return res


def mncc(a, am, b, min_n):
    """Pearson of b against every window of a (masked by am); lag = a index of b[0]."""
    n = len(b); a = a * am; am = am.astype(float); o = np.ones(n)
    S1 = ss.correlate(a, o, 'full'); S2 = ss.correlate(a * a, o, 'full'); N = ss.correlate(am, o, 'full')
    Sab = ss.correlate(a, b, 'full'); Sb = ss.correlate(am, b, 'full'); Sbb = ss.correlate(am, b * b, 'full')
    Nn = np.maximum(N, 1)
    r = (Sab - S1 * Sb / Nn) / np.sqrt(np.maximum(S2 - S1 ** 2 / Nn, 1e-9) * np.maximum(Sbb - Sb ** 2 / Nn, 1e-9))
    r[N < min_n] = 0
    return np.arange(-(n - 1), len(a)), r


def video_coarse(fl, vids):
    z = load(fl); t, g = z['t'], z['gyro']
    out = []
    for vn, V in vids.items():
        fs = V['fps']
        tt = np.arange(t[0], t[-1], 1 / fs)
        gi = np.stack([np.interp(tt, t, g[:, i]) for i in range(3)], 1)
        tot = 0
        for vi, gj in PAIRS:
            lags, r = mncc(V['x'][:, vi], V['ok'], gi[:, gj], fs * 5)
            tot = tot + np.abs(r)
        k = np.argmax(tot)
        out.append((float(tot[k] / 3), vn, float(lags[k] / fs - tt[0])))
    return sorted(out, reverse=True)


def video_fine(fl, V, off, W=10.0):
    z = load(fl); t, g = z['t'], z['gyro']
    v, m = V['x'], V['ok']; tv = np.arange(len(v)) / V['fps']
    pts = []
    for c in np.arange(t[0] + W / 2, t[-1] - W / 2 + 0.01, W / 2):
        tl = np.arange(c - W / 2, c + W / 2, 1 / 240)
        gl = np.stack([np.interp(tl, t, g[:, i]) for i in range(3)], 1)
        best = (-9, 0)
        for d in np.arange(off - 0.4, off + 0.4, 1 / 240):
            mi = np.interp(tl + d, tv, m) > 0.99
            if mi.mean() < 0.8:
                continue
            r = sum(abs(np.corrcoef(np.interp(tl[mi] + d, tv, v[:, a]), gl[mi, b])[0, 1]) for a, b in PAIRS) / 3
            if r > best[0]:
                best = (r, d)
        if best[0] > 0.5:
            pts.append((c, best[1], best[0]))
    return pts


def linfit(pts, tol):
    """Points (fc_t, offset, weight) -> clock_t = slope * fc_t + intercept."""
    o = np.array(pts)
    if len(o) == 0:
        return None
    if len(o) == 1:
        return dict(slope=1.0, intercept=float(o[0, 1]), n=1, n_windows=1, resid_ms=None)
    p = np.polyfit(o[:, 0], o[:, 1], 1, w=o[:, 2])
    good = np.abs(o[:, 1] - np.polyval(p, o[:, 0])) < tol
    if good.sum() >= 2:
        p = np.polyfit(o[good, 0], o[good, 1], 1, w=o[good, 2])
    r = o[good, 1] - np.polyval(p, o[good, 0])
    return dict(slope=float(1 + p[0]), intercept=float(p[1]), n=int(good.sum()), n_windows=len(o),
                resid_ms=round(float(r.std() * 1e3), 1))


# ---------------------------------------------------------------- audio
def read_audio(path):
    return np.frombuffer(subprocess.run(['ffmpeg', '-v', 'error', '-i', path, '-ac', '1', '-ar', str(ASR), '-f', 's16le', '-'],
                                        capture_output=True, check=True).stdout, np.int16).astype(np.float32)


def aspec(A, t0, t1, nper=2048, hop=AHOP):
    """Whitened log spectrogram, 150-5000 Hz: broadband (wind) and steady tones removed."""
    i0 = max(0, int(t0 * ASR)); x = A[i0:max(i0 + nper, int(t1 * ASR))]
    f, t, Z = ss.stft(x, ASR, nperseg=nper, noverlap=nper - int(ASR * hop), boundary=None)
    sel = (f > 150) & (f < 5000)
    P = np.log(np.abs(Z[sel]) ** 2 + 1e-6); f = f[sel]
    P = P - median_filter(P, size=(9, 1))
    P = np.clip(P - np.median(P, 1, keepdims=True), -3, 6)
    return f, t + i0 / ASR, (P - P.mean(1, keepdims=True)).astype(np.float32)


def tone_template(f, fl, lt, e, tg):
    df = f[1] - f[0]; T = np.zeros((len(f), len(tg)), np.float32)
    for mtr in range(e.shape[1]):
        f0 = np.interp(tg, lt, e[:, mtr]) * 100 / fl['pole_pairs'] / 60   # eRPM field is eRPM/100
        for k in range(1, 7):
            idx = np.round((f0 * k - f[0]) / df).astype(int)
            ok = (idx >= 0) & (idx < len(f)) & (f0 > 60)
            T[idx[ok], np.nonzero(ok)[0]] = 1
    return T


def has_erpm(fl):
    e = load(fl)['erpm']
    return np.isfinite(e).any() and np.nanmax(e) > 0


def audio_coarse(A, flights, hop=0.02):
    """Score every offset (audio_t - fc_t) for one boot, summed over its flights."""
    dur = len(A) / ASR
    chunks = [aspec(A, c0, min(dur, c0 + 60.2), nper=4096, hop=hop) for c0 in np.arange(0, dur, 60)]
    f = chunks[0][0]
    t = np.concatenate([c[1] for c in chunks]); P = np.concatenate([c[2] for c in chunks], 1)
    _, uniq = np.unique(np.round(t / hop).astype(int), return_index=True); t = t[uniq]; P = P[:, uniq]
    lo = -max(fl['t1'] for fl in flights)
    offs = np.arange(lo, dur, hop); total = np.zeros(len(offs))
    for fl in flights:
        z = load(fl); lt, e = z['t'], np.nan_to_num(z['erpm'])
        tg = np.arange(lt[0], lt[-1], hop)
        T = tone_template(f, fl, lt, e, tg); T -= T.mean(1, keepdims=True)
        sc = np.zeros(P.shape[1] + len(tg) - 1)
        for i in np.nonzero(np.abs(T).sum(1) > 0)[0]:
            sc += ss.fftconvolve(P[i], T[i][::-1], 'full')
        audio_t0 = t[0] + (np.arange(len(sc)) - (len(tg) - 1)) * hop
        total += np.interp(offs, audio_t0 - tg[0], sc / len(tg), left=0, right=0)
    return offs, total


def audio_fine(A, fl, off, W=8.0):
    z = load(fl); lt, e = z['t'], np.nan_to_num(z['erpm']); pts = []
    for c in np.arange(lt[0] + W / 2, lt[-1] - W / 2 + 0.01, W / 2):
        tg = np.arange(c - W / 2, c + W / 2, AHOP)
        offs = np.arange(off - 0.4, off + 0.4, AHOP)
        f, t, P = aspec(A, tg[0] + offs[0] - 0.2, tg[-1] + offs[-1] + 0.3)
        T = tone_template(f, fl, lt, e, tg)
        if T.sum() < 100:
            continue
        sc = []
        for d in offs:
            i0 = int(round((tg[0] + d - t[0]) / AHOP)); seg = P[:, i0:i0 + len(tg)]
            sc.append(-9 if i0 < 0 or seg.shape[1] < len(tg) else float((seg * T).sum() / T.sum()))
        sc = np.array(sc); k = np.argmax(sc); zz = (sc[k] - sc.mean()) / sc.std()
        if zz > 3:
            pts.append((c, offs[k], zz))
    return pts


def place_unmatched(bs, flights):
    """Boots the audio didn't match: search only where the order of the batteries allows them
    (after the previous boot's last log, before the next boot's power-up), most confident first."""
    span = {b['boot']: (min(f['t0'] for f in flights if f['boot'] == b['boot']),
                        max(f['t1'] for f in flights if f['boot'] == b['boot'])) for b in bs}
    amap = lambda x, fn: (x.get('audio') or x.get('audio_estimate')) if (x.get('audio') or x.get('audio_estimate') or {}).get('file') == fn else None
    todo = sorted([b for b in bs if '_coarse' in b], key=lambda b: -b['audio_coarse']['z'])
    for e in todo:
        fn, offs, sc = e.pop('_coarse'); i = bs.index(e); t0, t1 = span[e['boot']]
        lo, hi = -1e9, 1e9
        for x in bs[:i]:
            a = amap(x, fn)
            if a:
                lo = max(lo, a['slope'] * span[x['boot']][1] + a['intercept'] - t0)
        for x in bs[i + 1:]:
            a = amap(x, fn)
            if a:
                hi = min(hi, a['intercept'] - t1)
                break
        sel = (offs >= lo) & (offs <= hi)
        if sel.any():
            k = np.argmax(np.where(sel, sc, -1e9))
            e['audio_estimate'] = dict(file=fn, slope=1.0, intercept=round(float(offs[k]), 2),
                                       window=[round(float(max(lo, offs[0])), 2), round(float(min(hi, offs[-1])), 2)],
                                       z=round(float((sc[k] - np.median(sc)) / sc.std()), 1), confidence='low')
            print('  boot', e['boot'], 'audio estimate (low confidence)', e['audio_estimate'], flush=True)


# ---------------------------------------------------------------- main
def run(sess):
    sess = os.path.abspath(sess); name = os.path.basename(sess); w = session_work(sess)
    print('==', name, flush=True)
    flights = decode(sess, w)
    if not flights:
        raise SystemExit(f'{name}: no blackbox logs found')
    vids = flows(sess, w)
    audios = files(sess, AUDIO_EXT)
    A = {os.path.basename(a): read_audio(a) for a in audios}
    out = dict(session=name, map='clock_t = slope * fc_t + intercept (fc_t: blackbox time (s), restarts every boot)',
               dumps=sorted({f['dump']: f['flash_used'] for f in flights}.items()),
               videos=sorted(vids), audio=sorted(A), boots=[])
    for b in sorted({f['boot'] for f in flights}):
        fls = [f for f in flights if f['boot'] == b and f['flew']]
        entry = dict(boot=b, dump=[f['dump'] for f in flights if f['boot'] == b][0],
                     logs=[f['log'] for f in flights if f['boot'] == b])
        if fls and vids:
            votes = {}
            for fl in fls:
                r, vn, off = video_coarse(fl, vids)[0]
                votes.setdefault(vn, []).append((r * (fl['t1'] - fl['t0']), off, r))
            vn = max(votes, key=lambda k: sum(x[0] for x in votes[k]))
            best = max(votes[vn], key=lambda x: x[2])
            if best[2] > 0.4:
                fit = linfit(sum((video_fine(fl, vids[vn], best[1]) for fl in fls), []), 0.05)
                if fit and fit['n'] >= 2:
                    entry['video'] = dict(file=vn, fps=vids[vn]['fps'], coarse_r=round(best[2], 3), **fit)
        erpm_fls = [f for f in fls if has_erpm(f)]
        if erpm_fls and A:
            cands = []
            for fn, Aa in A.items():
                offs, sc = audio_coarse(Aa, erpm_fls)
                k = np.argmax(sc); zz = float((sc[k] - np.median(sc)) / sc.std())
                cands.append((zz, fn, offs, sc, k))
            zz, fn, offs, sc, k = max(cands, key=lambda c: c[0])
            s2 = sc.copy(); s2[max(0, k - 100):k + 100] = -1e9
            entry['audio_coarse'] = dict(file=fn, offset=round(float(offs[k]), 2), z=round(zz, 1),
                                         runner_up_z=round(float((s2.max() - np.median(sc)) / sc.std()), 1))
            fit = linfit(sum((audio_fine(A[fn], fl, offs[k]) for fl in erpm_fls), []), 0.03)
            if fit and (fit['n'] >= 3 or zz > 6):
                entry['audio'] = dict(file=fn, coarse_z=round(zz, 1), **fit)
            else:
                entry['_coarse'] = (fn, offs, sc)
        print(' ', json.dumps({k: v for k, v in entry.items() if k != '_coarse'}), flush=True)
        out['boots'].append(entry)
    place_unmatched(out['boots'], flights)
    for entry in out['boots']:
        entry['flights'] = []
        for f in flights:
            if f['boot'] != entry['boot']:
                continue
            fe = {k: f[k] for k in ('log', 'npz', 'rate', 'flew', 'clean_end', 'events', 'mode_flags',
                                    'pole_pairs', 'acc_1g', 'firmware', 'craft')}
            fe['fc'] = [round(f['t0'], 3), round(f['t1'], 3)]
            for k in ('video', 'audio', 'audio_estimate'):
                if k in entry:
                    s, i = entry[k]['slope'], entry[k]['intercept']
                    fe[k] = [round(s * f['t0'] + i, 3), round(s * f['t1'] + i, 3)]
            entry['flights'].append(fe)
    json.dump(out, open(os.path.join(w, 'sync.json'), 'w'), indent=1)
    return out


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    for s in sys.argv[1:]:
        run(s)
