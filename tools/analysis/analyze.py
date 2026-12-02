import sys, subprocess, numpy as np
sys.path.insert(0,'.')
from load import load, hip_deg_from_p

def events(x, t, thr, rising=True, refractory=0.4):
    b = x > thr
    idx = np.where((~b[:-1] & b[1:]) if rising else (b[:-1] & ~b[1:]))[0] + 1
    out = []
    for i in idx:
        if not out or t[i] - t[out[-1]] > refractory: out.append(i)
    return np.array(out, dtype=int)

def replay(t_us, theta, ok, offset=0.0, alpha=2.5, order=2):
    rec = np.zeros(len(t_us), dtype=[('t','<u4'),('th','<f4'),('ok','u1')])
    rec['t'] = t_us; rec['th'] = theta; rec['ok'] = ok
    out = subprocess.run(['./replay', str(offset), str(alpha), str(order)], input=rec.tobytes(), capture_output=True).stdout
    o = np.frombuffer(out, dtype=[('ph','<f4'),('v','u1'),('hs','u1')])
    return o['ph'].astype(float), o['v'].astype(bool), o['hs'].astype(bool)

def tilt_acc(d, fwd_axis, vert_axis=1, sign=1):
    a = d[['imu_ax_g','imu_ay_g','imu_az_g']].values.astype(float)
    good = np.all(np.abs(a) < 4, axis=1)
    tilt = np.degrees(np.arctan2(sign * a[:, fwd_axis], a[:, vert_axis]))
    # hold last good value, then light low-pass (complementary filter would add gyro)
    tilt[~good] = np.nan
    s = __import__('pandas').Series(tilt).ffill().bfill().values
    out = np.empty_like(s); y = s[0]
    for k, v in enumerate(s):
        y = 0.9 * y + 0.1 * v; out[k] = y
    return out

def analyze(fn, side='L', seg=None, heel_thr=-2.0, toe_thr=0.4, thigh_fwd=None, swap=False, heel_col=None, toe_col=None, offset=0.0, alpha=2.5, order=2, return_series=False):
    d, _ = load(fn)
    t = d.t.values; tus = d.t_us.values.astype(np.uint32)
    hip = hip_deg_from_p(d[side + '_mot_p'])
    rx = d[side + '_can_rx_count'].values
    first = np.argmax(rx > 0)
    m = np.zeros(len(t), bool); m[first:] = True
    if seg: m &= (t >= seg[0]) & (t <= seg[1])
    theta = hip.astype(float)
    if thigh_fwd is not None:
        theta = theta - tilt_acc(d, thigh_fwd)
    hc, tc = (side + '_toe_fsr', side + '_heel_fsr') if swap else (side + '_heel_fsr', side + '_toe_fsr')
    hs = events(d[hc].values, t, heel_thr, True)
    hs = hs[m[hs]]
    to = events(d[tc].values, t, toe_thr, False)
    to = to[m[to]]
    # reference phase between consecutive HS with plausible stride
    ref = np.full(len(t), np.nan)
    strides = []
    for a, b in zip(hs[:-1], hs[1:]):
        T = t[b] - t[a]
        if 0.8 < T < 2.0:
            ref[a:b] = 100 * (t[a:b] - t[a]) / T
            strides.append(T)
    ph, v, est_hs = replay(tus[m], theta[m], np.ones(m.sum(), np.uint8), offset, alpha, order)
    r = ref[m]
    sel = v & np.isfinite(r) & (ph >= 0)
    dif = (ph[sel] - r[sel]) / 100 * 2 * np.pi
    mean = np.angle(np.mean(np.exp(1j * dif)))
    err = np.angle(np.exp(1j * (dif - mean))) / (2 * np.pi) * 100
    # stance fraction
    st = []
    for a, b in zip(hs[:-1], hs[1:]):
        tos = to[(to > a) & (to < b)]
        if len(tos) and 0.8 < t[b] - t[a] < 2.0: st.append(100 * (t[tos[0]] - t[a]) / (t[b] - t[a]))
    walk = np.isfinite(r)
    # estimated HS vs FSR HS timing (after offset correction, compare in time)
    tt = t[m]; ehs = tt[est_hs]
    off_s = []
    for a in t[hs]:
        if len(ehs) == 0: break
        j = np.argmin(np.abs(ehs - a)); off_s.append(ehs[j] - a)
    off_s = np.array(off_s); off_s = off_s[np.abs(off_s - np.median(off_s)) < 0.4] if len(off_s) else off_s
    rate = (np.diff(rx[m]) > 0).sum() / (t[m][-1] - t[m][0])
    if return_series: return t[m], theta[m], ph, v, r, est_hs, t[hs], t[to]
    return dict(n_strides=len(strides), stride_s=np.mean(strides) if strides else np.nan,
                stride_sd=np.std(strides) if strides else np.nan,
                valid_while_walking=(v & walk).sum() / max(1, walk.sum()),
                offset_pct=-mean / (2 * np.pi) * 100, rmse=np.sqrt(np.mean(err ** 2)), p95=np.percentile(np.abs(err), 95),
                hs_dt_ms=(np.median(off_s) * 1000 if len(off_s) else np.nan), hs_sd_ms=(np.std(off_s) * 1000 if len(off_s) else np.nan),
                stance_pct=np.mean(st) if st else np.nan, stance_sd=np.std(st) if st else np.nan,
                enc_rate_hz=rate, rom=np.percentile(hip[m][walk], 97) - np.percentile(hip[m][walk], 3))
