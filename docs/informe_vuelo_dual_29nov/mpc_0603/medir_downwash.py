"""Mide el downwash sobre el respondedor con el empuje que mando su MPC (29-nov-2026, vuelo_060324).

Uso (desde la raiz del repo, venv de la estacion):
  1) En MATLAB, exportar el registro de la respuesta de los drones a CSV:
       d = load('web/datos/vuelos/2026-11-29/mision_mpc_0603/log_29-Nov-2026_06-02-32_RespuestaMPC.mat');
       writematrix(d.mpc_resp_data', 'resp.csv');
  2) python docs/informe_vuelo_dual_29nov/mpc_0603/medir_downwash.py resp.csv          web/datos/vuelos/2026-11-29/vuelo_060324_simulink.tel.jsonl.gz
Metodo y resultados en docs/HALLAZGOS_PC_LAB_23NOV.md (downwash real medido).
"""
import gzip, json, math, os, sys
import numpy as np

RESP_CSV = sys.argv[1] if len(sys.argv) > 1 else 'resp.csv'
BB = sys.argv[2] if len(sys.argv) > 2 else 'web/datos/vuelos/2026-11-29/vuelo_060324_simulink.tel.jsonl.gz'
S = os.path.dirname(os.path.abspath(RESP_CSV))
G = 9.81
M_EFF = 1.407   # kg: masa efectiva identificada (13.80 N de empuje medio en vuelo, qd2_identificar_actitud)

# ---- respuesta de los drones (50 Hz): t, [ts fsm bat st T roll pitch 2] x 2
R = np.loadtxt(RESP_CSV, delimiter=',')
tr = R[:, 0]
T2, r2c, p2c, st2 = R[:, 13], R[:, 14], R[:, 15], R[:, 12]
T1 = R[:, 5]

# ---- caja negra (50 Hz)
L = []
try:
    with gzip.open(BB, 'rt', encoding='utf-8') as g:
        for line in g:
            try:
                L.append(json.loads(line))
            except Exception:
                pass
except EOFError:
    pass
n = L[0]['campos']['nombres']
ix = {k: i for i, k in enumerate(n)}
rows = [r for r in L[1:] if r.get('tipo') == 'tel']
f = lambda k: np.array([r['y'][ix[k]] if r['y'][ix[k]] is not None else np.nan for r in rows], float)
t = f('t'); st = f('mission_state')
x1, y1, z1 = f('d1_x'), f('d1_y'), f('d1_z')
x2, y2, z2, zd2, vz2 = f('d2_x'), f('d2_y'), f('d2_z'), f('d2_zd'), f('d2_vz')
o = np.argsort(t); t = t[o]
x1, y1, z1, x2, y2, z2, zd2, vz2, st = (a[o] for a in (x1, y1, z1, x2, y2, z2, zd2, vz2, st))

# empuje y estado del MPC del dron 2 en los tiempos de la telemetría
Ti = np.interp(t, tr, T2)
ro = np.interp(t, tr, r2c); pi = np.interp(t, tr, p2c)
sti = np.interp(t, tr, st2)
Tv = Ti * np.cos(ro) * np.cos(pi)

# aceleración vertical: derivada de vz suavizada (0.2 s)
k = np.ones(11) / 11
vzs = np.convolve(vz2, k, 'same')
az = np.gradient(vzs, t)

r = np.hypot(x1 - x2, y1 - y2)
dz = z1 - z2

valido = (sti < 0.5) & (z2 > 0.6) & (st >= 4) & (st <= 6) & np.isfinite(Tv) & np.isfinite(r)
print('muestras validas (MPC aplicado, R en vuelo):', valido.sum(), ' tiempo %.1f s' % (valido.sum() * 0.02))

# base local: mediana de Tv - m*az con el otro lejos (r > 1.0 m), en ventana +-8 s
F_med = np.full_like(t, np.nan)
for i in np.where(valido)[0]:
    w = valido & (np.abs(t - t[i]) < 8) & (r > 1.0)
    if w.sum() > 50:
        base = np.median(Tv[w] - M_EFF * az[w])
        F_med[i] = (Tv[i] - M_EFF * az[i]) - base

def g(rr, dd, sig=0.25, dz_on=0.10, l_dec=1.0):
    return np.exp(-rr**2 / (2 * sig**2)) * (1 - np.exp(-dd / dz_on)) / (1 + dd / l_dec)

# eventos de apilado
ap = valido & (r < 0.5) & (dz > 0.3) & np.isfinite(F_med)
print('apilado (r < 0.5 m, E arriba): %.1f s' % (ap.sum() * 0.02))
# segmentos
idx = np.where(ap)[0]
segs = []
if len(idx):
    ini = idx[0]; prev = idx[0]
    for i in idx[1:]:
        if i - prev > 10:
            segs.append((ini, prev)); ini = i
        prev = i
    segs.append((ini, prev))
for a, b in segs:
    sl = slice(a, b + 1)
    print('  t %.1f-%.1f (%.1f s): r min %.2f  dz %.2f-%.2f  F medida media %.2f N max %.2f N | error z R min %.3f m | T base ~%.2f N' % (
        t[a], t[b], t[b] - t[a], r[sl].min(), dz[sl].min(), dz[sl].max(), np.nanmean(F_med[sl]), np.nanmax(F_med[sl]),
        np.nanmin((z2 - zd2)[sl]), np.nanmedian(Tv[sl] - F_med[sl])))

# ajuste de F0 (y retardo del chorro) con muestras r < 0.8 m
cand = valido & (r < 0.8) & (dz > 0.3) & np.isfinite(F_med)
print('muestras para el ajuste (r < 0.8 m): %d' % cand.sum())
mejor = None
for lag in np.arange(0, 0.62, 0.04):
    rl = np.interp(t - lag, t, r); dl = np.interp(t - lag, t, dz)
    for sig in (0.20, 0.25, 0.30, 0.35, 0.40):
        gg = g(rl[cand], dl[cand], sig)
        F0 = np.sum(gg * F_med[cand]) / np.sum(gg * gg)
        res = F_med[cand] - F0 * gg
        rms = np.sqrt(np.mean(res**2))
        r2 = 1 - np.sum(res**2) / np.sum((F_med[cand] - F_med[cand].mean())**2)
        if mejor is None or rms < mejor[0]:
            mejor = (rms, lag, sig, F0, r2)
rms, lag, sig, F0, r2v = mejor
print('MEJOR AJUSTE: F0 = %.2f N, sigma = %.2f m, retardo del chorro = %.2f s, rms %.2f N, R2 %.2f' % (F0, sig, lag, rms, r2v))
gg = g(np.interp(t - lag, t, r), np.interp(t - lag, t, dz), sig)
# con sigma del modelo (0.25) para comparar
gs = g(np.interp(t - lag, t, r)[cand], np.interp(t - lag, t, dz)[cand], 0.25)
F0s = np.sum(gs * F_med[cand]) / np.sum(gs * gs)
print('con sigma = 0.25 (modelo): F0 = %.2f N' % F0s)
# fuerza en el punto de diseño
for dd in (0.7, 0.8, 1.0):
    print('  fuerza a r = 0, dz = %.1f m: modelo (F0 5.9) %.2f N | medido %.2f N (%.0f %% del peso)' % (
        dd, 5.9 * g(0, dd), F0 * g(0, dd, sig), 100 * F0 * g(0, dd, sig) / (M_EFF * G)))
# picos medidos con r < 0.2
pk = valido & (r < 0.2) & np.isfinite(F_med)
if pk.any():
    print('con r < 0.2 m: F medida media %.2f N (n=%d), dz medio %.2f' % (np.nanmean(F_med[pk]), pk.sum(), np.nanmean(dz[pk])))
# ruido de la medida lejos del otro
far = valido & (r > 1.2) & np.isfinite(F_med)
print('ruido de la medida con r > 1.2 m: media %.2f N, desv %.2f N' % (np.nanmean(F_med[far]), np.nanstd(F_med[far])))
np.savez(S + '/downwash_0603.npz', t=t, r=r, dz=dz, F=F_med, valido=valido, ap=ap, Tv=Tv, az=az, z2=z2, zd2=zd2)
