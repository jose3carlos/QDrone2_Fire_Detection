"""Métricas y figuras de un vuelo a partir de su caja negra (para informes).

Uso (desde la raíz del repo, con el venv de la estación):
    python web/herramientas/informe_vuelo.py web/datos/vuelos/2026-11-29/vuelo_022820 --salida docs/informe_vuelo_dual_29nov

Lee ``<vuelo>_simulink.tel.jsonl.gz`` (telemetría a 50 Hz) y, si existe, ``<vuelo>_simulink.jsonl`` (observaciones de
la cámara y resumen de objetivos). Escribe en ``--salida``:
    metricas.json            fases, tiempos, errores de seguimiento, separación, rastreo, objetivos
    fig_planta.png           vista en planta: arena, envolvente, ruta, tubos, trayectorias, homes y objetivos
    fig_altura.png           altura de los dos drones contra el tiempo, con las fases de la misión
    fig_separacion.png       separación horizontal contra el tiempo y d_min_h
    fig_error.png            error horizontal de seguimiento de cada dron contra el tiempo
Solo lee la caja negra; no toca la configuración ni la estación.
"""
import argparse
import gzip
import json
import math
import os
import statistics

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ESTADOS = {0: "INIT", 1: "WAIT_TRACKING", 2: "ASSIGN_ROLES", 3: "TAKEOFF", 4: "HOVER_READY", 5: "MISSION",
           6: "RETURN_HOME", 7: "LANDING", 8: "DONE", 9: "PAUSED", 10: "ABORT"}
CLASES = {0: "fuego", 1: "toma"}
COLOR_DRON = {"1": "#1f77b4", "2": "#d62728"}


def leer_caja_negra(ruta):
    cab, dat = None, []
    with gzip.open(ruta, "rt", encoding="utf-8") as fh:
        for ln in fh:
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            if r.get("tipo") == "cabecera" or cab is None and "campos" in r:
                cab = r
            elif "y" in r:
                dat.append(r)
    nombres = cab["campos"]["nombres"]
    idx = {n: i for i, n in enumerate(nombres)}

    def g(r, n):
        v = r["y"][idx[n]] if n in idx else None
        return float("nan") if v is None else float(v)

    return cab, dat, g


def leer_registro(ruta):
    if not os.path.exists(ruta):
        return None, [], None
    cab, obs, res = None, [], None
    for ln in open(ruta, encoding="utf-8"):
        try:
            r = json.loads(ln)
        except ValueError:
            continue
        t = r.get("tipo")
        if t == "cabecera":
            cab = r
        elif t == "obs":
            obs.append(r)
        elif t == "resumen":
            res = r
    return cab, obs, res


def nombre_estado(cab, codigo):
    nombres = (cab.get("estados_mision") if isinstance(cab, dict) else None) or ESTADOS
    if isinstance(nombres, dict):
        return nombres.get(str(int(codigo)), nombres.get(int(codigo), str(int(codigo))))
    return ESTADOS.get(int(codigo), str(int(codigo)))


def estadisticas(v):
    v = [x for x in v if not math.isnan(x)]
    if not v:
        return None
    s = sorted(v)
    return {"media": round(statistics.mean(v), 3), "p95": round(s[int(0.95 * (len(s) - 1))], 3),
            "max": round(s[-1], 3), "n": len(v)}


def analizar(cab, dat, g, reg_cab, obs, res):
    t0 = dat[0]["t"]
    t = [r["t"] - t0 for r in dat]
    est = [g(r, "mission_state") for r in dat]
    fases, ini = [], 0
    for i in range(1, len(dat) + 1):
        if i == len(dat) or est[i] != est[ini]:
            fases.append({"estado": nombre_estado(cab, est[ini]), "inicio_s": round(t[ini], 2),
                          "fin_s": round(t[i - 1], 2), "duracion_s": round(t[i - 1] - t[ini], 2)})
            ini = i
    m = {"vuelo": "", "fecha": cab.get("fecha"), "config": cab.get("config"), "modo": cab.get("modo_mision"),
         "duracion_registro_s": round(t[-1], 2), "fases": fases, "drones": {}}
    en_mision = {"MISSION", "RETURN_HOME"}
    for k in ("1", "2"):
        z = [g(r, f"d{k}_z") for r in dat]
        aire = [i for i, zz in enumerate(z) if zz > 0.1]
        exy = [math.hypot(g(r, f"d{k}_x") - g(r, f"d{k}_xd"), g(r, f"d{k}_y") - g(r, f"d{k}_yd")) for r in dat]
        ez = [abs(g(r, f"d{k}_z") - g(r, f"d{k}_zd")) for r in dat]
        sel = [i for i in aire if nombre_estado(cab, est[i]) in en_mision]
        recorrido = sum(math.hypot(g(dat[i], f"d{k}_x") - g(dat[i - 1], f"d{k}_x"),
                                   g(dat[i], f"d{k}_y") - g(dat[i - 1], f"d{k}_y")) for i in aire if i > 0)
        cortes, ini_c = [], None
        for i in aire:
            tr = g(dat[i], f"d{k}_tracked")
            if tr < 0.5 and ini_c is None:
                ini_c = i
            elif tr >= 0.5 and ini_c is not None:
                cortes.append(t[i] - t[ini_c])
                ini_c = None
        # despegue: primera muestra con z > 3 cm; deslizamiento = desplazamiento horizontal en el primer segundo
        i_lift = next((i for i, zz in enumerate(z) if zz > 0.03), None)
        desliz = None
        if i_lift is not None:
            x0, y0 = g(dat[max(i_lift - 25, 0)], f"d{k}_x"), g(dat[max(i_lift - 25, 0)], f"d{k}_y")
            fin = [i for i in range(i_lift, len(dat)) if t[i] - t[i_lift] <= 1.5]
            desliz = round(max(math.hypot(g(dat[i], f"d{k}_x") - x0, g(dat[i], f"d{k}_y") - y0) for i in fin), 3)
        m["drones"][k] = {
            "tiempo_en_el_aire_s": round(len(aire) / 50.0, 1),
            "recorrido_horizontal_m": round(recorrido, 2),
            "z_max_m": round(max(z), 3),
            "error_xy_mision_m": estadisticas([exy[i] for i in sel]),
            "error_z_mision_m": estadisticas([ez[i] for i in sel]),
            "cortes_rastreo_en_el_aire": len(cortes),
            "corte_mas_largo_s": round(max(cortes), 2) if cortes else 0.0,
            "deslizamiento_despegue_m": desliz,
            "home_final_xy": [round(g(dat[-1], f"d{k}_x"), 2), round(g(dat[-1], f"d{k}_y"), 2)],
        }
    sep = [(t[i], g(r, "dist_horizontal")) for i, r in enumerate(dat)
           if g(r, "d1_z") > 0.1 and g(r, "d2_z") > 0.1]
    if sep:
        tmin, dmin = min(sep, key=lambda p: p[1])
        m["separacion_minima_m"] = {"valor": round(dmin, 3), "t_s": round(tmin, 2)}
    vis = [g(r, "n_targets_visited") for r in dat]
    m["objetivos_visitados"] = int(max(v for v in vis if not math.isnan(v)))
    m["objetivos_conocidos"] = int(max(v for v in (g(r, "n_targets_known") for r in dat) if not math.isnan(v)))
    visitas = []
    for i in range(1, len(dat)):
        if vis[i] > vis[i - 1]:
            visitas.append(round(t[i], 2))
    m["tiempos_visita_s"] = visitas
    if res:
        objs = []
        for o in res.get("objetivos", []):
            # t de las observaciones: segundos desde que se abrió el registro de vuelo (inicio de MISSION)
            prim = [ob for ob in obs if ob.get("cls") == o["cls"]
                    and math.hypot(ob["xy"][0] - o["x"], ob["xy"][1] - o["y"]) < 0.25]
            t_prim = round(min(ob["t"] for ob in prim), 2) if prim else None
            objs.append({"id": o["id"], "clase": CLASES.get(o["cls"], o["cls"]), "x": o["x"], "y": o["y"],
                         "confianza": o["conf"], "observaciones": o["n"], "dist_tubo_m": o.get("dist_tubo_m"),
                         "primera_obs_s_desde_mission": t_prim})
        m["objetivos"] = objs
        m["observaciones_camara"] = {"total": res.get("n_obs"), "bajo_umbral": res.get("n_bajo_umbral"),
                                     "conteos": res.get("conteos"), "duracion_registro_s": res.get("duracion_s")}
        if obs:
            dts = [b["t"] - a["t"] for a, b in zip(obs, obs[1:]) if b["t"] > a["t"]]
            m["observaciones_camara"]["tasa_obs_hz"] = round(len(obs) / max(obs[-1]["t"] - obs[0]["t"], 1e-6), 2)
            m["observaciones_camara"]["hueco_max_s"] = round(max(dts), 2) if dts else None
    return t, est, m


def sombrear_fases(ax, t, est, cab):
    colores = {"TAKEOFF": "#fff2cc", "HOVER_READY": "#e2f0d9", "MISSION": "#deebf7", "RETURN_HOME": "#fbe5d6",
               "LANDING": "#ededed", "ABORT": "#f8cbad"}
    ini = 0
    for i in range(1, len(t) + 1):
        if i == len(t) or est[i] != est[ini]:
            nombre = nombre_estado(cab, est[ini])
            if nombre in colores:
                ax.axvspan(t[ini], t[i - 1], color=colores[nombre], alpha=0.6, lw=0)
                if t[i - 1] - t[ini] >= 5.0:      # las fases cortas solo llevan color, sin texto encimado
                    ax.text((t[ini] + t[i - 1]) / 2, 1.0, nombre, transform=ax.get_xaxis_transform(), ha="center",
                            va="bottom", fontsize=7)
            ini = i


def figuras(cab, dat, g, t, est, m, reg_cab, salida):
    pista = (reg_cab or {}).get("pista") or {}
    env = (reg_cab or {}).get("envolvente") or {}
    # planta
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.add_patch(plt.Rectangle((-1.5, -1.5), 3, 3, fill=False, ec="black", lw=1.2, label="arena 3 × 3 m"))
    if env.get("x") and env.get("y"):
        ax.add_patch(plt.Rectangle((env["x"][0], env["y"][0]), env["x"][1] - env["x"][0], env["y"][1] - env["y"][0],
                                   fill=False, ec="gray", ls="--", lw=1, label="envolvente de consignas"))
    ax.add_patch(plt.Rectangle((1.2, 1.0), 0.3, 0.5, color="#f4b183", alpha=0.35, lw=0, label="zona sin rastreo"))
    for j, tubo in enumerate(pista.get("tubos") or []):
        ax.plot([p[0] for p in tubo], [p[1] for p in tubo], color="#7f6000", lw=4, alpha=0.45,
                label="tubos" if j == 0 else None)
    if pista.get("vertices"):
        v = pista["vertices"]
        ax.plot([p[0] for p in v], [p[1] for p in v], color="gray", lw=1, ls=":", marker="o", ms=3,
                label="ruta del explorador")
    for k, rol in (("1", "explorador"), ("2", "respondedor")):
        xs = [g(r, f"d{k}_x") for r in dat if g(r, f"d{k}_z") > 0.1]
        ys = [g(r, f"d{k}_y") for r in dat if g(r, f"d{k}_z") > 0.1]
        ax.plot(xs, ys, color=COLOR_DRON[k], lw=1.2, label=f"dron {k} ({rol})")
        hx, hy = g(dat[0], f"d{k}_x"), g(dat[0], f"d{k}_y")
        ax.plot(hx, hy, marker="s", color=COLOR_DRON[k], ms=9, mec="black")
        ax.annotate(f"home {k}", (hx, hy), textcoords="offset points", xytext=(6, -12), fontsize=8)
    for o in m.get("objetivos", []):
        mk = "^" if o["clase"] == "fuego" else "D"
        col = "#ff7f0e" if o["clase"] == "fuego" else "#2ca02c"
        ax.plot(o["x"], o["y"], marker=mk, color=col, ms=10, mec="black", ls="none")
        ax.annotate(f'{o["id"]} {o["clase"]}', (o["x"], o["y"]), textcoords="offset points", xytext=(6, 4), fontsize=8)
    ax.plot([], [], marker="^", color="#ff7f0e", mec="black", ls="none", label="fuego detectado")
    ax.plot([], [], marker="D", color="#2ca02c", mec="black", ls="none", label="toma detectada")
    ax.set_xlim(-1.75, 1.75)
    ax.set_ylim(-1.75, 1.75)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(alpha=0.3)
    ax.set_title(f"Vista en planta · {m.get('fecha', '')}")
    ax.legend(loc="upper left", fontsize=7, bbox_to_anchor=(1.01, 1))
    fig.tight_layout()
    fig.savefig(os.path.join(salida, "fig_planta.png"), dpi=150)
    plt.close(fig)
    # altura
    fig, ax = plt.subplots(figsize=(9, 3.6))
    sombrear_fases(ax, t, est, cab)
    for k in ("1", "2"):
        ax.plot(t, [g(r, f"d{k}_z") for r in dat], color=COLOR_DRON[k], lw=1.2, label=f"dron {k} z")
        ax.plot(t, [g(r, f"d{k}_zd") for r in dat], color=COLOR_DRON[k], lw=0.8, ls="--", label=f"dron {k} z consigna")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("z (m)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, ncol=4, loc="lower center")
    fig.tight_layout()
    fig.savefig(os.path.join(salida, "fig_altura.png"), dpi=150)
    plt.close(fig)
    # separación
    dmin = ((reg_cab or {}).get("mision") or {}).get("d_min_h", 0.9)
    fig, ax = plt.subplots(figsize=(9, 3.2))
    sombrear_fases(ax, t, est, cab)
    ax.plot(t, [g(r, "dist_horizontal") for r in dat], color="black", lw=1.1, label="separación horizontal")
    ax.axhline(dmin, color="red", ls="--", lw=1, label=f"d_min_h = {dmin} m")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("m")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, "fig_separacion.png"), dpi=150)
    plt.close(fig)
    # error de seguimiento
    fig, ax = plt.subplots(figsize=(9, 3.2))
    sombrear_fases(ax, t, est, cab)
    for k in ("1", "2"):
        e = [math.hypot(g(r, f"d{k}_x") - g(r, f"d{k}_xd"), g(r, f"d{k}_y") - g(r, f"d{k}_yd"))
             if g(r, f"d{k}_z") > 0.1 else float("nan") for r in dat]
        ax.plot(t, e, color=COLOR_DRON[k], lw=1, label=f"dron {k}")
    ax.set_xlabel("t (s)")
    ax.set_ylabel("error horizontal (m)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, "fig_error.png"), dpi=150)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("vuelo", help="ruta sin sufijo, p. ej. web/datos/vuelos/2026-11-29/vuelo_022820")
    ap.add_argument("--salida", required=True, help="carpeta donde se escriben metricas.json y las figuras")
    a = ap.parse_args(argv)
    base = a.vuelo[:-len("_simulink.tel.jsonl.gz")] if a.vuelo.endswith(".tel.jsonl.gz") else a.vuelo
    cab, dat, g = leer_caja_negra(base + "_simulink.tel.jsonl.gz")
    reg_cab, obs, res = leer_registro(base + "_simulink.jsonl")
    os.makedirs(a.salida, exist_ok=True)
    t, est, m = analizar(cab, dat, g, reg_cab, obs, res)
    m["vuelo"] = os.path.basename(base)
    figuras(cab, dat, g, t, est, m, reg_cab, a.salida)
    with open(os.path.join(a.salida, "metricas.json"), "w", encoding="utf-8") as fh:
        json.dump(m, fh, ensure_ascii=False, indent=2)
    print(json.dumps(m, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
