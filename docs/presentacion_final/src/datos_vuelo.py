"""Exporta la repeticion del vuelo dual del 29-nov-2026 16:25:46 (PID) para la diapositiva animada.

Lee la caja negra (telemetria a 50 Hz) y el registro de la camara de web/datos/vuelos/2026-11-29/ y escribe
docs/presentacion_final/src/slides/03_datos_vuelo.js con:
  tel: filas a 10 Hz [t, estado, x1, y1, z1, x2, y2, z2, objetivos_conocidos, visitados, dist_h]
  obs: detecciones aceptadas [t, clase, x, y] (t en el reloj de la telemetria)
  obj: objetivos finales [id, clase, x, y, n_observaciones]
  pista: vertices de la N y tubos

Uso (desde la raiz del repo):  python docs/presentacion_final/src/datos_vuelo.py
"""
import gzip
import json
import math
import os

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
BASE = os.path.join(RAIZ, "web", "datos", "vuelos", "2026-11-29", "vuelo_162546_simulink")
HZ = 10


def main():
    cab, filas = None, []
    with gzip.open(BASE + ".tel.jsonl.gz", "rt", encoding="utf-8") as fh:
        for ln in fh:
            r = json.loads(ln)
            if cab is None and "campos" in r:
                cab = r
            elif "y" in r:
                filas.append(r)
    nom = cab["campos"]["nombres"]
    ix = {n: i for i, n in enumerate(nom)}

    def g(r, n):
        v = r["y"][ix[n]]
        return float("nan") if v is None else float(v)

    tel, sig = [], -1e9
    for r in filas:
        if r["t"] < sig:
            continue
        sig = r["t"] + 1.0 / HZ
        fila = [r["t"], g(r, "mission_state")] + [g(r, f"d{d}_{c}") for d in (1, 2) for c in "xyz"] + \
               [g(r, "n_targets_known"), g(r, "n_targets_visited"), g(r, "dist_horizontal")]
        tel.append([None if isinstance(v, float) and math.isnan(v) else round(v, 3) for v in fila])

    reg = [json.loads(ln) for ln in open(BASE + ".jsonl", encoding="utf-8")]
    rcab = next(r for r in reg if r.get("tipo") == "cabecera")
    dt = rcab["t0"] - cab["t0"]
    obs = [[round(r["t"] + dt, 2), r["cls"], round(r["xy"][0], 3), round(r["xy"][1], 3)]
           for r in reg if r.get("tipo") == "obs" and r.get("motivo") is None]
    res = next(r for r in reg if r.get("tipo") == "resumen")
    obj = [[o["id"], o["cls"], o["x"], o["y"], o["n"]] for o in res["objetivos"]]
    datos = {"fecha": cab.get("fecha"), "hz": HZ, "tel": tel, "obs": obs, "obj": obj,
             "pista": rcab["pista"], "env": rcab.get("envolvente")}
    js = ("// Generado por datos_vuelo.py desde web/datos/vuelos/2026-11-29/vuelo_162546 (caja negra). No editar a mano.\n"
          "const VUELO = " + json.dumps(datos, separators=(",", ":")) + ";\n")
    with open(os.path.join(AQUI, "slides", "03_datos_vuelo.js"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(js)
    print(len(tel), "filas", len(obs), "obs", len(obj), "objetivos", f"{len(js) / 1024:.0f} KB", "t:", tel[0][0], "->", tel[-1][0])


if __name__ == "__main__":
    main()
