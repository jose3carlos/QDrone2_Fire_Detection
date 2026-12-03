"""Graficas del entrenamiento de YOLO11n (etapa 1: 80 epocas sintetico; etapa 2: 25 epocas de afinado con negativos).

Lee vision/runs/*/results.csv y escribe:
  docs/presentacion_final/graficas/yolo_*.png   (fondo claro, para el reporte)
  docs/presentacion_final/src/slides/02_datos_yolo.js  (series compactas para las graficas animadas del mazo)

Uso (desde la raiz del repo):  python docs/presentacion_final/src/graficas_yolo.py
"""
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(AQUI, "..", "..", ".."))
RUNS = os.path.join(RAIZ, "vision", "runs")
SALIDA = os.path.join(AQUI, "..", "graficas")
E1, E2 = "yolo11n_20261122_0545", "ft_negativos_v2_20261122"

S1, S2 = "#257de0", "#f47230"          # series 1 / 2 (paleta validada, modo claro)
TXT, TXT2, GRID, BASE = "#191919", "#666666", "#e6e6e6", "#c2c2c2"


def leer(run):
    with open(os.path.join(RUNS, run, "results.csv"), encoding="utf-8") as fh:
        filas = list(csv.DictReader(fh))
    return [{k.strip(): float(v) for k, v in f.items()} for f in filas]


def main():
    a, b = leer(E1), leer(E2)
    n1 = len(a)
    filas = a + b
    ep = list(range(1, len(filas) + 1))
    col = lambda k: [f[k] for f in filas]  # noqa: E731
    os.makedirs(SALIDA, exist_ok=True)

    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": BASE, "axes.labelcolor": TXT2,
        "xtick.color": TXT2, "ytick.color": TXT2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .8,
        "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2, "figure.dpi": 150,
    })

    def etapa(ax, abajo=False):
        ax.axvline(n1 + .5, color=BASE, lw=1, ls="--")
        y0, y1 = ax.get_ylim()
        ax.text(n1 + 1.5, y0 + .02 * (y1 - y0) if abajo else y1, "fine-tune\n+ negatives",
                va="bottom" if abajo else "top", ha="left", color=TXT2, fontsize=8)

    def rotulo(ax, x, y, s, c, dy=0):
        ax.annotate(s, (x, y), xytext=(4, dy), textcoords="offset points", va="center", fontsize=9, color=TXT)
        ax.plot([x], [y], "o", color=c, ms=4)

    # 1) perdidas: tres paneles chicos, train vs val
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.6), sharex=True)
    for ax, k, nom in zip(axs, ["box", "cls", "dfl"], ["Box loss", "Class loss", "DFL loss"]):
        tr, va = col(f"train/{k}_loss"), col(f"val/{k}_loss")
        ax.plot(ep, tr, color=S1, label="train")
        ax.plot(ep, va, color=S2, label="validation")
        ax.set_title(nom, loc="left", color=TXT, fontsize=11)
        ax.set_xlabel("epoch")
        etapa(ax)
        sep = 6 if abs(tr[-1] - va[-1]) < .06 * (max(tr + va) - min(tr + va)) else 0
        rotulo(ax, ep[-1], tr[-1], "train", S1, sep)
        rotulo(ax, ep[-1], va[-1], "val", S2, -sep)
        if k == "box":
            ax.annotate("mosaic aug. off\n(last 5 epochs)", (n1 - 4, tr[n1 - 5]), xytext=(-70, 28),
                        textcoords="offset points", fontsize=8, color=TXT2, arrowprops=dict(arrowstyle="-", color=BASE))
        ax.set_xlim(0, len(ep) + 14)
    axs[0].legend(frameon=False, loc="upper center")
    fig.suptitle("YOLO11n training losses — 80 epochs synthetic (10k Blender images) + 25 epochs fine-tune with negatives",
                 x=.01, ha="left", color=TXT, fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(SALIDA, "yolo_losses.png"))
    plt.close(fig)

    # 2) metricas: mAP y P/R en dos paneles
    fig, axs = plt.subplots(1, 2, figsize=(12, 3.8), sharex=True)
    for ax, pares, tit in [
        (axs[0], [("metrics/mAP50(B)", "mAP50", S1), ("metrics/mAP50-95(B)", "mAP50-95", S2)], "Validation mAP"),
        (axs[1], [("metrics/precision(B)", "precision", S1), ("metrics/recall(B)", "recall", S2)], "Validation precision / recall"),
    ]:
        for k, nom, c in pares:
            v = col(k)
            ax.plot(ep, v, color=c, label=nom)
            rotulo(ax, ep[-1], v[-1], f"{nom} {v[-1]:.3f}", c)
        ax.set_title(tit, loc="left", color=TXT, fontsize=11)
        ax.set_xlabel("epoch")
        ax.set_ylim(.74 if "mAP" in tit else .88, 1.0)
        ax.set_xlim(0, len(ep) + 30)
        etapa(ax, abajo=True)
        ax.legend(frameon=False, loc="lower center")
    axs[0].text(n1 + 1.5, .865, "validation set grows\n(+COCO, +webcam)", fontsize=8, color=TXT2)
    fig.suptitle("YOLO11n validation metrics per epoch (2 classes: fire, tap)", x=.01, ha="left", color=TXT, fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(SALIDA, "yolo_metrics.png"))
    plt.close(fig)

    # 3) learning rate (un solo grupo de parametros: pesos, pg0)
    lr = col("lr/pg0")
    fig, ax = plt.subplots(figsize=(12, 3.6))
    ax.plot(ep, lr, color=S1)
    ax.set_title("Learning rate per epoch (weights group)", loc="left", color=TXT, fontsize=11)
    ax.set_xlabel("epoch"); ax.set_ylabel("learning rate")
    ipk = max(range(n1), key=lambda i: lr[i])
    rotulo(ax, ep[ipk], lr[ipk], f"peak {lr[ipk]:.4f} after 3-epoch warm-up", S1)
    ax.annotate(f"{lr[n1 - 1]:.5f} at epoch {n1} (linear decay to lrf = 0.01)", (n1, lr[n1 - 1]), xytext=(-12, -2),
                textcoords="offset points", ha="right", va="center", fontsize=9, color=TXT)
    ax.plot([n1], [lr[n1 - 1]], "o", color=S1, ms=4)
    ax.annotate(f"fine-tune: SGD, lr0 = 0.002, 1 warm-up epoch -> {lr[-1]:.1e}", (n1 + 1, lr[n1]), xytext=(-30, 26),
                textcoords="offset points", ha="left", fontsize=9, color=TXT, arrowprops=dict(arrowstyle="-", color=BASE))
    ax.plot([n1 + 1], [lr[n1]], "o", color=S1, ms=4)
    etapa(ax)
    ax.set_xlim(0, len(ep) + 14)
    fig.tight_layout()
    fig.savefig(os.path.join(SALIDA, "yolo_learning_rate.png"))
    plt.close(fig)

    # datos para el mazo (redondeados)
    r = lambda v, d=4: [round(x, d) for x in v]  # noqa: E731
    datos = {
        "n1": n1, "n": len(ep),
        "box_tr": r(col("train/box_loss")), "box_va": r(col("val/box_loss")),
        "cls_tr": r(col("train/cls_loss")), "cls_va": r(col("val/cls_loss")),
        "map50": r(col("metrics/mAP50(B)")), "map5095": r(col("metrics/mAP50-95(B)")),
        "p": r(col("metrics/precision(B)")), "rc": r(col("metrics/recall(B)")),
        "lr": r(lr, 6),
        "min1": round(a[-1]["time"] / 60, 1), "min2": round(b[-1]["time"] / 60, 1),
    }
    js = "// Generado por graficas_yolo.py desde vision/runs/*/results.csv. No editar a mano.\nconst YOLO = " + json.dumps(datos, separators=(",", ":")) + ";\n"
    with open(os.path.join(AQUI, "slides", "02_datos_yolo.js"), "w", encoding="utf-8", newline="\n") as fh:
        fh.write(js)
    print("ok", len(ep), "epocas;", datos["min1"], "+", datos["min2"], "min")


if __name__ == "__main__":
    main()
