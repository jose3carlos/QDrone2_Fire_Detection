"""Arma docs/presentacion_final/presentacion_final.html (presentacion final, en ingles, 15 min).

base.html + font.js + engine.js + slides/*.js + imagenes de IMAGENES (reducidas e incrustadas como data URI).
Las series de YOLO y del vuelo salen de graficas_yolo.py y datos_vuelo.py (corre esos primero si cambian los datos).

Uso (desde la raiz del repo):  python docs/presentacion_final/src/build.py
"""
import base64
import glob
import io
import os

from PIL import Image

SRC = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.abspath(os.path.join(SRC, "..", "..", ".."))
OUT = os.path.join(os.path.dirname(SRC), "presentacion_final.html")

# nombre -> (ruta desde la raiz del repo, ancho maximo en px)
IMAGENES = {
    "ui_pid": ("docs/informe_vuelo_dual_29nov/videos/vuelo_162546_cuadro.jpg", 1024),
    "val_pred": ("vision/runs/ft_negativos_v2_20261122/val_batch0_pred.jpg", 1100),
    "soporte": ("impresion3d/renders/soporte_camara_T_ensamble_iso.png", 520),
    "valvula": ("impresion3d/renders/valvula_ensamble_iso.png", 520),
    "fuegos": ("impresion3d/renders/fuegos_ABC_lado_a_lado_iso.png", 700),
    "planta": ("docs/informe_vuelo_dual_29nov/pid_1625/fig_planta.png", 760),
    "frame_real": ("vision/runs/detector/dron_20261123_200850/t0040.9_20_det.jpg", 640),
}


def leer(p):
    with open(p, encoding="utf-8") as fh:
        return fh.read()


def data_uri(ruta, ancho):
    im = Image.open(os.path.join(RAIZ, ruta)).convert("RGB")
    if im.width > ancho:
        im = im.resize((ancho, round(im.height * ancho / im.width)), Image.LANCZOS)
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=82, optimize=True)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def main():
    base = leer(os.path.join(SRC, "base.html"))
    rutas = sorted(glob.glob(os.path.join(SRC, "slides", "*.js")))
    slides = "\n".join(leer(p) for p in rutas)
    imgs = "const IMG = {\n" + ",\n".join(f'  {k}: "{data_uri(*v)}"' for k, v in IMAGENES.items()) + "\n};\n"
    html = (base.replace("/*__FONT__*/", leer(os.path.join(SRC, "font.js")))
                .replace("/*__ENGINE__*/", leer(os.path.join(SRC, "engine.js")) + "\n" + imgs)
                .replace("/*__SLIDES__*/", slides))
    with open(OUT, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(html)
    n = slides.count("DECK.add(")
    print(f"{OUT}: {len(html) / 1024:.0f} KB, {n} diapositivas")


if __name__ == "__main__":
    main()
