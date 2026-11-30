"""Arma docs/presentacion_equipo/presentacion.html a partir de src/ (base.html + font.js + engine.js + slides/*.js).

Uso (desde la raiz del repo):  python docs/presentacion_equipo/src/build.py
"""
import glob
import os

SRC = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(SRC), "presentacion.html")


def leer(p):
    with open(p, encoding="utf-8") as fh:
        return fh.read()


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--solo", nargs="*", default=None, help="solo los archivos de slides/ que empiezan con estos prefijos")
    ap.add_argument("--salida", default=OUT)
    a = ap.parse_args()
    salida = a.salida
    base = leer(os.path.join(SRC, "base.html"))
    rutas = sorted(glob.glob(os.path.join(SRC, "slides", "*.js")))
    if a.solo:
        rutas = [p for p in rutas if any(os.path.basename(p).startswith(s) for s in a.solo)]
    slides = "\n".join(leer(p) for p in rutas)
    html = (base.replace("/*__FONT__*/", leer(os.path.join(SRC, "font.js")))
                .replace("/*__ENGINE__*/", leer(os.path.join(SRC, "engine.js")))
                .replace("/*__SLIDES__*/", slides))
    with open(salida, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(html)
    print(f"{salida}:{len(html) / 1024:.0f} KB, {slides.count('DECK.add(')} diapositivas")


if __name__ == "__main__":
    main()
