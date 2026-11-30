# -*- coding: utf-8 -*-
"""
Soporte en T de la RealSense (versión 2): reemplazo reforzado de la placa amarilla con la que el
explorador voló el estándar del 29-nov, y que el equipo 1 rompió.

LA PIEZA ORIGINAL (medida en fotos; ver "MEDIR" abajo)
------------------------------------------------------
Placa plana en T de 4.1 mm, impresa con la cara de la cámara sobre la cama:
  - cabeza con 2 orejas: 2 tornillos M3 a las roscas traseras de la D435 (45 mm, hoja de datos de
    Intel, fig. 10-9). La cámara cuelga DEBAJO de la placa con las lentes hacia abajo (nadir);
  - vástago de ~31.4 mm de ancho que termina en una lengüeta redonda con UN perno (M6 o 1/4-20).
    El perno pasa por una barra curva de carbono del chasis;
  - en la cara de arriba, un cajeado de 1.9 mm (piso de 2.2 mm) donde se acuesta la barra. Es una
    ranura recta que cruza la lengüeta de lado a lado (la barra) más un círculo alrededor del perno
    (el ensanche redondo de la barra). El cajeado es lo que impide que la pieza gire.
Se rompió por el piso de 2.2 mm. La grieta es la cuerda recta entre las dos cuñas donde el círculo
del cajeado corta el escalón, y el filo del escalón está emblanquecido por contacto (foto 13).
Causas probables, en orden:
  1. En las fotos la barra mide ~12.4 mm, y su borde del lado de la cámara queda a ~7.8-8.6 mm del
     perno, pero el escalón de la ranura estaba a 6.6 mm. Es decir, la barra se montaba ~1.2 mm
     sobre el escalón. Al apretar la tuerca, el perno jalaba el piso hacia arriba mientras la barra
     lo sostenía en las cuñas: con 1 N·m eso da ~200 MPa en el piso. Fue la precarga, no la
     inercia de la cámara (~38 MPa a 30 g).
  2. Piso de 2.2 mm con esquinas vivas.
  3. PLA: frágil y sensible a la muesca.

QUÉ CAMBIA EN LA VERSIÓN 2 (la interfaz con la cámara y con el chasis es la misma)
  - La ranura se recorre hacia la cámara (de -8.0/+6.6 a -5.6/+9.0 mm del perno; mismo largo de
    14.6, mismo juego), así que la barra ya no se monta en el escalón. Con el juego del perno en su
    agujero y la duda de las fotos, en el peor caso quedan 0.3-0.5 mm de holgura en cada pared y en
    el círculo (R 12.2 sobre el ensanche medido R 11.1). Esto es lo que quita la falla, y se
    comprueba con la probeta antes de imprimir la pieza.
  - El piso pasa de 2.2 a 4.0 mm (DELTA = 1.8): toda la placa pasa de 4.1 a 5.9 mm y la cámara
    queda 1.8 mm más abajo respecto a la barra. Contra la inercia, la sección resiste 3.3 veces más
    (va con t^2). Se engrosó toda la placa, y no con un escalón abajo de la lengüeta, para que siga
    imprimiéndose plana, sin soportes ni puentes.
  - En las orejas hay una caja de Ø7.4 para la cabeza del M3: la cabeza apoya a 4.1 mm de la
    cámara, igual que en la original, así que los tornillos son M3x6 en las 2 variantes.
  - Esquinas redondeadas:
      - r 2.0 donde el círculo corta los bordes de la ranura. Ahí arrancó la grieta, y ahí la
        barra de carbono tiene su propio radio de fresa;
      - r 0.6 en el pie de las paredes del cajeado, en 3 capas de 0.2. Con las holguras, no toca
        la barra;
      - r 4 en la unión cabeza-vástago y r 1.5 entre orejas y cabeza.
  - El agujero del perno es de Ø6.6, así que entra M6 o 1/4-20. Las bocas del lado de la cama
    llevan un chaflán de 0.4 a 45° contra la pata de elefante.
  - PETG en lugar de PLA, por tenacidad, temperatura y fluencia (no por resistencia).
Variante "pose original" (DELTA = 0): la misma geometría corregida, pero con el espesor de 4.1 y
el piso de 2.2 de la original. Deja la cámara exactamente donde estaba. Contra la inercia resiste
lo mismo que la original; sólo sirve si la cámara de la reforzada queda demasiado cerca del piso.

PROBETA (imprimir primero; es la lengüeta con 13 mm de vástago, ~15 min)
  Con la tuerca apretada al par de servicio: (1) la probeta asienta plana sobre la barra, sin
  cabecear; (2) prueba de tinta: pinta con plumón la cara inferior de la barra y el ensanche, monta,
  aprieta, desmonta. Debe haber tinta sólo en el piso del cajeado; nada en el filo del escalón, en
  las cuñas, en la ceja ni en las paredes; (3) al empujar la probeta a los extremos de su juego,
  la barra nunca se sube a una pared. Si falla, mide la barra (ver MEDIR) y regenera.

MARCO (mm):
  - origen en el punto medio de los 2 tornillos de la cámara;
  - +y a lo largo del vástago, hacia el perno;
  - +x hacia el extremo del USB de la cámara;
  - z = 0 en la cara de la cámara (la que va sobre la cama), +z hacia el carbono;
  - u = distancia desde el centro del perno, + hacia la cámara.

Geometría con manifold3d: los redondeos en planta se hacen con offsets de CrossSection, y el pie
del cajeado en rebanadas de 0.1 mm (se imprime a 0.2). La versión editable es este script; no se
escribe STEP.

Ejecutar (venv de CAD):
  & "$env:USERPROFILE\\.venvs\\qdrone2_cad\\Scripts\\python.exe" cad\\soporte_camara_T.py
Escribe stl/ (en orientación de impresión) y renders/_mallas_uso/ (ensamble ilustrativo), e
imprime las comprobaciones.
"""
import math
import os

import manifold3d as mf
import numpy as np
import trimesh

# ============================================================================
# PARÁMETROS
# ============================================================================
# --- Medido en las fotos del 30-nov: 3 análisis independientes, reconciliados. La escala sale de
#     los 45 mm entre tornillos de la cámara, en el plano de la placa (±2.5 %).
#     MEDIR = confirmar con calibrador.
SEP_M3 = 45.0                   # tornillos de la cámara (Intel D435, fig. 10-9). Confirmado; además el ancho
                                # del vástago medido en 12.webp con el calibrador como escala (31.7) cuadra
R_OREJA = 5.0                   # radio de las orejas (medido 4.9 ±0.4)
ANCHO = 31.4                    # ancho del vástago (31.4 ±0.8; 31.7 con la escala del calibrador). No es de ajuste
FLANCO_OFF = 4.0                # distancia del centro del tornillo al flanco de 45° (lo corta; medido 4.1)
Y_PERNO = 50.2                  # de la línea de tornillos al centro del perno (50.2 ±0.4). Mueve la cámara, no el ajuste
T_ORIG, PISO_ORIG = 4.1, 2.2    # espesores de la original (calibrador)
# Barra de carbono (la pieza que se acuesta en el cajeado). Es lo único de ajuste: MEDIR en el dron, a
# 12-15 mm a cada lado del eje del vástago (donde trabajan los tramos rectos de la ranura): del borde del
# agujero de la barra a cada borde de la barra, más el radio del agujero.
BARRA_BORDE_CAM = 7.8           # MEDIR. Del perno al borde de la barra del lado de la cámara (fotos: 7.8-8.6)
BARRA_BORDE_PUNTA = 4.6         # MEDIR. Del perno al borde de la barra del lado de la punta (4.6 ±0.4)
R_ENSANCHE = 11.1               # MEDIR. Radio del ensanche redondo de la barra alrededor del perno (11.1-11.4)
T_CARBONO = 2.0                 # MEDIR. Espesor de la barra. Sólo cambia el largo del perno
D_PERNO = 6.35                  # MEDIR. M6 (~5.9) o 1/4-20 (~6.3); se usa el mayor para la holgura
ENTRECARAS_TUERCA = 10.6        # medido 10.6 ±0.4 (M6 = 10, 7/16" = 11.1); sólo para el ensamble

# --- Diseño
DELTA = 1.8                     # engrosamiento (piso de 2.2 a 4.0). 0 = variante "pose original"
HOLG_BARRA_CAM = 1.2            # holgura de la ranura en el borde de la barra del lado de la cámara
HOLG_BARRA_PUNTA = 1.0          # holgura en el borde del lado de la punta
HOLG_ENSANCHE = 1.1             # holgura radial del círculo sobre el ensanche: cubre el juego del perno en su
                                # agujero (~0.35), la duda de R_ENSANCHE (0.3) y el pie redondeado
R_ESQ_CAJEADO = 2.0             # redondeo donde el círculo corta los bordes de la ranura
R_PIE = 0.6                     # redondeo del pie de las paredes del cajeado (3 capas de 0.2)
R_T = 4.0                       # redondeo cabeza-vástago
R_OREJA_CABEZA = 1.5            # redondeo orejas-cabeza
D_M3 = 3.4                      # paso M3
D_CAJA_M3 = 7.4                 # caja para la cabeza del M3 en la reforzada (ISO 7380-2 Ø6.9 o DIN 912 Ø5.5): la
                                # cabeza apoya a T_ORIG del lado de la cámara y el tornillo es M3x6 en las 2 variantes
D_AG_PERNO = 6.6                # paso del perno: M6 o 1/4-20 (la original: 5.8 con calibrador)
CHAFLAN_CAMA = 0.4              # chaflán a 45° en la boca de los agujeros del lado de la cama (pata de elefante)
CAPA = 0.2
SEG = 128                       # segmentos por círculo

# --- Cálculo
MASA_CAM_G = 75.0               # D435 (hoja de datos)
G_CHOQUE = 30.0                 # aceleración vertical de un aterrizaje duro o un golpe, sólo para comparar
RHO_PETG = 1.27e-3
RESIST_PLA, RESIST_PETG = 50.0, 45.0   # MPa, tracción típica de una pieza impresa en el plano de capa. El PETG no
                                # es más resistente: se usa por tenacidad, por temperatura (Tg ~80 °C contra 55-60
                                # del PLA; la cara trasera de la D435 llega a ~50 °C) y porque fluye menos bajo carga
PAR_PERNO_NM = 1.0              # par sobre el de giro libre de la tuerca con nylon (DIN 985)
K_PAR = 0.2                     # F = T / (K d), tornillo seco

# ============================================================================
# COTAS DERIVADAS
# ============================================================================
U_RANURA_CAM = BARRA_BORDE_CAM + HOLG_BARRA_CAM      # borde de la ranura del lado de la cámara
U_RANURA_PUNTA = -(BARRA_BORDE_PUNTA + HOLG_BARRA_PUNTA)
R_CIRC = R_ENSANCHE + HOLG_ENSANCHE
R_PUNTA = ANCHO / 2                                  # la lengüeta es el remate redondo del vástago
# flanco de la cabeza a 45°, a FLANCO_OFF del tornillo; donde corta el borde del vástago empieza el vástago
PIE_FLANCO = (SEP_M3 / 2 + FLANCO_OFF / math.sqrt(2), FLANCO_OFF / math.sqrt(2))
Y_ESQUINA = PIE_FLANCO[0] + PIE_FLANCO[1] - ANCHO / 2   # 12.4 con los valores medidos (= borde de la cámara)

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
DIR_STL = os.path.join(RAIZ, "stl")
DIR_USO = os.path.join(RAIZ, "renders", "_mallas_uso")
for _d in (DIR_STL, DIR_USO):
    os.makedirs(_d, exist_ok=True)
PREF = "soporte_camara_T_"
RED = mf.JoinType.Round


# ============================================================================
# GEOMETRÍA 2D (CrossSection) Y 3D (Manifold)
# ============================================================================
def poli(pts):
    pts = list(pts)
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return mf.CrossSection([pts if a > 0 else pts[::-1]])


def circ(x, y, r):
    return mf.CrossSection.circle(r, SEG).translate([x, y])


def rect(x0, x1, y0, y1):
    return poli([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def cerrar(cs, r):
    """Redondea las esquinas cóncavas con radio r."""
    return cs.offset(r, RED, circular_segments=SEG).offset(-r, RED, circular_segments=SEG)


def prisma(cs, z0, z1):
    return mf.Manifold.extrude(cs, z1 - z0).translate([0, 0, z0])


def planta():
    """Contorno: orejas + cabeza trapezoidal + vástago + remate redondo, con los redondeos."""
    # flanco a 45° desde la esquina del vástago hasta el punto más cercano al tornillo, a FLANCO_OFF
    # (queda dentro de la oreja: el flanco "corta" la oreja, como en la original)
    pie = PIE_FLANCO
    cabeza = poli([(-ANCHO / 2, Y_ESQUINA), (ANCHO / 2, Y_ESQUINA), pie, (SEP_M3 / 2, 0.0),
                   (-SEP_M3 / 2, 0.0), (-pie[0], pie[1])])
    s = (cabeza + circ(-SEP_M3 / 2, 0, R_OREJA) + circ(SEP_M3 / 2, 0, R_OREJA)
         + rect(-ANCHO / 2, ANCHO / 2, 2.0, Y_PERNO) + circ(0, Y_PERNO, R_PUNTA))
    s1 = cerrar(s, R_OREJA_CABEZA)
    # radio mayor sólo en la unión cabeza-vástago
    zona_t = rect(-ANCHO / 2 - 8, -ANCHO / 2 + 1, Y_ESQUINA - 6, Y_ESQUINA + 8) + \
        rect(ANCHO / 2 - 1, ANCHO / 2 + 8, Y_ESQUINA - 6, Y_ESQUINA + 8)
    return (s1 + (cerrar(s, R_T) ^ zona_t)).simplify(1e-3)   # quita segmentos de 1e-8 que dejan astillas


def planta_cajeado():
    """Ranura de la barra (sale por los dos costados) + círculo del ensanche, con las esquinas
    donde se cortan redondeadas (en la pieza son las cuñas del vástago y de la ceja)."""
    ranura = rect(-ANCHO, ANCHO, Y_PERNO - U_RANURA_CAM, Y_PERNO - U_RANURA_PUNTA)
    return cerrar(ranura + circ(0, Y_PERNO, R_CIRC), R_ESQ_CAJEADO)


def herramienta_cajeado(z_piso, z_tope, paso=CAPA):
    """Sólido que se resta. El pie de las paredes queda redondeado con R_PIE, en rebanadas de una capa
    alineadas con las capas de impresión (z_piso es múltiplo de CAPA)."""
    p = planta_cajeado()
    h = prisma(p, z_piso + R_PIE, z_tope)
    n = int(round(R_PIE / paso))
    for k in range(n):
        dz = (k + 0.5) * paso                     # altura media de la rebanada sobre el piso
        d = R_PIE - math.sqrt(max(R_PIE ** 2 - (R_PIE - dz) ** 2, 0.0))
        h = h + prisma(p.offset(-d, RED, circular_segments=SEG), z_piso + k * paso, z_piso + (k + 1) * paso)
    return h


def hacer_soporte(delta, recorte_y=None):
    t = T_ORIG + delta
    z_piso = PISO_ORIG + delta
    s = prisma(planta(), 0, t)
    s = s - herramienta_cajeado(z_piso, t + 5)
    for (x, y, d) in ((-SEP_M3 / 2, 0, D_M3), (SEP_M3 / 2, 0, D_M3), (0, Y_PERNO, D_AG_PERNO)):
        s = s - prisma(circ(x, y, d / 2), -1, t + 1)
        # chaflán de la boca del lado de la cama: el agujero se abre 45° hacia abajo (se imprime sin soporte)
        c = CHAFLAN_CAMA
        s = s - mf.Manifold.cylinder(2 * c, d / 2 + 2 * c, d / 2, SEG).translate([x, y, -c])
    if t > T_ORIG + 1e-6:
        # caja para la cabeza de los M3: la cabeza apoya a T_ORIG, como en la original (M3x6 en las 2 variantes)
        cajas = circ(-SEP_M3 / 2, 0, D_CAJA_M3 / 2) + circ(SEP_M3 / 2, 0, D_CAJA_M3 / 2)
        s = s - prisma(cajas, T_ORIG, t + 1)
    if recorte_y is not None:   # probeta: sólo la lengüeta y un tramo de vástago
        s = s ^ prisma(rect(-50, 50, recorte_y, 200), -1, t + 1)
    return s.simplify(1e-4), t, z_piso


# --- Ensamble ilustrativo (no se imprime)
def camara():
    """D435: estadio de 90 x 25 en planta (vista desde la cara trasera), 25 de fondo, colgando de z=0."""
    planta_cam = rect(-45 + 12.5, 45 - 12.5, -12.5, 12.5) + circ(-32.5, 0, 12.5) + circ(32.5, 0, 12.5)
    return prisma(planta_cam, -25.05, 0)


def barra(z_piso):
    """Tramo de la barra de carbono: recta, perpendicular al vástago, con su ensanche."""
    b = rect(-40, 40, Y_PERNO - BARRA_BORDE_CAM, Y_PERNO + BARRA_BORDE_PUNTA) + circ(0, Y_PERNO, R_ENSANCHE)
    b = b - circ(0, Y_PERNO, D_PERNO / 2 + 0.1)
    return prisma(b, z_piso, z_piso + T_CARBONO)


def perno(z_piso):
    z_arriba = z_piso + T_CARBONO
    r = ENTRECARAS_TUERCA / math.sqrt(3)
    hexa = poli([(r * math.cos(math.radians(60 * k)), Y_PERNO + r * math.sin(math.radians(60 * k)))
                 for k in range(6)])
    return (prisma(hexa, -4.0, 0.0) + prisma(circ(0, Y_PERNO, D_PERNO / 2), -4.0, z_arriba + 8.0)
            + prisma(hexa, z_arriba, z_arriba + 6.0))


# ============================================================================
# COMPROBACIONES
# ============================================================================
def a_trimesh(m, ruta=None):
    mm = m.to_mesh()
    tm = trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)
    if ruta:
        tm.export(ruta)
    return tm


def imprimibilidad(ruta):
    """Revisa el STL tal como lo lee un laminador (recargado con la fusión de vértices por defecto)."""
    tm = trimesh.load(ruta, force="mesh")
    n = tm.face_normals
    zmin = tm.bounds[0][2]
    en_cama = tm.triangles[:, :, 2].max(axis=1) <= zmin + 0.05
    # voladizo más plano que 45° (los chaflanes de 45° de las bocas de los agujeros no cuentan)
    volado = (n[:, 2] < -math.cos(math.radians(44))) & ~en_cama
    return dict(watertight=bool(tm.is_watertight), cuerpos=len(tm.split(only_watertight=False)),
                volado=float(tm.area_faces[volado].sum()), degeneradas=int((tm.area_faces < 1e-9).sum()))


def esfuerzo(t_piso, u_seccion, ancho_seccion):
    """sigma = M c / I en el piso, en la sección u_seccion, con la cámara en Y=0 (carga vertical)."""
    f = MASA_CAM_G / 1000 * 9.81 * G_CHOQUE
    m = f * (Y_PERNO - u_seccion)
    z = ancho_seccion * t_piso ** 2 / 6
    return f, m, m / z


def piso_minimo(s, t):
    """Material bajo el cajeado: z máximo de la pieza dentro de la planta del cajeado (sin el pie
    redondeado ni el agujero del perno). Debe ser igual a z_piso."""
    zona = planta_cajeado().offset(-(R_PIE + 0.05), RED, circular_segments=SEG) - circ(0, Y_PERNO, D_AG_PERNO / 2 + 0.2)
    z_max = (s ^ prisma(zona ^ planta(), -1, t + 1)).bounding_box()[5]
    return z_max


def subida_pie(hueco):
    """Cuánto sube la barra si su borde queda a `hueco` de la pared, con el pie en rebanadas de CAPA."""
    sube = 0.0
    for k in range(int(round(R_PIE / CAPA))):
        dz = (k + 0.5) * CAPA
        d = R_PIE - math.sqrt(max(R_PIE ** 2 - (R_PIE - dz) ** 2, 0.0))
        if d > hueco:
            sube = (k + 1) * CAPA
    return sube


def main():
    print("=" * 76)
    print("SOPORTE EN T DE LA REALSENSE, versión 2")
    print("=" * 76)
    print(f"Ranura de la barra: u = {U_RANURA_PUNTA:+.1f} a {U_RANURA_CAM:+.1f} mm "
          f"(barra medida {-BARRA_BORDE_PUNTA:+.1f} a {BARRA_BORDE_CAM:+.1f}; original -8.0 a +6.6)")
    print(f"Círculo del ensanche: R {R_CIRC:.2f} (ensanche medido R {R_ENSANCHE}; original R 11.25)")
    juego = (U_RANURA_CAM - U_RANURA_PUNTA) - (BARRA_BORDE_CAM + BARRA_BORDE_PUNTA)
    print(f"Juego de la barra en la ranura: {juego:.1f} mm (la original: 14.6 - 12.4 = 2.2); giro máximo "
          f"sin apriete ~{math.degrees(math.atan(juego / ANCHO)):.1f}°. Para repetir la orientación, empuja "
          "la placa hacia la cámara antes de apretar")

    piezas = {}
    for nombre, delta, recorte in (("reforzado", DELTA, None), ("pose_original", 0.0, None),
                                   ("probeta", DELTA, Y_PERNO - 22.0)):
        s, t, z_piso = hacer_soporte(delta, recorte)
        ruta = os.path.join(DIR_STL, PREF + nombre + ".stl")
        tm = a_trimesh(s, ruta)
        piezas[nombre] = (s, t, z_piso, tm)
        r = imprimibilidad(ruta)
        print(f"\n[{PREF}{nombre}]  espesor {t:.1f} mm, piso {z_piso:.1f} mm, "
              f"caja {np.round(tm.extents, 1).tolist()} mm")
        print(f"  STL recargado: watertight={r['watertight']}, cuerpos={r['cuerpos']}, "
              f"caras degeneradas={r['degeneradas']}, voladizo de más de 45° = {r['volado']:.2f} mm²")
        print(f"  masa PETG maciza (relleno al 100 %): {tm.volume * RHO_PETG:.1f} g")
        if recorte is None:
            print(f"  piso mínimo bajo el cajeado: {piso_minimo(s, t):.2f} mm")
        assert r["watertight"] and r["cuerpos"] == 1 and r["volado"] < 1e-6 and r["degeneradas"] == 0

    # Holguras en el peor caso: placa corrida dentro del juego del perno y medida de la foto en su
    # extremo. El pie redondeado no debe tocar la barra.
    juego_perno = (D_AG_PERNO - 0.1 - 5.85) / 2           # agujero impreso ~0.1 chico, M6 de 5.85
    print(f"\nHolguras en el peor caso (juego del perno {juego_perno:.2f}; duda de las fotos: 0.4 en la barra, "
          "0.3 en el ensanche):")
    for nombre, holg, duda in (("ranura, lado cámara", HOLG_BARRA_CAM, 0.4),
                               ("ranura, lado punta", HOLG_BARRA_PUNTA, 0.4),
                               ("círculo del ensanche", HOLG_ENSANCHE, 0.3)):
        h = holg - juego_perno - duda
        print(f"  {nombre:22s} nominal {holg:.2f}, peor caso {h:+.2f} mm -> la barra sube "
              f"{subida_pie(h):.1f} mm en el pie" + ("   << REVISAR CON LA PROBETA" if h < 0 else ""))

    # Resistencia, caso 1: inercia de la cámara (aterrizaje duro). Sección débil: el piso en el borde de
    # la ranura del lado de la cámara, que cruza todo el ancho.
    print(f"\nCaso 1, inercia: cámara de {MASA_CAM_G:.0f} g a {G_CHOQUE:.0f} g, piso en el borde de la ranura:")
    for etiqueta, t_piso, u, resist in (("original PLA 2.2 mm, escalón a +6.6", PISO_ORIG, 6.6, RESIST_PLA),
                                        ("v2 pose original PETG 2.2 mm", PISO_ORIG, U_RANURA_CAM, RESIST_PETG),
                                        ("v2 reforzada PETG 4.0 mm", PISO_ORIG + DELTA, U_RANURA_CAM,
                                         RESIST_PETG)):
        f, m, sig = esfuerzo(t_piso, u, ANCHO)
        print(f"  {etiqueta:38s} sigma {sig:5.1f} MPa -> cede a ~{G_CHOQUE * resist / sig:4.0f} g "
              "(sin contar la muesca)")
    # Caso 2: precarga de la tuerca con la barra apoyada en las cuñas del escalón. Es lo que rompió la
    # original: la grieta es la cuerda entre las 2 cuñas y hay emblanquecimiento en el filo del escalón.
    p = PAR_PERNO_NM * 1000 / (K_PAR * 6.0)
    print(f"\nCaso 2, precarga: tuerca a {PAR_PERNO_NM} N·m (~{p:.0f} N) con la barra apoyada en el escalón:")
    for etiqueta, t_piso, u_esc, r_c in (("original 2.2 mm (barra 1.2 mm sobre el escalón)", PISO_ORIG, 6.6, 11.25),
                                         ("v2 reforzada 4.0 mm, SI la barra tocara", PISO_ORIG + DELTA,
                                          U_RANURA_CAM, R_CIRC)):
        cuerda = 2 * math.sqrt(max(r_c ** 2 - u_esc ** 2, 1.0))
        brazo = u_esc - 3.0                              # de la orilla de la cabeza del perno al escalón
        sig = 6 * p * brazo / (cuerda * t_piso ** 2)
        print(f"  {etiqueta:48s} sigma ~{sig:4.0f} MPa")
    print("  -> el piso grueso solo no basta: la falla se quita porque la barra ya no toca el escalón. Eso se "
          "comprueba con la probeta (prueba de tinta)")

    print("\nTornillería:")
    for nombre in ("reforzado", "pose_original"):
        t, z_piso = piezas[nombre][1], piezas[nombre][2]
        apoyo = min(t, T_ORIG)                           # la reforzada lleva caja: la cabeza apoya a T_ORIG
        print(f"  {nombre}: cámara con 2 M3x6 sin rondana -> {6 - apoyo:.1f} mm dentro de la cámara "
              f"(Intel: máximo 3; un M3x8 entraría {8 - apoyo:.1f}). Par ~0.15 N·m")
        for rosca, h_tuerca, paso in (("M6 + tuerca DIN 985", 6.0, 1.0), ("1/4-20 + tuerca con nylon", 8.3, 1.27)):
            pila = z_piso + T_CARBONO + 1.6 + 1.6 + h_tuerca + 2 * paso
            print(f"  {nombre}: {rosca}: perno de >= {pila:.1f} mm bajo la cabeza")
    print("  Rondana DIN 9021 6.4x18 bajo la cabeza (del lado de la cámara, sobre el PETG) y DIN 125 sobre el carbono.")
    print(f"  Par: el de giro libre de la tuerca con nylon + {PAR_PERNO_NM} N·m como máximo. Reapretar después "
          "del primer vuelo.")

    # Ensamble ilustrativo (marco de la pieza) e interferencias
    s, t, z_piso, _ = piezas["reforzado"]
    a_trimesh(s, os.path.join(DIR_USO, PREF + "uso.stl"))
    a_trimesh(camara(), os.path.join(DIR_USO, PREF + "camara.stl"))
    a_trimesh(barra(z_piso), os.path.join(DIR_USO, PREF + "barra.stl"))
    a_trimesh(perno(z_piso), os.path.join(DIR_USO, PREF + "perno.stl"))
    print("\nEnsamble (reforzado):")
    for nombre, otra in (("cámara", camara()), ("barra", barra(z_piso))):
        print(f"  interferencia soporte-{nombre}: {(s ^ otra).volume():.4f} mm³")
    print(f"  la cámara queda {DELTA:.1f} mm más abajo que con la original, respecto a la barra. Si h es la "
          "distancia de la cara inferior de la barra al piso (dron apoyado), la cara de las lentes queda a "
          f"h - {PISO_ORIG + DELTA + 25.05:.1f} mm del piso (la original: h - {PISO_ORIG + 25.05:.1f})")
    print("\nListo: stl/ y renders/_mallas_uso/.")


if __name__ == "__main__":
    main()
