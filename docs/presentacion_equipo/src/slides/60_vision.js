// 60 Visión: de FOMO a YOLO11n, dataset sintético, YOLO11n, entrenamiento, dónde corre, geolocalización,
// filtros + agrupamiento y resultados. Datos: investigacion/vision.md y critico.md (11), verificados en el repo.
(() => {
  const SEC = 'Visión';
  const C_F = COL.naranja, C_T = COL.azul;           // cajas: fuego = naranja, toma = azul
  const rnd = (a, b = 0) => { const x = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return x - Math.floor(x); };
  const fase = (st, a, d) => ease.out((st - a) / d);  // 0..1 entre a y a + d segundos

  // ------------------------------------------------------------------ dibujos propios
  function tag(px, s, x, y, c, fg = COL.negro) {      // etiqueta pegada arriba de una caja
    const w = px.textW(s); px.rect(x, y - 9, w + 4, 9, c); px.text(s, x + 2, y - 8, fg);
  }
  function caja(px, x, y, w, h, c, s) { px.box(x, y, w, h, c); if (s) tag(px, s, x, y, c); }
  function fuegoTop(px, x, y, r = 4, gris = false) { // pieza de fuego impresa, vista desde arriba
    px.circle(x, y, r, gris ? COL.gris : COL.rojo, true);
    px.circle(x, y, Math.max(1, r - 2), gris ? COL.tinta : COL.amarillo, true);
  }
  function tomaTop(px, x, y, k = 1, gris = false) {  // válvula abrazada a un tubo horizontal, vista desde arriba
    const c = gris ? COL.gris : COL.rojo, v = gris ? COL.tinta : COL.cafeC;
    if (k < 0.8) { px.rect(x - 1, y - 2, 4, 5, c); px.rect(x, y - 4, 2, 2, v); return; }
    px.rect(x - 2, y - 4, 6, 9, c); px.rect(x - 1, y - 6, 4, 2, v); px.rect(x - 3, y - 7, 8, 1, c);
  }
  const cajaFuego = (x, y, r = 4) => [x - r - 1, y - r - 1, 2 * r + 3, 2 * r + 3];
  const cajaToma = (x, y, k = 1) => k < 0.8 ? [x - 2, y - 5, 6, 9] : [x - 4, y - 8, 10, 14];
  function fuegoLado(px, x, y) {                      // pieza de fuego de lado (base roja + flama amarilla)
    px.rect(x - 6, y - 3, 13, 4, COL.rojo); px.rect(x - 5, y - 4, 11, 1, COL.rojo);
    const w = [9, 7, 7, 5, 3, 1];
    w.forEach((ww, i) => px.rect(x - Math.floor(ww / 2), y - 5 - i, ww, 1, COL.amarillo));
  }
  function tomaLado(px, x, y) {                       // válvula sobre el tubo, de lado
    px.rect(x - 10, y - 3, 21, 4, COL.tinta); px.rect(x - 10, y, 21, 1, COL.tubo);
    px.rect(x - 3, y - 6, 7, 8, COL.rojo); px.rect(x, y - 9, 1, 3, COL.gris); px.rect(x - 3, y - 10, 7, 1, COL.rojo);
  }
  function tuboCorte(px, x, y) {                      // tubo visto de frente (corte) con su válvula
    px.circle(x, y - 2, 2, COL.tinta, true);
    px.rect(x - 4, y - 6, 9, 3, COL.rojo); px.rect(x - 4, y - 6, 2, 6, COL.rojo); px.rect(x + 3, y - 6, 2, 6, COL.rojo);
    px.rect(x, y - 9, 1, 3, COL.gris); px.rect(x - 2, y - 10, 5, 1, COL.rojo);
  }
  function fotoColor(px, x, y, w, h) {                // imagen cenital de la cámara: tapete, tubo, fuego y toma
    px.rect(x, y, w, h, COL.tuboO);
    for (let i = 1; i < 4; i++) px.rect(x + Math.round(i * w / 4), y, 1, h, COL.grisO);
    for (let i = 1; i < 3; i++) px.rect(x, y + Math.round(i * h / 3), w, 1, COL.grisO);
    const py = Math.round(y + h * 0.62);
    px.rect(x, py - 1, w, 3, COL.tinta); px.rect(x, py + 2, w, 1, COL.tubo);
    const f = [Math.round(x + w * 0.3), Math.round(y + h * 0.3)], tm = [Math.round(x + w * 0.7), py];
    fuegoTop(px, f[0], f[1], 4); tomaTop(px, tm[0], tm[1]);
    return { f, t: tm };
  }
  function fotoGris(px, x, y, s, b) {                 // la misma escena como la veía FOMO: 180x180 en gris (bloques)
    const n = Math.floor(s / b);
    for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
      const u = (i + .5) / n, v = (j + .5) / n; let c = COL.tuboO;
      if ((u * 4) % 1 < 0.07 || (v * 3) % 1 < 0.07) c = COL.grisO;
      if (Math.abs(v - .62) < .045) c = COL.tinta;
      const d = Math.hypot(u - .3, v - .3);
      if (d < .08) c = d < .04 ? COL.tinta : COL.gris;
      if (Math.abs(u - .7) < .045 && Math.abs(v - .6) < .09) c = COL.gris;
      px.rect(x + i * b, y + j * b, b, b, c);
    }
  }
  function cono(px, x0, y0, xa, xb, yb, c = 'rgba(255,224,102,0.08)') { // triángulo relleno (luz de la cámara)
    for (let y = Math.ceil(y0); y <= yb; y++) {
      const k = (y - y0) / Math.max(1, yb - y0);
      const a = lerp(x0, xa, k), b = lerp(x0, xb, k);
      px.rect(Math.min(a, b), y, Math.abs(b - a) + 1, 1, c);
    }
  }
  function bandera(px, x, y, c, s) {                  // objetivo confirmado
    px.rect(x, y - 12, 1, 12, COL.tinta);
    const w = px.textW(s) + 4; px.rect(x + 1, y - 12, w, 9, c); px.text(s, x + 3, y - 11, COL.negro);
  }
  function candado(px, x, y, c = COL.ambar) {
    px.box(x + 1, y, 5, 4, c); px.rect(x, y + 3, 7, 5, c); px.dot(x + 3, y + 5, COL.negro);
  }
  function estrella(px, x, y, c) {
    px.rect(x - 1, y - 3, 3, 7, c); px.rect(x - 3, y - 1, 7, 3, c); px.dot(x, y, COL.tinta);
  }

  // ================================================================== 1. FOMO -> YOLO11n
  DECK.add({
    seccion: SEC, titulo: 'De FOMO a YOLO11n: de 1 clase a 2', layout: 'split', pasos: 3,
    puntos: [
      'Antes (19-nov) el repo usaba <b>FOMO</b> de Edge Impulse: ve la imagen en 180×180, en gris, y conoce <b>una sola clase</b>: fuego.',
      [1, 'El reto pide también <b>tomas clandestinas</b> (una válvula abrazada al tubo). Para FOMO esa clase no existe.'],
      [2, 'Desde el 22-nov: <b>YOLO11n</b> con 2 clases, <code>0 = fuego</code> y <code>1 = toma</code>, entrenado dentro del repo (<code>vision/</code>).'],
      [3, 'FOMO se queda solo de <b>respaldo</b>: si YOLO no carga, la estación lo usa y avisa «respaldo, solo fuego».'],
    ],
    leyendas: [
      'FOMO, el detector viejo: 180×180 en gris y solo conoce el fuego',
      'La toma pasa invisible: FOMO no tiene esa clase',
      'YOLO11n ve la imagen a color y marca fuego (0) y toma (1)',
      'FOMO se guarda en el cajón: es el respaldo si YOLO no carga',
    ],
    notas: '<p>Antes del sistema dual, el repo solo detectaba fuego con un modelo FOMO de Edge Impulse, muy pequeño: ve la imagen reducida a 180×180 y en escala de grises, y tiene una sola clase. El reto de Pemex pide además encontrar tomas clandestinas, que en la pista son válvulas impresas abrazadas al tubo. Por eso se cambió a YOLO11n con dos clases: 0 es fuego y 1 es toma. Ese detector se entrenó por completo en este proyecto, en la carpeta vision/; no viene del código base del curso, que es de control y misión. FOMO no se borró: si el modelo YOLO no se puede cargar, la estación cae sola a FOMO y lo dice («respaldo, solo fuego»).</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // panel izquierdo: FOMO
      px.panel(4, 4, 116, 106);
      px.text('ANTES (19-NOV)', 62, 9, COL.gris, 1, 'center');
      const gx = 32, gy = 20, gs = 60;
      fotoGris(px, gx, gy, gs, 3);
      const fx = gx + .3 * gs, fy = gy + .3 * gs, tx = gx + .7 * gs, ty = gy + .6 * gs;
      const pul = paso === 0 ? 1 + Math.round(Math.sin(t * 5)) : 1;
      caja(px, fx - 6 - pul, fy - 6 - pul, 13 + 2 * pul, 13 + 2 * pul, COL.tinta, 'FIRE');
      px.text('FOMO 180X180 GRIS', 62, 86, COL.gris, 1, 'center');
      px.text('1 CLASE: FIRE', 62, 97, COL.tinta, 1, 'center');
      if (paso >= 1) {
        const k = paso > 1 ? 1 : fase(st, 0, .5);
        if (Math.sin(t * 6) > -0.6 || paso > 1) px.label('?', tx, ty - 18, COL.rojo, COL.negro, 'center');
        px.box(tx - 5, ty - 9, 11, 17, COL.rojo);
        if (k > .5) px.label('NO LA CONOCE', 62, 70, COL.rojo, COL.negro, 'center');
      }
      // flecha de mejora
      if (paso >= 2) {
        const k = paso > 2 ? 1 : fase(st, 0, .6);
        px.arrow(121, 52, 121 + 13 * k, 52, COL.ambar);
        for (let i = 0; i < 4; i++) if (Math.sin(t * 7 + i * 1.7) > 0.2) px.dot(124 + i * 3, 46 + (i % 2) * 12, COL.amarillo);
      }
      // panel derecho: YOLO11n
      if (paso < 2) {
        px.box(136, 4, 116, 106, COL.rejilla);
        px.text('???', 194, 52, COL.grisO, 1, 'center');
      } else {
        px.panel(136, 4, 116, 106);
        px.text('AHORA (22-NOV)', 194, 9, COL.teal, 1, 'center');
        const p = fotoColor(px, 154, 20, 80, 60);
        const k = paso > 2 ? 1 : fase(st, .4, .5), k2 = paso > 2 ? 1 : fase(st, .8, .5);
        if (k > 0) { const b = cajaFuego(p.f[0], p.f[1]); const g = Math.round((1 - k) * 6); caja(px, b[0] - g, b[1] - g, b[2] + 2 * g, b[3] + 2 * g, C_F, k > .9 ? '0 FUEGO' : ''); }
        if (k2 > 0) { const b = cajaToma(p.t[0], p.t[1]); const g = Math.round((1 - k2) * 6); caja(px, b[0] - g, b[1] - g, b[2] + 2 * g, b[3] + 2 * g, C_T, k2 > .9 ? '1 TOMA' : ''); }
        px.text('YOLO11N 640X480', 194, 86, COL.gris, 1, 'center');
        px.text('2 CLASES', 194, 97, COL.tinta, 1, 'center');
      }
      // cajón del respaldo
      if (paso >= 3) {
        const k = fase(st, 0, .9);
        px.panel(8, 118, 108, 22, COL.cafe, COL.cafeC);
        px.rect(52, 133, 16, 2, COL.cafeC);
        const cy = lerp(84, 121, k);
        px.panel(46, cy, 30, 10, COL.grisO, COL.gris); px.text('FOMO', 61, cy + 2, COL.tinta, 1, 'center');
        px.rect(8, 118, 108, 1, COL.cafeC);
        px.text('RESPALDO', 62, 134, COL.ambar, 1, 'center');
        if (k > .8) {
          px.text('SI YOLO NO CARGA', 124, 120, COL.gris);
          px.text('AVISA: SOLO FUEGO', 124, 131, COL.rojo);
        }
      }
    },
  });

  // ================================================================== 2. Dataset sintético en Blender
  function genEscena(px, seed) {
    const R = i => rnd(seed + 1.37, i);
    const tile = [1 / 4, 1 / 3, 1 / 2][Math.floor(R(1) * 3)];
    const tubo = [[0, .62 + R(2) * .22], [.28 + R(6) * .1, .14 + R(3) * .2], [.6 + R(7) * .1, .7 + R(4) * .2], [1, .12 + R(5) * .25]];
    const vacia = seed > 1 && R(20) < 0.2;
    const fuegos = [], tomas = [];
    if (!vacia) {
      const nf = 1 + Math.floor(R(8) * 2), nt = 1 + Math.floor(R(9) * 2);
      for (let i = 0; i < nf; i++) {
        const p = px.along(tubo, .12 + .76 * R(30 + i)); const off = (R(40 + i) < .5 ? -1 : 1) * (.09 + .06 * R(50 + i));
        fuegos.push([clamp(p[0] + off * .4, .08, .92), clamp(p[1] + off, .1, .9)]);
      }
      for (let i = 0; i < nt; i++) tomas.push(px.along(tubo, .1 + .8 * ((R(60 + i) + i * .5) % 1)));
    }
    const dis = [];
    const tipos = ['planta', 'carrito', 'cinta', 'planta', 'carrito'];
    for (let i = 0; i < 2; i++) dis.push({ tipo: tipos[Math.floor(R(70 + i) * 5)], u: .1 + .8 * R(80 + i), v: .1 + .8 * R(90 + i) });
    const calco = { u: .12 + .76 * R(100), v: .12 + .76 * R(101) };
    const luz = R(110) < .35 ? 'rgba(255,179,71,0.12)' : R(110) < .7 ? 'rgba(91,140,255,0.12)' : null;
    return { tile, tubo, fuegos, tomas, dis, calco, luz, vacia, seed };
  }
  function dibujaEscena(px, E, x, y, w, h, L, t, conCajas) {
    const k = h / 88, X = u => x + u * w, Y = v => y + v * h;
    if (L > 0) {
      px.rect(x, y, w, h, COL.tuboO);
      const st = E.tile * w;
      for (let gx = x + st; gx < x + w - 1; gx += st) px.rect(gx, y, 1, h, COL.grisO);
      for (let gy = y + st; gy < y + h - 1; gy += st) px.rect(x, gy, w, 1, COL.grisO);
    }
    if (L > 1) {
      const P = E.tubo.map(p => [X(p[0]), Y(p[1])]);
      px.poly(P, COL.tinta); px.poly(P.map(p => [p[0], p[1] + 1]), COL.tinta);
      if (k > .7) px.poly(P.map(p => [p[0], p[1] + 2]), COL.tubo);
    }
    if (L > 4) for (const d of E.dis) {
      const dx = X(d.u), dy = Y(d.v);
      if (d.tipo === 'planta') { const r = k > .7 ? 3 : 2; px.circle(dx, dy, r, COL.verdeO, true); px.dot(dx - 1, dy - 1, COL.verde); px.dot(dx + 1, dy + 1, COL.verde); }
      else if (d.tipo === 'carrito') { const a = k > .7 ? 7 : 4; px.rect(dx - a / 2, dy - 1, a, 3, COL.azul); px.dot(dx - a / 2, dy + 2, COL.negro); px.dot(dx + a / 2 - 1, dy + 2, COL.negro); }
      else { const a = k > .7 ? 4 : 2; px.line(dx - a, dy - a, dx + a, dy + a, COL.amarillo); px.line(dx - a, dy + a, dx + a, dy - a, COL.amarillo); }
    }
    if (L > 5) { // calcomanía plana de flama: es FONDO
      const cx = X(E.calco.u), cy = Y(E.calco.v), s = k > .7 ? 1 : .5;
      [5, 4, 3, 2, 1].forEach((ww, i) => px.rect(cx - Math.round(ww * s), cy + Math.round((2 - i) * 2 * s), Math.max(1, Math.round(2 * ww * s)), Math.max(1, Math.round(2 * s)), i < 2 ? COL.naranja : COL.amarillo));
    }
    const r = k > .7 ? 4 : 2;
    if (L > 2) for (const f of E.fuegos) fuegoTop(px, X(f[0]), Y(f[1]), r);
    if (L > 3) for (const tm of E.tomas) tomaTop(px, X(tm[0]), Y(tm[1]), k);
    if (E.luz && L > 6) px.rect(x, y, w, h, E.luz);
    if (L > 6) for (let i = 0; i < 18; i++) px.dot(x + rnd(E.seed, 200 + i) * w, y + rnd(E.seed, 300 + i) * h, i % 2 ? COL.grisO : COL.gris);
    if (conCajas) {
      for (const f of E.fuegos) { const b = cajaFuego(X(f[0]), Y(f[1]), r); px.box(b[0], b[1], b[2], b[3], C_F); }
      for (const tm of E.tomas) { const b = cajaToma(X(tm[0]), Y(tm[1]), k); px.box(b[0], b[1], b[2], b[3], C_T); }
    }
  }

  DECK.add({
    seccion: SEC, titulo: 'Sin fotos del lab: las fabricamos en Blender', layout: 'wide', pasos: 3,
    puntos: [
      'No había fotos de la pista real. Un script de <b>Blender 5.3</b> arma pistas al azar con <b>las mismas STL</b> que imprimimos en 3D.',
      [1, 'Tapete gris, tubo PVC de 26.7 mm, piezas y <b>distractores</b>: plantas, carritos, cintas y calcomanías de flama que NO son fuego.'],
      [2, 'La cámara (0.3–1.8 m, ±10°) toma la foto y el script escribe la <b>etiqueta exacta</b>: sabe dónde puso cada pieza.'],
      [3, '<b>10 600 imágenes</b> con 7 357 fuegos y 7 157 tomas; train y val se separan por escena (6 vistas cada una).'],
    ],
    leyendas: [
      'Las STL de las piezas van a la impresora y también a Blender',
      'Blender arma una pista al azar: tapete, tubo, piezas y distractores',
      'Clic: foto + archivo .txt con clase y caja de cada pieza',
      'Repetir miles de veces: 10 600 imágenes etiquetadas sin dibujar nada',
    ],
    notas: '<p>Para entrenar una red se necesitan miles de imágenes con sus cajas dibujadas, y no teníamos fotos de la pista. La solución fue fabricarlas: un script de Blender (vision/sintetico/generar_blender.py) arma una pista virtual al azar y carga las mismas STL que mandamos a la impresora 3D, así que la red aprende con «gemelos digitales» de las piezas reales. Cada escena cambia el tapete, el tubo en N, la posición de las piezas, la luz, el ruido y la compresión JPEG; además mete cosas que confunden, como calcomanías planas de flama que se etiquetan como fondo. Como el script sabe dónde puso cada pieza, la etiqueta sale exacta: una línea por pieza con su clase y su caja. Se hicieron dos datasets: uno de prueba de 600 imágenes y uno grande de 10 000, a unas 110 imágenes por minuto en la RTX 4060 de la laptop. Train y val se separan por escena completa (6 vistas por escena), para que la validación no vea casi la misma foto que el entrenamiento. Ojo: 2 179 de las imágenes no traen ninguna pieza, a propósito.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // --- columna A: STL -> impresora y Blender
      px.text('MISMAS STL', 37, 3, COL.ambar, 1, 'center');
      fuegoLado(px, 20, 30); tomaLado(px, 54, 30);
      px.text('FUEGO', 20, 35, COL.gris, 1, 'center'); px.text('TOMA', 54, 35, COL.gris, 1, 'center');
      px.box(14, 50, 46, 30, COL.gris); px.rect(14, 54, 46, 1, COL.grisO);
      const nz = 37 + Math.round(Math.sin(t * 3) * 10), capas = 1 + Math.floor((t * 2) % 6);
      px.rect(nz - 1, 55, 3, 4, COL.tinta); px.dot(nz, 59, COL.ambar);
      px.rect(24, 77, 26, 2, COL.grisO);
      for (let i = 0; i < capas; i++) px.rect(31, 76 - i, 12, 1, i % 2 ? COL.rojo : COL.cafeC);
      px.text('IMPRESORA 3D', 37, 84, COL.gris, 1, 'center');
      px.arrow(37, 94, 37, 103, COL.gris);
      ART.pipe(px, 6, 70, 122); tomaLado(px, 24, 120); fuegoLado(px, 52, 121);
      px.text('PISTA REAL', 37, 132, COL.gris, 1, 'center');
      px.arrow(68, 30, 80, 30, COL.ambar);
      // --- columna B: Blender
      px.text('BLENDER 5.3', 143, 3, COL.teal, 1, 'center');
      const bx = 82, by = 14, bw = 122, bh = 92;
      px.box(bx - 2, by - 2, bw + 4, bh + 4, paso >= 1 ? COL.linea : COL.rejilla);
      const P = 1.6, ciclo = paso >= 2 ? Math.floor(t / P) : 0, ph = paso >= 2 ? (t % P) / P : 1;
      const E = genEscena(px, paso >= 2 ? 1 + ciclo : 0);
      if (paso >= 1) {
        const L = paso > 1 ? 9 : Math.floor(st * 4) + 1;
        dibujaEscena(px, E, bx, by, bw, bh, L, t, false);
        if (paso === 1 && L > 5) {
          const cx = bx + E.calco.u * bw, cy = by + E.calco.v * bh;
          px.label('NO ES FUEGO', clamp(cx, bx + 34, bx + bw - 34), cy + 18 > by + bh ? cy - 16 : cy + 9, COL.rojo, COL.negro, 'center');
        }
        px.text(paso >= 1 && (paso > 1 || st > 1.8) ? 'LUZ RUIDO BLUR JPEG' : '', 143, 112, COL.gris, 1, 'center');
      } else {
        px.text('(VACIO)', 143, 56, COL.grisO, 1, 'center');
      }
      // --- columna C: cámara, foto y etiqueta
      px.text('FOTO + TXT', 255, 3, COL.teal, 1, 'center');
      px.box(221, 12, 68, 52, paso >= 2 ? COL.linea : COL.rejilla);
      px.box(216, 68, 80, 42, paso >= 2 ? COL.linea : COL.rejilla);
      if (paso >= 2) {
        const flash = ph > 0.02 && ph < 0.12;
        dibujaEscena(px, E, 223, 14, 64, 48, 9, t, true);
        if (flash) { px.rect(bx, by, bw, bh, 'rgba(255,255,255,0.35)'); px.rect(223, 14, 64, 48, 'rgba(255,255,255,0.35)'); }
        // cámara que dispara (esquina de Blender)
        px.rect(bx + bw - 14, by + 3, 11, 7, COL.negro); px.box(bx + bw - 14, by + 3, 11, 7, COL.tinta); px.circle(bx + bw - 9, by + 6, 1, COL.teal);
        // archivo de etiquetas (formato YOLO: clase cx cy ...)
        px.rect(216, 68, 80, 42, COL.tinta); px.rect(288, 68, 8, 8, COL.noche); px.line(288, 68, 296, 76, COL.gris);
        px.text('ETIQUETA', 219, 71, COL.azulO);
        const lin = [...E.fuegos.map(f => ['0', f]), ...E.tomas.map(m => ['1', m])].slice(0, 3);
        if (!lin.length) px.text('(VACIA)', 219, 84, COL.grisO);
        lin.forEach(([c, p], i) => px.text(`${c} ${p[0].toFixed(2).slice(1)} ${p[1].toFixed(2).slice(1)} ..`, 219, 82 + i * 9, c === '0' ? COL.naranja : COL.azulO));
        const z = (0.3 + 1.5 * rnd(E.seed, 7)).toFixed(2);
        px.text('CAM Z 0.3-1.8 M', 143, 122, COL.gris, 1, 'center');
        px.text(`ESTA FOTO: Z=${z} M`, 143, 132, COL.ambar, 1, 'center');
        px.arrow(205, 40, 219, 40, COL.ambar);
      }
      // --- columna D: contadores
      px.text('DATASET', 342, 3, COL.teal, 1, 'center');
      if (paso >= 3) {
        const k = fase(st, 0, 2.2);
        px.text('IMAGENES', 342, 14, COL.gris, 1, 'center');
        px.text(String(Math.round(10600 * k)), 342, 24, COL.tinta, 2, 'center');
        const filas = [['FUEGOS', 7357, C_F], ['TOMAS', 7157, C_T], ['VACIAS', 2179, COL.grisO]];
        filas.forEach(([n, v, c], i) => {
          const y = 44 + i * 17;
          px.text(n, 304, y, c); px.text(String(Math.round(v * k)), 380, y, COL.tinta, 1, 'right');
          px.rect(304, y + 9, 76, 3, COL.panel); px.rect(304, y + 9, Math.round(76 * k * v / 7357), 3, c);
        });
        const k2 = fase(st, 1.2, 1);
        px.text('TRAIN 9144', 304, 98, COL.teal); px.text('VAL 1456', 304, 108, COL.ambar);
        px.rect(304, 118, 76, 5, COL.panel); px.rect(304, 118, Math.round(65 * k2), 5, COL.teal); px.rect(369, 118, Math.round(11 * k2), 5, COL.ambar);
        px.text('(POR ESCENA)', 342, 128, COL.gris, 1, 'center');
      } else {
        px.box(302, 12, 80, 124, COL.rejilla);
      }
    },
  });

  // ================================================================== 3. YOLO11n en 1 minuto
  DECK.add({
    seccion: SEC, titulo: 'YOLO11n en 1 minuto: rejillas y cajas', layout: 'split', pasos: 3,
    puntos: [
      'YOLO = <i>You Only Look Once</i>: <b>una sola pasada</b> de la red da todas las cajas. Usamos la versión 11 «nano» (~5.5 MB).',
      [1, 'Mira la imagen de 640×480 tal cual con 3 rejillas (celdas de 8, 16 y 32 px): <b>6 300</b> lugares candidatos.'],
      [2, 'Cada celda propone una <b>caja</b> (x1, y1, x2, y2), su <b>clase</b> (fuego o toma) y su <b>confianza</b> de 0 a 1.'],
      [3, '<b>NMS</b> borra las cajas repetidas que se enciman (IoU &gt; 0.5) y deja la de mayor confianza: una caja por pieza.'],
    ],
    leyendas: [
      'Entra la foto de la cámara (640×480) y pasa una sola vez por la red',
      'Rejillas de 8, 16 y 32 px: 4800 + 1200 + 300 = 6300 candidatos',
      'Muchas celdas proponen cajas; cada una con su confianza',
      'NMS aplasta las copias: queda una caja por pieza con su confianza',
    ],
    notas: '<p>YOLO es una familia de detectores que ven la imagen una sola vez: la red recibe la foto y de una pasada entrega todas las cajas. Usamos la versión 11 en tamaño nano, la más pequeña, porque las piezas se ven chicas (unos 40 píxeles desde 1.5 m) y la detección tiene que ser rápida. Por dentro, la red mira la imagen en tres rejillas: celdas de 8, 16 y 32 píxeles, que con 640×480 dan 6 300 lugares candidatos. En cada lugar la red dice si hay algo, de qué clase es, qué tan segura está y cómo es su caja. Varias celdas vecinas suelen proponer casi la misma caja; la supresión de no máximos (NMS) se queda con la de mayor confianza y borra las que se enciman con ella. No partimos de cero: arrancamos de los pesos de COCO, que ya saben ver bordes y formas, y solo le enseñamos nuestras dos clases (transfer learning).</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const X = 6, Y = 16, W = 160, H = 120;
      px.text('ENTRADA 640X480', X, 5, COL.gris);
      const p = fotoColor(px, X, Y, W, H);
      px.box(X - 1, Y - 1, W + 2, H + 2, COL.linea);
      // columna derecha
      const cx = 172;
      px.text('YOLO11N', cx, 4, COL.ambar);
      [[16, 14], [12, 10], [8, 8], [5, 6]].forEach(([h, w], i) => { const x = cx + [0, 18, 32, 44][i]; px.rect(x, 14 + (16 - h) / 2 + 2, w, h, i === 3 ? COL.teal : COL.azulO); px.box(x, 14 + (16 - h) / 2 + 2, w, h, COL.azul); });
      const pf = paso === 0 ? (t * 1.5) % 1 : -1;
      if (pf >= 0) px.rect(cx + Math.round(pf * 48), 22, 3, 3, COL.amarillo);
      px.text('1 PASADA', cx, 35, COL.tinta);
      // rejillas
      const filas = [['8 PX: 4800', 2], ['16 PX: 1200', 4], ['32 PX: 300', 8]];
      const act = paso === 1 ? (t === 0 ? 2 : Math.floor(t / 1.3) % 3) : -1; // sin movimiento: la rejilla gruesa
      if (paso >= 1) {
        filas.forEach(([s], i) => px.text(s, cx, 48 + i * 9, i === act ? COL.teal : COL.gris));
        px.text('TOTAL 6300', cx, 76, COL.tinta);
        if (act >= 0) {
          const s = filas[act][1], c = s === 2 ? 'rgba(58,209,197,0.18)' : 'rgba(58,209,197,0.32)';
          for (let gx = X; gx < X + W; gx += s) px.rect(gx, Y, 1, H, c);
          for (let gy = Y; gy < Y + H; gy += s) px.rect(X, gy, W, 1, c);
          const qx = X + Math.floor((p.f[0] - X) / s) * s, qy = Y + Math.floor((p.f[1] - Y) / s) * s;
          px.box(qx, qy, s + 1, s + 1, COL.ambar);
          px.label(['CELDA 8 PX', 'CELDA 16 PX', 'CELDA 32 PX'][act], X + 4, Y + H - 12, COL.teal, COL.negro);
        }
      }
      // candidatos
      const bf = cajaFuego(p.f[0], p.f[1]), bt = cajaToma(p.t[0], p.t[1]);
      const dupF = [[-4, 2, 3, 0], [3, -4, 0, 5], [4, 3, -2, -1], [-3, -3, 6, 4]], dupT = [[4, -2, 2, 3], [-4, 3, 3, -3], [2, 3, -3, 2]];
      const falsos = [[120, 30, 12, 10, '.12'], [22, 104, 10, 12, '.08']];
      if (paso >= 2) {
        const n = paso > 2 ? 99 : Math.floor(st * 8);
        const k = paso > 2 ? fase(st, .3, .8) : 0;     // NMS: las copias se juntan con la mejor
        let i = 0;
        const dib = (b, d, c) => { if (i++ >= n) return; if (k >= 1) return; px.box(lerp(b[0] + d[0], b[0], k), lerp(b[1] + d[1], b[1], k), lerp(b[2] + d[2], b[2], k), lerp(b[3] + d[3], b[3], k), c); };
        dupF.forEach(d => dib(bf, d, C_F)); dupT.forEach(d => dib(bt, d, C_T));
        if (k < 1) falsos.forEach(f => { if (i++ < n && (k === 0 || Math.sin(t * 20) > 0)) caja(px, f[0], f[1], f[2], f[3], COL.grisO, f[4]); });
        caja(px, bf[0], bf[1], bf[2], bf[3], C_F, paso > 2 && k >= 1 ? 'FUEGO .92' : '.92');
        caja(px, bt[0], bt[1], bt[2], bt[3], C_T, paso > 2 && k >= 1 ? 'TOMA .93' : '.93');
        px.text('CADA CELDA:', cx, 88, COL.tinta);
        px.text('CAJA+CLASE', cx, 97, COL.gris); px.text('+CONFIANZA', cx, 106, COL.gris);
      }
      if (paso >= 3) {
        px.text('NMS IOU>0.5', cx, 120, COL.ambar);
        px.text('1 CAJA/PIEZA', cx, 129, COL.tinta);
      }
    },
  });

  // ================================================================== 4. Entrenamiento en dos etapas + métricas + exportación
  const EP = [1, 6, 11, 16, 21, 31, 41, 51, 61, 71, 80];
  const M50 = [.950, .979, .991, .993, .993, .994, .994, .995, .995, .995, .995];
  const M5095 = [.771, .817, .858, .871, .886, .903, .916, .924, .929, .933, .935];
  function miniatura(px, x, y, tipo) {
    px.rect(x, y, 34, 30, COL.noche); px.box(x, y, 34, 30, COL.gris);
    if (tipo === 0) {        // cara
      px.circle(x + 17, y + 16, 9, COL.cafeC, true); px.rect(x + 9, y + 6, 17, 4, COL.cafe);
      px.dot(x + 14, y + 15, COL.negro); px.dot(x + 20, y + 15, COL.negro); px.rect(x + 14, y + 20, 7, 1, COL.cafe);
    } else if (tipo === 1) { // cuarto
      px.rect(x + 1, y + 1, 32, 28, COL.azulO); px.rect(x + 5, y + 5, 12, 10, COL.azul); px.rect(x + 10, y + 5, 1, 10, COL.azulO); px.rect(x + 5, y + 9, 12, 1, COL.azulO);
      px.rect(x + 18, y + 19, 13, 2, COL.cafeC); px.rect(x + 19, y + 21, 1, 7, COL.cafeC); px.rect(x + 29, y + 21, 1, 7, COL.cafeC);
    } else {                 // calle
      px.rect(x + 1, y + 1, 32, 15, COL.fondo); px.rect(x + 1, y + 16, 32, 13, COL.grisO); px.rect(x + 4, y + 22, 26, 1, COL.amarillo);
      px.rect(x + 8, y + 12, 14, 6, COL.rojo); px.rect(x + 11, y + 9, 8, 3, COL.rojo); px.dot(x + 10, y + 18, COL.negro); px.dot(x + 19, y + 18, COL.negro);
    }
  }
  DECK.add({
    seccion: SEC, titulo: 'Entrenar en 2 etapas y medir sin miedo', layout: 'wide', pasos: 3,
    puntos: [
      '<b>Etapa 1:</b> 80 épocas (vueltas completas al dataset) solo con sintético, desde los pesos de COCO; 111.6 min en una RTX 4060.',
      [1, '<b>Etapa 2:</b> en 44 de 50 fotos con cara veía piezas falsas. Afinado de 25 épocas con 1 500 fotos de COCO y 98 de webcam: 0/50.'],
      [2, '<b>Precisión</b> 0.991: de lo que marca, casi todo es real. <b>Recall</b> 0.984: de lo que hay, casi todo lo encuentra. mAP50 0.9945.'],
      [3, 'Ojo: medido en validación casi toda sintética. Se exporta a <code>mejor.pt</code> (GPU) y <code>mejor.onnx</code> (CPU con OpenCV).'],
    ],
    leyendas: [
      'Etapa 1: el mAP50 sube muy rápido y el mAP50-95 sigue mejorando',
      'Etapa 2: fotos sin piezas le enseñan qué es FONDO',
      'Métricas sobre la validación (1 609 imágenes, casi todas sintéticas)',
      'Mismo modelo, dos formatos: .pt (GPU) y .onnx (CPU), mismas cajas',
    ],
    notas: '<p>Una época es una vuelta completa por todas las imágenes de entrenamiento; en cada vuelta la red ajusta sus pesos para equivocarse menos. En la etapa 1 se entrenaron 80 épocas solo con sintético: el mAP50 llegó a 0.99 desde la época 11 y el mAP50-95, que es más estricto, siguió subiendo hasta el final. Al probarlo con la webcam vimos el problema: nunca había visto una persona, y marcaba nuestras caras como tomas. En la etapa 2 se afinó 25 épocas junto con todo el sintético, más fotos sin piezas y con etiqueta vacía (1 500 de COCO y 82 capturas de webcam) y 16 capturas de webcam con fuego; las 98 capturas, repetidas tres veces. Así las fotos con cara pasaron de 44 de 50 con alguna detección a 0 de 50. Las métricas: la precisión dice cuánto de lo que marca es real y el recall cuánto de lo que hay encuentra; el mAP50 resume las dos aceptando cajas que se enciman al menos 50 % con la verdadera. Cuidado: se midieron en 1 609 imágenes de validación, 1 456 de ellas sintéticas, así que no miden el laboratorio. Las capturas de webcam las filtraron dos revisores automáticos, no una persona. Al final se exporta el mismo modelo a mejor.pt (PyTorch, GPU) y a mejor.onnx (OpenCV en CPU, sin instalar torch), y los dos dan las mismas cajas.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // --- panel 1: etapa 1
      px.panel(2, 2, 126, 140);
      px.text('ETAPA 1: SINTETICO', 65, 6, COL.teal, 1, 'center');
      const prog = paso > 0 ? 1 : fase(st, .2, 2.6);
      const pts50 = EP.map((e, i) => [e, M50[i]]), pts95 = EP.map((e, i) => [e, M5095[i]]);
      ART.plot(px, { x: 24, y: 20, w: 98, h: 70 }, [1, 80], [0.75, 1.0], [{ pts: pts95, color: COL.teal }, { pts: pts50, color: COL.verde }],
        { prog, yticks: [0.8, 0.9, 1.0], yfmt: v => v.toFixed(1), xticks: [1, 40, 80], xlabel: 'EPOCA' });
      const ep = Math.max(1, Math.round(1 + 79 * prog));
      px.text(`EPOCA ${ep}`, 119, 78, COL.ambar, 1, 'right');
      px.rect(8, 114, 7, 1, COL.verde); px.text('MAP50 0.995', 18, 111, COL.verde);
      px.rect(8, 124, 7, 1, COL.teal); px.text('MAP50-95 0.935', 18, 121, COL.teal);
      px.text('111.6 MIN RTX 4060', 65, 132, COL.gris, 1, 'center');
      // --- panel 2: etapa 2 (negativos)
      px.panel(130, 2, 126, 140, paso >= 1 ? COL.panel : COL.fondo, paso >= 1 ? COL.linea : COL.rejilla);
      px.text('ETAPA 2: NEGATIVOS', 193, 6, paso >= 1 ? COL.teal : COL.grisO, 1, 'center');
      if (paso >= 1) {
        const fin = paso > 1 || st > 2.8;
        [0, 1, 2].forEach(i => miniatura(px, 136 + i * 40, 24, i));
        if (!fin) { if (Math.sin(t * 8) > -0.5) caja(px, 141, 28, 24, 24, C_T, 'TOMA?'); }
        else [0, 1, 2].forEach(i => { px.rect(138 + i * 40, 46, 30, 9, COL.verdeO); px.text('FONDO', 153 + i * 40, 47, COL.tinta, 1, 'center'); });
        const kb = paso > 1 ? 1 : fase(st, 1.2, 1.5);
        px.text('AFINADO 25 EPOCAS', 193, 61, COL.gris, 1, 'center');
        px.rect(136, 71, 114, 4, COL.noche); px.rect(136, 71, Math.round(114 * kb), 4, COL.verde);
        px.text('+1500 COCO', 136, 81, COL.tinta); px.text('+98 WEBCAM X3', 136, 91, COL.tinta);
        px.text('CARAS CON DETECCION:', 136, 104, COL.gris);
        px.text('ANTES 44/50', 136, 114, COL.rojo);
        if (fin) px.text('DESPUES 0/50', 136, 124, COL.verde);
        px.text('44.2 MIN', 250, 132, COL.grisO, 1, 'right');
      }
      // --- panel 3: métricas y exportación
      px.panel(258, 2, 124, 140, paso >= 2 ? COL.panel : COL.fondo, paso >= 2 ? COL.linea : COL.rejilla);
      px.text('METRICAS (VAL)', 320, 6, paso >= 2 ? COL.teal : COL.grisO, 1, 'center');
      if (paso >= 2) {
        const km = paso > 2 ? 1 : fase(st, 0, 1.4);
        [['PRECISION', .991, '0.991'], ['RECALL', .984, '0.984'], ['MAP50', .9945, '0.9945']].forEach(([n, v, s], i) => {
          const y = 18 + i * 19;
          px.text(n, 264, y, COL.tinta); px.text(s, 376, y, COL.ambar, 1, 'right');
          px.rect(264, y + 9, 112, 4, COL.noche); px.rect(264, y + 9, Math.round(112 * v * km), 4, COL.verde);
        });
        if (paso > 2 || Math.sin(t * 4) > -0.3) px.text('MEDIDO EN SINTETICO', 320, 76, COL.rojo, 1, 'center');
      }
      if (paso >= 3) {
        const k = fase(st, 0, 1);
        px.rect(262, 86, 116, 1, COL.linea);
        px.text('EXPORTAR', 320, 90, COL.gris, 1, 'center');
        px.panel(262, 98, 54, 11, COL.cafe, COL.ambar); px.text('MEJOR.PT', 289, 100, COL.ambar, 1, 'center');
        px.text('GPU', 322, 100, COL.verde);
        if (k > .5) { px.panel(262, 112, 66, 11, COL.azulO, COL.azul); px.text('MEJOR.ONNX', 295, 114, COL.tinta, 1, 'center'); px.text('CPU', 334, 114, COL.azul); }
        if (k > .9) px.text('= MISMAS CAJAS', 320, 128, COL.verde, 1, 'center');
      }
    },
  });

  // ================================================================== 5. Dónde corre: Jetson = ojo, PC = cerebro
  DECK.add({
    seccion: SEC, titulo: 'Dónde corre: Jetson = ojo, PC = cerebro', layout: 'split', pasos: 3,
    puntos: [
      'La <b>Jetson Xavier NX</b> del explorador no corre la red: solo lee la RealSense D435i (640×480) y manda cada cuadro en JPEG.',
      [1, 'El video viaja por Wi-Fi con nuestro streamer TCP <code>:18800</code>; en vuelo llegó a <b>8–12 fps</b>.'],
      [2, 'La PC de tierra (RTX 3060) corre YOLO con <code>mejor.pt</code>: <b>~21 ms</b> por cuadro; siempre toma el más nuevo (máx. 10 Hz).'],
      [3, 'Con la pose que le manda Simulink a 50 Hz ubica cada caja. Solo cuenta en MISSION o PAUSED y con el explorador a z ≥ 0.4 m.'],
    ],
    leyendas: [
      'La Jetson solo captura: lee la cámara que mira al piso y comprime a JPEG',
      'Los JPEG vuelan por Wi-Fi a la PC de tierra (puerto 18800)',
      'La PC detecta con YOLO en la GPU; en los estándares procesó ~8.9 cuadros/s',
      'La pose llega de Simulink; abajo de 0.4 m las detecciones no cuentan',
    ],
    notas: '<p>La Jetson del dron no corre la red neuronal: hace de cámara inalámbrica. Lee la RealSense D435i que mira hacia abajo, comprime cada imagen a JPEG y la manda por Wi-Fi a la PC de tierra con un streamer TCP que escribimos nosotros (puerto 18800); no es el Stream Server ni el Stream Client del código original. En la PC, la estación en Python corre YOLO en la RTX 3060, unos 21 ms por cuadro según el informe del 29-nov. Procesa como máximo 10 cuadros por segundo y siempre el más nuevo; en los dos vuelos estándar salieron unos 8.9 cuadros procesados por segundo. Así el dron no gasta batería ni cómputo en la red y podemos cambiar el modelo sin tocar el dron. El costo es el retraso del video, que se compensa en la siguiente lámina. Además, las detecciones solo cuentan durante MISSION o PAUSED y con el explorador rastreado a 0.4 m o más.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.stars(t, 25, 9);
      px.rect(0, 126, 256, 18, COL.piso); px.grid(0, 126, 256, 18, 16, COL.rejilla);
      ART.pipe(px, 0, 110, 122); tomaLado(px, 30, 125);
      const dx = 50, dy = 30 + Math.round(Math.sin(t * 2) * 1);
      cono(px, dx, dy + 6, dx - 33, dx + 33, 121, 'rgba(255,224,102,0.06)');
      px.line(dx, dy + 6, dx - 33, 121, COL.ambar, 3); px.line(dx, dy + 6, dx + 33, 121, COL.ambar, 3);
      ART.droneSide(px, dx, dy, t, COL.teal, { cam: true, label: 'EXPLORADOR' });
      ART.jetson(px, 84, 20, t, false);
      px.line(56, dy + 2, 83, 27, COL.verdeO, 2);
      px.text('JETSON NX', 84, 38, COL.verde);
      px.text('SOLO CAMARA', 84, 47, COL.tinta);
      px.text('D435I 640X480', 84, 56, COL.gris);
      // PC de tierra
      ART.pc(px, 214, 46, t, 'PC TIERRA', COL.azul);
      px.text('RTX 3060', 227, 80, COL.gris, 1, 'center');
      // video por Wi-Fi
      const arco = [[95, 18], [130, 5], [180, 5], [227, 42]];
      if (paso >= 1) {
        px.poly(arco, COL.rejilla, 2);
        const n = 4;
        for (let i = 0; i < n; i++) {
          const s = ((t * 0.55 + i / n) % 1);
          if (paso === 1 && st < 0.5 && s > st * 2) continue;
          const q = px.along(arco, s); ART.packet(px, q[0], q[1], COL.amarillo);
        }
        px.text(':18800 TCP', 140, 13, COL.ambar, 1, 'center');
        px.text('8-12 FPS', 140, 22, COL.tinta, 1, 'center');
      }
      // la PC detecta
      if (paso >= 2) {
        px.panel(150, 94, 104, 30, COL.panel, COL.azul);
        px.rect(154, 98, 26, 20, COL.tuboO); px.rect(154, 111, 26, 2, COL.tinta);
        tomaTop(px, 167, 111, 0.5);
        if (paso > 2 || Math.sin(t * 6) > -0.4) px.box(163, 105, 8, 11, C_T);
        px.text('YOLO GPU', 184, 97, COL.tinta);
        px.text('21 MS', 184, 106, COL.ambar);
        px.text('MAX 10 HZ', 184, 115, COL.gris);
        px.label('~8.9 CUADROS/S', 202, 131, COL.verde, COL.negro, 'center');
      }
      // pose y compuerta de altura
      if (paso >= 3) {
        const k = fase(st, 0, .8);
        px.line(0, 100, 92 * k, 100, COL.rojo, 3);
        px.label('Z = 0.4 M', 4, 90, COL.rojo, COL.negro);
        px.panel(90, 70, 52, 13, COL.azulO, COL.azul); px.text('SIMULINK', 116, 73, COL.tinta, 1, 'center');
        px.line(142, 76, 166, 76, COL.azul, 2); px.line(166, 76, 166, 93, COL.azul, 2);
        const s = (t * 1.5) % 1; ART.packet(px, s < .6 ? lerp(142, 166, s / .6) : 166, s < .6 ? 76 : lerp(76, 91, (s - .6) / .4), COL.azul);
        px.text('POSE 50 HZ', 92, 87, COL.azul);
      }
    },
  });

  // ================================================================== 6. Caja en píxeles -> punto en el piso
  const GEO = { K: 70, X0: 190, xp: 1.025, zp: 1.495, b: 0.1125, f: 617.1 };
  const gsx = x => GEO.X0 + (x - GEO.xp) * GEO.K, gsy = z => 131 - z * GEO.K;
  function lente(th, xp) { // R = Ry(th): offset de la cámara (0.20, 0, -0.05) y pivote de Motive
    const c = Math.cos(th), s = Math.sin(th);
    return [xp + 0.2 * c - 0.05 * s - GEO.b * s, GEO.zp - 0.2 * s - 0.05 * c + GEO.b * (1 - c)];
  }
  function rayo(th, dv, xp = GEO.xp) { // dv = (v - cy)/fy; la parte de arriba de la imagen apunta a la nariz (+x)
    const [lx, lz] = lente(th, xp), c = Math.cos(th), s = Math.sin(th);
    const dx = -dv * c - s, dz = dv * s - c, lam = (0.02 - lz) / dz;
    return { l: [gsx(lx), gsy(lz)], h: [gsx(lx + lam * dx), gsy(0.02)], d: [dx, dz] };
  }
  function droneRot(px, cx, cy, th, t, c, fantasma) { // th > 0: nariz (derecha) hacia abajo
    const co = Math.cos(th), si = Math.sin(th);
    const P = (bx, bz) => [cx + co * bx + si * bz, cy + si * bx - co * bz];
    const L = (a, b, cc) => { const p = P(a[0], a[1]), q = P(b[0], b[1]); px.line(p[0], p[1], q[0], q[1], cc); };
    const g = fantasma ? COL.grisO : null;
    L([-12, 0], [12, 0], g || COL.gris);
    for (let z = -2; z <= 0; z++) L([-4, z], [4, z], g || c);
    L([-12, 0], [-12, 2], g || COL.gris); L([12, 0], [12, 2], g || COL.gris);
    const w = fantasma ? 5 : (Math.floor(t * 18) % 2 ? 7 : 4);
    L([-12 - w / 2, 3], [-12 + w / 2, 3], g || COL.tinta); L([12 - w / 2, 3], [12 + w / 2, 3], g || COL.tinta);
    L([-7, -2], [-7, -5], g || COL.grisO); L([5, -2], [5, -5], g || COL.grisO);
    L([4, -2], [13, -3], g || COL.gris);
    const q = P(14, -3.5); px.rect(q[0] - 1, q[1] - 1, 3, 3, g || COL.negro); if (!fantasma) px.dot(q[0], q[1], COL.rojo);
  }
  DECK.add({
    seccion: SEC, titulo: 'De la caja en píxeles a un punto en el piso', layout: 'wide', pasos: 4,
    puntos: [
      '<b>1.</b> Se toma el centro de la caja (u, v). Ejemplo real del estándar PID: caja [75, 334, 119, 370] → centro (97, 352).',
      [1, '<b>2.</b> Cámara estenopeica: dirección = ((u − 320)/617.1, (v − 240)/617.1, 1) = (−0.361, 0.181, 1) en el marco de la cámara.'],
      [2, '<b>3.</b> Se gira con la pose de OptiTrack de hace <b>0.12 s</b> (retraso del video): yaw, pitch, roll y la posición del lente.'],
      [4, '<b>4.</b> Se avanza por el rayo hasta el plano z = 0.02 m → (0.996, 1.421) m. Sin roll ni pitch habría salido 3.5 cm corrido.'],
    ],
    leyendas: [
      'La red da una caja; su centro (97, 352) es el píxel que importa',
      'Cada píxel es un rayo que sale del lente (fx = 617.1, cx = 320, cy = 240)',
      'El video llega tarde: se usa la pose de hace 0.12 s (el fantasma)',
      'Si el dron se inclina 5°, el centro de la imagen cae 14 cm más atrás',
      'El rayo corta el piso (z = 0.02 m): ahí está la toma',
    ],
    notas: '<p>Una cámara se modela como un agujerito: cada píxel corresponde a una línea recta que sale del lente. Con la distancia focal fx = 617.1 px y el centro óptico (320, 240), que son los valores nominales de la D435i a 640×480, el centro de la caja se vuelve una dirección 3D. En este ejemplo real, la toma estaba a la izquierda y abajo del centro de la imagen, y la dirección queda (−0.361, 0.181, 1). Como el video llega con retraso, la estación busca en su historial la pose del explorador de 0.12 s antes y la interpola. Luego gira el rayo con yaw, pitch y roll, y lo hace salir desde el lente, que está 20 cm adelante y 5 cm abajo del punto de la pose. La inclinación importa: a 1.5 m, con solo 5° de pitch el centro de la imagen cae 14 cm más atrás, y eso ya se come buena parte del margen del filtro del tubo (25 cm). Al final se resuelve una ecuación de una incógnita: cuánto avanzar sobre el rayo hasta llegar a z = 0.02 m. El resultado (0.996, 1.421) es exactamente el que quedó registrado en el vuelo.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // --- izquierda: la imagen
      px.text('IMAGEN 640X480', 6, 3, COL.gris);
      const IX = 6, IY = 13, k = 0.15;
      px.rect(IX, IY, 96, 72, COL.tuboO);
      for (let i = 1; i < 4; i++) px.rect(IX + i * 24, IY, 1, 72, COL.grisO);
      px.rect(IX, IY + 52, 96, 2, COL.tinta); px.rect(IX, IY + 54, 96, 1, COL.tubo);
      const ux = IX + Math.round(97 * k), vy = IY + Math.round(352 * k), ccx = IX + 48, ccy = IY + 36;
      tomaTop(px, ux, vy, 0.5);
      px.box(IX - 1, IY - 1, 98, 74, COL.linea);
      px.box(IX + Math.round(75 * k), IY + Math.round(334 * k), Math.round(44 * k) + 1, Math.round(36 * k) + 1, C_T);
      px.dot(ux, vy, COL.amarillo);
      px.label('(97, 352)', 30, 74, COL.amarillo, COL.negro);
      px.line(ccx - 3, ccy, ccx + 3, ccy, COL.teal); px.line(ccx, ccy - 3, ccx, ccy + 3, COL.teal);
      px.rect(122, 0, 1, 144, COL.linea);
      if (paso >= 1) {
        px.line(ccx, ccy, ux, ccy, COL.amarillo, 2); px.line(ux, ccy, ux, vy - 3, COL.amarillo, 2);
        px.text('(97-320)/617.1', 2, 89, COL.tinta); px.text('= -0.361', 118, 98, COL.ambar, 1, 'right');
        px.text('(352-240)/617.1', 2, 108, COL.tinta); px.text('= 0.181', 118, 117, COL.ambar, 1, 'right');
        px.label('D=(-0.361,0.181,1)', 3, 131, COL.amarillo, COL.noche);
      }
      // --- derecha: vista lateral (x hacia la derecha = nariz del dron, z hacia arriba)
      px.rect(123, 131, 261, 13, COL.piso); px.grid(123, 131, 261, 13, 16, COL.rejilla);
      px.text('PISO Z = 0.02 M', 380, 135, COL.gris, 1, 'right');
      const thR = -1.21 * Math.PI / 180, th5 = 5 * Math.PI / 180;
      let th = thR;
      if (paso === 3) th = lerp(thR, th5, fase(st, .2, 1));
      const kd = paso >= 2 ? (paso > 2 ? 1 : fase(st, 0, 1.2)) : 0;
      const X0 = gsx(GEO.xp), Y0 = gsy(GEO.zp);
      // el dron "de ahora" ya avanzó; la pose que se usa es la vieja (fantasma gris)
      if (paso >= 2) {
        droneRot(px, X0 + 46 * kd, Y0, 0, t, COL.teal, false);
        if (kd > .8) { px.text('AHORA', X0 + 46, 14, COL.teal, 1, 'center'); px.arrow(X0 + 18, 20, X0 + 32, 20, COL.teal); }
      }
      const cen = rayo(th, 0), e1 = rayo(th, -0.389), e2 = rayo(th, 0.389);
      cono(px, cen.l[0], cen.l[1], e1.h[0], e2.h[0], 130, 'rgba(255,224,102,0.06)');
      px.line(cen.l[0], cen.l[1], e1.h[0], e1.h[1], COL.ambar, 3); px.line(cen.l[0], cen.l[1], e2.h[0], e2.h[1], COL.ambar, 3);
      const real = rayo(thR, 0.181);
      tuboCorte(px, Math.round(real.h[0]), 130);   // la toma real (tubo visto de frente)
      droneRot(px, X0, Y0, th, t, COL.teal, paso >= 2);
      if (paso >= 2) px.text('POSE DE HACE 0.12 S', X0 - 8, 3, COL.gris, 1, 'center');
      else px.text('EXPLORADOR', X0, 8, COL.teal, 1, 'center');
      // plano de imagen y rayo del píxel
      if (paso >= 1) {
        const r = rayo(th, 0.181), L = 22;
        const pA = [cen.l[0] + L * e1.d[0], cen.l[1] - L * e1.d[1]], pB = [cen.l[0] + L * e2.d[0], cen.l[1] - L * e2.d[1]];
        px.line(pA[0], pA[1], pB[0], pB[1], COL.tinta);
        const pp = [cen.l[0] + L * r.d[0], cen.l[1] - L * r.d[1]];
        px.rect(pp[0] - 1, pp[1] - 1, 3, 3, COL.amarillo);
        px.text('PLANO IMAGEN', pB[0] + 20, pB[1] - 3, COL.gris);
        px.line(pB[0] + 4, pB[1], pB[0] + 16, pB[1], COL.grisO, 1);
        let fin;
        if (paso >= 4) { const kk = fase(st, .3, 1.2); fin = [lerp(cen.l[0], r.h[0], kk), lerp(cen.l[1], r.h[1], kk)]; }
        else fin = [cen.l[0] + 52 * r.d[0], cen.l[1] - 52 * r.d[1]];
        px.line(cen.l[0], cen.l[1], fin[0], fin[1], COL.amarillo);
        if (paso < 4) px.arrow(fin[0] - 3 * r.d[0], fin[1] + 3 * r.d[1], fin[0], fin[1], COL.amarillo);
      }
      if (paso >= 1) {
        px.text('FX=617.1', 300, 52, COL.tinta); px.text('CX=320', 300, 62, COL.tinta); px.text('CY=240', 300, 72, COL.tinta);
        px.text('VFOV 42.5°', 300, 82, COL.gris);
      }
      if (paso >= 2) { px.text('R = RZ·RY·RX', 300, 98, COL.ambar); px.text('YAW PITCH ROLL', 300, 108, COL.gris); }
      // inclinación de 5°: el centro de la imagen se corre hacia atrás
      if (paso === 3) {
        const c0 = rayo(0, 0), k3 = fase(st, 1.2, .5);
        px.rect(c0.h[0], 125, 1, 6, COL.verde);
        px.rect(cen.h[0], 125, 1, 6, COL.rojo);
        if (k3 > 0) { px.line(cen.h[0], 127, c0.h[0], 127, COL.rojo); px.label('14 CM', cen.h[0] - 18, 115, COL.rojo, COL.negro, 'center'); }
        px.label('PITCH = 5°', 127, 60, COL.rojo, COL.negro);
      }
      if (paso >= 4) {
        if (fase(st, 1.4, .4) > 0) {
          px.circle(real.h[0], 130, 3, COL.amarillo);
          px.label('(0.996, 1.421) M', real.h[0] + 8, 112, COL.amarillo, COL.negro);
        }
      }
    },
  });

  // ================================================================== 7. Filtros + agrupamiento -> Simulink
  const MAPA = { A: [110, 89], B: [165, 102], C: [226, 30] }; // toma en el tubo, fuego, toma lejos del tubo
  const TUBO7 = [[74, 92], [140, 86], [196, 56], [254, 52]];
  const OBS = (() => {
    const o = []; let i = 0;
    const add = (g, n, c) => { for (let j = 0; j < n; j++, i++) o.push({ g, c, x: MAPA[g][0] + (rnd(i, 1) - .5) * 16, y: MAPA[g][1] + (rnd(i, 2) - .5) * 12, i }); };
    add('A', 9, C_T); add('B', 10, C_F); add('C', 6, C_T);
    return o.sort((a, b) => rnd(a.i, 5) - rnd(b.i, 5)).map((p, k) => ({ ...p, k }));
  })();
  DECK.add({
    seccion: SEC, titulo: 'Filtros y agrupamiento: de puntos a objetivos', layout: 'split', pasos: 4,
    puntos: [
      'Cada caja aceptada se vuelve un punto (x, y) en el piso. Antes de contar, pasa por el <b>cadenero</b>:',
      [1, 'Confianza ≥ <b>0.9</b>, tamaño en el piso ≤ <b>0.35 m</b> (una pieza mide 0.07–0.14 m), dron inclinado ≤ <b>15°</b> y a z ≥ <b>0.4 m</b>.'],
      [2, 'Una <b>toma</b> solo vale pegada al tubo: a ≤ <b>0.25 m</b> de él. Para el fuego este filtro está apagado.'],
      [3, 'Puntos de la misma clase a ≤ <b>0.25 m</b> forman un grupo; con <b>3 observaciones</b> nace un objetivo en su promedio.'],
      [4, 'Los objetivos van a Simulink por <code>:18700</code>; el respondedor va al pendiente <b>más cercano</b>.'],
    ],
    leyendas: [
      'Cada detección se proyecta al piso: llueven puntitos',
      'El cadenero: baja confianza, cajas enormes o dron ladeado no pasan',
      'Una toma a 0.38 m del tubo no tiene sentido: rechazada',
      'Círculo de 0.25 m: al llegar a 3 observaciones nace el objetivo',
      'Simulink recibe los objetivos y el respondedor va al más cercano',
    ],
    notas: '<p>Aunque el modelo casi no da falsos positivos, la estación pone una segunda barrera que no depende de la red, sino de la física. La confianza mínima es 0.9, y el detector ni siquiera entrega lo de menos. Cada detección se mide en metros: si su tamaño en el piso pasa de 0.35 m no puede ser una pieza, que mide de 7 a 14 cm. Si el explorador va inclinado más de 15° la proyección no es confiable y la observación no cuenta. Una toma clandestina solo tiene sentido pegada al tubo, así que si cae a más de 25 cm del tubo real se rechaza. Esto pasó de verdad en vuelo_161822: una toma quedó lejos del tubo y la estación rechazó sus 61 observaciones. Luego viene el agrupamiento: las observaciones de la misma clase que caen a menos de 25 cm del promedio de un grupo se juntan, y con 3 el grupo se vuelve objetivo, con número del 1 al 32. Su posición es el promedio, así que mejora mientras más veces se ve la pieza. La lista de objetivos va a Simulink por el puente :18700, y la máquina de estados manda al respondedor al pendiente más cercano.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // mapa
      px.rect(72, 2, 182, 140, COL.piso); px.grid(72, 2, 182, 140, 16, COL.rejilla); px.box(72, 2, 182, 140, COL.linea);
      px.poly(TUBO7, COL.tinta); px.poly(TUBO7.map(p => [p[0], p[1] + 1]), COL.tubo);
      tomaTop(px, MAPA.A[0], MAPA.A[1] - 1, 0.5); fuegoTop(px, MAPA.B[0], MAPA.B[1], 2); tomaTop(px, MAPA.C[0], MAPA.C[1], 0.5);
      px.rect(MAPA.A[0] - 4, MAPA.A[1] - 5, 9, 10, 'rgba(13,16,32,0.45)'); px.rect(MAPA.B[0] - 4, MAPA.B[1] - 4, 9, 9, 'rgba(13,16,32,0.45)'); px.rect(MAPA.C[0] - 4, MAPA.C[1] - 5, 9, 10, 'rgba(13,16,32,0.45)');
      px.rect(78, 134, 16, 1, COL.gris); px.text('0.25 M', 98, 131, COL.gris);
      // columna del cadenero
      const fil = [['CONF>=0.9', 1], ['TAM<=0.35M', 1], ['INCL<=15°', 1], ['Z>=0.4M', 1], ['TOMA-TUBO', 2], ['<=0.25M', 2]];
      px.text('CADENERO', 2, 4, COL.ambar);
      fil.forEach(([s, p], i) => px.text(s, 2, 16 + i * 10, paso >= p ? COL.tinta : COL.rejilla));
      px.text('AGRUPA', 2, 80, paso >= 3 ? COL.ambar : COL.rejilla);
      px.text('R=0.25M', 2, 90, paso >= 3 ? COL.tinta : COL.rejilla); px.text('N>=3', 2, 100, paso >= 3 ? COL.tinta : COL.rejilla);
      // observaciones que llegan
      const n = paso > 0 ? 99 : Math.floor(st * 14);
      for (const o of OBS) {
        if (o.k >= n) continue;
        const drop = paso > 0 ? 0 : clamp(1 - (st * 14 - o.k) / 3, 0, 1) * 6;
        let c = o.c;
        if (o.g === 'C' && paso >= 2) c = COL.grisO;
        px.rect(o.x - 2, o.y - 2 - drop, 4, 4, COL.negro); px.rect(o.x - 1, o.y - 1 - drop, 2, 2, c);
      }
      // rechazos del paso 1
      if (paso >= 1) {
        const k = paso > 1 ? 1 : fase(st, .2, .6);
        const R = [[160, 24, 'CAJA 0.60 M'], [120, 58, 'DRON A 20°'], [236, 80, 'CONF 0.85']];
        R.forEach(([x, y, s], i) => {
          if (k < (i + 1) / 3 - .2) return;
          if (i === 0) px.box(x - 14, y - 12, 28, 24, COL.grisO);
          px.rect(x - 1, y - 1, 2, 2, COL.grisO); ART.cross(px, x - 2, y - 2, COL.rojo);
          px.label(s, clamp(x, 110, 222), y + (i === 0 ? 14 : 5), COL.rojo, COL.negro, 'center');
        });
      }
      // filtro del tubo (paso 2)
      if (paso >= 2) {
        const k = paso > 2 ? 1 : fase(st, .2, .8);
        const tx = MAPA.C[0], ty = MAPA.C[1], yT = 53.5;
        px.line(tx, ty + 3, tx, lerp(ty + 3, yT, k), COL.rojo, 2);
        if (k > .9) { px.label('0.38 M: FUERA', 212, ty - 16, COL.rojo, COL.negro, 'center'); }
      }
      // agrupamiento (paso 3)
      const grupos = [['A', C_T, '#1'], ['B', C_F, '#2']];
      if (paso >= 3) {
        grupos.forEach(([g, c, id], gi) => {
          const pts = OBS.filter(o => o.g === g).sort((a, b) => a.k - b.k);
          const m = [pts.reduce((s, p) => s + p.x, 0) / pts.length, pts.reduce((s, p) => s + p.y, 0) / pts.length];
          const cnt = paso > 3 ? 3 : clamp(Math.floor((st - gi * .9) / 0.3) + 1, 0, 3);
          if (cnt <= 0) return;
          const c0 = [pts[0].x, pts[0].y];
          const kk = paso > 3 ? 1 : fase(st, gi * .9 + 1, .6);
          const cc = [lerp(c0[0], m[0], kk), lerp(c0[1], m[1], kk)];
          px.circle(cc[0], cc[1], 16, cnt >= 3 ? c : COL.grisO);
          if (cnt < 3 || kk < .5) for (let j = 0; j < cnt; j++) px.box(pts[j].x - 2, pts[j].y - 2, 4, 4, COL.tinta);
          if (cnt < 3 || kk < .5) px.label(String(cnt), cc[0] + 18, cc[1] - 4, COL.tinta, COL.negro);
          if (cnt >= 3 && kk >= .5) { px.rect(cc[0] - 1, cc[1] - 1, 3, 3, COL.amarillo); bandera(px, Math.round(cc[0]), Math.round(cc[1]) - 2, c, id); }
        });
      }
      // a Simulink (paso 4)
      if (paso >= 4) {
        px.panel(2, 112, 64, 15, COL.azulO, COL.azul); px.text('SIMULINK', 34, 116, COL.tinta, 1, 'center');
        px.text(':18700', 34, 131, COL.azul, 1, 'center');
        px.line(66, 119, 108, 79, COL.azul, 2); px.line(66, 119, 164, 92, COL.azul, 2);
        const k = fase(st, .6, 1.6);
        const r0 = [238, 126], r1 = [MAPA.B[0] + 22, MAPA.B[1] + 4];
        ART.droneTop(px, lerp(r0[0], r1[0], k), lerp(r0[1], r1[1], k), t, COL.ambar);
        if (k > .9) px.label('MAS CERCANO', 200, 132, COL.ambar, COL.negro, 'center');
      }
    },
  });

  // ================================================================== 8. Resultados y límites honestos
  const PIEZAS = [ // ESTANDAR_29NOV.md:97-104 (posición estimada) y objetivos del estándar PID (vuelo_162546)
    { c: 'toma', x: -1.16, y: -1.56, id: 1, n: 27, t1: 3.6 }, { c: 'fuego', x: -0.52, y: -1.47, id: 2, n: 62, t1: 3.3 },
    { c: 'fuego', x: 1.22, y: -1.19, id: 3, n: 112, t1: 16.6 }, { c: 'toma', x: -1.10, y: 1.37, id: 4, n: 27, t1: 49.9 },
    { c: 'fuego', x: 0.30, y: 1.38, id: 5, n: 92, t1: 56.3 }, { c: 'toma', x: 1.01, y: 1.47, id: 6, n: 56, t1: 63.8 },
  ];
  const TUBOS = [[[1.02, 0.41], [0.99, 1.41], [-1.05, 1.37], [-0.27, 0.29]], [[0.47, -0.25], [0.99, -1.41], [-1.17, -1.52]]];
  const msx = y => 68 - y * 36, msy = x => 72 - x * 36; // mapa: +x hacia arriba, +y hacia la izquierda
  DECK.add({
    seccion: SEC, titulo: 'Resultados del 29-nov y límites honestos', layout: 'split', pasos: 3,
    puntos: [
      'En los dos vuelos estándar: <b>6/6 piezas</b> detectadas, sin falsos positivos, y cada una confirmada 0.2–1.3 s después de verla.',
      [1, 'PID: <b>376</b> observaciones aceptadas; CRACKHEAD: <b>361</b>. Cero rechazadas. Confianza media <b>0.922</b> (de 0.900 a 0.948).'],
      [2, 'Frágil: la toma de (−1.10, 1.37) solo se vio en el <b>borde</b> de la imagen. En <code>vuelo_161822</code> no se vio, y otra toma puesta lejos del tubo fue rechazada: quedó en <b>4/6</b>.'],
      [3, 'Falta: el modelo nunca vio fotos del laboratorio, los intrínsecos son nominales y la validación es sintética.'],
    ],
    leyendas: [
      'Seis banderas sobre las seis piezas (estándar PID, vuelo_162546)',
      'Marcador final: 376 y 361 observaciones, 0 rechazadas, confianza 0.922',
      'La toma de la esquina queda en la orilla de lo que ve la cámara',
      'Pendiente: 300–500 fotos reales etiquetadas del laboratorio',
    ],
    notas: '<p>En los dos vuelos que el profesor tomó como estándar, la cadena completa funcionó: cámara, YOLO, rayo, filtros, agrupamiento y Simulink. Ninguna observación fue rechazada y las seis piezas salieron como seis objetivos, sin objetivos fantasma; el número junto a cada pieza es cuántas observaciones juntó en el estándar PID (de 27 a 112). La confianza ronda 0.92: la red está segura, aunque menos que en el sintético, lo cual es lógico porque nunca vio fotos reales del tapete. Ahora lo honesto: la toma de (−1.10, 1.37) solo se vio en la parte baja de la imagen; en vuelo_161822 nunca se vio, y además otra toma quedó lejos del tubo (sus observaciones, a 0.31–0.41 m; mediana 0.38 m) y el filtro rechazó sus 61 observaciones, así que esa misión quedó en 4/6 por cómo se colocaron las piezas. Falta evaluar con fotos etiquetadas del laboratorio (la documentación pide 300–500), medir los intrínsecos reales con get_intrinsics() y tener una validación que no sea sintética. Ya existen los scripts para capturar y etiquetar esas fotos.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      px.rect(2, 2, 132, 140, COL.piso); px.grid(2, 2, 132, 140, 18, COL.rejilla); px.box(2, 2, 132, 140, COL.linea);
      for (const tb of TUBOS) { const P = tb.map(p => [msx(p[1]), msy(p[0])]); px.poly(P, COL.tinta); px.poly(P.map(p => [p[0] + 1, p[1]]), COL.tubo); }
      px.text('+X', 6, 6, COL.grisO); px.arrow(9, 22, 9, 15, COL.grisO);
      const orden = [...PIEZAS].sort((a, b) => a.t1 - b.t1);
      const nVis = paso > 0 ? 6 : clamp(Math.floor(st / 0.45) + 1, 0, 6);
      for (const p of PIEZAS) {
        const x = Math.round(msx(p.y)), y = Math.round(msy(p.x));
        if (p.c === 'fuego') fuegoTop(px, x, y, 2); else tomaTop(px, x, y, 0.5);
      }
      orden.slice(0, nVis).forEach(p => {
        const x = Math.round(msx(p.y)), y = Math.round(msy(p.x));
        const c = p.c === 'fuego' ? C_F : C_T;
        bandera(px, x + (x > 100 ? -14 : 1), y - 3, c, '#' + p.id);
      });
      // derecha: lista de objetivos
      px.text('OBJETIVOS (PID)', 140, 3, COL.teal);
      PIEZAS.forEach(p => {
        const vis = orden.indexOf(p) < nVis;
        px.text(`#${p.id} ${p.c.toUpperCase()}`, 140, 13 + (p.id - 1) * 9, vis ? (p.c === 'fuego' ? C_F : C_T) : COL.rejilla);
        px.text(`N=${p.n}`, 252, 13 + (p.id - 1) * 9, vis ? COL.tinta : COL.rejilla, 1, 'right');
      });
      if (paso >= 1) {
        const k = paso > 1 ? 1 : fase(st, 0, 1.5);
        px.rect(140, 67, 112, 1, COL.linea);
        px.text(`PID ${Math.round(376 * k)}`, 140, 71, COL.tinta); px.text(`CRACK ${Math.round(361 * k)}`, 252, 71, COL.tinta, 1, 'right');
        px.text('RECHAZADAS 0', 140, 81, COL.verde);
        px.text('CONF MEDIA 0.922', 140, 91, COL.ambar);
        for (let i = 0; i < 6; i++) estrella(px, 145 + i * 11, 105, k > (i + 1) / 7 ? COL.amarillo : COL.rejilla);
        px.text('6/6', 252, 102, COL.amarillo, 1, 'right');
      }
      if (paso >= 2) {
        const p = PIEZAS[3], x = msx(p.y), y = msy(p.x);
        const k = fase(st, 0, .8);
        // huella de la cámara del explorador (1.48 m x 1.11 m a 1.5 m): la toma cae en su orilla de abajo
        const fw = 53, fh = 40, fx = x - 18, fy = y + 2 - fh;
        px.box(fx, fy, fw, Math.round(fh * k), COL.amarillo);
        px.rect(fx + 1, fy + 1, fw - 2, Math.round(fh * k) - 2, 'rgba(255,224,102,0.08)');
        if (k > .8) {
          ART.droneTop(px, fx + fw / 2 + 4, fy + 12, t, COL.teal);
          bandera(px, Math.round(x) + 1, Math.round(y) - 3, C_T, '#4');
          if (Math.sin(t * 6) > -0.4 || paso > 2) px.circle(x, y, 5, COL.rojo);
          px.label('BORDE', x + 18, y + 8, COL.rojo, COL.negro);
        }
        px.text('VUELO 161822: 4/6', 140, 116, COL.rojo);
      }
      if (paso >= 3) {
        candado(px, 140, 125); px.text('FALTAN FOTOS LAB', 150, 126, COL.ambar);
        px.rect(140, 137, 66, 4, COL.panel); px.rect(140, 137, 18, 4, COL.ambar);
        px.text('300-500', 252, 135, COL.grisO, 1, 'right');
      }
    },
  });
})();
