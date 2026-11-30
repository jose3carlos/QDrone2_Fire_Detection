// 10 Origen · 01 El reto: tomas clandestinas y fuegos; la mision en una frase; la arena del laboratorio
(() => {
  const PISO = 124;              // y del piso en el laboratorio
  const M = 50;                  // escala lateral: 1 m = 50 px (la arena de 3 m mide 150 px)
  const AX0 = 53, AX1 = 203;     // borde de la arena
  const YE = PISO - 1.5 * M;     // explorador a 1.5 m
  const YR = PISO - 0.75 * M;    // respondedor a 0.75 m (altura vigente)
  const PIEZAS = [{ x: 78, c: 'FUEGO' }, { x: 128, c: 'TOMA' }, { x: 178, c: 'FUEGO' }];
  const E0 = 72, E1 = 168, R_HOME = 200;

  // pieza impresa: fuego (base roja + flama amarilla) o valvula roja abrazada al tubo
  function pieza(px, p) {
    const x = p.x, b = PISO;
    if (p.c === 'FUEGO') {
      px.rect(x - 4, b - 3, 9, 3, COL.rojo);
      px.rect(x - 2, b - 6, 5, 3, COL.amarillo); px.rect(x - 1, b - 9, 3, 3, COL.amarillo); px.dot(x, b - 10, COL.amarillo);
      px.dot(x - 3, b - 5, COL.rojo); px.dot(x + 3, b - 6, COL.rojo);
    } else {
      px.rect(x - 2, b - 8, 5, 5, COL.rojo); px.rect(x, b - 11, 1, 3, COL.gris); px.rect(x - 3, b - 12, 7, 1, COL.rojo);
      px.rect(x - 3, b - 4, 7, 1, COL.rojo);
    }
  }

  // mundo real: ducto con toma clandestina y fuego
  function real(px, t) {
    px.clear(COL.noche); px.stars(t, 50, 2);
    for (let x = 0; x < 256; x++) { const h = 10 + Math.round(6 * Math.sin(x * 0.03) + 4 * Math.sin(x * 0.11)); px.rect(x, 112 - h, 1, h, COL.piso); }
    px.rect(0, 112, 256, 32, COL.cafe);
    for (let i = 0; i < 60; i++) px.dot((i * 37) % 256, 114 + (i * 13) % 28, COL.cafeC);
    for (let x = 20; x < 256; x += 48) px.rect(x, 104, 4, 8, COL.cafeC);
    px.rect(0, 92, 256, 12, COL.tubo); px.rect(0, 92, 256, 2, COL.tinta); px.rect(0, 101, 256, 3, COL.tuboO);
    for (let x = 44; x < 256; x += 64) px.rect(x, 91, 2, 14, COL.tuboO);
    // toma: valvula, manguera y bidon
    ART.toma(px, 92, 92, t);
    px.poly([[92, 82], [82, 78], [62, 84], [48, 100]], COL.cafeC);
    px.rect(36, 100, 13, 12, COL.azulO); px.rect(36, 104, 13, 1, COL.azul); px.rect(40, 98, 4, 2, COL.grisO);
    // fuego con humo
    for (let i = 0; i < 4; i++) { const k = ((t * 0.35 + i / 4) % 1); px.circle(176 + Math.sin(t + i) * 3 + k * 10, 66 - k * 46, 2 + Math.round(k * 4), COL.grisO); }
    ART.fire(px, 170, 91, t, 1.8); ART.fire(px, 181, 91, t + 0.4, 1.3);
    px.text('DUCTO DE COMBUSTIBLE', 128, 4, COL.gris, 1, 'center');
    px.line(92, 70, 92, 80, COL.rojo); px.label('TOMA CLANDESTINA', 92, 60, COL.rojo, COL.negro, 'center');
    px.label('FUEGO', 216, 70, COL.naranja, COL.negro, 'center'); px.line(200, 74, 188, 78, COL.naranja);
    px.text('DIFICIL DE VIGILAR A PIE', 128, 128, COL.amarillo, 1, 'center');
  }

  // laboratorio: arena, OptiTrack, tubo de PVC y piezas impresas
  function lab(px, t, paso, st) {
    px.clear(COL.noche);
    px.grid(0, 0, 256, PISO, 16, 'rgba(38,47,82,0.45)');
    px.rect(0, PISO, 256, 20, COL.piso);
    for (let x = AX0; x <= AX1; x += 15) px.rect(x, PISO, 1, 4, COL.rejilla);
    px.rect(AX0, PISO, AX1 - AX0, 1, COL.linea);
    // tubo de PVC (de lado se ve como una franja blanca sobre el tapete)
    px.rect(AX0 + 6, PISO - 3, AX1 - AX0 - 12, 3, COL.tinta); px.rect(AX0 + 6, PISO - 1, AX1 - AX0 - 12, 1, COL.gris);
    PIEZAS.forEach(p => pieza(px, p));
    // camaras OptiTrack con sus rayos infrarrojos
    const cams = [[4, 4], [60, 4], [187, 4], [243, 4]];
    const objetivos = paso >= 2 ? [[eX(paso, st), YE + 2], [rPos(paso, st)[0], YR + 2]] : [[128, 100]];
    cams.forEach(([cx, cy], i) => {
      ART.optitrack(px, cx, cy, t + i * 0.7);
      if (Math.sin(t * 4 + i) > -0.4 || t === 0) objetivos.forEach(o => px.line(cx + 4, cy + 9, o[0], o[1], 'rgba(255,77,94,0.20)', 3));
    });
    px.text('OPTITRACK: 6 CAMARAS', 128, 16, COL.rojo, 1, 'center');
    // cota de la arena
    px.line(AX0, 135, AX1, 135, COL.gris); px.rect(AX0, 132, 1, 7, COL.gris); px.rect(AX1, 132, 1, 7, COL.gris);
    px.label('ARENA 3 X 3 M', 128, 132, COL.tinta, COL.piso, 'center');
    if (paso === 1) {
      const a = ease.out((st - 0.9) / 0.5);
      if (a > 0) {
        px.label('TUBO PVC 3/4"', 100, 92, COL.tinta, COL.negro, 'center'); px.line(100, 102, 100, PISO - 5, COL.tinta, 2);
        px.label('PIEZAS IMPRESAS 3D', 170, 66, COL.amarillo, COL.negro, 'center');
        px.line(170, 76, 178, PISO - 13, COL.amarillo, 2); px.line(160, 76, 130, PISO - 14, COL.amarillo, 2);
      }
    }
    // regla de alturas
    if (paso >= 2) {
      px.line(46, PISO, 46, YE, COL.linea);
      px.rect(43, YE, 4, 1, COL.teal); px.text('1.5M', 41, YE - 3, COL.teal, 1, 'right');
      px.rect(43, YR, 4, 1, COL.ambar); px.text('0.75M', 41, YR - 3, COL.ambar, 1, 'right');
    }
  }

  // posicion del explorador
  function eX(paso, st) {
    if (paso === 2) return lerp(E0, E1, ease.inout(st / 6));
    return lerp(E1, E0, ease.inout(st / 4));   // paso 3: termina la ruta y regresa a su home
  }
  // agenda del respondedor: siempre el pendiente mas cercano (178, luego 128, luego 78)
  const ORDEN = [2, 1, 0], VEL = 40, TMARK = 3;
  function agenda() {
    const a = []; let x = R_HOME, t0 = 0.4;
    ORDEN.forEach(i => { const d = Math.abs(PIEZAS[i].x - x), tv = Math.max(0.5, d / VEL); a.push({ i, x0: x, t0, t1: t0 + tv, t2: t0 + tv + TMARK }); x = PIEZAS[i].x; t0 += tv + TMARK + 0.3; });
    return a;
  }
  const AG = agenda();
  function rPos(paso, st) {
    if (paso < 3) return [R_HOME, null];
    for (const g of AG) {
      if (st < g.t0) return [g.x0, null];
      if (st < g.t1) return [lerp(g.x0, PIEZAS[g.i].x, ease.inout((st - g.t0) / (g.t1 - g.t0))), { g, viaje: true }];
      if (st < g.t2) return [PIEZAS[g.i].x, { g, marca: (st - g.t1) / TMARK }];
    }
    return [PIEZAS[AG[AG.length - 1].i].x, null];
  }

  DECK.add({
    seccion: 'Origen',
    titulo: 'El reto: huachicol y fuegos en ductos',
    layout: 'split',
    puntos: [
      'Una <b>toma clandestina</b> (huachicol) es una válvula ilegal para robar combustible de un ducto; puede acabar en <b>fuego</b>.',
      [1, 'En el lab: arena de <b>3 × 3 m</b>, tubo de <b>PVC</b> en N invertida, piezas <b>impresas en 3D</b> y <b>OptiTrack</b> en vez de GPS.'],
      [2, '<b>Explorador</b>: recorre el tubo a <b>1.5 m</b>; su cámara mira abajo y manda video; YOLO detecta en la estación.'],
      [3, '<b>Respondedor</b>: a <b>0.75 m</b>, va al pendiente <b>más cercano</b> y lo marca con 3 s de hover.'],
    ],
    html: '<div class="tarjeta" data-paso="3"><h4>LA MISIÓN EN UNA FRASE</h4>Uno busca con la cámara; el otro va a cada hallazgo y lo marca 3 s.</div>',
    pasos: 3,
    leyendas: [
      'Paso 0: el problema real, tomas clandestinas y fuegos en un ducto',
      'Paso 1: en el lab: arena 3 x 3 m, OptiTrack, tubo PVC y piezas 3D',
      'Paso 2: el explorador vuela a 1.5 m; la estación detecta con YOLO',
      'Paso 3: el respondedor va al más cercano a 0.75 m y lo marca 3 s',
    ],
    notas: '<p>El proyecto parte de un problema real de México: las tomas clandestinas en los ductos de combustible, el famoso huachicol, y los incendios que pueden provocar. Vigilar kilómetros de ducto a pie es lento y peligroso, así que la idea es mandar drones.</p>' +
      '<p>En el laboratorio lo reducimos a una maqueta: una arena de 3 × 3 m, un tubo de PVC de 3/4 de pulgada en forma de N invertida y piezas que nosotros diseñamos e imprimimos en 3D (tres fuegos y tres válvulas). Como adentro no hay GPS, la posición de cada dron la mide OptiTrack con 6 cámaras infrarrojas.</p>' +
      '<p>La misión en una frase: el explorador busca con la cámara y el respondedor va a cada hallazgo y lo marca. El explorador vuela a 1.5 m y su cámara solo manda video: la estación detecta con YOLO; el respondedor vuela a 0.75 m, escoge siempre el objetivo pendiente más cercano (no una fila por orden de llegada) y se queda 3 s encima para marcarlo.</p>',
    escena(px, t, paso, st) {
      const ctx = px.ctx;
      if (paso === 0) { real(px, t); return; }
      lab(px, t, paso, st);
      // explorador y deteccion
      if (paso >= 2) {
        const xe = eX(paso, st), ye = YE + Math.round(Math.sin(t * 2) * 1);
        const xMax = paso === 2 ? xe : E1;
        const half = 39; // medio ancho del campo de vision en el piso a 1.5 m (HFOV ~55°)
        if (paso === 2) for (let i = 0; i < PISO - ye - 8; i++) { const w = i * half / (PISO - ye - 8); px.rect(xe - w, ye + 7 + i, 2 * w + 1, 1, 'rgba(255,224,102,0.10)'); }
        PIEZAS.forEach((p, i) => {
          if (xMax < p.x - 30) return;
          const y0 = p.c === 'FUEGO' ? PISO - 13 : PISO - 15;
          px.box(p.x - 7, y0, 15, PISO - y0 + 2, COL.verde);
          px.text(p.c, p.x, y0 - 9, COL.verde, 1, 'center');
        });
        ART.droneSide(px, xe, ye, t, COL.teal, { cam: true, label: 'EXPLORADOR' });
      }
      // respondedor
      if (paso >= 2) {
        const [xr, est] = rPos(paso, st), yr = YR + Math.round(Math.sin(t * 2.4 + 1) * 1);
        // objetivos ya marcados
        if (paso === 3) AG.forEach(g => { if (st >= g.t2) ART.check(px, PIEZAS[g.i].x + 10, PISO - 11, COL.verde); });
        if (est && est.viaje) px.line(xr, yr + 7, PIEZAS[est.g.i].x, PISO - 16, COL.ambar, 2);
        ART.droneSide(px, xr, yr, t + 0.3, COL.ambar, { label: 'RESPONDEDOR', labelColor: COL.ambar });
        if (est && est.marca != null) {
          px.rect(xr - 9, yr + 8, 19, 3, COL.negro); px.rect(xr - 8, yr + 9, Math.round(17 * clamp(est.marca, 0, 1)), 1, COL.ambar);
          px.label('MARCA 3 S', xr, yr - 22, COL.ambar, COL.negro, 'center');
        }
      }
      // cortinilla del paso 0 al 1 (el ducto real se convierte en la maqueta)
      if (paso === 1) {
        const w = Math.round(ease.inout(st / 1.2) * px.W);
        if (w < px.W) {
          ctx.save(); ctx.beginPath(); ctx.rect(w, 0, px.W - w, px.H); ctx.clip(); real(px, t); ctx.restore();
          px.rect(w, 0, 2, px.H, COL.amarillo);
        }
      }
    },
  });
})();
