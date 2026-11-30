// 20 Arquitectura: el mapa de enlaces, OptiTrack, el paquete tierra -> dron, el puente :18700 con acuse,
// y el arranque con INICIAR_DUAL.bat + caja negra. Fuente: investigacion/arquitectura.md y critico.md (slide 15).
(() => {
  const SEC = 'Arquitectura';

  // ------------------------------------------------------------------ utilidades propias
  // avance de un elemento que aparece en el paso k (0 antes, 0..1 durante, 1 despues)
  const prog = (paso, k, st, dur = 0.8) => (paso > k ? 1 : paso < k ? 0 : ease.out(st / dur));
  // tramo [a, b] de st convertido a 0..1 (para animaciones con varias fases dentro de un paso)
  const fase = (paso, k, st, a, b) => (paso > k ? 1 : paso < k ? 0 : ease.inout((st - a) / (b - a)));
  function alpha(px, a, fn) {
    const c = px.ctx, g = c.globalAlpha; c.globalAlpha = g * a;
    try { fn(); } finally { c.globalAlpha = g; }
  }
  // polilinea dibujada solo hasta la fraccion f
  function polyPart(px, pts, f, c, dash = 0) {
    if (f <= 0) return;
    if (f >= 1) { px.poly(pts, c, dash); return; }
    const seg = []; let L = 0;
    for (let i = 1; i < pts.length; i++) { const d = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]); seg.push(d); L += d; }
    let rem = f * L;
    for (let i = 0; i < seg.length && rem > 0; i++) {
      const k = Math.min(1, rem / seg[i]);
      px.line(pts[i][0], pts[i][1], lerp(pts[i][0], pts[i + 1][0], k), lerp(pts[i][1], pts[i + 1][1], k), c, dash);
      rem -= seg[i];
    }
  }
  // cuadrito S (servidor) o C (cliente)
  function badge(px, s, x, y, c) { px.rect(x - 4, y - 4, 9, 9, COL.negro); px.box(x - 4, y - 4, 9, 9, c); px.text(s, x - 2, y - 3, c); }
  // n paquetes que recorren una polilinea en ciclo
  function flow(px, pts, t, speed, n, draw) {
    for (let i = 0; i < n; i++) { const s = (((t * speed + i / n) % 1) + 1) % 1; const p = px.along(pts, s); draw(p[0], p[1], i, s); }
  }
  function sobre(px, x, y, c, edge = COL.negro) { // sobre de 12x8 centrado en (x, y)
    x = Math.round(x - 6); y = Math.round(y - 4);
    px.rect(x, y, 12, 8, c); px.box(x, y, 12, 8, edge);
    px.line(x, y, x + 5, y + 4, edge); px.line(x + 11, y, x + 6, y + 4, edge);
  }
  function candado(px, x, y, c) { px.box(x + 1, y, 5, 4, c); px.rect(x, y + 3, 7, 5, c); px.dot(x + 3, y + 5, COL.negro); }
  function corazon(px, x, y, c) {
    px.rect(x, y, 2, 1, c); px.rect(x + 3, y, 2, 1, c); px.rect(x, y + 1, 5, 1, c); px.rect(x + 1, y + 2, 3, 1, c); px.dot(x + 2, y + 3, c);
  }
  // celda de un paquete: caja con 1-2 letras centradas
  function celda(px, x, y, w, h, s, c, fill = COL.noche) {
    px.rect(x, y, w, h, fill); px.box(x, y, w, h, c);
    px.text(s, x + w / 2, y + Math.floor((h - 7) / 2), fill === COL.noche ? c : COL.negro, 1, 'center');
  }
  // corchete bajo un grupo de celdas con su nombre
  function corchete(px, x0, x1, y, c, s, align = 'center') {
    px.rect(x0, y, x1 - x0 + 1, 1, c); px.rect(x0, y - 2, 1, 2, c); px.rect(x1, y - 2, 1, 2, c);
    if (s) px.text(s, align === 'left' ? x0 : (x0 + x1) / 2, y + 3, c, 1, align);
  }

  // ================================================================== 1. el mapa
  const M = {
    L1: [[126, 6], [172, 6], [172, 44]],                 // OptiTrack -> tierra
    L2: [[150, 54], [58, 54]],                            // :18001 tierra -> dron 1
    L3: [[150, 78], [122, 78], [122, 90], [98, 90]],      // :18002 tierra -> dron 2
    L4a: [[208, 57], [250, 57]],                          // :18700 telemetria -> Python
    L4b: [[250, 73], [208, 73]],                          // :18700 comandos -> Simulink
    L5: [[44, 45], [44, 24], [280, 24], [280, 44]],       // :18800 video, dron 1 -> estacion
    L6: [[310, 66], [340, 66]],                           // :8080 estacion -> navegador
  };
  const FICHA = [
    { c: COL.tinta, l: ['EL MAPA: QUIEN LE HABLA A QUIEN', 'S = SERVIDOR: ESCUCHA EN UN PUERTO', 'C = CLIENTE: SE CONECTA A ESE PUERTO', 'AVANZA PARA ENCENDER CADA ENLACE'] },
    { c: COL.gris, l: ['OPTITRACK -> TIERRA (NO ES TCP)', 'EL BLOQUE USA LA API DE MOTIVE', '14 VALORES (2 DRONES X 7) A 100 HZ', 'BASE DEL CURSO: 1 DRON; AGREGAMOS EL 2'] },
    { c: COL.ambar, l: [':18001 Y :18002   S = PC   C = DRON', 'PID: 16 DOUBLES IDA A 1 KHZ, 1 ECO', 'CRACKHEAD Y MPC: 24 IDA, 8 VUELTA', ':18001 DEL CURSO, :18002 NUESTRA COPIA'] },
    { c: COL.verde, l: [':18700   S = SIMULINK   C = PYTHON', '-> 64 DOUBLES (512 B) A 50 HZ', '<- 32 DOUBLES (256 B) A 20 HZ', 'NUESTRO. CORRE DENTRO DE LA MISMA PC'] },
    { c: COL.teal, l: [':18800   S = DRON 1   C = ESTACION', 'AL REVES: AQUI EL DRON ESCUCHA', 'JPEG 640X480, ~9 FPS MEDIDOS', 'VISION -> OBJETIVOS DE REGRESO (:18700)'] },
    { c: COL.verde, l: [':8080   S = ESTACION   C = NAVEGADOR', 'WEBSOCKET: EL ESTADO 15 VECES POR S', 'VIDEO MJPEG Y BOTONES (POST /API/CMD)', 'SOLO MUESTRA Y MANDA BOTONES'] },
  ];

  DECK.add({
    seccion: SEC,
    titulo: 'El mapa: quién le habla a quién',
    layout: 'wide',
    pasos: 5,
    puntos: [
      'Regla: el que <b>escucha</b> en un puerto es el <b>servidor (S)</b>; el que <b>llama</b> es el <b>cliente (C)</b>. Gris = código base del curso.',
      [2, 'PC → drones por <code>:18001</code> (curso) y <code>:18002</code> (copia): con PID, 16 doubles de ida a 1 kHz y 1 de eco; MPC y crackhead: 24 y 8.'],
      [3, 'Simulink ↔ Python por <code>:18700</code>, en la misma PC: 64 doubles a 50 Hz de ida y 32 a 20 Hz de vuelta.'],
      [4, 'El video va al revés: la Jetson del dron 1 <b>sirve</b> JPEG en <code>:18800</code> y la estación llama. La UI vive en <code>:8080</code>.'],
    ],
    leyendas: [
      'Las piezas: arena con OptiTrack, PC de tierra, estación y navegador',
      'Paso 1: OptiTrack entra a Simulink por la API de Motive (sin red)',
      'Paso 2: la PC escucha en :18001/:18002; cada dron llama y hace eco',
      'Paso 3: puente :18700; Simulink es servidor y Python cliente',
      'Paso 4: el dron 1 sirve el video en :18800; visión regresa objetivos',
      'Paso 5: la UI en :8080 solo muestra y manda botones',
    ],
    notas: '<p>Este es el mapa completo antes de ver cada pieza. A la izquierda está la arena con las cámaras OptiTrack y los dos drones; al centro, la PC de tierra con Simulink, que corre a 1 kHz; a la derecha, la estación en Python y el navegador.</p>' +
      '<p>Cada vez que avanzo se enciende una conexión con su puerto. Marcamos quién es servidor (S, el que abre el puerto y espera) y quién es cliente (C, el que se conecta). Lo gris es el código base del curso (el paquete Equipo2, basado en el ejemplo de Quanser); lo de color lo agregamos nosotros.</p>' +
      '<p>OptiTrack no viaja por la red: el bloque de Simulink usa la API de Motive. La PC escucha en 18001 y 18002 y cada dron se conecta; el 18002 es una copia del 18001 para el segundo dron. El puente 18700 une Simulink con Python dentro de la misma PC. Ojo con el video: no usa los servidores del curso; ahí el dron escucha en 18800 y la estación se conecta, y ese canal es nuestro.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.stars(t, 30, 7);
      // arena, camaras y drones
      px.rect(0, 120, 128, 24, COL.piso); px.grid(0, 120, 128, 24, 8, COL.rejilla);
      px.text('ARENA', 64, 132, COL.grisO, 1, 'center');
      ART.optitrack(px, 3, 3, t); ART.optitrack(px, 116, 3, t + 1);
      px.text('OPTITRACK', 64, 4, COL.gris, 1, 'center');
      const ray = 'rgba(255,77,94,0.25)';
      px.line(7, 10, 42, 47, ray, 2); px.line(7, 10, 82, 86, ray, 2); px.line(120, 10, 47, 47, ray, 2); px.line(120, 10, 87, 86, ray, 2);
      ART.droneSide(px, 44, 50, t, COL.teal, { cam: true });
      px.text('EXPLORADOR', 44, 60, COL.teal, 1, 'center');
      ART.droneSide(px, 84, 89, t + 0.3, COL.ambar);
      px.text('RESPONDEDOR', 84, 99, COL.ambar, 1, 'center');
      // leyenda de origen
      px.text('GRIS = BASE DEL CURSO', 382, 3, COL.gris, 1, 'right');
      px.text('COLOR = NUESTRO', 382, 12, COL.tinta, 1, 'right');
      [COL.ambar, COL.verde, COL.teal].forEach((c, i) => px.rect(274 + i * 5, 13, 4, 5, c));
      // "misma PC" (paso 3)
      const fpc = prog(paso, 3, st);
      if (fpc > 0) alpha(px, fpc, () => {
        px.poly([[144, 37], [316, 37], [316, 92], [144, 92], [144, 37]], COL.azulO, 2);
        px.label('MISMA PC', 230, 31, COL.azul, COL.noche, 'center');
      });
      // nodos
      px.panel(150, 44, 58, 42, COL.panel, COL.azul);
      px.text('TIERRA', 179, 48, COL.azul, 1, 'center');
      px.text('SIMULINK', 179, 58, COL.tinta, 1, 'center');
      px.text('1 KHZ', 179, 72, COL.gris, 1, 'center');
      px.panel(250, 44, 60, 42, COL.panel, COL.verde);
      px.text('ESTACION', 280, 48, COL.verde, 1, 'center');
      px.text('PYTHON', 280, 58, COL.tinta, 1, 'center');
      const vis = paso >= 4;
      px.rect(258, 69, 44, 12, COL.noche); px.box(258, 69, 44, 12, vis ? COL.amarillo : COL.grisO);
      px.text('VISION', 280, 72, vis ? COL.amarillo : COL.grisO, 1, 'center');
      px.panel(340, 52, 42, 28, COL.negro, paso >= 5 ? COL.verde : COL.gris);
      px.rect(341, 53, 40, 3, COL.grisO);
      px.grid(343, 59, 36, 18, 6, COL.rejilla);
      px.rect(353, 64, 2, 2, COL.teal); px.rect(367, 70, 2, 2, COL.ambar);
      px.text('NAVEGADOR', 383, 43, COL.gris, 1, 'right');

      // enlaces: se dibujan al llegar a su paso (el activo, mas grueso)
      const enlace = (k, pts, c) => {
        const f = prog(paso, k, st);
        if (f <= 0) return false;
        polyPart(px, pts, f, c);
        if (paso === k) polyPart(px, pts.map(p => [p[0] + 1, p[1] + 1]), f, c);
        return f >= 1;
      };
      // 1. OptiTrack (API de Motive, no TCP)
      if (enlace(1, M.L1, COL.gris)) {
        px.arrow(172, 38, 172, 44, COL.gris);
        flow(px, M.L1, t, 0.6, 4, (x, y) => px.rect(x - 1, y - 1, 3, 3, COL.tinta));
        px.text('MOTIVE 100 HZ', 176, 9, COL.gris);
      }
      // 2. :18001 y :18002
      const ok2a = enlace(2, M.L2, COL.gris), ok2b = enlace(2, M.L3, COL.ambar);
      if (ok2a && ok2b) {
        flow(px, M.L2, t, 0.5, 3, (x, y) => ART.packet(px, x, y, COL.gris));
        flow(px, [M.L2[1], M.L2[0]], t + 0.17, 0.5, 2, (x, y) => px.rect(x - 1, y - 1, 2, 2, COL.tinta));
        flow(px, M.L3, t, 0.45, 3, (x, y) => ART.packet(px, x, y, COL.ambar));
        flow(px, M.L3.slice().reverse(), t + 0.2, 0.45, 2, (x, y) => px.rect(x - 1, y - 1, 2, 2, COL.tinta));
        px.label(':18001', 104, 44, COL.gris, COL.noche, 'center');
        px.label(':18002', 146, 66, COL.ambar, COL.noche, 'right');
        badge(px, 'S', 145, 54, COL.gris); badge(px, 'C', 63, 54, COL.gris);
        badge(px, 'S', 145, 78, COL.ambar); badge(px, 'C', 104, 90, COL.ambar);
      }
      // 3. :18700
      const ok3 = enlace(3, M.L4a, COL.verde) & enlace(3, M.L4b, COL.verde);
      if (ok3) {
        flow(px, M.L4a, t, 0.9, 2, (x, y) => ART.packet(px, x, y, COL.verde));
        flow(px, M.L4b, t, 0.4, 1, (x, y) => px.rect(x - 1, y - 1, 3, 3, COL.verde));
        px.label(':18700', 229, 46, COL.verde, COL.noche, 'center');
        badge(px, 'S', 213, 65, COL.verde); badge(px, 'C', 245, 65, COL.verde);
      }
      // 4. :18800 video (el dron es el servidor) y objetivos de regreso
      if (enlace(4, M.L5, COL.teal)) {
        flow(px, M.L5, t, 0.22, 4, (x, y) => { px.rect(x - 3, y - 2, 6, 5, COL.teal); px.box(x - 3, y - 2, 6, 5, COL.tinta); });
        px.label(':18800 JPEG', 110, 15, COL.teal, COL.noche, 'center');
        badge(px, 'S', 44, 38, COL.teal); badge(px, 'C', 280, 38, COL.teal);
        if (ok3) flow(px, M.L4b, t + 0.5, 0.4, 1, (x, y) => px.circle(x, y, 2, COL.amarillo));
        if (paso === 4) px.label('OBJETIVOS', 229, 88, COL.amarillo, COL.noche, 'center');
      }
      // 5. :8080
      if (enlace(5, M.L6, COL.verde)) {
        flow(px, M.L6, t, 1.0, 2, (x, y) => px.rect(x - 1, y - 1, 3, 3, COL.verde));
        px.text(':8080', 325, 73, COL.verde, 1, 'center');
        badge(px, 'S', 316, 66, COL.verde); badge(px, 'C', 334, 66, COL.verde);
      }
      // ficha del paso
      const F = FICHA[paso];
      px.panel(130, 98, 252, 44, COL.negro, F.c);
      F.l.forEach((s, i) => px.text(s, 135, 102 + i * 9, i === 0 ? F.c : COL.tinta));
    },
  });

  // ================================================================== 2. OptiTrack -> pose
  const CAMS = [[6, 14], [59, 14], [112, 14], [6, 131], [59, 131], [112, 131]];
  const D1 = [44, 64], D2 = [88, 102];
  const MK1 = [[-4, -11], [9, -5], [6, 9], [-8, 7], [-11, -3]];
  const MK2 = [[-7, -10], [10, -8], [8, 6], [-2, 11], [-11, 1]];
  function droneArriba(px, cx, cy, t, c) { // dron de arriba, mas grande que ART.droneTop
    px.line(cx - 9, cy - 9, cx + 9, cy + 9, COL.grisO); px.line(cx - 9, cy + 9, cx + 9, cy - 9, COL.grisO);
    px.rect(cx - 3, cy - 3, 7, 7, c);
    const g = Math.floor(t * 14) % 2 ? COL.grisO : COL.gris;
    for (const [dx, dy] of [[-9, -9], [9, -9], [-9, 9], [9, 9]]) px.circle(cx + dx, cy + dy, 4, g);
  }
  const CELDAS_OT = ['X', 'Y', 'Z', 'RO', 'PI', 'YA', 'OK'];

  DECK.add({
    seccion: SEC,
    titulo: 'OptiTrack: de bolitas reflejantes a pose',
    layout: 'split',
    pasos: 3,
    puntos: [
      '6 cámaras infrarrojas a 120 Hz ven bolitas reflejantes. Cada dron es un <b>rigid body</b> de 5 marcadores: Dron1 y Dron2.',
      [1, 'El bloque <b>OptiTrack Trackables</b> de QUARC usa la API de Motive (Motive debe estar <b>cerrado</b>) y lee a 100 Hz.'],
      [1, 'Entrega <b>14 valores</b>: 2 × [x y z roll pitch yaw isTracking]. Un Rate Transition lo pasa a 1 kHz.'],
      [2, 'Motive tiene Y arriba y la arena (marco RSF) Z arriba, así que se rotan los ejes: <code>x=−z<sub>M</sub></code> <code>y=−x<sub>M</sub></code> <code>z=y<sub>M</sub></code>.'],
      [3, '<b>bias_z</b> resta la altura del pivote para que en el piso z ≈ 0: −0.111 m en el dron 1 y −0.114 m en el dron 2.'],
    ],
    leyendas: [
      'Las cámaras ven 5 bolitas por dron: cada patrón es un rigid body',
      'El bloque de Simulink lee la API de Motive: 14 números a 100 Hz',
      'Cambio de marco: Motive (Y arriba) al marco RSF de la arena (Z arriba)',
      'bias_z: con el dron en el piso, la z medida baja a 0',
    ],
    notas: '<p>OptiTrack es como un GPS de interiores. Las cámaras infrarrojas ven las bolitas reflejantes y Motive calcula la posición y la orientación de cada rigid body, que es el patrón de bolitas pegado a cada dron.</p>' +
      '<p>El modelo base del curso tenía un solo rigid body; nosotros pusimos los IDs [1 2], así que el bloque entrega 14 números, 7 por dron. Como usa la API de Motive con los archivos .cal y .motive, la aplicación Motive tiene que estar cerrada.</p>' +
      '<p>Motive mide con Y hacia arriba y la arena usa Z hacia arriba, así que el modelo rota los ejes. Luego Measurement Conditioning le resta a z la altura del pivote: el original restaba 0.07 m y hoy restamos 0.111 y 0.114 m, medidos con los drones en el piso.</p>' +
      '<p>Anécdota del 29-nov: los dos drones tenían un triángulo de marcadores casi idéntico (0.7 mm de diferencia) y OptiTrack los confundía; se movieron 2 marcadores del dron 2.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // arena vista de arriba
      px.rect(4, 22, 120, 108, COL.piso); px.grid(4, 22, 120, 108, 12, COL.rejilla);
      px.text('6 CAMARAS A 120 HZ', 64, 4, COL.gris, 1, 'center');
      CAMS.forEach(([x, y], i) => ART.optitrack(px, x, y, t + i));
      droneArriba(px, D1[0], D1[1], t, COL.teal);
      droneArriba(px, D2[0], D2[1], t + 0.3, COL.ambar);
      const m1 = MK1.map(([dx, dy]) => [D1[0] + dx, D1[1] + dy]), m2 = MK2.map(([dx, dy]) => [D2[0] + dx, D2[1] + dy]);
      // rayos de una camara a la vez
      const ci = Math.floor(t * 2.5) % CAMS.length, cam = CAMS[ci];
      for (const p of m1.concat(m2)) px.line(cam[0] + 4, cam[1] + 3, p[0], p[1], 'rgba(255,77,94,0.55)', 2);
      // constelaciones (rigid bodies)
      const fr = prog(paso, 0, st, 1.2);
      polyPart(px, m1.concat([m1[0]]), fr, COL.teal);
      polyPart(px, m2.concat([m2[0]]), fr, COL.ambar);
      for (const p of m1.concat(m2)) { px.rect(p[0] - 1, p[1] - 1, 3, 3, COL.negro); px.rect(p[0] - 1, p[1] - 1, 2, 2, COL.tinta); }
      px.label('DRON1', D1[0], D1[1] - 25, COL.teal, COL.noche, 'center');
      px.label('DRON2', D2[0] + 4, D2[1] - 24, COL.ambar, COL.noche, 'center');

      // A) bloque OptiTrack Trackables (paso 1)
      const fa = prog(paso, 1, st, 1.2);
      alpha(px, paso >= 1 ? 1 : 0.3, () => {
        px.panel(130, 2, 124, 44, COL.panel, paso >= 1 ? COL.azul : COL.linea);
        px.text('BLOQUE OPTITRACK', 192, 5, COL.tinta, 1, 'center');
        px.text('API MOTIVE, 100 HZ', 192, 14, COL.gris, 1, 'center');
        px.text('D1', 133, 25, COL.teal); px.text('D2', 133, 35, COL.ambar);
        const n = paso >= 1 ? Math.floor(fa * 14 + 0.001) : 0;
        for (let r = 0; r < 2; r++) for (let i = 0; i < 7; i++) {
          const on = r * 7 + i < n, c = r ? COL.ambar : COL.teal;
          celda(px, 148 + i * 15, 23 + r * 10, 14, 9, on ? CELDAS_OT[i] : '', on ? c : COL.linea, on ? c : COL.noche);
        }
      });
      if (paso === 1) {
        flow(px, [[50, 54], [126, 27], [146, 27]], t, 0.8, 3, (x, y) => px.rect(x - 1, y - 1, 2, 2, COL.teal));
        flow(px, [[94, 94], [126, 38], [146, 38]], t + 0.3, 0.8, 3, (x, y) => px.rect(x - 1, y - 1, 2, 2, COL.ambar));
      }

      // B) cambio de marco (paso 2)
      const fb = prog(paso, 2, st, 1.2);
      alpha(px, paso >= 2 ? 1 : 0.3, () => {
        px.panel(130, 50, 124, 54, COL.panel, paso >= 2 ? COL.azul : COL.linea);
        px.text('MOTIVE', 154, 53, COL.gris, 1, 'center');
        px.text('RSF', 226, 53, COL.gris, 1, 'center');
        // Motive: X derecha, Y arriba, Z hacia ti
        px.arrow(154, 78, 168, 78, COL.rojo); px.text('X', 170, 75, COL.rojo);
        px.arrow(154, 78, 154, 64, COL.verde); px.text('Y', 157, 62, COL.verde);
        px.arrow(154, 78, 146, 86, COL.azul); px.text('Z', 139, 84, COL.azul);
        if (paso >= 2) {
          // RSF: z = Y de Motive (arriba), y = -X de Motive (izquierda), x = -Z de Motive (hacia adentro)
          const g = fb;
          px.arrow(226, 78, 226, lerp(78, 64, g), COL.azul); px.text('Z', 229, 62, COL.azul);
          px.arrow(226, 78, lerp(226, 212, g), 78, COL.verde); px.text('Y', 205, 75, COL.verde);
          px.arrow(226, 78, lerp(226, 235, g), lerp(78, 69, g), COL.rojo); px.text('X', 238, 66, COL.rojo);
          px.text('->', 190, 75, COL.amarillo, 1, 'center');
          if (g > 0.6) px.text('X=-ZM Y=-XM Z=YM', 192, 95, COL.amarillo, 1, 'center');
        }
      });

      // C) bias_z (paso 3)
      const fc = prog(paso, 3, st, 1.4);
      alpha(px, paso >= 3 ? 1 : 0.3, () => {
        px.panel(130, 106, 124, 37, COL.panel, paso >= 3 ? COL.azul : COL.linea);
        px.rect(134, 139, 26, 1, COL.gris);
        ART.droneSide(px, 146, 133, 0, COL.teal);
        px.rect(141, 131, 2, 1, COL.tinta); px.rect(150, 131, 2, 1, COL.tinta);
        px.rect(145, 129, 2, 2, COL.rojo);   // pivote del rigid body
        px.rect(159, 129, 1, 10, COL.amarillo); px.rect(157, 129, 3, 1, COL.amarillo); px.rect(157, 138, 3, 1, COL.amarillo);
        px.text('Z EN EL PISO', 166, 109, COL.gris);
        const z = paso >= 3 ? lerp(0.111, 0, fc) : 0.111;
        px.text('Z = ' + z.toFixed(3), 166, 118, COL.amarillo);
        px.text('D1 BIAS -0.111', 166, 127, COL.teal);
        px.text('D2 BIAS -0.114', 166, 136, COL.ambar);
      });
    },
  });

  // ================================================================== 3. tierra -> dron
  const G = COL.gris, T = COL.teal, A = COL.amarillo, W = COL.tinta;
  const PID16 = [['AR', G], ['TO', G], ['ES', G], ['0', G], ['TR', G], ['X', T], ['Y', T], ['Z', T], ['RO', T], ['PI', T], ['YA', T],
    ['XD', A], ['YD', A], ['ZD', A], ['YA', A], ['T', W]];
  const MAS8 = [['XO', COL.ambar], ['YO', COL.ambar], ['ZO', COL.ambar], ['VX', COL.ambar], ['VY', COL.ambar], ['VZ', COL.ambar], ['0', COL.morado], ['2', G]];

  DECK.add({
    seccion: SEC,
    titulo: 'Tierra → dron: el tren de 16 doubles',
    layout: 'split',
    pasos: 3,
    puntos: [
      'La PC <b>escucha</b> (Stream Server) en <code>:18001</code> y el dron <b>llama</b> (Stream Client). <code>:18002</code> es nuestra copia para el dron 2.',
      [1, 'Con PID viajan <b>16 doubles = 128 B</b>: switches, rastreo, pose medida, consigna y reloj, a 1 kHz (nominal).'],
      [1, 'Modo <i>most recent</i>: si algo se atrasa se manda lo más nuevo; nunca se hace fila con datos viejos.'],
      [2, 'El dron solo regresa <b>1 double</b>: el eco del reloj. Sirve para medir la ida y vuelta (4 ms de mediana).'],
      [3, 'Crackhead y MPC: <b>24 de ida</b> (+ otro dron, <code>mpc_mode</code> y etiqueta 2) y <b>8 de vuelta</b>, con batería.'],
    ],
    leyendas: [
      'La PC escucha en :18001 y el dron 1 se conecta como cliente',
      'Cada milisegundo sale un paquete de 16 doubles = 128 bytes',
      'De regreso solo viaja el eco del reloj: mide la ida y vuelta',
      '24 de ida y 8 de vuelta; mpc_mode 0 en crackhead, 1 con MPC a bordo',
    ],
    notas: '<p>Cada dron trae una Jetson que corre el binario de QUARC. Al lanzarlo con quarc_run le decimos a qué IP y puerto de la PC conectarse (el argumento URI_Host), así que la PC no necesita saber la IP del dron: el dron la llama. Este patrón ya venía en el código base del curso, en el puerto 18001; el 18002 es nuestra copia para el dron 2.</p>' +
      '<p>Cada milisegundo la PC le manda al dron su propia pose medida por OptiTrack y la pose deseada; el control PID corre a bordo, no en la PC. Los 1 kHz son la tasa nominal del bloque; no medimos cuántos paquetes cruzan de verdad el Wi-Fi.</p>' +
      '<p>De regreso el dron solo devuelve el reloj que recibió, y con eso se mide la ida y vuelta: 4 ms de mediana en un vuelo del 20-nov.</p>' +
      '<p>Con el binario MPC, y por eso también en crackhead, el paquete crece a 24: el dron recibe dónde está el otro dron y el bit mpc_mode, que en crackhead vale 0 (PID Backup) todo el vuelo y con MPC a bordo pasa a 1 cuando el operador mueve el switch en HOVER_READY. Si el índice 24 no vale 2, el dron descarta la trama. La respuesta crece a 8 números e incluye la batería; por eso en crackhead sí vemos batería y en PID no.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // PC (servidor) y dron 1 (cliente)
      px.panel(3, 6, 56, 30, COL.panel, COL.azul);
      px.text('TIERRA', 31, 10, COL.azul, 1, 'center');
      px.text('SIMULINK', 31, 18, COL.tinta, 1, 'center');
      px.text(':18001', 31, 27, COL.gris, 1, 'center');
      ART.droneSide(px, 232, 16, t, COL.teal, { cam: true });
      px.text('DRON 1', 232, 26, COL.teal, 1, 'center');
      // el dron lanza el gancho hacia la PC
      const fh = prog(paso, 0, st, 1.0);
      const xh = lerp(204, 70, fh);
      px.line(204, 22, xh, 22, COL.gris);
      if (fh < 1) { px.rect(xh - 1, 20, 2, 5, COL.teal); px.rect(xh - 1, 20, 4, 1, COL.teal); }
      px.label('EL DRON LLAMA A LA PC', 136, 8, COL.teal, COL.noche, 'center');
      badge(px, 'S', 65, 22, COL.azul); badge(px, 'C', 210, 22, COL.teal);
      // trenes que salen cada "tick"
      if (paso >= 1) {
        const nv = paso >= 3 ? 6 : 4;
        flow(px, [[70, 22], [204, 22]], t, 0.45, 2, (x) => {
          for (let i = 0; i < nv; i++) if (x - i * 4 >= 70) px.rect(x - i * 4, 21, 3, 3, i >= 4 ? COL.morado : COL.gris);
        });
        px.text('CADA 1 MS (NOMINAL)', 136, 28, COL.gris, 1, 'center');
      }
      if (paso >= 2) {
        const ne = paso >= 3 ? 3 : 1;
        flow(px, [[204, 22], [70, 22]], t + 0.25, 0.45, 2, (x) => {
          for (let i = 0; i < ne; i++) if (x + i * 3 <= 203) px.rect(x + i * 3, 21, 2, 2, i ? COL.morado : COL.tinta);
        });
      }

      // anatomia del paquete de ida
      const f1 = prog(paso, 1, st, 1.2);
      alpha(px, paso >= 1 ? 1 : 0.3, () => {
        px.text('IDA (PID): 16 DOUBLES = 128 B', 8, 42, COL.tinta);
        const n = paso >= 1 ? Math.floor(f1 * 16 + 0.001) : 0;
        PID16.forEach(([s, c], i) => celda(px, 8 + i * 15, 52, 14, 12, i < n ? s : '', i < n ? c : COL.linea, i < n ? c : COL.noche));
        if (n >= 16) {
          corchete(px, 8, 82, 67, COL.gris, 'ESTADO');
          corchete(px, 83, 172, 67, COL.teal, 'POSE MEDIDA');
          corchete(px, 173, 232, 67, COL.amarillo, 'CONSIGNA', 'left');
          px.rect(233, 67, 14, 1, COL.tinta); px.text('RELOJ', 255, 70, COL.tinta, 1, 'right');
        }
      });

      // la vuelta (eco)
      const f2 = prog(paso, 2, st);
      alpha(px, paso >= 2 ? f2 : 0.3, () => {
        px.panel(136, 82, 116, 59, COL.noche, paso >= 2 ? COL.linea : COL.rejilla);
        px.text('DE REGRESO', 141, 86, COL.tinta);
        celda(px, 141, 95, 14, 11, 'T', COL.tinta, COL.tinta);
        px.text('1 DOUBLE (PID)', 159, 97, COL.tinta);
        px.text('~4 MS IDA Y VUELTA', 141, 110, COL.gris);
        if (paso >= 3) {
          px.text('8 DOUBLES = 64 B', 141, 121, COL.morado);
          px.text('CON BATERIA Y FSM', 141, 130, COL.morado);
        }
      });

      // crackhead / MPC: +8 doubles
      const f3 = prog(paso, 3, st, 1.2);
      alpha(px, paso >= 3 ? 1 : 0.3, () => {
        px.text('CRACKHEAD Y MPC:', 8, 82, COL.morado);
        px.text('+8 -> 24 = 192 B', 8, 91, paso >= 3 ? COL.tinta : COL.grisO);
        const n = paso >= 3 ? Math.floor(f3 * 8 + 0.001) : 0;
        MAS8.forEach(([s, c], i) => {
          const on = i < n, glow = on && i === 6;
          celda(px, 8 + i * 15, 102, 14, 12, on ? s : '', on ? c : COL.linea, !on ? COL.noche : glow ? (Math.sin(t * 6) > -0.3 ? COL.morado : COL.noche) : c);
        });
        if (n >= 8) {
          corchete(px, 8, 97, 117, COL.ambar, 'OTRO DRON');
          px.arrow(104, 128, 104, 116, COL.morado);
          px.text('0 CRACKHEAD, 1 MPC', 8, 131, COL.morado);
        }
      });
    },
  });

  // ================================================================== 4. puente :18700 y botones con acuse
  // colores de los 64 doubles (base 1): globales, dron 1, dron 2, mascara/cola/ack, alerta, objetivo, actitud, dron_solo
  const colTel = i => (i < 14 ? COL.gris : i < 32 ? COL.teal : i < 50 ? COL.ambar : i < 54 ? COL.amarillo : i === 54 ? COL.rojo : i < 60 ? COL.verde : i < 63 ? COL.azul : COL.tinta);
  const colCmd = i => (i === 0 ? COL.rojo : i < 3 ? COL.amarillo : i < 19 ? COL.verde : i < 23 ? COL.gris : COL.grisO);
  function cajaTel(px, x, y, ack) { // 64 doubles: 8x8 celdas de 2 px
    x = Math.round(x - 9); y = Math.round(y - 9);
    px.rect(x, y, 18, 18, COL.negro);
    for (let i = 0; i < 64; i++) px.rect(x + 1 + (i % 8) * 2, y + 1 + Math.floor(i / 8) * 2, 2, 2, ack && i === 53 ? COL.tinta : colTel(i));
    if (ack) px.box(x + 1 + 5 * 2 - 1, y + 1 + 6 * 2 - 1, 4, 4, COL.tinta);
  }
  function cajaCmd(px, x, y, t) { // 32 doubles: 8x4 celdas + corazon (heartbeat)
    x = Math.round(x - 9); y = Math.round(y - 5);
    px.rect(x, y, 18, 10, COL.negro);
    for (let i = 0; i < 32; i++) px.rect(x + 1 + (i % 8) * 2, y + 1 + Math.floor(i / 8) * 2, 2, 2, colCmd(i));
    corazon(px, x + 19, y + 3, Math.sin(t * 10) > 0 ? COL.rojo : COL.naranja);
  }
  function boton(px, s, x, y, c, on) {
    const w = px.textW(s) + 3;
    px.rect(x, y, w, 10, on ? c : COL.panel); px.box(x, y, w, 10, c); px.text(s, x + 2, y + 2, on ? COL.negro : c);
  }
  const INFO4 = [
    { c: COL.verde, l: ['-> TELEMETRIA: 64 DOUBLES A 50 HZ', '<- COMANDOS: 32 DOUBLES A 20 HZ', 'CORAZON = HEARTBEAT (CRECE CADA ENVIO)'] },
    { c: COL.amarillo, l: ['CLIC EN START -> POST /API/CMD', '-> COLA DEL PUENTE -> SALE EN EL', 'PAQUETE: CMD = 1 Y CMD_SEQ = 7'] },
    { c: COL.verde, l: ['SIMULINK REGRESA EL 7 EN Y(54): ACUSE', 'QUIERE DECIR RECIBIDO, NO EJECUTADO', 'MEDIDO: 0.107 S PID, 0.083 S CRACKHEAD'] },
    { c: COL.rojo, l: ['SIN ACUSE EN 1.5 S EL COMANDO CADUCA', 'SE MANDA EL #9 CON CMD = 0 PARA QUE', 'UN COMANDO VIEJO NUNCA SE EJECUTE'] },
    { c: COL.rojo, l: ['ABORT Y LAND_ALL TIENEN PRIORIDAD:', 'BORRAN LA COLA Y PASAN PRIMERO', 'ACK DE LAND_ALL: 0.054 S (PID)'] },
  ];
  const SLOT = [[199, 68], [215, 68], [231, 68]];
  const LANE_B = [[170, 84], [70, 84]], LANE_T = [[70, 56], [178, 56]];

  DECK.add({
    seccion: SEC,
    titulo: 'El puente :18700 y los botones con acuse',
    layout: 'split',
    pasos: 4,
    puntos: [
      'Simulink <b>escucha</b> en <code>:18700</code> y la estación llama: van <b>64 doubles</b> (512 B) a 50 Hz y regresan <b>32</b> (256 B) a 20 Hz.',
      [1, 'Cada botón (START, PAUSE, RESUME, ABORT, LAND_ALL) sale como <code>cmd</code> + un <code>cmd_seq</code> nuevo.'],
      [2, 'Simulink regresa ese número en <code>y(54)</code>: es <b>acuse de recibo</b>, no «ya se ejecutó». START: 0.107 s medido.'],
      [3, 'Sin acuse en <b>1.5 s</b> el comando <b>caduca</b>: se manda otro <code>cmd_seq</code> con <code>cmd = 0</code> para que no se ejecute tarde.'],
      [4, '<b>ABORT</b> y <b>LAND_ALL</b> tienen prioridad: borran la cola y reemplazan al comando normal que esté en curso.'],
    ],
    leyendas: [
      'Dos carriles: telemetría a 50 Hz y comandos a 20 Hz con heartbeat',
      'Clic en START: el comando entra a la cola y sale con cmd_seq = 7',
      'Simulink devuelve 7 en y(54): el acuse llega en 0.107 s',
      'Sin acuse en 1.5 s el comando caduca y sale #9 con cmd = 0',
      'LAND_ALL saca de la cola a los comandos normales y pasa primero',
    ],
    notas: '<p>Para que Python viera la misión copiamos el patrón del curso: un Stream Server de QUARC, ahora en el puerto 18700. QUARC manda los doubles en crudo, sin encabezados, así que del lado de Python basta un socket TCP normal. Este enlace es nuestro.</p>' +
      '<p>Python contesta 20 veces por segundo con un heartbeat, un contador que crece: si deja de crecer más de 1 s durante MISSION, Simulink pausa la misión con los dos drones en hover.</p>' +
      '<p>Un comando a un dron no es un correo: si se pierde o llega tarde puede ser peligroso. Por eso cada comando lleva un número de secuencia y la estación no manda el siguiente hasta que Simulink le contesta «recibí el número N». Ese acuse dice recibido, no ejecutado; la ejecución se ve en mission_state y en la alerta.</p>' +
      '<p>Si el acuse no llega en 1.5 s, el comando caduca: se cambia el número con cmd = 0, así un START viejo no puede despegar los drones al reconectar. Además, sin telemetría fresca la página responde 409 y el comando no se envía. Los números 7, 8 y 9 son de ejemplo; las latencias sí son medidas en la caja negra del 29-nov.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // navegador con botones
      px.panel(120, 2, 134, 36, COL.negro, COL.gris);
      px.rect(121, 3, 132, 4, COL.grisO);
      px.text('UI :8080', 116, 4, COL.gris, 1, 'right');
      const pulsa = (k, a, b) => paso === k && st >= a && st < b;
      boton(px, 'START', 124, 10, COL.verde, pulsa(1, 0, 0.5));
      boton(px, 'PAUSE', 159, 10, COL.amarillo, pulsa(3, 0, 0.4));
      boton(px, 'RESUME', 194, 10, COL.amarillo, false);
      boton(px, 'ABORT', 124, 23, COL.rojo, false);
      boton(px, 'LAND_ALL', 159, 23, COL.rojo, pulsa(4, 0, 0.5));
      // Simulink (servidor)
      px.panel(3, 44, 58, 46, COL.panel, COL.azul);
      px.text('SIMULINK', 32, 48, COL.azul, 1, 'center');
      px.text(':18700', 32, 58, COL.tinta, 1, 'center');
      px.text('HB ' + (1200 + Math.floor(t * 20)), 32, 80, COL.gris, 1, 'center');
      let rec = '';
      if (paso > 1 || (paso === 1 && st >= 2.0)) rec = 'CMD=1 #7';
      if (paso > 3 || (paso === 3 && st >= 2.5)) rec = 'CMD=0 #9';
      if (paso === 4 && st >= 1.9) rec = 'CMD=3 #10';
      if (rec) px.text(rec, 32, 69, COL.amarillo, 1, 'center');
      // estacion (cliente) con su cola y su registro
      px.panel(188, 44, 64, 58, COL.panel, COL.verde);
      px.text('ESTACION', 220, 47, COL.verde, 1, 'center');
      px.text('COLA', 192, 56, COL.gris);
      SLOT.forEach(([x, y]) => px.box(x - 7, y - 5, 14, 10, COL.linea));
      const reg = [];
      if (paso > 2 || (paso === 2 && st >= 1.2)) reg.push(['#7 ACK OK', COL.verde]);
      if (paso > 3 || (paso === 3 && st >= 1.8)) reg.push(['#8 CADUCO', COL.rojo]);
      if (paso > 4 || (paso === 4 && st >= 1.9)) reg.push(['#10 LAND', COL.rojo]);
      reg.slice(-3).forEach(([s, c], i) => px.text(s, 192, 76 + i * 8, c));
      // carriles
      px.line(61, 56, 187, 56, COL.verdeO); px.line(61, 84, 187, 84, COL.verdeO);
      px.arrow(177, 56, 187, 56, COL.verde); px.arrow(71, 84, 61, 84, COL.verde);
      px.text('64 D = 512 B, 50 HZ', 124, 39, COL.verde, 1, 'center');
      px.text('32 D = 256 B, 20 HZ', 124, 93, COL.verde, 1, 'center');
      badge(px, 'S', 67, 70, COL.azul); badge(px, 'C', 182, 70, COL.verde);
      alpha(px, paso >= 1 ? 0.4 : 1, () => {
        flow(px, LANE_T, t, 0.5, 3, (x, y) => cajaTel(px, x, y, false));
        flow(px, LANE_B, t, 0.3, 2, (x, y) => cajaCmd(px, x, y, t));
      });

      // eventos del paso
      const along = (pts, f) => px.along(pts, clamp(f, 0, 1));
      if (paso === 1) {
        if (st < 0.5) px.text('<', 157, 12, COL.tinta); // cursor
        if (st >= 0.4 && st < 1.0) { const f = ease.inout((st - 0.4) / 0.6); sobre(px, lerp(140, SLOT[0][0], f), lerp(15, SLOT[0][1], f), COL.verde); }
        if (st >= 1.0 && st < 2.0) {
          const [x, y] = along(LANE_B, ease.inout(st - 1.0)); sobre(px, x, y, COL.verde);
          px.label('START #7', x, y - 13, COL.verde, COL.noche, 'center');
        }
      }
      if (paso === 2 && st < 1.3) {
        const [x, y] = along(LANE_T, ease.inout(st / 1.2)); cajaTel(px, x, y, true);
        px.label('Y(54)=7', clamp(x, 92, 158), y + 11, COL.tinta, COL.noche, 'center');
      }
      if (paso === 3) {
        if (st >= 0.3 && st < 0.7) { const f = ease.inout((st - 0.3) / 0.4); sobre(px, lerp(175, SLOT[0][0], f), lerp(15, SLOT[0][1], f), COL.amarillo); }
        if (st >= 0.7) {
          const f = ease.out((st - 0.7) / 0.5), [x, y] = along([[170, 84], [124, 84]], f);
          const viejo = st >= 1.8, tt = Math.min(1.5, Math.max(0, (st - 1.2) / 0.6 * 1.5));
          alpha(px, viejo ? clamp(1 - (st - 2.0) / 0.3, 0, 1) : 1, () => {
            sobre(px, x, y, viejo ? COL.grisO : COL.amarillo);
            if (st >= 1.2) px.text('?', x + 9, y - 3, COL.tinta);
            const et = viejo ? 'CADUCO' : st >= 1.2 ? tt.toFixed(1) + ' S SIN ACK' : 'PAUSE #8';
            px.label(et, x, y - 13, viejo ? COL.rojo : COL.amarillo, COL.noche, 'center');
          });
        }
        if (st >= 1.8) {
          if (st >= 2.0 && st < 2.5) {
            const [x, y] = along(LANE_B, ease.inout((st - 2.0) / 0.5)); sobre(px, x, y, COL.gris);
            if (st >= 2.25) px.label('#9 CMD=0', clamp(x, 92, 150), y - 13, COL.tinta, COL.noche, 'center');
          }
        }
      }
      if (paso === 4) {
        // dos comandos normales esperando en la cola, que salen tirados
        const fuera = clamp((st - 0.5) / 0.6, 0, 1);
        [1, 2].forEach(k => {
          const [x, y] = SLOT[st < 0.5 ? k - 1 : k];
          if (fuera < 1) alpha(px, 1 - fuera, () => { sobre(px, x, y, fuera > 0 ? COL.grisO : COL.azul); if (fuera > 0) ART.cross(px, x - 3, y - 3, COL.rojo); });
        });
        if (st < 0.5) { const f = ease.inout(st / 0.5); sobre(px, lerp(183, SLOT[0][0], f), lerp(28, SLOT[0][1], f), COL.rojo); }
        else if (st < 1.1) sobre(px, SLOT[0][0], SLOT[0][1], COL.rojo);
        else if (st < 1.9) {
          const [x, y] = along(LANE_B, ease.inout((st - 1.1) / 0.8)); sobre(px, x, y, COL.rojo);
          px.label('LAND_ALL #10', x, y - 13, COL.rojo, COL.noche, 'center');
        }
      }

      // panel de informacion
      const F = INFO4[paso];
      px.panel(4, 106, 248, 37, COL.negro, F.c);
      F.l.forEach((s, i) => px.text(s, 9, 110 + i * 10, i === 0 ? F.c : COL.tinta));
    },
  });

  // ================================================================== 5. arranque y caja negra
  const LAMP = ['MODO', 'REVISA', 'TIERRA', 'PYTHON', 'DRONES'];
  const TERM = [
    [['QUE VAS A VOLAR?', W], ['1) PID', G], ['2) CRACKHEAD', G], ['3) MPC A BORDO', G], ['> 2', COL.amarillo], ['ELEGIDO: CRACKHEAD', COL.verde]],
    [['MD5 3CA89ED2.. OK', COL.verde], ['TARGET MGR 17000 OK', COL.verde], ['MOTIVE CERRADO OK', COL.verde], ['DRON EN AIRE? NO', W], ['LIMPIA MATLAB, WEB', COL.amarillo]],
    [['MATLAB R2022A', W], ['MPC MODE=PID BACKUP', COL.amarillo], ['BUILD OK', COL.verde], ['ESCUCHAN 3 PUERTOS', COL.verde]],
    [['INICIAR_WEB.BAT', W], ['VARIANTE CRACKHEAD', G], ['UI EN :8080 OK', COL.verde]],
    [['PING DRON 1 Y 2 OK', COL.verde], ['LANZAR DRON 1? S', W], ['LANZAR DRON 2? S', W], ['SSH CAMARA :18800', COL.teal]],
  ];
  function escoba(px, x, y) {
    px.line(x, y, x + 8, y - 14, COL.cafeC); px.line(x + 1, y, x + 9, y - 14, COL.cafeC);
    for (let i = 0; i < 5; i++) px.line(x - 3 + i, y, x - 5 + i * 2, y + 6, COL.amarillo);
  }

  DECK.add({
    seccion: SEC,
    titulo: 'Arranque: INICIAR_DUAL.bat y la caja negra',
    layout: 'split',
    pasos: 4,
    puntos: [
      'Doble clic a <code>INICIAR_DUAL.bat</code>: elige <b>1 PID</b>, <b>2 CRACKHEAD</b> (los estándares del 29-nov) o <b>3 MPC a bordo</b> (experimental).',
      [1, 'Compara el <b>md5</b> del binario, muestra el de la calibración y cierra MATLAB y procesos viejos, <b>salvo si hay un dron en el aire</b>.'],
      [2, 'Primero la tierra, porque los drones son clientes. En crackhead el switch <code>MPC Mode</code> queda con candado en PID Backup.'],
      [3, 'Luego la estación y la UI (<code>:8080</code>). Su <b>caja negra</b> graba cada paquete de 64 doubles desde 10 s antes del START.'],
      [4, 'Al final cada dron (<code>quarc_run</code>, preguntando antes) y la cámara del explorador por ssh, en <code>:18800</code>.'],
    ],
    leyendas: [
      'Paso 0: el .bat pregunta 1 PID, 2 CRACKHEAD o 3 MPC a bordo',
      'Paso 1: revisa md5, Target Manager y Motive; limpia lo viejo',
      'Paso 2: tierra primero; en crackhead el switch queda con candado',
      'Paso 3: estación y UI en :8080; la caja negra empieza a escuchar',
      'Paso 4: cada dron con quarc_run y la cámara por ssh en :18800',
    ],
    notas: '<p>Con un doble clic, INICIAR_DUAL.bat pregunta qué volar y ajusta solo la versión en la config. Las opciones 1 y 2 son los estándares del 29-nov; la 3, MPC a bordo, es experimental. Luego revisa que el binario tenga el md5 del estándar (si no coincide, avisa y pregunta) e imprime el md5 y la fecha de la calibración, para compararlos a mano con los del 29-nov.</p>' +
      '<p>La limpieza cierra el MATLAB, la estación y los quarc_run que hayan quedado abiertos, pero si la estación ve un dron en el aire no toca nada. Además, el lanzador nunca abre una conexión TCP al puerto 17000 del dron: el 23-nov eso tumbó su Target Manager. Al dron solo se le hace ping.</p>' +
      '<p>El orden importa porque los drones son clientes: un dron que arranca sin la tierra escuchando pasa de IDLE a error y se detiene en unos 1.2 s. En crackhead, iniciar_tierra_lab pone MPC Mode en PID Backup antes de compilar y bloquea el doble clic, porque despegar con el MPC volteó al dron 1 el 29-nov. Ese candado se probó en R2025a; falta probarlo en R2022a con el modelo real.</p>' +
      '<p>La caja negra guarda cada paquete crudo de 64 doubles, más comandos, acks y eventos, en un .tel.jsonl.gz. Del vuelo PID estándar quedaron 7772 paquetes en 155 s. Para apagar, con los dos drones en el piso, se usa DETENER_DUAL.bat.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // tablero de focos
      px.rect(26, 8, 200, 1, COL.linea);
      LAMP.forEach((s, i) => {
        const x = 26 + i * 50, cur = i === paso;
        const c = i < paso ? COL.verde : cur ? (Math.sin(t * 6) > -0.5 ? COL.amarillo : COL.naranja) : COL.grisO;
        px.circle(x, 8, 5, c, true); px.text(String(i), x - 2, 5, COL.negro);
        px.text(s, x, 16, i <= paso ? COL.tinta : COL.grisO, 1, 'center');
      });
      // terminal con el registro del lanzador (las ultimas 11 lineas)
      px.panel(4, 26, 122, 116, COL.negro, COL.grisO);
      px.text('INICIAR_DUAL.BAT', 8, 29, COL.gris); px.rect(5, 37, 120, 1, COL.grisO);
      const ls = [];
      for (let k = 0; k <= paso; k++) {
        const n = k < paso ? TERM[k].length : Math.min(TERM[k].length, 1 + Math.floor(st / 0.3));
        for (let i = 0; i < n; i++) ls.push(TERM[k][i]);
      }
      ls.slice(-11).forEach(([s, c], i) => px.text(s, 8, 40 + i * 9, c));
      if (Math.floor(t * 2) % 2 === 0) { const y = 40 + Math.min(ls.length, 11) * 9; if (y < 136) px.rect(8, y, 5, 7, COL.gris); }

      // ---- tierra: PC, puertos y switch MPC Mode
      const f2 = prog(paso, 2, st, 1.6);
      alpha(px, paso >= 2 ? 1 : 0.35, () => {
        ART.pc(px, 134, 27, paso >= 2 ? t : 0, '', COL.azul);
        if (paso >= 2) { px.rect(137, 40, 20, 3, COL.negro); px.rect(137, 40, Math.round(20 * f2), 3, COL.verde); }
        px.text('TIERRA', 147, 51, COL.azul, 1, 'center');
        ['18001', '18002', '18700'].forEach((s, i) => {
          const on = paso > 2 || (paso === 2 && f2 >= 1);
          px.rect(164, 28 + i * 8, 5, 5, on ? COL.verde : COL.grisO);
          px.text(s, 170, 27 + i * 8, on ? COL.tinta : COL.grisO);
        });
        px.text('MPC MODE', 207, 27, COL.tinta);
        px.panel(212, 37, 34, 10, COL.noche, COL.gris);
        const kx = paso >= 2 ? lerp(229, 213, ease.out(st / 0.6)) : 221;
        px.rect(paso > 2 ? 213 : kx, 38, 16, 8, paso >= 2 ? COL.verde : COL.grisO);
        px.text('PID BACKUP', 253, 51, paso >= 2 ? COL.tinta : COL.grisO, 1, 'right');
        if (paso > 2 || (paso === 2 && st >= 0.5)) candado(px, 247, paso > 2 ? 38 : lerp(27, 38, ease.out((st - 0.5) / 0.5)), COL.amarillo);
      });

      // ---- limpieza (paso 1): ventanas viejas que barre la escoba
      if (paso <= 1) {
        const bx = paso === 1 ? lerp(128, 200, ease.inout((st - 1.2) / 0.9)) : 0;
        [[136, 66], [154, 74], [172, 66]].forEach(([x, y], i) => {
          if (paso === 1 && bx > x + 9) return;
          px.panel(x, y, 18, 12, COL.panel, COL.grisO); px.rect(x + 1, y + 1, 16, 2, COL.grisO);
          px.text(['M', 'W', 'Q'][i], x + 7, y + 4, COL.grisO);
        });
        if (paso === 1 && st > 1.2 && st < 2.1) escoba(px, bx, 86);
        if (paso === 0 || st < 1.5) px.text('VIEJOS', 162, 92, COL.grisO, 1, 'center');
      }
      if (paso >= 1) {
        alpha(px, paso > 1 ? 1 : clamp((st - 0.9) / 0.3, 0, 1), () => {
          ART.check(px, 168, 104, COL.verde);
          px.text('EN EL PISO', 178, 104, COL.verde);
        });
      }

      // ---- estacion y caja negra (paso 3)
      if (paso >= 3) {
        const f3 = prog(paso, 3, st);
        alpha(px, f3, () => {
          ART.pc(px, 134, 64, t, '', COL.verde);
          px.text('PYTHON', 147, 88, COL.verde, 1, 'center');
          px.text(':8080', 163, 66, COL.verde);
          px.text('CAJA NEGRA', 226, 63, COL.naranja, 1, 'center');
          px.rect(206, 72, 40, 18, COL.naranja); px.box(206, 72, 40, 18, COL.negro);
          px.rect(207, 73, 38, 2, COL.amarillo);
          px.text('-10 S', 226, 79, COL.negro, 1, 'center');
          px.text('.TEL.JSONL.GZ', 216, 94, COL.gris, 1, 'center');
          flow(px, [[163, 80], [205, 80]], t, 0.9, 3, (x, y) => px.rect(x - 1, y - 1, 3, 3, COL.verde));
        });
      }

      // ---- drones en el piso (paso 4: stack y camara)
      px.rect(128, 139, 126, 1, COL.gris);
      alpha(px, paso >= 4 ? 1 : 0.4, () => {
        ART.droneSide(px, 160, 133, 0, COL.teal, { cam: true });
        ART.droneSide(px, 224, 133, 0, COL.ambar);
      });
      if (paso >= 4) {
        const f4 = prog(paso, 4, st, 1.4);
        const led = Math.floor(t * 3) % 2 ? COL.verde : COL.verdeO;
        px.dot(160, 134, led); px.dot(224, 134, led);
        alpha(px, f4, () => {
          px.text(':18001', 160, 122, COL.teal, 1, 'center');
          px.text(':18002', 224, 122, COL.ambar, 1, 'center');
          px.text('CAM :18800', 160, 113, COL.teal, 1, 'center');
          badge(px, 'C', 186, 125, COL.teal); badge(px, 'C', 250, 125, COL.ambar);
        });
      }
    },
  });
})();
