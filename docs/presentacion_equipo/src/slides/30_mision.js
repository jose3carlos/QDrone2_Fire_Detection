// 30 Misión: la máquina de estados de tierra (qd2_mission_step) paso a paso, con coordenadas reales del estándar 29-nov.
// Fuentes: simulink_qdrone2/lib/qd2_mission_step.m, qd2_params.m, qd2_track_waypoints.m, config/estacion_dual.json,
// docs/ESTANDAR_29NOV.md y la telemetría de vuelo_162546 (PID) / vuelo_164516 (crackhead).
(() => {
  // ------------------------------------------------------------ datos reales
  const V = [[1.02, 0.41], [0.99, 1.2], [-1.05, 1.1], [-0.27, 0.29], [0.47, -0.25], [0.99, -1.01], [-1.17, -1.2]]; // pista.vertices
  const TUBOS = [[[1.02, 0.41], [0.99, 1.41], [-1.05, 1.37], [-0.27, 0.29]], [[0.47, -0.25], [0.99, -1.41], [-1.17, -1.52]]];
  const ENV = [-1.35, 1.2, -1.4, 1.2];          // envolvente x0, x1, y0, y1
  const PZ = [                                   // piezas del estándar; id = orden en la tabla (vuelo_162546)
    { id: 1, c: 'toma', x: -1.16, y: -1.56 }, { id: 2, c: 'fuego', x: -0.52, y: -1.47 }, { id: 3, c: 'fuego', x: 1.22, y: -1.19 },
    { id: 4, c: 'toma', x: -1.10, y: 1.37 }, { id: 5, c: 'fuego', x: 0.30, y: 1.38 }, { id: 6, c: 'toma', x: 1.01, y: 1.47 }];
  const HE = [-0.92, 0.02], HR = [0.59, -0.05];  // homes del estándar PID (dron 1 = E, dron 2 = R)
  const recorte = (x, y) => [clamp(x, ENV[0], ENV[1]), clamp(y, ENV[2], ENV[3])];

  function densificar(v, esp) { // igual que qd2_track_waypoints: m = ceil(L/esp) pedazos iguales por tramo
    const w = [v[0].slice()];
    for (let k = 1; k < v.length; k++) {
      const a = v[k - 1], b = v[k], L = Math.hypot(b[0] - a[0], b[1] - a[1]), m = Math.ceil(L / esp - 1e-9);
      for (let j = 1; j <= m; j++) w.push([a[0] + j / m * (b[0] - a[0]), a[1] + j / m * (b[1] - a[1])]);
    }
    return w;
  }
  const WPN = densificar(V, 0.25);               // orden de la config (36)
  const WP = WPN.slice().reverse();              // orden de vuelo: empieza en V7 (-1.17, -1.2)

  // ------------------------------------------------------------ dibujo
  function mapa(ox, oy, s, lim = 1.65) {
    const X = x => ox + (x + lim) * s, Y = y => oy + (lim - y) * s;
    return { X, Y, s, ox, oy, size: 2 * lim * s, P: p => [X(p[0]), Y(p[1])] };
  }
  const M = mapa(4, 4, 41);                      // mapa cenital 135 px; x a la derecha, y hacia arriba
  const CLIP = [M.ox, M.oy, M.ox + M.size, M.oy + M.size];

  function arena(px, m, o = {}) {
    px.rect(m.ox, m.oy, m.size, m.size, COL.noche);
    const a = m.X(-1.5), b = m.Y(1.5), w = 3 * m.s;
    px.rect(a, b, w, w, COL.piso);
    for (let v = -1; v <= 1.01; v += 0.5) { px.rect(m.X(v), b, 1, w, COL.rejilla); px.rect(a, m.Y(v), w, 1, COL.rejilla); }
    px.box(a, b, w + 1, w + 1, COL.linea);
    if (o.env) {
      const x0 = m.X(ENV[0]), x1 = m.X(ENV[1]), y0 = m.Y(ENV[3]), y1 = m.Y(ENV[2]);
      px.poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]], o.envC || COL.grisO, 2);
    }
    if (o.tubos !== false) for (const tb of TUBOS) for (let i = 1; i < tb.length; i++) {
      const [x0, y0] = m.P(tb[i - 1]), [x1, y1] = m.P(tb[i]);
      px.line(x0, y0, x1, y1, o.tuboC || COL.tuboO); px.line(x0 + 1, y0, x1 + 1, y1, o.tuboC || COL.tuboO);
    }
  }
  function pieza(px, pz, t) {
    const [x, y] = M.P([pz.x, pz.y]);
    if (pz.c === 'toma') { px.rect(x - 1, y - 1, 3, 3, COL.cafeC); px.rect(x - 2, y - 3, 5, 1, COL.rojo); px.dot(x, y - 4, COL.gris); }
    else ART.fire(px, x, y + 1, t, 0.45);
  }
  function objetivo(px, pz, est, lbl = true) { // 1 pendiente, 2 asignado, 3 visitado
    const [x, y] = M.P([pz.x, pz.y]);
    const c = est === 3 ? COL.verde : est === 2 ? COL.amarillo : COL.rojo;
    px.circle(x, y, 5, c);
    if (lbl) px.label(String(pz.id), x + 8, y - 3, c, COL.negro);
  }
  function consola(px, x, y, w, h, tit, c) {
    px.rect(x, y, w, h, COL.fondo); px.box(x, y, w, h, c); px.rect(x, y, w, 11, c); px.text(tit, x + 3, y + 2, COL.noche);
  }
  function barra(px, x, y, w, f, c) { px.box(x, y, w, 6, COL.linea); px.rect(x + 1, y + 1, Math.round((w - 2) * clamp(f, 0, 1)), 4, c); }
  function casa(px, cx, cy, c) {
    cx = Math.round(cx); cy = Math.round(cy);
    px.rect(cx - 3, cy - 1, 7, 4, c); px.line(cx - 4, cy - 1, cx, cy - 5, c); px.line(cx, cy - 5, cx + 4, cy - 1, c);
    px.rect(cx, cy + 1, 1, 2, COL.noche);
  }
  function pausa(px, x, y, c) { px.rect(x, y, 2, 7, c); px.rect(x + 4, y, 2, 7, c); }
  function rayo(px, x, y, c) { px.line(x + 4, y, x, y + 5, c); px.line(x, y + 5, x + 4, y + 5, c); px.line(x + 4, y + 5, x + 1, y + 10, c); }
  function circD(px, cx, cy, r, c, clip) { // circulo punteado
    const n = Math.max(16, Math.round(r * 2.4));
    for (let i = 0; i < n; i += 2) {
      const a = 2 * Math.PI * i / n, x = cx + Math.cos(a) * r, y = cy + Math.sin(a) * r;
      if (clip && (x < clip[0] || x > clip[2] || y < clip[1] || y > clip[3])) continue;
      px.dot(x, y, c);
    }
  }
  function anillo(px, cx, cy, r, f, c) { // anillo de progreso desde arriba, sentido horario
    const n = Math.max(20, Math.round(2 * Math.PI * r));
    for (let i = 0; i < n; i++) {
      const a = -Math.PI / 2 + 2 * Math.PI * i / n;
      px.dot(cx + Math.cos(a) * r, cy + Math.sin(a) * r, i / n < f ? c : COL.rejilla);
    }
  }
  function chk(px, x, y, ok) { if (ok) ART.check(px, x, y, COL.verde); }
  function sobre(px, x, y, c) { px.rect(x - 4, y - 3, 9, 6, c); px.box(x - 4, y - 3, 9, 6, COL.negro); px.line(x - 3, y - 2, x, y, COL.negro); px.line(x, y, x + 3, y - 2, COL.negro); }
  // texto con caché (cada cadena se rasteriza una vez en un lienzo aparte): menos rect por cuadro
  const CACHE = new Map();
  function T(px, s, x, y, c = COL.tinta, al = 'left') {
    s = String(s);
    if (typeof document === 'undefined' || !document.createElement || !px.ctx.drawImage) return px.text(s, x, y, c, 1, al);
    const k = c + '|' + s; let cv = CACHE.get(k);
    const w = px.textW(s);
    if (!cv) {
      if (CACHE.size > 600) CACHE.clear();
      cv = document.createElement('canvas'); cv.width = Math.max(1, w + 1); cv.height = 7;
      makePX(cv.getContext('2d'), cv.width, 7).text(s, 0, 0, c); CACHE.set(k, cv);
    }
    if (al === 'center') x -= w / 2; else if (al === 'right') x -= w;
    px.ctx.drawImage(cv, Math.round(x), Math.round(y));
  }

  // ============================================================ 1. diagrama de flujo
  const FS = {
    0: [['0', 'INIT'], 20, 8], 1: [['1 WAIT', 'TRACKING'], 77, 8], 2: [['2 ASSIGN', 'ROLES'], 158, 8], 3: [['3', 'TAKEOFF'], 239, 8],
    4: [['4 HOVER', 'READY'], 314, 8], 5: [['5', 'MISSION'], 314, 62], 6: [['6 RETURN', 'HOME'], 233, 62], 7: [['7', 'LANDING'], 158, 62],
    8: [['8', 'DONE'], 101, 62], 9: [['9', 'ABORT'], 158, 112], 10: [['10', 'PAUSED'], 300, 112],
  };
  const geo = id => { const [ls, x, y] = FS[id]; const w = Math.max(...ls.map(l => l.length * 6 - 1)) + 8; return { x, y, w, h: 20, cx: x + w / 2, cy: y + 10 }; };
  const colFS = id => id === 9 ? COL.rojo : id === 10 ? COL.ambar : COL.teal;
  function cajaFSM(px, id, modo, t) {
    const [ls] = FS[id]; const g = geo(id); const c = colFS(id);
    if (modo === 2) px.box(g.x - 2, g.y - 2, g.w + 4, g.h + 4, Math.floor(t * 3) % 2 ? c : COL.amarillo);
    px.rect(g.x, g.y, g.w, g.h, modo ? COL.panel : COL.noche); px.box(g.x, g.y, g.w, g.h, modo ? c : COL.linea);
    const l1 = ls[0], sp = l1.indexOf(' '), num = sp < 0 ? l1 : l1.slice(0, sp), rest = sp < 0 ? '' : l1.slice(sp + 1);
    const cN = modo ? (id >= 9 ? c : COL.ambar) : COL.grisO, cT = modo ? COL.tinta : COL.grisO;
    px.text(num, g.x + 4, g.y + 3, cN); if (rest) px.text(rest, g.x + 4 + (num.length + 1) * 6, g.y + 3, cT);
    px.text(ls[1], g.x + 4, g.y + 11, cT);
  }
  const SEQ = [[0, 1, 2], [3, 4], [5, 6, 7, 8], [10], [9]];
  const AR = [ // flecha [x0,y0,x1,y1], etiqueta, cuándo se enciende
    { p: [52, 18, 75, 18], lab: '1 S', lx: 64, ly: 32, on: l => l.has(1) },
    { p: [133, 18, 156, 18], lab: 'RASTREO 1 S', lx: 145, ly: 32, on: l => l.has(2) },
    { p: [214, 18, 237, 18], lab: 'START', lx: 226, ly: 32, on: l => l.has(3) },
    { p: [289, 18, 312, 18], lab: 'ΔZ<=0.12 M', lx: 301, ly: 32, on: l => l.has(4) },
    { p: [338, 29, 338, 60], lab: '2 S', lx: 343, ly: 41, al: 'left', on: l => l.has(5) },
    { p: [313, 72, 290, 72], lab: '0 PENDIENTES', lx: 297, ly: 50, on: l => l.has(6) },
    { p: [232, 72, 209, 72], lab: 'LAND ALL', lx: 220, ly: 50, on: l => l.has(7) },
    { p: [157, 72, 134, 72], lab: 'EN EL PISO', lx: 145, ly: 50, on: l => l.has(8) },
    { p: [322, 83, 322, 110], lab: 'PAUSE O', lab2: 'HB > 1 S', ly2: 97, lx: 318, ly: 88, al: 'right', c: COL.ambar, on: l => l.has(10) },
    { p: [336, 111, 336, 84], lab: 'RESUME', lx: 341, ly: 93, al: 'left', c: COL.ambar, dash: 2, on: l => l.has(10) },
    { pre: [[260, 83], [260, 122]], p: [260, 122, 298, 122], lab: 'PAUSE', lx: 279, ly: 113, c: COL.ambar, on: l => l.has(10) },
    { p: [62, 122, 156, 122], lab: 'ABORT O FALLA', lx: 109, ly: 111, c: COL.rojo, on: l => l.has(9) },
    { p: [176, 111, 176, 84], lab: 'LAND ALL', lx: 181, ly: 93, al: 'left', c: COL.rojo, on: l => l.has(9) },
  ];

  DECK.add({
    seccion: 'Misión',
    titulo: 'El diagrama de f‌lujo: 11 estados', // ‌ evita la ligadura fl de la fuente
    layout: 'wide',
    puntos: [
      'Cada caja es un <b>estado</b> de <code>qd2_mission_step</code> (en tierra, a 1 kHz) y cada flecha, una condición del código.',
      [2, 'Camino feliz de 0 a 8. MISSION acaba cuando E terminó la ruta y no quedan objetivos pendientes.'],
      [3, '<b>PAUSED</b> (10): PAUSE en MISSION o RETURN_HOME, o 1 s sin heartbeat en MISSION; RESUME regresa al estado previo.'],
      [4, '<b>ABORT</b> (9): volver a home y quedarse en hover. Una falla en el aire sigue el mismo camino 9 → 7 → 8.'],
    ],
    pasos: 4,
    leyendas: [
      'Arranque: INIT espera 1 s; los dos rastreados 1 s seguidos → roles',
      'START → TAKEOFF; los dos a ±0.12 m de su altura → HOVER_READY (2 s)',
      'MISSION → RETURN_HOME → LAND ALL → LANDING → DONE',
      'Rama PAUSED: PAUSE, o heartbeat perdido más de 1 s; RESUME regresa',
      'Rama ABORT: comando o falla en el aire → hover en home → LANDING',
    ],
    notas: '<p>Este es el mapa de toda la misión. Cada caja es un estado, numerado igual que en el código (0 a 10), y cada flecha es una condición que el código revisa en cada milisegundo.</p><p>El camino normal va de INIT a DONE: esperar el rastreo, asignar roles, despegar, estabilizarse, hacer la misión, regresar y aterrizar. Ojo con la flecha de RETURN_HOME a LANDING: en el estándar <code>auto_land</code> es false, así que el operador tiene que apretar LAND ALL.</p><p>Las ramas son de seguridad. PAUSED congela a los dos drones en hover: entra con el comando PAUSE desde MISSION o RETURN_HOME, o si en MISSION pasa más de 1 s sin heartbeat de la estación; ABORT los regresa a casa y los deja en hover. Una falla a bordo usa el mismo estado 9 para apartar al dron sano y luego aterriza (9 → 7 → 8).</p><p>Detalle importante: un comando de la estación solo cuenta cuando cambia su número de secuencia <code>cmd_seq</code>, así un mismo START nunca se ejecuta dos veces.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche); px.stars(t, 30, 7);
      const lit = new Set(); let act = null;
      for (let p = 0; p <= paso; p++) SEQ[p].forEach((id, i) => { if (p < paso || st >= i * 0.55) { lit.add(id); if (p === paso) act = id; } });
      // entrada
      px.arrow(6, 18, 18, 18, COL.teal); px.rect(4, 17, 3, 3, COL.teal);
      for (const e of AR) {
        const on = e.on(lit), c = on ? (e.c || COL.teal) : COL.linea;
        if (e.pre) px.poly(e.pre, c, e.dash || 0);
        px.arrow(e.p[0], e.p[1], e.p[2], e.p[3], c, e.dash || 0);
        if (e.lab) T(px, e.lab, e.lx, e.ly, on ? (e.c || COL.tinta) : COL.grisO, e.al || 'center');
        if (e.lab2) T(px, e.lab2, e.lx, e.ly2, on ? (e.c || COL.tinta) : COL.grisO, e.al || 'center');
      }
      rayo(px, 50, 116, lit.has(9) ? COL.amarillo : COL.grisO);
      T(px, 'EN EL AIRE', 109, 126, lit.has(9) ? COL.gris : COL.grisO, 'center');
      for (const id of Object.keys(FS).map(Number)) cajaFSM(px, id, lit.has(id) ? (id === act ? 2 : 1) : 0, t);
      if (lit.has(9)) T(px, 'HOVER EN HOME', 176, 135, COL.rojo, 'center');
      if (lit.has(10)) { T(px, 'HOVER EN SU SITIO', 321, 135, COL.ambar, 'center'); pausa(px, 366, 118, COL.ambar); }
      // ficha que viaja de un estado al siguiente
      const s = SEQ[paso], i = Math.min(s.length - 1, Math.floor(st / 0.55)), f = clamp((st - i * 0.55) / 0.4, 0, 1);
      const de = i > 0 ? s[i - 1] : paso === 0 ? null : paso === 3 ? 5 : paso === 4 ? 'aire' : SEQ[paso - 1][SEQ[paso - 1].length - 1];
      if (de !== null && f < 1) {
        const a = de === 'aire' ? { cx: 62, cy: 122 } : geo(de), b = geo(s[i]);
        const x = lerp(a.cx, b.cx, ease.inout(f)), y = lerp(a.cy, b.cy, ease.inout(f));
        px.rect(x - 2, y - 2, 5, 5, COL.amarillo); px.box(x - 3, y - 3, 7, 7, COL.negro);
      }
    },
  });

  // ============================================================ 2. arranque
  DECK.add({
    seccion: 'Misión',
    titulo: 'Arranque: rastreo, roles y homes',
    layout: 'split',
    puntos: [
      'INIT espera 1 s; <b>WAIT_TRACKING</b> exige que OptiTrack vea a los dos drones 1 s seguidos.',
      [1, '<b>ASSIGN_ROLES</b>: el dron con <b>menor x</b> es el explorador (E); el otro, el respondedor (R). Si empatan, E = dron 1.'],
      [2, '<b>Home</b> = (x, y) de cada dron en el piso. Homes a menos de 1.05 m (PID) o 0.8 m (tierra MPC) → alerta 1.'],
      [3, 'Al pedir START, la estación exige modo = modelo, E con cámara y |Δx| ≥ 5 cm; Simulink exige homes OK y fija roles.'],
    ],
    pasos: 3,
    leyendas: [
      'WAIT_TRACKING: los dos drones rastreados 1 s seguidos',
      'ASSIGN_ROLES: menor x → explorador (dron 1, el de la cámara)',
      'Homes: 1.51 m de separación, más que 1.05 m (PID) → sin alerta 1',
      'START: la estación revisa modo, cámara y |Δx|; Simulink, los homes',
    ],
    notas: '<p>Antes de volar, la tierra necesita saber dónde está cada dron. Por eso espera a que OptiTrack vea bien a los dos durante un segundo completo.</p><p>Luego asigna los roles con una regla muy simple: el que está más atrás, con menor x, es el explorador. Por eso en el laboratorio el dron 1, que trae la cámara, se coloca siempre atrás. Los números son los del estándar PID: dron 1 en x = −0.92 y dron 2 en x = 0.59.</p><p>La posición en el piso se guarda como home, el punto al que regresará cada uno. Si los homes quedan muy juntos, la tierra pone alerta 1 y rechaza START, porque despegarían uno junto al otro. El estándar pide 1.4 m o más aunque la tierra MPC acepte 0.8 m.</p><p>La estación en Python agrega sus propias revisiones: bloquea START si el modo de su config no coincide con el del modelo de tierra, si el explorador no es el dron de la cámara o si las x difieren menos de 5 cm, porque con tan poca diferencia el ruido de OptiTrack podría voltear los roles. La distancia entre homes no la revisa la estación: la revisa Simulink.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche);
      arena(px, M, { tuboC: COL.rejilla });
      const p1 = M.P(HE), p2 = M.P(HR);
      const cams = [[7, 6], [120, 6], [7, 125], [120, 125]];
      cams.forEach(([cx, cy], i) => {
        if (paso === 0) for (const q of [p1, p2]) if (st > 50 || Math.sin(t * 6 + i * 1.7 + q[0]) > -0.5) px.line(cx + 4, cy + 3, q[0], q[1], 'rgba(255,77,94,0.55)', 2);
        ART.optitrack(px, cx, cy, t + i);
      });
      if (paso >= 2) circD(px, p1[0], p1[1], 1.05 * M.s, COL.grisO, CLIP);
      if (paso >= 1) { // regla de x
        for (const [q, s, c] of [[p1, 'X=-0.92', COL.teal], [p2, 'X=0.59', COL.ambar]]) {
          px.line(q[0], q[1] + 7, q[0], 110, c, 2); px.label(s, q[0], 112, c, COL.negro, 'center');
        }
      }
      if (paso >= 2) {
        px.line(p1[0] + 7, p1[1], p2[0] - 7, p2[1], COL.tinta, 2);
        px.label('1.51 M', (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2 + 6, COL.tinta, COL.negro, 'center');
        casa(px, p1[0], p1[1] + 12, COL.teal); casa(px, p2[0], p2[1] + 12, COL.ambar);
        px.label('1.05 M', p1[0], p1[1] - 1.05 * M.s - 4, COL.gris, COL.negro, 'center');
      }
      const cE = paso >= 1 ? COL.teal : COL.gris, cR = paso >= 1 ? COL.ambar : COL.gris;
      ART.droneTop(px, p1[0], p1[1], 0, cE); ART.droneTop(px, p2[0], p2[1], 0, cR);
      px.label('DRON 1', p1[0], p1[1] - 17, cE, COL.negro, 'center');
      px.label('DRON 2', p2[0], p2[1] - 17, cR, COL.negro, 'center');
      if (paso >= 1) { px.text('E', p1[0] - 20, p1[1] - 6, cE, 2); px.text('R', p2[0] + 10, p2[1] - 6, cR, 2); }
      if (paso >= 1) { px.rect(p1[0] - 1, p1[1] + 2, 3, 2, COL.negro); px.dot(p1[0], p1[1] + 3, COL.rojo); }

      const x = 145, w = 107;
      if (paso === 0) {
        consola(px, x, 4, w, 136, '1 WAIT_TRACKING', COL.azul);
        T(px, 'INIT: 1 S', x + 4, 20, COL.grisO);
        T(px, 'OPTITRACK VE A:', x + 4, 34, COL.gris);
        const f = clamp(st / 1.2, 0, 1);
        T(px, 'DRON 1', x + 4, 48); barra(px, x + 46, 48, 54, f, COL.verde);
        T(px, 'DRON 2', x + 4, 60); barra(px, x + 46, 60, 54, f, COL.verde);
        T(px, '1 S SEGUIDO', x + 4, 76, f >= 1 ? COL.tinta : COL.grisO); chk(px, x + 74, 77, f >= 1);
        if (f >= 1) T(px, '> ASSIGN_ROLES', x + 4, 96, COL.teal);
        T(px, 'SI SE PIERDE,', x + 4, 114, COL.grisO); T(px, 'EMPIEZA DE NUEVO', x + 4, 124, COL.grisO);
      } else if (paso === 1) {
        consola(px, x, 4, w, 136, '2 ASSIGN_ROLES', COL.azul);
        T(px, 'DRON 1 X=-0.92', x + 4, 20); T(px, 'DRON 2 X=+0.59', x + 4, 31);
        T(px, 'MENOR X:', x + 4, 48, COL.gris);
        if (st > 0.5) { T(px, 'DRON 1 = E', x + 4, 60, COL.teal); chk(px, x + 68, 61, true); }
        if (st > 0.9) T(px, 'DRON 2 = R', x + 4, 72, COL.ambar);
        T(px, 'EMPATE: DRON 1', x + 4, 90, COL.grisO);
        T(px, 'E LLEVA LA', x + 4, 108, COL.gris); T(px, 'CAMARA D435I', x + 4, 118, COL.gris);
      } else if (paso === 2) {
        consola(px, x, 4, w, 136, '2 HOMES', COL.azul);
        T(px, 'HOME = (X,Y)', x + 4, 18, COL.gris); T(px, 'EN EL PISO', x + 4, 28, COL.gris);
        T(px, 'E -0.92, 0.02', x + 4, 42, COL.teal); T(px, 'R  0.59,-0.05', x + 4, 52, COL.ambar);
        T(px, 'DISTANCIA 1.51', x + 4, 66);
        T(px, 'PID >= 1.05', x + 4, 80); chk(px, x + 72, 81, st > 0.4);
        T(px, 'MPC >= 0.80', x + 4, 91); chk(px, x + 72, 92, st > 0.7);
        T(px, 'SI NO: ALERTA 1', x + 4, 106, COL.rojo);
        T(px, 'REGLA: >= 1.4 M', x + 4, 122, COL.grisO);
      } else {
        consola(px, x, 4, w, 136, 'START (CMD 1)', COL.verde);
        T(px, 'LA ESTACION', x + 4, 18, COL.gris); T(px, 'REVISA:', x + 4, 28, COL.gris);
        T(px, 'E = CAMARA', x + 4, 42); chk(px, x + 92, 43, st > 0.3);
        T(px, '|ΔX| >= 5 CM', x + 4, 53); chk(px, x + 92, 54, st > 0.6);
        T(px, 'MODO = MODELO', x + 4, 64); chk(px, x + 92, 65, st > 0.9);
        T(px, 'PY', x + 6, 84, COL.verde); T(px, 'SIM', x + 82, 84, COL.azul);
        px.line(x + 20, 87, x + 78, 87, COL.linea);
        const f = clamp((st - 1.1) / 0.6, 0, 1); if (f > 0) sobre(px, lerp(x + 22, x + 74, f), 87, COL.amarillo);
        if (st > 1.8) { T(px, 'SIM: HOMES OK', x + 4, 96, COL.azul); chk(px, x + 92, 97, true); T(px, '(SI NO, ALERTA 1)', x + 4, 106, COL.rojo); T(px, 'FIJA ROLES', x + 4, 116, COL.azul); T(px, '> 3 TAKEOFF', x + 4, 128, COL.teal); }
      }
    },
  });

  // ============================================================ 3. START: la ruta
  const TRAMOS = (() => { const r = []; for (let k = 1; k < V.length; k++) { const L = Math.hypot(V[k][0] - V[k - 1][0], V[k][1] - V[k - 1][1]); r.push([L, Math.ceil(L / 0.25 - 1e-9)]); } return r; })();
  const VLAB = [[6, -3], [5, -9], [-10, -9], [-11, -3], [5, -1], [5, -3], [-12, 3]];
  DECK.add({
    seccion: 'Misión',
    titulo: 'START: se dibuja la ruta del explorador',
    layout: 'split',
    puntos: [
      'La ruta son los <b>7 vértices</b> de <code>pista.vertices</code>: una “N” junto a los tubos (el tramo 4 no tiene tubo).',
      [1, 'Cada tramo se parte en pedazos iguales de 0.25 m o menos → <b>36 waypoints</b> (puntos de paso) sobre 7.96 m.'],
      [2, 'Se empieza por el extremo más cercano al home de E: V7 queda a 1.25 m y V1 a 1.98 m, así que la ruta <b>se invierte</b>.'],
      [2, 'Con START también se borran las alertas y R se queda esperando sobre su home.'],
    ],
    pasos: 2,
    leyendas: [
      'Los 7 vértices de la config (estacion_dual.json)',
      'Densificar: m = ceil(L / 0.25) pedazos por tramo → 1 + 35 = 36',
      'V7 está más cerca del home de E → waypoint 1 = (-1.17, -1.20)',
    ],
    notas: '<p>Un waypoint es un punto de paso. En vez de mandarle al explorador solo las esquinas, la tierra densifica la ruta: parte cada tramo en partes iguales de 0.25 m como máximo, para que la cámara barra el tubo de forma pareja.</p><p>Con los 7 vértices de la config salen exactamente 36 waypoints: el primer vértice más 35 pedazos. La tabla de la derecha muestra cuántos pedazos aporta cada tramo.</p><p>Luego viene un detalle: la tierra empieza por el extremo de la ruta más cercano al home del explorador. En el estándar el home de E está en (−0.92, 0.02), a 1.25 m del vértice 7 y a 1.98 m del vértice 1, así que la recorre al revés, desde (−1.17, −1.20). La telemetría del vuelo de las 16:25 lo confirma: la consigna de E llega a ese punto en el waypoint 1.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche);
      arena(px, M, {});
      const VP = V.map(M.P);
      const nv = paso === 0 ? clamp(Math.floor(st / 0.22) + 1, 1, 7) : 7;
      for (let i = 1; i < nv; i++) px.line(VP[i - 1][0], VP[i - 1][1], VP[i][0], VP[i][1], paso >= 1 ? COL.tealO : COL.teal);
      // waypoints
      const nw = paso === 0 ? 0 : paso === 1 ? clamp(Math.floor(st / 0.05) + 1, 1, 36) : 36;
      for (let i = 0; i < nw; i++) { const [x, y] = M.P(WPN[i]); px.rect(x - 1, y - 1, 2, 2, i === nw - 1 && paso === 1 && nw < 36 ? COL.amarillo : COL.tinta); }
      for (let i = 0; i < nv; i++) {
        const [x, y] = VP[i]; px.rect(x - 1, y - 1, 3, 3, COL.amarillo);
        if (paso === 2 && (i === 0 || i === 6)) continue;
        px.label('V' + (i + 1), x + VLAB[i][0], y + VLAB[i][1], COL.amarillo, COL.negro);
      }
      if (paso === 2) {
        const h = M.P(HE);
        const f = clamp(st / 0.6, 0, 1);
        px.line(h[0], h[1], lerp(h[0], VP[0][0], f), lerp(h[1], VP[0][1], f), COL.rojo, 2);
        px.line(h[0], h[1], lerp(h[0], VP[6][0], f), lerp(h[1], VP[6][1], f), COL.verde, 2);
        if (f >= 1) { px.label('1.98 M', 88, 46, COL.rojo, COL.negro, 'center'); px.label('1.25 M', 32, 96, COL.verde, COL.negro); }
        casa(px, h[0] - 10, h[1] + 9, COL.teal);
        ART.droneTop(px, h[0], h[1], 0, COL.teal); px.label('E', h[0], h[1] - 15, COL.teal, COL.negro, 'center');
        if (st > 0.9) {
          const pts = WP.map(M.P);
          for (let k = 0; k < 4; k++) { const [x, y] = px.along(pts, ((st - 0.9) * 0.12 + k / 4) % 1); px.rect(x - 1, y - 1, 3, 3, COL.teal); }
          const pul = Math.floor(t * 4) % 2 ? COL.amarillo : COL.ambar;
          px.circle(VP[6][0], VP[6][1], 4, pul);
          px.label('WP 1', VP[6][0] + 8, VP[6][1] + 2, COL.amarillo, COL.negro);
          px.label('WP 36', VP[0][0], VP[0][1] + 8, COL.gris, COL.negro, 'center');
        }
      }
      const x = 145, w = 107;
      if (paso === 0) {
        consola(px, x, 4, w, 136, 'RUTA DE E', COL.teal);
        T(px, 'PISTA.VERTICES', x + 4, 20, COL.gris);
        T(px, nv + ' VERTICES', x + 4, 34);
        T(px, 'LA N VA JUNTO', x + 4, 52, COL.gris); T(px, 'A LOS TUBOS', x + 4, 62, COL.gris);
        px.line(x + 4, 80, x + 20, 80, COL.tuboO); px.line(x + 4, 81, x + 20, 81, COL.tuboO); T(px, 'TUBO', x + 24, 77, COL.gris);
        px.line(x + 4, 92, x + 20, 92, COL.teal); T(px, 'RUTA', x + 24, 89, COL.gris);
        T(px, 'TRAMO 4 (V4-V5)', x + 4, 110, COL.grisO); T(px, 'SIN TUBO', x + 4, 120, COL.grisO);
      } else if (paso === 1) {
        consola(px, x, 4, w, 136, 'DENSIFICAR', COL.teal);
        T(px, 'TR', x + 4, 17, COL.gris); T(px, 'L (M)', x + 26, 17, COL.gris); T(px, 'PZS', x + 100, 17, COL.gris, 'right');
        let acc = 1;
        TRAMOS.forEach(([L, m], i) => {
          acc += m; const on = nw >= acc; const y = 28 + i * 10;
          T(px, String(i + 1), x + 6, y, on ? COL.tinta : COL.grisO); T(px, L.toFixed(2), x + 26, y, on ? COL.tinta : COL.grisO);
          T(px, String(m), x + 100, y, on ? COL.amarillo : COL.grisO, 'right');
        });
        px.rect(x + 4, 89, w - 8, 1, COL.linea);
        T(px, 'TOTAL 7.96 M', x + 4, 93, nw >= 36 ? COL.tinta : COL.grisO);
        px.text(String(nw), x + 4, 106, nw >= 36 ? COL.amarillo : COL.tinta, 2); T(px, '/ 36 WP', x + 30, 110, COL.gris);
        T(px, '1 + 35 = 36', x + 4, 127, nw >= 36 ? COL.amarillo : COL.grisO);
      } else {
        consola(px, x, 4, w, 136, 'SENTIDO', COL.teal);
        T(px, 'DESDE EL HOME', x + 4, 18, COL.gris); T(px, 'DE E HASTA:', x + 4, 28, COL.gris);
        T(px, 'V1   1.98 M', x + 4, 42, COL.rojo); T(px, 'V7   1.25 M', x + 4, 53, COL.verde); chk(px, x + 74, 54, st > 0.6);
        if (st > 0.9) {
          T(px, 'V7 ESTA MAS', x + 4, 70); T(px, 'CERCA: LA RUTA', x + 4, 80); T(px, 'SE INVIERTE', x + 4, 90, COL.amarillo);
          T(px, 'WP 1 = V7', x + 4, 106, COL.amarillo); T(px, '(-1.17, -1.20)', x + 4, 116, COL.gris); T(px, 'WP 36 = V1', x + 4, 128, COL.grisO);
        }
      }
    },
  });

  // ============================================================ 4. TAKEOFF y HOVER_READY
  const FLOOR = 124, ZS = 52;
  const Yz = z => FLOOR - z * ZS;
  DECK.add({
    seccion: 'Misión',
    titulo: 'TAKEOFF y HOVER_READY',
    layout: 'split',
    puntos: [
      '<b>TAKEOFF</b> (3): primero <code>arm</code> = 1 y, 2 s después, <code>takeoff</code> = 1 (dos pasos, como en el código base del curso).',
      [1, 'La consigna sube a cada dron en vertical sobre su home: E a <b>1.50 m</b> (1.55 m en tierra MPC) y R a <b>0.75 m</b>.'],
      [2, 'Cuando los dos están a ±0.12 m de su altura → <b>HOVER_READY</b> (4). Si en 30 s no llegan: alerta 3.'],
      [3, 'HOVER_READY: 2 s quietos y luego MISSION. En el modo MPC a bordo, aquí se pasa el switch a MPC.'],
    ],
    pasos: 3,
    leyendas: [
      'ARM: motores armados; takeoff llega 2 s después',
      'TAKEOFF = 1: suben sobre su home (E 1.50 m, R 0.75 m)',
      'Los dos dentro de ±0.12 m → estado 4 HOVER_READY',
      '2 s → MISSION. TAKEOFF: 9.8 s PID, 9.9 s crackhead; HOVER 1.98 s',
    ],
    notas: '<p>Despegar tiene dos pasos, igual que en el código base del curso: primero se arman los motores y 2 segundos después se da la orden de despegue. Ese takeoff queda fijo; un RESUME no lo vuelve a bajar.</p><p>Los dos drones suben en vertical sobre su home: el explorador a 1.5 m, para que la cámara vea una franja ancha, y el respondedor a 0.75 m. El respondedor empezó a 0.5 m, pero ahí el efecto suelo lo tiraba, por eso se subió a 0.75. En la tierra MPC el explorador sube a 1.55 m para dejar 0.8 m de separación vertical.</p><p>Cuando los dos llegan a su altura con un error de 12 cm o menos, la misión pasa a HOVER_READY y espera 2 s para que se estabilicen. Si en 30 s no llegan, hay alerta 3: la misión aborta, o cancela el despegue si nadie alcanzó a subir.</p><p>En el estándar, TAKEOFF tardó 9.8 s (PID) y 9.9 s (crackhead), y HOVER_READY 1.98 s en los dos vuelos. HOVER_READY es justo el momento en que, en el modo MPC a bordo, el operador cambia el switch de PID a MPC: nunca se despega con el MPC.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche); px.stars(t, 20, 9);
      const xE = 66, xR = 66 + Math.round(1.51 * ZS);
      px.rect(0, FLOOR + 1, 176, 20, COL.piso); px.rect(0, FLOOR + 1, 176, 1, COL.linea);
      // eje z
      px.rect(30, 30, 1, FLOOR - 29, COL.linea);
      for (const [z, s] of [[0, '0'], [0.75, '0.75'], [1.5, '1.50']]) { px.rect(28, Yz(z), 3, 1, COL.gris); T(px, s, 26, Yz(z) - 3, COL.gris, 'right'); }
      T(px, 'Z (M)', 4, 20, COL.grisO);
      // carriles con banda de +-0.12 m
      const enBanda = paso >= 2;
      for (const [z, c, s] of [[1.5, COL.teal, 'Z_E'], [0.75, COL.ambar, 'Z_R']]) {
        const y0 = Yz(z + 0.12), y1 = Yz(z - 0.12);
        px.rect(32, y0, 144, y1 - y0, enBanda ? 'rgba(123,217,104,0.16)' : 'rgba(255,255,255,0.05)');
        px.line(32, Yz(z), 175, Yz(z), c, 3);
        T(px, s, 34, Yz(z) - 10, c);
      }
      casa(px, xE, FLOOR + 10, COL.teal); casa(px, xR, FLOOR + 10, COL.ambar);
      // alturas
      let zE = 0, zR = 0;
      if (paso === 1) { const f = ease.inout(st / 2.2); zE = 1.5 * f; zR = 0.75 * clamp(f * 1.25, 0, 1); }
      else if (paso >= 2) { zE = 1.5; zR = 0.75; }
      const bob = paso >= 2 ? Math.sin(t * 2.2) * 0.6 : 0;
      if (paso === 1) { px.arrow(xE - 14, FLOOR - 4, xE - 14, Yz(1.5) + 4, COL.tealO, 2); px.arrow(xR - 14, FLOOR - 4, xR - 14, Yz(0.75) + 4, COL.ambar, 2); }
      const tp = paso === 0 && st < 0.2 ? 0 : t;
      ART.droneSide(px, xE, Yz(zE) - 2 + bob, tp, COL.teal, { cam: true });
      ART.droneSide(px, xR, Yz(zR) - 2 - bob, tp + .2, COL.ambar);
      px.label('E', xE + 13, Yz(zE) - 4, COL.teal, COL.negro); px.label('R', xR + 13, Yz(zR) - 4, COL.ambar, COL.negro);
      if (paso >= 2) { chk(px, xE + 22, Yz(1.5) - 3, true); chk(px, xR + 22, Yz(0.75) - 3, true); }
      if (paso === 3) { pausa(px, xE - 3, Yz(1.5) - 18, COL.amarillo); pausa(px, xR - 3, Yz(0.75) - 18, COL.amarillo); }

      const x = 180, w = 72;
      consola(px, x, 4, w, 136, paso >= 2 ? '4 HOVER' : '3 TAKEOFF', paso >= 2 ? COL.teal : COL.azul);
      T(px, 'ARM = 1', x + 4, 18); chk(px, x + 52, 19, true);
      if (paso === 0) {
        const f = clamp(st / 2, 0, 1);
        T(px, 'TAKEOFF EN', x + 4, 34, COL.gris); barra(px, x + 4, 46, 62, f, COL.amarillo);
        T(px, (2 * (1 - f)).toFixed(1) + ' S', x + 4, 56, COL.amarillo);
        T(px, 'HELICES', x + 4, 78, COL.gris); T(px, 'GIRANDO', x + 4, 88, COL.gris);
      } else {
        T(px, 'TAKEOFF=1', x + 4, 30); chk(px, x + 60, 31, paso >= 1);
        T(px, 'E > 1.50 M', x + 4, 46, COL.teal); T(px, 'R > 0.75 M', x + 4, 56, COL.ambar);
        if (paso >= 2) {
          T(px, '|Z-ZREF|', x + 4, 72); T(px, '<= 0.12 M', x + 4, 82); chk(px, x + 60, 83, true);
        } else T(px, 'TOPE 30 S', x + 4, 78, COL.grisO);
        if (paso === 2) T(px, '> ESTADO 4', x + 4, 100, COL.teal);
        if (paso === 3) {
          const f = clamp(st / 2, 0, 1);
          T(px, 'QUIETOS 2 S', x + 4, 98, COL.gris); barra(px, x + 4, 108, 62, f, COL.verde);
          if (f >= 1) T(px, '> MISSION', x + 4, 118, COL.teal);
          T(px, 'MODO 3: MPC', x + 4, 129, COL.morado);
        }
      }
    },
  });

  // ============================================================ 5. MISSION: E avanza y detecta
  const FOOT = [-0.354, 0.756, -0.739, 0.742];   // huella de la cámara a 1.5 m, nivelado (geo.py + config)
  const dentroHuella = (e, p) => p.x >= e[0] + FOOT[0] && p.x <= e[0] + FOOT[1] && p.y >= e[1] + FOOT[2] && p.y <= e[1] + FOOT[3];
  function huella(px, e) {
    const x0 = M.X(e[0] + FOOT[0]), x1 = M.X(e[0] + FOOT[1]), y0 = M.Y(e[1] + FOOT[3]), y1 = M.Y(e[1] + FOOT[2]);
    const a = Math.max(x0, CLIP[0]), b = Math.min(x1, CLIP[2]), c = Math.max(y0, CLIP[1]), d = Math.min(y1, CLIP[3]);
    px.rect(a, c, b - a, d - c, 'rgba(255,224,102,0.13)');
    px.poly([[a, c], [b, c], [b, d], [a, d], [a, c]], 'rgba(255,224,102,0.6)', 2);
  }
  function caja(px, pz) { const [x, y] = M.P([pz.x, pz.y]); const c = COL.amarillo; px.line(x - 5, y - 5, x - 3, y - 5, c); px.line(x - 5, y - 5, x - 5, y - 3, c); px.line(x + 5, y + 5, x + 3, y + 5, c); px.line(x + 5, y + 5, x + 5, y + 3, c); }
  DECK.add({
    seccion: 'Misión',
    titulo: 'MISSION: el explorador avanza y detecta',
    layout: 'split',
    puntos: [
      'La consigna de E es el waypoint actual. Pasa al siguiente si se queda <b>0.3 s</b> dentro de <b>0.12 m</b> (dwell).',
      [1, 'La cámara mira hacia abajo: a 1.5 m ve ~1.1 × 1.5 m del piso. YOLO marca cada pieza con confianza ≥ 0.9.'],
      [2, 'La estación junta ≥ 3 observaciones a 0.25 m y publica [id, clase, x, y, conf]; Simulink la guarda como <b>pendiente</b>.'],
      [3, 'E sigue la ruta mientras aparecen más objetivos. Un id nuevo a menos de 0.25 m de otro es un duplicado (alias).'],
    ],
    pasos: 3,
    leyendas: [
      'E salta de waypoint en waypoint: llegar a 0.12 m y quedarse 0.3 s',
      'En el waypoint 1 la cámara ya ve la toma 1 y el fuego 2',
      '3 observaciones → la estación publica → tabla de Simulink: pendiente',
      'Más adelante entra el fuego 3 (en el vuelo real, a los 17 s)',
    ],
    notas: '<p>El explorador no se mueve de corrido: salta de waypoint en waypoint. Solo pasa al siguiente cuando ya llegó, con un error menor que 12 cm, y se mantuvo ahí 0.3 s. Entre la máquina de estados y el dron hay un limitador que no deja que la consigna avance a más de 1/3 m/s.</p><p>El rectángulo amarillo es lo que ve la cámara en el piso: a 1.5 m de altura, unos 1.1 por 1.5 m, corrido 20 cm hacia adelante por cómo va montada. Por eso, ya en el waypoint 1, en la esquina de abajo, la cámara ve la toma 1 y el fuego 2; en el vuelo real las dos se vieron por primera vez a los 3 o 4 s de MISSION.</p><p>Una sola foto no basta. La estación traza un rayo de la cámara al piso para saber el (x, y) de cada caja de YOLO, junta las observaciones cercanas y solo publica el objetivo cuando tiene al menos 3. Simulink recibe los objetivos por el puente y los guarda en una tabla de 32 lugares, cada uno con estado 1 pendiente, 2 asignado o 3 visitado.</p><p>Las piezas del estándar quedan fuera de la envolvente de vuelo, en el borde de la arena; eso importa en la siguiente diapositiva.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche);
      arena(px, M, {});
      const WPP = WP.map(M.P);
      for (const [x, y] of WPP) px.rect(x - 1, y - 1, 2, 2, COL.grisO);
      for (const pz of PZ) pieza(px, pz, t);
      const hr = M.P(HR); ART.droneTop(px, hr[0], hr[1], t, COL.ambar); px.label('R', hr[0], hr[1] - 15, COL.ambar, COL.negro, 'center');
      // posición de E
      let e, k = 0, dwell = 0;
      if (paso === 0) {
        const hop = 1.05, n = 5, cyc = st > 50 ? 2.9 : st % (hop * n); k = Math.floor(cyc / hop); const ph = cyc - k * hop; // sin movimiento: E en el dwell del WP 4
        const f = clamp(ph / 0.75, 0, 1); dwell = clamp((ph - 0.75) / 0.3, 0, 1);
        e = [lerp(WP[k][0], WP[k + 1][0], ease.inout(f)), lerp(WP[k][1], WP[k + 1][1], ease.inout(f))];
        const w = M.P(WP[k + 1]);
        px.circle(w[0], w[1], Math.round(0.12 * M.s), COL.amarillo);
        if (f >= 1) anillo(px, w[0], w[1], 8, dwell, COL.verde);
        px.label('WP ' + (k + 2), w[0] + 2, w[1] - 17, COL.amarillo, COL.negro, 'center');
      } else if (paso <= 2) e = WP[0];
      else {
        const f = ease.inout(clamp(st / 2.2, 0, 1)) * 9; const i = Math.min(8, Math.floor(f));
        e = [lerp(WP[i][0], WP[i + 1][0], f - i), lerp(WP[i][1], WP[i + 1][1], f - i)];
        px.poly(WP.slice(0, i + 1).map(M.P).concat([M.P(e)]), COL.teal);
      }
      if (paso >= 1) huella(px, e);
      const visto3 = paso === 3 && dentroHuella(e, PZ[2]);
      if (paso >= 1) { caja(px, PZ[0]); caja(px, PZ[1]); }
      if (visto3) caja(px, PZ[2]);
      const pub = paso >= 2 && st > 0.9 || paso === 3;
      if (pub) { objetivo(px, PZ[0], 1); objetivo(px, PZ[1], 1); }
      // fuego 3 publicado
      let t3 = -1; if (paso === 3) { const fIn = (() => { for (let s = 0; s <= 2.2; s += 0.05) { const f = ease.inout(s / 2.2) * 9, i = Math.min(8, Math.floor(f)); const q = [lerp(WP[i][0], WP[i + 1][0], f - i), lerp(WP[i][1], WP[i + 1][1], f - i)]; if (dentroHuella(q, PZ[2])) return s; } return 99; })(); t3 = st - fIn; }
      const n3 = t3 < 0 ? 0 : Math.min(3, 1 + Math.floor(t3 / 0.25));
      if (t3 > 1.0) objetivo(px, PZ[2], 1);
      const ep = M.P(e); ART.droneTop(px, ep[0], ep[1], t, COL.teal); px.label('E', ep[0] + 11, ep[1] - 4, COL.teal, COL.negro);

      // consolas
      const x = 145, w = 107;
      consola(px, x, 4, w, 58, 'ESTACION PY', COL.verde);
      consola(px, x, 68, w, 72, 'SIMULINK', COL.azul);
      if (paso === 0) {
        T(px, 'YOLO REVISA', x + 4, 20, COL.gris); T(px, 'CADA CUADRO', x + 4, 30, COL.gris); T(px, '(SIGUIENTE PASO)', x + 4, 46, COL.grisO);
        T(px, 'CONSIGNA E:', x + 4, 82, COL.gris); T(px, 'WP ' + (k + 2) + '/36', x + 4, 92);
        T(px, 'TOL 0.12 M', x + 4, 104); T(px, 'DWELL 0.3 S', x + 4, 114); barra(px, x + 72, 115, 30, dwell, COL.verde);
        T(px, 'V <= 1/3 M/S', x + 4, 127, COL.grisO);
      } else {
        const n = paso === 1 ? Math.min(3, 1 + Math.floor(st / 0.4)) : 3;
        T(px, 'TOMA', x + 4, 17, COL.tinta); T(px, 'OBS ' + n + '/3', x + 48, 17, n >= 3 ? COL.verde : COL.amarillo);
        T(px, 'FUEGO', x + 4, 27, COL.tinta); T(px, 'OBS ' + n + '/3', x + 48, 27, n >= 3 ? COL.verde : COL.amarillo);
        if (paso === 3) { T(px, 'FUEGO', x + 4, 37, n3 ? COL.tinta : COL.grisO); T(px, 'OBS ' + n3 + '/3', x + 48, 37, n3 >= 3 ? COL.verde : n3 ? COL.amarillo : COL.grisO); }
        T(px, 'CONF >= 0.9', x + 4, 50, COL.grisO);
        if (paso === 1) { T(px, 'TODAVIA SIN', x + 4, 82, COL.gris); T(px, 'OBJETIVOS: LA', x + 4, 92, COL.gris); T(px, 'ESTACION JUNTA', x + 4, 102, COL.gris); T(px, 'OBSERVACIONES', x + 4, 112, COL.gris); }
        if (paso >= 2) {
          if (paso === 2) { const f = clamp(st / 0.8, 0, 1); if (f < 1) sobre(px, x + 80, lerp(40, 80, f), COL.amarillo); }
          T(px, 'ID CLASE  EST', x + 4, 80, COL.gris);
          const rows = [[1, 'TOMA'], [2, 'FUEGO']]; if (t3 > 1.0) rows.push([3, 'FUEGO']);
          if (pub) rows.forEach(([id, c], i) => { const y = 91 + i * 10; T(px, String(id), x + 6, y); T(px, c, x + 22, y); T(px, '1 PEND', x + 64, y, COL.rojo); });
          T(px, 'TABLA DE 32', x + 4, 128, COL.grisO);
        }
      }
    },
  });

  // ============================================================ 6. R elige el más cercano
  const R0 = [1.16, -1.31];                        // R al terminar de marcar el 3 (t = 78.4 s, vuelo_162546)
  const TG = PZ.map(p => recorte(p.x, p.y));      // punto desde donde se marca (recortado a la envolvente)
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  DECK.add({
    seccion: 'Misión',
    titulo: 'El respondedor va al objetivo más cercano',
    layout: 'split',
    puntos: [
      'Cuando R está libre elige el objetivo <b>pendiente más cercano</b> a él. No es una fila: el más viejo puede esperar.',
      [1, 'Fase 1: vuela hacia el objetivo a 0.75 m. Si la pieza está fuera de la envolvente, la marca desde el borde.'],
      [2, 'Fase 2: <b>marca 3 s</b> (<code>t_mark</code>); el reloj solo corre a ≤ 0.18 m. Luego el objetivo queda visitado.'],
      [4, 'MISSION termina cuando E acabó la ruta (+2 s), no quedan pendientes y R está libre.'],
    ],
    pasos: 4,
    leyendas: [
      'Vuelo PID 16:25, a los 78 s: pendientes 4, 5 y 6; gana el 6 (2.78 m)',
      'El 6 pasa a asignado; R vuela al borde de la envolvente (y = 1.20)',
      'Marca 3 s encima → visitado (estado 3); R espera ahí',
      'Desde ahí: 5 a 0.73 m, 4 a 2.12 m → visita 5 y luego 4',
      'E terminó + 0 pendientes + R libre → RETURN_HOME (108.9 s)',
    ],
    notas: '<p>Este es el comportamiento real del vuelo estándar PID de las 16:25. A los 78 segundos de MISSION el respondedor acaba de marcar el fuego 3, en la esquina de abajo a la derecha, y tiene tres pendientes: la toma 4, que se detectó primero, a los 50 s; el fuego 5 y la toma 6.</p><p>Si fuera una fila, iría a la 4. Pero la tierra revisa la tabla y escoge el pendiente más cercano a su posición: la 6, a 2.78 m, contra 2.82 m de la 5 y 3.51 m de la 4. Así lo dice el código, en qd2_mission_step líneas 690 a 714, y así pasó en la telemetría.</p><p>La toma 6 está en y = 1.47, fuera de la envolvente, así que el respondedor la marca desde el borde, en y = 1.20. Al llegar a 12 cm empieza a marcar: tiene que quedarse 3 s encima, y si se aleja más de 18 cm el reloj se detiene sin reiniciarse.</p><p>Desde ahí la 5 queda a 0.73 m y la 4 a 2.12 m, así que sigue con la 5 y termina con la 4, a los 109 s. Como el explorador ya había terminado la ruta, la misión pasa a RETURN_HOME.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche);
      arena(px, M, { env: true, envC: paso === 1 ? COL.amarillo : COL.grisO });
      for (const pz of PZ) pieza(px, pz, t);
      // estado de cada objetivo y posición de R
      const est = [3, 3, 3, 1, 1, 1];
      let r = R0, prog = -1, enMarca = null;
      const P6 = TG[5], P5 = TG[4], P4 = TG[3];
      if (paso === 1) { est[5] = 2; const f = ease.inout(clamp(st / 2.2, 0, 1)); r = [lerp(R0[0], P6[0], f), lerp(R0[1], P6[1], f)]; }
      else if (paso === 2) { r = P6; prog = clamp(st / 3, 0, 1); est[5] = prog >= 1 ? 3 : 2; enMarca = P6; }
      else if (paso === 3) {
        est[5] = 3;
        const s = st;
        if (s < 0.8) { est[4] = 2; const f = ease.inout(s / 0.8); r = [lerp(P6[0], P5[0], f), lerp(P6[1], P5[1], f)]; }
        else if (s < 1.4) { est[4] = 2; r = P5; prog = (s - 0.8) / 0.6; enMarca = P5; }
        else if (s < 2.4) { est[4] = 3; est[3] = 2; const f = ease.inout((s - 1.4) / 1.0); r = [lerp(P5[0], P4[0], f), lerp(P5[1], P4[1], f)]; }
        else { est[4] = 3; r = P4; prog = clamp((s - 2.4) / 0.6, 0, 1); est[3] = prog >= 1 ? 3 : 2; enMarca = P4; }
      } else if (paso === 4) { est[3] = est[4] = est[5] = 3; r = P4; }
      const rp = M.P(r);
      if (paso === 0) {
        const f = clamp(st / 0.8, 0, 1);
        [[3, '3.51'], [4, '2.82'], [5, '2.78']].forEach(([i, d]) => {
          const q = M.P([PZ[i].x, PZ[i].y]); const c = i === 5 && st > 1.0 ? COL.verde : COL.grisO;
          px.line(rp[0], rp[1], lerp(rp[0], q[0], f), lerp(rp[1], q[1], f), c, 2);
          if (f >= 1) px.label(d, q[0], q[1] + 9, i === 5 && st > 1.0 ? COL.verde : COL.gris, COL.negro, 'center');
        });
      }
      if (paso === 1) {
        const a = M.P([PZ[5].x, PZ[5].y]), b = M.P(P6); px.arrow(a[0], a[1] + 6, b[0], b[1] - 2, COL.amarillo);
        px.line(M.P(R0)[0], M.P(R0)[1], rp[0], rp[1], COL.ambar, 2);
      }
      PZ.forEach((pz, i) => objetivo(px, pz, est[i]));
      for (let i = 0; i < 6; i++) if (est[i] === 3) { const q = M.P([PZ[i].x, PZ[i].y]); ART.check(px, q[0] - 3, q[1] - 2, COL.verde); }
      if (enMarca) { const q = M.P(enMarca); circD(px, q[0], q[1], 0.18 * M.s, COL.gris); anillo(px, q[0], q[1], 11, prog, COL.verde); }
      // E ya terminó la ruta y regresa a su home
      const e0 = [0.32, 0.31], e1 = [-1.05, -0.06]; const fe = paso === 0 ? ease.inout(clamp(st / 2, 0, 1)) : 1;
      const ep = M.P([lerp(e0[0], e1[0], fe), lerp(e0[1], e1[1], fe)]);
      ART.droneTop(px, ep[0], ep[1], t, COL.teal); px.label('E', ep[0], ep[1] - 15, COL.teal, COL.negro, 'center');
      ART.droneTop(px, rp[0], rp[1], t + .3, COL.ambar); px.label('R', rp[0] - 12, rp[1] - 3, COL.ambar, COL.negro);

      const x = 145, w = 107;
      if (paso === 0) {
        consola(px, x, 4, w, 136, 'R LIBRE: ELIGE', COL.ambar);
        T(px, 'ID VISTO DIST', x + 4, 18, COL.gris);
        [[4, '50 S', '3.51'], [5, '57 S', '2.82'], [6, '64 S', '2.78']].forEach(([id, v, d], i) => {
          const y = 30 + i * 11, g = id === 6 && st > 1.0;
          T(px, String(id), x + 6, y, g ? COL.verde : COL.tinta); T(px, v, x + 26, y, COL.gris); T(px, d, x + 102, y, g ? COL.verde : COL.tinta, 'right');
        });
        if (st > 1.0) {
          T(px, 'GANA EL 6:', x + 4, 72, COL.verde); T(px, 'EL MAS CERCANO', x + 4, 82); T(px, 'NO EL MAS VIEJO', x + 4, 92, COL.gris);
        }
        T(px, 'VISTO = SEG. DE', x + 4, 114, COL.grisO); T(px, 'MISSION', x + 4, 124, COL.grisO);
      } else if (paso === 1) {
        consola(px, x, 4, w, 136, 'FASE 1: VOLAR', COL.ambar);
        T(px, 'OBJ 6 > EST. 2', x + 4, 18, COL.amarillo); T(px, '(ASIGNADO)', x + 4, 28, COL.gris);
        T(px, 'PIEZA EN', x + 4, 44, COL.gris); T(px, 'Y = 1.47: FUERA', x + 4, 54);
        T(px, 'MARCA DESDE', x + 4, 70, COL.gris); T(px, '(1.01, 1.20)', x + 4, 80, COL.amarillo);
        T(px, 'A Z_R = 0.75 M', x + 4, 98); T(px, 'LLEGA A 0.12 M', x + 4, 112, COL.gris); T(px, '> FASE 2', x + 4, 124, COL.teal);
      } else if (paso === 2) {
        consola(px, x, 4, w, 136, 'FASE 2: MARCAR', COL.ambar);
        T(px, 'T_MARK = 3 S', x + 4, 20); barra(px, x + 4, 32, 98, prog, COL.verde);
        T(px, (3 * prog).toFixed(1) + ' S', x + 4, 42, COL.verde);
        T(px, 'SOLO CUENTA', x + 4, 60, COL.gris); T(px, 'A <= 0.18 M', x + 4, 70);
        T(px, 'SI SE SALE, SE', x + 4, 84, COL.grisO); T(px, 'PAUSA EL RELOJ', x + 4, 94, COL.grisO);
        if (prog >= 1) { T(px, 'OBJ 6 > EST. 3', x + 4, 112, COL.verde); T(px, '(VISITADO)', x + 4, 122, COL.gris); }
      } else if (paso === 3) {
        consola(px, x, 4, w, 136, 'Y OTRA VEZ', COL.ambar);
        T(px, 'DESDE (1.01,1.20)', x + 4, 18, COL.gris);
        T(px, '5 A 0.73 M', x + 4, 32, COL.verde); chk(px, x + 68, 33, true);
        T(px, '4 A 2.12 M', x + 4, 43);
        T(px, 'VISITAS (S):', x + 4, 64, COL.gris);
        const vis = [['6', '91.3', true], ['5', '98.4', st > 1.4], ['4', '109.0', st >= 3.0]];
        vis.forEach(([id, s, on], i) => { const y = 76 + i * 11; T(px, id, x + 6, y, on ? COL.verde : COL.grisO); T(px, s, x + 70, y, on ? COL.tinta : COL.grisO, 'right'); });
        T(px, 'ORDEN 1 2 3 6 5 4', x + 4, 124, COL.amarillo);
      } else {
        consola(px, x, 4, w, 136, 'FIN DE MISSION', COL.teal);
        const c = [['E ACABO RUTA', 0.2], ['+2 S DE GRACIA', 0.5], ['0 PENDIENTES', 0.8], ['R LIBRE', 1.1]];
        c.forEach(([s, tt], i) => { const y = 22 + i * 13; T(px, s, x + 4, y, st > tt ? COL.tinta : COL.grisO); chk(px, x + 92, y + 1, st > tt); });
        if (st > 1.4) { T(px, '> 6 RETURN_HOME', x + 4, 84, COL.teal); T(px, 'MISSION DURO', x + 4, 104, COL.gris); T(px, '108.9 S (PID)', x + 4, 114); T(px, '79.7 S CRACKHEAD', x + 4, 126, COL.gris); }
      }
    },
  });

  // ============================================================ 7. RETURN_HOME y LANDING
  const E_ESP = [-1.05, -0.06], R_FIN = [-1.14, 1.25], VIA = [-0.20, 0.79]; // telemetría vuelo_162546 (108.96 s)
  DECK.add({
    seccion: 'Misión',
    titulo: 'RETURN_HOME sin cruzarse y LANDING',
    layout: 'split',
    puntos: [
      'La tierra revisa si las rectas a casa pasan a ≥ <b>1.10 m</b> una de otra (0.9 + 0.15 + 0.05). Si sí, regresan juntos.',
      [1, 'Si no, va primero uno rodeando al otro (o R se estaciona en un punto libre); el segundo sale cuando el primero llegó.'],
      [2, 'En home se quedan en hover: con <code>auto_land</code> = false el operador aprieta <b>LAND ALL</b>.'],
      [3, 'LANDING: baja <b>primero R</b> (el de abajo) y luego E. En el piso = z ≤ 0.08 m durante 1 s → DONE desarma.'],
    ],
    pasos: 4,
    leyendas: [
      'Vuelo PID 16:25: las rectas a casa pasan a 0.85 m < 1.10 m',
      'R va primero con un desvío que rodea a E; E espera en su sitio',
      'R llegó (1 s en home) → sale E. Los dos en hover: LAND ALL',
      'LANDING: R baja primero; cuando está en el piso, baja E',
      'DONE: arm = 0. RETURN_HOME 12.8 s y LANDING 6.4 s (medidos)',
    ],
    notas: '<p>Para regresar, la tierra planea el camino de los dos de una vez. Primero revisa si los caminos rectos a casa pasan a más de 1.10 m uno del otro; si sí, salen juntos. Eso pasó en el vuelo crackhead de las 16:45, donde las rectas quedaban a 1.37 m.</p><p>En el vuelo PID de las 16:25 no: el respondedor terminó arriba a la izquierda, en la toma 4, y su recta a casa pasaba a 0.85 m del explorador. Entonces la tierra mandó primero al respondedor con un punto de desvío que rodea al explorador a más de 1.10 m; en la telemetría ese punto queda cerca de (−0.20, 0.79). El explorador esperó en su sitio y salió cuando el respondedor ya llevaba 1 s en su home.</p><p>Con <code>auto_land</code> en false, los dos se quedan en hover hasta que el operador aprieta LAND ALL, así que RETURN_HOME incluye ese tiempo de reacción.</p><p>Al aterrizar baja primero el respondedor, que vuela más abajo, y el explorador espera arriba, alejado; así nunca baja uno a través del otro. La tierra da por aterrizado a un dron cuando lo ve a 8 cm del piso o menos durante 1 s, y en DONE desarma los motores.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche);
      arena(px, M, { tuboC: COL.rejilla });
      const hE = M.P(HE), hR = M.P(HR);
      casa(px, hE[0] - 10, hE[1] + 9, COL.teal); casa(px, hR[0] + 10, hR[1] + 9, COL.ambar);
      let e = E_ESP, r = R_FIN;
      if (paso === 0) {
        const f = clamp(st / 0.7, 0, 1), a = M.P(R_FIN);
        px.line(a[0], a[1], lerp(a[0], hR[0], f), lerp(a[1], hR[1], f), COL.ambar, 2);
        px.line(M.P(E_ESP)[0], M.P(E_ESP)[1], hE[0], hE[1], COL.teal, 2);
        if (st > 0.8) {
          const q = M.P([-0.409, 0.70]); px.line(hE[0], hE[1], q[0], q[1], COL.rojo); px.rect(q[0] - 1, q[1] - 1, 3, 3, COL.rojo);
          px.label('0.85 M', (hE[0] + q[0]) / 2 + 22, (hE[1] + q[1]) / 2 - 2, COL.rojo, COL.negro, 'center');
        }
      }
      if (paso === 1) circD(px, M.P(E_ESP)[0], M.P(E_ESP)[1], 1.10 * M.s, COL.rojo, CLIP);
      if (paso === 1) {
        const pts = [R_FIN, VIA, HR].map(M.P); px.poly(pts, COL.ambar, 2);
        const v = M.P(VIA); px.rect(v[0] - 1, v[1] - 1, 3, 3, COL.amarillo); px.label('DESVIO', v[0] + 6, v[1] - 10, COL.amarillo, COL.negro);
        const q = px.along([R_FIN, VIA, HR], ease.inout(clamp(st / 2.2, 0, 1))); r = q;
        px.label('ESPERA', M.P(E_ESP)[0] + 4, M.P(E_ESP)[1] + 12, COL.teal, COL.negro, 'center');
      }
      if (paso >= 2) { r = HR; const f = paso === 2 ? ease.inout(clamp((st - 0.3) / 0.6, 0, 1)) : 1; e = [lerp(E_ESP[0], HE[0], f), lerp(E_ESP[1], HE[1], f)]; }
      const ep = M.P(e), rp = M.P(r);
      const tt = paso === 4 ? 0 : t;
      ART.droneTop(px, ep[0], ep[1], tt, COL.teal); ART.droneTop(px, rp[0], rp[1], tt + .3, COL.ambar);
      px.label('E', ep[0], ep[1] - 15, COL.teal, COL.negro, 'center'); px.label('R', rp[0], rp[1] - 15, COL.ambar, COL.negro, 'center');
      if (paso === 4) px.label('DONE', 68, 26, COL.verde, COL.negro, 'center');

      const x = 145, w = 107;
      if (paso === 0) {
        consola(px, x, 4, w, 136, '6 RETURN_HOME', COL.teal);
        T(px, 'RECTAS A CASA:', x + 4, 18, COL.gris);
        T(px, 'SEPARACION MIN.', x + 4, 32); T(px, '0.85 M', x + 4, 42, st > 0.8 ? COL.rojo : COL.grisO);
        T(px, 'HACE FALTA', x + 4, 58, COL.gris); T(px, '>= 1.10 M', x + 4, 68);
        if (st > 0.8) { T(px, 'NO PUEDEN', x + 4, 86, COL.rojo); T(px, 'SALIR JUNTOS', x + 4, 96, COL.rojo); }
        T(px, 'CRACKHEAD: 1.37', x + 4, 116, COL.grisO); T(px, '> SALEN JUNTOS', x + 4, 126, COL.grisO);
      } else if (paso === 1) {
        consola(px, x, 4, w, 136, 'R PRIMERO', COL.ambar);
        T(px, 'R RODEA A E', x + 4, 20); T(px, 'POR FUERA DEL', x + 4, 30, COL.gris); T(px, 'CIRCULO 1.10 M', x + 4, 40, COL.rojo);
        T(px, 'E ESPERA EN', x + 4, 58); T(px, 'SU SITIO', x + 4, 68);
        T(px, 'OPCIONES:', x + 4, 90, COL.grisO); T(px, 'JUNTOS, R 1RO,', x + 4, 100, COL.grisO); T(px, 'E 1RO O R SE', x + 4, 110, COL.grisO); T(px, 'ESTACIONA', x + 4, 120, COL.grisO);
      } else if (paso === 2) {
        consola(px, x, 4, w, 136, 'EN HOME', COL.teal);
        T(px, 'R EN HOME 1 S', x + 4, 20); chk(px, x + 86, 21, true);
        T(px, 'SALE E', x + 4, 32); chk(px, x + 86, 33, st > 0.9);
        T(px, 'AUTO_LAND =', x + 4, 52, COL.gris); T(px, 'FALSE', x + 4, 62, COL.rojo);
        T(px, 'HOVER HASTA', x + 4, 78, COL.gris); T(px, 'QUE EL OPERADOR', x + 4, 88, COL.gris);
        const on = st > 1.2 && Math.floor(t * 3) % 2 === 0 || st > 50;
        px.rect(x + 14, 104, 78, 16, on ? COL.rojo : COL.panel); px.box(x + 14, 104, 78, 16, COL.rojo);
        T(px, 'LAND ALL', x + 53, 109, on ? COL.noche : COL.rojo, 'center');
      } else {
        consola(px, x, 4, w, 136, paso === 4 ? '8 DONE' : '7 LANDING', paso === 4 ? COL.verde : COL.teal);
        // vista lateral
        const fl = 132, zs = 36;
        px.rect(x + 1, fl + 1, w - 2, 6, COL.piso); px.rect(x + 1, fl, w - 2, 1, COL.linea);
        let zR = 0.75, zE = 1.5;
        if (paso === 3) { zR = 0.75 * (1 - ease.inout(clamp(st / 1.0, 0, 1))); zE = 1.5 * (1 - ease.inout(clamp((st - 1.3) / 1.2, 0, 1))); }
        else { zR = 0; zE = 0; }
        ART.droneSide(px, x + 30, fl - zE * zs - 6, tt, COL.teal, { cam: true });
        ART.droneSide(px, x + 80, fl - zR * zs - 6, tt + .2, COL.ambar);
        T(px, 'E', x + 30, fl - zE * zs - 16, COL.teal, 'center'); T(px, 'R', x + 80, fl - zR * zs - 16, COL.ambar, 'center');
        if (paso === 3) {
          T(px, '1: BAJA R', x + 4, 18, st < 1.3 ? COL.ambar : COL.grisO); chk(px, x + 64, 19, st >= 1.0);
          T(px, '2: BAJA E', x + 4, 29, st >= 1.3 ? COL.teal : COL.grisO); chk(px, x + 64, 30, st >= 2.5);
          T(px, 'PISO: Z<=0.08', x + 4, 44, COL.gris); T(px, 'DURANTE 1 S', x + 4, 54, COL.gris);
        } else {
          T(px, 'ARM = 0', x + 4, 18, COL.verde); T(px, 'MOTORES OFF', x + 4, 28, COL.gris);
          T(px, 'RETURN 12.8 S', x + 4, 44, COL.gris); T(px, 'LANDING 6.4 S', x + 4, 54, COL.gris);
        }
      }
    },
  });

  // ============================================================ 8. comandos, heartbeat y seguridad
  DECK.add({
    seccion: 'Misión',
    titulo: 'Comandos, heartbeat y seguridad',
    layout: 'split',
    puntos: [
      'Un comando solo se ejecuta si cambia <code>cmd_seq</code>; al primer contacto solo se confirma.',
      [1, 'Heartbeat: si el contador de la estación no cambia en <b>1 s</b> durante MISSION → <b>PAUSED</b>.'],
      [2, '<b>ABORT</b>: a home y en hover. <b>LAND ALL</b>: aterrizaje ordenado, primero R.'],
      [3, 'Sin rastreo más de <b>0.2 s</b> en el aire, ese dron aterriza; el otro se aparta ≥ 1.60 m.'],
      [4, 'Falla a bordo (FSM 7-9 en tierra MPC; dron “caído” en PID) → alerta 9 y la misma reacción.'],
    ],
    html: '<div class="chips" data-paso="4"><span class="chip a">1 homes cerca</span><span class="chip r">2 rastreo</span><span class="chip a">3 despegue</span><span class="chip a">4 aterrizaje</span><span class="chip r">9 falla</span><span class="chip r">10 protocolo</span></div>',
    pasos: 4,
    leyendas: [
      'Cada mensaje sube el heartbeat; un comando nuevo = cmd_seq + 1',
      'Se cae la estación: 1 s sin heartbeat → PAUSED, los dos quietos',
      'ABORT: los dos a home y en hover, hasta LAND ALL',
      'OptiTrack pierde a R 0.2 s: R aterriza, E se aparta 1.60 m',
      'Falla a bordo de R → alerta 9: E se aparta, regresa y aterriza'
    ],
    notas: '<p>La estación en Python manda a Simulink un número que crece en cada mensaje, el heartbeat, para avisar que sigue viva. Si deja de crecer más de 1 segundo durante MISSION, la tierra pausa y los dos drones se quedan en hover donde están; RESUME solo se acepta con los dos rastreados.</p><p>Los comandos llevan un número de secuencia. La tierra solo ejecuta uno cuando ese número cambia, y cuando escucha a la estación por primera vez no ejecuta lo que venga: solo lo confirma. Así un START viejo no hace despegar a nadie. Ojo: confirmar no es ejecutar; para saber si se ejecutó hay que ver el estado y la alerta.</p><p>ABORT regresa a los dos a casa y los deja en hover; LAND ALL hace el aterrizaje ordenado.</p><p>El umbral de 0.2 s sin rastreo es el mismo con el que la FSM a bordo (la del código base del curso) entra en emergencia, así que no tiene caso pausar: ese dron aterriza y nunca vuelve a recibir takeoff. El sano se aparta a 1.10 m más 0.5 m de margen por la deriva, a hasta 1.5 m/s, luego regresa y aterriza. Una falla a bordo usa la misma reacción con alerta 9. En el estándar los dos vuelos terminaron en DONE sin alertas.</p>',
    escena(px, t, paso, st) {
      st = Math.max(0, st); // el primer cuadro puede llegar con st < 0
      px.clear(COL.noche); px.stars(t, 18, 4);
      // estación y simulink
      ART.pc(px, 14, 8, t, 'PYTHON', COL.verde);
      ART.pc(px, 14, 92, t, 'SIMULINK', COL.azul);
      const cortado = paso === 1;
      px.rect(26, 37, 2, 54, cortado ? COL.grisO : COL.linea);
      if (cortado) { ART.cross(px, 24, 58, COL.rojo); }
      // corazón
      const beat = !cortado && (Math.sin(t * 8) > 0.3 || st > 50);
      const hc = cortado ? COL.grisO : COL.rojo, hx = 48, hy = 10;
      const big = beat ? 1 : 0;
      px.rect(hx - big, hy + 1, 3 + big, 3 + big, hc); px.rect(hx + 4, hy + 1, 3 + big, 3 + big, hc); px.rect(hx - big, hy + 3, 8 + 2 * big, 2, hc);
      px.rect(hx + 1, hy + 5, 5, 1, hc); px.rect(hx + 2, hy + 6, 3, 1, hc); px.dot(hx + 3, hy + 7, hc);
      const hb = 1040 + (cortado ? 0 : Math.floor(t * 20));
      T(px, 'HB', 58, 11, cortado ? COL.grisO : COL.rojo); T(px, String(hb % 10000), 48, 21, cortado ? COL.grisO : COL.tinta);
      // paquetes
      if (!cortado) {
        for (let k = 0; k < 2; k++) { const f = (t * 0.9 + k / 2) % 1; px.rect(25, lerp(40, 86, f), 4, 3, COL.verde); }
        if (paso === 0) {
          const f = clamp(st / 1.0, 0, 1), g = clamp((st - 1.2) / 0.8, 0, 1);
          if (f > 0 && f < 1) sobre(px, 38, lerp(42, 86, f), COL.amarillo);
          T(px, 'CMD_SEQ 8', 34, 50, COL.amarillo); if (g > 0 && g < 1) sobre(px, 38, lerp(86, 42, g), COL.azul);
          if (st > 2.0 || st > 50) T(px, 'ACK 8', 34, 74, COL.azul);
        }
        if (paso === 2) { const f = clamp(st / 0.6, 0, 1); if (f < 1) sobre(px, 38, lerp(42, 86, f), COL.rojo); T(px, 'ABORT', 34, 60, COL.rojo); }
      }
      // arena lateral
      const ax = 80, fl = 128;
      px.rect(ax, fl + 1, 176, 15, COL.piso); px.rect(ax, fl, 176, 1, COL.linea);
      const X = xm => 166 + xm * 50, Z = z => fl - z * 46 - 3;
      casa(px, X(-0.92), fl + 8, COL.teal); casa(px, X(0.59), fl + 8, COL.ambar);
      ART.optitrack(px, 162, 3, t);
      let xe = -0.3 + 0.15 * Math.sin(t * 0.7), xr = 0.4 - 0.15 * Math.sin(t * 0.6), ze = 1.5, zr = 0.75;
      let tE = t, tR = t + .3;
      if (paso === 1) { xe = -0.3; xr = 0.4; if (st > 1.0) { tE = t; tR = t + .3; } }
      if (paso === 2) { const f = ease.inout(clamp((st - 0.6) / 1.4, 0, 1)); xe = lerp(-0.3, -0.92, f); xr = lerp(0.4, 0.59, f); }
      if (paso === 3) {
        xe = 0.15; xr = 0.4;
        const fr = clamp((st - 0.5) / 1.2, 0, 1); zr = 0.75 * (1 - ease.inout(fr));
        const fe = ease.inout(clamp((st - 0.5) / 1.0, 0, 1)); xe = lerp(0.15, 0.4 - 1.6, fe);
      }
      let fase = 0;
      if (paso === 4) { // falla a bordo de R: E se aparta >= 1.10 m, regresa a su home y aterriza
        xr = 0.3; xe = -0.2;
        zr = 0.75 * (1 - ease.inout(clamp((st - 0.4) / 1.6, 0, 1)));
        const f1 = ease.inout(clamp((st - 0.5) / 0.7, 0, 1)), f2 = ease.inout(clamp((st - 1.6) / 0.6, 0, 1)), f3 = ease.inout(clamp((st - 2.5) / 1.0, 0, 1));
        xe = lerp(lerp(-0.2, 0.3 - 1.1, f1), -0.92, f2); ze = 1.5 * (1 - f3);
        fase = st < 0.5 ? 0 : st < 1.6 ? 1 : st < 2.5 ? 2 : 3;
      }
      // rayos de OptiTrack
      const rayos = [[xe, ze, true], [xr, zr, paso !== 3]];
      for (const [xm, z, ok] of rayos) {
        if (ok) px.line(166, 9, X(xm), Z(z), 'rgba(255,77,94,0.35)', 2);
        else { px.line(166, 9, lerp(166, X(xm), 0.5), lerp(9, Z(z), 0.5), 'rgba(255,77,94,0.35)', 2); ART.cross(px, lerp(166, X(xm), 0.5) - 2, lerp(9, Z(z), 0.5) - 2, COL.rojo); }
      }
      ART.droneSide(px, X(xe), Z(ze), ze < 0.02 ? 0 : tE, COL.teal, { cam: true });
      ART.droneSide(px, X(xr), Z(zr), zr < 0.02 ? 0 : tR, COL.ambar);
      px.label('E', X(xe) - 16, Z(ze) - 2, COL.teal, COL.negro); px.label('R', X(xr) + 13, Z(zr) - 2, COL.ambar, COL.negro);
      // textos por paso
      if (paso === 0) { px.label('MISSION', 210, 20, COL.teal, COL.negro, 'center'); }
      if (paso === 1) {
        const f = clamp(st / 1.0, 0, 1);
        T(px, 'SIN HB', 84, 20, COL.rojo); barra(px, 84, 30, 40, f, COL.rojo); T(px, (f).toFixed(1) + ' S', 128, 29, COL.rojo);
        if (f >= 1) { px.label('PAUSED', 210, 20, COL.ambar, COL.negro, 'center'); pausa(px, X(xe) - 3, Z(ze) - 16, COL.ambar); pausa(px, X(xr) - 3, Z(zr) - 16, COL.ambar); }
      }
      if (paso === 2) { px.label('9 ABORT', 210, 20, COL.rojo, COL.negro, 'center'); if (st > 2.0 || st > 50) T(px, 'HOVER EN HOME', 166, 34, COL.rojo, 'center'); }
      if (paso === 3) {
        const f = clamp(st / 0.5, 0, 1);
        T(px, 'SIN RASTREO', 84, 20, COL.rojo); barra(px, 84, 30, 40, f, COL.rojo); T(px, (0.2 * f).toFixed(1) + ' S', 128, 29, COL.rojo);
        if (st > 0.5) { px.label('ALERTA 2', 214, 20, COL.rojo, COL.negro, 'center'); rayo(px, X(xr) - 2, Z(zr) - 22, COL.amarillo); }
        if (st > 1.6) {
          const a = X(xe), b = X(0.4); px.line(a, fl - 6, b, fl - 6, COL.tinta, 2); px.rect(a, fl - 8, 1, 5, COL.tinta); px.rect(b, fl - 8, 1, 5, COL.tinta);
          px.label('1.60 M', (a + b) / 2, fl - 18, COL.tinta, COL.negro, 'center');
        }
      }
      if (paso === 4) {
        rayo(px, X(xr) - 2, Z(zr) - 22, COL.amarillo); px.label('FSM 7', X(xr) + 26, Z(zr) - 14, COL.rojo, COL.negro, 'center');
        if (st > 0.4) px.label('ALERTA 9', 230, 32, COL.rojo, COL.negro, 'center');
        [['1 APARTARSE 1.10 M', 1], ['2 REGRESAR A HOME', 2], ['3 ATERRIZAR', 3]].forEach(([s2, k], i) => T(px, s2, 84, 20 + i * 10, fase === k ? COL.amarillo : fase > k ? COL.tinta : COL.grisO));
      }
    },
  });
})();
