// 40 Modos · 2) Modo PID: el "área restringida" = SEPARATION GUARD (qd2_separation_guard.m)
// La escena usa la geometría real del guard: cápsula de D+2m = 1.20 m alrededor de [pose E -> consigna E] y
// [consigna E -> mirada 2 m adelante]; candidatos de evasión a D+3m = 1.35 m (24 direcciones).
(() => {
  const D = 0.9, MG = 0.15, R_ZONA = D + 2 * MG, R_EV = D + 3 * MG;
  const S = 40, AX = 6, AY = 12;                       // 40 px por metro; arena de 3 x 3 m
  const MX = m => AX + (m + 1.5) * S, MY = m => AY + (1.5 - m) * S;
  const ENV = { x: [-1.35, 1.2], y: [-1.4, 1.2] };
  // ruta ilustrativa del explorador (un tramo de la N): arriba de izquierda a derecha y luego hacia abajo
  const RUTA = [[-1.2, 0.9], [1.0, 0.9], [1.0, -1.2]];
  const LR = 2.2 + 2.1;
  const H = [0.0, -1.15];   // punto de espera inicial del respondedor
  const T = [-1.05, 1.1];   // objetivo (recortado a la envolvente)

  const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1];
  const nrm = a => Math.hypot(a[0], a[1]);
  function enRuta(s) {
    s = clamp(s, 0, LR);
    if (s <= 2.2) return [lerp(-1.2, 1.0, s / 2.2), 0.9];
    return [1.0, lerp(0.9, -1.2, (s - 2.2) / 2.1)];
  }
  function dPS(p, a, b) { // distancia punto-segmento y punto más cercano
    const ab = sub(b, a), L2 = dot(ab, ab);
    const u = L2 ? clamp(dot(sub(p, a), ab) / L2, 0, 1) : 0;
    const q = [a[0] + u * ab[0], a[1] + u * ab[1]];
    return [nrm(sub(p, q)), q];
  }
  function cruza(a, b, c, d) {
    const o = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    return o(a, b, c) * o(a, b, d) < 0 && o(c, d, a) * o(c, d, b) < 0;
  }
  function dSS(a, b, c, d) {
    if (cruza(a, b, c, d)) return 0;
    return Math.min(dPS(a, c, d)[0], dPS(b, c, d)[0], dPS(c, a, b)[0], dPS(d, a, b)[0]);
  }
  // estado del explorador: pose, consigna (0.25 m adelante) y mirada (8 waypoints = 2 m después de la consigna)
  function zonaE(s) { return { pA: enRuta(s), gA: enRuta(s + 0.25), look: enRuta(s + 2.25) }; }
  const dZona = (p, z) => Math.min(dPS(p, z.pA, z.gA)[0], dPS(p, z.gA, z.look)[0]);
  const dCamino = (a, b, z) => Math.min(dSS(a, b, z.pA, z.gA), dSS(a, b, z.gA, z.look));

  // posición del explorador a lo largo de la ruta según el paso
  const S2 = 1.45; // fin del paso 2: la mirada de E ya alcanza el punto de espera de R
  const SE = [[0, 0.4, 2], [0.4, 0.9, 2], [0.9, S2, 1.5], [S2, 2.7, 3], [2.7, 3.6, 3]];
  const sDe = (paso, st) => { const [a, b, d] = SE[paso]; return lerp(a, b, ease.lin(st / d)); };

  // candidatos de evasión (anillo de 1.35 m, 24 direcciones) cuando E está al final del paso 2
  const Z2 = zonaE(S2);
  const Q = dPS(H, Z2.pA, Z2.gA)[1];
  const dAhora = Math.min(dPS(H, Z2.pA, Z2.gA)[0], nrm(sub(H, Z2.gA)));
  const dref = Math.min(nrm(sub(H, Z2.pA)), nrm(sub(H, Z2.gA)), D + MG) - 0.02;
  const CAND = [];
  let V = H, mejor = Infinity;
  for (let k = 0; k < 24; k++) {
    const ang = 2 * Math.PI * k / 24;
    const c = [clamp(Q[0] + R_EV * Math.cos(ang), ENV.x[0], ENV.x[1]), clamp(Q[1] + R_EV * Math.sin(ang), ENV.y[0], ENV.y[1])];
    const dpos = Math.min(dPS(Z2.pA, H, c)[0], dPS(Z2.gA, H, c)[0]);
    const dc = Math.min(dZona(c, Z2), nrm(sub(c, Z2.gA)));
    const dcam = Math.min(dSS(H, c, Z2.pA, Z2.gA), dpos);
    const ok = dpos >= dref && dc >= R_ZONA && dcam >= Math.min(dAhora, R_ZONA) - 0.02;
    CAND.push({ c, ok });
    if (ok) { const costo = nrm(sub(c, H)) + 0.5 * nrm(sub(c, T)); if (costo < mejor) { mejor = costo; V = c; } }
  }
  // momento del paso 3 en que el camino V -> T queda libre (>= 1.20 + 0.05 de histéresis)
  let stLibre = 3;
  for (let s = 0; s <= 3; s += 0.05) { if (dCamino(V, T, zonaE(sDe(3, s))) >= R_ZONA + 0.05) { stLibre = s; break; } }
  const VUELO_T = 2.0, MARCA = 3.0;

  function posR(paso, st) {
    if (paso <= 1) return H;
    if (paso === 2) return st < 1.8 ? H : (() => { const a = ease.inout((st - 1.8) / 1.2); return [lerp(H[0], V[0], a), lerp(H[1], V[1], a)]; })();
    if (paso === 3) { const a = ease.inout((st - stLibre - 0.2) / VUELO_T); return [lerp(V[0], T[0], a), lerp(V[1], T[1], a)]; }
    return T;
  }

  function capsula(px, z) {
    // relleno por renglones (rectángulos translúcidos) y borde en pixeles
    for (let y = AY; y <= AY + 3 * S; y++) {
      let x0 = -1;
      for (let x = AX; x <= AX + 3 * S + 1; x++) {
        const m = [(x - AX) / S - 1.5, 1.5 - (y - AY) / S];
        const d = x <= AX + 3 * S ? dZona(m, z) : 99;
        const dentro = d <= R_ZONA;
        if (dentro && x0 < 0) x0 = x;
        if (!dentro && x0 >= 0) { px.rect(x0, y, x - x0, 1, 'rgba(255,77,94,0.16)'); x0 = -1; }
        if (dentro && d > R_ZONA - 1.2 / S) px.dot(x, y, COL.rojo);
      }
    }
  }

  DECK.add({
    seccion: 'Modos',
    titulo: 'Modo PID: el área restringida (el guard)',
    layout: 'split',
    puntos: [
      'Regla del modo PID: nunca uno encima del otro; separación horizontal ≥ <b>d_min_h = 0.9 m</b> (+ margen m = 0.15 m).',
      [0, 'Zona de E: una <b>cápsula</b> de 1.20 m alrededor del tramo pose→consigna y de la mirada 2 m adelante.'],
      [1, 'Si el camino de R cruza la cápsula, R se queda en un <b>punto de espera</b>. E manda: solo espera si R queda a &lt; 1.05 m.'],
      [2, 'Si la cápsula alcanza a R, R se <b>evade</b> a uno de 24 candidatos a 1.35 m. Mientras R marca, el que espera es E.'],
      [4, 'Seguro, pero lento: en el estándar el guard estuvo activo <b>66 s, el 61 % de MISSION</b>.'],
    ],
    pasos: 4,
    leyendas: [
      'cápsula roja = zona de E: 1.20 m alrededor de su tramo + 2 m adelante',
      'R recibe un objetivo, pero su camino cruza la cápsula: espera',
      'la cápsula alcanza el punto de espera: R salta a un candidato seguro',
      'E se aleja, el camino queda a >= 1.20 m: R sale y marca 3 s',
      'costo: guard activo 66 s de los 108.9 s de MISSION (61 %)',
    ],
    notas: '<p>Lo que el equipo llamó "área restringida" en el código se llama SEPARATION GUARD (<code>qd2_separation_guard.m</code>). Es un filtro de tierra que corrige las consignas antes de mandarlas, y solo existe en la tierra PID. La regla base es d_min_h = 0.9 m en horizontal, más un margen m = 0.15 m que da tres radios: 1.05, 1.20 y 1.35 m.</p><p>La zona de E no es un círculo: es una cápsula alrededor del tramo que va de la posición de E a su consigna, más el tramo hacia el punto que está 8 waypoints (2 m) adelante en la ruta. Así R no se refugia justo donde E va a pasar.</p><p>Si el camino de R a su objetivo pasa a menos de 1.20 m de esa zona, R se queda en un punto de espera. Si la cápsula alcanza ese punto, R busca un punto de evasión: prueba 24 direcciones en un anillo de 1.35 m (también uno de 1.25 m y un retroceso de 0.4 m) y elige el seguro que menos lo aleja de su meta. En la escena los puntos verdes son los candidatos seguros con la geometría real.</p><p>Es seguro, pero lento: en el vuelo estándar PID el guard estuvo activo 66 s, el 61 % de MISSION, y la separación mínima fue 1.21 m.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // arena
      px.rect(AX, AY, 3 * S, 3 * S, COL.fondo);
      px.grid(AX, AY, 3 * S, 3 * S, S / 2, COL.rejilla);
      px.box(AX, AY, 3 * S + 1, 3 * S + 1, COL.linea);
      px.poly([[MX(ENV.x[0]), MY(ENV.y[1])], [MX(ENV.x[1]), MY(ENV.y[1])], [MX(ENV.x[1]), MY(ENV.y[0])], [MX(ENV.x[0]), MY(ENV.y[0])], [MX(ENV.x[0]), MY(ENV.y[1])]], COL.grisO, 2);
      px.text('ARENA 3 X 3 M (VISTA DE ARRIBA)', AX, 3, COL.grisO);
      px.poly(RUTA.map(p => [MX(p[0]), MY(p[1])]), COL.tealO, 1);

      const sE = sDe(paso, st), z = zonaE(sE);
      capsula(px, z);
      // tramo pose -> consigna y mirada
      px.line(MX(z.pA[0]), MY(z.pA[1]), MX(z.gA[0]), MY(z.gA[1]), COL.teal);
      px.line(MX(z.gA[0]), MY(z.gA[1]), MX(z.look[0]), MY(z.look[1]), COL.teal, 2);
      px.rect(MX(z.look[0]) - 1, MY(z.look[1]) - 1, 3, 3, COL.teal);

      const r = posR(paso, st);
      // objetivo
      if (paso >= 1) {
        const marcando = paso === 4 || (paso === 3 && st > stLibre + 0.2 + VUELO_T);
        ART.marker(px, MX(T[0]), MY(T[1]), COL.rojo, t);
        ART.fire(px, MX(T[0]), MY(T[1]) + 3, t, 0.8);
        if (marcando) {
          const f = paso === 4 ? 1 : clamp((st - stLibre - 0.2 - VUELO_T) / MARCA, 0, 1);
          px.circle(MX(T[0]), MY(T[1]), 9, COL.ambar);
          px.label(f < 1 ? 'MARCA ' + Math.ceil(MARCA * (1 - f)) + ' S' : 'MARCADO', MX(T[0]) + 12, MY(T[1]) - 3, COL.ambar);
        }
      }
      // candidatos de evasión
      if (paso === 2 && st > 1.5 || paso === 3 && st < 1) {
        px.rect(MX(Q[0]) - 1, MY(Q[1]) - 1, 3, 3, COL.ambar);
        for (const k of CAND) px.rect(MX(k.c[0]) - 1, MY(k.c[1]) - 1, 2, 2, k.ok ? COL.verde : COL.grisO);
        px.rect(MX(V[0]) - 2, MY(V[1]) - 2, 4, 4, COL.ambar);
      }
      // camino de R a su objetivo: color según la regla real del guard
      if (paso >= 1 && paso < 4 && !(paso === 3 && st > stLibre + 0.2 + VUELO_T)) {
        const libre = dCamino(r, T, z) >= R_ZONA;
        px.line(MX(r[0]), MY(r[1]), MX(T[0]), MY(T[1]), libre ? COL.verde : COL.rojo, 2);
      }
      ART.droneTop(px, MX(z.pA[0]), MY(z.pA[1]), t, COL.teal, 'E');
      ART.droneTop(px, MX(r[0]), MY(r[1]), t + 0.3, COL.ambar);
      px.text('R', MX(r[0]) + 8, MY(r[1]) + 3, COL.ambar);
      const esperando = (paso === 1) || (paso === 2 && st < 1.8) || (paso === 3 && st < stLibre + 0.2);
      if (esperando && Math.floor(t * 2) % 2 === 0) px.label('ESPERA', MX(r[0]), MY(r[1]) + 10, COL.ambar, COL.negro, 'center');

      // ---- panel derecho: radios y estado
      const PX0 = 134;
      px.panel(PX0, 12, 118, 76, COL.fondo, COL.linea);
      px.text('RADIOS (D = 0.9)', PX0 + 4, 16, COL.tinta);
      const filas = [
        ['0.90', 'MINIMO D', COL.gris, -1],
        ['1.05', 'E ESPERA', COL.teal, 1],
        ['1.20', 'ZONA DE E', COL.rojo, 0],
        ['1.35', 'EVASION', COL.ambar, 2],
      ];
      filas.forEach(([v, d, c, p], i) => {
        const y = 29 + i * 11;
        const on = p === paso || (p === 0 && paso === 3);
        if (on) px.rect(PX0 + 2, y - 2, 114, 11, COL.panel);
        px.rect(PX0 + 5, y + 1, 5, 5, c);
        px.text(v, PX0 + 14, y, on ? COL.tinta : COL.gris);
        px.text(d, PX0 + 42, y, on ? c : COL.grisO);
      });
      px.text('M = 0.15 MARGEN', PX0 + 4, 76, COL.grisO);

      px.panel(PX0, 94, 118, 42, COL.noche, COL.linea);
      const msg = [
        ['CAPSULA = TRAMO', 'E->CONSIGNA + 2 M', 'ADELANTE (8 WP)'],
        ['CAMINO DE R CRUZA', 'LA CAPSULA:', 'R ESPERA'],
        ['24 CANDIDATOS', 'A 1.35 M; VERDE =', 'SEGURO'],
        ['CAMINO A >= 1.20 M', 'R SALE Y MARCA', ''],
        ['GUARD ACTIVO', '66 S DE 108.9 S', ''],
      ][paso];
      msg.forEach((l, i) => px.text(l, PX0 + 4, 98 + i * 10, i === 0 ? COL.amarillo : COL.gris));
      if (paso === 4) {
        const a = ease.out(st / 1.2);
        px.rect(PX0 + 4, 120, 108, 7, COL.panel);
        px.rect(PX0 + 4, 120, Math.round(108 * 0.61 * a), 7, COL.rojo);
        px.text(Math.round(61 * a) + ' %', PX0 + 6 + Math.round(108 * 0.61 * a), 120, COL.tinta);
      }
    },
  });
})();
