// 40 Modos · 7) Los vuelos del 30-nov: vuelo_191953 (PID) y vuelo_193036 (crackhead), contra el estándar del 29-nov
// Datos: docs/informe_vuelos_30nov/README.md y {pid_1919,crackhead_1930}/metricas.json (s desde que empieza MISSION:
// visitas = tiempos_visita_s - inicio de MISSION); estándar: docs/informe_vuelo_dual_29nov/{pid_1625,mpc_1645}/metricas.json
// y docs/ESTANDAR_29NOV.md. La toma rechazada: web/datos/vuelos/2026-11-30/vuelo_191953_simulink.jsonl (obs con
// t = 5.87 y 6.07 s desde MISSION, punto más cercano del tubo = su extremo (-1.17, -1.52)).
(() => {
  const V = [
    { n: 'PID', h: '19:19', c: COL.azul, ok: '5/5', mision: 110.24, std: 108.93, total: 148.9, stdT: 140.0,
      det: [8.33, 14.47, 47.03, 60.51, 61.31], vis: [68.34, 79.10, 91.52, 97.50, 110.26],
      fases: [14.6, 1.98, 110.24, 15.6, 6.46], stdF: [9.82, 1.98, 108.93, 12.84, 6.36] },
    { n: 'CRACKHEAD', h: '19:30', c: COL.naranja, ok: '6/6', mision: 75.1, std: 79.68, total: 108.9, stdT: 106.9,
      det: [3.69, 3.81, 17.43, 43.2, 46.73, 58.27], vis: [15.44, 27.16, 37.46, 57.20, 64.20, 75.12],
      fases: [9.9, 1.98, 75.1, 15.44, 6.44], stdF: [9.90, 1.98, 79.68, 8.96, 6.30] },
  ];
  const FASES = [['TAKEOFF', COL.gris], ['HOVER', COL.amarillo], ['MISSION', COL.tealO], ['RETURN', COL.verde], ['LANDING', COL.cafeC]];
  const X0 = 80, KM = 2.6, KT = 1.8;   // px por segundo: línea de MISSION y barra START->DONE
  const XM = s => X0 + s * KM;
  const APILA = [[9.0, 11.6, false], [52.8, 59.0, true]];   // pasadas con horizontal < 0.5 m (crackhead), s desde MISSION

  function moneda(px, x, y) { px.circle(x, y, 2, COL.ambar, true); px.dot(x, y - 1, COL.amarillo); }
  function centro(px, s, y, c) { px.text(s, 192, y, c, 1, 'center'); }

  // ---- pasos 0 y 1: fichas de los dos vuelos
  function fichas(px, paso) {
    const F = [
      [4, COL.azul, 'VUELO_191953 · 19:19', 'MODO PID (OPCION 1)', 'GUARD ACTIVO 62.5 S'],
      [196, COL.naranja, 'VUELO_193036 · 19:30', 'CRACKHEAD: MPC MODE EN PID', 'MPC_STATUS = 4 TODO EL VUELO'],
    ];
    F.forEach(([x, c, a, b, d], i) => {
      px.panel(x, 80, 184, 46, COL.fondo, COL.linea);
      px.rect(x, 80, 3, 46, c);
      px.text(a, x + 8, 84, c); px.text(b, x + 8, 94, COL.tinta); px.text(d, x + 8, 103, COL.gris);
      if (paso >= 1) px.text('DONE SIN ALERTAS · ' + V[i].ok, x + 8, 115, COL.verde);
    });
    if (paso === 0) centro(px, 'OTRA COLOCACION DE PIEZAS: NO REPITEN EXACTO EL ESTANDAR', 134, COL.amarillo);
    else centro(px, 'MISMOS MODOS QUE EL ESTANDAR DEL 29-NOV, CON VIDEO', 134, COL.gris);
  }

  // ---- paso 2: START -> DONE por fase, 29-nov (contorno) contra 30-nov (relleno)
  function fasesStart(px, st) {
    px.text('START -> DONE POR FASE', 4, 80, COL.tinta);
    px.text('TAKEOFF PID: 14.6 S (EST. 9.8)', 380, 80, COL.amarillo, 1, 'right');
    const a = ease.out(st / 1.6);
    V.forEach((v, i) => {
      const y0 = 90 + i * 20;
      px.text(v.n === 'PID' ? 'PID' : 'CRACK', 4, y0 + 5, v.c);
      [[v.stdF, v.stdT, '29', false], [v.fases, v.total, '30', true]].forEach(([fs, tot, dia, lleno], r) => {
        const y = y0 + r * 9;
        px.text(dia, 64, y, lleno ? v.c : COL.grisO);
        let x = X0; const lim = X0 + tot * KT * a;
        fs.forEach((d, k) => {
          const w = d * KT, x1 = Math.min(x + w, lim);
          if (x1 > x + 1) {
            if (lleno) px.rect(x, y, x1 - x - (k < 4 ? 1 : 0), 7, FASES[k][1]);
            else px.box(x, y, x1 - x - (k < 4 ? 1 : 0), 7, FASES[k][1]);
          }
          if (lleno && i === 0 && k === 0 && a > 0.5) px.box(x - 1, y - 1, w + 1, 9, COL.amarillo);
          x += w;
        });
        if (a > 0.95) px.text(tot.toFixed(1), X0 + tot * KT + 4, y, lleno ? COL.tinta : COL.grisO);
      });
    });
    let lx = X0;
    FASES.forEach(([n, c]) => { px.rect(lx, 131, 5, 5, c); px.text(n, lx + 8, 130, COL.gris); lx += 14 + px.textW(n); });
    px.text('29 = EST.', 4, 130, COL.grisO);
  }

  // ---- paso 3: la toma rechazada (vista desde arriba de la esquina de abajo a la izquierda)
  function tomaRechazada(px, t, st) {
    px.panel(4, 78, 182, 54, COL.fondo, COL.linea);
    const K = 72, MX = x => 60 + (x + 1.17) * K, MY = y => 103 - (y + 1.52) * K;   // 72 px por metro
    // tramo del tubo de (-1.17, -1.52) hacia (0.99, -1.41), cortado en el borde del panel
    const xf = -1.17 + 124 / K, ex = MX(-1.17), ey = MY(-1.52), fx = MX(xf), fy = MY(-1.52 + 0.11 * (xf + 1.17) / 2.16);
    // banda de 0.25 m alrededor del tubo (dist_max_tubo_toma_m)
    const R = 0.25 * K, ang = Math.atan2(fy - ey, fx - ex), nx = -Math.sin(ang), ny = Math.cos(ang);
    px.line(ex + nx * R, ey + ny * R, fx + nx * R, fy + ny * R, COL.verde, 2);
    px.line(ex - nx * R, ey - ny * R, fx - nx * R, fy - ny * R, COL.verde, 2);
    for (let k = 0; k <= 40; k++) {
      if (k % 4 > 1) continue;
      const a = ang + Math.PI / 2 + Math.PI * k / 40;
      px.dot(ex + R * Math.cos(a), ey + R * Math.sin(a), COL.verde);
    }
    // tubo (termina en (-1.17, -1.52))
    for (const o of [-1, 0, 1]) px.line(ex, ey + o, fx, fy + o, o < 0 ? COL.tinta : o > 0 ? COL.tuboO : COL.tubo);
    px.rect(ex - 1, ey - 2, 2, 5, COL.tuboO);
    px.text('TUBO', 150, 88, COL.gris);
    // la toma, estimada en ~(-1.45, -1.57)
    const k = ease.out(st / 1.0);
    const tx = MX(-1.45), ty = MY(-1.57);
    px.circle(tx, ty, 2, COL.cafeC, true); px.rect(tx - 2, ty - 4, 5, 2, COL.rojo);
    if (k > 0.3) px.line(tx + 3, ty - 1, lerp(tx + 3, ex - 2, k), lerp(ty - 1, ey + 1, k), COL.ambar);
    if (Math.floor(t * 2.5) % 2 || st > 3) px.circle(tx, ty - 1, 6, COL.rojo);
    px.text('0.25-0.33 M', 66, 108, COL.ambar);
    px.text('LIMITE 0.25 M', 66, 122, COL.verde);
    // texto
    const L = [['PID: 5/5 EN LUGAR DE 6/6', COL.amarillo], ['PASADO EL FINAL DEL TUBO,', COL.tinta], ['E LA VIO SOLO 2 VECES:', COL.tinta],
      ['0.245 M OK, 0.327 M RECHAZADA', COL.rojo], ['1 ACEPTADA, SE PIDEN 3', COL.grisO]];
    L.forEach(([s, c], i) => { if (st > 0.4 + i * 0.25) px.text(s, 194, 81 + i * 10, c); });
    centro(px, 'REGLA: LAS TOMAS VAN PEGADAS AL TUBO', 134, COL.amarillo);
  }

  // ---- paso 4: segunda pasada apilados del crackhead
  function apilado(px, t, st) {
    px.panel(4, 78, 182, 54, COL.fondo, COL.linea);
    const cx = 70, zE = 90, zR = 108;
    px.text('HORIZONTAL 0.02 M', 8, 81, COL.gris);
    const kE = ease.out(st / 2.0), xE = lerp(16, cx, kE);
    const kR = ease.out((st - 1.6) / 1.4);
    const hunde = Math.round(15 * kR);                    // 0.191 m a 80 px/m
    if (Math.abs(xE - cx) < 12) for (let i = 0; i < 4; i++) for (let j = 0; j < 3; j++) {
      const yy = zE + 6 + ((t * 18 + i * 5 + j * 2) % 12);
      px.rect(cx - 8 + j * 7 + (i % 2), yy, 1, 2, 'rgba(91,140,255,0.8)');
    }
    px.line(cx - 46, zR + 2, cx + 44, zR + 2, COL.ambar, 2);
    px.line(cx - 46, zR + 10, cx + 44, zR + 10, COL.rojo, 2);
    px.text('Z_R', 120, zR - 1, COL.ambar);
    px.text('-0.10', 120, zR + 7, COL.rojo);
    ART.droneSide(px, xE, zE, t, COL.teal);
    ART.droneSide(px, cx, zR + hunde, t + 0.3, COL.naranja);
    if (kR > 0.6) px.text('-0.191', 18, 121, COL.rojo);
    // Δz
    px.line(cx + 26, zE + 2, cx + 26, zR + hunde + 1, COL.teal);
    if (kE > 0.9) px.text('ΔZ 0.785', 100, 92, COL.rojo);
    // barras: cuánto bajó R bajo su consigna
    px.text('R BAJO SU CONSIGNA (M)', 194, 80, COL.tinta);
    const BX = 262, KH = 450, a = ease.out((st - 0.4) / 1.4);
    const B = [['ESTANDAR', 0.122, COL.gris], ['30-NOV', 0.191, COL.naranja], ['MPC A BORDO', 0.185, COL.morado]];
    B.forEach(([s, v, c], i) => {
      const y = 91 + i * 10, w = Math.round(v * KH * a);
      px.text(s, 194, y, c);
      px.rect(BX, y, w, 7, c);
      if (a > 0.9) px.text(v.toFixed(3), BX + w + 3, y, c);
    });
    px.rect(BX + 0.10 * KH, 88, 1, 33, COL.rojo);
    px.text('9C: 0.10', BX + 0.10 * KH, 123, COL.rojo, 1, 'center');
    centro(px, 'NUEVA: 52.8-59.0 S, R MARCABA UN FUEGO JUNTO A LA RUTA DE E', 134, COL.amarillo);
  }

  // ---- paso 5: cortes de rastreo del dron 1
  function cortes(px, t, st) {
    px.text('CORTES DE RASTREO DEL DRON 1 EN EL AIRE', 4, 80, COL.tinta);
    [['PID', 26, '1', COL.azul], ['CRACKHEAD', 33, '0', COL.naranja]].forEach(([s, n, est, c], i) => {
      const y = 91 + i * 10;
      px.text(s, 4, y, c);
      const m = Math.min(n, Math.floor(st * 20));
      for (let q = 0; q < m; q++) px.rect(X0 + q * 4, y + 2, 3, 3, COL.rojo);
      if (m === n) { px.text(String(n), 218, y, COL.tinta); px.text('EST. ' + est, 236, y, COL.grisO); }
    });
    const y = 113, k = ease.out((st - 1.6) / 1.0);
    px.text('EL MAS LARGO', 4, y, COL.gris);
    px.rect(X0, y + 1, Math.round(0.10 * 500 * k), 5, COL.verde);
    if (k > 0.9) px.text('0.10 S', X0 + 54, y, COL.verde);
    px.rect(X0 + 0.2 * 500, y - 2, 1, 11, COL.rojo);
    px.text('0.2 S ATERRIZA', X0 + 104, y, COL.rojo);
    // posible causa
    ART.optitrack(px, 282, 80, t);
    px.text('CAUSA?', 296, 82, COL.ambar);
    px.text('EL EQUIPO1', 280, 95, COL.tinta);
    px.text('RECALIBRO 18:30', 280, 104, COL.tinta);
    px.text('NO CONFIRMADO', 280, 113, COL.grisO);
    centro(px, 'ANTES DE VOLAR: REVISAR EN EL PISO EL RASTREO AL 100 %', 134, COL.amarillo);
  }

  DECK.add({
    seccion: 'Modos',
    titulo: 'Los vuelos del 30-nov: PID y crackhead',
    layout: 'wide',
    puntos: [
      'Otra colocación de piezas: <b>no son repeticiones exactas</b> del estándar. Las dos terminaron en DONE sin alertas.',
      [1, 'Crackhead <b>6/6</b> en 108.9 s con <code>mpc_status</code> = 4 todo el vuelo; PID <b>5/5</b> en 148.9 s (TAKEOFF de 14.6 s).'],
      [3, 'PID: E vio una toma 2 veces, a 0.25 y 0.33 m del tubo (límite 0.25); no se confirmó. <b>Tomas pegadas al tubo.</b>'],
      [4, 'Crackhead: pasada apilados nueva, R bajó <b>0.191 m</b> (límite 0.10). Dron 1: 26 y 33 cortes de ≤ 0.10 s.'],
    ],
    pasos: 5,
    leyendas: [
      'MISSION del 30-nov; la línea gris de abajo es la del estándar del 29-nov',
      'Visitas de R: PID 5/5 (la 1a a los 68 s), crackhead 6/6 (la 1a a los 15 s)',
      'START->DONE: 148.9 y 108.9 s; el TAKEOFF del PID tardó 14.6 s',
      'PID: E vio la toma 2 veces; la de 0.33 m del tubo se rechazó (límite 0.25)',
      'Crackhead: segunda pasada apilados; R bajó 0.191 m bajo su consigna',
      'Dron 1: 26 y 33 cortes de rastreo, todos de 0.10 s o menos, sin alertas',
    ],
    notas: '<p>El 30-nov por la tarde volamos otra vez los dos modos del estándar, y esta vez grabamos la estación en video: <code>vuelo_191953</code> en PID a las 19:19 y <code>vuelo_193036</code> en crackhead a las 19:30. Las dos terminaron en DONE sin alertas. Ojo: las piezas estaban en otra colocación, así que no son repeticiones exactas del estándar del 29-nov.</p><p>El crackhead se voló igual que el estándar: el log de respuesta de los drones da <code>mpc_status</code> = 4, PID Backup, en los dos drones desde FSM 4 hasta aterrizar; el MPC nunca mandó. Dio 6/6, MISSION de 75.1 s y START→DONE de 108.9 s, contra 79.7 y 106.9 s del estándar. El PID tardó 148.9 s de START a DONE, contra 140.0 s del estándar; el TAKEOFF tardó 14.6 s en lugar de ~9.9 porque la FSM de los drones pasó a 1 hasta 5.5 s después de START, y con estos datos no sabemos por qué. RETURN_HOME y el total incluyen lo que tardó el operador en apretar LAND ALL.</p><p>El PID quedó en 5/5: la toma de abajo a la izquierda quedó más allá del extremo del tubo, y el explorador solo la vio dos veces, a los 6 s de MISSION. La primera observación quedó a 0.245 m del tubo y se aceptó; la segunda, a 0.327 m, se rechazó, porque la estación solo acepta tomas a 0.25 m o menos. Con una sola observación aceptada no llegó a las 3 que pide la estación para confirmar una pieza. Es lo mismo que pasó el 29-nov en <code>vuelo_161822</code>, donde una toma a 0.35 m perdió todas sus observaciones: las tomas deben ir pegadas al tubo.</p><p>En el crackhead apareció una segunda pasada apilados, de 52.8 a 59.0 s desde MISSION: el respondedor estaba quieto marcando el fuego de (−0.20, 1.33), junto a la ruta del explorador, y el explorador pasó por encima. La separación horizontal llegó a 0.02 m, la Δz a 0.785 m, y el respondedor se hundió 0.191 m, casi lo mismo que con el MPC a bordo el 29-nov (0.185 m). Además, el dron 1 tuvo 26 y 33 cortes de rastreo, todos de 0.10 s o menos, debajo de los 0.2 s que lo hacen aterrizar; una posible causa, no confirmada, es que el Equipo1 recalibró OptiTrack a las 18:30 y nosotros volamos con la calibración del Team3.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // leyenda
      px.rect(X0, 3, 1, 6, COL.teal); px.text('E LA VE', X0 + 4, 3, COL.teal);
      moneda(px, X0 + 52, 6); px.text('R LA VISITA', X0 + 57, 3, COL.ambar);
      px.rect(X0 + 132, 6, 8, 1, COL.grisO); px.rect(X0 + 139, 4, 1, 3, COL.gris); px.text('ESTANDAR', X0 + 143, 3, COL.grisO);
      px.text('S DESDE MISSION', 380, 3, COL.grisO, 1, 'right');

      const crece = paso === 0 ? ease.out(st / 1.4) : 1;
      const cabeza = paso === 1 ? lerp(0, 113, ease.lin(st / 4)) : paso > 1 ? 999 : -1; // segundo que barre las visitas
      V.forEach((v, i) => {
        const y = 13 + i * 28;
        px.text(v.n, 4, y + 7, v.c); px.text(v.h, 4, y + 16, COL.grisO);
        if (cabeza >= v.vis[v.vis.length - 1]) px.text(v.ok, 40, y + 16, COL.verde);
        // MISSION del estándar del 29-nov (referencia)
        px.rect(X0, y + 16, v.std * KM, 1, COL.grisO); px.rect(XM(v.std), y + 14, 1, 3, COL.gris);
        // detecciones
        v.det.forEach(s => { if (s <= v.mision * crece) px.rect(XM(s), y, 1, 5, COL.teal); });
        // barra de MISSION
        const w = v.mision * KM * crece;
        px.rect(X0, y + 6, w, 9, v.c);
        // desde el paso 4 el cuadro rojo de 52.8-59.0 s cae sobre la palabra MISSION del crackhead: se deja solo la cifra
        const etq = (i === 1 && paso >= 4 ? '' : 'MISSION ') + v.mision.toFixed(1) + ' S';
        if (crece > 0.8) px.text(etq, X0 + w - 3, y + 7, COL.negro, 1, 'right');
        // visitas
        v.vis.forEach(s => {
          if (s > cabeza) return;
          const caida = paso === 1 ? ease.out((cabeza - s) / 6) : 1;
          moneda(px, XM(s), lerp(y + 6, y + 20, caida));
        });
        // paso 3+: la toma que se vio a los ~6 s y se rechazó
        if (i === 0 && paso >= 3 && (paso > 3 || Math.floor(t * 2.5) % 2 || st > 3)) ART.cross(px, XM(6) - 2, y - 1, COL.rojo);
        // paso 4+: pasadas apilados del crackhead
        if (i === 1 && paso >= 4) APILA.forEach(([a, b, nueva]) => {
          if (nueva && paso === 4 && st < 3 && Math.floor(t * 3) % 2) return;
          px.box(XM(a) - 1, y + 4, (b - a) * KM + 2, 13, nueva ? COL.rojo : COL.amarillo);
        });
      });
      if (paso === 1 && cabeza < 112) px.rect(XM(cabeza), 11, 1, 52, COL.amarillo);
      // eje
      px.rect(X0, 66, 112 * KM, 1, COL.linea);
      for (let s = 0; s <= 100; s += 20) { px.rect(XM(s), 66, 1, 3, COL.gris); px.text(String(s), XM(s), 70, COL.gris, 1, 'center'); }

      if (paso <= 1) fichas(px, paso);
      else if (paso === 2) fasesStart(px, st);
      else if (paso === 3) tomaRechazada(px, t, st);
      else if (paso === 4) apilado(px, t, st);
      else cortes(px, t, st);
    },
  });
})();
