// 50 Control (3/3): datos reales de vuelo (altura del explorador, downwash) y el switch PID <-> MPC con el resumen.
(() => {
  const SEC = 'Control';

  function droneTilt(px, cx, cy, ang, t, color = COL.teal) {
    const c = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * c + w * s, cy + u * s - w * c];
    for (let u = -4; u <= 4; u += 0.5) for (let w = -2.5; w <= 0; w += 0.5) { const p = P(u, w); px.dot(p[0], p[1], color); }
    const a = P(-9, 0), b = P(9, 0); px.line(a[0], a[1], b[0], b[1], COL.gris);
    const f = Math.floor(t * 18) % 2;
    for (const sd of [-1, 1]) {
      const bw = f ? 3.5 : 2;
      const h0 = P(sd * 7, 0), h1 = P(sd * 7, 1.5); px.line(h0[0], h0[1], h1[0], h1[1], COL.gris);
      const q0 = P(sd * 7 - bw, 2), q1 = P(sd * 7 + bw, 2); px.line(q0[0], q0[1], q1[0], q1[1], COL.tinta);
      const l0 = P(sd * 5, -2.5), l1 = P(sd * 5, -5); px.line(l0[0], l0[1], l1[0], l1[1], COL.grisO);
    }
  }
  function candado(px, x, y, c = COL.amarillo) { // candado de 9x11 con esquina sup. izq. en (x, y)
    px.circle(x + 4, y + 4, 3, c); px.rect(x, y + 4, 9, 7, c); px.rect(x + 4, y + 6, 1, 3, COL.negro);
  }

  // ------------------------------------------------------------ 7. altura del explorador (datos reales)
  // caja negra, explorador (dron 1), primeros 30 s de MISSION, 5 Hz. Error = z - consigna en cm
  // (series.json: vuelo_162546 consigna 1.50 m, vuelo_164516 y vuelo_060324 consigna 1.55 m)
  const E7 = [
    [16.3,16.3,16.3,16.6,16.0,15.2,14.6,14.9,14.9,14.0,13.2,13.0,12.5,11.5,10.6,10.0,9.3,8.8,8.2,7.5,7.7,7.7,7.6,7.0,6.5,6.6,7.0,6.8,6.1,5.4,4.9,4.5,4.5,4.4,4.1,3.6,3.4,3.5,3.5,3.8,4.6,5.0,5.0,4.1,3.4,3.3,3.0,2.9,2.9,3.0,2.4,2.3,2.6,2.3,2.5,2.4,2.2,2.0,2.1,2.5,3.1,2.8,2.7,2.7,2.7,2.7,2.7,3.0,2.8,2.1,1.6,0.5,0.4,1.1,1.6,1.7,1.5,0.8,0.6,1.1,1.2,0.8,0.3,0.5,0.2,-0.3,-0.5,-0.2,-0.1,-0.1,-0.1,-0.2,-0.1,0.3,0.1,-0.4,0.0,-0.1,-0.3,-0.5,-0.4,-0.4,0.3,0.5,1.2,1.6,1.0,0.5,0.2,0.4,0.7,1.2,1.0,0.4,-0.4,-0.3,-0.2,-0.4,-0.4,-0.1,0.5,0.6,0.2,-0.2,-0.7,-0.8,-1.2,-1.3,-0.7,-0.1,0.5,0.6,0.5,0.4,0.5,0.2,0.5,0.7,0.8,0.9,0.7,0.5,0.6,1.6,1.8,1.5,1.5,1.4,1.2,1.3,1.0],
    [16.8,17.2,17.1,16.8,17.3,17.0,16.6,15.9,15.5,14.8,14.6,13.7,13.0,12.3,11.8,12.2,12.4,11.2,10.8,10.3,10.3,9.5,9.3,8.5,8.1,7.7,6.8,6.1,5.7,5.6,5.7,5.7,5.5,5.4,5.0,4.7,4.3,4.1,4.2,3.8,3.3,3.1,2.8,2.5,1.8,1.3,1.9,1.8,1.7,2.5,2.7,2.3,2.4,3.3,3.7,3.5,3.1,2.9,2.8,3.0,3.1,2.7,2.8,2.9,3.2,3.2,3.1,2.2,1.3,1.2,0.7,0.7,0.6,0.4,1.0,0.9,0.3,0.2,0.3,0.3,-0.1,0.0,-0.2,-0.3,-0.3,-0.6,-0.4,0.3,0.1,0.4,0.9,0.7,0.6,0.7,0.5,0.4,0.8,0.8,1.3,1.6,1.4,0.7,0.3,-0.3,-0.7,-0.8,-0.4,-0.6,-0.8,-1.0,-1.2,-1.4,-1.4,-1.3,-0.8,0.1,0.2,0.0,-0.5,-1.2,-1.7,-1.8,-1.6,-1.6,-1.7,-1.7,-2.2,-2.6,-2.2,-1.5,-1.2,-1.3,-1.6,-1.8,-1.5,-1.5,-1.7,-1.5,-1.2,-1.1,-0.6,-0.3,-0.3,0.1,0.2,0.1,0.2,0.4,0.2,-0.1,0.2],
    [4.1,3.6,3.1,1.7,0.2,-0.4,-0.2,-0.1,0.0,0.8,0.9,0.6,0.1,0.0,0.2,-0.1,0.1,0.8,0.8,0.4,-0.2,-0.3,-0.1,0.1,0.0,-0.3,0.0,0.6,0.5,0.0,-0.1,0.0,0.0,-0.4,-1.0,-0.7,-0.6,-0.1,0.1,0.2,-0.4,-1.1,-0.9,-0.6,-0.4,-0.8,-0.5,0.3,0.0,-0.6,-0.3,0.3,0.7,0.6,-0.1,-0.2,-0.4,-0.6,-1.0,-1.2,-0.9,-0.6,-0.3,-0.3,-0.2,0.0,0.0,-0.1,-0.2,-0.6,-0.8,-0.9,-0.7,-0.2,-0.1,-0.2,-0.4,0.3,0.7,0.8,0.4,0.4,1.0,1.2,1.0,0.7,0.2,-0.1,-0.5,-0.6,-0.4,0.2,0.4,0.3,0.2,-0.3,-0.5,-0.3,-0.5,-0.4,0.3,0.8,0.6,0.5,0.3,0.2,0.2,0.1,-0.2,-0.5,-0.6,-0.8,-0.7,-0.5,-0.3,0.1,0.4,0.5,0.3,0.1,-0.2,-0.6,-0.7,-0.2,0.2,0.1,-0.3,-0.6,-0.4,-0.2,-0.2,-0.6,-0.6,0.0,0.3,-0.2,-0.8,-0.9,-0.4,-0.6,-0.7,-0.6,-0.2,0.9,1.0,-0.1,-0.8,-0.8,-0.3,0.1,0.3],
  ].map(a => a.map((e, i) => [i * 0.2, e]));
  const S7 = [
    { n: 'PID', v: '162546', ent: '+16 CM', p95: '2.2', c: COL.verde },
    { n: 'CRACKHEAD', v: '164516', ent: '+17 CM', p95: '2.5', c: COL.naranja },
    { n: 'MPC A BORDO', v: '060324', ent: '+4 CM', p95: '1.15', c: COL.morado },
  ];

  DECK.add({
    seccion: SEC,
    titulo: 'Altura del explorador: PID, crackhead y MPC',
    layout: 'wide',
    puntos: [
      [1, '<b>PID</b> (vuelo_162546): entra <b>16 cm</b> arriba (sobrepaso del despegue) y tarda 8.6 s en quedar a ±5 cm.'],
      [2, '<b>Crackhead</b> (vuelo_164516): mismo PID a bordo, curva de la misma forma: entra 17 cm arriba y baja en varios segundos.'],
      [3, '<b>MPC a bordo</b> (vuelo_060324): sube en PID Backup a +14 cm; en HOVER_READY el MPC lo baja en ~0.6 s y entra <b>4 cm</b> arriba.'],
      [4, 'Sin los primeros 8 s, el p95 del error en MISSION es <b>2.2 / 2.5 / 1.15 cm</b>: casi toda la diferencia es la entrada.'],
    ],
    pasos: 4,
    leyendas: [
      'Explorador, primeros 30 s de MISSION; caja negra remuestreada a 5 Hz',
      'PID: el sobrepaso del despegue baja despacio con la integral de z',
      'Crackhead: mismo PID a bordo, misma forma de curva',
      'MPC a bordo: borra el sobrepaso del despegue antes de MISSION',
      'Honesto: ya en régimen, los tres quedan en 1-2.5 cm (p95)',
    ],
    notas: '<p>Esta es la gráfica que mejor resume la diferencia entre leyes de control, y son datos reales de las cajas negras: la altura del explorador menos su consigna en los primeros 30 s de MISSION. En el modo PID y en el crackhead vuela el mismo PID a bordo, y en los dos el explorador hereda el sobrepaso del despegue: entra 16-17 cm alto y la integral de z lo baja en varios segundos. Con el MPC a bordo el dron despegó en PID Backup y subió con el mismo sobrepaso, unos 14 cm; el switch se pasó a MPC en HOVER_READY, el MPC lo bajó en ~0.6 s y el dron entró a MISSION apenas 4 cm alto. Esa es la mejora real del MPC: la altura de la cámara justo cuando salen las primeras detecciones. Pero seamos honestos: sin los primeros 8 s, el p95 del error en toda la MISSION es 2.2 cm (PID), 2.5 cm (crackhead) y 1.15 cm (MPC); en régimen la diferencia es chica. Además, el vuelo MPC fue en la mañana (otra calibración y otras piezas) y es un solo vuelo por condición; la comparación justa del controlador es contra vuelo_052649 (misma tierra, PID Backup), que da 1.4 contra 1.15 cm.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const box = { x: 30, y: 12, w: 344, h: 110 }, yr = [-4, 18];
      const prog = clamp(st / 3, 0, 1);
      const ser = [{ pts: [[0, 0], [30, 0]], color: COL.amarillo, dash: 2 }];
      S7.forEach((s, i) => { if (paso > i + 1 || paso >= 4) ser.push({ pts: E7[i], color: s.c }); });
      const M = ART.plot(px, box, [0, 30], yr, ser, { yticks: [0, 5, 10, 15], xticks: [0, 5, 10, 15, 20, 25, 30], xfmt: v => v + ' S', ylabel: 'ALTURA - CONSIGNA (CM)' });
      if (paso >= 1 && paso <= 3) { // serie nueva, dibujandose
        const pts = E7[paso - 1], c = S7[paso - 1].c; let prev = null;
        for (const p of pts) { if (p[0] > 30 * prog) break; const q = [M.X(p[0]), M.Y(p[1])]; if (prev) px.line(prev[0], prev[1], q[0], q[1], c); prev = q; }
        if (prev && prog < 1) px.rect(prev[0] - 1, prev[1] - 1, 3, 3, COL.tinta);
      }
      px.label('CONSIGNA', M.X(30) - 2, M.Y(0) + 4, COL.amarillo, COL.noche, 'right');
      S7.forEach((s, i) => { if (paso >= i + 1) px.text(s.n + ': ENTRA ' + s.ent, 170, 16 + i * 10, s.c); });
      if (paso >= 4) {
        const a = ease.out(st / 0.8);
        px.rect(M.X(0), box.y + 1, Math.round((M.X(8) - M.X(0)) * a), box.h - 2, 'rgba(255,77,94,0.13)');
        px.line(M.X(8), box.y + 1, M.X(8), box.y + box.h - 2, COL.rojo, 2);
        px.label('PRIMEROS 8 S', M.X(4), M.Y(-2.6), COL.rojo, COL.noche, 'center');
        px.text('P95 SIN LOS PRIMEROS 8 S:', 170, 52, COL.tinta);
        px.text('PID 2.2', 170, 63, COL.verde); px.text('CRACK 2.5', 222, 63, COL.naranja); px.text('MPC 1.15 CM', 286, 63, COL.morado);
      }
    },
  });

  // ------------------------------------------------------------ 8. downwash (datos reales)
  // vuelo_060324, 68-78 s desde MISSION, 5 Hz (series.json)
  const D8 = {
    z2: [0.735,0.737,0.748,0.748,0.742,0.739,0.732,0.719,0.697,0.677,0.681,0.711,0.738,0.743,0.735,0.718,0.697,0.675,0.649,0.621,0.591,0.572,0.566,0.566,0.579,0.598,0.624,0.657,0.705,0.768,0.829,0.841,0.818,0.793,0.784,0.78,0.77,0.764,0.757,0.756,0.753,0.755,0.758,0.751,0.746,0.755,0.763,0.768,0.772,0.771,0.767],
    z1: [1.55,1.547,1.546,1.553,1.559,1.554,1.547,1.546,1.551,1.557,1.561,1.561,1.558,1.552,1.547,1.548,1.553,1.553,1.551,1.55,1.552,1.55,1.548,1.546,1.545,1.543,1.541,1.543,1.544,1.545,1.544,1.537,1.532,1.536,1.54,1.543,1.546,1.549,1.554,1.554,1.556,1.557,1.556,1.558,1.556,1.556,1.554,1.551,1.548,1.545,1.547],
    dh: [0.738,0.67,0.598,0.524,0.45,0.376,0.3,0.217,0.13,0.05,0.005,0.006,0.034,0.073,0.101,0.11,0.105,0.094,0.084,0.085,0.092,0.103,0.11,0.114,0.119,0.13,0.144,0.155,0.16,0.164,0.169,0.176,0.187,0.2,0.215,0.229,0.239,0.243,0.245,0.248,0.251,0.258,0.268,0.286,0.31,0.339,0.377,0.425,0.485,0.56,0.647],
    dv: [0.815,0.81,0.798,0.805,0.818,0.815,0.815,0.827,0.854,0.88,0.88,0.849,0.82,0.809,0.812,0.83,0.856,0.879,0.901,0.929,0.96,0.978,0.981,0.98,0.967,0.946,0.917,0.885,0.839,0.777,0.715,0.696,0.714,0.743,0.756,0.763,0.776,0.785,0.797,0.798,0.803,0.802,0.798,0.807,0.81,0.801,0.791,0.783,0.776,0.774,0.78],
  };
  const at8 = (arr, tt) => { const f = clamp((tt - 68) / 0.2, 0, arr.length - 1), i = Math.floor(f), j = Math.min(i + 1, arr.length - 1); return lerp(arr[i], arr[j], f - i); };
  const T_MIN = 72.54, T_MAX = 74.14;

  DECK.add({
    seccion: SEC,
    titulo: 'Downwash: el chorro del dron de arriba',
    layout: 'wide',
    puntos: [
      'Modelo del chorro: una campana (σ = 0.25 m) bajo el dron de arriba; con él, el MPC pide empuje extra antes: <b>feedforward</b>.',
      [1, 'vuelo_060324: con el explorador encima, el respondedor bajó a 0.565 m, <b>0.185 m</b> bajo su consigna.'],
      [2, 'F0 = 5.9 N era un <b>supuesto</b>; medido: <b>15.7 N</b> (2.7×). El feedforward cubría ~1/3 y el empuje tocó 30 N.'],
      [3, 'Al recuperarse rebotó a 0.843 m y la Δz bajó a <b>0.70 m</b> (mínimo de diseño: 0.8 m).'],
    ],
    pasos: 3,
    leyendas: [
      'El explorador (1.55 m) se acerca por arriba al respondedor (0.75 m)',
      'Pasa encima: el chorro hunde al respondedor 0.185 m (9c pide <= 0.10)',
      'El modelo esperaba ~1/3 de la fuerza real: F0 5.9 N contra 15.7 N',
      'La corrección se pasa: rebote a 0.843 m y Δz de 0.70 m',
    ],
    notas: '<p>Cuando el explorador pasa encima del respondedor, el chorro de aire de sus hélices empuja hacia abajo al de abajo. El MPC tiene un modelo de ese chorro: una campana gaussiana en la distancia horizontal (σ = 0.25 m) que decae con la separación vertical. Como conoce la pose del otro dron, puede pedir empuje extra antes de hundirse: eso es un feedforward. El problema es que F0 = 5.9 N se supuso sin medirlo. Con el empuje que registró el MPC del respondedor en este vuelo se midieron unos 8.5 N con el explorador justo encima, y el ajuste del modelo da F0 = 15.7 N, 2.7 veces más. El feedforward cubrió como un tercio, el observador de z tuvo que poner el resto y llegó tarde: el respondedor bajó 0.185 m y su empuje llegó al límite de 30 N. Luego la corrección se pasó, rebotó hasta 0.843 m y la Δz bajó a 0.70 m, debajo del mínimo de diseño de 0.8 m. El binario del estándar sigue con 5.9 N; la gráfica es la serie real de la caja negra a 5 Hz.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let tt = 68;
      if (paso === 1) tt = lerp(68, T_MIN, ease.lin(st / 4));
      if (paso === 2) tt = T_MIN;
      if (paso === 3) tt = lerp(T_MIN, 78, ease.lin(st / 5));
      const z1 = at8(D8.z1, tt), z2 = at8(D8.z2, tt), dh = at8(D8.dh, tt), dv = z1 - z2;
      // ---- escena lateral
      const Yz = z => 138 - z * 60, XR = 92, XE = XR - dh * 60;
      px.rect(0, 138, 172, 6, COL.piso);
      px.line(XR - 12, Yz(0.75), 124, Yz(0.75), COL.amarillo, 2);
      // chorro: particulas que caen en campana bajo el explorador
      const y0 = Yz(z1) + 6, y1 = Math.min(136, Yz(z2) - 3);
      for (let i = 0; i < 46; i++) {
        const ox = 15 * Math.sin(i * 1.7) * Math.abs(Math.sin(i * 0.9 + 0.4));
        let L = 136 - y0; const xp = XE + ox;
        if (Math.abs(xp - XR) < 10) L = y1 - y0;
        const yy = y0 + ((t * 40 + i * 13) % Math.max(4, L));
        px.dot(xp, yy, i % 3 ? 'rgba(91,140,255,0.55)' : 'rgba(238,241,251,0.35)');
      }
      droneTilt(px, XE, Yz(z1), 0, t, COL.teal); px.text('EXPLORADOR', XE, Yz(z1) - 13, COL.teal, 1, 'center');
      droneTilt(px, XR, Yz(z2), 0, t + 0.3, COL.ambar); px.text('RESPONDEDOR', XR - 13, Yz(z2) - 3, COL.ambar, 1, 'right');
      // medidor de dz
      const rojo = dv < 0.795;
      px.line(4, Yz(z1), 4, Yz(z2), rojo ? COL.rojo : COL.gris); px.rect(3, Yz(z1), 3, 1, COL.gris); px.rect(3, Yz(z2), 3, 1, COL.gris);
      px.label('ΔZ ' + dv.toFixed(2) + ' M', 4, 4, rojo ? COL.rojo : COL.gris, COL.noche);
      if (paso === 3 && tt > 74.2) px.label('ΔZ MIN 0.70 M', 4, 16, COL.rojo, COL.noche);
      if (paso === 2) px.label('T=30 N MAX', XR + 12, Yz(z2) - 3, COL.rojo, COL.noche);
      if (paso >= 2) { // fuerzas del modelo
        const a = paso === 2 ? ease.out(st / 0.8) : 1;
        px.rect(0, 110, 172, 28, 'rgba(13,16,32,0.85)');
        px.text('F0 SUPUESTO', 4, 114, COL.gris); px.rect(72, 113, Math.round(5.9 * 5 * a), 9, COL.azul); px.text('5.9 N', 106, 114, COL.azul);
        px.text('F0 MEDIDO', 4, 126, COL.gris); px.rect(72, 125, Math.round(15.7 * 5 * a), 9, COL.rojo); if (a > 0.9) px.text('15.7 N', 148, 126, COL.negro, 1, 'right');
      }
      // ---- grafica real
      px.rect(176, 0, 1, 144, COL.linea);
      const box = { x: 202, y: 12, w: 176, h: 108 };
      const M = ART.plot(px, box, [68, 78], [0.5, 0.9], [
        { pts: [[68, 0.75], [78, 0.75]], color: COL.amarillo, dash: 2 },
        { pts: [[68, 0.65], [78, 0.65]], color: COL.rojo, dash: 2 },
      ], { yticks: [0.55, 0.65, 0.75, 0.85], yfmt: v => v.toFixed(2), xticks: [68, 70, 72, 74, 76, 78], ylabel: 'Z RESPONDEDOR (M)', xlabel: 'S DESDE MISSION' });
      let prev = null;
      for (let i = 0; i < D8.z2.length; i++) {
        const ti = 68 + i * 0.2; if (ti > tt + 1e-6) break;
        const q = [M.X(ti), M.Y(D8.z2[i])]; if (prev) px.line(prev[0], prev[1], q[0], q[1], COL.ambar); prev = q;
      }
      const qn = [M.X(tt), M.Y(z2)]; if (prev) px.line(prev[0], prev[1], qn[0], qn[1], COL.ambar); px.rect(qn[0] - 1, qn[1] - 1, 3, 3, COL.tinta);
      px.label('LIMITE 9C', box.x + box.w - 3, M.Y(0.65) + 4, COL.rojo, COL.noche, 'right');
      if (paso >= 2 || (paso === 1 && tt >= T_MIN - 0.01)) px.label('-0.185 M', M.X(T_MIN) + 5, M.Y(0.565) - 3, COL.rojo, COL.noche);
      if (paso === 3 && tt >= T_MAX) px.label('REBOTE 0.843', M.X(T_MAX) - 6, M.Y(0.843) - 3, COL.ambar, COL.noche, 'right');
    },
  });

  // ------------------------------------------------------------ 9. el switch y el resumen
  DECK.add({
    seccion: SEC,
    titulo: 'El switch PID ↔ MPC y qué gana cada ley',
    layout: 'split',
    puntos: [
      'A bordo corren <b>los dos a la vez</b>; un Switch de Simulink (u2 > 0.5) decide cuál llega al STABILIZER.',
      'En PID Backup manda el PID y el MPC calcula "en sombra" (mpc_status = 4). Así vuela el crackhead.',
      [1, 'El cambio es <b>directo</b>: el MPC reinicia sus observadores, pero no iguala su salida a la del PID.'],
      [2, 'El MPC manda desde FSM 4, con el dron casi en el piso: se despega en PID Backup y se cambia en HOVER_READY.'],
      [3, 'La mayor ganancia de tiempo vino de la <b>tierra</b> (apilar); la del MPC a bordo, de la <b>altura</b>.'],
    ],
    pasos: 3,
    leyendas: [
      'PID Backup: los dos calculan, el switch deja pasar solo al PID',
      'Cambio a MPC: de un ciclo al siguiente, sin transición suave',
      'MPC desde el piso: 33° de pitch (vuelo_031346) → candado en PID',
      'Cada modo resuelve un problema distinto',
    ],
    notas: '<p>Las dos leyes de control corren en paralelo a bordo y un Switch de Simulink decide cuál llega al estabilizador; lo mueve el switch MPC Mode de la tierra, que manda la misma bandera a los dos drones. En PID Backup manda el PID del Equipo2 y el MPC calcula en sombra: así vuela el crackhead, y el lanzador lo deja fijo con un candado. El cambio a MPC es duro: de un ciclo al siguiente se pasa del comando del PID al del MPC; el MPC reinicia sus observadores, pero su salida no se iguala a la del PID (no hay "bumpless transfer"; esto se deduce del código, y en los hovers el cambio se notó como un salto en z). El esquema de abajo usa los promedios del hover de las 04:59: +6.5 cm en z con PID Backup y +0.3 cm ya con MPC. Como el MPC se activa desde FSM 4, con el dron casi en el piso, despegar con el MPC pidió 33° de pitch apoyado en el suelo y volteó al dron 1 en vuelo_031346; hubo otro volteo, en vuelo_051253, en el que no se sabe qué controlador volaba. Resumen: el crackhead demuestra que la mayor ganancia de tiempo vino de la lógica de tierra; el MPC aporta altura precisa, a cambio de un x-y más lento y de no poder despegar con él.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // ---- diagrama: dos leyes en paralelo y el switch
      px.text('POSE', 4, 38, COL.azul);
      px.line(28, 41, 34, 41, COL.azul); px.line(34, 24, 34, 58, COL.azul);
      px.arrow(34, 24, 39, 24, COL.azul); px.arrow(34, 58, 39, 58, COL.azul);
      const mpcOn = paso === 1 && st > 1.3; // el operador mueve el switch en HOVER_READY
      px.panel(40, 14, 62, 20, COL.panel, COL.verde); px.text('PID (PIV)', 71, 17, COL.verde, 1, 'center'); px.text('1 KHZ', 71, 26, COL.gris, 1, 'center');
      px.panel(40, 48, 62, 20, COL.panel, COL.morado); px.text('MPC', 71, 51, COL.morado, 1, 'center');
      px.text(mpcOn ? '50 HZ' : 'EN SOMBRA', 71, 60, mpcOn ? COL.gris : COL.grisO, 1, 'center');
      px.line(102, 24, 114, 24, COL.verde); px.line(102, 58, 114, 58, COL.morado);
      px.circle(116, 24, 2, COL.verde, true); px.circle(116, 58, 2, COL.morado, true);
      const yt = mpcOn ? 58 : 24;
      px.line(138, 41, 117, yt, COL.amarillo); px.line(138, 42, 117, yt + 1, COL.amarillo); px.circle(138, 41, 2, COL.amarillo, true);
      px.text('U2 > 0.5', 127, 4, COL.amarillo, 1, 'center');
      if (paso >= 2) candado(px, 122, 28);
      px.text('MPC_STATUS ' + (mpcOn ? 0 : 4), 127, 72, COL.tinta, 1, 'center');
      px.arrow(140, 41, 153, 41, mpcOn ? COL.morado : COL.verde);
      px.panel(154, 31, 66, 20, COL.panel, COL.teal); px.text('STABILIZER', 187, 38, COL.teal, 1, 'center');
      px.arrow(220, 41, 230, 41, COL.teal);
      droneTilt(px, 243, 44, 0, t, mpcOn ? COL.morado : COL.verde);
      px.rect(0, 88, 256, 1, COL.linea);
      // ---- abajo, segun el paso
      if (paso === 0) {
        px.text('PID BACKUP: MANDA EL PID', 128, 98, COL.verde, 1, 'center');
        px.text('EL MPC CALCULA EN SOMBRA', 128, 110, COL.morado, 1, 'center');
        px.text('(ASI VUELA EL CRACKHEAD)', 128, 122, COL.gris, 1, 'center');
      }
      if (paso === 1) {
        const box = { x: 34, y: 102, w: 216, h: 36 };
        const pts = [];
        for (let i = 0; i <= 100; i++) { const x = i * 0.2; const e = x < 8 ? 6.5 + 0.25 * Math.sin(x * 2.1) : 0.3 + 0.6 * Math.exp(-(x - 8) * 3) + 0.15 * Math.sin(x * 2.7); pts.push([x, e]); }
        const prog = clamp(st / 2.6, 0, 1);
        const M = ART.plot(px, box, [0, 20], [-1, 9], [{ pts: [[0, 0], [20, 0]], color: COL.grisO, dash: 2 }, { pts: pts.filter(p => p[0] <= 20 * prog), color: COL.amarillo }], { yticks: [0, 6.5], yfmt: v => v === 0 ? '0' : '6.5' });
        px.text('ERROR Z, HOVER 04:59 (ESQUEMA)', 36, 92, COL.gris);
        if (prog > 0.4) { px.line(M.X(8), box.y + 1, M.X(8), box.y + box.h - 2, COL.morado, 2); px.label('SALTO', M.X(8) + 4, M.Y(4), COL.morado, COL.noche); }
        px.text('PID BACKUP', M.X(4), M.Y(6.5) + 4, COL.verde, 1, 'center');
        if (prog > 0.6) px.text('MPC', M.X(14), M.Y(0.3) - 9, COL.morado, 1, 'center');
      }
      if (paso === 2) {
        px.rect(0, 136, 256, 8, COL.piso);
        const a = ease.out(st / 0.8) * 33 * Math.PI / 180;
        droneTilt(px, 50, 130 - Math.sin(a) * 6, a, t, COL.morado);
        px.text('FSM 4, Z=0.14 M', 50, 94, COL.gris, 1, 'center');
        px.text('MPC: PIDE 33°', 50, 104, COL.rojo, 1, 'center');
        if (st > 0.9) ART.cross(px, 68, 114);
        px.rect(104, 92, 1, 40, COL.linea);
        candado(px, 116, 98);
        px.text('CANDADO EN', 130, 98, COL.amarillo); px.text('PID BACKUP', 130, 108, COL.amarillo);
        px.text('DESPEGAR EN PID,', 114, 120, COL.gris); px.text('MPC EN HOVER_READY', 114, 129, COL.gris);
      }
      if (paso === 3) {
        const C = [
          { n: 'PID', c: COL.verde, l: [['+ PROBADO', 1], ['- XY 5-17 CM', 0], ['- SOBREPASO', 0]] },
          { n: 'CRACKHEAD', c: COL.naranja, l: [['+ VUELO -24%', 1], ['+ MISMO PID', 1], ['- HUNDE 12CM', 0]] },
          { n: 'MPC A BORDO', c: COL.morado, l: [['+ Z 1.2 CM', 1], ['- +7% TIEMPO', 0], ['- NO DESPEGA', 0]] },
        ];
        C.forEach((k, i) => {
          const x = 4 + i * 84, a = ease.out((st - i * 0.25) / 0.6);
          if (a <= 0) return;
          const y = 94 + Math.round((1 - a) * 8);
          px.panel(x, y, 80, 46, COL.panel, k.c);
          px.text(k.n, x + 40, y + 4, k.c, 1, 'center');
          k.l.forEach(([s, g], j) => px.text(s, x + 3, y + 15 + j * 10, g ? COL.verde : COL.rojo));
        });
      }
    },
  });
})();
