// 70b Cierre: los problemas que hubo que resolver antes del 6/6 (28 y 29-nov)
(() => {
  // Fuentes: INFORME_VUELO_DUAL_29NOV.md:66-78 y Anexo A; HALLAZGOS_PC_LAB_23NOV.md:68-80, 82-90, 417-432;
  // ESTANDAR_29NOV.md:64-87.
  const TRI = [[-9, -4], [3, -10], [10, 6]];             // triangulo que compartian los dos drones (esquematico)
  const EXTRA1 = [[-4, 10], [-13, 7]], EXTRA2 = [[6, 11], [-1, 3]];
  const MOVIDOS = [[-12, 3], [13, -5]];                    // a donde se movieron 2 marcadores del dron 2

  // linea de tiempo: [x, etiqueta, paso en que aparece, tipo]  tipo: 'x' falla, 'ok' arreglo, 'star' 6/6
  const EVT = [
    [20, '28-NOV', 0, 'x'], [52, '00:37', 2, 'x'], [84, '01:29', 2, 'ok'], [116, '02:14', 3, 'x'],
    [148, '02:28', 3, 'star'], [190, '15:37', 4, 'ok'], [228, '16:25', 4, 'star'],
  ];

  function estrella(px, x, y, c) {
    px.rect(x - 1, y - 3, 3, 7, c); px.rect(x - 3, y - 1, 7, 3, c); px.dot(x - 2, y - 2, c); px.dot(x + 2, y - 2, c); px.dot(x - 2, y + 2, c); px.dot(x + 2, y + 2, c);
  }
  function dronGrande(px, cx, cy, c, t) {
    px.line(cx - 14, cy - 14, cx + 14, cy + 14, COL.gris); px.line(cx - 14, cy + 14, cx + 14, cy - 14, COL.gris);
    for (const [dx, dy] of [[-14, -14], [14, -14], [-14, 14], [14, 14]]) px.circle(cx + dx, cy + dy, 6, COL.grisO);
    px.rect(cx - 5, cy - 4, 11, 9, c); px.box(cx - 5, cy - 4, 11, 9, COL.negro);
  }
  function marcadores(px, cx, cy, pts, c) { for (const [dx, dy] of pts) { px.rect(cx + dx - 1, cy + dy - 1, 3, 3, c); } }
  function triangulo(px, cx, cy, pts, c) { px.poly([...pts, pts[0]].map(([dx, dy]) => [cx + dx, cy + dy]), c); }

  function lineaTiempo(px, paso, t) {
    px.rect(0, 106, 256, 38, COL.fondo); px.rect(0, 106, 256, 1, COL.linea);
    px.rect(4, 122, 162, 1, COL.linea); px.rect(172, 122, 80, 1, COL.linea);
    px.text('//', 169, 119, COL.grisO, 1, 'center');
    EVT.forEach(([x, s, k, tipo], i) => {
      const on = paso >= k, act = paso === k;
      px.rect(x, 119, 1, 7, on ? COL.tinta : COL.linea);
      px.text(s, x, i % 2 ? 136 : 128, on ? (act ? COL.ambar : COL.gris) : COL.linea, 1, 'center');
      if (!on) return;
      // la falla del 28-nov se arregla en el paso 1
      const t2 = (k === 0 && paso >= 1) ? 'ok' : tipo;
      if (t2 === 'x') ART.cross(px, x - 2, 110, COL.rojo);
      else if (t2 === 'ok') ART.check(px, x - 3, 111, COL.verde);
      else estrella(px, x, 113, COL.ambar);
    });
  }

  // ---- escenas de cada problema
  function marcadoresEscena(px, t, paso, st) {
    const k = paso >= 1 ? ease.inout(st / 1.6) : 0;
    const c1 = [40, 50], c2 = [108, 50];
    ART.optitrack(px, 70, 2, t); ART.optitrack(px, 190, 4, t + 1);
    dronGrande(px, c1[0], c1[1], COL.teal, t); dronGrande(px, c2[0], c2[1], COL.ambar, t);
    const tri2 = [lerp(TRI[0][0], MOVIDOS[0][0], k), lerp(TRI[0][1], MOVIDOS[0][1], k)];
    const tri2b = [lerp(TRI[2][0], MOVIDOS[1][0], k), lerp(TRI[2][1], MOVIDOS[1][1], k)];
    const T2 = [tri2, TRI[1], tri2b];
    const parpadea = paso === 0 && Math.floor(t * 2.5) % 2 === 0;
    const cT = paso === 0 ? (parpadea ? COL.amarillo : COL.ambar) : COL.verde;
    triangulo(px, c1[0], c1[1], TRI, cT); triangulo(px, c2[0], c2[1], T2, paso === 0 ? cT : COL.morado);
    marcadores(px, c1[0], c1[1], [...TRI, ...EXTRA1], COL.tinta); marcadores(px, c2[0], c2[1], [...T2, ...EXTRA2], COL.tinta);
    if (paso >= 1 && k < 1) for (const [a, b] of [[TRI[0], MOVIDOS[0]], [TRI[2], MOVIDOS[1]]]) px.arrow(c2[0] + a[0], c2[1] + a[1], c2[0] + b[0], c2[1] + b[1], COL.amarillo);
    if (paso === 0) {
      const swap = Math.floor(t * 1.2) % 2 === 1 || t === 0;
      px.label(swap ? 'DRON 2?' : 'DRON 1?', c1[0], 76, COL.rojo, COL.negro, 'center');
      px.label(swap ? 'DRON 1?' : 'DRON 2?', c2[0], 76, COL.rojo, COL.negro, 'center');
      px.label('MISMO TRIANGULO', 194, 34, COL.ambar, COL.negro, 'center');
      px.text('0.7 MM DE DIFERENCIA', 194, 48, COL.gris, 1, 'center');
      px.text('RASTREO 0-95 %', 194, 62, COL.rojo, 1, 'center');
    } else {
      px.label('DRON1 ID 1', c1[0], 76, COL.teal, COL.negro, 'center');
      px.label('DRON2 ID 2', c2[0], 76, COL.ambar, COL.negro, 'center');
      px.text('0.7 > 12.8 MM', 194, 30, COL.verde, 1, 'center');
      px.text('RIGID BODY NUEVO', 194, 42, COL.gris, 1, 'center');
      px.text('PIVOTE AL CENTRO:', 194, 54, COL.gris, 1, 'center');
      px.text('BIAS_Z DRON2 -0.114', 194, 64, COL.ambar, 1, 'center');
    }
    px.text('VISTOS DESDE ARRIBA (ESQUEMA)', 6, 94, COL.grisO);
  }

  function sueloEscena(px, t, paso, st) {
    const piso = 94, m = 62;   // 1 m = 62 px en vertical; en horizontal 40 px por m
    px.rect(0, piso, 256, 12, COL.piso); px.rect(0, piso, 256, 1, COL.linea);
    const carriles = [
      { cx: 62, z: 0.5, s: '0.5 M', h: '00:37 Y 01:05', c: COL.rojo, desl: 0.9, d: 'SE VA', cae: true },
      { cx: 140, z: 1.0, s: '1.0 M', h: '01:10', c: COL.gris, desl: 0.48, d: '48 CM' },
      { cx: 218, z: 0.75, s: '0.75 M', h: '01:29 SE DEJA', c: COL.verde, desl: 0.38, d: '38 CM', fin: 0.08 },
    ];
    const u = clamp(st / 3.2, 0, 1);          // 0..1: despegue, deslizamiento y final
    for (const L of carriles) {
      const yz = piso - L.z * m;
      px.line(L.cx - 46, yz, L.cx + 24, yz, L.c, 2);
      px.text(L.s, L.cx - 46, yz - 9, L.c);
      px.text(L.h, L.cx - 8, 2, L.c, 1, 'center');
      px.rect(L.cx, piso - 1, 1, 3, COL.tinta);            // punto de despegue (home)
      const sl = ease.out(clamp(u / 0.5, 0, 1));
      const dx = -L.desl * 40 * sl;                         // se desliza hacia -x (izquierda)
      if (u > 0.15) {
        px.arrow(L.cx, piso + 4, L.cx + dx, piso + 4, COL.amarillo);
        px.text(L.d, L.cx + 4, piso + 2, COL.amarillo);
      }
      if (L.cae) {
        // sube poco, se queda en el colchon de aire (efecto suelo) y cae
        const sube = ease.out(clamp(u / 0.35, 0, 1)) * 0.22;
        const cae = clamp((u - 0.6) / 0.25, 0, 1);
        const y = piso - 5 - (sube * (1 - cae)) * m;
        for (let i = 0; i < 3; i++) { const yy = piso - 3 - i * 3; px.line(L.cx - 44, yy, L.cx + 8, yy, 'rgba(91,140,255,0.45)', 3); }
        px.text('EFECTO SUELO', L.cx + 12, piso - 12, COL.azul);
        ART.droneSide(px, L.cx + dx, y, cae > 0.5 ? 0 : t, COL.ambar, { tilt: cae > 0.3 ? 1 : 0 });
        if (u >= 0.85) { ART.cross(px, L.cx + dx - 6, piso - 24, COL.rojo); px.text('CAE', L.cx + dx + 2, piso - 24, COL.rojo); }
      } else {
        const z = (L.z - (L.fin || 0)) * ease.inout(clamp((u - 0.1) / 0.6, 0, 1));
        const regreso = ease.inout(clamp((u - 0.55) / 0.45, 0, 1));
        const x = L.cx + dx * (1 - regreso), y = piso - 5 - z * m;
        ART.droneSide(px, x, y, t, COL.ambar);
        if (u >= 1) ART.check(px, x + 14, y - 3, COL.verde);
      }
    }
  }

  function rastreoEscena(px, t, paso, st) {
    const lados = [
      { cx: 62, n: 4, h: '02:14', s: 'DEFINICION: 4', cortes: 13, fin: 'ABORT', c: COL.rojo },
      { cx: 190, n: 5, h: '02:28', s: 'NUEVO: 5, 15.3 MM', cortes: 1, fin: '6 DE 6', c: COL.verde },
    ];
    lados.forEach((L, j) => {
      const u = ease.lin((st - j * 1.6) / 1.6);
      dronGrande(px, L.cx, 30, COL.teal, t);
      const pts = [...TRI, ...EXTRA1];
      marcadores(px, L.cx, 30, pts, COL.tinta);
      for (let i = 0; i < L.n; i++) px.circle(L.cx + pts[i][0], 30 + pts[i][1], 3, j ? COL.verde : COL.ambar);
      px.text(L.h, L.cx, 2, COL.gris, 1, 'center');
      px.text(L.s, L.cx, 52, j ? COL.verde : COL.ambar, 1, 'center');
      // el Dron1 de 5 marcadores trae su propio pivote: bias_z -0.111 (HALLAZGOS_PC_LAB_23NOV.md:87)
      if (j) { px.text('BIAS_Z', 132, 14, COL.ambar); px.text('-0.111', 132, 24, COL.ambar); }
      // tira de rastreo en vuelo (esquema): verde = se ve, rojo = corte
      const x0 = L.cx - 50, w = 100;
      px.rect(x0, 66, w, 6, COL.noche); px.box(x0 - 1, 65, w + 2, 8, COL.linea);
      px.rect(x0, 66, Math.round(w * u), 6, COL.verdeO);
      for (let i = 0; i < L.cortes; i++) {
        const xc = x0 + (L.cortes === 1 ? 37 : 8 + i * 7);
        if (xc < x0 + w * u) px.rect(xc, 66, L.cortes === 1 ? 1 : 2, 6, COL.rojo);
      }
      px.text('RASTREO DEL DRON 1', L.cx, 76, COL.grisO, 1, 'center');
      if (u >= 1) {
        px.label(L.cortes + (L.cortes === 1 ? ' CORTE 20 MS' : ' CORTES'), L.cx, 88, L.c, COL.negro, 'center');
        if (j) estrella(px, L.cx + 48, 30, COL.ambar);
        px.text(L.fin, L.cx + (j ? 48 : 46), j ? 40 : 30, L.c, 1, 'center');
      }
    });
    px.rect(127, 4, 1, 92, COL.linea);
  }

  function calibracionEscena(px, t, paso, st) {
    // camaras en el techo
    for (let i = 0; i < 4; i++) ART.optitrack(px, 20 + i * 62, 4, t + i);
    const u = clamp(st / 1.4, 0, 1);
    // el Team3 recalibra con la varita (wanding)
    if (u < 1) { const wx = 40 + 170 * u, wy = 40 + Math.sin(u * 12) * 8; px.line(wx, wy, wx + 6, wy + 10, COL.gris); px.circle(wx, wy, 2, COL.amarillo, true); }
    px.text('13:43 EL TEAM3 RECALIBRA', 128, 18, COL.gris, 1, 'center');
    const k2 = ease.out((st - 1.4) / 1.2);
    // archivo viejo vs archivo del Team3
    const fila = (y, nombre, frac, c, txt) => {
      px.rect(8, y - 1, 9, 11, COL.tinta); px.rect(14, y - 1, 3, 3, COL.gris); px.rect(10, y + 3, 5, 1, COL.grisO); px.rect(10, y + 6, 5, 1, COL.grisO);
      px.text(nombre, 22, y + 2, COL.tinta);
      px.rect(118, y + 1, 80, 7, COL.noche); px.box(117, y, 82, 9, COL.linea);
      px.rect(118, y + 1, Math.max(1, Math.round(80 * frac * k2)), 7, c);
      px.text(txt, 252, y + 2, c, 1, 'right');
    };
    if (st > 1.4) {
      px.text('DRON 1 RASTREADO CON...', 8, 30, COL.grisO);
      fila(42, '.CAL 20-NOV', 0.01, COL.rojo, '1 %');
      fila(58, '.CAL TEAM3', 1, COL.verde, '100 %');
    }
    if (st > 2.8 || st >= 99) {
      estrella(px, 70, 86, COL.ambar); estrella(px, 150, 86, COL.ambar);
      px.text('16:25 PID', 80, 83, COL.tinta); px.text('16:45 CRACK', 160, 83, COL.tinta);
      px.text('ESTANDAR', 128, 96, COL.ambar, 1, 'center');
    }
  }

  DECK.add({
    seccion: 'Cierre', titulo: 'Antes del 6/6: los problemas resueltos', layout: 'split',
    puntos: [
      'OptiTrack reconoce a cada dron por la <b>forma</b> de sus marcadores. Los dos traían un triángulo idéntico (0.7 mm).',
      [1, 'Se movieron 2 marcadores del dron 2 (0.7 → 12.8 mm) y se le hizo un rigid body nuevo; su pivote obligó a medir <code>bias_z</code>.'],
      [2, 'R a 0.5 m se quedaba en <b>efecto suelo</b> tras deslizarse al despegar, y caía. A 0.75 m sí se recupera.'],
      [3, 'Dron1 usaba la definición vieja de 4 marcadores: 13 cortes y ABORT. Con la de 5, primer <b>6/6</b> a las 02:28.'],
      [4, 'Por la tarde el Team3 recalibró OptiTrack: con el <code>.cal</code> viejo el dron 1 se veía 1 %; con el suyo, 100 %.'],
    ],
    pasos: 4,
    leyendas: [
      '28-nov: los dos drones comparten un triángulo de marcadores',
      'Se mueven 2 marcadores del dron 2: ya no se confunden',
      '00:37 y 01:05: R a 0.5 m cae. A 1.0 m (01:10) y 0.75 m (01:29), bien',
      '02:14 ABORT por cortes de rastreo; 02:28 primera misión 6/6',
      'Team3 recalibra (13:43); con su .cal, 100 % (15:37); luego el estándar',
    ],
    notas: '<p>La primera misión dual completa llegó a las 02:28 del 29-nov, y casi ninguna de las fallas previas era de control: eran de todo lo que rodea al algoritmo.</p><p>Primero, OptiTrack identifica a cada dron por la geometría de sus marcadores, y los dos drones tenían un triángulo prácticamente igual (0.7 mm de diferencia); el solver tomaba uno por el otro. Se movieron dos marcadores del dron 2, con lo que el triángulo más parecido pasó a 12.8 mm, y se le hizo un rigid body nuevo. Como Motive pone el pivote en el centro de los marcadores, hubo que medir bias_z (−0.114 m).</p><p>Segundo, al despegar los dos drones se deslizan hacia −x; el respondedor, que apuntaba a 0.5 m, se quedaba en efecto suelo y caía. A 1.0 m y a 0.75 m sí se recupera, y se dejó 0.75 m.</p><p>Tercero, el dron 1 todavía usaba la definición de 4 marcadores del 20-nov: 13 cortes y ABORT a las 02:14. Se le hizo su rigid body con sus 5 marcadores (el triángulo más parecido quedó en 15.3 mm y su bias_z en −0.111 m), y a las 02:28 salió el 6/6. Y por la tarde otro equipo recalibró las cámaras: con el archivo viejo el dron 1 se veía el 1 % del tiempo. La regla es usar siempre la calibración más reciente.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso <= 1) marcadoresEscena(px, t, paso, st);
      else if (paso === 2) sueloEscena(px, t, paso, st);
      else if (paso === 3) rastreoEscena(px, t, paso, st);
      else calibracionEscena(px, t, paso, st);
      lineaTiempo(px, paso, t);
    },
  });
})();
