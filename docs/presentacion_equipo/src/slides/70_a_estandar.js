// 70a Cierre: el estandar del 29-nov (calificacion 100) y la vista en planta de la mision de las 16:45
(() => {
  // Caja negra web/datos/vuelos/2026-11-29/vuelo_164516_simulink.tel.jsonl.gz, cada 0.5 s desde t = -12 s
  // (t = 0 es la entrada a MISSION). E = dron 1 (explorador), R = dron 2 (respondedor), [x, y] en m.
  const E = [[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.0],[-0.87,-0.01],[-0.9,-0.03],[-0.97,-0.07],[-1.06,-0.14],[-1.04,-0.12],[-1.03,-0.11],[-1.02,-0.08],[-0.98,-0.05],[-0.94,-0.03],[-0.92,-0.03],[-0.92,-0.03],[-0.9,-0.04],[-0.88,-0.04],[-0.89,-0.11],[-0.93,-0.21],[-0.95,-0.32],[-0.98,-0.48],[-0.99,-0.63],[-1.02,-0.79],[-1.05,-0.94],[-1.07,-1.06],[-1.08,-1.14],[-1.09,-1.18],[-1.03,-1.19],[-0.96,-1.21],[-0.88,-1.2],[-0.8,-1.2],[-0.76,-1.18],[-0.71,-1.15],[-0.6,-1.14],[-0.56,-1.14],[-0.51,-1.13],[-0.42,-1.14],[-0.32,-1.15],[-0.27,-1.15],[-0.2,-1.14],[-0.1,-1.14],[-0.04,-1.14],[0.01,-1.14],[0.11,-1.14],[0.18,-1.15],[0.22,-1.14],[0.29,-1.14],[0.38,-1.14],[0.42,-1.14],[0.45,-1.13],[0.5,-1.13],[0.6,-1.13],[0.68,-1.13],[0.72,-1.12],[0.79,-1.1],[0.87,-1.08],[0.92,-1.07],[0.94,-1.05],[0.92,-0.99],[0.91,-0.94],[0.9,-0.9],[0.89,-0.86],[0.84,-0.79],[0.81,-0.76],[0.79,-0.75],[0.77,-0.73],[0.76,-0.72],[0.72,-0.65],[0.68,-0.58],[0.66,-0.54],[0.65,-0.51],[0.63,-0.46],[0.58,-0.39],[0.56,-0.34],[0.55,-0.3],[0.52,-0.28],[0.45,-0.23],[0.41,-0.19],[0.38,-0.17],[0.36,-0.14],[0.31,-0.1],[0.24,-0.05],[0.2,-0.03],[0.18,-0.01],[0.12,0.02],[0.04,0.07],[0.01,0.09],[-0.0,0.11],[-0.05,0.16],[-0.13,0.22],[-0.16,0.25],[-0.2,0.26],[-0.23,0.29],[-0.29,0.35],[-0.33,0.36],[-0.35,0.36],[-0.38,0.37],[-0.42,0.42],[-0.48,0.49],[-0.51,0.52],[-0.52,0.54],[-0.56,0.58],[-0.61,0.65],[-0.66,0.69],[-0.68,0.72],[-0.73,0.75],[-0.79,0.82],[-0.82,0.85],[-0.83,0.87],[-0.88,0.92],[-0.94,0.98],[-0.98,1.03],[-0.99,1.07],[-0.95,1.1],[-0.89,1.12],[-0.84,1.14],[-0.73,1.16],[-0.67,1.18],[-0.62,1.2],[-0.53,1.22],[-0.46,1.21],[-0.42,1.21],[-0.35,1.21],[-0.25,1.19],[-0.21,1.17],[-0.14,1.16],[-0.04,1.16],[0.0,1.18],[0.05,1.18],[0.15,1.18],[0.21,1.19],[0.25,1.18],[0.33,1.19],[0.41,1.18],[0.47,1.19],[0.52,1.19],[0.62,1.2],[0.68,1.22],[0.72,1.23],[0.81,1.24],[0.88,1.25],[0.93,1.24],[0.97,1.2],[0.98,1.15],[0.99,1.12],[1.0,1.1],[1.01,1.05],[1.01,0.97],[1.02,0.93],[1.02,0.9],[1.03,0.85],[1.03,0.76],[1.03,0.72],[1.04,0.69],[1.04,0.62],[1.04,0.55],[1.04,0.51],[1.04,0.48],[0.97,0.44],[0.87,0.4],[0.75,0.36],[0.61,0.33],[0.47,0.31],[0.32,0.29],[0.16,0.27],[0.01,0.24],[-0.15,0.2],[-0.31,0.16],[-0.47,0.11],[-0.61,0.07],[-0.69,0.05],[-0.73,0.04],[-0.76,0.02],[-0.79,0.02],[-0.8,0.02],[-0.8,0.02],[-0.81,0.01],[-0.81,-0.01],[-0.82,-0.0],[-0.81,-0.01],[-0.82,-0.01],[-0.82,-0.03],[-0.82,-0.03],[-0.84,-0.04],[-0.84,-0.04],[-0.85,-0.04],[-0.85,-0.05],[-0.85,-0.05],[-0.86,-0.03],[-0.86,-0.02],[-0.86,-0.01],[-0.87,-0.0],[-0.87,-0.0],[-0.86,-0.01],[-0.87,-0.02],[-0.87,-0.02],[-0.87,-0.03],[-0.87,-0.03],[-0.88,-0.03],[-0.89,-0.03],[-0.89,-0.03],[-0.88,-0.06],[-0.87,-0.08],[-0.89,-0.07],[-0.91,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07],[-0.9,-0.07]];
  const R = [[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.57,-0.03],[0.56,-0.03],[0.51,-0.02],[0.34,-0.01],[0.09,0.04],[0.15,-0.03],[0.14,-0.11],[0.13,-0.13],[0.2,-0.13],[0.33,-0.12],[0.37,-0.12],[0.43,-0.08],[0.48,-0.07],[0.5,-0.08],[0.5,-0.06],[0.52,-0.05],[0.54,-0.01],[0.56,0.02],[0.57,0.03],[0.56,0.07],[0.56,0.07],[0.54,0.06],[0.5,0.02],[0.41,-0.03],[0.35,-0.09],[0.21,-0.2],[0.08,-0.3],[-0.06,-0.38],[-0.19,-0.5],[-0.34,-0.64],[-0.5,-0.81],[-0.64,-1.04],[-0.64,-1.13],[-0.67,-1.17],[-0.78,-1.25],[-0.97,-1.32],[-1.08,-1.37],[-1.17,-1.4],[-1.21,-1.42],[-1.24,-1.45],[-1.3,-1.46],[-1.34,-1.45],[-1.35,-1.46],[-1.33,-1.44],[-1.27,-1.44],[-1.19,-1.44],[-1.04,-1.41],[-0.88,-1.41],[-0.76,-1.39],[-0.69,-1.39],[-0.65,-1.42],[-0.64,-1.44],[-0.63,-1.45],[-0.66,-1.47],[-0.64,-1.47],[-0.65,-1.46],[-0.67,-1.46],[-0.66,-1.42],[-0.66,-1.41],[-0.65,-1.42],[-0.65,-1.43],[-0.65,-1.43],[-0.67,-1.45],[-0.68,-1.47],[-0.68,-1.49],[-0.65,-1.46],[-0.63,-1.47],[-0.62,-1.46],[-0.6,-1.47],[-0.6,-1.47],[-0.6,-1.46],[-0.61,-1.47],[-0.63,-1.5],[-0.62,-1.48],[-0.62,-1.49],[-0.58,-1.49],[-0.47,-1.49],[-0.36,-1.5],[-0.23,-1.5],[-0.06,-1.48],[0.11,-1.46],[0.27,-1.41],[0.46,-1.42],[0.66,-1.39],[0.85,-1.36],[1.01,-1.32],[1.07,-1.26],[1.13,-1.27],[1.15,-1.23],[1.16,-1.23],[1.18,-1.24],[1.18,-1.23],[1.19,-1.2],[1.18,-1.17],[1.19,-1.21],[1.18,-1.23],[1.17,-1.21],[1.18,-1.22],[1.2,-1.25],[1.21,-1.23],[1.2,-1.22],[1.2,-1.22],[1.2,-1.21],[1.21,-1.2],[1.22,-1.19],[1.2,-1.16],[1.15,-1.09],[1.07,-1.01],[1.0,-0.93],[0.91,-0.84],[0.8,-0.71],[0.7,-0.61],[0.57,-0.54],[0.44,-0.37],[0.35,-0.23],[0.25,-0.12],[0.13,-0.04],[0.01,0.05],[-0.09,0.18],[-0.2,0.29],[-0.31,0.39],[-0.45,0.53],[-0.58,0.69],[-0.69,0.84],[-0.82,0.97],[-0.93,1.08],[-0.98,1.17],[-1.04,1.21],[-1.09,1.22],[-1.11,1.24],[-1.13,1.25],[-1.16,1.26],[-1.16,1.23],[-1.13,1.24],[-1.07,1.22],[-1.01,1.2],[-0.86,1.2],[-0.74,1.18],[-0.59,1.18],[-0.43,1.18],[-0.29,1.14],[-0.16,1.18],[-0.05,1.22],[0.02,1.24],[0.06,1.26],[0.09,1.28],[0.13,1.28],[0.17,1.26],[0.17,1.24],[0.2,1.26],[0.23,1.29],[0.24,1.31],[0.25,1.32],[0.27,1.31],[0.29,1.31],[0.29,1.3],[0.27,1.32],[0.25,1.3],[0.24,1.31],[0.25,1.27],[0.3,1.25],[0.38,1.25],[0.5,1.24],[0.63,1.24],[0.77,1.25],[0.89,1.26],[0.97,1.26],[1.0,1.25],[1.05,1.27],[1.04,1.28],[1.03,1.26],[1.04,1.25],[1.06,1.24],[1.04,1.2],[0.99,1.11],[0.93,1.03],[0.9,0.92],[0.85,0.79],[0.81,0.65],[0.76,0.47],[0.72,0.31],[0.71,0.21],[0.71,0.09],[0.71,0.05],[0.71,0.02],[0.69,-0.03],[0.72,0.0],[0.7,0.01],[0.71,-0.01],[0.7,-0.01],[0.7,0.03],[0.71,0.01],[0.69,0.01],[0.67,0.01],[0.67,0.02],[0.66,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01],[0.67,0.01]];
  const T0 = -12, DT = 0.5;
  // Piezas (docs/ESTANDAR_29NOV.md:99-106), en el orden en que la estacion las confirmo (ids 1..6)
  const PIEZAS = [
    { tipo: 'toma', x: -1.16, y: -1.56 }, { tipo: 'fuego', x: -0.52, y: -1.47 }, { tipo: 'fuego', x: 1.22, y: -1.19 },
    { tipo: 'toma', x: -1.10, y: 1.37 }, { tipo: 'fuego', x: 0.30, y: 1.38 }, { tipo: 'toma', x: 1.01, y: 1.47 },
  ];
  // segundos desde MISSION (caja negra: n_targets_known, n_targets_visited, responder_target_id)
  const DET = [4.04, 4.68, 16.48, 45.94, 52.68, 58.84];
  const ASIG = [4.04, 15.14, 30.76, 45.94, 59.96, 73.66];
  const VIS = [15.14, 30.74, 40.26, 59.96, 73.66, 79.70];
  const TUBOS = [[[1.02, 0.41], [0.99, 1.41], [-1.05, 1.37], [-0.27, 0.29]], [[0.47, -0.25], [0.99, -1.41], [-1.17, -1.52]]];
  const RUTA = [[-1.17, -1.2], [0.99, -1.01], [0.47, -0.25], [-0.27, 0.29], [-1.05, 1.1], [0.99, 1.2], [1.02, 0.41]];
  const H1 = [-0.87, 0.00], H2 = [0.57, -0.03];
  // ventanas de tiempo que se reproducen en cada paso
  const VENT = [[-12, -12], [-12, 16], [16, 46], [46, 80], [80, 99]];

  const MX = x => 10 + (x + 1.65) * 37, MY = y => 9 + (1.65 - y) * 37;
  const P = ([x, y]) => [MX(x), MY(y)];

  function pos(arr, t) {
    const f = clamp((t - T0) / DT, 0, arr.length - 1), i = Math.floor(f), k = f - i;
    const a = arr[i], b = arr[Math.min(i + 1, arr.length - 1)];
    return [lerp(a[0], b[0], k), lerp(a[1], b[1], k)];
  }
  function rastro(px, arr, t, c) {
    const n = Math.floor(clamp((t - T0) / DT, 0, arr.length - 1));
    const pts = arr.slice(0, n + 1).map(P); pts.push(P(pos(arr, t)));
    px.poly(pts, c);
  }
  function icono(px, p, x, y, t, apagado) {
    x = Math.round(x); y = Math.round(y);
    if (apagado) { px.rect(x - 1, y - 1, 3, 3, COL.grisO); return; }
    if (p.tipo === 'fuego') ART.fire(px, x, y + 2, t, 0.5);
    else { px.rect(x - 1, y - 1, 3, 3, COL.cafeC); px.rect(x - 2, y - 3, 5, 1, COL.rojo); px.dot(x, y - 2, COL.gris); }
  }
  function fase(t) {
    if (t < -11.9) return 'LISTOS EN EL PISO';
    if (t < -2) return 'TAKEOFF';
    if (t < 0) return 'HOVER_READY';
    if (t < 79.7) return 'MISSION';
    if (t < 88.68) return 'RETURN_HOME';
    if (t < 95) return 'LANDING';
    return 'DONE';
  }

  DECK.add({
    seccion: 'Cierre', titulo: 'El estándar del 29-nov: calif‌icación 100', layout: 'split',
    puntos: [
      'El profesor tomó como <b>estándar (100)</b> dos misiones del 29-nov por la tarde, con las 6 piezas en el mismo lugar.',
      [1, '<b>Crackhead</b> = tierra de la versión MPC (deja apilarse) + el mismo PID del Equipo2 a bordo: R sale de inmediato.'],
    ],
    html: `<table class="tabla">
      <tr><th></th><th>PID · 16:25</th><th>CRACKHEAD · 16:45</th></tr>
      <tr><td>Resultado</td><td>6/6, DONE</td><td>6/6, DONE</td></tr>
      <tr data-paso="1"><td>1.ª visita</td><td class="num">61 s</td><td class="num">15 s</td></tr>
      <tr data-paso="1"><td>Separación horiz. mín.</td><td class="num">1.21 m</td><td class="num">0.12 m (Δz ≥ 0.81 m)</td></tr>
      <tr data-paso="3"><td>MISSION</td><td class="num">108.9 s</td><td class="num">79.7 s</td></tr>
      <tr data-paso="4"><td>START → DONE</td><td class="num">140.0 s</td><td class="num">106.9 s</td></tr>
    </table>
    <div class="fuente">ESTANDAR_29NOV.md:6-17 · INFORME_VUELO_DUAL_29NOV.md §7.7 · escena: caja negra vuelo_164516</div>`,
    pasos: 4,
    leyendas: [
      'Arena de 3×3 m: tubos, 6 piezas reales y el home de cada dron',
      '0-16 s: E ve dos piezas; R pasa DEBAJO de E (apilados) y marca la 1.ª',
      '16-46 s: E sigue la ruta; R marca dos fuegos y espera sin objetivo',
      '46-80 s: E termina la ruta; R marca las 3 últimas: 6 de 6',
      'Regreso a home, LAND ALL y DONE: 24 % menos tiempo que la PID',
    ],
    notas: '<p>Esta es la misión que hay que saber contar. La escena es la caja negra real del vuelo de las 16:45, en modo crackhead, muestreada cada medio segundo; las piezas están donde las midió la ficha del estándar.</p><p>Fíjense en el paso 1: el explorador (turquesa) baja por la izquierda y a los 4 s la estación ya confirmó dos piezas. El respondedor (ámbar) sale directo hacia la toma de la esquina y a los 10 s pasa por debajo del explorador: es el apilado de 2.3 s con 0.12 m en horizontal. En la versión PID eso no se permite y el respondedor esperó hasta el segundo 61 para su primera visita.</p><p>Las dos misiones terminaron en DONE sin alertas, 6 de 6. La crackhead duró 106.9 s contra 140.0 s: 24 % menos, y casi toda la diferencia viene de no tener que esperar. Ojo: START → DONE incluye lo que tarda el operador en apretar LAND ALL, porque auto_land está en false.</p>',
    escena(px, t, paso, st) {
      const [a, b] = VENT[paso];
      const tc = paso === 0 ? a : lerp(a, b, ease.lin(st / Math.max(2.8, (b - a) / 6.5)));
      px.clear(COL.noche);
      // arena, rejilla cada 0.5 m, envolvente y zona sin rastreo
      px.rect(MX(-1.5), MY(1.5), MX(1.5) - MX(-1.5), MY(-1.5) - MY(1.5), COL.piso);
      for (let v = -1; v <= 1; v += 0.5) { px.rect(MX(v), MY(1.5), 1, MY(-1.5) - MY(1.5), COL.rejilla); px.rect(MX(-1.5), MY(v), MX(1.5) - MX(-1.5), 1, COL.rejilla); }
      px.rect(MX(1.2), MY(1.5), MX(1.5) - MX(1.2), MY(1.0) - MY(1.5), 'rgba(255,77,94,0.16)');
      px.box(MX(-1.5), MY(1.5), MX(1.5) - MX(-1.5) + 1, MY(-1.5) - MY(1.5) + 1, COL.linea);
      px.poly([[-1.35, 1.2], [1.2, 1.2], [1.2, -1.4], [-1.35, -1.4], [-1.35, 1.2]].map(P), COL.grisO, 2);
      for (const tb of TUBOS) { const q = tb.map(P); px.poly(q, COL.tuboO); px.poly(q.map(([x, y]) => [x + 1, y]), COL.tubo); }
      px.poly(RUTA.map(P), 'rgba(169,178,204,0.45)', 1);
      // homes
      for (const [h, c, s] of [[H1, COL.teal, 'H1'], [H2, COL.ambar, 'H2']]) {
        const [x, y] = P(h); px.box(x - 4, y - 4, 9, 9, c); px.text(s, x - 5, y + 7, c);
      }
      // piezas
      PIEZAS.forEach((p, i) => {
        const [x, y] = P([p.x, p.y]);
        const vista = tc >= DET[i], visitada = tc >= VIS[i];
        if (vista && !visitada && Math.floor(t * 3) % 2) px.circle(x, y, 5, COL.teal);
        if (tc >= VIS[i] - 3 && !visitada) px.circle(x, y, 4 + Math.floor((t * 4) % 2), COL.ambar);
        icono(px, p, x, y, t, !vista);
        if (visitada) ART.check(px, x + 3, y - 6, COL.ambar);
      });
      // rastros
      rastro(px, E, tc, 'rgba(58,209,197,0.6)');
      rastro(px, R, tc, 'rgba(255,179,71,0.6)');
      const pe = P(pos(E, tc)), pr = P(pos(R, tc));
      // rayo de deteccion (la camara ve la pieza) y linea al objetivo de R
      PIEZAS.forEach((p, i) => { if (tc >= DET[i] && tc < DET[i] + 2) px.line(pe[0], pe[1], MX(p.x), MY(p.y), COL.teal, 2); });
      for (let i = 0; i < 6; i++) if (tc >= ASIG[i] && tc < VIS[i]) px.line(pr[0], pr[1], MX(PIEZAS[i].x), MY(PIEZAS[i].y), COL.ambar, 3);
      const vuela = tc > -11 && tc < 94.5;
      ART.droneTop(px, pr[0], pr[1], vuela ? t : 0, COL.ambar);
      ART.droneTop(px, pe[0], pe[1], vuela ? t + 0.2 : 0, COL.teal);
      px.text('R', pr[0] + 6, pr[1] - 12, COL.ambar); px.text('E', pe[0] + 6, pe[1] - 12, COL.teal);
      if (paso === 1 && tc >= 10) { const [sx, sy] = P([-0.57, -1.13]); px.circle(sx, sy, 7, COL.rojo); px.label('APILADOS', sx, sy - 19, COL.rojo, COL.negro, 'center'); }
      const apilados = tc > 8.6 && tc < 11.6;
      if (apilados) px.label('APILADOS', (pe[0] + pr[0]) / 2, Math.min(pe[1], pr[1]) - 16, COL.rojo, COL.negro, 'center');

      // HUD
      const x0 = 140;
      px.panel(x0 - 3, 2, 256 - x0, 140, COL.fondo, COL.linea);
      px.text('16:45 CRACKHEAD', x0 + 2, 6, COL.gris);
      px.text(fase(tc), x0 + 2, 17, tc >= 95 ? COL.verde : COL.tinta);
      if (tc >= -11.9) px.text((tc < 0 ? 'T' : 'T+') + Math.round(tc) + 'S', 250, 17, COL.ambar, 1, 'right');
      px.rect(x0, 27, 112, 1, COL.linea);
      PIEZAS.forEach((p, i) => {
        const y = 33 + i * 10, vista = tc >= DET[i], visitada = tc >= VIS[i];
        icono(px, p, x0 + 5, y + 3, t, !vista);
        px.text(p.tipo === 'fuego' ? 'FUEGO' : 'TOMA', x0 + 12, y, vista ? COL.tinta : COL.grisO);
        if (visitada) px.text('MARCADA ' + Math.round(VIS[i]) + 'S', 250, y, COL.ambar, 1, 'right');
        else if (vista) px.text('VISTA ' + Math.round(DET[i]) + 'S', 250, y, COL.teal, 1, 'right');
        else px.text('...', 250, y, COL.grisO, 1, 'right');
      });
      px.rect(x0, 94, 112, 1, COL.linea);
      const nv = VIS.filter(d => tc >= d).length;
      if (apilados) px.label('R BAJO E: ΔZ 0.81M', x0 + 2, 99, COL.rojo, COL.negro);
      else if (tc >= 11.6) px.text('APILADOS 2.3 S', x0 + 2, 99, COL.gris);
      else px.text('APILAR: PERMITIDO', x0 + 2, 99, COL.grisO);
      px.text('MARCADAS ' + nv + ' DE 6', x0 + 2, 110, nv === 6 ? COL.verde : COL.tinta);
      if (paso >= 4) {
        const k = ease.out(st / 1.2);
        px.text('PID', x0 + 2, 123, COL.gris); px.rect(x0 + 34, 123, Math.round(44 * k), 6, COL.azul); px.text('140S', 250, 123, COL.azul, 1, 'right');
        px.text('CRACK', x0 + 2, 133, COL.gris); px.rect(x0 + 34, 133, Math.round(44 * 106.9 / 140 * k), 6, COL.ambar); px.text('107S', 250, 133, COL.ambar, 1, 'right');
      } else {
        px.text('E', x0 + 2, 122, COL.teal); px.text('EXPLORADOR 1.55M', x0 + 10, 122, COL.gris);
        px.text('R', x0 + 2, 132, COL.ambar); px.text('RESPONDEDOR 0.75M', x0 + 10, 132, COL.gris);
      }
    },
  });
})();
