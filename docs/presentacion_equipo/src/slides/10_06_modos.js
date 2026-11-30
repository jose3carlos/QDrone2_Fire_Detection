// 10 Origen · 06 Lo que agregamos y como se reutiliza el original en los 3 modos (PID, crackhead, MPC)
(() => {
  const FILAS = ['TIERRA', 'ENLACE', 'CONTROL POS.', 'ESTAB.+FSM', 'MOTORES/DAQ'];
  const fy = i => 24 + i * 20, FH = 18;
  const COLX = [98, 192, 286], CW = 88;
  const O = null; // bloque original (gris)
  const MODOS = [
    { n: 'PID', bin: 'BIN ORIGINAL', b: [['DUAL PID 2D', COL.azul], ['16 DOUBLES', O], ['PID ORIGINAL', O], ['ESTAB + FSM', O], ['DAQ', O]], sw: null, op: 'OPCION 1', res: '140.0 S' },
    { n: 'CRACKHEAD', bin: 'BIN MPC', b: [['DUAL MPC', COL.azul], ['24 DOUBLES', COL.azul], null, ['ESTAB + FSM', O], ['DAQ', O]], sw: 'PID', op: 'OPCION 2', res: '106.9 S' },
    { n: 'MPC', bin: 'BIN MPC', b: [['DUAL MPC', COL.azul], ['24 DOUBLES', COL.azul], null, ['ESTAB + FSM', O], ['DAQ', O]], sw: 'MPC', op: 'OPCION 3', res: 'EXPERIMENTAL' },
  ];

  function bloque(px, x, y, w, h, txt, c) {
    const fill = c || COL.grisO, edge = c ? COL.tinta : COL.gris;
    px.rect(x, y, w, h, fill); px.rect(x, y, w, 1, 'rgba(255,255,255,0.3)'); px.box(x, y, w, h, c ? fill : edge);
    px.text(txt, x + w / 2, y + Math.floor((h - 7) / 2), c ? COL.noche : COL.tinta, 1, 'center');
  }
  function candado(px, x, y, c) { px.box(x + 2, y, 5, 5, c); px.rect(x, y + 4, 9, 6, c); px.rect(x + 4, y + 6, 1, 2, COL.noche); }
  // bloque de control con el selector PID / MPC (switch "MPC Mode")
  function selector(px, x, y, modo, t) {
    const w2 = 42, xl = x + 1, xr = x + CW - w2 - 1;
    if (modo === 'PID') {
      bloque(px, xl, y, w2, FH, 'PID', O);
      px.rect(xr, y, w2, FH, COL.noche); px.box(xr, y, w2, FH, 'rgba(199,125,255,0.6)');
      px.text('SOMBRA', xr + w2 / 2, y + 6, 'rgba(199,125,255,0.85)', 1, 'center');
    } else {
      px.rect(xl, y, w2, FH, COL.noche); px.box(xl, y, w2, FH, COL.grisO);
      px.text('PID', xl + w2 / 2, y + 6, COL.grisO, 1, 'center');
      bloque(px, xr, y, w2, FH, 'MPC', COL.morado);
    }
    // palanca
    const cx = x + CW / 2;
    px.rect(cx - 2, y - 2, 5, 2, COL.amarillo);
    px.line(cx, y - 1, cx + (modo === 'PID' ? -6 : 6), y - 6, COL.amarillo);
  }
  function ruta(m, cx) {
    if (!m.sw) return [[cx, fy(0) - 2], [cx, fy(4) + FH]];
    const dx = m.sw === 'PID' ? -22 : 22;
    return [[cx, fy(0) - 2], [cx, fy(2) - 3], [cx + dx, fy(2) + 9], [cx, fy(3) + 1], [cx, fy(4) + FH]];
  }

  DECK.add({
    seccion: 'Origen',
    titulo: 'Cómo se reutiliza el original en los 3 modos',
    layout: 'wide',
    puntos: [
      'Agregamos: tierra dual (PID y MPC), puente Python :18700, visión YOLO, streamer en la Jetson y un dron MPC (+54 bloques).',
      '<b>PID</b>: tierra nueva + el <b>binario original sin recompilar</b>; nunca se apilan (separación horizontal ≥ 0.9 m).',
      [1, '<b>Crackhead</b>: tierra MPC (deja apilar con Δz ≥ 0.8 m) + binario MPC en <b>PID Backup</b>: vuela el PID original.'],
      [2, '<b>MPC</b>: el MPC sustituye <b>solo al PID de posición</b>; estabilizador, FSM y DAQ siguen siendo los originales.'],
    ],
    pasos: 3,
    leyendas: [
      'Paso 0: PID = tierra nueva + binario original de Equipo2.zip',
      'Paso 1: crackhead = binario MPC con el switch en PID Backup',
      'Paso 2: MPC = el MPC toma solo el control de posición',
      'Paso 3: lazo interno, FSM y motores son del original en los 3',
    ],
    notas: '<p>Este cuadro resume para qué nos sirvió el original. Cada torre es lo que vuela en un modo, de la tierra hasta los motores; lo gris es del Equipo2 y lo de color es nuestro.</p>' +
      '<p>En el modo PID, la opción 1 del lanzador, literalmente volamos el binario de Equipo2.zip sin recompilar; todo lo nuevo está en tierra, y como el PID no compensa el aire del otro dron, la tierra nunca los deja apilarse.</p>' +
      '<p>En crackhead, la opción 2, el dron trae el binario MPC, pero el switch MPC Mode se queda en PID Backup todo el vuelo: el MPC solo calcula en sombra y manda el mismo PID del original (se comparó bloque por bloque). Lo que cambia es la lógica de tierra, que sí deja apilarse. Este modo se descubrió por accidente, al no mover el switch, y el 29-nov quedó como estándar, con un candado para no pasarlo a MPC.</p>' +
      '<p>Solo en el modo MPC, la opción 3, cambia de verdad la ley de control de posición, y es experimental. Aun así, el estabilizador, la máquina de estados de seguridad y los motores siguen siendo los originales en los tres modos. Los tiempos de 140.0 s y 106.9 s son de START a DONE en los dos vuelos estándar del 29-nov.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.grid(0, 0, 384, 144, 16, 'rgba(38,47,82,0.30)');
      // leyenda
      px.rect(4, 4, 6, 6, COL.grisO); px.box(4, 4, 6, 6, COL.gris); px.text('ORIGINAL', 14, 4, COL.gris);
      px.rect(4, 14, 6, 6, COL.azul); px.text('NUESTRO', 14, 14, COL.azul);
      FILAS.forEach((f, i) => { px.text(f, 4, fy(i) + 6, COL.tinta); px.line(76, fy(i) + 9, 94, fy(i) + 9, COL.linea, 2); });
      MODOS.forEach((m, j) => {
        if (j > paso) return;
        const x0 = COLX[j], cx = x0 + CW / 2;
        const nuevo = j === paso && paso <= 2;
        px.text(m.n, cx, 4, m.n === 'MPC' ? COL.morado : m.n === 'PID' ? COL.tinta : COL.ambar, 1, 'center');
        px.text(m.bin, cx, 14, COL.gris, 1, 'center');
        if (m.n === 'CRACKHEAD') candado(px, x0 + CW - 10, 12, COL.amarillo);
        m.b.forEach((b, i) => {
          const d = i * 0.12, k = nuevo ? ease.out((st - d) / 0.4) : 1;
          if (k <= 0) return;
          const y = Math.round(lerp(-20, fy(i), k));
          if (b) bloque(px, x0, y, CW, FH, b[0], b[1]); else selector(px, x0, y, m.sw, t);
        });
        const listo = !nuevo || st > 1.0;
        if (listo) {
          const pts = ruta(m, cx), s = t === 0 ? 0.62 : (t * 0.4 + j * 0.3) % 1;
          const p = px.along(pts, s); px.circle(p[0], p[1], 2, COL.amarillo, true); px.dot(p[0] - 1, p[1] - 1, COL.tinta);
          if (m.sw === 'PID') { // el MPC calcula "en sombra": su salida termina en un tope
            const g = px.along([[cx, fy(2) - 3], [cx + 22, fy(2) + 1]], clamp(s * 4 - 1.3, 0, 1));
            if (s > 0.32) { px.circle(g[0], g[1], 2, 'rgba(199,125,255,0.55)', true); }
            px.rect(cx + 22 - 4, fy(2) + 4, 9, 1, 'rgba(199,125,255,0.85)');
          }
        }
        if (paso >= 3) {
          px.text(m.op, cx, 128, COL.amarillo, 1, 'center');
          px.text(m.res, cx, 137, j < 2 ? COL.verde : COL.gris, 1, 'center');
        }
      });
      if (paso >= 3) {
        const k = ease.out(st / 0.6);
        if (k > 0) {
          px.box(95, fy(3) - 3, 284, 2 * FH + 8, COL.teal);
          px.text('IGUAL EN', 4, 128, COL.teal); px.text('LOS 3', 4, 137, COL.teal);
        }
      }
    },
  });
})();
