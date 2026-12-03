// 25 Simulink · 6) Telemetria y enlaces de red: el AREA 10 de MISSION CONTROL (VELOCITY ESTIMATE, Drone Status,
// TELEMETRY PACK de 64 doubles, Goto Python_Telemetry y To Host File Dual) y, en la raiz, el PYTHON BRIDGE y
// Communication QDrone 2 por dentro (hasta Detect Communication loss).
// Mundos: 't6_a10' (dual_pid_mission_control.png, area 10), 't6_py' (dual_pid_python_bridge.png),
// 't6_com' (dual_pid_communication_qdrone2.png) y 't6_det' (Detect Communication loss del .slx del Equipo2).
// Fuente: simulink_qdrone2/construir_modelos.m (nivel raiz, construir_puente, area10), docs/ARQUITECTURA.md §3.1 y §3.3,
// simulink_qdrone2/lib/README.md y qd2_telemetry_pack.m.
(() => {
  const C = SL.C;
  const TW = n => SL.t3w(n) + 14;                     // ancho de un Goto/From que deja leer su etiqueta
  // From (punta a la derecha) con su borde derecho en xr y la punta a la altura ym
  const from = (id, n, xr, ym, extra = {}) => Object.assign({ k: 'tag', id, n, x: xr - TW(n) + 1, y: ym - 3, w: TW(n), h: 7, dir: 'der' }, extra);
  // Goto (punta a la izquierda, por donde entra el cable) que empieza en x
  const goto = (id, n, x, ym, extra = {}) => Object.assign({ k: 'tag', id, n, x, y: ym - 3, w: TW(n), h: 7, dir: 'izq' }, extra);
  const term = (x, y) => ({ k: 'fn', x, y, w: 5, h: 5, fn: px => { px.rect(x, y, 5, 5, C.papel); px.box(x, y, 5, 5, C.tinta); } });
  const fondo = (x, y, w, h) => ({ k: 'fn', fn: px => px.rect(x, y, w, h, C.papel) });
  const NUEVO = { org: 'nuevo' };

  // ================================================================== mundo 't6_a10': area 10 de MISSION CONTROL
  // Misma disposicion que la captura (izquierda: velocidades y Drone Status; centro: TELEMETRY PACK; derecha: salidas),
  // estirada a lo ancho para que las etiquetas se lean a escala 1 (se recorre con paneo).
  const MUX_Y = [109, 118, 128, 137, 147, 156, 166, 175];  // entradas del Mux Drone Status [1 1 2 1 1 1 1 2]
  const TP_Y = [25, 40, 55, 70, 85, 100, 115, 130, 145, 160]; // entradas del TELEMETRY PACK
  const TP_FROM = [null, 'MISSION_INFO', 'GUARD_ACTIVE', 'CORRECTED_MEASURED_POSE', 'CORRECTED_MEASURED_POSE_D2',
    'DESIRED_POSE', 'DESIRED_POSE_QDRONE2', 'VELOCITY_QDRONE1', 'VELOCITY_QDRONE2', null];
  SL.M.t6_a10 = {
    W: 936, H: 186,
    els() {
      const E = [
        { k: 'area', id: 'area', x: 2, y: 2, w: 932, h: 182, n: '10. PYTHON BRIDGE TELEMETRY & BLACKBOX - 2 QDRONES' },
        // --- velocidades de los dos drones
        from('fpo1', 'CORRECTED_MEASURED_POSE', 112, 30, NUEVO), { k: 'w', p: [[113, 30], [149, 30]], et: '7', etp: [140, 24] },
        from('fpo2', 'CORRECTED_MEASURED_POSE_D2', 124, 82, NUEVO), { k: 'w', p: [[125, 82], [149, 82]], et: '7', etp: [140, 76] },
        { k: 'op', id: 'ck', org: 'nuevo', x: 64, y: 47, w: 22, h: 11, n: 'TELEMETRY CLOCK' },
        { k: 'w', p: [[86, 52], [136, 52]], flecha: false }, { k: 'pto', x: 136, y: 52 },
        { k: 'w', p: [[136, 52], [136, 20], [149, 20]] }, { k: 'w', p: [[136, 52], [136, 72], [149, 72]] },
        { k: 'w', id: 'w_tclk', p: [[136, 52], [396, 52], [396, 25], [539, 25]] },
        { k: 'blk', id: 've1', org: 'nuevo', x: 150, y: 14, w: 132, h: 22, ent: ['TIME (S)', 'POSE DATA [7]'], pe: [6, 16],
          sal: ['VELOCITY (M/S) [3]'], ps: [11], n: 'VELOCITY ESTIMATE QDRONE 1' },
        { k: 'blk', id: 've2', org: 'nuevo', x: 150, y: 66, w: 132, h: 22, ent: ['TIME (S)', 'POSE DATA [7]'], pe: [6, 16],
          sal: ['VELOCITY (M/S) [3]'], ps: [11], n: 'VELOCITY ESTIMATE QDRONE 2' },
        { k: 'w', p: [[282, 25], [299, 25]], bus: true, et: '[3X1]', etp: [285, 18] }, goto('gv1', 'VELOCITY_QDRONE1', 300, 25, NUEVO),
        { k: 'w', p: [[282, 77], [290, 77], [290, 100], [299, 100]], bus: true, et: '[3X1]', etp: [294, 87] }, goto('gv2', 'VELOCITY_QDRONE2', 300, 100, NUEVO),
        // --- Drone Status [10]
        fondo(6, 107, 168, 28),
        { k: 'nota', x: 8, y: 109, lin: ['DRONE STATUS [10] = [FSM1 FSM2 BAT1 BAT2', 'COMM_ISSUE1 COMM_ISSUE2 LOOPBACK1',
          'LOOPBACK2 N_PETICIONES ALERTA_OPERADOR]', '(FSM = FLIGHT STATE DE TIERRA; BAT = NAN)'] },
        from('sfp1', 'FLIGTH_PLAN', 309, MUX_Y[0], { org: 'nuevo', eq2: true }),
        from('sfp2', 'FLIGTH_PLAN_D2', 309, MUX_Y[1], NUEVO),
        { k: 'cte', id: 'bat', org: 'nuevo', s: '[NAN NAN]', x: 271, y: MUX_Y[2] - 3, w: 39, h: 7 },
        from('scs1', 'COMMUNICATION_STATUS', 309, MUX_Y[3], { org: 'nuevo', eq2: true }),
        from('scs2', 'COMMUNICATION_STATUS_D2', 309, MUX_Y[4], NUEVO),
        from('slb1', 'COMMUNICATION_LOOPBACK_TIME', 309, MUX_Y[5], { org: 'nuevo', eq2: true }),
        from('slb2', 'COMMUNICATION_LOOPBACK_TIME_D2', 309, MUX_Y[6], NUEVO),
        from('sop', 'OPERATOR_REQUEST', 309, MUX_Y[7], NUEVO),
        ...MUX_Y.map(y => ({ k: 'w', p: [[310, y], [317, y]] })),
        { k: 'bus', id: 'mux', org: 'nuevo', x: 318, y: 104, w: 3, h: 76 },
        { k: 'w', id: 'w_mux', p: [[322, 142], [400, 142], [400, 160], [539, 160]], bus: true, et: '[10X1]', etp: [326, 135] },
        // --- TELEMETRY PACK
        ...TP_FROM.map((n, i) => n ? from('tp' + i, n, 528, TP_Y[i], NUEVO) : null).filter(Boolean),
        ...TP_FROM.map((n, i) => n ? { k: 'w', p: [[529, TP_Y[i]], [539, TP_Y[i]]] } : null).filter(Boolean),
        { k: 'blk', id: 'tp', org: 'nuevo', x: 540, y: 16, w: 170, h: 154,
          ent: ['TIME (S)', 'MISSION INFO [40]', 'GUARD ACTIVE (0,1)', 'POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]',
            'DESIRED POSE QDRONE 1 [4]', 'DESIRED POSE QDRONE 2 [4]', 'VELOCITY QDRONE 1 [3]', 'VELOCITY QDRONE 2 [3]', 'DRONE STATUS [8]'],
          pe: TP_Y.map(y => y - 16), sal: ['TELEMETRY [64]'], ps: [77], n: 'TELEMETRY PACK' },
        // --- salidas: Goto global a la raiz y caja negra de la mision
        { k: 'w', p: [[710, 93], [739, 93]], bus: true, et: '[64X1]', etp: [725, 86] }, { k: 'pto', x: 722, y: 93 },
        goto('gpt', 'PYTHON_TELEMETRY', 740, 93, NUEVO),
        { k: 'w', p: [[722, 93], [722, 129], [757, 129]], bus: true, et: '[64X1]', etp: [731, 122] },
        { k: 'disco', id: 'disco', org: 'nuevo', x: 758, y: 120, n: 'TO HOST FILE DUAL' },
        { k: 'txt', s: 'SAVED_DATA/QD2_MISSIONCTRL_DUAL_PID/', x: 783, y: 134, c: '#555' },
        { k: 'txt', s: 'LOG_<FECHA>_MISSIONDUAL.MAT', x: 783, y: 140, c: '#555' },
        fondo(722, 8, 204, 46),
        { k: 'nota', x: 724, y: 10, lin: ['TELEMETRY [64] -> GOTO GLOBAL PYTHON_TELEMETRY ->', 'PYTHON BRIDGE (RAIZ) -> ESTACION PYTHON :18700.',
          'MISMO VECTOR AL LOG MISSION_DUAL_DATA (CADA 20', 'MUESTRAS = 50 HZ): FILA 1 = T DEL LOG, FILAS',
          '2-65 = LOS 64 CAMPOS DE ARQUITECTURA 3.3 (55 =', 'ALERTA; 56-60 = UN OBJETIVO POR MENSAJE;', '61-63 = ROLL, PITCH Y VALIDO DEL EXPLORADOR).'] },
      ];
      return E;
    },
  };

  // ================================================================== mundo 't6_py': PYTHON BRIDGE por dentro
  SL.M.t6_py = {
    W: 384, H: 186,
    els() {
      return [
        { k: 'port', id: 'pin', org: 'nuevo', x: 24, y: 12, s: '1', n: 'TELEMETRY [64]' },
        { k: 'w', p: [[33, 15], [63, 15]], bus: true, et: '[64X1]', etp: [37, 8] },
        { k: 'op', id: 'rt1', org: 'nuevo', x: 64, y: 9, w: 12, h: 12 },
        { k: 'w', id: 'w_snd', p: [[76, 15], [110, 15], [110, 22], [146, 22]], bus: true, et: '[64X1]', etp: [79, 8] },
        { k: 'txt', s: '[64X1]', x: 122, y: 26 },
        { k: 'cte', id: 'cte', org: 'nuevo', x: 96, y: 31, s: '1' },
        { k: 'w', p: [[105, 34], [124, 34], [124, 56], [146, 56]] },
        { k: 'blk', id: 'ss', org: 'nuevo', c: 'q', x: 147, y: 6, w: 64, h: 68, ent: ['SND', 'EN'], pe: [16, 50],
          sal: ['STATE', 'ERR', 'SENT', 'RCV', 'NEW'], ps: [5, 18, 32, 46, 60], txt: 'STREAM\nSERVER', n: '"TCPIP://LOCALHOST:18700"' },
        { k: 'w', p: [[211, 11], [244, 11]] }, { k: 'op', id: 'cmp', org: 'nuevo', x: 245, y: 5, w: 20, h: 12, s: '== 2' },
        { k: 'w', p: [[265, 11], [279, 11]] }, { k: 'op', id: 'dtc', org: 'nuevo', x: 280, y: 7, w: 28, h: 9, s: 'DOUBLE' },
        { k: 'w', p: [[308, 11], [337, 11]] }, { k: 'port', id: 'out2', org: 'nuevo', x: 338, y: 8, s: '2', n: 'PYTHON CONNECTED\n(0,1)' },
        { k: 'w', p: [[211, 24], [220, 24]] }, term(221, 22),
        { k: 'w', p: [[211, 38], [220, 38]] }, term(221, 36),
        { k: 'w', p: [[211, 66], [220, 66]] }, term(221, 64),
        { k: 'w', id: 'w_rcv', p: [[211, 52], [244, 52]], bus: true, et: '32', etp: [214, 45] },
        { k: 'op', id: 'rt2', org: 'nuevo', x: 245, y: 46, w: 12, h: 12 },
        { k: 'w', p: [[257, 52], [337, 52]], bus: true, et: '32', etp: [261, 45] },
        { k: 'port', id: 'out1', org: 'nuevo', x: 338, y: 49, s: '1', n: 'PYTHON COMMANDS\n[32]' },
        { k: 'nota', x: 8, y: 94, lin: [
          'PYTHON BRIDGE (ARQUITECTURA 3.3): SIMULINK ES EL STREAM SERVER',
          'EN QD2CFG.URI_PUENTE = TCPIP://LOCALHOST:18700 (PUERTO',
          'RED.PUERTO_PUENTE DE CONFIG/ESTACION.JSON). LA ESTACION PYTHON',
          '(WEB/) ES EL CLIENTE TCP.',
          'ENVIA 64 DOUBLES DE TELEMETRIA A 50 HZ Y RECIBE 32 DOUBLES DE',
          'COMANDOS/DETECCIONES (MOST RECENT DATA).',
          'SIN CLIENTE CONECTADO LA SALIDA QUEDA EN CEROS (HEARTBEAT = 0):',
          'EL MISSION SUPERVISOR NO ARRANCA LA MISION Y, SI YA ESTABA EN',
          'MISSION, PASA A PAUSED AL PERDER EL HEARTBEAT MAS DE 1 S.'] },
      ];
    },
  };

  // ================================================================== mundo 't6_com': Communication QDrone 2 por dentro
  // Copia del subsistema Communication del Equipo2 (add_block); solo cambian el argumento y la nota.
  SL.M.t6_com = {
    W: 384, H: 186,
    els() {
      return [
        { k: 'port', id: 'din', org: 'orig', x: 30, y: 11, s: '1', n: 'DATA IN' },
        { k: 'w', p: [[39, 14], [119, 14]], bus: true, et: '[1X16]', etp: [44, 7] }, { k: 'txt', s: '[1X16]', x: 94, y: 17 },
        { k: 'cte', id: 'cte', org: 'orig', x: 82, y: 33 }, { k: 'w', p: [[91, 37], [119, 37]] },
        { k: 'blk', id: 'marg', org: 'mod', c: 'q', x: 14, y: 40, w: 50, h: 30, txt: 'MODEL\nARGUMENT', sal: [''], ps: [19], n: '(-URI_HOST2)' },
        { k: 'w', p: [[64, 59], [85, 59]], flecha: false, et: '80', etp: [67, 52] }, { k: 'pto', x: 85, y: 59 },
        { k: 'w', p: [[85, 59], [119, 59]], et: '80', etp: [107, 61] },
        { k: 'w', p: [[85, 59], [85, 90], [104, 90]], et: '80', etp: [93, 92] },
        { k: 'blk', id: 'sd', org: 'orig', x: 105, y: 84, w: 96, h: 13, txt: 'HELLO WORLD!', n: 'STRING DISPLAY' },
        { k: 'blk', id: 'ss', org: 'orig', c: 'q', x: 120, y: 4, w: 64, h: 70, ent: ['SND', 'EN', 'URI'], pe: [10, 33, 55],
          sal: ['STATE', 'ERR', 'SENT', 'RCV', 'NEW'], ps: [5, 19, 33, 47, 61], txt: 'STREAM\nSERVER' },
        { k: 'w', p: [[184, 9], [205, 9]] }, { k: 'w', p: [[184, 23], [205, 23]] },
        { k: 'blk', id: 'dcl', org: 'orig', x: 206, y: 4, w: 106, h: 34, ent: ['STATE', 'ERROR'], pe: [5, 19],
          sal: ['COMMUNICATION ISSUE (0,1)'], ps: [12], n: 'DETECT COMMUNICATION LOSS' },
        { k: 'w', p: [[312, 16], [337, 16]] }, { k: 'port', id: 'o1', org: 'orig', x: 338, y: 13, s: '1', n: 'COMMUNICATION\nISSUE (0,1)' },
        { k: 'w', p: [[184, 37], [193, 37]] }, term(194, 35),
        { k: 'w', p: [[184, 65], [193, 65]] }, term(194, 63),
        { k: 'w', id: 'w_rcv', p: [[184, 51], [337, 51]] }, { k: 'port', id: 'o2', org: 'orig', x: 338, y: 48, s: '2', n: 'TIMESTAMP\nRECEIVED (S)' },
        { k: 'nota', x: 6, y: 110, lin: ['ARGUMENT (-URI_HOST2) IS SET AT THE MEX-FILE', 'ARGUMENTS FOUND AT MODEL CONFIGURATION',
          'PROPERTIES > CODE GENERATION > INTERFACE', 0, 'FORMAT:'] },
        { k: 'fn', fn: px => px.rect(6, 139, 27, 1, C.tinta) },
        { k: 'txt', id: 'uri', org: 'mod', s: 'TCPIP://LOCALHOST:18002', x: 6, y: 141, w: 91, h: 5, c: C.rojoT },
      ];
    },
  };

  // ================================================================== mundo 't6_det': Detect Communication loss (Equipo2)
  // Posiciones del .slx original (system_3979) a escala ~0.5.
  SL.M.t6_det = {
    W: 384, H: 186,
    els() {
      return [
        { k: 'txt', s: 'CHECK IF STREAM IS 2 (CONNECTED) AND ERROR IS POSITIVE', x: 12, y: 8 },
        { k: 'txt', s: '(ERROR CODES ARE NEGATIVE). OTHERWISE ISSUE A COMMUNICATION ERROR.', x: 12, y: 14 },
        { k: 'op', id: 'time', org: 'orig', x: 12, y: 37, w: 22, h: 12, n: 'TIME' },
        { k: 'fn', fn: px => { px.circle(23, 43, 4, C.tinta); px.rect(23, 40, 1, 3, C.tinta); px.rect(24, 43, 2, 1, C.tinta); } },
        { k: 'port', id: 'pst', org: 'orig', x: 14, y: 70, s: '1', n: 'STATE' },
        { k: 'port', id: 'per', org: 'orig', x: 14, y: 96, s: '2', n: 'ERROR' },
        { k: 'w', p: [[34, 43], [63, 43]] }, { k: 'w', p: [[23, 73], [63, 73]] }, { k: 'w', p: [[23, 99], [63, 99]] },
        { k: 'blk', id: 'mf', org: 'orig', x: 64, y: 30, w: 116, h: 84, ent: ['TIME', 'STATE', 'ERROR'], pe: [13, 43, 69],
          sal: ['STREAM_CONNECTION_LOSS'], ps: [43], n: 'MATLAB FUNCTION' },
        { k: 'fn', fn: px => { // icono de MATLAB Function arriba del bloque (para no tapar las etiquetas)
          const x = 119, y = 34; px.rect(x + 2, y, 3, 1, '#e5772c'); px.rect(x + 1, y + 1, 5, 1, '#e5772c'); px.rect(x, y + 2, 7, 2, '#c9522a'); px.rect(x + 3, y + 4, 4, 2, '#2c6bb3');
          SL.t3(px, 'FCN', 122, 93, C.tinta, 'center');
        } },
        { k: 'w', p: [[181, 73], [199, 73]] },
        { k: 'blk', id: 'thr', org: 'orig', x: 200, y: 62, w: 50, h: 22, ent: [''], pe: [11], sal: ['', ''], ps: [5, 16], n: 'THRESHOLD' },
        { k: 'fn', fn: px => { px.rect(212, 78, 12, 1, C.tinta); px.rect(224, 67, 1, 12, C.tinta); px.rect(224, 67, 12, 1, C.tinta); } },
        { k: 'w', p: [[251, 67], [271, 67]] }, { k: 'w', p: [[251, 78], [261, 78]] }, term(262, 76),
        { k: 'op', id: 'dtc', org: 'orig', x: 272, y: 63, w: 31, h: 9, s: 'CONVERT' },
        { k: 'w', p: [[303, 67], [333, 67]] },
        { k: 'port', id: 'out', org: 'orig', x: 334, y: 64, s: '1', n: 'COMMUNICATION\nISSUE (0,1)' },
      ];
    },
  };

  // ------------------------------------------------------------------ utilidades locales
  const P = (m, pts) => pts.map(([x, y]) => [m.X(x), m.Y(y)]);
  const pct = s => Math.round(100 * SL.PAPEL.w / s.w) + '%';
  // panel oscuro con un vector de doubles en celdas de colores (16 por renglon) y su leyenda
  function vector(px, o, st) {
    const X = 8, Y = 24, Wp = 368, Hp = 180, cols = 16, cw = 21, ch = 11;
    const ctx = px.ctx, ga = ctx.globalAlpha; ctx.globalAlpha = ga * clamp(st / 0.3, 0, 1);
    px.rect(X, Y, Wp, Hp, COL.noche); px.box(X, Y, Wp, Hp, COL.ambar);
    px.text(o.titulo, X + 8, Y + 7, COL.ambar);
    const x0 = X + Math.floor((Wp - (cols * (cw + 1) - 1)) / 2), y0 = Y + 22, dt = 1.1 / o.n;
    const tAp = i => 0.3 + i * dt;
    const gDe = i => o.g.findIndex(g => i + 1 >= g.a && i + 1 <= g.b);
    const fin = tAp(o.n) + 0.4;
    const hi = st > fin ? Math.floor((st - fin) / 1.3) % o.g.length : -1;
    const celda = i => [x0 + (i % cols) * (cw + 1), y0 + Math.floor(i / cols) * (ch + 1)];
    for (let i = 0; i < o.n; i++) {
      if (st < tAp(i)) continue;
      const gi = gDe(i), [x, y] = celda(i);
      px.rect(x, y, cw, ch, o.g[gi].c);
      SL.t3(px, String(i + 1), x + cw / 2, y + 3, COL.noche, 'center');
      if (hi >= 0 && gi !== hi) px.rect(x, y, cw, ch, 'rgba(13,16,32,0.6)');
    }
    if (hi >= 0) for (let i = o.g[hi].a - 1; i < o.g[hi].b; i++) { const [x, y] = celda(i); px.box(x - 1, y - 1, cw + 2, ch + 2, COL.tinta); }
    const yl = y0 + Math.ceil(o.n / cols) * (ch + 1) + 6;
    o.g.forEach((g, j) => {
      if (st < tAp(g.a - 1)) return;
      px.rect(X + 10, yl + j * 10, 7, 7, g.c);
      px.text(g.s, X + 22, yl + j * 10, hi === j ? COL.amarillo : hi < 0 ? COL.tinta : COL.gris);
    });
    if (o.pie && st > fin) o.pie.forEach((l, k) => px.text(l, X + 10, yl + o.g.length * 10 + 4 + k * 10, COL.ambar));
    ctx.globalAlpha = ga;
  }
  const V64 = {
    titulo: 'TELEMETRY [64]: SIMULINK -> PYTHON, 50 HZ', n: 64,
    g: [
      { a: 1, b: 1, c: COL.gris, s: '1 T: TIEMPO DE SIMULINK (S)' },
      { a: 2, b: 14, c: COL.teal, s: '2-14 MISION: ESTADO, ROLES, AVANCE' },
      { a: 15, b: 32, c: COL.azul, s: '15-32 DRON 1: POSE, CONSIGNA, VEL, FSM' },
      { a: 33, b: 50, c: COL.morado, s: '33-50 DRON 2: LOS MISMOS 18 CAMPOS' },
      { a: 51, b: 54, c: COL.verde, s: '51-54 VISITADOS, MARCADO, COLA, CMD_SEQ_ACK' },
      { a: 55, b: 55, c: COL.rojo, s: '55 ALERTA (0-10)' },
      { a: 56, b: 60, c: COL.amarillo, s: '56-60 UN OBJETIVO POR MENSAJE, ROTANDO' },
      { a: 61, b: 63, c: COL.naranja, s: '61-63 ROLL, PITCH Y VALIDO DEL EXPLORADOR' },
      { a: 64, b: 64, c: COL.grisO, s: '64 DRON_SOLO (0 = DUAL)' },
    ],
  };
  const V32 = {
    titulo: 'PYTHON COMMANDS [32]: ESTACION -> SIMULINK', n: 32,
    g: [
      { a: 1, b: 1, c: COL.verde, s: '1 HEARTBEAT: CONTADOR QUE SIEMPRE SUBE' },
      { a: 2, b: 2, c: COL.rojo, s: '2 CMD: 1 START 2 ABORT 3 LAND_ALL 4 PAUSE 5 RESUME' },
      { a: 3, b: 3, c: COL.ambar, s: '3 CMD_SEQ: SUBE CON CADA COMANDO NUEVO' },
      { a: 4, b: 4, c: COL.amarillo, s: '4 N_TARGETS PUBLICADOS (MAX 32)' },
      { a: 5, b: 19, c: COL.naranja, s: '5-19 3 OBJETIVOS [ID CLASE X Y CONFIANZA]' },
      { a: 20, b: 23, c: COL.teal, s: '20-23 OVERRIDES: Z_E Z_R T_MARK D_MIN_H' },
      { a: 24, b: 32, c: COL.grisO, s: '24-32 RESERVADO' },
    ],
    pie: ['SIN ESTACION: CEROS, NO HAY START', 'SIN HEARTBEAT > 1 S EN MISSION: PAUSED'],
  };

  // ================================================================== diapositiva 1: area 10
  const RUTA_MC = ['QD2_MISSIONCTRL_DUAL_PID', 'MISSION CONTROL QDRONE POSITION CONTROL'];
  const V_IZQ = SL.vista1(0, 0), V_MED = SL.vista1(380, 0), V_DER = SL.vista1(552, 0);
  const TODO = SL.aspecto({ x: 0, y: 0, w: 936, h: 186 }, SL.PAPEL, 1.0);
  const A10 = { clave: 'mcMapa', v: 'pid', src: SL.vista1(0, 394), id: 'a10' };
  const B10 = { clave: 't6_a10', v: 'pid', src: TODO };
  const ELS10 = SL.M.t6_a10.els();
  const EQ2 = ELS10.filter(e => e.eq2).map(e => e.id);
  const STATUS = ['sfp1', 'sfp2', 'bat', 'scs1', 'scs2', 'slb1', 'slb2', 'sop'];

  DECK.add({
    seccion: 'Simulink',
    titulo: 'Área 10: telemetría de 64 doubles y caja negra',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'El área <b>10</b> es toda nuestra: junta lo que pasa en tierra y lo empaca en <b>64 doubles</b> para la estación Python.',
      [1, '<b>VELOCITY ESTIMATE</b> deriva la pose de OptiTrack (filtro τ = 0.04 s) para cada dron.'],
      [2, '<b>Drone Status [10]</b>: Flight State, batería (NaN en PID), comm issue y loopback de cada dron, más la alerta del operador.'],
      [3, '<b>TELEMETRY PACK</b> (<code>qd2_telemetry_pack</code>) arma el vector: misión, poses, consignas, alerta en y(55) y un objetivo rotando en y(56:60).'],
      [5, 'El mismo vector sale por el <b>Goto Python_Telemetry</b> y a un <b>To Host File</b> a 50 Hz.'],
    ],
    pasos: 5,
    leyendas: [
      'Paso 0: zoom al área 10, la última de MISSION CONTROL',
      'Paso 1: velocidad de cada dron a partir de OptiTrack',
      'Paso 2: Drone Status: 10 doubles de estado de los dos drones',
      'Paso 3: TELEMETRY PACK: 10 entradas, 1 vector de 64',
      'Paso 4: qué viaja en cada uno de los 64 doubles',
      'Paso 5: a la raíz (PYTHON BRIDGE) y al log de la misión',
    ],
    notas: '<p>Bajamos hasta el área 10 de MISSION CONTROL, la última. Todo lo que hay aquí lo agregamos nosotros con <code>construir_modelos.m</code> (función <code>area10</code>): no existía en el modelo del Equipo2. Su trabajo es juntar lo que sabe tierra y mandárselo a la estación Python, y además guardarlo.</p>' +
      '<p>A la izquierda, dos bloques VELOCITY ESTIMATE de nuestra librería <code>QD2_Mission_Lib</code>: derivan la pose de OptiTrack entre muestras nuevas (100 Hz) con un filtro de primer orden de τ = 0.04 s; sin rastreo dan 0. Debajo, el Mux "Drone Status" junta 10 doubles: el Flight State de tierra de cada dron (en PID el binario a bordo no reporta su FSM), la batería (NaN en PID), Communication Issue y loopback de cada dron, y las peticiones y la alerta del operador. Los From con contorno azul leen Goto que ya existían en el modelo del Equipo2 (Fligth_Plan, así, con la errata original; Communication_Status y Communication_Loopback_Time); los de "_D2" los crean nuestras áreas 7 y 8.</p>' +
      '<p>El TELEMETRY PACK llama a <code>qd2_telemetry_pack</code> y arma los 64 doubles de ARQUITECTURA §3.3: tiempo, estado de la misión, un bloque de 18 por dron (rastreo, FSM, pose, consigna, velocidad, batería, home, rol, comm_ok), la máscara de visitados, el <code>cmd_seq_ack</code>, la alerta en y(55) (la del operador, 5 a 8, tiene prioridad sobre la del supervisor), un objetivo de la tabla por mensaje en y(56:60), roll y pitch del explorador en y(61:63) y y(64) = dron_solo, que en dual vale 0. Ojo: el puerto se sigue llamando "Drone Status [8]" pero le entran 10.</p>' +
      '<p>La salida va a un Goto global, Python_Telemetry, que la lleva hasta el PYTHON BRIDGE en la raíz, y a un To Host File copiado del que el Equipo2 tiene en el área 6 (ese sigue guardando su log original). El nuestro guarda <code>mission_dual_data</code> cada 20 muestras, o sea a 50 Hz, en <code>saved_data/…_MissionDual.mat</code>: de ahí salen las gráficas de los vuelos.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const cv = SL.mundo('t6_a10');
      let m, zoom = '100%', estado = 'AREA 10';
      if (paso === 0) {
        const f = clamp((st - 0.3) / 2.6, 0, 1);
        if (f < 1) {
          m = SL.entrar(px, A10, B10, f);
          zoom = f < 0.72 ? SL.zoomTxt(A10, f) : pct(TODO);
          if (f < 0.72) estado = 'READY';
        } else {
          const s = SL.mezcla(TODO, V_IZQ, ease.inout((st - 3.2) / 1.5));
          m = SL.ver(px, cv, s); zoom = pct(s);
        }
      } else if (paso === 1) {
        m = SL.ver(px, cv, V_IZQ);
        SL.marcar(px, 't6_a10', m, { solo: ['ve1', 've2', 'ck'], a: clamp(st / 0.5, 0, 1) });
        const s = (t * 0.5) % 1;
        SL.pulso(px, P(m, [[86, 52], [136, 52], [136, 20], [149, 20]]), s, COL.teal);
        SL.pulso(px, P(m, [[86, 52], [136, 52], [136, 72], [149, 72]]), s, COL.teal);
        SL.pulso(px, P(m, [[60, 30], [149, 30]]), s, COL.amarillo);
        SL.pulso(px, P(m, [[66, 82], [149, 82]]), s, COL.amarillo);
        SL.pulso(px, P(m, [[282, 25], [338, 25]]), (s + 0.5) % 1, COL.verde);
        SL.pulso(px, P(m, [[282, 77], [290, 77], [290, 100], [338, 100]]), (s + 0.5) % 1, COL.verde);
        if (st > 0.7) SL.globo(px, 8, 144, 'VELOCIDAD = DERIVADA DE LA POSE\nDE OPTITRACK + FILTRO TAU 0.04 S\nVA AL GOTO VELOCITY_QDRONE1 Y 2', SL.ORG.nuevo.c);
      } else if (paso === 2) {
        m = SL.ver(px, cv, V_IZQ);
        SL.foco(px, m.R({ x: 4, y: 102, w: 322, h: 81 }), SL.PAPEL, clamp(st / 0.5, 0, 1) * 0.6);
        const a = clamp((st - 0.3) / 0.5, 0, 1);
        if (a > 0) STATUS.forEach(id => { // contorno fino (los From van muy juntos)
          const r = m.R(SL.caja(ELS10.find(e => e.id === id))), c = SL.ORG[EQ2.includes(id) ? 'orig' : 'nuevo'].c;
          px.ctx.globalAlpha = a; px.box(r.x - 1, r.y - 1, r.w + 2, r.h + 2, c); px.box(r.x - 2, r.y - 1, 1, r.h + 2, c); px.ctx.globalAlpha = 1;
        });
        const s = (t * 0.45) % 1;
        MUX_Y.forEach((y, i) => SL.pulso(px, P(m, [[290, y], [318, y]]), (s + i * 0.07) % 1, EQ2.includes(STATUS[i]) ? SL.ORG.orig.c : COL.amarillo));
        SL.pulso(px, P(m, [[322, 142], [384, 142]]), (s + 0.5) % 1, COL.amarillo, 2, 0.1);
        if (st > 0.8) {
          SL.globo(px, 6, 24, 'DRONE STATUS: 10 DOUBLES\nFSM: FLIGHT STATE DE TIERRA\nBAT: NAN, EL PID NO LA MANDA\nCOMM ISSUE Y LOOPBACK POR DRON\n+ PETICIONES Y ALERTA OPERADOR', COL.amarillo);
          SL.globo(px, 250, 24, 'AZUL: GOTO QUE\nYA EXISTIA EN\nEL EQUIPO2', SL.ORG.orig.c, m.X(250), m.Y(MUX_Y[0]) - 4);
        }
      } else if (paso === 3 || paso === 4) {
        const f = paso === 3 ? st / 1.8 : 1;
        m = SL.panear(px, 't6_a10', 'pid', V_IZQ, V_MED, f);
        if (paso === 3 && st > 1.8) {
          SL.marcar(px, 't6_a10', m, { solo: ['tp'], a: clamp((st - 1.8) / 0.4, 0, 1) });
          const s = ((st - 1.8) * 0.45) % 1;
          TP_Y.slice(1, 9).forEach((y, i) => SL.pulso(px, P(m, [[519, y], [539, y]]), (s + i * 0.05) % 1, COL.amarillo));
          SL.pulso(px, P(m, [[396, 52], [396, 25], [539, 25]]), s, COL.teal);
          SL.pulso(px, P(m, [[380, 142], [400, 142], [400, 160], [539, 160]]), s, COL.amarillo);
          SL.pulso(px, P(m, [[710, 93], [764, 93]]), (s + 0.5) % 1, COL.verde, 3, 0.08);
          if (st > 2.3) SL.globo(px, 196, 22, 'QD2_TELEMETRY_PACK.M\n10 ENTRADAS -> 64 DOUBLES', SL.ORG.nuevo.c);
        }
        if (paso === 4) vector(px, V64, st);
      } else {
        m = SL.panear(px, 't6_a10', 'pid', V_MED, V_DER, st / 1.8);
        if (st > 1.8) {
          SL.marcar(px, 't6_a10', m, { solo: ['gpt', 'disco'], a: clamp((st - 1.8) / 0.4, 0, 1) });
          const s = ((st - 1.8) * 0.5) % 1;
          SL.pulso(px, P(m, [[700, 93], [739, 93]]), s, COL.verde);
          SL.pulso(px, P(m, [[700, 93], [722, 93], [722, 129], [757, 129]]), s, COL.verde);
          if (st > 2.3) {
            SL.globo(px, 186, 78, 'A LA RAIZ: PYTHON BRIDGE', SL.ORG.nuevo.c, m.X(780), m.Y(87));
            SL.globo(px, 150, 170, 'COPIA DEL TO HOST FILE DEL AREA 6\nCADA 20 MUESTRAS = 50 HZ', SL.ORG.nuevo.c);
          }
        }
      }
      SL.ventana(px, RUTA_MC, { zoom, estado, leyenda: paso >= 1 && paso !== 4 ? (paso === 2 ? ['orig', 'nuevo'] : ['nuevo']) : false,
        etiqueta: 'NUESTRO (DUAL)', etiquetaC: SL.ORG.nuevo.c });
    },
  });

  // ================================================================== diapositiva 2: PYTHON BRIDGE y Communication QDrone 2
  const MODELO = 'QD2_MISSIONCTRL_DUAL_PID';
  const ABAJO = SL.vista1(0, 66), V0 = SL.vista1(0, 0);
  const PY_A = { clave: 'raiz', v: 'pid', src: ABAJO, id: 'py' }, PY_B = { clave: 't6_py', v: 'pid', src: V0 };
  const CO_A = { clave: 'raiz', v: 'pid', src: ABAJO, id: 'com2' }, CO_B = { clave: 't6_com', v: 'pid', src: V0 };
  const DE_A = { clave: 't6_com', v: 'pid', src: V0, id: 'dcl' }, DE_B = { clave: 't6_det', v: 'pid', src: V0 };
  const T_IN = 0.3, T_ENT = 2.6, T_VISTA = T_IN + T_ENT * 0.72;  // momento en que el interior ya se ve
  const nueva = st => clamp((st - T_VISTA) / 0.6, 0, 1);

  DECK.add({
    seccion: 'Simulink',
    titulo: 'Por dentro: PYTHON BRIDGE y Communication 2',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Los dos son un <b>Stream Server</b> de QUARC: Simulink escucha y el otro lado entra como cliente TCP.',
      [1, '<b>PYTHON BRIDGE</b> (:18700, nuevo): manda los <b>64</b> de telemetría a 50 Hz y recibe <b>32</b>; <code>state == 2</code> = estación conectada.'],
      [2, 'Los 32: heartbeat, comando con <code>cmd_seq</code>, 3 objetivos que rotan y overrides. Sin estación llegan ceros: no hay START.'],
      [3, '<b>Communication QDrone 2</b> es una copia del rojo del Equipo2; solo cambia el argumento <b>-URI_Host2</b> (:18002).'],
      [5, 'Adentro, <b>Detect Communication loss</b> (original) da falla si, pasado 1 s, el enlace no está en <code>state == 2</code>.'],
    ],
    pasos: 5,
    leyendas: [
      'Paso 0: doble clic en el PYTHON BRIDGE (naranja, en la raíz)',
      'Paso 1: 64 doubles salen, 32 entran, state == 2 = conectado',
      'Paso 2: qué viaja en los 32 doubles de la estación',
      'Paso 3: de regreso a la raíz y adentro de Communication QDrone 2',
      'Paso 4: copia del Equipo2: solo cambia el argumento de la URI',
      'Paso 5: Detect Communication loss, tal cual del Equipo2',
    ],
    notas: '<p>Regresamos a la raíz y entramos al bloque naranja, el PYTHON BRIDGE. Lo arma la función <code>construir_puente</code> de <code>construir_modelos.m</code>: un Stream Server de QUARC en <code>QD2CFG.uri_puente</code> = <code>tcpip://localhost:18700</code> (el puerto sale de <code>red.puerto_puente</code> en <code>config/estacion.json</code>). Simulink es el servidor y la estación Python (<code>web/</code>) es el cliente. Los dos Rate Transition bajan la telemetría a 50 Hz (el modelo corre a 1 kHz y el servidor cada 20 pasos) y regresan los comandos al paso base. La salida <code>state</code> vale 2 cuando hay un cliente conectado; eso se compara con 2 y se vuelve el display "Python Connected" de la raíz.</p>' +
      '<p>Los 32 doubles que manda la estación (ARQUITECTURA §3.3): 1 heartbeat, 2 el comando (1 START, 2 ABORT, 3 LAND_ALL, 4 PAUSE, 5 RESUME), 3 <code>cmd_seq</code>, que sube con cada comando nuevo y Simulink confirma en y(54) de la telemetría, 4 cuántos objetivos hay, 5 a 19 tres ranuras de objetivo [id clase x y confianza] que rotan, y 20 a 23 overrides de altura, tiempo de marcado y distancia mínima, que solo se leen antes de START. Sin estación, el Stream Server entrega ceros: heartbeat 0, así que el MISSION SUPERVISOR no arranca, y si ya estaba en MISSION pasa a PAUSED al perder el heartbeat más de 1 s.</p>' +
      '<p>Después entramos a Communication QDrone 2. Es el subsistema Communication del Equipo2 copiado con <code>add_block</code>: Data In de 16 doubles al <code>snd</code>, y lo que llega por <code>rcv</code> es el eco del timestamp que manda el dron (§3.1). Lo único que cambió es el Model Argument, que ahora lee <code>-URI_Host2</code> en lugar de <code>-URI_Host</code>, y la nota, que dice 18002. Esos argumentos van en <code>ExtModeMexArgs</code> (<code>-URI_Host tcpip://localhost:18001 -URI_Host2 tcpip://localhost:18002</code>), y en el laboratorio aprendimos que ese valor tiene que ir guardado entre comillas en el .slx (hallazgos del 23-nov).</p>' +
      '<p>Por último, Detect Communication loss, intacto del Equipo2: una MATLAB Function que, después del primer segundo, marca pérdida si el Stream Server no está en estado 2 (conectado) o si el error es negativo. Es la misma idea de <code>state == 2</code> que usamos en el PYTHON BRIDGE.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, zoom = '100%', ruta = [MODELO], leyenda = false, nv = 1;
      if (paso === 0) {
        const f = clamp((st - T_IN) / T_ENT, 0, 1);
        m = SL.entrar(px, PY_A, PY_B, f); zoom = SL.zoomTxt(PY_A, f);
        if (f >= 0.72) { ruta = [MODELO, 'PYTHON BRIDGE']; nv = nueva(st); }
      } else if (paso === 1 || paso === 2) {
        ruta = [MODELO, 'PYTHON BRIDGE'];
        m = SL.ver(px, SL.mundo('t6_py'), V0);
        if (paso === 1) {
          leyenda = ['nuevo'];
          SL.marcar(px, 't6_py', m, { orgs: ['nuevo'], a: clamp(st / 0.5, 0, 1) * 0.8, etiquetas: false });
          const s = (t * 0.45) % 1;
          SL.pulso(px, P(m, [[28, 15], [63, 15], [76, 15], [110, 15], [110, 22], [146, 22]]), s, COL.amarillo, 2, 0.1);
          SL.pulso(px, P(m, [[211, 52], [244, 52]]), (s + 0.4) % 1, COL.ambar, 2, 0.1);
          SL.pulso(px, P(m, [[257, 52], [337, 52]]), (s + 0.4) % 1, COL.ambar, 2, 0.1);
          SL.pulso(px, P(m, [[211, 11], [244, 11]]), (s + 0.7) % 1, COL.verde);
          SL.pulso(px, P(m, [[308, 11], [337, 11]]), (s + 0.7) % 1, COL.verde);
          if (st > 0.7) {
            SL.globo(px, 8, 168, '64 A 50 HZ', COL.amarillo, m.X(128), m.Y(22));
            SL.globo(px, 196, 168, '32 DE LA ESTACION', COL.ambar, m.X(300), m.Y(52));
            SL.globo(px, 232, 94, 'STATE == 2: HAY CLIENTE', COL.verde, m.X(255), m.Y(17));
          }
        } else vector(px, V32, st);
      } else if (paso === 3) {
        if (st < 1.9) {
          const g = clamp((st - 0.2) / 1.4, 0, 1);
          const f = 1 - 0.78 * g;
          m = SL.entrar(px, PY_A, PY_B, f); zoom = SL.zoomTxt(PY_A, f);
          if (f >= 0.72) ruta = [MODELO, 'PYTHON BRIDGE'];
        } else {
          const f = clamp((st - 1.9) / T_ENT, 0, 1);
          m = SL.entrar(px, CO_A, CO_B, f); zoom = SL.zoomTxt(CO_A, f);
          if (f >= 0.72) { ruta = [MODELO, 'COMMUNICATION QDRONE 2']; nv = clamp((st - 1.9 - T_ENT * 0.72) / 0.6, 0, 1); }
        }
      } else if (paso === 4) {
        ruta = [MODELO, 'COMMUNICATION QDRONE 2']; leyenda = ['orig', 'mod'];
        m = SL.ver(px, SL.mundo('t6_com'), V0);
        const a = clamp(st / 0.5, 0, 1);
        SL.marcar(px, 't6_com', m, { orgs: ['orig'], a: a * 0.75, etiquetas: false });
        SL.marcar(px, 't6_com', m, { orgs: ['mod'], a, etiquetas: true });
        const s = (t * 0.45) % 1;
        SL.pulso(px, P(m, [[34, 14], [119, 14]]), s, COL.teal, 2, 0.1);
        SL.pulso(px, P(m, [[64, 59], [85, 59], [119, 59]]), (s + 0.3) % 1, COL.ambar);
        SL.pulso(px, P(m, [[184, 9], [205, 9]]), (s + 0.5) % 1, COL.verde);
        SL.pulso(px, P(m, [[184, 23], [205, 23]]), (s + 0.5) % 1, COL.verde);
        SL.pulso(px, P(m, [[184, 51], [337, 51]]), (s + 0.6) % 1, COL.teal);
        if (st > 0.8) {
          SL.globo(px, 212, 98, 'RCV = ECO DEL TIMESTAMP', COL.teal, m.X(290), m.Y(51));
          SL.globo(px, 128, 172, 'COPIA DEL COMMUNICATION DEL EQUIPO2\nSOLO CAMBIA EL ARGUMENTO -URI_HOST2', SL.ORG.mod.c);
        }
      } else {
        const f = clamp((st - T_IN) / T_ENT, 0, 1);
        m = SL.entrar(px, DE_A, DE_B, f); zoom = SL.zoomTxt(DE_A, f);
        ruta = [MODELO, 'COMMUNICATION QDRONE 2'];
        if (f >= 0.72) { ruta = [MODELO, 'COMMUNICATION QDRONE 2', 'DETECT COMMUNICATION LOSS']; nv = nueva(st); }
        if (f >= 1) {
          leyenda = ['orig'];
          const a = clamp((st - T_IN - T_ENT) / 0.5, 0, 1);
          SL.marcar(px, 't6_det', m, { orgs: ['orig'], a: a * 0.7, etiquetas: false });
          SL.marcar(px, 't6_det', m, { solo: ['mf'], a, etiquetas: true });
          const s = (t * 0.45) % 1;
          SL.pulso(px, P(m, [[34, 43], [63, 43]]), s, COL.teal);
          SL.pulso(px, P(m, [[23, 73], [63, 73]]), s, COL.verde);
          SL.pulso(px, P(m, [[23, 99], [63, 99]]), s, COL.rojo);
          SL.pulso(px, P(m, [[181, 73], [199, 73]]), (s + 0.5) % 1, COL.amarillo);
          SL.pulso(px, P(m, [[251, 67], [271, 67]]), (s + 0.5) % 1, COL.amarillo);
          SL.pulso(px, P(m, [[303, 67], [333, 67]]), (s + 0.5) % 1, COL.amarillo);
          if (st > T_IN + T_ENT + 0.5) SL.globo(px, 8, 146, 'SI T > 1 S Y NO (STATE == 2 Y ERROR >= 0)\n  -> COMMUNICATION ISSUE = 1\nSTATE 2 = CONECTADO; ERRORES < 0', COL.amarillo, m.X(122), m.Y(114));
        }
      }
      SL.ventana(px, ruta, { zoom, leyenda, nueva: nv, etiqueta: 'NUESTRO (DUAL)', etiquetaC: SL.ORG.nuevo.c });
    },
  });
})();
