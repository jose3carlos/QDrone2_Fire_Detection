// 25 Simulink · 4) Areas 7 y 8 de MISSION CONTROL (copias para el dron 2) y adentro de "Subsystem QDrone 2" (Flight Plan).
// Mundo 'd4_78': las areas 7 y 8 lado a lado (captura dual_pid_mission_control.png; bloques y tags de
// simulink_qdrone2/construir_modelos.m, funciones area7 y area8). Mundo 'd4_fp': el interior del Flight Plan
// (captura dual_pid_flight_plan.png; version 'orig' = el Subsystem del Equipo2, 'pid' = con el AND de Stop Allowed
// que agrega modificar_flight_plan).
(() => {
  const C = SL.C;
  // From (punta a la derecha) y Goto (punta a la izquierda), con el nombre del tag adentro
  const FROM = (id, x, y, w, n, extra) => Object.assign({ k: 'tag', id, org: 'nuevo', x, y, w, h: 11, dir: 'der', n }, extra);
  const GOTO = (id, x, y, w, n, extra) => Object.assign({ k: 'tag', id, org: 'nuevo', x, y, w, h: 11, dir: 'izq', n }, extra);
  const blanco = (x, y, w, h, v) => ({ k: 'fn', v, fn: px => px.rect(x, y, w, h, C.papel) });
  function mfunIcono(px, x, y) { // el icono de MATLAB Function (mismo dibujo que el kit)
    px.rect(x + 2, y, 3, 1, '#e5772c'); px.rect(x + 1, y + 1, 5, 1, '#e5772c'); px.rect(x, y + 2, 7, 2, '#c9522a');
    px.rect(x + 3, y + 4, 4, 2, '#2c6bb3');
  }

  // ================================================================== mundo d4_78: areas 7 y 8
  SL.M.d4_78 = {
    W: 1070, H: 186,
    els() {
      return [
        // ---------------- 7. Localization Data Server - QDrone 2
        { k: 'area', id: 'ar7', x: 4, y: 3, w: 512, h: 179, n: '7. LOCALIZATION DATA SERVER - QDRONE 2' },
        FROM('f_ot2', 12, 71, 104, 'OPTITRACK_DATA_QDRONE2'),
        { k: 'w', p: [[116, 76], [125, 76]], et: '7', etp: [118, 70] },
        { k: 'blk', id: 'mc2', org: 'mod', x: 126, y: 59, w: 132, h: 34, ent: ['DATA'], pe: [17],
          sal: ['MEASURED POSE (M, RAD) [6]', 'ISTRACKING', 'CORRECTED POSE DATA (M,RAD) [7]'], ps: [6, 17, 28],
          n: 'MEASUREMENT CONDITIONING QDRONE 2' },
        { k: 'txt', s: 'ISTRACKING QDRONE 2?', x: 302, y: 18, al: 'center' },
        { k: 'disp', id: 'trk2', org: 'orig', x: 290, y: 26, w: 24, h: 20, c: 'amarillo' },
        // isTracking: al display y al Mux
        { k: 'w', p: [[264, 76], [264, 36], [289, 36]], et: '[1X1]', etp: [267, 29] },
        { k: 'w', p: [[258, 76], [340, 76], [340, 59], [418, 59]], et: '[1X1]', etp: [344, 52] },
        { k: 'pto', x: 264, y: 76 },
        // pose medida [6] (bus) y pose corregida [7]
        { k: 'w', p: [[258, 65], [278, 65], [278, 81], [418, 81]], bus: true, et: '6', etp: [410, 74] },
        { k: 'w', p: [[258, 87], [270, 87], [270, 157], [290, 157]], bus: true, et: '7', etp: [274, 149] },
        GOTO('g_cp2', 291, 152, 120, 'CORRECTED_MEASURED_POSE_D2'),
        // Mux QDrone 2 = [triggers(4) isTracking pose(6) desired(4) timestamp]
        FROM('f_tr2', 330, 28, 76, 'TRIGGERS_QDRONE2'),
        { k: 'w', p: [[406, 33], [418, 33]] },
        FROM('f_de2', 318, 99, 92, 'DESIRED_POSE_QDRONE2'),
        { k: 'w', p: [[410, 104], [418, 104]] },
        { k: 'blk', id: 'time2', org: 'nuevo', c: 'q', x: 372, y: 116, w: 24, h: 18, txt: 'TIME', sal: [''], n: 'TIME QDRONE 2' },
        { k: 'w', p: [[396, 125], [418, 125]] },
        { k: 'bus', id: 'mux2', org: 'nuevo', x: 419, y: 26, w: 3, h: 130 },
        { k: 'w', p: [[422, 81], [429, 81]], bus: true, et: '[1X16]', etp: [428, 67] },
        GOTO('g_d2in', 430, 76, 72, 'QDRONE2_DATA_IN'),
        // nota del area 7 (texto real de construir_modelos.m, area7)
        blanco(12, 108, 232, 36),
        { k: 'nota', x: 14, y: 110, lin: [
          'QDRONE 2 = ELEMENTOS [8:14] DEL DATA [7N] DE OPTITRACK',
          '(RIGID_BODY_IDS = QD2CFG.OPTITRACK.RB_IDS)',
          'BIAS DE ALTURA PROPIO: QD2CFG.OPTITRACK.BIAS_D2.',
          'MUX QDRONE 2 = MISMO PAQUETE DE 16 DOUBLES QUE EL DRON 1:',
          '[TRIGGERS(4) ISTRACKING POSE(6) DESIRED(4) TIMESTAMP].'] },

        // ---------------- 8. Communication, Signal Check & Flight Plan - QDrone 2
        { k: 'area', id: 'ar8', x: 524, y: 3, w: 542, h: 179, n: '8. COMMUNICATION, SIGNAL CHECK & FLIGHT PLAN - QDRONE 2' },
        // copia del area 3: latch de Communication Issue
        FROM('f_ci2', 532, 31, 120, 'QDRONE2_COMMUNICATION_ISSUE'),
        { k: 'w', p: [[652, 36], [669, 36]] },
        { k: 'pto', x: 658, y: 36 },
        { k: 'w', p: [[658, 36], [658, 50], [606, 50], [606, 56]] },
        { k: 'blk', id: 'trig2', org: 'orig', x: 554, y: 57, w: 104, h: 20, gruesa: true, txt: '\nCOMMUNICATION ISSUE (0,1)', sal: [''], pe: [], ps: [10] },
        { k: 'fn', fn: px => { // simbolo de trigger del Triggered Subsystem
          px.rect(603, 60, 3, 1, C.tinta); px.rect(605, 60, 1, 4, C.tinta); px.rect(605, 63, 4, 1, C.tinta);
        } },
        { k: 'w', p: [[658, 67], [664, 67], [664, 43], [669, 43]] },
        { k: 'blk', id: 'prod2', org: 'orig', x: 670, y: 33, w: 12, h: 13, txt: 'X', ent: ['', ''], sal: [''] },
        { k: 'w', p: [[682, 40], [690, 40]], flecha: false },
        { k: 'pto', x: 690, y: 40 },
        { k: 'w', p: [[690, 40], [690, 20], [739, 20]] },
        { k: 'disp', id: 'ci2d', org: 'orig', x: 740, y: 15, w: 26, h: 10, n: 'COMMUNICATION ISSUE\nWITH COMMANDER QDRONE 2' },
        { k: 'w', p: [[690, 40], [690, 53], [705, 53]] },
        { k: 'pto', x: 690, y: 53 },
        GOTO('g_cs2', 706, 48, 104, 'COMMUNICATION_STATUS_D2'),
        { k: 'w', p: [[690, 53], [690, 79], [705, 79]] },
        { k: 'blk', id: 'msg2', org: 'mod', c: 'q', x: 706, y: 71, w: 56, h: 16, txt: 'SHOW MESSAGE\nON HOST', ent: [''] },
        { k: 'txt', s: '"MISSION CONTROL: NO COMMUNICATION WITH QDRONE 2"', x: 734, y: 94, al: 'center' },
        // copia del area 5: Signal Check (loopback)
        { k: 'blk', id: 'tlb2', org: 'orig', c: 'q', x: 584, y: 116, w: 24, h: 16, txt: 'TIME', sal: [''], n: 'TIME LOOPBACK QDRONE 2' },
        { k: 'w', p: [[608, 124], [683, 124]] },
        FROM('f_ts2', 532, 148, 112, 'QDRONE2_TIMESTAMP_RECEIVED'),
        { k: 'w', p: [[644, 153], [652, 153], [652, 133], [683, 133]] },
        { k: 'blk', id: 'sub2', org: 'orig', x: 684, y: 120, w: 16, h: 17, ent: ['+', '-'], sal: [''], n: 'SUBTRACT QDRONE 2' },
        { k: 'w', p: [[700, 129], [709, 129]] },
        GOTO('g_lb2', 710, 124, 132, 'COMMUNICATION_LOOPBACK_TIME_D2'),
        // Flight Plan del dron 2 (copia del Subsystem ya corregido)
        FROM('f_trfp', 852, 21, 76, 'TRIGGERS_QDRONE2'),
        { k: 'w', p: [[928, 26], [935, 26]] },
        FROM('f_csfp', 824, 40, 104, 'COMMUNICATION_STATUS_D2'),
        { k: 'w', p: [[928, 45], [935, 45]] },
        { k: 'blk', id: 'fp2', org: 'mod', x: 936, y: 20, w: 112, h: 30, ent: ['JOYSTICK SIGNALS (BOOLEAN)', 'COMMUNICATION ISSUE'], pe: [6, 25],
          sal: ['FLIGHT_STATE'], ps: [15], n: 'SUBSYSTEM QDRONE 2' },
        { k: 'w', p: [[1048, 35], [1056, 35], [1056, 80], [972, 80], [972, 67], [979, 67]], et: '[1X1]', etp: [1034, 83] },
        GOTO('g_fp2', 980, 62, 68, 'FLIGTH_PLAN_D2'),
        blanco(862, 100, 190, 28),
        { k: 'nota', x: 864, y: 102, lin: [
          'FLIGHT PLAN DEL QDRONE 2: COPIA DE "SUBSYSTEM"',
          '(MAQUINA DE ESTADOS DE TIERRA 0 IDLE, 1 ARMED,',
          '2 TAKEOFF, 3 LAND, 9 MS STOP) CON LOS DISPAROS',
          'EFECTIVOS DEL DRON 2.'] },
      ];
    },
  };

  // ================================================================== mundo d4_fp: adentro del Flight Plan
  function compuertaOR(px, e) { // OR con el dibujo de compuerta (como en la captura)
    const { x, y, w, h } = e;
    px.rect(x + 2, y + 2, w, h, C.sombra);
    for (let j = 0; j < h; j++) {
      const tt = (j - (h - 1) / 2) / ((h - 1) / 2);
      const xl = x + Math.round(3 * (1 - tt * tt)), xr = x + Math.round(w - 1 - (w * 0.55) * tt * tt);
      px.rect(xl, y + j, xr - xl + 1, 1, C.papel); px.dot(xl, y + j, C.tinta); px.dot(xr, y + j, C.tinta);
    }
    px.rect(x, y, Math.round(w * 0.45), 1, C.tinta); px.rect(x, y + h - 1, Math.round(w * 0.45), 1, C.tinta);
  }
  function retardo(px, e) { // Delay z^-d
    SL.cuadro(px, e.x, e.y, e.w, e.h, C.papel);
    SL.t3(px, 'Z', e.x + 6, e.y + 7); SL.t3(px, '-D', e.x + 10, e.y + 3);
  }
  function octagono(px, e) { // Stop with Message
    const { x, y, w, h } = e, c = 11;
    const fila = (yy, col, sombra) => {
      for (let j = 0; j < h; j++) {
        const ins = Math.max(0, c - j, c - (h - 1 - j));
        if (sombra) { px.rect(x + 2 + ins, yy + j, w - 2 * ins, 1, C.sombra); continue; }
        px.rect(x + ins, yy + j, w - 2 * ins, 1, col);
        px.dot(x + ins, yy + j, C.tinta); px.dot(x + w - 1 - ins, yy + j, C.tinta);
        if (j === 0 || j === h - 1) px.rect(x + ins, yy + j, w - 2 * ins, 1, C.tinta);
        else if (ins > 0) { // completa la diagonal
          const ant = Math.max(0, c - (j - 1), c - (h - j));
          if (ant !== ins) { px.rect(x + Math.min(ins, ant), yy + j, Math.abs(ant - ins) + 1, 1, C.tinta); px.rect(x + w - 1 - Math.max(ins, ant), yy + j, Math.abs(ant - ins) + 1, 1, C.tinta); }
        }
      }
    };
    fila(y + 2, null, true); fila(y, C.papel, false);
    ['STOP', 'WITH', 'MESSAGE'].forEach((s, i) => SL.t3(px, s, x + w / 2, y + h / 2 - 8 + i * 6, C.tinta, 'center'));
  }
  SL.M.d4_fp = {
    W: 690, H: 186,
    els(v) {
      const P = ['pid']; // solo en el modelo corregido
      return [
        { k: 'blk', id: 'time', org: 'orig', c: 'q', x: 10, y: 20, w: 50, h: 31, txt: 'TIME', sal: [''] },
        { k: 'w', p: [[60, 36], [81, 36]] },
        { k: 'blk', id: 'ge1', org: 'orig', x: 82, y: 29, w: 20, h: 14, txt: '>= 1', ent: [''], sal: [''] },
        { k: 'w', p: [[102, 36], [112, 36], [112, 66], [123, 66]] },
        { k: 'port', id: 'in1', org: 'orig', x: 10, y: 71, w: 15, s: '1' },
        { k: 'txt', s: 'JOYSTICK SIGNALS (BOOLEAN)', x: 4, y: 81 },
        { k: 'w', p: [[25, 74], [123, 74]], bus: true, et: '[1X4]', etp: [92, 67] },
        { k: 'blk', id: 'prod', org: 'orig', x: 124, y: 62, w: 16, h: 16, txt: 'X', ent: ['', ''], sal: [''] },
        { k: 'w', p: [[140, 70], [177, 70]], bus: true, et: '[1X4]', etp: [146, 63] },
        { k: 'bus', id: 'dmx', org: 'orig', x: 178, y: 12, w: 3, h: 120 },
        ...[26, 57, 88, 119].map(y => ({ k: 'w', p: [[181, y], [252, y]], et: '[1X1]', etp: [186, y - 7] })),
        { k: 'blk', id: 'fpl', org: 'orig', x: 253, y: 10, w: 120, h: 156,
          ent: ['ARM', 'TAKEOFF_LAND_FLAG', 'EMERGENCY_STOP', 'JOYSTICK_ISSUE', 'COMMUNICATION_ISSUE'], sal: ['FLIGHT_STATE', 'STOP_MS'] },
        { k: 'fn', fn: px => mfunIcono(px, 337, 90) },
        { k: 'txt', s: 'FLIGHT_PLAN', x: 340, y: 99, al: 'center' },
        { k: 'port', id: 'in2', org: 'orig', x: 205, y: 147, w: 15, s: '2' },
        { k: 'txt', s: 'COMMUNICATION ISSUE', x: 212, y: 158, al: 'center' },
        { k: 'w', p: [[220, 150], [252, 150]] },
        // Flight_State: a la salida y al == 3
        { k: 'w', p: [[373, 49], [391, 49], [391, 41], [426, 41]] },
        { k: 'pto', x: 391, y: 49 },
        { k: 'port', id: 'out1', org: 'orig', x: 427, y: 38, w: 15, s: '1' },
        { k: 'txt', s: 'FLIGHT_STATE', x: 434, y: 48, al: 'center' },
        { k: 'w', p: [[391, 49], [391, 62]] },
        { k: 'blk', id: 'eq3', org: 'orig', x: 382, y: 63, w: 18, h: 15, txt: '== 3' },
        { k: 'w', p: [[391, 78], [391, 98], [463, 98]] },
        { k: 'w', p: [[373, 127], [440, 127], [440, 106], [463, 106]] },
        { k: 'fn', id: 'or', org: 'orig', x: 464, y: 94, w: 19, h: 16, fn: compuertaOR },
        // original: OR -> Delay directo; corregido: OR -> AND (Stop Allowed) -> Delay
        { k: 'w', v: ['orig'], p: [[483, 102], [500, 102], [500, 106], [519, 106]] },
        { k: 'w', v: P, p: [[483, 102], [494, 102]] },
        { k: 'blk', id: 'and', org: 'nuevo', v: P, x: 495, y: 98, w: 16, h: 16, txt: 'AND', ent: ['', ''], sal: [''] },
        { k: 'w', v: P, p: [[511, 106], [519, 106]] },
        { k: 'tag', id: 'f_sa', org: 'nuevo', v: P, x: 420, y: 136, w: 60, h: 9, dir: 'der', n: 'STOP_ALLOWED' },
        { k: 'w', v: P, p: [[480, 140], [488, 140], [488, 110], [494, 110]] },
        { k: 'fn', id: 'dly', org: 'orig', x: 520, y: 98, w: 22, h: 16, fn: retardo },
        { k: 'w', p: [[542, 106], [569, 106]] },
        { k: 'fn', id: 'stop', org: 'orig', x: 570, y: 86, w: 42, h: 40, fn: octagono },
        { k: 'txt', s: '"MISSION PLAN ENDED, STOPPING MISSION CONTROL!"', x: 498, y: 131 },
        // nota de la correccion (texto de modificar_flight_plan)
        Object.assign(blanco(470, 150, 216, 33, P), { id: 'nota', org: 'nuevo', x: 470, y: 150, w: 216, h: 33 }),
        { k: 'nota', v: P, x: 473, y: 152, lin: [
          'CORRECCION (2 DRONES): EL MODELO DE TIERRA YA NO SE',
          'DETIENE 3 S DESPUES DE LAND. STOP ALLOWED (MISSION',
          'END CHECK) = LOS DOS DRONES EN EL SUELO >= 3 S (O 60',
          'S SEGUIDOS SIN RASTREO). DESPUES SIGUE EL DELAY',
          'ORIGINAL DE 3 S Y EL STOP WITH MESSAGE.'] },
      ];
    },
  };

  // ================================================================== vistas y utilidades
  const RUTA = ['QD2_MISSIONCTRL_DUAL_PID', 'MISSION CONTROL QDRONE POSITION CONTROL'];
  const VA0 = SL.vista1(0, 0), VA1 = SL.vista1(122, 0), VA2 = SL.vista1(520, 0), VA3 = SL.vista1(686, 0);
  const VL = SL.vista1(0, 0), VR = SL.vista1(306, 0);
  const MAPA = SL.vista1(0, 200); // la misma vista del mapa que usa 25_2 en su paso 2
  const ENT = 0.3, DUR = 2.6;     // entrar(): arranca en 0.3 s y dura 2.6 s
  const fEnt = st => clamp((st - ENT) / DUR, 0, 1);
  const P = (m, pts) => pts.map(([x, y]) => [m.X(x), m.Y(y)]);
  const ga = st => clamp(st / 0.6, 0, 1);
  // paquete de 16 doubles del dron 2 (orden del Mux QDrone 2)
  const GRUPOS = [
    { i: 0, n: 4, s: 'TRIGGERS (4)', c: COL.ambar },
    { i: 4, n: 1, s: 'TRK', c: COL.teal },
    { i: 5, n: 6, s: 'POSE (6)', c: COL.azul },
    { i: 11, n: 4, s: 'DESIRED (4)', c: COL.verde },
    { i: 15, n: 1, s: 'T', c: COL.morado },
  ];
  function paquete(px, x, y, f) { // f 0..1: cuantas casillas ya llegaron
    px.rect(x, y, 368, 35, COL.negro); px.box(x, y, 368, 35, COL.teal);
    SL.t3(px, 'MUX QDRONE 2 = 16 DOUBLES > GOTO QDRONE2_DATA_IN > RAIZ > :18002', x + 184, y + 3, COL.teal, 'center');
    GRUPOS.forEach(g => {
      for (let k = 0; k < g.n; k++) {
        const i = g.i + k, cx = x + 16 + i * 21, on = f * 16 > i;
        px.rect(cx, y + 11, 19, 10, on ? g.c : COL.panel); px.box(cx, y + 11, 19, 10, on ? COL.tinta : COL.linea);
        SL.t3(px, String(i + 1), cx + 10, y + 14, on ? COL.negro : COL.grisO, 'center');
      }
      SL.t3(px, g.s, x + 16 + (g.i + g.n / 2) * 21 - 1, y + 25, g.c, 'center');
    });
  }
  const ESTADOS = [
    { n: 0, s: '0 IDLE', c: 'ARM=1 Y SIN E-STOP > 1' },
    { n: 1, s: '1 ARMED', c: 'ARM=1 + TAKEOFF=1 > 2' },
    { n: 2, s: '2 TAKEOFF', c: 'TAKEOFF/LAND = 0 > 3' },
    { n: 3, s: '3 LAND', c: 'ARM=0 O COMM ISSUE > 9' },
    { n: 9, s: '9 MS STOP', c: 'STOP_MS = 1 (PARO)' },
  ];
  function maquina(px, x, y, act) {
    px.rect(x, y, 248, 172, COL.negro); px.box(x, y, 248, 172, COL.amarillo);
    px.text('FLIGHT_PLAN: ESTADOS', x + 6, y + 6, COL.amarillo);
    SL.t3(px, 'SWITCH STATE ... FLIGHT_STATE = STATE', x + 6, y + 17, COL.gris);
    ESTADOS.forEach((e, i) => {
      const yy = y + 28 + i * 28, on = e.n === act;
      px.rect(x + 6, yy, 76, 14, on ? (e.n === 9 ? COL.rojo : COL.amarillo) : COL.panel); px.box(x + 6, yy, 76, 14, on ? COL.tinta : COL.linea);
      px.text(e.s, x + 10, yy + 4, on ? COL.negro : COL.tinta);
      SL.t3(px, e.c, x + 90, yy + 5, on ? COL.amarillo : COL.gris);
      if (i < 3) { px.rect(x + 44, yy + 15, 1, 11, COL.gris); SL.flechaPunta(px, x + 44, yy + 25, 'd', COL.gris); }
    });
  }

  // ================================================================== diapositiva 1: areas 7 y 8
  DECK.add({
    seccion: 'Simulink',
    titulo: 'Áreas 7 y 8: copias para el dron 2',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Área <b>7</b>: el dron 2 toma los elementos <b>[8:14]</b> de OptiTrack y pasa por una <b>copia</b> de Measurement Conditioning con su propio <code>bias_d2</code>.',
      [2, 'El <b>Mux QDrone 2</b> arma el mismo paquete de <b>16 doubles</b> que el dron 1: triggers(4), isTracking, pose(6), deseada(4) y timestamp. Sale por <code>QDrone2_Data_In</code> al puerto :18002.'],
      [3, 'Área <b>8</b>: copias del aviso de comunicación (área 3) y del loopback (área 5), con Goto propios <code>_D2</code>.'],
      [4, '<b>Subsystem QDrone 2</b>: copia del Flight Plan ya corregido, alimentada con los disparos efectivos del dron 2.'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: zoom al área 7, debajo de las 6 originales',
      'Paso 1: OptiTrack > Measurement Conditioning del dron 2',
      'Paso 2: el paquete de 16 doubles del dron 2',
      'Paso 3: área 8: comunicación y loopback del dron 2',
      'Paso 4: el Flight Plan del dron 2 (doble clic: siguiente)',
    ],
    notas: '<p>Entramos al área 7, justo debajo de las seis del Equipo2. El área es nuestra, pero casi todo lo de adentro son copias: construir_modelos.m hace add_block del bloque original y le cambia lo mínimo. Por eso aquí los contornos azules son copias exactas, los naranjas copias con un parámetro cambiado y los verdes lo que no existía (los Goto/From, el Mux y el reloj).</p>' +
      '<p>En el área 2 el bloque de OptiTrack ahora entrega dos rigid bodies, 14 valores; un Selector [8:14] separa los 7 del dron 2 y los manda con un Goto local, Optitrack_Data_QDrone2. Aquí llegan a "Measurement Conditioning QDrone 2", que es la copia del bloque del Equipo2 con su propio bias de altura, QD2CFG.optitrack.bias_d2. También se copió el display amarillo isTracking.</p>' +
      '<p>El Mux QDrone 2 arma exactamente el mismo paquete que el dron 1: triggers (4), isTracking, pose medida (6), pose deseada (4) y el timestamp de un Time con reloj de pared. Los triggers son los disparos efectivos que calcula el OPERATOR SAFETY LAYER y la pose deseada sale del SETPOINT RATE LIMITER del dron 2, los dos en el área 9. Ese bus de 16 doubles va por el Goto global QDrone2_Data_In a la raíz, donde Communication QDrone 2 lo manda por el puerto 18002.</p>' +
      '<p>El área 8 repite para el dron 2 las áreas 3 y 5: el latch de Communication Issue (Product y Triggered Subsystem) con su display y su mensaje "No communication with QDrone 2", y el loopback Time menos Timestamp Received. A la derecha está Subsystem QDrone 2: es la copia del Flight Plan del dron 1, hecha después de corregirlo, así que ya trae la condición de paro de los dos drones. Su Flight_State sale por el Goto Fligth_Plan_D2 (así, con la errata del tag original Fligth_Plan). Entremos con doble clic.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, zoom = '100%';
      const s = (t * 0.45) % 1;
      if (paso === 0) {
        const A = { clave: 'mcMapa', v: 'pid', src: MAPA, id: 'a7' }, B = { clave: 'd4_78', v: 'pid', src: VA0 };
        const f = fEnt(st);
        m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
        if (st > ENT + DUR + 0.3) SL.globo(px, 14, 170, 'EL AREA 2, COPIADA\nPARA EL DRON 2', SL.ORG.nuevo.c);
      } else if (paso === 1) {
        m = SL.ver(px, SL.mundo('d4_78'), VA0);
        SL.marcar(px, 'd4_78', m, { solo: ['f_ot2', 'mc2', 'trk2'], a: ga(st), etiquetas: false });
        if (s < 0.4) SL.pulso(px, P(m, [[108, 76], [125, 76]]), s / 0.4, COL.teal);
        else {
          const q = (s - 0.45) / 0.55;
          SL.pulso(px, P(m, [[258, 76], [264, 76], [264, 36], [289, 36]]), q, COL.amarillo);
          SL.pulso(px, P(m, [[258, 65], [278, 65], [278, 81], [384, 81]]), q, COL.teal);
          SL.pulso(px, P(m, [[258, 87], [270, 87], [270, 157], [290, 157]]), q, COL.teal);
        }
        if (st > 0.8) {
          SL.globo(px, 8, 106, 'OPTITRACK [8:14]', SL.ORG.nuevo.c, m.X(40), m.Y(82));
          SL.globo(px, 156, 30, 'COPIA + BIAS_D2', SL.ORG.mod.c, m.X(192), m.Y(59));
        }
      } else if (paso === 2) {
        m = SL.panear(px, 'd4_78', 'pid', VA0, VA1, st / 1.6);
        if (st > 1.6) {
          SL.marcar(px, 'd4_78', m, { solo: ['f_tr2', 'f_de2', 'time2', 'mux2', 'g_d2in'], a: clamp((st - 1.6) / 0.5, 0, 1), etiquetas: false });
          const q = s;
          SL.pulso(px, P(m, [[405, 33], [418, 33]]), q, COL.ambar);
          SL.pulso(px, P(m, [[258, 76], [340, 76], [340, 59], [418, 59]]), q, COL.teal);
          SL.pulso(px, P(m, [[258, 65], [278, 65], [278, 81], [418, 81]]), q, COL.azul);
          SL.pulso(px, P(m, [[409, 104], [418, 104]]), q, COL.verde);
          SL.pulso(px, P(m, [[396, 125], [418, 125]]), q, COL.morado);
          SL.pulso(px, P(m, [[422, 81], [429, 81]]), (s + 0.5) % 1, COL.amarillo);
          paquete(px, 8, 168, clamp((st - 2.0) / 1.6, 0, 1));
        }
        if (st > 2.4) SL.globo(px, 318, 112, 'A LA RAIZ\n:18002', SL.ORG.nuevo.c, m.X(466), m.Y(87));
      } else if (paso === 3) {
        m = SL.panear(px, 'd4_78', 'pid', VA1, VA2, st / 1.8);
        if (st > 1.8) {
          SL.marcar(px, 'd4_78', m, { solo: ['f_ci2', 'prod2', 'trig2', 'ci2d', 'g_cs2', 'msg2', 'tlb2', 'sub2', 'f_ts2', 'g_lb2'], a: clamp((st - 1.8) / 0.5, 0, 1), etiquetas: false });
          SL.pulso(px, P(m, [[651, 36], [669, 36]]), s, COL.rojo);
          SL.pulso(px, P(m, [[690, 40], [690, 53], [705, 53]]), (s + 0.3) % 1, COL.rojo);
          SL.pulso(px, P(m, [[608, 124], [683, 124]]), s, COL.teal);
          SL.pulso(px, P(m, [[644, 153], [652, 153], [652, 133], [683, 133]]), s, COL.teal);
          SL.pulso(px, P(m, [[700, 129], [709, 129]]), (s + 0.5) % 1, COL.teal);
        }
        if (st > 2.3) {
          SL.globo(px, 8, 122, 'COPIA DEL AREA 3', SL.ORG.orig.c, m.X(586), m.Y(77));
          SL.globo(px, 238, 168, 'COPIA DEL AREA 5', SL.ORG.orig.c, m.X(692), m.Y(146));
        }
      } else {
        m = SL.panear(px, 'd4_78', 'pid', VA2, VA3, st / 1.6);
        if (st > 1.6) {
          SL.marcar(px, 'd4_78', m, { solo: ['f_trfp', 'f_csfp', 'g_fp2'], a: clamp((st - 1.6) / 0.5, 0, 1), etiquetas: false });
          SL.marcar(px, 'd4_78', m, { solo: ['fp2'], a: clamp((st - 1.6) / 0.5, 0, 1) });
          SL.pulso(px, P(m, [[927, 26], [935, 26]]), s, COL.ambar);
          SL.pulso(px, P(m, [[927, 45], [935, 45]]), s, COL.rojo);
          SL.pulso(px, P(m, [[1048, 35], [1056, 35], [1056, 80], [972, 80], [972, 67], [979, 67]]), (s + 0.4) % 1, COL.amarillo);
        }
        if (st > 2.2) {
          SL.globo(px, 130, 96, 'DISPAROS EFECTIVOS\nDEL DRON 2 (AREA 9)', SL.ORG.nuevo.c, m.X(890), m.Y(51));
          SL.globo(px, 250, 160, 'COPIA DEL FLIGHT\nPLAN CORREGIDO', SL.ORG.mod.c);
        }
      }
      SL.ventana(px, RUTA, { zoom, leyenda: paso >= 1 });
    },
  });

  // ================================================================== diapositiva 2: adentro del Flight Plan
  const RUTA_FP = [...RUTA, 'SUBSYSTEM QDRONE 2'];
  const RUTA_ORIG = ['QD2_MISSIONCTRL_NOJOYSTICK_2021A', 'MISSION CONTROL QDRONE POSITION CONTROL', 'SUBSYSTEM'];
  DECK.add({
    seccion: 'Simulink',
    titulo: 'Flight Plan: el paro espera a los 2 drones',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Por dentro es el <b>Flight Plan del Equipo2</b>: los switches por <b>(Time ≥ 1 s)</b> entran a la MATLAB Function <code>Flight_Plan</code>.',
      [2, 'Estados de tierra: <b>0</b> Idle, <b>1</b> Armed, <b>2</b> Takeoff, <b>3</b> Land, <b>9</b> MS Stop.'],
      [3, 'Antes: <b>Land (== 3) o Stop_MS</b> → Delay de 3 s → <b>STOP</b>. Con 2 drones, el aterrizaje del dron 1 apagaba el modelo y cortaba el enlace del dron 2.'],
      [4, 'Ahora un <b>AND</b> con <code>Stop_Allowed</code> (MISSION END CHECK): para solo con los <b>dos drones en el suelo</b> ≥ 3 s (o 60 s sin rastreo).'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: doble clic en Subsystem QDrone 2',
      'Paso 1: los disparos entran a la MATLAB Function',
      'Paso 2: la máquina de estados de tierra',
      'Paso 3: antes: Land + 3 s = fin del modelo',
      'Paso 4: ahora: AND con Stop Allowed',
    ],
    notas: '<p>Adentro de Subsystem QDrone 2 está lo mismo que en el Subsystem del dron 1, que es el Flight Plan del Equipo2: el vector de switches se multiplica por (Time ≥ 1 s), para ignorar el primer segundo, y se separa en Arm, Takeoff_Land_Flag, Emergency_Stop y Joystick_Issue. La quinta entrada es Communication Issue. En el dron 2 esos switches son los disparos efectivos que calcula el OPERATOR SAFETY LAYER (From Triggers_QDrone2).</p>' +
      '<p>La MATLAB Function Flight_Plan es una máquina de estados de tierra: 0 Idle, 1 Armed, 2 Takeoff, 3 Land y 9 MS Stop. Su Flight_State no se manda al dron; va al log, a la telemetría (en PID es el estado que ve la estación) y al paro.</p>' +
      '<p>El problema: en el original, Flight_State == 3 o Stop_MS pasaban por un OR a un Delay de 3000 pasos (3 s) y al bloque Stop with Message, que detiene todo el modelo de tierra. Con un solo dron está bien; con dos, en cuanto el dron 1 aterrizaba, el modelo se paraba y el dron 2 se quedaba sin enlace, aunque siguiera en el aire.</p>' +
      '<p>La corrección (modificar_flight_plan en construir_modelos.m) mete un AND entre el OR y el Delay. Su otra entrada es el From global Stop_Allowed, que sale del bloque MISSION END CHECK del área 9: vale 1 solo cuando los DOS drones terminaron (Flight_State 3 o 9) y están en el suelo, z &lt; 0.10 m durante 3 s seguidos, o llevan 60 s seguidos sin rastreo como respaldo. Un dron rastreado en el aire nunca permite el paro. El Delay original de 3 s y el Stop with Message siguen igual. Como el Subsystem del dron 2 se copió después de corregir el del dron 1, los dos traen el AND.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, zoom = '100%', ruta = RUTA_FP, nueva = 1, etiqueta = null, etiquetaC;
      const s = (t * 0.45) % 1;
      if (paso === 0) {
        const A = { clave: 'd4_78', v: 'pid', src: VA3, id: 'fp2' }, B = { clave: 'd4_fp', v: 'pid', src: VL };
        const f = fEnt(st);
        m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
        const tIn = ENT + DUR * 0.72;
        if (st < tIn) ruta = RUTA; else nueva = clamp((st - tIn) / 0.6, 0, 1);
        if (st > ENT + DUR + 0.3) SL.globo(px, 8, 140, 'LO MISMO QUE EL\nSUBSYSTEM DEL DRON 1', SL.ORG.orig.c);
      } else if (paso === 1) {
        m = SL.ver(px, SL.mundo('d4_fp', 'pid'), VL);
        SL.marcar(px, 'd4_fp', m, { solo: ['time', 'ge1', 'in1', 'prod', 'dmx', 'fpl', 'in2'], a: ga(st), etiquetas: false });
        SL.pulso(px, P(m, [[60, 36], [81, 36]]), s, COL.amarillo);
        SL.pulso(px, P(m, [[102, 36], [112, 36], [112, 66], [123, 66]]), s, COL.amarillo);
        SL.pulso(px, P(m, [[25, 74], [123, 74]]), s, COL.ambar);
        SL.pulso(px, P(m, [[140, 70], [177, 70]]), s, COL.ambar);
        [26, 57, 88, 119].forEach((y, i) => SL.pulso(px, P(m, [[181, y], [252, y]]), (s + 0.1 * i) % 1, COL.ambar));
        SL.pulso(px, P(m, [[220, 150], [252, 150]]), s, COL.rojo);
        if (st > 0.8) {
          SL.globo(px, 8, 116, 'X (TIME >= 1 S)', COL.amarillo, m.X(132), m.Y(78));
          SL.globo(px, 8, 150, 'ENTRADA 1 = DISPAROS\nEFECTIVOS DEL DRON 2', SL.ORG.nuevo.c);
        }
      } else if (paso === 2) {
        m = SL.ver(px, SL.mundo('d4_fp', 'pid'), VL);
        const seq = [0, 1, 2, 3, 9], act = seq[Math.floor(st / 1.2) % seq.length];
        maquina(px, 2, 26, act);
        SL.pulso(px, P(m, [[373, 49], [384, 49]]), s, COL.amarillo);
        SL.globo(px, 270, 188, 'FLIGHT_STATE = ' + act, COL.amarillo, m.X(373), m.Y(49));
      } else if (paso === 3) {
        // el Subsystem del Equipo2, sin la correccion
        m = SL.panear(px, 'd4_fp', 'orig', VL, VR, st / 1.4);
        ruta = RUTA_ORIG; etiqueta = 'ORIGINAL EQUIPO2'; etiquetaC = SL.ORG.orig.c;
        if (st > 1.4) SL.marcar(px, 'd4_fp', m, { v: 'orig', solo: ['eq3', 'or', 'dly', 'stop'], a: clamp((st - 1.4) / 0.4, 0, 1), etiquetas: false });
        if (st > 1.4 && st < 2.4) SL.pulso(px, P(m, [[373, 49], [391, 49], [391, 98], [463, 98]]), (st - 1.4) / 1.0, COL.amarillo);
        if (st >= 2.4 && st < 2.8) SL.pulso(px, P(m, [[483, 102], [500, 102], [500, 106], [519, 106]]), (st - 2.4) / 0.4, COL.amarillo);
        if (st > 1.4) {
          const falta = 3 - (st - 2.8);
          SL.globo(px, 196, 54, st < 2.8 ? 'DELAY = 3 S' : falta > 0 ? 'ESPERA ' + falta.toFixed(1) + ' S' : 'PASARON 3 S', COL.ambar, m.X(531), m.Y(98));
          if (st < 2.4) SL.globo(px, 30, 150 - 0, 'FLIGHT_STATE = 3 (LAND)', COL.amarillo, m.X(400), m.Y(98));
        }
        if (st >= 5.8) {
          if (st < 6.2) SL.pulso(px, P(m, [[542, 106], [569, 106]]), (st - 5.8) / 0.4, COL.amarillo);
          const r = m.R({ x: 570, y: 86, w: 42, h: 40 });
          if (Math.floor(t * 3) % 2 === 0 || st > 90) px.box(r.x - 2, r.y - 2, r.w + 4, r.h + 4, COL.rojo);
          SL.globo(px, 8, 156, 'SE DETIENE TODO EL MODELO:\nEL DRON 2 PIERDE EL ENLACE', COL.rojo, m.X(570), m.Y(126));
        }
      } else {
        // el corregido: aparece el AND con Stop Allowed
        const a = clamp(st / 0.8, 0, 1);
        SL.ver(px, SL.mundo('d4_fp', 'orig'), VR);
        m = SL.ver(px, SL.mundo('d4_fp', 'pid'), VR, SL.PAPEL, a);
        etiqueta = 'NUESTRO (DUAL)'; etiquetaC = SL.ORG.nuevo.c;
        if (st > 0.8) {
          SL.marcar(px, 'd4_fp', m, { solo: ['and', 'f_sa'], a: clamp((st - 0.8) / 0.4, 0, 1) });
          SL.marcar(px, 'd4_fp', m, { solo: ['nota'], a: clamp((st - 0.8) / 0.4, 0, 1), etiquetas: false });
        }
        if (st > 1.2 && st < 2.2) SL.pulso(px, P(m, [[373, 49], [391, 49], [391, 98], [463, 98]]), (st - 1.2) / 1.0, COL.amarillo);
        if (st >= 2.2 && st < 2.5) SL.pulso(px, P(m, [[483, 102], [494, 102]]), (st - 2.2) / 0.3, COL.amarillo);
        if (st >= 2.5 && st < 4.4) { const [x, y] = [m.X(494), m.Y(102)]; if (Math.floor(t * 4) % 2 === 0 || st > 90) SL.pulso(px, [[x, y], [x, y]], 0, COL.amarillo); }
        if (st >= 3.4 && st < 4.4) SL.pulso(px, P(m, [[466, 140], [480, 140], [488, 140], [488, 110], [494, 110]]), (st - 3.4) / 1.0, COL.verde);
        if (st >= 4.4 && st < 4.8) SL.pulso(px, P(m, [[511, 106], [519, 106]]), (st - 4.4) / 0.4, COL.amarillo);
        if (st > 1.2) SL.globo(px, 4, 146, 'STOP_ALLOWED\n(AREA 9) = 1\nSOLO CON LOS\n2 EN EL SUELO', SL.ORG.nuevo.c, m.X(419), m.Y(140));
        if (st > 2.5 && st < 4.4) SL.globo(px, 174, 30, 'LAND SOLO YA NO\nBASTA: ESPERA', COL.amarillo, m.X(500), m.Y(98));
        if (st >= 4.4) SL.globo(px, 174, 30, 'LOS 2 EN EL SUELO:\nDELAY 3 S Y STOP', COL.verde, m.X(531), m.Y(98));
      }
      SL.ventana(px, ruta, { zoom, nueva, leyenda: paso >= 1, etiqueta, etiquetaC });
    },
  });
})();
