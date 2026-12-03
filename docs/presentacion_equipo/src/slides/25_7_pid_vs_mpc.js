// 25 Simulink · 7) PID contra MPC en el modelo de tierra: QD2_MissionCtrl_Dual_PID vs QD2_MissionCtrl_Dual_MPC.
// Mundos 'm7_a9' (parte derecha del area 9; capturas dual_pid_mission_control.png / dual_mpc_mission_control.png)
// y 'm7_com' (Communication QDrone 1; capturas dual_pid_communication_qdrone2.png / dual_mpc_communication_qdrone2.png).
// Versiones de cada mundo: 'pid', 'mpc', 'crack' (mpc con MPC Mode en PID Backup) y 'comun' (solo lo que esta en las
// dos; sirve para el "morph"). e.mo = 'pid' | 'mpc' marca lo que solo existe en una version.
// Fuente: simulink_qdrone2/construir_modelos.m (area9, area9_enlace, comm_mpc, def STACKING INFO / MPC LINK CHECK),
// docs/ARQUITECTURA.md §3.2 y docs/ESTANDAR_29NOV.md (modo crackhead).
(() => {
  const C = SL.C, P = SL.PAPEL;
  const M_ = ['mpc', 'crack'];          // elementos que solo existen en la tierra MPC
  const CPID = SL.ORG.mod.c, CMPC = SL.ORG.nuevo.c;

  // ---------------------------------------------------------------- utilidades locales
  // dibuja otro mundo encima con transparencia (sin pintar el papel de blanco)
  function sobre(px, cv, src, a) {
    if (a <= 0) return;
    const ctx = px.ctx; ctx.save(); ctx.beginPath(); ctx.rect(P.x, P.y, P.w, P.h); ctx.clip();
    ctx.globalAlpha = clamp(a, 0, 1); ctx.imageSmoothingEnabled = false;
    ctx.drawImage(cv, src.x, src.y, src.w, src.h, P.x, P.y, P.w, P.h);
    ctx.restore();
  }
  // morph vA -> vB: primero se desvanece lo que solo esta en vA, luego aparece lo que solo esta en vB
  function morph(px, clave, src, vA, vB, f) {
    if (f <= 0) return SL.ver(px, SL.mundo(clave, vA), src);
    if (f >= 1) return SL.ver(px, SL.mundo(clave, vB), src);
    if (f < 0.5) { const m = SL.ver(px, SL.mundo(clave, vA), src); sobre(px, SL.mundo(clave, 'comun'), src, f / 0.5); return m; }
    const m = SL.ver(px, SL.mundo(clave, 'comun'), src); sobre(px, SL.mundo(clave, vB), src, (f - 0.5) / 0.5); return m;
  }
  // contorno con color y banderita propios
  function marco(px, r, c, a, txt) {
    if (a <= 0) return;
    const ctx = px.ctx, ga = ctx.globalAlpha; ctx.globalAlpha = ga * clamp(a, 0, 1);
    const x = Math.round(r.x) - 3, y = Math.round(r.y) - 3, w = Math.round(r.w) + 6, h = Math.round(r.h) + 6;
    px.rect(x, y, w, 2, c); px.rect(x, y + h - 2, w, 2, c); px.rect(x, y, 2, h, c); px.rect(x + w - 2, y, 2, h, c);
    if (txt) { px.rect(x, y - 7, SL.t3w(txt) + 4, 7, c); SL.t3(px, txt, x + 2, y - 6, '#fff'); }
    ctx.globalAlpha = ga;
  }
  // contornos de lo que solo existe en una version (cual = 'pid' | 'mpc')
  function marcarMo(px, clave, m, v, cual, a, conEt = true) {
    SL.M[clave].els(v).forEach(e => {
      if (e.mo !== cual) return; const r = SL.caja(e); if (!r) return;
      marco(px, m.R(r), cual === 'pid' ? CPID : CMPC, a, conEt && e.lbl ? (cual === 'pid' ? 'SOLO PID' : 'SOLO MPC') : null);
    });
  }
  // contornos de origen (Equipo2 / modificado / nuevo); banderita solo en los que tienen lbl
  function marcarOrg(px, clave, m, v, a, orgs, conEt = true) {
    SL.M[clave].els(v).forEach(e => {
      if (!e.org || (e.v && !e.v.includes(v)) || (orgs && !orgs.includes(e.org))) return;
      const r = SL.caja(e); if (r) SL.contorno(px, m.R(r), e.org, a, conEt && !!e.lbl);
    });
  }
  function leyendaV(px) { // leyenda de versiones en la barra de estado
    let x = 100;
    px.rect(x, 209, 5, 5, CPID); x += 8; x += SL.t3(px, 'SOLO PID', x, 209, '#333') + 8;
    px.rect(x, 209, 5, 5, CMPC); x += 8; SL.t3(px, 'SOLO MPC', x, 209, '#333');
  }
  const Pm = (m, pts) => pts.map(([x, y]) => [m.X(x), m.Y(y)]);
  const W_ = (p, o = {}) => Object.assign({ k: 'w', p }, o);
  const T_ = (x, y, w, dir, o = {}) => Object.assign({ k: 'tag', x, y, w, h: 5, dir }, o);

  // ================================================================ mundo 'm7_a9': area 9, parte derecha
  SL.M.m7_a9 = {
    W: 540, H: 372,
    els(v) {
      const mpc = v === 'mpc' || v === 'crack';
      return [
        { k: 'area', x: -30, y: 2, w: 567, h: 400 },
        // ---- fila superior: MISSION SUPERVISOR -> (SEPARATION GUARD | directo) -> SETPOINT RATE LIMITER
        { k: 'cte', x: 26, y: 24, w: 18, h: 9 }, W_([[44, 28], [52, 28], [52, 30], [66, 30]]),
        W_([[0, 47], [66, 47]], { bus: true }), W_([[0, 63], [66, 63]], { bus: true }), W_([[0, 79], [66, 79]], { bus: true }),
        T_(22, 94, 40, 'der'), W_([[62, 96], [66, 96]], { bus: true }),
        { k: 'cte', id: 'ona', mo: 'pid', v: ['pid'], x: 36, y: 109, w: 26, h: 9, lbl: true },
        { k: 'txt', s: 'ONBOARD STATUS', x: 4, y: 122, v: ['pid'] }, { k: 'txt', s: 'N/A (PID)', x: 4, y: 128, v: ['pid'] },
        W_([[62, 113], [66, 113]], { v: ['pid'] }),
        { k: 'tag', id: 'fon', mo: 'mpc', v: M_, x: -2, y: 110, w: 66, h: 7, dir: 'der', n: 'ONBOARD STATUS', lbl: true },
        W_([[64, 113], [66, 113]], { v: M_, bus: true }),
        { k: 'blk', id: 'sup', org: 'nuevo', x: 67, y: 18, w: 124, h: 106,
          ent: ['TIME (S)', 'POSE QDRONE 1 [4]', 'POSE QDRONE 2 [4]', 'ISTRACKING [2]', 'PYTHON CMD [32]', 'ONBOARD STATUS [4]'], pe: [12, 29, 45, 61, 78, 95],
          sal: ['SETPOINT QDRONE 1 [4]', 'SETPOINT QDRONE 2 [4]', 'GUARD CONTEXT [7]', 'MISSION INFO [40]', 'MISSION STATE', 'CMD QD1 [3]', 'CMD QD2 [3]'], ps: [9, 22, 38, 52, 66, 81, 95] },
        W_([[191, 70], [205, 70]], { bus: true }), T_(206, 68, 24, 'izq'),
        W_([[191, 84], [205, 84]]), { k: 'disp', x: 206, y: 80, w: 26, h: 8, c: 'amarillo', n: 'MISSION STATE' },
        W_([[191, 99], [195, 99], [195, 244], [205, 244]], { bus: true }),
        W_([[191, 113], [198, 113], [198, 262], [205, 262]], { bus: true }),
        // PID: SEPARATION GUARD (con las poses que suben por arriba)
        { k: 'pto', x: 8, y: 47, v: ['pid'] }, W_([[8, 47], [8, 8], [226, 8], [226, 22], [250, 22]], { bus: true, v: ['pid'] }),
        { k: 'pto', x: 14, y: 63, v: ['pid'] }, W_([[14, 63], [14, 12], [222, 12], [222, 36], [250, 36]], { bus: true, v: ['pid'] }),
        W_([[191, 27], [244, 27], [244, 50], [250, 50]], { bus: true, v: ['pid'] }),
        W_([[191, 40], [239, 40], [239, 65], [250, 65]], { bus: true, v: ['pid'] }),
        W_([[191, 56], [234, 56], [234, 79], [250, 79]], { bus: true, v: ['pid'] }),
        { k: 'blk', id: 'guard', org: 'nuevo', mo: 'pid', v: ['pid'], lbl: true, x: 252, y: 17, w: 84, h: 68,
          ent: ['POSE QD1 [4]', 'POSE QD2 [4]', 'SP QD1 [4]', 'SP QD2 [4]', 'GUARD CONTEXT [7]'], pe: [5, 19, 33, 48, 62],
          sal: ['SAFE SP QD1 [4]', 'SAFE SP QD2 [4]', 'GUARD ACTIVE'], ps: [12, 26, 55] },
        W_([[336, 29], [340, 29], [340, 24], [375, 24]], { bus: true, v: ['pid'] }),
        W_([[336, 43], [346, 43], [346, 75], [375, 75]], { bus: true, v: ['pid'] }),
        W_([[336, 72], [339, 72], [339, 112], [343, 112]], { v: ['pid'] }), { k: 'pto', x: 339, y: 100, v: ['pid'] },
        W_([[339, 100], [343, 100]], { v: ['pid'] }), T_(344, 98, 28, 'izq', { id: 'gga', mo: 'pid', v: ['pid'] }),
        { k: 'disp', id: 'dga', mo: 'pid', v: ['pid'], x: 344, y: 108, w: 26, h: 9, c: 'amarillo', n: 'GUARD ACTIVE' },
        // MPC: la consigna va directo al limitador y Guard Context termina en un Terminator
        W_([[191, 27], [300, 27], [300, 24], [375, 24]], { bus: true, v: M_ }),
        W_([[191, 40], [304, 40], [304, 75], [375, 75]], { bus: true, v: M_ }),
        W_([[191, 56], [196, 56]], { bus: true, v: M_ }), { k: 'cte', id: 'term', mo: 'mpc', v: M_, x: 197, y: 53, w: 5, h: 6 },
        // limitadores (en las dos)
        { k: 'cte', x: 358, y: 12, w: 14, h: 8 }, W_([[372, 16], [375, 16]]),
        T_(350, 34, 22, 'der'), W_([[372, 36], [375, 36]]), T_(350, 42, 22, 'der'), W_([[372, 44], [375, 44]], { bus: true }),
        { k: 'blk', id: 'rl1', org: 'nuevo', x: 376, y: 11, w: 80, h: 38, ent: ['TIME (S)', 'SETPOINT [4]', 'TRIGGERS [4]', 'MISSION INFO [40]'], pe: [5, 13, 25, 33],
          sal: ['DESIRED POSE [4]'], ps: [19], n: 'SETPOINT RATE LIMITER QDRONE 1' },
        W_([[456, 30], [461, 30]], { bus: true }), T_(462, 28, 24, 'izq'),
        { k: 'cte', x: 358, y: 63, w: 14, h: 8 }, W_([[372, 67], [375, 67]]),
        T_(350, 85, 22, 'der'), W_([[372, 87], [375, 87]]), T_(350, 93, 22, 'der'), W_([[372, 95], [375, 95]], { bus: true }),
        { k: 'blk', id: 'rl2', org: 'nuevo', x: 376, y: 62, w: 80, h: 38, ent: ['TIME (S)', 'SETPOINT [4]', 'TRIGGERS [4]', 'MISSION INFO [40]'], pe: [5, 13, 25, 33],
          sal: ['DESIRED POSE [4]'], ps: [19], n: 'SETPOINT RATE LIMITER QDRONE 2' },
        W_([[456, 81], [461, 81]], { bus: true }), T_(462, 79, 24, 'izq'),
        // MPC: STACKING INFO, switch MPC Mode, Gotos MPC Extra, dz y No Guard (MPC)
        ...[115, 127, 139, 151].map((y, i) => T_(226, y - 2, 50, 'der', { v: M_, mo: 'mpc', id: 'fst' + i })),
        ...[115, 127, 139, 151].map(y => W_([[276, y], [281, y]], { v: M_, bus: true })),
        { k: 'blk', id: 'stk', org: 'nuevo', mo: 'mpc', v: M_, lbl: true, x: 282, y: 108, w: 100, h: 64,
          ent: ['POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]', 'VELOCITY QDRONE 1 [3]', 'VELOCITY QDRONE 2 [3]', 'MPC MODE'], pe: [7, 19, 31, 43, 55],
          sal: ['MPC EXTRA QDRONE 1 [8]', 'MPC EXTRA QDRONE 2 [8]', 'DZ (M)'], ps: [13, 37, 55] },
        { k: 'cte', id: 'cpb', v: M_, x: 246, y: 168, w: 10, h: 6 }, { k: 'txt', s: 'PID BACKUP', x: 243, y: 169, al: 'right', v: M_ },
        { k: 'cte', id: 'cmp', v: M_, x: 246, y: 181, w: 10, h: 6 }, { k: 'txt', s: 'MPC', x: 243, y: 182, al: 'right', v: M_ },
        W_([[256, 171], [258, 171], [258, 175], [261, 175]], { v: M_ }), W_([[256, 184], [258, 184], [258, 179], [261, 179]], { v: M_ }),
        { k: 'sw', id: 'mode', mo: 'mpc', v: M_, x: 262, y: 172, c: 'naranja', on: v === 'mpc' },
        W_([[273, 177], [277, 177], [277, 163], [281, 163]], { v: M_ }),
        W_([[382, 121], [389, 121]], { v: M_, bus: true }), { k: 'tag', id: 'gx1', mo: 'mpc', v: M_, x: 390, y: 118, w: 66, h: 7, dir: 'izq', n: 'QD1 MPC EXTRA' },
        W_([[382, 145], [389, 145]], { v: M_, bus: true }), { k: 'tag', id: 'gx2', mo: 'mpc', v: M_, x: 390, y: 142, w: 66, h: 7, dir: 'izq', n: 'QD2 MPC EXTRA' },
        W_([[382, 163], [389, 163]], { v: M_ }), { k: 'disp', id: 'dz', mo: 'mpc', v: M_, x: 390, y: 159, w: 28, h: 9, c: 'amarillo', n: 'DZ (M)' },
        { k: 'cte', id: 'nog', mo: 'mpc', v: M_, x: 444, y: 159, w: 10, h: 7, s: '' }, { k: 'txt', s: 'NO GUARD (MPC)', x: 449, y: 168, al: 'center', v: M_ },
        W_([[454, 162], [459, 162]], { v: M_ }), T_(460, 160, 28, 'izq', { v: M_ }),
        // ---- fila media: OPERATOR SAFETY LAYER (igual en las dos), MPC LINK CHECK (solo MPC), OPERATOR COMMAND MERGE
        { k: 'cte', x: 168, y: 204, w: 16, h: 8 }, W_([[184, 208], [205, 208]]),
        T_(128, 224, 50, 'der'), W_([[178, 226], [205, 226]], { bus: true }),
        { k: 'txt', s: 'COMMAND SOURCE', x: 194, y: 264, al: 'right' },
        { k: 'cte', x: 172, y: 268, w: 10, h: 6 }, { k: 'txt', s: 'MANUAL (EQUIPO2)', x: 169, y: 269, al: 'right' },
        { k: 'cte', x: 172, y: 285, w: 10, h: 6 }, { k: 'txt', s: 'MISSION (2 QDRONES)', x: 169, y: 286, al: 'right' },
        W_([[182, 271], [184, 271], [184, 278], [185, 278]]), W_([[182, 288], [184, 288], [184, 282], [185, 282]]),
        { k: 'sw', x: 186, y: 275, c: 'naranja', on: true }, W_([[197, 280], [205, 280]]),
        T_(124, 292, 40, 'der'), T_(124, 300, 40, 'der'), W_([[164, 294], [169, 294]]), W_([[164, 302], [169, 302]]),
        { k: 'bus', x: 170, y: 290, w: 2, h: 16 }, W_([[172, 298], [179, 298]], { bus: true }),
        { k: 'op', x: 180, y: 291, w: 12, h: 14, s: '1\nZ' }, W_([[192, 298], [205, 298]], { bus: true }),
        ...[316, 334, 350].map(y => T_(140, y - 2, 60, 'der')), ...[316, 334, 350].map(y => W_([[200, y], [205, y]], { bus: true })),
        { k: 'blk', id: 'osl', org: 'nuevo', x: 206, y: 200, w: 100, h: 156,
          ent: ['TIME (S)', 'SWITCHES [4]', 'CMD QD1 [3]', 'CMD QD2 [3]', 'SOURCE (0,1)', 'FLIGHT STATE [2]', 'POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]', 'MISSION INFO [40]'],
          pe: [8, 26, 44, 62, 80, 98, 116, 134, 150],
          sal: ['TRIGGERS QD1 [4]', 'TRIGGERS QD2 [4]', 'SOURCE EFFECTIVE', 'OPERATOR REQUEST [2]'], ps: [17, 53, 89, 125], n: 'OPERATOR SAFETY LAYER' },
        W_([[306, 217], [313, 217]], { bus: true }), T_(314, 215, 32, 'izq'),
        W_([[306, 253], [313, 253]], { bus: true }), T_(314, 251, 32, 'izq'),
        W_([[306, 289], [313, 289]]), T_(314, 287, 32, 'izq'),
        W_([[306, 325], [312, 325]], { bus: true }), { k: 'op', x: 313, y: 318, w: 12, h: 14, s: '1\nZ' },
        W_([[325, 325], [330, 325], [330, 333], [379, 333]], { bus: true }),
        { k: 'pto', x: 309, y: 325 }, W_([[309, 325], [309, 343], [313, 343]], { bus: true }), T_(314, 341, 32, 'izq'),
        T_(340, 315, 36, 'der'), W_([[376, 317], [379, 317]], { bus: true }),
        { k: 'blk', id: 'merge', org: 'nuevo', x: 380, y: 306, w: 90, h: 36, ent: ['PYTHON CMD [32]', 'OPERATOR REQUEST [2]'], pe: [11, 27],
          sal: ['MERGED CMD [32]'], ps: [18] },
        W_([[470, 324], [477, 324]], { bus: true }), T_(478, 322, 30, 'izq'),
        // MPC LINK CHECK (solo MPC)
        { k: 'cte', v: M_, x: 374, y: 202, w: 14, h: 8 }, W_([[388, 206], [391, 206]], { v: M_ }),
        ...[218, 230, 242, 254, 266, 278].map((y, i) => T_(352, y - 2, 36, 'der', { v: M_, id: 'flc' + i })),
        ...[218, 230, 242, 254, 266, 278].map((y, i) => W_([[388, y], [391, y]], { v: M_, bus: i < 2 })),
        { k: 'blk', id: 'lc', org: 'nuevo', mo: 'mpc', v: M_, lbl: true, x: 392, y: 200, w: 80, h: 86,
          ent: ['TIME (S)', 'TELEMETRY QD1 [8]', 'TELEMETRY QD2 [8]', 'LOOPBACK QD1 (S)', 'LOOPBACK QD2 (S)', 'COMM STATUS QD1', 'COMM STATUS QD2'], pe: [6, 18, 30, 42, 54, 66, 78],
          sal: ['ONBOARD STATUS [4]'], ps: [48] },
        W_([[472, 248], [477, 248]], { v: M_, bus: true }), { k: 'op', v: M_, x: 478, y: 241, w: 12, h: 14, s: '1\nZ' },
        W_([[490, 248], [497, 248]], { v: M_, bus: true }), T_(498, 246, 30, 'izq', { v: M_, id: 'gon' }),
        { k: 'pto', x: 494, y: 248, v: M_ }, W_([[494, 248], [494, 258], [488, 258], [488, 269], [491, 269]], { v: M_, bus: true }),
        { k: 'disp', id: 'don', mo: 'mpc', v: M_, x: 492, y: 262, w: 30, h: 14, c: 'amarillo', n: 'ONBOARD STATUS' },
        { k: 'nota', id: 'nlc', v: M_, x: 352, y: 290, c: '#ee6a6a', ct: C.rojoT, lin: ['MPC LINK CHECK: [FSM1 FSM2 COD1 COD2]', 150, 140] },
      ];
    },
  };

  const VT = SL.vista1(104, 4), VB = SL.vista1(150, 186), VS = SL.vista1(0, 4);
  const R_PID = ['QD2_MISSIONCTRL_DUAL_PID', 'MISSION CONTROL QDRONE POSITION CONTROL'];
  const R_MPC = ['QD2_MISSIONCTRL_DUAL_MPC', 'MISSION CONTROL QDRONE POSITION CONTROL'];
  // rect de VT dentro de 'mcMapa' (captura x0.289 + 14): de ahi sale el zoom
  const A9 = { clave: 'mcMapa', v: 'pid', src: SL.vista1(0, 290), blk: { x: 164, y: 297, w: 179, h: 87 } };

  DECK.add({
    seccion: 'Simulink',
    titulo: 'PID contra MPC: el área 9 cambia de piezas',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Las dos tierras salen del mismo original con <code>construir_modelos.m</code>. Casi todo lo que cambia está en el <b>área 9</b>.',
      [1, 'En MPC se quita el <b>SEPARATION GUARD</b> (Guard Active = 0) y entra <b>STACKING INFO</b>: se puede apilar con <b>Δz ≥ 0.8 m</b>.'],
      [3, 'El switch <b>MPC Mode</b> viaja en el índice 23. <b>Crackhead</b> = esta tierra con el switch en <b>PID Backup</b>.'],
      [4, '<b>MPC LINK CHECK</b> revisa la respuesta de cada dron: <b>alertas 9 y 10</b>.'],
      [5, 'Su <b>Onboard Status</b> sustituye a la constante 0 que el PID le da al supervisor.'],
    ],
    pasos: 5,
    leyendas: [
      'Paso 0: entramos al área 9 de la tierra PID',
      'Paso 1: PID → MPC: sale el guard, entra STACKING INFO',
      'Paso 2: STACKING INFO arma 8 doubles extra por dron',
      'Paso 3: el switch MPC Mode y el modo crackhead',
      'Paso 4: MPC LINK CHECK vigila la respuesta de cada dron',
      'Paso 5: el estado a bordo regresa al supervisor',
    ],
    notas: '<p>Las dos tierras, QD2_MissionCtrl_Dual_PID y QD2_MissionCtrl_Dual_MPC, las genera la misma función construir_tierra de construir_modelos.m a partir del modelo del Equipo2. Las áreas 1 a 8 quedan iguales; la diferencia grande está aquí, en el área 9 (Mission Supervision). Fuera de ella cambian Communication (la siguiente diapositiva) y, en el área 10, de dónde salen la FSM y la batería del Drone Status: en MPC vienen de la telemetría a bordo (QDrone1/2_Telemetry); en PID son el Flight State de tierra y NaN. Además, el MISSION SUPERVISOR y la ROLE &amp; HOME ASSIGNMENT reciben el parámetro version = 1 en PID y 2 en MPC.</p>' +
      '<p>En PID, entre el supervisor y los SETPOINT RATE LIMITER está el SEPARATION GUARD: nunca uno encima del otro, con al menos d_min_h = 0.9 m de distancia horizontal entre poses, consignas y caminos. En MPC ese bloque no existe: la consigna del supervisor va directo al limitador, el Guard Context termina en un Terminator y una constante "No Guard (MPC)" = 0 alimenta el Goto Guard Active. A cambio entra STACKING INFO, que toma la pose y la velocidad de los dos drones y le arma a cada uno 8 doubles: [x y z vx vy vz] del otro, mpc_mode y un 2 de etiqueta. Esos 8 salen por Gotos globales hacia Communication. También calcula dz = z1 - z2, que se ve en el display amarillo. Se permite apilar con Δz ≥ dz_min = 0.8 m.</p>' +
      '<p>El switch naranja MPC Mode copia el estilo del Command Enable original: arriba PID Backup (0), abajo MPC (1). Su valor viaja al dron en el índice 23. El modo crackhead del estándar del 29-nov (y el vuelo crackhead del 30-nov, vuelo_193036) es justo esta tierra MPC con el switch en PID Backup todo el vuelo: a bordo vuela el PID del Equipo2 (mpc_status = 4, el MPC solo calcula en sombra), pero en tierra corre la lógica que permite apilar. Desde el 29-nov el lanzador le quita el InitFcn al switch, lo deja en PID Backup antes del build y bloquea el doble clic.</p>' +
      '<p>Abajo, solo en MPC, el MPC LINK CHECK lee la respuesta de 8 doubles de cada dron (el loopback y el comm status) y entrega Onboard Status = [fsm1 fsm2 cod1 cod2] con un retardo de un paso. Alerta 9: un dron en vuelo con FSM a bordo 7, 8 o 9, o que pierde el enlace; el sano se aparta, regresa y aterriza. Alerta 10: la respuesta no trae y(8) = 2 o la FSM no está entre 1 y 9 por más de 0.5 s. Ese Onboard Status entra al supervisor por un From; en PID, en su lugar hay una constante [0 0 0 0] llamada "Onboard Status N/A (PID)".</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, ruta = R_MPC, zoom = '100%', et = 'AREA 9 · MPC', ley = 'v';
      const pul = (pts, s, c = COL.amarillo, n = 1) => SL.pulso(px, Pm(m, pts), s, c, n, 0.15);
      if (paso === 0) {
        ruta = R_PID; et = 'AREA 9 · PID'; ley = ['nuevo'];
        const B = { clave: 'm7_a9', v: 'pid', src: VT }, f = clamp((st - 0.3) / 2.6, 0, 1);
        m = SL.entrar(px, A9, B, f); zoom = SL.zoomTxt(A9, f);
        if (f >= 1) {
          SL.marcar(px, 'm7_a9', m, { v: 'pid', orgs: ['nuevo'], a: clamp((st - 3) / 0.5, 0, 1) * 0.8, etiquetas: false });
          const s = (t * 0.5) % 1;
          if (st > 3.3) {
            pul([[191, 27], [244, 27], [244, 50], [250, 50]], s, COL.teal);
            pul([[336, 29], [340, 29], [340, 24], [375, 24]], (s + 0.5) % 1, COL.teal);
            SL.globo(px, 100, 140, 'SEPARATION GUARD:\nNUNCA UNO ENCIMA\nDEL OTRO (>= 0.9 M)', CPID, m.X(294), m.Y(85));
            SL.globo(px, 250, 175, 'AREA 9: TODA NUESTRA', CMPC);
          }
        }
      } else if (paso === 1) {
        const f = clamp((st - 0.6) / 2, 0, 1);
        m = morph(px, 'm7_a9', VT, 'pid', 'mpc', f);
        if (f < 0.5) { ruta = R_PID; et = 'AREA 9 · PID'; }
        marcarMo(px, 'm7_a9', m, 'pid', 'pid', clamp(st / 0.4, 0, 1) * (1 - clamp((f - 0.2) / 0.3, 0, 1)));
        marcarMo(px, 'm7_a9', m, 'mpc', 'mpc', clamp((f - 0.6) / 0.3, 0, 1) * (1 - 0.5 * clamp((st - 4) / 0.5, 0, 1)));
        if (st > 3) {
          pul([[191, 27], [300, 27], [300, 24], [375, 24]], (t * 0.5) % 1, COL.teal);
          SL.globo(px, 4, 150, 'SIN GUARD:\nGUARD ACTIVE = 0', CPID);
        }
      } else if (paso === 2) {
        m = SL.ver(px, SL.mundo('m7_a9', 'mpc'), VT);
        SL.foco(px, m.R({ x: 222, y: 104, w: 240, h: 74 }), P, 0.5 * clamp(st / 0.5, 0, 1));
        const s = (t * 0.45) % 1;
        [115, 127, 139, 151].forEach((y, i) => pul([[250, y], [281, y]], (s + i * 0.08) % 1, COL.teal));
        pul([[382, 121], [456, 121]], (s + 0.5) % 1, COL.verde); pul([[382, 145], [456, 145]], (s + 0.6) % 1, COL.verde);
        if (st > 0.6) SL.globo(px, 92, 26, '8 POR DRON: [X Y Z VX VY VZ]\nDEL OTRO + MPC_MODE + 2', CMPC, m.X(320), m.Y(108));
        if (st > 1.4) SL.globo(px, 270, 96, 'A COMMUNICATION\n(16 + 8 = 24)', COL.amarillo, m.X(420), m.Y(118));
        if (st > 2.2) SL.globo(px, 214, 188, 'DZ = Z1 - Z2 (>= 0.8 M)', COL.amarillo, m.X(404), m.Y(170));
      } else if (paso === 3) {
        const crack = st > 2.2 && Math.floor((st - 2.2) / 2.5) % 2 === 0;
        m = SL.ver(px, SL.mundo('m7_a9', crack ? 'crack' : 'mpc'), VT);
        SL.foco(px, m.R({ x: 200, y: 106, w: 190, h: 84 }), P, 0.5 * clamp(st / 0.5, 0, 1));
        const s = (t * 0.5) % 1;
        pul([[273, 177], [277, 177], [277, 163], [281, 163]], s, crack ? COL.ambar : COL.verde);
        pul([[382, 121], [456, 121]], (s + 0.5) % 1, crack ? COL.ambar : COL.verde);
        SL.globo(px, 4, 100, 'MPC MODE -> INDICE 23\n0 = PID BACKUP, 1 = MPC', COL.amarillo, m.X(262), m.Y(177));
        if (st > 2.2) SL.globo(px, 4, 140, crack ? 'CRACKHEAD: ESTA TIERRA\nCON PID BACKUP' : 'MPC: EL MPC A BORDO\nMANDA', crack ? COL.ambar : CMPC, m.X(262), m.Y(175));
        et = crack ? 'MPC MODE = PID BACKUP' : 'MPC MODE = MPC';
        ley = null;
      } else if (paso === 4) {
        const f = ease.inout(st / 1.6);
        m = SL.ver(px, SL.mundo('m7_a9', 'mpc'), SL.mezcla(VT, VB, f));
        if (st > 1.6) {
          marcarMo(px, 'm7_a9', m, 'mpc', 'mpc', clamp((st - 1.6) / 0.4, 0, 1));
          const s = (t * 0.45) % 1;
          pul([[352, 218], [391, 218]], s, COL.teal); pul([[352, 230], [391, 230]], (s + 0.2) % 1, COL.teal);
          pul([[472, 248], [477, 248], [490, 248], [528, 248]], (s + 0.6) % 1, COL.verde);
        }
        if (st > 2.4) SL.globo(px, 4, 40, 'ALERTA 9: FALLA A BORDO\n(FSM 7/8/9 O SIN ENLACE)', COL.rojo, m.X(392), m.Y(236));
        if (st > 3.2) SL.globo(px, 4, 76, 'ALERTA 10: SIN Y(8) = 2\n(PROTOCOLO INCORRECTO)', COL.ambar, m.X(392), m.Y(246));
      } else {
        const f = ease.inout(st / 1.6);
        // despues del paneo, alterna PID <-> MPC (morph) sobre la entrada Onboard Status del supervisor
        const ciclo = Math.max(0, st - 2) % 5, g = st < 2 ? 1 : ciclo < 2 ? 1 : ciclo < 2.5 ? 1 - (ciclo - 2) / 0.5 : ciclo < 4.5 ? 0 : (ciclo - 4.5) / 0.5;
        if (st < 1.6) m = SL.ver(px, SL.mundo('m7_a9', 'mpc'), SL.mezcla(VB, VS, f));
        else m = morph(px, 'm7_a9', VS, 'pid', 'mpc', g);
        const esPid = st >= 1.6 && g < 0.5;
        if (esPid) { ruta = R_PID; et = 'AREA 9 · PID'; }
        if (st > 1.6) {
          marcarMo(px, 'm7_a9', m, esPid ? 'pid' : 'mpc', esPid ? 'pid' : 'mpc', Math.abs(g - 0.5) * 2, false);
          if (!esPid) pul([[0, 113], [66, 113]], (t * 0.6) % 1, COL.verde);
          SL.globo(px, 4, 150, esPid ? 'PID: CONSTANTE 0\n(N/A)' : 'MPC: VIENE DEL\nMPC LINK CHECK', esPid ? CPID : CMPC, m.X(30), m.Y(esPid ? 118 : 117));
          SL.globo(px, 4, 186, esPid ? 'SUPERVISOR: VERSION 1' : 'SUPERVISOR: VERSION 2', COL.amarillo, m.X(110), m.Y(124));
        }
      }
      SL.ventana(px, ruta, { zoom, etiqueta: et, etiquetaC: ruta === R_PID ? CPID : CMPC, leyenda: Array.isArray(ley) && paso === 0 && st > 3 ? ley : null });
      if (ley === 'v' && paso !== 2) leyendaV(px);
    },
  });

  // ================================================================ mundo 'm7_com': Communication QDrone 1
  SL.M.m7_com = {
    W: 384, H: 192,
    els(v) {
      const mpc = v === 'mpc' || v === 'crack';
      return [
        { k: 'port', id: 'in1', org: 'orig', x: 40, y: 31, w: 14, s: '1', n: 'DATA IN' },
        W_([[54, 34], [136, 34]], { bus: true, et: '[1X16]', etp: [62, 27], v: ['pid'] }),
        W_([[54, 34], [62, 34], [62, 28], [109, 28]], { bus: true, et: '[1X16]', etp: [70, 21], v: M_ }),
        { k: 'bus', id: 'mux', org: 'nuevo', mo: 'mpc', v: M_, x: 110, y: 22, w: 2, h: 24 },
        { k: 'tag', id: 'fx', org: 'nuevo', mo: 'mpc', v: M_, x: 44, y: 47, w: 62, h: 7, dir: 'der', n: 'QD1 MPC EXTRA' },
        W_([[106, 50], [107, 50], [107, 40], [109, 40]], { bus: true, v: M_ }), { k: 'txt', s: '[1X8]', x: 114, y: 42, v: M_ },
        W_([[112, 34], [136, 34]], { bus: true, et: '[1X24]', etp: [113, 27], v: M_ }),
        { k: 'cte', x: 82, y: 63, w: 6, h: 10 }, W_([[88, 68], [136, 68]]),
        { k: 'blk', id: 'marg', org: 'orig', c: 'q', x: 20, y: 72, w: 50, h: 44, txt: 'MODEL\nARGUMENT', sal: [''], ps: [28], n: '(-URI_HOST)' },
        W_([[70, 100], [136, 100]], { bus: true, et: '80', etp: [74, 94] }), { k: 'pto', x: 88, y: 100 },
        W_([[88, 100], [88, 140], [112, 140]], { bus: true, et: '80', etp: [100, 143] }),
        { k: 'blk', id: 'ss', org: mpc ? 'mod' : 'orig', lbl: true, c: 'q', x: 137, y: 17, w: 64, h: 100, txt: 'STREAM\nSERVER',
          ent: ['SND', 'EN', 'URI'], pe: [17, 51, 83], sal: ['STATE', 'ERR', 'SENT', 'RCV', 'NEW'], ps: [8, 29, 51, 72, 93] },
        W_([[201, 68], [210, 68]]), { k: 'cte', x: 211, y: 64, w: 7, h: 7 },
        W_([[201, 110], [210, 110]]), { k: 'cte', x: 211, y: 107, w: 7, h: 7 },
        W_([[201, 25], [225, 25]]), W_([[201, 46], [225, 46]]),
        { k: 'blk', id: 'det', org: 'orig', x: 226, y: 17, w: 104, h: 42, ent: ['STATE', 'ERROR'], pe: [8, 29], sal: ['COMMUNICATION ISSUE (0,1)'], ps: [21], n: 'DETECT COMMUNICATION LOSS' },
        W_([[330, 38], [351, 38]]), { k: 'port', id: 'o1', org: 'orig', x: 352, y: 35, w: 14, s: '1' },
        { k: 'txt', s: 'COMMUNICATION', x: 383, y: 45, al: 'right' }, { k: 'txt', s: 'ISSUE (0,1)', x: 383, y: 51, al: 'right' },
        { k: 'port', id: 'o2', org: 'orig', x: 352, y: 86, w: 14, s: '2' },
        { k: 'txt', s: 'TIMESTAMP', x: 383, y: 96, al: 'right' }, { k: 'txt', s: 'RECEIVED (S)', x: 383, y: 102, al: 'right' },
        W_([[201, 89], [351, 89]], { v: ['pid'] }),
        W_([[201, 89], [247, 89]], { bus: true, et: '8', etp: [209, 82], v: M_ }),
        { k: 'op', id: 'sel', org: 'nuevo', mo: 'mpc', v: M_, lbl: true, x: 248, y: 84, w: 18, h: 10, s: 'U Y' },
        W_([[266, 89], [351, 89]], { v: M_ }),
        { k: 'pto', x: 206, y: 89, v: M_ }, W_([[206, 89], [206, 121], [227, 121]], { bus: true, et: '8', etp: [210, 123], v: M_ }),
        { k: 'tag', id: 'gt', org: 'nuevo', mo: 'mpc', v: M_, x: 228, y: 118, w: 64, h: 7, dir: 'izq', n: 'QD1 TELEMETRY' },
        { k: 'blk', id: 'sd', org: 'orig', x: 113, y: 132, w: 102, h: 16, txt: 'HELLO WORLD!', ent: [''], pe: [8], n: 'STRING DISPLAY' },
        { k: 'nota', x: 4, y: 158, c: '#b4b4b4', lin: [96, 30, 90, 70] },
        { k: 'txt', s: 'FORMAT:', x: 4, y: 178 }, { k: 'fn', fn: px => px.rect(4, 184, 27, 1, C.tinta) },
        { k: 'txt', s: 'TCPIP://LOCALHOST:18001', x: 4, y: 186, c: C.rojoT },
        { k: 'nota', id: 'nt', mo: 'mpc', v: M_, x: 228, y: 138, w: 150, h: 8, c: '#9a9a9a', lin: [150, 0, 146] },
      ];
    },
  };

  const VC = SL.vista1(0, 4);
  const RAIZ0 = SL.vista1(0, 0), RAIZ1 = SL.vista1(0, 66);
  const C_PID = ['QD2_MISSIONCTRL_DUAL_PID', 'COMMUNICATION QDRONE 1'], C_MPC = ['QD2_MISSIONCTRL_DUAL_MPC', 'COMMUNICATION QDRONE 1'];

  DECK.add({
    seccion: 'Simulink',
    titulo: 'PID contra MPC: 24 doubles de ida, 8 de vuelta',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'En PID, <b>Communication</b> es la del Equipo2: el Stream Server manda <b>16 doubles</b> y recibe solo el eco del timestamp.',
      [1, 'En MPC se agregan un <b>Mux</b> (16 + 8 de STACKING INFO = <b>24</b>), un <b>Selector U Y</b> y un Goto de telemetría.'],
      [2, 'Índices 17-22: pose y velocidad del otro dron; <b>23 = mpc_mode</b>; <b>24 = 2</b>, la etiqueta del protocolo.'],
      [3, 'Regresan <b>8</b>: timestamp, FSM a bordo, batería, estado del MPC, T, roll, pitch y 2.'],
      [4, 'El dron solo acepta tramas con <b>24 = 2</b>: tierra MPC y <code>QD2_DroneStack_MPC</code> van juntos.'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: doble clic en Communication QDrone 1 (versión PID)',
      'Paso 1: PID → MPC: Mux de 24, Selector y Goto de telemetría',
      'Paso 2: de ida, 24 doubles',
      'Paso 3: de vuelta, 8 doubles',
      'Paso 4: de regreso en la raíz: los dos Communication cambian',
    ],
    notas: '<p>Entramos al bloque rojo Communication QDrone 1. En la versión PID está tal cual lo dejó el Equipo2: el Data In de 16 doubles va directo a la entrada snd del Stream Server (QUARC), el Model Argument le pasa la URI (-URI_Host, tcpip://localhost:18001; el dron 2 usa -URI_Host2 y el 18002) y Detect Communication Loss saca el Communication Issue. Lo que regresa del dron es un solo double: el eco del timestamp.</p>' +
      '<p>La función comm_mpc de construir_modelos.m lo cambia así en la versión MPC: borra el cable de Data In y pone un Mux que junta los 16 originales con 8 que llegan por el From QDrone1_MPC_Extra, o sea, los que arma STACKING INFO en el área 9. A la salida rcv ahora llegan 8 doubles: un Selector toma solo el [1], el timestamp, para que el puerto original siga igual, y un Goto global QDrone1_Telemetry reparte los 8 al MPC LINK CHECK y al Drone Status de la telemetría. Al Stream Server solo se le cambió el default_value a [0; NaN(7,1)], para que sin conexión la telemetría quede como desconocida.</p>' +
      '<p>El mensaje de 24 (ARQUITECTURA §3.2): del 1 al 16, igual que el original; del 17 al 22, x y z vx vy vz del otro dron; el 23, mpc_mode (0 = PID de respaldo, 1 = MPC); el 24 vale siempre 2, la etiqueta del "protocolo MPC v1". La respuesta de 8: timestamp, FSM a bordo, batería, estado del MPC, [T roll pitch] y otra vez el 2.</p>' +
      '<p>Desde el 22-nov el PROTOCOL CHECK a bordo es estricto: solo acepta tramas con el 24 = 2. Una tierra de 16 doubles o una MPC vieja emparejada con QD2_DroneStack_MPC no arma el dron. Por eso tierra y binario MPC deben ser de la misma construcción. Communication QDrone 2 es una copia del 1 hecha después de este cambio, así que también manda 24 y recibe 8, con sus propias etiquetas QDrone2_MPC_Extra y QDrone2_Telemetry.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, ruta = C_MPC, zoom = '100%', ley = true, et = 'MPC';
      const pul = (pts, s, c = COL.amarillo, n = 1) => SL.pulso(px, Pm(m, pts), s, c, n, 0.15);
      if (paso === 0) {
        const A = { clave: 'raiz', v: 'pid', src: RAIZ0, id: 'com1' }, B = { clave: 'm7_com', v: 'pid', src: VC };
        const f = clamp((st - 0.3) / 2.6, 0, 1);
        m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f); et = 'PID';
        ruta = f >= 0.72 ? C_PID : [C_PID[0]];
        ley = f >= 1 && st > 3 ? ['orig'] : null;
        if (f >= 1) {
          marcarOrg(px, 'm7_com', m, 'pid', clamp((st - 3) / 0.5, 0, 1) * 0.8, ['orig'], false);
          if (st > 3.4) {
            const s = (t * 0.5) % 1;
            pul([[54, 34], [136, 34]], s, COL.teal); pul([[201, 89], [351, 89]], (s + 0.5) % 1, COL.amarillo);
            SL.globo(px, 66, 60, '16 DE IDA', COL.teal, m.X(100), m.Y(35));
            SL.globo(px, 226, 116, '1 DE VUELTA: ECO', COL.amarillo, m.X(280), m.Y(90));
            SL.globo(px, 236, 152, 'TODO ES DEL EQUIPO2', SL.ORG.orig.c);
          }
        }
      } else if (paso === 1) {
        const f = clamp((st - 0.5) / 2, 0, 1);
        m = morph(px, 'm7_com', VC, 'pid', 'mpc', f);
        if (f < 0.5) { ruta = C_PID; et = 'PID'; }
        marcarMo(px, 'm7_com', m, 'mpc', 'mpc', clamp((f - 0.6) / 0.3, 0, 1) * (1 - clamp((st - 3.2) / 0.4, 0, 1)));
        if (st > 3.2) marcarOrg(px, 'm7_com', m, 'mpc', clamp((st - 3.2) / 0.5, 0, 1) * 0.85);
        if (st > 3.8) SL.globo(px, 200, 168, 'ANTES 16 Y 1, AHORA 24 Y 8', COL.amarillo);
        ley = st > 3.2;
      } else if (paso === 2) {
        m = SL.ver(px, SL.mundo('m7_com', 'mpc'), VC);
        SL.foco(px, m.R({ x: 38, y: 16, w: 166, h: 42 }), P, 0.5 * clamp(st / 0.5, 0, 1));
        const s = (t * 0.45) % 1;
        pul([[54, 34], [62, 34], [62, 28], [109, 28]], s, COL.teal);
        pul([[106, 50], [107, 50], [107, 40], [109, 40]], s, CMPC);
        pul([[112, 34], [136, 34]], (s + 0.5) % 1, COL.amarillo, 2);
        if (st > 0.6) SL.globo(px, 4, 104, '1-16:  IGUAL QUE EL EQUIPO2\n17-22: X Y Z VX VY VZ DEL OTRO\n23:    MPC_MODE (0 PID, 1 MPC)\n24:    2 = ETIQUETA MPC V1', COL.amarillo, m.X(111), m.Y(47));
        ley = false;
      } else if (paso === 3) {
        m = SL.ver(px, SL.mundo('m7_com', 'mpc'), VC);
        SL.foco(px, m.R({ x: 202, y: 80, w: 181, h: 48 }), P, 0.5 * clamp(st / 0.5, 0, 1));
        const s = (t * 0.45) % 1;
        pul([[201, 89], [247, 89]], s, COL.amarillo, 2);
        pul([[266, 89], [351, 89]], (s + 0.5) % 1, COL.teal);
        pul([[206, 89], [206, 121], [227, 121]], (s + 0.3) % 1, CMPC);
        if (st > 0.6) SL.globo(px, 4, 26, '1 TIMESTAMP   2 FSM A BORDO\n3 BATERIA     4 ESTADO DEL MPC\n5-7 T ROLL PITCH    8 = 2', COL.amarillo, m.X(226), m.Y(88));
        if (st > 1.4) SL.globo(px, 242, 112, 'U Y: SOLO [1]', COL.teal, m.X(257), m.Y(94));
        if (st > 2.2) SL.globo(px, 232, 146, '-> MPC LINK CHECK\n-> TELEMETRIA', CMPC, m.X(260), m.Y(125));
        ley = false;
      } else {
        const A = { clave: 'raiz', v: 'mpc', src: RAIZ0, id: 'com1' }, B = { clave: 'm7_com', v: 'mpc', src: VC };
        const f = clamp((st - 0.2) / 2.2, 0, 1);
        if (f < 1) { m = SL.salir(px, A, B, f); zoom = SL.zoomTxt(A, 1 - f); ruta = f <= 0.28 ? C_MPC : [C_MPC[0]]; ley = false; }
        else {
          ruta = [C_MPC[0]];
          m = SL.panear(px, 'raiz', 'mpc', RAIZ0, RAIZ1, (st - 2.5) / 1.4);
          if (st > 4) {
            SL.marcar(px, 'raiz', m, { v: 'mpc', solo: ['com1', 'com2'], a: clamp((st - 4) / 0.5, 0, 1) });
            SL.globo(px, 4, 26, 'EL DRON SOLO ACEPTA\nTRAMAS CON 24 = 2', COL.amarillo, m.X(136), m.Y(137));
            if (st > 4.8) SL.globo(px, 262, 30, 'NOTA EN LA RAIZ:\nVERSION MPC', CMPC, m.X(300), m.Y(152));
          }
          ley = st > 4 ? ['mod', 'nuevo'] : false;
        }
      }
      SL.ventana(px, ruta, { zoom, etiqueta: et === 'PID' ? 'TIERRA PID' : 'TIERRA MPC', etiquetaC: et === 'PID' ? CPID : CMPC, leyenda: ley || null });
    },
  });
})();
