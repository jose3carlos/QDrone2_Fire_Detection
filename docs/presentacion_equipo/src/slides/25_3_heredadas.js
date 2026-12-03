// 25 Simulink · 3) Las areas 1 a 6 del Equipo2 por dentro (dentro de MISSION CONTROL QDRONE POSITION CONTROL).
// Mundos: 'h3_a12' (areas 1 y 2), 'h3_fp' (el "Subsystem" = Flight Plan), 'h3_a4' (area 4) y 'h3_a356' (areas 3, 5 y 6).
// Capturas: simulink_qdrone2/capturas/dual_pid_mission_control.png y original_mission_control.png. Posiciones tomadas de
// los bloques del .slx original (escala ~0.53; algunos bloques se ensancharon para que quepan las etiquetas de sus puertos).
// Lo que cambio sale de simulink_qdrone2/construir_modelos.m (secciones "---- 1.", "---- 2.", "---- Flight Plan" y "---- 4.").
// Versiones de los mundos: 'orig' (QD2_MissionCtrl_NoJoystick_2021a) y 'pid' (QD2_MissionCtrl_Dual_PID; en MPC es igual).
(() => {
  const C = SL.C, P = SL.PAPEL;
  const MODELO = { orig: 'QD2_MISSIONCTRL_NOJOYSTICK_2021A', pid: 'QD2_MISSIONCTRL_DUAL_PID' };
  const MC = 'MISSION CONTROL QDRONE POSITION CONTROL';
  const GRIS = '#b9b9b9';

  // ---------------------------------------------------------------- utilidades locales
  // copia un mundo encima de lo que ya hay (sin pintar el papel de blanco): para mezclar 'orig' y 'pid'
  function verEncima(px, cv, src, a) {
    if (a <= 0) return;
    const ctx = px.ctx; ctx.save(); ctx.beginPath(); ctx.rect(P.x, P.y, P.w, P.h); ctx.clip();
    ctx.globalAlpha = clamp(a, 0, 1); ctx.imageSmoothingEnabled = false;
    ctx.drawImage(cv, src.x, src.y, src.w, src.h, P.x, P.y, P.w, P.h); ctx.restore();
  }
  // mezcla de dos versiones del mismo mundo en la misma vista (f = 0 -> va, 1 -> vb)
  function mezclaV(px, clave, va, vb, src, f) {
    const m = SL.ver(px, SL.mundo(clave, va), src);
    verEncima(px, SL.mundo(clave, vb), src, f);
    return m;
  }
  const scr = (m, pts) => pts.map(([x, y]) => [m.X(x), m.Y(y)]);
  // pulsos ciclicos por un cable (coords del mundo)
  function flujo(px, m, pts, t, c = COL.amarillo, vel = 0.5, fase = 0, n = 1) { SL.pulso(px, scr(m, pts), (t * vel + fase) % 1, c, n, 0.14); }
  // globo que aparece en el segundo t0 del paso
  function globoT(px, st, t0, x, y, s, c, ax, ay) { if (st >= t0) SL.globo(px, x, y, s, c, ax, ay); }
  const ap = (st, t0, d = 0.4) => clamp((st - t0) / d, 0, 1);

  // bloques dibujados a mano
  function swManual(px, e) { // Manual Switch blanco de Simulink (entrada de arriba conectada)
    const { x, y, w, h } = e; SL.cuadro(px, x, y, w, h, C.papel);
    const y1 = y + 4, y2 = y + h - 4, ym = y + Math.floor(h / 2);
    px.dot(x + 3, y1, C.tinta); px.dot(x + 3, y2, C.tinta); px.dot(x + w - 4, ym, C.tinta);
    px.line(x + 3, e.abajo ? y2 : y1, x + w - 4, ym, C.tinta);
  }
  function palanca(px, e) { // el Switch de Simulink: palanca de la entrada 1 a la salida y marcas en las entradas 1 y 3
    const P2 = SL.pines(e), [xo, yo] = P2.sal[0];
    const a = P2.ent[0], b = P2.ent[P2.ent.length - 1];
    px.rect(e.x + 3, a[1] - 2, 2, 5, C.tinta); px.rect(e.x + 3, b[1] - 2, 2, 5, C.tinta);
    px.line(e.x + 5, a[1], xo - 4, yo, C.tinta); px.rect(xo - 4, yo, 3, 1, C.tinta);
  }
  function saturacion(px, e) {
    SL.cuadro(px, e.x, e.y, e.w, e.h, C.papel); const x = e.x, y = e.y, w = e.w, h = e.h;
    px.rect(x + 2, y + h / 2, w - 4, 1, C.grisC); px.rect(x + w / 2, y + 2, 1, h - 4, C.grisC);
    px.rect(x + 2, y + h - 4, 4, 1, C.tinta); px.line(x + 5, y + h - 4, x + w - 6, y + 3, C.tinta); px.rect(x + w - 6, y + 3, 4, 1, C.tinta);
  }
  function limitador(px, e) {
    SL.cuadro(px, e.x, e.y, e.w, e.h, C.papel); const x = e.x, y = e.y, w = e.w, h = e.h;
    px.line(x + 2, y + h - 3, x + w - 3, y + 2, C.grisC);
    px.rect(x + 3, y + h - 4, 4, 1, C.tinta); px.line(x + 6, y + h - 4, x + w - 7, y + 3, C.tinta); px.rect(x + w - 7, y + 3, 4, 1, C.tinta);
  }
  function optiLogo(px, x, y) { // logo de OptiTrack dentro del bloque Localization - Optitrack
    SL.t3(px, 'OPTITRACK', x, y, C.rojoT);
    px.circle(x + 8, y + 13, 3, '#f2b24a', true); px.circle(x + 15, y + 10, 2, '#dcdcdc', true); px.circle(x + 16, y + 17, 2, '#dcdcdc', true);
    px.line(x + 8, y + 13, x + 15, y + 10, '#444'); px.line(x + 8, y + 13, x + 16, y + 17, '#444');
  }
  function vicon(px, e) { // bloque comentado (gris)
    const { x, y, w, h } = e;
    px.rect(x, y, w, h, '#fafafa'); px.box(x, y, w, h, GRIS);
    SL.t5(px, 'VICON', x + 4, y + 6, '#c4c4c4');
    SL.t3(px, 'DATA [7N]', x + w - 2, y + 2, GRIS, 'right'); SL.t3(px, 'Q [4N]', x + w - 2, y + h - 7, GRIS, 'right');
    SL.t3(px, 'LOCALIZATION - VICON', x + w / 2, y - 7, GRIS, 'center');
  }
  function retardo(px, e) { // Delay: z^-3000
    SL.cuadro(px, e.x, e.y, e.w, e.h, C.papel);
    SL.t3(px, 'Z', e.x + 3, e.y + 6, C.tinta); SL.t3(px, '-3000', e.x + 7, e.y + 3, C.tinta);
  }
  function stop(px, e) { // Stop with Message de QUARC: octagono rojo
    SL.cuadro(px, e.x, e.y, e.w, e.h, C.papel);
    const cx = e.x + e.w / 2, cy = e.y + e.h / 2, r = Math.floor(e.w / 2) - 3;
    for (let dy = -r; dy <= r; dy++) { const k = Math.max(0, Math.abs(dy) - Math.round(r * 0.45)); px.rect(cx - r + k, cy + dy, 2 * (r - k) + 1, 1, C.rojo); }
    SL.t3(px, 'STOP', cx, cy - 2, '#fff', 'center');
  }
  function disparo(px, x, y) { // simbolo del puerto trigger (flanco) arriba de un Triggered Subsystem
    px.rect(x - 3, y + 4, 3, 1, C.tinta); px.rect(x, y, 1, 5, C.tinta); px.rect(x, y, 3, 1, C.tinta);
  }

  // ================================================================ mundo 'h3_a12': areas 1 y 2
  SL.M.h3_a12 = {
    W: 384, H: 262,
    els(v) {
      const pid = v !== 'orig', ancho = pid ? '14' : '7';
      const E = [
        { k: 'area', id: 'ar1', x: 18, y: 4, w: 363, h: 140, n: '1. JOYSTICK INTERFACE' },
        { k: 'area', id: 'ar2', x: 18, y: 150, w: 363, h: 106, n: '2. LOCALIZATION DATA SERVER' },
        // ---- area 1: los tres Manual Switch que hacen de joystick
        ...[[23, 'ARM/DISARM'], [52, 'TAKEOFF/LAND'], [81, 'EMERGENCY STOP']].flatMap(([y, n], i) => [
          { k: 'cte', x: 36, y: y - 2, w: 7, h: 5 }, { k: 'cte', x: 36, y: y + 7, w: 7, h: 5 },
          { k: 'w', p: [[43, y], [48, y], [48, y + 3], [54, y + 3]] }, { k: 'w', p: [[43, y + 9], [48, y + 9], [48, y + 7], [54, y + 7]] },
          { k: 'sw', id: 'sw' + i, org: 'orig', x: 55, y, c: 'verde', n },
          { k: 'w', p: [[66, y + 5], [89, y + 5]] },
        ]),
        { k: 'cte', x: 36, y: 114, w: 7, h: 5 }, { k: 'w', p: [[43, 116], [89, 116]] },
        { k: 'bus', id: 'mux2', x: 90, y: 13, w: 3, h: 118 },
        // las 4 constantes de "comandos" (fuera del area, a la izquierda) y su Mux
        ...[115, 121, 127, 133].map(y => ({ k: 'cte', x: 4, y: y - 2, w: 7, h: 5 })),
        ...[115, 121, 127, 133].map(y => ({ k: 'w', p: [[11, y], [27, y]] })),
        { k: 'bus', x: 28, y: 112, w: 3, h: 24 },
        { k: 'w', p: [[31, 124], [46, 124], [46, 139], [108, 139], [108, 123], [114, 123]], bus: true },
        { k: 'w', p: [[93, 72], [101, 72], [101, 81], [114, 81]], bus: true, et: '4', etp: [95, 66] },
        { k: 'cte', x: 97, y: 100, w: 7, h: 5 }, { k: 'w', p: [[104, 102], [114, 102]] },
        { k: 'bus', id: 'mux3', x: 115, y: 71, w: 3, h: 63 },
        { k: 'w', p: [[118, 102], [127, 102]], bus: true, et: '9', etp: [120, 96] },
        { k: 'bus', id: 'demux', x: 128, y: 72, w: 3, h: 62 },
        // salida 1 del Demux: Joystick Signals (Boolean) [4]
        { k: 'w', id: 'w_js', p: [[131, 82], [236, 82]], bus: true },
        { k: 'pto', x: 150, y: 82 }, { k: 'w', p: [[150, 82], [150, 21], [154, 21]], bus: true },
        { k: 'txt', s: 'TRIGGERS DISPLAY', x: 161, y: 5, al: 'center' },
        { k: 'disp', id: 'tdisp', org: 'orig', c: 'azul', x: 155, y: 13, w: 13, h: 16 },
        { k: 'txt', s: 'JOYSTICK SIGNALS (BOOLEAN)', x: 133, y: 86 },
        { k: 'tag', id: 'g_js', org: 'orig', x: 237, y: 79, w: 58, h: 7, dir: 'izq' },
        { k: 'pto', x: 226, y: 82 },
        { k: 'w', id: 'w_a4', p: [[226, 82], [226, 131], [383, 131]], bus: true, flecha: false },
        // salida 2: Joystick Issue; salida 3: Terminator
        { k: 'w', p: [[131, 103], [170, 103]] }, { k: 'pto', x: 152, y: 103 }, { k: 'w', p: [[152, 103], [152, 124], [165, 124]] },
        { k: 'disp', id: 'jdisp', c: 'amarillo', x: 171, y: 99, w: 27, h: 9, n: 'JOYSTICK ISSUE' },
        { k: 'op', id: 'smsg', x: 166, y: 117, w: 52, h: 15, s: 'SHOW MESSAGE\nON HOST' },
        { k: 'txt', s: '"MISSION CONTROL: JOYSTICK DISCONNECTED"', x: 192, y: 135, al: 'center' },
        { k: 'w', p: [[131, 124], [141, 124]], bus: true }, { k: 'op', x: 142, y: 120, w: 6, h: 8 },
        // Flight Plan ("Subsystem") y sus Goto/From
        { k: 'blk', id: 'fp', org: pid ? 'mod' : null, x: 230, y: 40, w: 110, h: 28,
          ent: ['JOYSTICK SIGNALS (BOOLEAN)', 'COMMUNICATION ISSUE'], sal: ['FLIGHT_STATE'] },
        { k: 'tag', id: 'f_cs', org: 'orig', x: 153, y: 58, w: 73, h: 7, dir: 'der' }, { k: 'w', p: [[226, 61], [229, 61]] },
        { k: 'w', p: [[340, 54], [345, 54]] }, { k: 'tag', id: 'g_fp', org: 'orig', x: 346, y: 51, w: 34, h: 7, dir: 'izq' },
        { k: 'port', id: 'o_trg', org: 'orig', x: 261, y: 100, s: '1', n: 'TRIGGERS (0,1) [4]' },
        // ---- area 2: OptiTrack -> Manual Switch -> isTracking? y hacia el area 4
        { k: 'blk', id: 'opti', org: pid ? 'mod' : null, x: 122, y: 167, w: 76, h: 28, sal: ['DATA [7N]', 'Q [4N]'], ps: [7, 21],
          n: 'LOCALIZATION - OPTITRACK', nArriba: true },
        { k: 'fn', fn: px => optiLogo(px, 124, 169) },
        { k: 'w', p: [[199, 188], [204, 188]] }, { k: 'op', x: 205, y: 184, w: 6, h: 8 },
        { k: 'fn', x: 122, y: 209, w: 76, h: 18, fn: vicon },
        { k: 'w', p: [[199, 213], [214, 213], [214, 199], [220, 199]], c: GRIS },
        { k: 'fn', fn: px => { px.rect(205, 218, 6, 8, '#fafafa'); px.box(205, 218, 6, 8, GRIS); px.rect(199, 222, 5, 1, GRIS); } },
        { k: 'w', id: 'w_ot', p: [[199, 174], [212, 174], [212, 191], [220, 191]], bus: true, et: ancho, etp: [202, 168] },
        { k: 'fn', id: 'msw', x: 221, y: 187, w: 16, h: 16, fn: swManual },
        { k: 'w', p: [[237, 195], [241, 195]], bus: true }, { k: 'pto', x: 241, y: 195 },
        { k: 'w', p: [[241, 195], [241, 168], [265, 168]], bus: true, et: ancho, etp: [253, 162] },
        { k: 'op', id: 'istrk', org: pid ? 'mod' : null, x: 266, y: 165, w: 14, h: 7, s: 'U Y' },
        { k: 'w', p: [[280, 168], [289, 168], [289, 176], [297, 176]] },
        { k: 'txt', s: 'ISTRACKING?', x: 310, y: 157, al: 'center' },
        { k: 'disp', id: 'tdisp2', c: 'amarillo', x: 298, y: 164, w: 24, h: 25 },
      ];
      if (pid) E.push(
        // area 1: los disparos efectivos del dron 1 (From Triggers_QDrone1, dos veces)
        { k: 'tag', id: 'f_trg', org: 'nuevo', x: 153, y: 44, w: 73, h: 7, dir: 'der', n: 'TRIGGERS_QDRONE1' }, { k: 'w', p: [[226, 47], [229, 47]] },
        { k: 'tag', id: 'f_trg2', org: 'nuevo', x: 232, y: 100, w: 24, h: 7, dir: 'der' }, { k: 'w', p: [[256, 103], [260, 103]] },
        // area 2: dos Selector y el Goto local del dron 2
        { k: 'w', p: [[241, 195], [332, 195]], bus: true, et: '14', etp: [322, 189] },
        { k: 'op', id: 'sel1', org: 'nuevo', x: 333, y: 192, w: 16, h: 7, s: 'U Y', n: 'QDRONE 1 [1:7]' },
        { k: 'w', id: 'w_d1', p: [[349, 195], [383, 195]], bus: true, flecha: false, et: '7', etp: [356, 189] },
        { k: 'w', p: [[241, 195], [241, 231], [263, 231]], bus: true },
        { k: 'op', id: 'sel2', org: 'nuevo', x: 264, y: 228, w: 16, h: 7, s: 'U Y', n: 'QDRONE 2 [8:14]' },
        { k: 'w', p: [[280, 231], [290, 231]], bus: true, et: '7', etp: [283, 225] },
        { k: 'tag', id: 'g_ot2', org: 'nuevo', x: 291, y: 228, w: 85, h: 7, dir: 'izq' },
      ); else E.push(
        { k: 'pto', x: 150, y: 47 }, { k: 'w', p: [[150, 47], [229, 47]], bus: true },
        { k: 'pto', x: 226, y: 103 }, { k: 'w', p: [[226, 103], [260, 103]], bus: true },
        { k: 'w', id: 'w_d1', p: [[241, 195], [383, 195]], bus: true, flecha: false },
      );
      return E;
    },
  };

  // ================================================================ mundo 'h3_fp': dentro del "Subsystem" (Flight Plan)
  SL.M.h3_fp = {
    W: 456, H: 186,
    els(v) {
      const pid = v !== 'orig';
      const E = [
        { k: 'op', x: 10, y: 39, w: 34, h: 24, c: 'q', s: 'TIME' },
        { k: 'w', p: [[44, 51], [57, 51]] },
        { k: 'op', x: 58, y: 45, w: 14, h: 12, s: '≥ 1' },
        { k: 'w', p: [[72, 51], [79, 51], [79, 76], [85, 76]] },
        { k: 'port', x: 10, y: 79, s: '1' }, { k: 'txt', s: 'JOYSTICK SIGNALS (BOOLEAN)', x: 2, y: 88 },
        { k: 'w', p: [[19, 82], [85, 82]], bus: true },
        { k: 'op', x: 86, y: 73, w: 12, h: 12, s: 'X' },
        { k: 'w', p: [[98, 79], [121, 79]], bus: true },
        { k: 'bus', x: 122, y: 31, w: 4, h: 96 },
        ...[43, 67, 91, 115].map(y => ({ k: 'w', p: [[126, y], [171, y]] })),
        { k: 'port', x: 120, y: 136, s: '2', n: 'COMMUNICATION ISSUE' }, { k: 'w', p: [[129, 139], [171, 139]] },
        { k: 'blk', id: 'mf', org: 'orig', x: 172, y: 30, w: 92, h: 122,
          ent: ['ARM', 'TAKEOFF_LAND_FLAG', 'EMERGENCY_STOP', 'JOYSTICK_ISSUE', 'COMMUNICATION_ISSUE'], pe: [13, 37, 61, 85, 109],
          sal: ['FLIGHT_STATE', 'STOP_MS'], ps: [30, 91], n: 'MATLAB FUNCTION' },
        { k: 'fn', fn: px => { px.rect(249, 141, 3, 1, '#e5772c'); px.rect(248, 142, 5, 1, '#e5772c'); px.rect(247, 143, 7, 2, '#c9522a'); px.rect(250, 145, 4, 2, '#2c6bb3'); } },
        { k: 'w', p: [[264, 60], [299, 60]] }, { k: 'pto', x: 270, y: 60 },
        { k: 'port', id: 'o_fs', x: 300, y: 57, s: '1', n: 'FLIGHT_STATE' },
        { k: 'w', p: [[270, 60], [270, 79], [275, 79]] },
        { k: 'op', id: 'eq3', org: 'orig', x: 276, y: 73, w: 20, h: 12, s: '== 3' },
        { k: 'op', id: 'or', org: 'orig', x: 318, y: 97, w: 14, h: 13, s: 'OR' },
        { k: 'w', p: [[296, 79], [304, 79], [304, 100], [317, 100]] },
        { k: 'w', p: [[264, 121], [292, 121], [292, 107], [317, 107]] },
        { k: 'fn', id: 'delay', org: 'orig', x: 366, y: 99, w: 28, h: 15, fn: retardo },
        { k: 'w', p: [[394, 106], [403, 106]] },
        { k: 'fn', id: 'stop', org: 'orig', x: 404, y: 92, w: 28, h: 28, fn: stop }, { k: 'txt', s: 'STOP WITH MESSAGE', x: 418, y: 123, al: 'center' },
      ];
      if (pid) E.push(
        { k: 'w', p: [[332, 103], [341, 103]] },
        { k: 'op', id: 'and', org: 'nuevo', x: 342, y: 99, w: 16, h: 15, s: 'AND' },
        { k: 'w', p: [[358, 106], [365, 106]] },
        { k: 'tag', id: 'f_sa', org: 'nuevo', x: 274, y: 124, w: 58, h: 7, dir: 'der', n: 'STOP_ALLOWED' },
        { k: 'w', p: [[333, 127], [336, 127], [336, 110], [341, 110]] },
        { k: 'nota', id: 'nota', org: 'nuevo', x: 274, y: 139, w: 176, h: 21, c: '#b4b4b4', ct: C.tinta, dy: 5,
          lin: ['CORRECCION (2 DRONES):', 170, 160, 150] },
      ); else E.push({ k: 'w', p: [[332, 103], [365, 106]] });
      return E;
    },
  };

  // ================================================================ mundo 'h3_a4': area 4 (Command Generation)
  SL.M.h3_a4 = {
    W: 470, H: 274,
    els(v) {
      const pid = v !== 'orig';
      const E = [
        { k: 'area', id: 'ar4', x: 2, y: 2, w: 462, h: 266, n: '4. COMMAND GENERATION' },
        // notas del Equipo2 (texto de lejos)
        { k: 'fn', fn: px => { px.rect(310, 19, 150, 27, C.papel); px.rect(384, 58, 76, 62, C.papel); } },
        { k: 'nota', x: 313, y: 22, c: '#b4b4b4', dy: 5, lin: [140, 146, 138, 120, 70] },
        { k: 'txt', s: 'NOTE:', x: 387, y: 61, c: C.rojoT, f: 5 },
        { k: 'nota', x: 387, y: 71, c: '#b4b4b4', dy: 5, lin: [70, 64, 70, 66, 70, 60, 70, 48, 0] },
        { k: 'fn', fn: px => { px.rect(404, 71, 30, 2, '#ee8a8a'); px.rect(394, 21 + 10, 30, 2, '#7fd47f'); } },
        // Trajectory Enable y Waypoint Trajectories
        { k: 'txt', s: 'ENABLE', x: 80, y: 16, al: 'center' }, { k: 'cte', x: 75, y: 23, w: 11, h: 8 },
        { k: 'cte', x: 75, y: 34, w: 11, h: 8 }, { k: 'txt', s: 'DISABLE', x: 80, y: 45, al: 'center' },
        { k: 'w', p: [[86, 27], [96, 27], [96, 30], [109, 30]] }, { k: 'w', p: [[86, 38], [96, 38], [96, 34], [109, 34]] },
        { k: 'sw', id: 'tsw', org: 'orig', x: 110, y: 27, c: 'naranja', n: 'TRAJECTORY\nENABLE' },
        { k: 'w', p: [[121, 32], [169, 32]] },
        { k: 'blk', id: 'wp', org: 'orig', x: 170, y: 23, w: 96, h: 54,
          ent: ['PLAY/PAUSE', 'DEFAULT (M, RAD) [4]', 'DRONE POSE (M,RAD) [4]'], pe: [9, 27, 46],
          sal: ['FINISHED (0,1)', 'TRAJECTORY (M, RAD) [4]'], ps: [15, 38], n: 'WAYPOINT TRAJECTORIES' },
        { k: 'w', p: [[266, 38], [275, 38]] }, { k: 'disp', x: 276, y: 34, w: 28, h: 9 },
        { k: 'blk', x: 45, y: 56, w: 72, h: 16, n: 'DEFAULT POSITION1' },
        { k: 'w', p: [[117, 64], [140, 64], [140, 50], [169, 50]], bus: true },
        { k: 'w', id: 'w_tr', p: [[266, 61], [276, 61], [276, 92], [288, 92]], bus: true },
        // Command Enable: Home o Custom
        { k: 'txt', s: 'CUSTOM MODE', x: 211, y: 123, al: 'right' }, { k: 'cte', x: 214, y: 121, w: 11, h: 8 },
        { k: 'txt', s: 'HOME MODE', x: 211, y: 134, al: 'right' }, { k: 'cte', x: 214, y: 132, w: 11, h: 8 },
        { k: 'w', p: [[225, 125], [233, 125], [233, 128], [241, 128]] }, { k: 'w', p: [[225, 136], [233, 136], [233, 132], [241, 132]] },
        { k: 'sw', id: 'csw', org: 'orig', x: 242, y: 125, c: 'verde', n: 'COMMAND ENABLE' },
        { k: 'w', p: [[253, 130], [288, 130]] },
        { k: 'blk', id: 'sw', org: 'orig', x: 289, y: 73, w: 24, h: 114, ent: ['', '> 0', ''], pe: [19, 57, 95], sal: [''], ps: [57] },
        { k: 'fn', fn: px => palanca(px, { x: 289, y: 73, w: 24, h: 114, ent: ['', '', ''], pe: [19, 57, 95], sal: [''], ps: [57] }) },
        // Calculate Home Pose y sus entradas
        { k: 'txt', s: 'HOME HEIGHT (M)', x: 117, y: 160, al: 'right' }, { k: 'cte', x: 120, y: 158, w: 21, h: 8 },
        { k: 'w', p: [[141, 162], [179, 162]] },
        { k: 'blk', id: 'chp', org: 'orig', x: 180, y: 156, w: 96, h: 40,
          ent: ['HOME HEIGHT (M)', 'POSE (M, RAD ) [4]', 'ARM(0,1)'], pe: [6, 20, 34], sal: ['HOME POSE (M, RAD) [4]'], ps: [12], n: 'CALCULATE HOME POSE' },
        { k: 'w', p: [[276, 168], [288, 168]], bus: true },
        { k: 'op', x: 146, y: 173, w: 13, h: 7, s: 'U Y' },
        { k: 'w', p: [[159, 176], [179, 176]], bus: true }, { k: 'pto', x: 164, y: 176 },
        { k: 'w', p: [[164, 176], [164, 69], [169, 69]], bus: true },
        { k: 'w', id: 'w_arm', p: [[0, 190], [44, 190]], bus: true },
        { k: 'op', id: 'sel_arm', x: 45, y: 187, w: 24, h: 7, s: 'U   Y' },
        { k: 'w', p: [[69, 190], [179, 190]] },
        // Measurement Conditioning (dato del area 2) y las salidas del subsistema
        { k: 'w', id: 'w_dat', p: [[0, 216], [7, 216]], bus: true },
        { k: 'blk', id: 'mcond', org: pid ? 'mod' : null, x: 8, y: 200, w: 126, h: 31, ent: ['DATA'], pe: [16],
          sal: ['MEASURED POSE (M, RAD) [6]', 'ISTRACKING', 'CORRECTED POSE DATA (M,RAD) [7]'], ps: [5, 16, 27], n: 'MEASUREMENT CONDITIONING' },
        { k: 'w', p: [[134, 205], [383, 205]], bus: true }, { k: 'pto', x: 140, y: 205 },
        { k: 'w', p: [[140, 205], [140, 176], [145, 176]], bus: true },
        { k: 'w', p: [[134, 216], [383, 216]] },
        { k: 'w', p: [[134, 227], [150, 227], [150, 246], [169, 246]], bus: true },
        { k: 'tag', x: 170, y: 243, w: 98, h: 7, dir: 'izq' },
        { k: 'txt', s: 'CORRECTED MEASURED POSE (M,RAD)', x: 40, y: 251 },
        ...[[202, '3', ['MEASURED', 'POSE (M, RAD) [6]']], [213, '2', ['ISTRACKING (0,1)']], [226, '4', ['DESIRED', 'POSE (M, RAD) [4]']]]
          .flatMap(([y, s, L]) => [{ k: 'port', id: 'o' + s, x: 384, y, s }, ...L.map((l, i) => ({ k: 'txt', s: l, x: 396, y: y + 4 - (L.length - 1 - i) * 6 - (L.length > 1 ? 0 : 2) }))]),
        // la cadena del Equipo2: Saturation2 -> Rate Limiter2
        { k: 'w', id: 'w_sw', p: [[313, 130], [318, 130], [318, 146], [323, 146]], bus: true },
        { k: 'txt', s: 'DESIRED POSE (M, RAD)', x: 318, y: 123 },
        { k: 'fn', id: 'sat2', org: 'orig', x: 324, y: 138, w: 16, h: 16, fn: saturacion },
        { k: 'w', p: [[340, 146], [349, 146]], bus: true },
        { k: 'fn', id: 'rl2', org: 'orig', x: 350, y: 138, w: 16, h: 16, fn: limitador },
        { k: 'w', id: 'w_out', p: [[420, 166], [420, 190], [376, 190], [376, 229], [383, 229]], bus: true },
        { k: 'pto', x: 376, y: 229 }, { k: 'w', p: [[376, 229], [376, 246], [379, 246]], bus: true },
        { k: 'tag', id: 'g_dp', org: 'orig', x: 380, y: 243, w: 58, h: 7, dir: 'izq' },
      ];
      if (pid) E.push(
        { k: 'w', p: [[366, 146], [380, 146], [380, 155], [397, 155]], bus: true },
        { k: 'tag', id: 'f_cs', org: 'nuevo', x: 300, y: 163, w: 92, h: 7, dir: 'der' }, { k: 'w', p: [[392, 166], [397, 166]] },
        { k: 'tag', id: 'f_dpm', org: 'nuevo', x: 300, y: 174, w: 92, h: 7, dir: 'der' }, { k: 'w', p: [[392, 177], [397, 177]], bus: true },
        { k: 'blk', id: 'css', org: 'nuevo', x: 398, y: 150, w: 16, h: 33, ent: ['', '', ''], pe: [5, 16, 27], sal: [''], ps: [16] },
        { k: 'fn', fn: px => { palanca(px, { x: 398, y: 150, w: 16, h: 33, ent: ['', '', ''], pe: [5, 16, 27], sal: [''], ps: [16] }); SL.t3(px, '>', 403, 162, C.tinta); } },
        { k: 'w', p: [[414, 166], [420, 166]], bus: true, flecha: false },
      ); else E.push({ k: 'w', p: [[366, 146], [420, 146], [420, 166]], bus: true, flecha: false });
      return E;
    },
  };

  // ================================================================ mundo 'h3_a356': areas 3, 5 y 6 (sin cambios)
  SL.M.h3_a356 = {
    W: 880, H: 186,
    els() {
      return [
        { k: 'area', id: 'ar3', org: 'orig', x: 6, y: 8, w: 241, h: 140, n: '3. COMMUNICATION' },
        { k: 'area', id: 'ar5', org: 'orig', x: 259, y: 8, w: 238, h: 138, n: '5. SIGNAL CHECK' },
        { k: 'area', id: 'ar6', org: 'orig', x: 510, y: 8, w: 307, h: 162, n: '6. BLACKBOX' },
        // ---- 3. Communication
        { k: 'port', id: 'i_ci', x: 29, y: 38, s: '2', n: 'COMMUNICATION\nISSUE (0,1)' },
        { k: 'w', p: [[38, 41], [123, 41]] }, { k: 'pto', x: 64, y: 41 }, { k: 'w', p: [[64, 41], [64, 64]] },
        { k: 'blk', id: 'trig', x: 12, y: 66, w: 104, h: 22, gruesa: true, sal: ['COMMUNICATION ISSUE (0,1)'], ps: [12] },
        { k: 'fn', fn: px => disparo(px, 64, 69) },
        { k: 'w', p: [[116, 78], [119, 78], [119, 47], [123, 47]] },
        { k: 'op', id: 'prod', x: 124, y: 38, w: 12, h: 12, s: 'X' },
        { k: 'w', p: [[136, 44], [159, 44]], flecha: false }, { k: 'pto', x: 141, y: 44 },
        { k: 'w', p: [[141, 44], [141, 27], [169, 27]] },
        { k: 'disp', id: 'cdisp', x: 170, y: 22, w: 27, h: 9, n: 'COMMUNICATION ISSUE\nWITH COMMANDER' },
        { k: 'w', p: [[141, 44], [141, 61], [159, 61]], et: '[1X1]', etp: [143, 64] },
        { k: 'tag', id: 'g_cs', x: 160, y: 58, w: 78, h: 7, dir: 'izq' },
        { k: 'w', p: [[141, 61], [141, 93], [164, 93]] },
        { k: 'op', x: 165, y: 86, w: 52, h: 15, s: 'SHOW MESSAGE\nON HOST' },
        { k: 'txt', s: '"MISSION CONTROL: NO COMMUNICATION WITH QDRONE"', x: 244, y: 105, al: 'right' },
        // ---- 5. Signal Check
        { k: 'op', id: 'time', x: 292, y: 51, w: 24, h: 17, c: 'q', s: 'TIME' },
        { k: 'txt', s: 'TIMESTAMP TO SEND (S)', x: 344, y: 48, al: 'center' },
        { k: 'w', p: [[316, 59], [338, 59]] }, { k: 'pto', x: 323, y: 59 }, { k: 'port', id: 'o5', x: 339, y: 56, s: '5' },
        { k: 'w', p: [[323, 59], [323, 73], [336, 73]] },
        { k: 'port', id: 'i_ts', x: 300, y: 78, s: '1', n: 'TIMESTAMP\nRECEIVED (S)' },
        { k: 'w', p: [[309, 81], [336, 81]] },
        { k: 'op', id: 'sub', x: 337, y: 69, w: 16, h: 16, s: '+\n-' },
        { k: 'w', p: [[353, 77], [423, 77]] }, { k: 'pto', x: 359, y: 77 }, { k: 'op', x: 424, y: 69, w: 16, h: 16 },
        { k: 'w', p: [[359, 77], [359, 102], [375, 102]] },
        { k: 'tag', id: 'g_lb', x: 376, y: 99, w: 114, h: 7, dir: 'izq' },
        // ---- 6. Blackbox: 6 From -> Mux [1x18] -> To Host File
        ...[32, 53, 74, 95, 117, 138].flatMap((y, i) => [
          { k: 'tag', id: 'fb' + i, x: 541, y: y - 3, w: 98, h: 7, dir: 'der' }, { k: 'w', p: [[639, y], [651, y]], bus: i !== 2 && i !== 3 && i !== 5 },
        ]),
        { k: 'bus', id: 'mux6', x: 652, y: 22, w: 3, h: 126 },
        { k: 'w', id: 'w_log', p: [[655, 85], [705, 85]], bus: true, et: '[1X18]', etp: [668, 78] },
        { k: 'disco', id: 'disco', x: 706, y: 76 },
        { k: 'txt', s: 'SAVED_DATA/QD2_MISSIONCTRL_DUAL_PID/', x: 731, y: 80 },
        { k: 'txt', s: 'LOG_<FECHA>_MISSIONCTRL.MAT', x: 731, y: 86 },
      ];
    },
  };

  // ---------------------------------------------------------------- vistas
  const MAPA = SL.vista1(0, 30);                    // vista de 'mcMapa' con las areas 1-6
  const A1 = SL.vista1(0, 0), A2 = SL.vista1(0, 76);
  const FP0 = SL.vista1(0, 0), FP1 = SL.vista1(72, 0);
  const TL = SL.vista1(0, 0), BL = SL.vista1(0, 88), BR = SL.vista1(86, 88);
  const V3 = SL.vista1(0, -8), V5 = SL.vista1(190, -8), V6 = SL.vista1(496, -8);
  const T_ENT = 2.6; // duracion de la animacion de entrar
  const fEnt = (st, t0 = 0.3) => clamp((st - t0) / T_ENT, 0, 1);

  // ================================================================ diapositiva 1: areas 1 y 2
  DECK.add({
    seccion: 'Simulink',
    titulo: 'Áreas 1 y 2: los switches y el OptiTrack',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Área <b>1</b>: tres Manual Switch hacen de joystick (<b>Arm, Takeoff/Land, E-Stop</b>). El "Subsystem" es el <b>Flight Plan</b>.',
      [2, 'Cambio: el dron 1 y su Flight Plan reciben los <b>disparos efectivos</b> (From <code>Triggers_QDrone1</code>) del OPERATOR SAFETY LAYER.'],
      [3, 'Dentro del Flight Plan, un <b>AND Stop Allowed</b> nuevo: para solo con <b>los 2 drones en el suelo</b>.'],
      [4, 'Área <b>2</b>: OptiTrack da <b>2 rigid bodies = 14 valores</b>; un Selector toma <b>[1:7]</b> (dron 1) y otro <b>[8:14]</b> (dron 2).'],
      [5, 'Los IDs de rigid body y el bias de altura de cada dron salen de <code>config/estacion.json</code>.'],
    ],
    pasos: 5,
    leyendas: [
      'Paso 0: zoom al área 1 en el mapa de MISSION CONTROL',
      'Paso 1: así la dejó el Equipo2: switches, Mux, Demux y Flight Plan',
      'Paso 2: lo nuevo: dos From Triggers_QDrone1',
      'Paso 3: doble clic al Subsystem: el Flight Plan por dentro',
      'Paso 4: área 2: OptiTrack, ahora con los dos drones',
      'Paso 5: azul = Equipo2, naranja = cambiado, verde = nuevo',
    ],
    notas: '<p>Entramos al área 1, Joystick Interface. El Equipo2 quitó el joystick FrSky (el bloque comentado que se ve arriba del mapa) y puso tres Manual Switch verdes: Arm/Disarm, Takeoff/Land y Emergency Stop. Un Mux junta esos tres más un cero; otro Mux le agrega "Joystick Issue" (siempre 0) y cuatro comandos en cero, y el Demux los vuelve a separar. Las 4 señales de arriba se llaman Joystick Signals (Boolean): van al display azul, al Goto Joystick_Signals (para la caja negra y la home pose) y bajan al área 4.</p>' +
      '<p>El "Subsystem" es el Flight Plan: una MATLAB Function con los estados 0 Idle, 1 Armed, 2 Takeoff, 3 Land y 9 MS Stop. En el original recibía los switches directo, igual que el puerto de salida Triggers (0,1) [4] que viaja al dron 1. En el modelo dual esos dos cables se cortaron y ahora llegan por dos From <code>Triggers_QDrone1</code>: son los disparos efectivos que calcula el OPERATOR SAFETY LAYER del área 9 (en misión, Arm y Takeoff arriba son solo permiso; el despegue lo da START en la UI). Los switches crudos siguen yendo al display, al log y a la home pose.</p>' +
      '<p>Dentro del Flight Plan agregamos un AND antes del Delay de 3 s que dispara el Stop with Message. Antes, el modelo de tierra se detenía 3 s después de Land del dron 1; ahora además necesita Stop_Allowed, que el MISSION END CHECK pone en 1 cuando los dos drones llevan 3 s en el suelo (o 60 s seguidos sin rastreo). Aquí solo lo señalamos: lo explicamos completo al entrar al Flight Plan del dron 2, que es una copia de este.</p>' +
      '<p>En el área 2 el bloque de OptiTrack ahora pide dos rigid bodies (<code>rigid_body_ids = QD2CFG.optitrack.rb_ids</code>), así que entrega 14 valores en vez de 7. El Selector QDrone 1 [1:7] deja pasar al Measurement Conditioning lo mismo que antes, y QDrone 2 [8:14] se va por un Goto local, Optitrack_Data_QDrone2, al área 7. El isTracking? del dron 1 sigue leyendo el elemento 7. Los IDs y el bias de altura (<code>bias_d1</code>, <code>bias_d2</code>) vienen de <code>config/estacion.json</code> (en MPC, de <code>estacion_dual.json</code>) y se aplican al compilar.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, zoom = '100%', ruta = [MODELO.pid, MC], etq = null;
      if (paso === 0) {
        const A = { clave: 'mcMapa', v: 'pid', src: MAPA, id: 'a1' }, B = { clave: 'h3_a12', v: 'pid', src: A1 };
        const f = fEnt(st); m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
        if (f >= 1) {
          flujo(px, m, [[66, 28], [89, 28]], t, COL.amarillo, 0.7);
          flujo(px, m, [[66, 57], [89, 57]], t, COL.amarillo, 0.7, 0.3);
          flujo(px, m, [[66, 86], [89, 86]], t, COL.amarillo, 0.7, 0.6);
          globoT(px, st, 3.2, 200, 22, 'SWITCHES = EL JOYSTICK', COL.amarillo, m.X(67), m.Y(33));
        }
      } else if (paso === 1) {
        ruta = [MODELO.orig, MC]; etq = 'orig';
        m = mezclaV(px, 'h3_a12', 'pid', 'orig', A1, st / 0.6);
        if (st > 0.6) {
          const s = (t * 0.35) % 1;
          SL.pulso(px, scr(m, [[66, 28], [90, 28]]), s, COL.amarillo);
          SL.pulso(px, scr(m, [[93, 72], [101, 72], [101, 81], [118, 81], [118, 102], [131, 82], [150, 82], [150, 47], [229, 47]]), s, COL.amarillo);
          SL.pulso(px, scr(m, [[131, 82], [226, 82], [226, 103], [260, 103]]), (s + 0.5) % 1, COL.teal);
          SL.pulso(px, scr(m, [[150, 82], [150, 21], [154, 21]]), (s + 0.25) % 1, COL.amarillo);
        }
        globoT(px, st, 1.0, 202, 22, 'FLIGHT PLAN: 0 IDLE, 1 ARMED,\n2 TAKEOFF, 3 LAND, 9 STOP', COL.amarillo, m.X(285), m.Y(40));
        globoT(px, st, 1.6, 300, 112, 'AL DRON 1', COL.teal, m.X(271), m.Y(103));
      } else if (paso === 2) {
        const f = ap(st, 0.3, 0.8);
        m = mezclaV(px, 'h3_a12', 'orig', 'pid', A1, f);
        if (f < 1) etq = 'orig'; else ruta = [MODELO.pid, MC];
        if (f < 0.5) ruta = [MODELO.orig, MC];
        if (st > 1.3) {
          SL.marcar(px, 'h3_a12', m, { solo: ['f_trg', 'f_trg2', 'fp'], a: ap(st, 1.3), etiquetas: true });
          const s = (t * 0.45) % 1;
          SL.pulso(px, scr(m, [[221, 47], [229, 47]]), s, COL.verde);
          SL.pulso(px, scr(m, [[232, 103], [260, 103]]), (s + 0.5) % 1, COL.verde);
        }
        globoT(px, st, 1.8, 60, 176, 'DISPAROS EFECTIVOS: LOS CALCULA\nEL OPERATOR SAFETY LAYER (AREA 9)', SL.ORG.nuevo.c, m.X(190), m.Y(51));
        globoT(px, st, 2.6, 190, 22, 'LOS SWITCHES CRUDOS SIGUEN\nAL DISPLAY, AL LOG Y AL AREA 4', COL.amarillo);
      } else if (paso === 3) {
        const A = { clave: 'h3_a12', v: 'pid', src: A1, id: 'fp' }, B = { clave: 'h3_fp', v: 'pid', src: FP0 };
        const f = fEnt(st);
        if (f < 1) { m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f); }
        else m = SL.panear(px, 'h3_fp', 'pid', FP0, FP1, (st - 3.4) / 1.6);
        if (f > 0.72) ruta = [MODELO.pid, MC, 'SUBSYSTEM'];
        if (st > 3.0 && st < 3.4) SL.globo(px, 8, 178, 'EL FLIGHT PLAN DEL EQUIPO2', COL.amarillo);
        if (st > 5.0) {
          SL.marcar(px, 'h3_fp', m, { solo: ['and', 'f_sa', 'nota'], a: ap(st, 5.0), etiquetas: false });
          const s = (t * 0.4) % 1;
          SL.pulso(px, scr(m, [[264, 121], [292, 121], [292, 107], [332, 103], [358, 106], [404, 106]]), s, COL.amarillo);
          SL.pulso(px, scr(m, [[327, 127], [336, 127], [336, 110], [341, 110]]), (s + 0.5) % 1, SL.ORG.nuevo.c);
        }
        globoT(px, st, 5.4, 6, 22, 'ANTES: SE DETENIA 3 S DESPUES\nDE LAND (FLIGHT_STATE = 3)', COL.amarillo, m.X(325), m.Y(97));
        globoT(px, st, 6.2, 222, 22, 'AHORA: SOLO CON LOS 2\nDRONES EN EL SUELO', SL.ORG.nuevo.c, m.X(350), m.Y(99));
      } else if (paso === 4) {
        const A = { clave: 'h3_a12', v: 'pid', src: A1, id: 'fp' }, B = { clave: 'h3_fp', v: 'pid', src: FP1 };
        const g = clamp(st / 1.2, 0, 0.78);
        if (st < 1.25) { m = SL.salir(px, A, B, g); zoom = SL.zoomTxt(A, 1 - g); if (g < 0.28) ruta = [MODELO.pid, MC, 'SUBSYSTEM']; }
        else m = SL.panear(px, 'h3_a12', 'pid', A1, A2, (st - 1.4) / 1.6);
        if (st > 3.0) {
          const s = (t * 0.4) % 1;
          SL.pulso(px, scr(m, [[199, 174], [212, 174], [212, 191], [237, 195], [332, 195], [383, 195]]), s, COL.teal);
          SL.pulso(px, scr(m, [[241, 195], [241, 231], [290, 231]]), (s + 0.3) % 1, COL.ambar);
          SL.pulso(px, scr(m, [[241, 195], [241, 168], [297, 176]]), (s + 0.6) % 1, COL.amarillo);
          globoT(px, st, 3.2, 200, 24, '14 = 2 X [X Y Z ROLL\nPITCH YAW TRACKING]', COL.teal, m.X(206), m.Y(174));
          globoT(px, st, 3.8, 282, 152, 'DRON 1 > AREA 4', COL.teal);
          globoT(px, st, 4.2, 24, 182, 'DRON 2 > AREA 7', COL.ambar, m.X(291), m.Y(234));
        }
      } else {
        m = SL.ver(px, SL.mundo('h3_a12', 'pid'), A2);
        SL.marcar(px, 'h3_a12', m, { solo: ['opti', 'istrk', 'sel1', 'sel2', 'g_ot2'], a: ap(st, 0.2), etiquetas: false });
        globoT(px, st, 0.8, 6, 26, 'RIGID_BODY_IDS =\nQD2CFG.OPTITRACK.RB_IDS', SL.ORG.mod.c, m.X(150), m.Y(166));
        globoT(px, st, 1.4, 6, 172, 'GOTO OPTITRACK_DATA_QDRONE2', SL.ORG.nuevo.c, m.X(300), m.Y(236));
        globoT(px, st, 2.0, 250, 26, 'ISTRACKING? SIGUE\nEN EL ELEMENTO 7', SL.ORG.mod.c, m.X(273), m.Y(165));
      }
      SL.ventana(px, ruta, {
        zoom, leyenda: paso === 2 || paso === 5 || (paso === 3 && st > 5),
        nueva: paso === 3 && ruta.length === 3 ? clamp((st - 0.3 - T_ENT * 0.72) / 0.6, 0, 1) : 1,
        etiqueta: etq ? 'ORIGINAL EQUIPO2' : 'NUESTRO (DUAL)', etiquetaC: etq ? SL.ORG.orig.c : SL.ORG.nuevo.c,
        modelo: ruta[0],
      });
    },
  });

  // ================================================================ diapositiva 2: areas 4, 3, 5 y 6
  DECK.add({
    seccion: 'Simulink',
    titulo: 'Áreas 3 a 6: consigna, enlace y caja negra',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Área <b>4</b>: <b>Waypoint Trajectories</b> o la Home Pose → <b>Saturation2</b> → <b>Rate Limiter2</b>: la consigna del Equipo2.',
      [1, '<b>Measurement Conditioning</b> igual, pero su bias de altura viene de config (<code>bias_d1</code>).'],
      [3, 'Nuevo: <b>Command Source Switch</b>. Source 0 = consigna de la misión (área 9); 1 = la cadena original, modo <b>MANUAL</b>.'],
      [4, 'Áreas <b>3</b> (enlace), <b>5</b> (loopback) y <b>6</b> (caja negra de 18 valores): <b>sin cambios</b>.'],
    ],
    pasos: 6,
    leyendas: [
      'Paso 0: zoom al área 4, Command Generation',
      'Paso 1: abajo: la pose medida y la Home Pose',
      'Paso 2: así terminaba la consigna en el Equipo2',
      'Paso 3: lo nuevo: Command Source Switch y dos From',
      'Paso 4: área 3, Communication (sin cambios)',
      'Paso 5: área 5, Signal Check (sin cambios)',
      'Paso 6: área 6, Blackbox (sin cambios)',
    ],
    notas: '<p>El área 4 genera la consigna del dron 1. Arriba, Trajectory Enable decide si Waypoint Trajectories recorre sus 9 waypoints (5 s en cada uno, a 1 m de altura) o se queda en Default Position1. Command Enable elige entre esa trayectoria y la Home Pose, que Calculate Home Pose captura al armar (la pose medida más 1 m). Después vienen Saturation2 (±1.5 m en x y y) y Rate Limiter2 (1/3 m/s en x y y, 1/6 m/s en z, 30°/s en yaw).</p>' +
      '<p>Abajo, Measurement Conditioning recibe los 7 valores del dron 1 desde el área 2, les resta el bias de altura, satura y desenrolla el yaw. Es el mismo bloque, solo que el bias ahora es <code>QD2CFG.optitrack.bias_d1</code> (en el original era [0 0 -0.07] fijo). Su copia para el dron 2 vive en el área 7 con <code>bias_d2</code>.</p>' +
      '<p>El único bloque nuevo del área 4 es el Command Source Switch, justo antes de la salida Desired Pose. Con Source = 1 deja pasar la cadena original Waypoint → Saturation2 → Rate Limiter2: es el modo MANUAL del Equipo2, solo con el dron 1. Con Source = 0 (por defecto) pasa Desired_Pose_Mission_QDrone1, la consigna que sale del SETPOINT RATE LIMITER del área 9. El switch de Command Source está en el área 9 y solo cambia en tierra.</p>' +
      '<p>Las áreas 3, 5 y 6 quedaron idénticas: la 3 avisa cuando se pierde el enlace con el dron (solo después de una primera conexión), la 5 manda el timestamp y calcula el loopback (tiempo de ida y vuelta) y la 6 guarda 18 valores en un .mat: pose deseada (4), pose corregida (7), loopback, estado de comunicación, Joystick Signals (4) y Flight Plan. Para el dron 2 y la misión usamos copias y la caja negra nueva del área 10.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, zoom = '100%', ruta = [MODELO.pid, MC], etq = null, ley = false;
      if (paso === 0) {
        const A = { clave: 'mcMapa', v: 'pid', src: MAPA, id: 'a4' }, B = { clave: 'h3_a4', v: 'pid', src: TL };
        const f = fEnt(st); m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
        if (f >= 1) {
          const s = (t * 0.4) % 1;
          SL.pulso(px, scr(m, [[121, 32], [169, 32]]), s, COL.amarillo);
          SL.pulso(px, scr(m, [[266, 61], [276, 61], [276, 92], [288, 92]]), (s + 0.4) % 1, COL.amarillo);
          SL.pulso(px, scr(m, [[253, 130], [288, 130]]), (s + 0.7) % 1, COL.teal);
          globoT(px, st, 3.2, 6, 100, '9 WAYPOINTS, 5 S\nEN CADA UNO', COL.amarillo, m.X(200), m.Y(78));
          globoT(px, st, 3.8, 6, 138, 'COMMAND ENABLE:\nTRAYECTORIA O HOME', COL.teal, m.X(241), m.Y(130));
        }
      } else if (paso === 1) {
        m = SL.panear(px, 'h3_a4', 'pid', TL, BL, st / 1.4);
        if (st > 1.5) {
          SL.marcar(px, 'h3_a4', m, { solo: ['mcond'], a: ap(st, 1.5), etiquetas: false });
          const s = (t * 0.4) % 1;
          SL.pulso(px, scr(m, [[0, 216], [8, 216]]), s, COL.teal);
          SL.pulso(px, scr(m, [[134, 205], [140, 205], [140, 176], [164, 176], [179, 176]]), s, COL.teal);
          SL.pulso(px, scr(m, [[134, 205], [383, 205]]), (s + 0.5) % 1, COL.teal);
          SL.pulso(px, scr(m, [[0, 190], [179, 190]]), (s + 0.3) % 1, COL.amarillo);
        }
        globoT(px, st, 1.9, 150, 26, 'BIAS DE ALTURA DESDE CONFIG:\nQD2CFG.OPTITRACK.BIAS_D1', SL.ORG.mod.c, m.X(100), m.Y(200));
        globoT(px, st, 2.6, 6, 26, 'ARM DEL AREA 1', COL.amarillo, m.X(40), m.Y(188));
        ley = st > 1.5;
      } else if (paso === 2) {
        etq = 'orig'; ruta = [MODELO.orig, MC];
        const sp = SL.mezcla(BL, BR, ease.inout(st / 1.4));
        m = SL.ver(px, SL.mundo('h3_a4', 'pid'), sp);
        verEncima(px, SL.mundo('h3_a4', 'orig'), { x: Math.round(sp.x), y: Math.round(sp.y), w: sp.w, h: sp.h }, ap(st, 0.2, 0.6));
        if (st > 1.5) {
          SL.marcar(px, 'h3_a4', m, { solo: ['sat2', 'rl2'], a: ap(st, 1.5), etiquetas: false, v: 'orig' });
          const s = (t * 0.35) % 1;
          SL.pulso(px, scr(m, [[313, 130], [318, 130], [318, 146], [420, 146], [420, 190], [376, 190], [376, 229], [383, 229]]), s, COL.amarillo, 2, 0.12);
        }
        globoT(px, st, 1.9, 6, 22, 'SATURATION2: +-1.5 M X,Y\nRATE LIMITER2: 1/3 M/S X,Y\n1/6 M/S Z, 30 GRADOS/S YAW', SL.ORG.orig.c, m.X(332), m.Y(138));
        ley = st > 1.5;
      } else if (paso === 3) {
        const f = ap(st, 0.3, 0.8);
        m = mezclaV(px, 'h3_a4', 'orig', 'pid', BR, f);
        if (f < 0.5) { etq = 'orig'; ruta = [MODELO.orig, MC]; }
        if (st > 1.3) {
          SL.marcar(px, 'h3_a4', m, { solo: ['css', 'f_cs', 'f_dpm'], a: ap(st, 1.3), etiquetas: false });
          const s = (t * 0.35) % 1;
          SL.pulso(px, scr(m, [[300, 177], [397, 177], [406, 166], [420, 166], [420, 190], [376, 190], [376, 229], [383, 229]]), s, SL.ORG.nuevo.c);
        }
        globoT(px, st, 1.7, 196, 22, 'SOURCE = 1: MANUAL, LA CADENA\nDEL EQUIPO2 (SOLO DRON 1)', SL.ORG.orig.c, m.X(372), m.Y(150));
        globoT(px, st, 2.4, 6, 165, 'SOURCE = 0: CONSIGNA DE LA\nMISION (AREA 9)', SL.ORG.nuevo.c, m.X(330), m.Y(181));
        ley = st > 1.3;
      } else if (paso === 4) {
        const g = clamp(st / 1.2, 0, 0.78);
        if (st < 1.3) {
          m = SL.salir(px, { clave: 'mcMapa', v: 'pid', src: MAPA, id: 'a4' }, { clave: 'h3_a4', v: 'pid', src: BR }, g);
          zoom = SL.zoomTxt({ clave: 'mcMapa', v: 'pid', src: MAPA, id: 'a4' }, 1 - g);
        } else {
          const A = { clave: 'mcMapa', v: 'pid', src: MAPA, id: 'a3' }, B = { clave: 'h3_a356', v: 'pid', src: V3 };
          const f = fEnt(st, 1.4); m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
          if (f >= 1) {
            SL.marcar(px, 'h3_a356', m, { solo: ['ar3'], a: ap(st, 4.1), etiquetas: true });
            const s = (t * 0.4) % 1;
            SL.pulso(px, scr(m, [[38, 41], [64, 41], [123, 41], [141, 44], [141, 61], [159, 61]]), s, COL.rojo);
            globoT(px, st, 4.5, 140, 178, '1 = SE PERDIO EL ENLACE\n(DESPUES DE CONECTAR)', SL.ORG.orig.c, m.X(200), m.Y(65));
            ley = true;
          }
        }
      } else if (paso === 5) {
        m = SL.panear(px, 'h3_a356', 'pid', V3, V5, st / 1.4);
        if (st > 1.4) {
          SL.marcar(px, 'h3_a356', m, { solo: ['ar5'], a: ap(st, 1.4), etiquetas: true });
          const s = (t * 0.4) % 1;
          SL.pulso(px, scr(m, [[316, 59], [338, 59]]), s, COL.amarillo);
          SL.pulso(px, scr(m, [[309, 81], [336, 81], [353, 77], [359, 77], [359, 102], [375, 102]]), (s + 0.4) % 1, COL.teal);
        }
        globoT(px, st, 1.8, 196, 140, 'LOOPBACK = TIME - ECO\nDEL TIMESTAMP DEL DRON', SL.ORG.orig.c, m.X(356), m.Y(80));
        ley = st > 1.4;
      } else {
        m = SL.panear(px, 'h3_a356', 'pid', V5, V6, st / 1.4);
        if (st > 1.4) {
          SL.marcar(px, 'h3_a356', m, { solo: ['ar6'], a: ap(st, 1.4), etiquetas: true });
          const s = (t * 0.35) % 1;
          [32, 53, 74, 95, 117, 138].forEach((y, i) => SL.pulso(px, scr(m, [[560, y], [653, y], [653, 85], [705, 85]]), (s + i * 0.08) % 1, COL.amarillo));
        }
        globoT(px, st, 1.8, 196, 130, 'LOG DE 18 VALORES (.MAT):\nDESIRED POSE 4, POSE 7,\nLOOPBACK, COMM STATUS,\nJOYSTICK 4, FLIGHT PLAN', SL.ORG.orig.c, m.X(717), m.Y(94));
        globoT(px, st, 2.6, 6, 186, '3, 5 Y 6: SIN CAMBIOS', SL.ORG.orig.c);
        ley = st > 1.4;
      }
      SL.ventana(px, ruta, {
        zoom, leyenda: ley ? (paso >= 4 ? ['orig'] : true) : false,
        etiqueta: etq ? 'ORIGINAL EQUIPO2' : 'NUESTRO (DUAL)', etiquetaC: etq ? SL.ORG.orig.c : SL.ORG.nuevo.c, modelo: ruta[0],
      });
    },
  });
})();
