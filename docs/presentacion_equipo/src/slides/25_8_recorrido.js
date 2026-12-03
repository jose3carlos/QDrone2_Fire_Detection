// 25 Simulink · 8) Cierre de la seccion, "la logica global": el viaje de UNA consigna por los niveles del modelo de
// tierra (OptiTrack -> area 9 -> areas 4/7 -> raiz -> Communication -> dron) y, en paralelo, Python <-> PYTHON BRIDGE.
// Pantalla: Model Browser a la izquierda (arbol modelo > subsistema > area > bloque, con el origen de cada pieza) y el
// diagrama a la derecha. Mundos propios: 'r8_a9' (fila de arriba del area 9, captura dual_pid_mission_control.png) y
// 'r8_com' (interior de Communication QDrone 1 = Communication del Equipo2, leido de equipo2_original/*.slx).
// Fuente de lo que cambio: simulink_qdrone2/construir_modelos.m (construir_tierra, area7, area9) y docs/ARQUITECTURA.md.
(() => {
  const C = SL.C;
  const D = { x: 121, y: 20, w: 263, h: 186 };          // diagrama; x 0..120 es el Model Browser
  const V = (x, y) => ({ x, y, w: D.w, h: D.h });          // vista a escala 1 del tamano del diagrama
  const fase = (st, a, b) => clamp((st - a) / (b - a), 0, 1);
  const P = (m, pts) => pts.map(([x, y]) => [m.X(x), m.Y(y)]);

  // ------------------------------------------------------------------ mundo r8_a9: area 9, fila de arriba (x ~3.2 del mcMapa)
  const B = o => Object.assign({ k: 'blk', c: 'blanco' }, o);
  SL.M.r8_a9 = {
    W: 1102, H: 186,
    els() {
      return [
        { k: 'area', x: 2, y: 2, w: 1098, h: 182, n: '9. MISSION SUPERVISION - 2 QDRONES (PYTHON COMMANDS -> SETPOINTS)' },
        // poses corregidas de OptiTrack (From) -> ROLE & HOME ASSIGNMENT
        { k: 'tag', id: 'fD1', x: 8, y: 31, w: 70, h: 7, dir: 'der', n: 'CORRECTED POSE' }, { k: 'w', p: [[78, 34], [103, 34]] },
        { k: 'tag', id: 'fD2', x: 8, y: 53, w: 78, h: 7, dir: 'der', n: 'CORRECTED POSE D2' }, { k: 'w', p: [[86, 56], [103, 56]] },
        B({ id: 'rh', org: 'nuevo', x: 104, y: 24, w: 168, h: 44, ent: ['POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]'], pe: [10, 32],
          sal: ['POSE QDRONE 1 [4]', 'POSE QDRONE 2 [4]', 'ISTRACKING [2]', 'ROLES & HOMES PREVIEW [8]'], ps: [6, 16, 26, 38], n: 'ROLE & HOME ASSIGNMENT' }),
        { k: 'w', p: [[272, 62], [276, 62], [276, 88], [140, 88], [140, 123], [149, 123]] },
        { k: 'disp', id: 'prev', x: 150, y: 96, w: 30, h: 54, c: 'amarillo', n: 'ROLES & HOMES PREVIEW' },
        { k: 'nota', x: 8, y: 80, c: '#b4b4b4', ct: C.tinta, lin: ['VISTA PREVIA ANTES DE START:', 70, 62, 74, 40] },
        // R&H -> MISSION SUPERVISOR
        { k: 'w', p: [[272, 30], [302, 30], [302, 48], [339, 48]] },
        { k: 'w', p: [[272, 40], [296, 40], [296, 68], [339, 68]] },
        { k: 'w', p: [[272, 50], [290, 50], [290, 88], [339, 88]] },
        // R&H -> SEPARATION GUARD (por arriba)
        { k: 'pto', x: 280, y: 30 }, { k: 'w', p: [[280, 30], [280, 5], [616, 5], [616, 30], [625, 30]] },
        { k: 'pto', x: 286, y: 40 }, { k: 'w', p: [[286, 40], [286, 8], [610, 8], [610, 46], [625, 46]] },
        B({ id: 'clk', x: 304, y: 17, w: 18, h: 9, n: 'MISSION CLOCK', nArriba: true }), { k: 'w', p: [[322, 22], [339, 22]] },
        { k: 'tag', id: 'fPy', x: 240, y: 111, w: 96, h: 7, dir: 'der', n: 'PYTHON COMMANDS MERGED' }, { k: 'w', p: [[336, 114], [339, 114]] },
        { k: 'cte', x: 316, y: 132, w: 14, h: 8, s: '0' }, { k: 'w', p: [[330, 136], [339, 136]] },
        { k: 'txt', s: 'ONBOARD STATUS N/A (PID)', x: 330, y: 143, al: 'right' },
        B({ id: 'sup', org: 'nuevo', x: 340, y: 14, w: 162, h: 150, n: 'MISSION SUPERVISOR',
          ent: ['TIME (S)', 'POSE QDRONE 1 [4]', 'POSE QDRONE 2 [4]', 'ISTRACKING [2]', 'PYTHON CMD [32]', 'ONBOARD STATUS [4]'], pe: [8, 34, 54, 74, 100, 122],
          sal: ['SETPOINT QDRONE 1 [4]', 'SETPOINT QDRONE 2 [4]', 'GUARD CONTEXT [7]', 'MISSION INFO [40]', 'MISSION STATE', 'CMD QD1 [3]', 'CMD QD2 [3]'], ps: [10, 28, 46, 64, 82, 104, 124] }),
        { k: 'w', p: [[503, 78], [509, 78]] }, { k: 'tag', x: 510, y: 75, w: 58, h: 7, dir: 'izq', n: 'MISSION INFO' },
        { k: 'w', p: [[503, 96], [515, 96]] }, { k: 'disp', x: 516, y: 92, w: 26, h: 9, c: 'amarillo', n: 'MISSION STATE' },
        { k: 'w', p: [[503, 118], [513, 118], [513, 183]], flecha: false }, { k: 'w', p: [[503, 138], [519, 138], [519, 183]], flecha: false },
        // MISSION SUPERVISOR -> SEPARATION GUARD
        { k: 'w', p: [[503, 24], [586, 24], [586, 62], [625, 62]] },
        { k: 'w', p: [[503, 42], [580, 42], [580, 78], [625, 78]] },
        { k: 'w', p: [[503, 60], [574, 60], [574, 94], [625, 94]] },
        B({ id: 'grd', org: 'nuevo', x: 626, y: 22, w: 140, h: 84, n: 'SEPARATION GUARD',
          ent: ['POSE QD1 [4]', 'POSE QD2 [4]', 'SP QD1 [4]', 'SP QD2 [4]', 'GUARD CONTEXT [7]'], pe: [8, 24, 40, 56, 72],
          sal: ['SAFE SP QD1 [4]', 'SAFE SP QD2 [4]', 'GUARD ACTIVE'], ps: [14, 42, 66] }),
        { k: 'w', p: [[767, 88], [772, 88], [772, 140], [781, 140]] }, { k: 'disp', x: 782, y: 136, w: 26, h: 9, c: 'amarillo', n: 'GUARD ACTIVE' },
        // SEPARATION GUARD -> SETPOINT RATE LIMITER QDRONE 1 / 2 -> Goto Desired Pose
        { k: 'w', p: [[767, 36], [796, 36], [796, 32], [835, 32]] },
        { k: 'w', p: [[767, 64], [802, 64], [802, 102], [835, 102]] },
        B({ x: 812, y: 18, w: 14, h: 8 }), { k: 'w', p: [[826, 22], [835, 22]] },
        { k: 'tag', x: 798, y: 39, w: 34, h: 7, dir: 'der' }, { k: 'w', p: [[832, 42], [835, 42]] },
        { k: 'tag', x: 798, y: 49, w: 34, h: 7, dir: 'der' }, { k: 'w', p: [[832, 52], [835, 52]] },
        B({ x: 812, y: 88, w: 14, h: 8 }), { k: 'w', p: [[826, 92], [835, 92]] },
        { k: 'tag', x: 806, y: 109, w: 26, h: 7, dir: 'der' }, { k: 'w', p: [[832, 112], [835, 112]] },
        { k: 'tag', x: 806, y: 119, w: 26, h: 7, dir: 'der' }, { k: 'w', p: [[832, 122], [835, 122]] },
        B({ id: 'rl1', org: 'nuevo', x: 836, y: 14, w: 146, h: 46, n: 'SETPOINT RATE LIMITER QDRONE 1',
          ent: ['TIME (S)', 'SETPOINT [4]', 'TRIGGERS [4]', 'MISSION INFO [40]'], pe: [8, 18, 28, 38], sal: ['DESIRED POSE [4]'], ps: [23] }),
        B({ id: 'rl2', org: 'nuevo', x: 836, y: 84, w: 146, h: 46, n: 'SETPOINT RATE LIMITER QDRONE 2',
          ent: ['TIME (S)', 'SETPOINT [4]', 'TRIGGERS [4]', 'MISSION INFO [40]'], pe: [8, 18, 28, 38], sal: ['DESIRED POSE [4]'], ps: [23] }),
        { k: 'w', p: [[983, 37], [989, 37]], bus: true }, { k: 'tag', id: 'g1', x: 990, y: 34, w: 106, h: 7, dir: 'izq', n: 'DESIRED POSE MISSION QD1' },
        { k: 'w', p: [[983, 107], [989, 107]], bus: true }, { k: 'tag', id: 'g2', x: 990, y: 104, w: 106, h: 7, dir: 'izq', n: 'DESIRED POSE QDRONE2' },
      ];
    },
  };
  // r8_a9 dentro de mcMapa (area 9): x_mc = 27.9 + 0.309 x, y_mc = 300.3 + 0.309 y (ajustado a ROLE & HOME y a los RATE LIMITER)
  const K9 = 0.309, enMC = v => ({ x: 27.9 + v.x * K9, y: 300.3 + v.y * K9, w: v.w * K9, h: v.h * K9 });
  const ZOOM9 = Math.round(100 / K9) + '%';

  // ------------------------------------------------------------------ mundo r8_com: dentro de Communication QDrone 1
  // = Communication del Equipo2 (QD2_MissionCtrl_NoJoystick_2021a.slx, system_3974): Data In, Constant, Model Argument
  // (URI_Host), Stream Server, String Display, 2 Terminator, Detect Communication loss y 2 Outport. Escala ~0.37.
  SL.M.r8_com = {
    W: 263, H: 186,
    els() {
      return [
        { k: 'port', id: 'din', x: 28, y: 23, s: '1', n: 'DATA IN' }, { k: 'w', p: [[37, 26], [89, 26]] },
        { k: 'cte', x: 52, y: 46, w: 9, h: 7, s: '1' }, { k: 'w', p: [[61, 49], [89, 49]] },
        B({ id: 'arg', org: 'orig', c: 'q', x: 16, y: 56, w: 31, h: 38, sal: [''], n: 'MODEL ARGUMENT' }),
        { k: 'w', p: [[48, 75], [56, 75]], flecha: false }, { k: 'pto', x: 56, y: 75 },
        { k: 'w', p: [[56, 75], [56, 72], [89, 72]] }, { k: 'w', p: [[56, 75], [56, 115], [74, 115]] },
        B({ id: 'ss', org: 'orig', c: 'q', x: 90, y: 14, w: 37, h: 70, ent: ['', '', ''], pe: [12, 35, 58], sal: ['', '', '', '', ''], ps: [7, 21, 35, 49, 63], n: 'STREAM SERVER' }),
        B({ id: 'sdisp', x: 75, y: 106, w: 67, h: 18, ent: [''], n: 'STRING DISPLAY' }),
        { k: 'w', p: [[128, 49], [135, 49]] }, { k: 'op', x: 136, y: 46, w: 5, h: 6 },
        { k: 'w', p: [[128, 77], [135, 77]] }, { k: 'op', x: 136, y: 74, w: 5, h: 6 },
        { k: 'w', p: [[128, 21], [155, 21]] }, { k: 'w', p: [[128, 35], [155, 35]] },
        B({ id: 'det', org: 'orig', x: 156, y: 12, w: 56, h: 30, ent: ['', ''], pe: [9, 23], sal: [''], n: 'DETECT COMMUNICATION LOSS', nArriba: true }),
        { k: 'w', p: [[213, 27], [227, 27]] }, { k: 'port', id: 'oci', x: 228, y: 24, s: '1', n: 'COMMUNICATION\nISSUE (0,1)' },
        { k: 'w', p: [[128, 63], [227, 63]] }, { k: 'port', id: 'ots', x: 228, y: 60, s: '2', n: 'TIMESTAMP\nRECEIVED (S)' },
        { k: 'nota', x: 6, y: 140, c: '#b4b4b4', ct: C.tinta, lin: ['ARGUMENT (-URI_HOST) IS SET AT', 'THE MEX-FILE ARGUMENTS ...', 84, 'TCPIP://LOCALHOST:18001'] },
      ];
    },
  };

  // ------------------------------------------------------------------ Model Browser (arbol de jerarquia)
  // l = nivel; ic: 'mdl' modelo, 'ss' subsistema, 'ar' area (en el Model Browser real las areas NO aparecen), 'lib' bloque de libreria
  const ARBOL = [
    { id: 'root', l: 0, ic: 'mdl', org: 'mod', n: 'QD2_MISSIONCTRL_DUAL_PID', cuenta: true },
    { id: 'mc', l: 1, ic: 'ss', org: 'mod', n: 'MISSION CONTROL QDRONE POSITION CONTROL', cuenta: true },
    { id: 'a1', l: 2, ic: 'ar', org: 'mod', n: '1. JOYSTICK INTERFACE', cuenta: true },
    { id: 'a2', l: 2, ic: 'ar', org: 'mod', n: '2. LOCALIZATION', cuenta: true },
    { id: 'a3', l: 2, ic: 'ar', org: 'orig', n: '3. COMMUNICATION', cuenta: true },
    { id: 'a4', l: 2, ic: 'ar', org: 'mod', n: '4. COMMAND GENERATION', cuenta: true },
    { id: 'a5', l: 2, ic: 'ar', org: 'orig', n: '5. SIGNAL CHECK', cuenta: true },
    { id: 'a6', l: 2, ic: 'ar', org: 'orig', n: '6. BLACKBOX', cuenta: true },
    { id: 'a7', l: 2, ic: 'ar', org: 'nuevo', n: '7. LOCALIZATION QD2', cuenta: true },
    { id: 'a8', l: 2, ic: 'ar', org: 'nuevo', n: '8. COMM/CHECK/FP QD2', cuenta: true },
    { id: 'a9', l: 2, ic: 'ar', org: 'nuevo', n: '9. MISSION SUPERVISION', cuenta: true },
    { id: 'rh', l: 3, ic: 'lib', org: 'nuevo', n: 'ROLE & HOME ASSIGNMENT' },
    { id: 'sup', l: 3, ic: 'lib', org: 'nuevo', n: 'MISSION SUPERVISOR' },
    { id: 'grd', l: 3, ic: 'lib', org: 'nuevo', n: 'SEPARATION GUARD' },
    { id: 'rl', l: 3, ic: 'lib', org: 'nuevo', n: 'SETPOINT RATE LIMITER X2' },
    { id: 'osl', l: 3, ic: 'lib', org: 'nuevo', n: 'OPERATOR SAFETY LAYER' },
    { id: 'mrg', l: 3, ic: 'lib', org: 'nuevo', n: 'OPERATOR COMMAND MERGE' },
    { id: 'a10', l: 2, ic: 'ar', org: 'nuevo', n: '10. TELEMETRY & BLACKBOX', cuenta: true },
    { id: 'c1', l: 1, ic: 'ss', org: 'orig', n: 'COMMUNICATION QDRONE 1', cuenta: true },
    { id: 'c2', l: 1, ic: 'ss', org: 'nuevo', n: 'COMMUNICATION QDRONE 2', cuenta: true },
    { id: 'pb', l: 1, ic: 'ss', org: 'nuevo', n: 'PYTHON BRIDGE', cuenta: true },
    { id: 'dr', l: 0, ic: 'mdl', org: 'orig', n: 'QD2_DRONESTACK_PID_2021A', cuenta: true },
    { id: 'sc', l: 1, ic: 'ss', org: 'orig', n: 'COMMUNICATION (A BORDO)' },
  ];
  const CUENTA = { orig: 0, mod: 0, nuevo: 0 };
  ARBOL.forEach(r => { if (r.cuenta) CUENTA[r.org]++; });
  const TINTE = { orig: 'rgba(79,124,255,0.16)', mod: 'rgba(255,157,28,0.18)', nuevo: 'rgba(19,196,138,0.18)' };
  const BW = 120, FILA = 7, Y0 = D.y + 11;
  const filaY = id => Y0 + ARBOL.findIndex(r => r.id === id) * FILA;

  function browser(px, est, tinte, cuentaA) {
    px.rect(0, D.y, BW, D.h, '#f7f8fa'); px.rect(BW, D.y, 1, D.h, '#b5bccb');
    px.rect(0, D.y, BW, 9, '#e3e7ee'); px.rect(0, D.y + 9, BW, 1, '#c3c9d6');
    SL.t3(px, 'MODEL HIERARCHY', 4, D.y + 2, '#3a3f4a');
    ARBOL.forEach((r, i) => {
      const y = Y0 + i * FILA, x0 = 4 + r.l * 5;
      if (tinte > 0) { const ga = px.ctx.globalAlpha; px.ctx.globalAlpha = tinte; px.rect(1, y - 1, BW - 2, FILA, TINTE[r.org]); px.ctx.globalAlpha = ga; }
      if (r.id === est.cur) px.rect(1, y - 1, BW - 2, FILA, '#b9d4ff');
      else if (tinte <= 0 && est.vis.has(r.id)) px.rect(1, y - 1, BW - 2, FILA, '#fff0a0');
      const c = SL.ORG[r.org].c;
      if (r.ic === 'ar') { px.rect(x0, y, 5, 5, '#ececec'); px.box(x0, y, 5, 5, c); }
      else if (r.ic === 'mdl') { px.rect(x0, y, 5, 5, c); px.rect(x0 + 1, y + 1, 3, 1, '#fff'); px.box(x0, y, 5, 5, '#333'); }
      else { px.rect(x0, y, 5, 5, c); px.box(x0, y, 5, 5, r.ic === 'lib' ? c : '#333'); }
      let s = r.n; const max = Math.floor((BW - 2 - (x0 + 7)) / 4);
      if (s.length > max) s = s.slice(0, max - 2) + '..';
      SL.t3(px, s, x0 + 7, y, r.ic === 'lib' ? '#3c4250' : '#16181d');
    });
    if (cuentaA > 0) { // conteo de piezas (sin los bloques de libreria ni el Communication de a bordo)
      const ga = px.ctx.globalAlpha; px.ctx.globalAlpha = cuentaA;
      const y = D.y + D.h - 14; px.rect(0, y - 1, BW, 15, '#eef1f6'); px.rect(0, y - 2, BW, 1, '#c3c9d6');
      const n = k => Math.round(CUENTA[k] * clamp(cuentaA * 1.4, 0, 1));
      px.rect(4, y + 1, 4, 4, SL.ORG.orig.c); SL.t3(px, n('orig') + ' DEL EQUIPO2 SIN CAMBIOS', 11, y, '#222');
      px.rect(4, y + 8, 4, 4, SL.ORG.mod.c); let x = 11 + SL.t3(px, n('mod') + ' CAMBIADOS', 11, y + 7, '#222') + 6;
      px.rect(x, y + 8, 4, 4, SL.ORG.nuevo.c); SL.t3(px, n('nuevo') + ' NUEVOS', x + 7, y + 7, '#222');
      px.ctx.globalAlpha = ga;
    }
  }
  // fila actual (azul) y filas por donde ya paso la consigna (amarillo), segun paso y segundo
  function arbol(paso, st) {
    const vis = new Set(['root']); let cur = 'root';
    const pasa = (...ids) => ids.forEach(i => vis.add(i));
    const fin = () => ({ cur, vis });
    if (paso === 0) { if (st >= 0.3 + 2.6 * 0.72) { cur = 'mc'; pasa('mc'); } if (st >= 3.1) { cur = 'a2'; pasa('a2'); } if (st >= 3.9) pasa('a7'); return fin(); }
    pasa('mc', 'a2', 'a7');
    if (paso === 1) { cur = 'a2'; if (st >= 1.0) { cur = 'a9'; pasa('a9'); } if (st >= 3.0) { cur = 'rh'; pasa('rh'); } if (st >= 4.4) { cur = 'sup'; pasa('sup'); } if (st >= 5.0) pasa('pb', 'mrg'); return fin(); }
    pasa('a9', 'rh', 'sup', 'pb', 'mrg');
    if (paso === 2) { cur = 'sup'; if (st >= 1.2) { cur = 'grd'; pasa('grd'); } if (st >= 3.2) { cur = 'rl'; pasa('rl'); } return fin(); }
    pasa('grd', 'rl');
    if (paso === 3) { cur = 'a9'; if (st >= 1.6) cur = 'a7'; if (st >= 3.4) { cur = 'a4'; pasa('a4'); } return fin(); }
    pasa('a4');
    if (paso === 4) { cur = 'mc'; if (st >= 1.3) cur = 'root'; if (st >= 2.4) { cur = 'c1'; pasa('c1'); } if (st >= 3.0) pasa('c2'); return fin(); }
    pasa('c1', 'c2');
    if (paso === 5) { cur = 'c1'; if (st >= 4.0) { cur = 'sc'; pasa('dr', 'sc'); } return fin(); }
    pasa('dr', 'sc');
    cur = st >= 2.0 ? 'pb' : 'c1';
    return fin();
  }

  // ------------------------------------------------------------------ utilidades locales
  // copia src (mundo) a dst SIN pintar blanco antes (para fundir un mundo sobre otro)
  function capa(px, cv, src, dst, a) {
    if (a <= 0) return;
    const ctx = px.ctx; ctx.save(); ctx.beginPath(); ctx.rect(dst.x, dst.y, dst.w, dst.h); ctx.clip();
    ctx.globalAlpha = a; ctx.imageSmoothingEnabled = false;
    const k = dst.w / src.w;
    let sx = src.x, sy = src.y, sw = src.w, sh = src.h, dx = dst.x, dy = dst.y, dw = dst.w, dh = dst.h;
    if (sx < 0) { dx -= sx * k; dw += sx * k; sw += sx; sx = 0; }
    if (sy < 0) { dy -= sy * k; dh += sy * k; sh += sy; sy = 0; }
    if (sx + sw > cv.width) { const d = sx + sw - cv.width; sw -= d; dw -= d * k; }
    if (sy + sh > cv.height) { const d = sy + sh - cv.height; sh -= d; dh -= d * k; }
    if (sw > 0 && sh > 0) ctx.drawImage(cv, sx, sy, sw, sh, Math.round(dx), Math.round(dy), Math.round(dw), Math.round(dh));
    ctx.restore();
  }
  // zoom continuo entre un mundo de afuera (O: clave, v, src, rect = lo que ocupa el de adentro) y uno de adentro (I: clave, v, src).
  // f = 0 muestra O.src; f = 1 muestra I.src. Sin cursor: es un acercamiento (areas) o la salida por la ruta.
  function zoomEntre(px, O, I, f) {
    const R = SL.aspecto(O.rect, D, 1);
    const so = SL.mezcla(O.src, R, ease.inout(clamp(f / 0.85, 0, 1)));
    const mO = SL.ver(px, SL.mundo(O.clave, O.v), so, D);
    const a = clamp((f - 0.45) / 0.4, 0, 1);
    let mI = null;
    if (a > 0) {
      const s = I.src.w / R.w;
      const si = { x: I.src.x + (so.x - R.x) * s, y: I.src.y + (so.y - R.y) * s, w: so.w * s, h: so.h * s };
      capa(px, SL.mundo(I.clave, I.v), si, D, a); mI = SL.mapa(si, D);
    }
    return { m: a >= 1 ? mI : mO, mO, mI, zoom: a >= 0.5 ? (I.zoom || '100%') : Math.round(100 * D.w / so.w) + '%' };
  }
  // salto Goto -> From: no es cable; linea punteada que avanza (p 0..1) con el pulso en la punta
  function salto(px, a, b, p, c) {
    if (p <= 0) return;
    const q = [lerp(a[0], b[0], p), lerp(a[1], b[1], p)];
    px.line(a[0], a[1], q[0], q[1], c, 2);
    if (p < 1) SL.pulso(px, [a, q], 1, c);
  }
  // cursor que hace clic en el primer tramo de la ruta (subir de nivel); g 0..1
  function clicRuta(px, g) {
    if (g <= 0 || g >= 1) return;
    const x = lerp(300, 46, ease.out(g / 0.6)), y = lerp(150, 15, ease.out(g / 0.6));
    if (g > 0.6) SL.clic(px, 46, 15, (g - 0.6) / 0.4);
    SL.cursor(px, Math.round(x), Math.round(y));
  }
  const loop = (t, per, off = 0) => ((t / per) + off) % 1;

  // vistas
  const RZ0 = V(46, 0), RZ = V(46, 66);                                  // raiz
  const M0 = V(0, 30), M9 = V(15, 262), M7 = V(105, 200), M4 = V(105, 20); // mcMapa
  const A1 = V(10, 0), A2 = V(240, 0), A3 = V(552, 0), A4 = V(834, 0);      // r8_a9
  const CM = V(0, 0);                                                    // r8_com
  const RUTA0 = ['QD2_MISSIONCTRL_DUAL_PID'];
  const RUTA1 = [...RUTA0, 'MISSION CONTROL QDRONE POSITION CONTROL'];
  const RUTAC = [...RUTA0, 'COMMUNICATION QDRONE 1'];
  const rMC = SL.rectDe('raiz', 'mc', 'pid'), rC1 = SL.rectDe('raiz', 'com1', 'pid');

  DECK.add({
    seccion: 'Simulink',
    titulo: 'La lógica global: el viaje de una consigna',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Sigamos <b>una consigna</b> por todos los niveles. Empieza con la pose de <b>OptiTrack</b> (áreas 2 y 7).',
      [1, 'Área 9 (nueva): <b>ROLE & HOME</b> y el <b>MISSION SUPERVISOR</b> deciden a dónde ir, con los comandos de Python.'],
      [2, '<b>SEPARATION GUARD</b> y <b>SETPOINT RATE LIMITER</b> la hacen segura; las áreas 4 y 7 la llevan al paquete de <b>16 doubles</b>.'],
      [4, 'En la raíz, <b>Communication</b> (:18001) y su copia (:18002) la mandan por TCP al <b>binario del Equipo2</b> a bordo.'],
      [6, '<b>Del Equipo2:</b> raíz, áreas 1-6, Communication y el dron. <b>Nuevo:</b> áreas 7-10, Communication QDrone 2 y PYTHON BRIDGE.'],
    ],
    pasos: 6,
    leyendas: [
      'Paso 0: doble clic en MISSION CONTROL; todo empieza en OptiTrack',
      'Paso 1: área 9: ROLE & HOME y el MISSION SUPERVISOR deciden',
      'Paso 2: SEPARATION GUARD y SETPOINT RATE LIMITER la vuelven segura',
      'Paso 3: cada dron recibe su Desired Pose (áreas 7 y 4)',
      'Paso 4: de vuelta en la raíz: el bus de 16 doubles de cada dron',
      'Paso 5: Communication la manda por TCP; a bordo, el binario del Equipo2',
      'Paso 6: en paralelo, Python ↔ PYTHON BRIDGE, y el conteo final',
    ],
    notas: '<p>Para cerrar la sección seguimos una sola consigna (la posición deseada de un dron) por todos los niveles de <code>QD2_MissionCtrl_Dual_PID</code>. A la izquierda va el Model Browser: el renglón azul es dónde estamos y los amarillos, por dónde ya pasó. El color del icono dice el origen: azul del Equipo2 sin cambios, naranja del Equipo2 con cambios, verde nuestro. Ojo: en el Model Browser real las áreas no aparecen, porque son recuadros de anotación y no subsistemas; aquí las pusimos para ubicarnos (y por eso a las áreas no se les da doble clic: solo hacemos zoom).</p>' +
      '<p>Todo empieza dentro de MISSION CONTROL, en el área 2: OptiTrack Trackables lee a 100 Hz los dos rigid bodies (14 valores); los 7 del dron 1 siguen el camino original y los 7 del dron 2 se van por un Goto al área 7. Las líneas punteadas son saltos Goto/From: no hay cable, la señal reaparece en el From con el mismo nombre. En el área 9, ROLE & HOME ASSIGNMENT separa la pose de cada dron (el de menor x es el explorador) y el MISSION SUPERVISOR, la máquina de estados de la misión, decide la consigna de cada uno con los comandos de la estación (START, PAUSE, RESUME, ABORT, LAND ALL y objetivos), que llegan por el PYTHON BRIDGE y pasan por el OPERATOR COMMAND MERGE.</p>' +
      '<p>Antes de salir del área 9 la consigna pasa por el SEPARATION GUARD, que nunca deja a un dron encima del otro (0.9 m en horizontal por defecto), y por el SETPOINT RATE LIMITER, que la limita por norma (1/3 m/s en x, y) para que los drones vayan en línea recta y no en L. Luego cada dron toma su camino: el dron 2 se empaqueta en el área 7 con un Mux de 16 doubles igual al del dron 1 y se va por el Goto global QDrone2_Data_In; el dron 1 pasa por el Command Source Switch del área 4 (0 = misión, 1 = waypoints del Equipo2) y sale por el puerto 4, Desired Pose, como en el original.</p>' +
      '<p>En la raíz, el bus de 16 doubles entra a Communication QDrone 1, el Stream Server del Equipo2 en el 18001, y su copia Communication QDrone 2 usa el 18002. En la Jetson, el binario del Equipo2 (sin cambios en PID) llama a la PC con su Stream Client y regresa un solo double: el eco del reloj. En paralelo, el TELEMETRY PACK del área 10 manda 64 doubles a la estación y la estación manda 32 de comandos, todo por el PYTHON BRIDGE en el 18700. Conteo: del Equipo2 son la raíz, MISSION CONTROL, las áreas 1 a 6, Communication y el binario a bordo (5 sin cambios y 5 con cambios); lo nuevo son las áreas 7 a 10, Communication QDrone 2 y el PYTHON BRIDGE, más los bloques de la librería QD2_Mission_Lib. En MPC además cambia Communication QDrone 1 (24 doubles de ida, 8 de vuelta), STACKING INFO sustituye al SEPARATION GUARD y a bordo va QD2_DroneStack_MPC.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m = null, ruta = RUTA1, nueva = 1, zoom = '100%';
      const post = [], arriba = [];                      // globos (encima del Model Browser) y cursor (encima de la ventana)
      const glob = (...a) => post.push(() => SL.globo(px, ...a));
      const verde = SL.ORG.nuevo.c, azul = SL.ORG.orig.c, nar = SL.ORG.mod.c;

      if (paso === 0) {
        // raiz -> doble clic en MISSION CONTROL -> area 2 (OptiTrack)
        const A = { clave: 'raiz', v: 'pid', src: RZ0, id: 'mc' }, Bm = { clave: 'mcMapa', v: 'pid', src: M0 };
        const f = fase(st, 0.3, 2.9);
        m = SL.entrar(px, A, Bm, f, D); zoom = SL.zoomTxt(A, f, D);
        if (f < 0.72) ruta = RUTA0; else nueva = fase(f, 0.72, 1);
        if (st >= 3.1) {
          const opti = { x: 60, y: 104, w: 34, h: 20 };
          SL.contorno(px, m.R(opti), 'mod', fase(st, 3.1, 3.5), true);
          const s = st < 4.4 ? fase(st, 3.4, 4.4) : loop(t, 2.2);
          SL.pulso(px, P(m, [[94, 113], [184, 113]]), s, COL.teal, 2, 0.14);
          SL.pulso(px, P(m, [[94, 117], [106, 117], [106, 130], [135, 130]]), s, COL.teal, 1);
          if (st >= 3.6) glob(196, 150, 'OPTITRACK: 2 RIGID BODIES\n14 VALORES A 100 HZ', nar, m.X(77), m.Y(124) + 3);
          if (st >= 4.2) glob(260, 48, 'DRON 1: AREA 4\nDRON 2: GOTO\nAL AREA 7', COL.teal, m.X(150), m.Y(118));
        }
      } else if (paso === 1) {
        // bajamos al area 9 y nos acercamos (no es subsistema: es zoom), luego ROLE & HOME -> SUPERVISOR
        if (st < 1.5) { m = SL.panear(px, 'mcMapa', 'pid', M0, M9, st / 1.5, D); }
        else if (st < 2.9) {
          const z = zoomEntre(px, { clave: 'mcMapa', v: 'pid', src: M9, rect: enMC(A1) }, { clave: 'r8_a9', v: 'pid', src: A1, zoom: ZOOM9 }, fase(st, 1.5, 2.9));
          m = z.m; zoom = z.zoom;
        } else {
          zoom = ZOOM9;
          const cv = SL.mundo('r8_a9');
          const fp = fase(st, 4.4, 6.0);
          m = SL.ver(px, cv, SL.mezcla(A1, A2, ease.inout(fp)), D);
          const s1 = st < 6.6 ? fase(st, 3.0, 4.2) : loop(t, 2.4);
          SL.pulso(px, P(m, [[30, 34], [103, 34]]), s1, COL.teal, 2, 0.15);
          SL.pulso(px, P(m, [[30, 56], [103, 56]]), s1, COL.teal, 2, 0.15);
          if (st >= 4.0) SL.contorno(px, m.R(SL.rectDe('r8_a9', 'rh')), 'nuevo', fase(st, 4.0, 4.4) * (st < 5.4 ? 1 : 0.5), st < 5.4);
          const s2 = st < 6.6 ? fase(st, 4.4, 5.9) : loop(t, 2.4, 0.4);
          SL.pulso(px, P(m, [[272, 30], [302, 30], [302, 48], [339, 48]]), s2, COL.teal, 1);
          SL.pulso(px, P(m, [[272, 40], [296, 40], [296, 68], [339, 68]]), s2, COL.teal, 1);
          SL.pulso(px, P(m, [[272, 50], [290, 50], [290, 88], [339, 88]]), s2, COL.teal, 1);
          if (st >= 5.0) SL.pulso(px, P(m, [[246, 114], [339, 114]]), st < 6.6 ? fase(st, 5.0, 6.0) : loop(t, 2.4, 0.7), COL.ambar, 2, 0.15);
          if (st >= 5.9) SL.contorno(px, m.R(SL.rectDe('r8_a9', 'sup')), 'nuevo', fase(st, 5.9, 6.3), true);
          if (st >= 3.4 && st < 4.6) glob(160, 150, 'ROLE Y HOME ASSIGNMENT:\nEL DE MENOR X EXPLORA', verde, m.X(188), m.Y(70));
          if (st >= 6.2) {
            glob(128, 172, 'START, PAUSE, ABORT\nY OBJETIVOS (PYTHON)', COL.ambar, m.X(300), m.Y(117));
            glob(126, 40, 'MISSION\nSUPERVISOR:\nFSM DE LA\nMISION', verde, m.X(340), m.Y(60));
          }
        }
      } else if (paso === 2) {
        zoom = ZOOM9;
        const cv = SL.mundo('r8_a9');
        const src = st < 2.6 ? SL.mezcla(A2, A3, ease.inout(fase(st, 0, 1.6))) : SL.mezcla(A3, A4, ease.inout(fase(st, 2.6, 4.2)));
        m = SL.ver(px, cv, src, D);
        const s1 = fase(st, 0.1, 1.6), lp = st > 5.2;
        const s1b = lp ? loop(t, 2.6) : s1;
        SL.pulso(px, P(m, [[503, 24], [586, 24], [586, 62], [625, 62]]), s1b, COL.teal, 1);
        SL.pulso(px, P(m, [[503, 42], [580, 42], [580, 78], [625, 78]]), s1b, COL.teal, 1);
        SL.pulso(px, P(m, [[503, 60], [574, 60], [574, 94], [625, 94]]), s1b, COL.teal, 1);
        if (st >= 1.4) SL.contorno(px, m.R(SL.rectDe('r8_a9', 'grd')), 'nuevo', fase(st, 1.4, 1.8) * (st < 2.6 ? 1 : 0.5), st < 2.6);
        if (st >= 1.8 && st < 2.8) glob(128, 152, 'SEPARATION GUARD: NUNCA UNO\nENCIMA DEL OTRO (0.9 M)', verde, m.X(696), m.Y(112));
        const s2 = lp ? loop(t, 2.6, 0.5) : fase(st, 2.6, 3.7);
        SL.pulso(px, P(m, [[767, 36], [796, 36], [796, 32], [835, 32]]), s2, COL.teal, 1);
        SL.pulso(px, P(m, [[767, 64], [802, 64], [802, 102], [835, 102]]), s2, COL.teal, 1);
        const s3 = lp ? loop(t, 2.6, 0.8) : fase(st, 3.8, 4.6);
        SL.pulso(px, P(m, [[983, 37], [990, 37]]), s3, COL.teal, 1);
        SL.pulso(px, P(m, [[983, 107], [990, 107]]), s3, COL.teal, 1);
        if (st >= 4.2) {
          SL.contorno(px, m.R(SL.rectDe('r8_a9', 'rl1')), 'nuevo', fase(st, 4.2, 4.6), false);
          SL.contorno(px, m.R(SL.rectDe('r8_a9', 'rl2')), 'nuevo', fase(st, 4.2, 4.6), false);
        }
        if (st >= 4.6) {
          SL.contorno(px, m.R(SL.rectDe('r8_a9', 'g1')), 'nuevo', fase(st, 4.6, 5.0), false);
          SL.contorno(px, m.R(SL.rectDe('r8_a9', 'g2')), 'nuevo', fase(st, 4.6, 5.0), false);
          glob(126, 162, 'POR NORMA: EN RECTA,\n1/3 M/S EN X,Y', verde, m.X(909), m.Y(137));
        }
      } else if (paso === 3) {
        // salimos del zoom del area 9; el dron 2 va al area 7 y el dron 1 al area 4
        if (st < 1.6) {
          const z = zoomEntre(px, { clave: 'mcMapa', v: 'pid', src: M7, rect: enMC(A4) }, { clave: 'r8_a9', v: 'pid', src: A4, zoom: ZOOM9 }, 1 - fase(st, 0, 1.6));
          m = z.mO; zoom = z.zoom;
        } else {
          m = SL.panear(px, 'mcMapa', 'pid', M7, M4, fase(st, 3.4, 4.8), D);
          // dron 2: Goto Desired Pose QDrone2 (area 9) -> From (area 7) -> Mux QDrone 2 -> Goto QDrone2_Data_In
          const p2 = fase(st, 1.6, 2.4);
          salto(px, [m.X(334), m.Y(333)], [m.X(150), m.Y(258)], p2, COL.teal);
          if (st >= 2.4) {
            SL.pulso(px, P(m, [[150, 258], [176, 258]]), st < 6 ? fase(st, 2.4, 2.8) : loop(t, 2), COL.teal, 1);
            SL.pulso(px, P(m, [[179, 249], [205, 249]]), st < 6 ? fase(st, 2.8, 3.2) : loop(t, 2, 0.5), COL.teal, 2, 0.2);
            SL.contorno(px, m.R({ x: 177, y: 227, w: 2, h: 44 }), 'nuevo', fase(st, 2.6, 3.0), false);
            if (st < 3.6) glob(196, 150, 'AREA 7: MUX QDRONE 2\n= 16 DOUBLES', verde, m.X(178), m.Y(258));
          }
          // dron 1: Goto Desired Pose Mission QD1 (area 9) -> From (area 4) -> Command Source Switch -> Out 4
          const p1 = fase(st, 3.4, 4.8);
          salto(px, [m.X(334), m.Y(312)], [m.X(311), m.Y(103)], p1, COL.teal);
          if (st >= 4.8) {
            SL.pulso(px, P(m, [[311, 103], [350, 103], [358, 96], [366, 96], [366, 118], [354, 118]]), st < 6.5 ? fase(st, 4.8, 5.8) : loop(t, 2.2), COL.teal, 2, 0.12);
            if (st >= 5.4) glob(128, 142, 'AREA 4: COMMAND SOURCE\n0 = MISION > OUT 4\nDESIRED POSE', nar, m.X(352), m.Y(100));
          }
        }
      } else if (paso === 4) {
        // subir a la raiz (clic en la ruta) y seguir el bus de cada dron hasta su Communication
        if (st < 2.2) {
          const z = zoomEntre(px, { clave: 'raiz', v: 'pid', src: RZ, rect: rMC }, { clave: 'mcMapa', v: 'pid', src: M4 }, 1 - fase(st, 0.4, 2.2));
          m = z.mO; zoom = z.zoom;
          if (st < 1.3) ruta = RUTA1; else ruta = RUTA0;
          arriba.push(() => clicRuta(px, fase(st, 0, 0.45)));
        } else {
          ruta = RUTA0;
          m = SL.ver(px, SL.mundo('raiz', 'pid'), RZ, D);
          const lp = st > 5;
          SL.pulso(px, P(m, [[236, 80], [244, 80], [247, 70], [264, 70], [264, 137], [241, 137]]), lp ? loop(t, 2) : fase(st, 2.4, 3.6), COL.teal, 2, 0.12);
          if (st >= 3.0) SL.pulso(px, P(m, [[314, 189], [251, 189], [241, 189]]), lp ? loop(t, 2, 0.4) : fase(st, 3.0, 3.8), COL.teal, 2, 0.15);
          if (st >= 3.6) {
            SL.contorno(px, m.R(rC1), 'orig', fase(st, 3.6, 4.0), true);
            SL.contorno(px, m.R(SL.rectDe('raiz', 'com2', 'pid')), 'nuevo', fase(st, 3.8, 4.2), true);
          }
          if (st >= 3.6) glob(316, 96, ':18001\n16 DOUBLES', azul, m.X(241), m.Y(137));
          if (st >= 4.0) glob(316, 150, ':18002\n16 DOUBLES', verde, m.X(241), m.Y(189));
        }
      } else if (paso === 5) {
        // doble clic en Communication QDrone 1: el Stream Server; del otro lado, el dron
        ruta = RUTAC;
        const A = { clave: 'raiz', v: 'pid', src: RZ, id: 'com1' }, Bc = { clave: 'r8_com', v: 'pid', src: CM };
        const f = fase(st, 0.2, 2.8);
        m = SL.entrar(px, A, Bc, f, D); zoom = SL.zoomTxt(A, f, D);
        if (f < 0.72) ruta = RUTA0; else nueva = fase(f, 0.72, 1);
        if (st >= 2.8) {
          const lp = st > 6;
          SL.pulso(px, P(m, [[37, 26], [89, 26]]), lp ? loop(t, 1.8) : fase(st, 3.0, 3.8), COL.teal, 2, 0.15);
          SL.pulso(px, P(m, [[48, 75], [56, 75], [56, 72], [89, 72]]), lp ? loop(t, 1.8, 0.3) : fase(st, 3.0, 3.8), COL.ambar, 1);
          SL.contorno(px, m.R(SL.rectDe('r8_com', 'ss')), 'orig', fase(st, 3.6, 4.0), true);
          if (st >= 3.3 && st < 4.6) glob(126, 168, 'URI_HOST = TCPIP://LOCALHOST:18001', COL.ambar, m.X(31), m.Y(95));
          if (st >= 4.0) {
            // fuera de Simulink: el dron (Stream Client del binario original)
            const bx = 268, by = 120, a0 = [m.X(127), m.Y(70)], a1 = [bx, by + 30];
            const pd = fase(st, 4.0, 4.6);
            salto(px, a0, a1, pd, COL.teal);
            if (pd >= 1) {
              SL.pulso(px, [a0, a1], loop(t, 1.4), COL.teal, 2, 0.2);
              SL.pulso(px, P(m, [[128, 63], [227, 63]]), loop(t, 1.4, 0.5), '#ffffff', 1);
              post.push(() => {
                px.rect(bx, by, 112, 80, COL.negro); px.box(bx, by, 112, 80, COL.teal);
                ART.droneSide(px, bx + 56, by + 10, t, COL.teal, { cam: true });
                px.text('DRON 1 JETSON', bx + 56, by + 22, COL.teal, 1, 'center');
                px.text('STREAM CLIENT', bx + 56, by + 34, COL.tinta, 1, 'center');
                px.text('BINARIO DEL', bx + 56, by + 46, SL.ORG.orig.c, 1, 'center');
                px.text('EQUIPO2 (PID)', bx + 56, by + 56, SL.ORG.orig.c, 1, 'center');
                px.text('ECO: 1 DOUBLE', bx + 56, by + 68, COL.gris, 1, 'center');
              });
            }
          }
        }
      } else {
        // paso 6: de regreso a la raiz; Python <-> PYTHON BRIDGE en paralelo y el conteo
        if (st < 2.0) {
          const z = zoomEntre(px, { clave: 'raiz', v: 'pid', src: RZ, rect: rC1 }, { clave: 'r8_com', v: 'pid', src: CM }, 1 - fase(st, 0.4, 2.0));
          m = z.mO; zoom = z.zoom;
          ruta = st < 1.2 ? RUTAC : RUTA0;
          arriba.push(() => clicRuta(px, fase(st, 0, 0.45)));
        } else {
          ruta = RUTA0;
          m = SL.ver(px, SL.mundo('raiz', 'pid'), RZ, D);
          SL.marcar(px, 'raiz', m, { v: 'pid', a: fase(st, 2.6, 3.2) * 0.9, etiquetas: false });
          SL.pulso(px, P(m, [[314, 229], [251, 229], [241, 229]]), loop(t, 1.6), COL.amarillo, 2, 0.2);
          SL.pulso(px, P(m, [[135, 222], [107, 222], [44, 222]]), loop(t, 1.6, 0.5), COL.ambar, 2, 0.2);
          SL.pulso(px, P(m, [[236, 80], [244, 80], [247, 70], [264, 70], [264, 137], [241, 137]]), loop(t, 2.4), COL.teal, 1);
          SL.pulso(px, P(m, [[314, 189], [251, 189], [241, 189]]), loop(t, 2.4, 0.5), COL.teal, 1);
          if (st >= 2.2) glob(318, 98, ':18700\n64 SALEN\n32 ENTRAN', COL.ambar, m.X(240) + 1, m.Y(229));
        }
      }

      const est = arbol(paso, st);
      browser(px, est, paso === 6 ? fase(st, 2.6, 3.2) : 0, paso === 6 ? fase(st, 2.8, 3.8) : 0);
      post.forEach(fn => fn());
      SL.ventana(px, ruta, { nueva, zoom, leyenda: true, etiqueta: 'LOGICA GLOBAL', etiquetaC: COL.ambar });
      arriba.forEach(fn => fn());
    },
  });
})();
