// 25 Simulink · 5) Area 9 MISSION SUPERVISION (version PID): el cerebro nuevo. Dos diapositivas.
// Mundo 's5_area9' = el area 9 de simulink_qdrone2/capturas/dual_pid_mission_control.png redibujada a escala 1:
// x = 0.62 px por px de la captura original (2162 px de ancho); y = 0.5 en la fila de arriba y 0.38 en la de
// abajo (asi el OPERATOR SAFETY LAYER cabe en el papel). 's5_supIn' = debajo de la mascara del MISSION SUPERVISOR
// y 's5_mfun' = el editor de su MATLAB Function. Fuente: simulink_qdrone2/construir_modelos.m (seccion "9. Mission
// Supervision", def() de cada bloque de la libreria, codigo_supervisor, codigo_operador y codigo_merge).
(() => {
  const C = SL.C;
  const K9 = 's5_area9', KIN = 's5_supIn', KFN = 's5_mfun';
  // ---------------------------------------------------------------- coordenadas: captura original -> mundo
  const K = 0.62;
  const X = o => Math.round((o - 40) * K) + 4;
  const Y = o => Math.round(o <= 2075 ? 4 + (o - 1663) * 0.5 : 210 + (o - 2075) * 0.38);
  const OX = x => (x - 4) / K + 40;
  const OY = y => (y <= 210 ? 1663 + (y - 4) / 0.5 : 2075 + (y - 210) / 0.38);
  // rect del mundo -> rect en 'mcMapa' (que es la misma captura a 0.1775 px por px original)
  const MAPA = r => {
    const x0 = OX(r.x), x1 = OX(r.x + r.w), y0 = OY(r.y), y1 = OY(r.y + r.h);
    return { x: x0 * 0.1775 + 13.8, y: y0 * 0.1775 - 0.8, w: (x1 - x0) * 0.1775, h: (y1 - y0) * 0.1775 };
  };

  // ---------------------------------------------------------------- piezas
  const BL = (id, a, b, ent, ey, sal, sy, extra = {}) => {
    const x = X(a[0]), y = Y(a[1]);
    return Object.assign({ k: 'blk', id, x, y, w: X(b[0]) - x, h: Y(b[1]) - y, c: 'blanco', ent, sal,
      pe: ey.map(o => Y(o) - y), ps: sy.map(o => Y(o) - y) }, extra);
  };
  const TG = (id, o0, o1, oyc, n, dir = 'der') => { const x = X(o0); return { k: 'tag', id, x, y: Y(oyc) - 4, w: X(o1) - x, h: 9, dir, n }; };
  const DS = (id, o0, o1, oyc, h, n) => { const x = X(o0); return { k: 'disp', id, x, y: Y(oyc) - Math.floor(h / 2), w: X(o1) - x, h, c: 'amarillo', n }; };
  const ent = (e, i) => [e.x - 1, e.y + e.pe[i]];
  const sal = (e, i) => [e.x + e.w, e.y + e.ps[i]];
  const tOut = t => [t.x + t.w, t.y + 4];
  const tIn = t => [t.x - 1, t.y + 4];
  const dIn = d => [d.x - 1, d.y + Math.floor(d.h / 2)];
  const orto = (a, b, xm) => (a[1] === b[1] ? [a, b] : [a, [xm, a[1]], [xm, b[1]], b]);
  const WP = {}; // trayectorias de los cables (mundo), para los pulsos
  const W = (id, pts, bus = true, extra = {}) => { WP[id] = pts; return Object.assign({ k: 'w', id, p: pts, bus }, extra); };
  const LNK = e => ({ k: 'fn', fn: px => { // flechita gris de "liga a libreria"
    const x = e.x + 3, y = e.y + e.h - 7, g = '#a8a8a8';
    px.rect(x + 2, y, 1, 2, g); px.rect(x, y + 2, 5, 1, g); px.rect(x + 1, y + 3, 3, 1, g); px.rect(x + 2, y + 4, 1, 1, g);
  } });
  const NOTA = (x, y, lin, w) => [{ k: 'fn', fn: px => px.rect(x - 2, y - 2, w + 4, lin.length * 6 + 3, C.papel) }, { k: 'nota', x, y, lin, ct: C.tinta }];
  const DELAY = (x, y, w, h) => ({ k: 'fn', fn: px => { // Unit Delay 1/z
    SL.cuadro(px, x, y, w, h, C.papel); const cx = x + Math.floor(w / 2);
    SL.t3(px, '1', cx, y + 1, C.tinta, 'center'); px.rect(cx - 3, y + Math.floor(h / 2), 7, 1, C.tinta); SL.t3(px, 'Z', cx, y + h - 6, C.tinta, 'center');
  } });

  // ---------------------------------------------------------------- mundo del area 9 (se arma una vez)
  const E9 = (() => {
    const E = [];
    E.push({ k: 'area', x: 4, y: 4, w: X(2000) - 4, h: Y(2760) - 4, n: '9. MISSION SUPERVISION - 2 QDRONES (PYTHON COMMANDS -> SETPOINTS)' });
    // ------------------------------------------ fila de arriba: roles -> supervisor -> guard -> rate limiter
    const fP1 = TG('f_p1', 70, 272, 1739, 'CORRECTED_MEASURED_POSE'), fP2 = TG('f_p2', 70, 272, 1802, 'CORRECTED_MEASURED_POSE_D2');
    const role = BL('role', [320, 1712], [548, 1838], ['POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]'], [1748, 1810],
      ['POSE QDRONE 1 [4]', 'POSE QDRONE 2 [4]', 'ISTRACKING [2]', 'ROLES & HOMES PREVIEW [8]'], [1730, 1760, 1791, 1823], { org: 'nuevo' });
    const mclk = BL('mclk', [657, 1709], [709, 1734], [], [], [null], [1730], { n: 'MISSION CLOCK' });
    const sup = BL('sup', [746, 1697], [1012, 1972],
      ['TIME (S)', 'POSE QDRONE 1 [4]', 'POSE QDRONE 2 [4]', 'ISTRACKING [2]', 'PYTHON CMD [32]', 'ONBOARD STATUS [4]'], [1730, 1772, 1815, 1860, 1903, 1947],
      ['SETPOINT QDRONE 1 [4]', 'SETPOINT QDRONE 2 [4]', 'GUARD CONTEXT [7]', 'MISSION INFO [40]', 'MISSION STATE', 'CMD QD1 [3]', 'CMD QD2 [3]'],
      [1722, 1760, 1798, 1835, 1873, 1910, 1947], { org: 'nuevo' });
    const fPy = TG('f_py', 520, 710, 1903, 'PYTHON_COMMANDS_MERGED');
    const onb = BL('onb', [622, 1936], [708, 1958], [], [], [null], [1947], { n: 'ONBOARD STATUS N/A (PID)' });
    const gMi = TG('g_mi', 1020, 1140, 1835, 'MISSION_INFO', 'izq');
    const ms = DS('ms', 1028, 1090, 1873, 12, 'MISSION STATE');
    const guard = BL('guard', [1182, 1697], [1397, 1873], ['POSE QD1 [4]', 'POSE QD2 [4]', 'SP QD1 [4]', 'SP QD2 [4]', 'GUARD CONTEXT [7]'],
      [1710, 1747, 1785, 1822, 1860], ['SAFE SP QD1 [4]', 'SAFE SP QD2 [4]', 'GUARD ACTIVE'], [1728, 1785, 1841], { org: 'nuevo' });
    const gGa = TG('g_ga', 1410, 1585, 1910, 'GUARD_ACTIVE', 'izq'), dGa = DS('dga', 1433, 1497, 1953, 12, 'GUARD ACTIVE');
    const RLE = ['TIME (S)', 'SETPOINT [4]', 'TRIGGERS [4]', 'MISSION INFO [40]'];
    const rl1 = BL('rl1', [1570, 1680], [1760, 1770], RLE, [1697, 1716, 1735, 1754], ['DESIRED POSE [4]'], [1729], { org: 'nuevo', n: 'SETPOINT RATE LIMITER QDRONE 1' });
    const rl2 = BL('rl2', [1570, 1800], [1760, 1890], RLE, [1817, 1836, 1855, 1874], ['DESIRED POSE [4]'], [1849], { org: 'nuevo', n: 'SETPOINT RATE LIMITER QDRONE 2' });
    const ck1 = BL('ck1', [1470, 1685], [1520, 1710], [], [], [null], [1697]), ck2 = BL('ck2', [1470, 1805], [1520, 1830], [], [], [null], [1817]);
    const fT1 = TG('f_t1', 1410, 1560, 1735, 'TRIGGERS_QDRONE1'), fM1 = TG('f_m1', 1410, 1560, 1754, 'MISSION_INFO');
    const fT2 = TG('f_t2', 1410, 1560, 1855, 'TRIGGERS_QDRONE2'), fM2 = TG('f_m2', 1410, 1560, 1874, 'MISSION_INFO');
    const gD1 = TG('g_d1', 1790, 1990, 1729, 'DESIRED_POSE_MISSION_QDRONE1', 'izq'), gD2 = TG('g_d2', 1790, 1990, 1849, 'DESIRED_POSE_QDRONE2', 'izq');
    // vista previa de roles (display alto)
    const pv = { x: X(397), y: Y(1872), w: X(485) - X(397), h: Y(2045) - Y(1872) };
    E.push(...NOTA(23, 96, ['VISTA PREVIA ANTES DE START:', '[EXPLORER RESPONDER HOME1(X,Y) HOME2(X,Y)', ' D_HOMES START_OK]  (START_OK = 0 ->', ' SEPARAR LOS DRONES, START SE RECHAZARIA)'], 166));
    E.push(fP1, fP2, role, LNK(role), mclk, sup, LNK(sup), fPy, onb, gMi, ms, guard, gGa, dGa, rl1, rl2, ck1, ck2, fT1, fM1, fT2, fM2, gD1, gD2,
      { k: 'fn', id: 'pv', x: pv.x, y: pv.y, w: pv.w, h: pv.h, fn: px => {
        SL.cuadro(px, pv.x, pv.y, pv.w, pv.h, C.amarillo); px.box(pv.x + 4, pv.y + 4, pv.w - 8, 9, C.amarilloO);
        SL.t3(px, 'ROLES & HOMES PREVIEW', pv.x + pv.w / 2, pv.y + pv.h + 3, C.tinta, 'center');
      } });
    const d1 = [331, sal(role, 0)[1]], d2 = [342, sal(role, 1)[1]];
    E.push(
      W('w_p1', orto(tOut(fP1), ent(role, 0), 160), true, { et: '7', etp: [151, 36] }), W('w_p2', orto(tOut(fP2), ent(role, 1), 165), true, { et: '7', etp: [151, 68] }),
      W('w_r1', [sal(role, 0), [350, d1[1]], [350, ent(sup, 1)[1]], ent(sup, 1)]), { k: 'pto', x: d1[0], y: d1[1] },
      W('w_r2', [sal(role, 1), [364, d2[1]], [364, ent(sup, 2)[1]], ent(sup, 2)]), { k: 'pto', x: d2[0], y: d2[1] },
      W('w_r3', orto(sal(role, 2), ent(sup, 3), 390)),
      W('w_r4', [sal(role, 3), [337, sal(role, 3)[1]], [337, 96], [206, 96], [206, 158], [pv.x - 1, 158]], true, { et: '[8X1]', etp: [184, 151] }),
      W('w_u1', [d1, [d1[0], 7], [655, 7], [655, ent(guard, 0)[1]], ent(guard, 0)]),
      W('w_u2', [d2, [d2[0], 13], [684, 13], [684, ent(guard, 1)[1]], ent(guard, 1)]),
      W('w_clk', [sal(mclk, 0), ent(sup, 0)], false),
      W('w_py', [tOut(fPy), ent(sup, 4)]), W('w_onb', [sal(onb, 0), ent(sup, 5)]),
      W('w_s1', orto(sal(sup, 0), ent(guard, 2), 641), true, { et: '[4X1]', etp: [610, 27] }),
      W('w_s2', orto(sal(sup, 1), ent(guard, 3), 692)), W('w_ctx', orto(sal(sup, 2), ent(guard, 4), 702)),
      W('w_mi', [sal(sup, 3), tIn(gMi)]), W('w_ms', [sal(sup, 4), dIn(ms)], false),
      W('w_ga', [sal(guard, 2), [849, sal(guard, 2)[1]], [849, dIn(dGa)[1]], dIn(dGa)], false), { k: 'pto', x: 849, y: tIn(gGa)[1] },
      W('w_ga2', [[849, tIn(gGa)[1]], tIn(gGa)], false),
      W('w_sp1', orto(sal(guard, 0), ent(rl1, 1), 849)), W('w_sp2', orto(sal(guard, 1), ent(rl2, 1), 872)),
      W('w_k1', [sal(ck1, 0), ent(rl1, 0)], false), W('w_k2', [sal(ck2, 0), ent(rl2, 0)], false),
      W('w_t1', [tOut(fT1), ent(rl1, 2)]), W('w_m1', [tOut(fM1), ent(rl1, 3)]), W('w_t2', [tOut(fT2), ent(rl2, 2)]), W('w_m2', [tOut(fM2), ent(rl2, 3)]),
      W('w_d1', [sal(rl1, 0), tIn(gD1)]), W('w_d2', [sal(rl2, 0), tIn(gD2)]),
    );
    // ------------------------------------------ fila de abajo: OPERATOR SAFETY LAYER, COMMAND MERGE y END CHECK
    E.push(...NOTA(23, 224, [
      'OPERATOR SAFETY LAYER (MODO MISION):',
      '- ARM/DISARM Y TAKEOFF/LAND ARRIBA = PERMISO (DESPEGA EL START DE LA UI).',
      '- TAKEOFF/LAND ABAJO EN VUELO = LAND ALL ORDENADO DEL SUPERVISOR',
      '  (SE INYECTA EN OPERATOR COMMAND MERGE; R PRIMERO, E SE APARTA).',
      '- RESPALDO CRUDO (ALERTA 8) SI EL SUPERVISOR NO LO ACEPTA EN 2 S O A LOS',
      '  90 S; NUNCA SUELTA A UN DRON QUE TIENE AL OTRO DEBAJO A < D_MIN_H.',
      '- EMERGENCY STOP = CORTE INMEDIATO. COMMAND SOURCE SOLO CAMBIA EN',
      '  TIERRA CON ARM Y TAKEOFF ABAJO.'], 296));
    E.push(...NOTA(23, 406, [
      'FLUJO: OPTITRACK (2 RB) -> ROLE & HOME ASSIGNMENT -> MISSION SUPERVISOR -> SEPARATION GUARD (PID)',
      '-> SETPOINT RATE LIMITER (POR NORMA) -> DESIRED POSE DE CADA DRON. LOS COMANDOS DE PYTHON (START, PAUSE, RESUME,',
      'ABORT, LAND ALL Y OBJETIVOS) LLEGAN POR EL PYTHON BRIDGE (RAIZ, :18700) Y PASAN POR OPERATOR COMMAND MERGE.',
      'ARM/TAKEOFF/E-STOP: SWITCHES DEL AREA 1 + OPERATOR SAFETY LAYER. COMMAND SOURCE: 0 = MISION 2 QDRONES (POR DEFECTO),',
      '1 = MANUAL EQUIPO2 (SOLO QDRONE 1, WAYPOINT TRAJECTORIES ORIGINAL).'], 460));
    const osl = BL('osl', [1047, 2085], [1271, 2535],
      ['TIME (S)', 'SWITCHES [4]', 'CMD QD1 [3]', 'CMD QD2 [3]', 'SOURCE (0,1)', 'FLIGHT STATE [2]', 'POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]', 'MISSION INFO [40]'],
      [2110, 2160, 2210, 2260, 2310, 2360, 2410, 2460, 2510],
      ['TRIGGERS QD1 [4]', 'TRIGGERS QD2 [4]', 'SOURCE EFFECTIVE', 'OPERATOR REQUEST [2]'], [2140, 2252, 2366, 2479], { org: 'nuevo', n: 'OPERATOR SAFETY LAYER' });
    const ckO = BL('cko', [958, 2098], [1008, 2122], [], [], [null], [2110]);
    const fJoy = TG('f_joy', 800, 990, 2160, 'JOYSTICK_SIGNALS');
    const cMan = { k: 'blk', id: 'cman', x: 542, y: 291, w: 16, h: 7, sal: [null], ps: [3] }, cMis = { k: 'blk', id: 'cmis', x: 542, y: 301, w: 16, h: 7, sal: [null], ps: [3] };
    const csw = { id: 'csw', x: 581, y: 290, w: 23, h: 18 }; // Command Source (manual switch naranja)
    const fF1 = TG('f_ff1', 670, 820, 2345, 'FLIGTH_PLAN'), fF2 = TG('f_ff2', 670, 820, 2380, 'FLIGTH_PLAN_D2');
    const fPo1 = TG('f_po1', 800, 990, 2410, 'CORRECTED_MEASURED_POSE'), fPo2 = TG('f_po2', 800, 990, 2460, 'CORRECTED_MEASURED_POSE_D2'), fMiO = TG('f_mio', 800, 990, 2510, 'MISSION_INFO');
    const gT1 = TG('g_t1', 1308, 1483, 2140, 'TRIGGERS_QDRONE1', 'izq'), gT2 = TG('g_t2', 1308, 1483, 2252, 'TRIGGERS_QDRONE2', 'izq');
    const gSe = TG('g_se', 1308, 1533, 2366, 'COMMAND_SOURCE_EFFECTIVE', 'izq'), gOr = TG('g_or', 1308, 1483, 2530, 'OPERATOR_REQUEST', 'izq');
    const merge = BL('merge', [1545, 2412], [1720, 2501], ['PYTHON CMD [32]', 'OPERATOR REQUEST [2]'], [2434, 2479], ['MERGED CMD [32]'], [2460], { org: 'nuevo' });
    const fPc = TG('f_pc', 1358, 1528, 2434, 'PYTHON_COMMANDS'), gPm = TG('g_pm', 1758, 1990, 2460, 'PYTHON_COMMANDS_MERGED', 'izq');
    const endc = BL('endc', [1570, 2566], [1758, 2728], ['TIME (S)', 'FLIGHT STATE [2]', 'POSE DATA QDRONE 1 [7]', 'POSE DATA QDRONE 2 [7]'], [2591, 2629, 2666, 2703],
      ['STOP ALLOWED (0,1)', 'QDRONE FINISHED [2]'], [2610, 2685], { org: 'nuevo' });
    const ckE = BL('cke', [1483, 2560], [1533, 2584], [], [], [null], [2572]);
    const fE1 = TG('f_fe1', 1333, 1493, 2612, 'FLIGTH_PLAN'), fE2 = TG('f_fe2', 1333, 1493, 2641, 'FLIGTH_PLAN_D2');
    const fPe1 = TG('f_pe1', 1323, 1513, 2666, 'CORRECTED_MEASURED_POSE'), fPe2 = TG('f_pe2', 1323, 1513, 2703, 'CORRECTED_MEASURED_POSE_D2');
    const gSa = TG('g_sa', 1790, 1983, 2610, 'STOP_ALLOWED', 'izq'), dQf = DS('dqf', 1797, 1858, 2685, 12, 'QDRONE FINISHED');
    E.push(osl, LNK(osl), ckO, fJoy, cMan, cMis, fF1, fF2, fPo1, fPo2, fMiO, gT1, gT2, gSe, gOr, merge, fPc, gPm, endc, LNK(endc), ckE, fE1, fE2, fPe1, fPe2, gSa, dQf,
      { k: 'txt', s: 'MANUAL (EQUIPO2)', x: 539, y: 292, al: 'right' }, { k: 'txt', s: 'MISSION (2 QDRONES)', x: 539, y: 302, al: 'right' },
      { k: 'txt', s: 'COMMAND SOURCE', x: 593, y: 283, al: 'center' },
      { k: 'fn', id: 'csw', x: csw.x, y: csw.y, w: csw.w, h: csw.h, fn: px => {
        SL.cuadro(px, csw.x, csw.y, csw.w, csw.h, C.naranja);
        px.circle(csw.x + 5, 294, 1, C.tinta); px.circle(csw.x + 5, 304, 1, C.tinta); px.circle(csw.x + csw.w - 5, 299, 1, C.tinta);
        px.line(csw.x + 6, 303, csw.x + csw.w - 6, 299, C.tinta); // conectado a la entrada de abajo: 0 = MISION
      } },
      { k: 'bus', x: 500, y: 310, w: 3, h: 20 }, DELAY(519, 312, 18, 13), DELAY(790, 357, 23, 14), { k: 'bus', x: 922, y: 409, w: 3, h: 21 },
      { k: 'pto', x: 772, y: 364 },
      W('w_cko', [sal(ckO, 0), ent(osl, 0)], false), W('w_joy', [tOut(fJoy), ent(osl, 1)], true, { et: '4', etp: [607, 236] }),
      W('w_c1', [sal(sup, 5), [615, sal(sup, 5)[1]], [615, ent(osl, 2)[1]], ent(osl, 2)]), W('w_c2', [sal(sup, 6), [620, sal(sup, 6)[1]], [620, ent(osl, 3)[1]], ent(osl, 3)]),
      W('w_cm1', [[558, 294], [580, 294]], false), W('w_cm2', [[558, 304], [580, 304]], false), W('w_cs', [[604, 299], ent(osl, 4)], false),
      W('w_ff1', [tOut(fF1), [499, tOut(fF1)[1]]], false), W('w_ff2', [tOut(fF2), [499, tOut(fF2)[1]]], false),
      W('w_mx', [[503, 318], [518, 318]], true, { et: '2', etp: [507, 312] }), W('w_fs', [[537, 318], ent(osl, 5)], true),
      W('w_po1', [tOut(fPo1), ent(osl, 6)], true, { et: '7', etp: [609, 331] }), W('w_po2', [tOut(fPo2), ent(osl, 7)], true, { et: '7', etp: [609, 350] }),
      W('w_mio', [tOut(fMiO), ent(osl, 8)], true, { et: '[40X1]', etp: [596, 369] }),
      W('w_t1', [sal(osl, 0), tIn(gT1)]), W('w_t2', [sal(osl, 1), tIn(gT2)]), W('w_se', [sal(osl, 2), tIn(gSe)], false),
      W('w_or', [sal(osl, 3), [789, 364]]), W('w_or2', [[772, 364], [772, tIn(gOr)[1]], tIn(gOr)]),
      W('w_or3', [[813, 364], ent(merge, 1)], true, { et: '[2X1]', etp: [818, 357] }),
      W('w_pc', [tOut(fPc), ent(merge, 0)], true, { et: '32', etp: [928, 339] }), W('w_pm', [sal(merge, 0), tIn(gPm)]),
      W('w_ke', orto(sal(ckE, 0), ent(endc, 0), 945), false),
      W('w_fe1', [tOut(fE1), [921, tOut(fE1)[1]]], false), W('w_fe2', [tOut(fE2), [921, tOut(fE2)[1]]], false),
      W('w_mxe', [[925, 421], ent(endc, 1)], true, { et: '2', etp: [930, 414] }),
      W('w_pe1', [tOut(fPe1), ent(endc, 2)]), W('w_pe2', [tOut(fPe2), ent(endc, 3)]),
      W('w_sa', [sal(endc, 0), tIn(gSa)], false), W('w_qf', [sal(endc, 1), dIn(dQf)], true, { et: '[2X1]', etp: [1071, 435] }),
    );
    return E;
  })();
  SL.M[K9] = { W: X(2000) + 5, H: Y(2760) + 6, els() { return E9; } };

  // ---------------------------------------------------------------- debajo de la mascara del MISSION SUPERVISOR
  // crear_bloque_lib(): Subsystem enmascarado con In1..6 -> 'MATLAB Function' -> Out1..7 (coords de Simulink x0.5)
  const EIN = (() => {
    const ic = [21, 48, 75, 101, 128, 155], oc = [19, 42, 65, 88, 111, 134, 157];
    const NI = ['TIME (S)', 'POSE QDRONE 1 [4]', 'POSE QDRONE 2 [4]', 'ISTRACKING [2]', 'PYTHON CMD [32]', 'ONBOARD STATUS [4]'];
    const NO = ['SETPOINT QDRONE 1 [4]', 'SETPOINT QDRONE 2 [4]', 'GUARD CONTEXT [7]', 'MISSION INFO [40]', 'MISSION STATE', 'CMD QD1 [3]', 'CMD QD2 [3]'];
    const fn = { k: 'blk', id: 'fn', org: 'nuevo', c: 'mfun', x: 160, y: 8, w: 110, h: 160, txt: 'FCN',
      ent: ['T', 'POSE1', 'POSE2', 'TRK', 'PY', 'AB'], pe: ic.map(c => c - 8),
      sal: ['SP1', 'SP2', 'CTX', 'INFO', 'ESTADO', 'CMD1', 'CMD2'], ps: oc.map(c => c - 8), n: 'MATLAB FUNCTION' };
    const E = [fn];
    ic.forEach((c, i) => { E.push({ k: 'port', x: 50, y: c - 3, w: 15, s: String(i + 1), n: NI[i] }); E.push(W('i' + i, [[65, c], [159, c]], i > 0)); });
    oc.forEach((c, i) => { E.push({ k: 'port', x: 321, y: c - 3, w: 13, s: String(i + 1), n: NO[i] }); E.push(W('o' + i, [[270, c], [320, c]], i !== 4)); });
    return E;
  })();
  SL.M[KIN] = { W: 384, H: 186, els() { return EIN; } };

  // ---------------------------------------------------------------- editor del MATLAB Function (codigo_supervisor)
  const COD = [
    'function [sp1, sp2, ctx, info, estado, cmd1, cmd2] = fcn(t, pose1, pose2, trk, py, ab, P, version)',
    '%#codegen',
    '% MISSION SUPERVISOR: qd2_mission_step (FSM de ARQUITECTURA 3.3) para los 2 drones.',
    '% ab = Onboard Status [fsm1 fsm2 cod1 cod2] (MPC LINK CHECK; fsm 0 = desconocida;',
    '% cod 0 bien, 1 protocolo MPC incorrecto, 2 enlace perdido).',
    'persistent s',
    'if isempty(s)',
    '    s = qd2_mission_init(P);',
    'end',
    'in.t = t;',
    'in.pose1 = [pose1(1) pose1(2) pose1(3) pose1(4)];',
    'in.pose2 = [pose2(1) pose2(2) pose2(3) pose2(4)];',
    'in.tracked1 = trk(1);',
    'in.tracked2 = trk(2);',
    'in.py = py(:);',
    'in.version = version;',
    'in.fsm_a_bordo = [ab(1) ab(2)];',
    'in.proto_mal = [ab(3) ab(4)];',
    '[s, ~, ~, tel] = qd2_mission_step(s, in, P);',
    'sp1 = [tel.sp1(1); tel.sp1(2); tel.sp1(3); tel.sp1(4)];',
    'sp2 = [tel.sp2(1); tel.sp2(2); tel.sp2(3); tel.sp2(4)];',
    'cmd1 = [tel.arm(1); tel.takeoff(1); tel.estop(1)];',
    'cmd2 = [tel.arm(2); tel.takeoff(2); tel.estop(2)];',
    'ctx = zeros(7, 1);',
    'ctx(1) = tel.explorer_id;',
    'for k = 1:6',
    '    ctx(k+1) = tel.ctx_guard(k);',
    'end',
    '% Mission Info [40] (orden fijo, lo leen el TELEMETRY PACK, el OPERATOR SAFETY LAYER',
    '% (info(1)) y el SETPOINT RATE LIMITER (info(38:39)))',
    'info = zeros(40, 1);',
    'info(1) = tel.mission_state;      info(2) = tel.explorer_id;',
    'info(3) = tel.responder_id;       info(4) = tel.explorer_wp_idx;',
    'info(5) = tel.explorer_wp_total;  info(6) = tel.responder_target_id;',
    'info(7) = tel.n_targets_known;    info(8) = tel.n_targets_visited;',
    'info(9) = tel.explorer_done;      info(10) = tel.visited_mask;',
    'info(11) = tel.marking_progress;  info(12) = tel.queue_length;',
    'info(13) = tel.cmd_seq_ack;',
    'info(14) = tel.home1(1);  info(15) = tel.home1(2);',
    'info(16) = tel.home2(1);  info(17) = tel.home2(2);',
    'info(18) = tel.role1;     info(19) = tel.role2;',
    'info(20) = tel.alerta;    info(21) = tel.home_ok;',
    'info(22) = tel.pausa_por_trk;  info(23) = tel.hb_ok;',
    'info(24) = tel.pausa_por_hb;   info(25) = tel.z_E;',
    'info(26) = tel.z_R;       info(27) = tel.d_min_h;',
    'info(28) = tel.t_mark;    info(29) = tel.r_marking;',
    '% falla a bordo por dron (0, 9, 10), fase de la reacción, objetivo rotando y(56:60)',
    'info(30) = tel.falla(1);  info(31) = tel.falla(2);',
    'info(32) = tel.falla_fase;',
    'for k = 1:5',
    '    info(32 + k) = tel.obj_rot(k);',
    'end',
    '% 1 = el dron se aparta de un dron en falla (límite xy P.falla_rate_xy)',
    'info(38) = tel.escape(1); info(39) = tel.escape(2);',
    'estado = tel.mission_state;',
  ];
  const LIN0 = 14, DL = 7, XC = 15; // y de la linea 1, alto de linea, x del codigo
  const KW = /\b(function|persistent|if|end|for)\b/g;
  // texto 3x5 con espacios de 2 px (asi la firma de 99 caracteres cabe en 384 px); devuelve el ancho
  function codigo(px, s, x, y) {
    const ci = s.indexOf('%'), cod = ci < 0 ? s : s.slice(0, ci), com = ci < 0 ? '' : s.slice(ci);
    const col = new Array(cod.length).fill(C.tinta); let mm; KW.lastIndex = 0;
    while ((mm = KW.exec(cod))) for (let i = mm.index; i < mm.index + mm[0].length; i++) col[i] = '#1530d0';
    let xx = x;
    const pon = (ch, c) => { if (ch === ' ') { xx += 2; return; } SL.t3(px, ch, xx, y, c); xx += 4; };
    [...cod].forEach((ch, i) => pon(ch, col[i])); [...com].forEach(ch => pon(ch, '#1f8a1f'));
    return xx - x;
  }
  const ANCHO = COD.map(s => s.replace(/ /g, '').length * 4 + (s.match(/ /g) || []).length * 2);
  SL.M[KFN] = {
    W: 384, H: LIN0 + COD.length * DL + 6,
    els() {
      return [{ k: 'fn', fn: px => {
        const H = LIN0 + COD.length * DL + 6;
        px.rect(0, 0, 384, 11, '#e4e7ed'); px.rect(0, 10, 384, 1, '#b5bccb');
        px.rect(2, 2, 142, 9, C.papel); px.box(2, 2, 142, 9, '#b5bccb'); px.rect(3, 10, 140, 1, C.papel);
        SL.t3(px, 'MISSION SUPERVISOR/MATLAB FUNCTION', 6, 4, C.tinta);
        px.rect(0, 11, 12, H - 11, '#f2f2f2'); px.rect(12, 11, 1, H - 11, '#d8d8d8');
        COD.forEach((s, i) => { const y = LIN0 + i * DL; SL.t3(px, String(i + 1), 10, y, '#8a8a8a', 'right'); codigo(px, s, XC, y); });
      } }];
    },
  };

  // ---------------------------------------------------------------- utilidades de escena
  const RUTA0 = ['QD2_MISSIONCTRL_DUAL_PID', 'MISSION CONTROL QDRONE POSITION CONTROL'];
  const RUTA_SUP = [...RUTA0, 'MISSION SUPERVISOR'];
  const RUTA_FN = ['QD2_MISSIONCTRL_DUAL_PID', 'MISSION CONTROL QDRONE...', 'MISSION SUPERVISOR', 'MATLAB FUNCTION'];
  const MSRC = SL.vista1(0, 290); // vista del mapa de MISSION CONTROL con el area 9
  const ETQ = { etiqueta: 'AREA 9: NUEVA', etiquetaC: SL.ORG.nuevo.c, leyenda: ['nuevo'] };
  const mapP = (m, pts) => pts.map(([x, y]) => [m.X(x), m.Y(y)]);
  const pulsos = (px, m, ids, s, c, d = 0.17) => ids.forEach((id, i) => SL.pulso(px, mapP(m, WP[id]), (s + i * d) % 1, c, 1));
  // valor encima de un display amarillo del mundo
  function valor(px, m, id, txt) {
    const r = m.R(SL.rectDe(K9, id)); px.rect(r.x + 3, r.y + 3, r.w - 6, r.h - 6, C.amarillo);
    SL.t3(px, txt, r.x + r.w - 5, r.y + r.h / 2 - 2, C.tinta, 'right');
  }
  // linea de codigo resaltada (contorno ambar) en el editor
  // (lineas i0..i1; el contorno va en el hueco entre renglones para no tapar el texto vecino)
  function linea(px, m, i0, c = COL.ambar, i1 = i0) {
    const y = m.Y(LIN0 + i0 * DL - 1), x = m.X(XC - 2), h = (i1 - i0) * DL + 7;
    let w = 0; for (let i = i0; i <= i1; i++) w = Math.max(w, ANCHO[i]);
    px.box(x, y, w + 4, h, c); px.box(x - 1, y - 1, w + 6, h + 2, c);
  }

  // ================================================================ diapositiva A: la cadena de arriba
  const VA0 = SL.vista1(0, 0), VA1 = SL.vista1(0, 20), VA2 = SL.vista1(300, 0), VA5 = SL.vista1(700, 0);
  const VC0 = SL.vista1(0, 0), VC1 = SL.vista1(0, 47);
  const A_SUP = { clave: K9, v: 'pid', src: VA2, id: 'sup' }, B_IN = { clave: KIN, v: 'pid', src: SL.vista1(0, 0) };
  const ESTADOS = ['INIT', 'WAIT_TRK', 'ASSIGN', 'TAKEOFF', 'HOVER', 'MISSION', 'RETURN', 'LANDING', 'DONE'];

  DECK.add({
    seccion: 'Simulink',
    titulo: 'Área 9: el supervisor de la misión (PID)',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'El área 9 es <b>toda nuestra</b>: convierte la misión en consignas para los 2 drones.',
      [1, '<b>ROLE &amp; HOME</b>: el dron de <b>menor x</b> es el explorador.'],
      [2, 'El <b>MISSION SUPERVISOR</b> toma poses y <b>Python Cmd [32]</b>; saca consignas y [arm takeoff estop].'],
      [3, 'Adentro: <b>un MATLAB Function</b> que llama a <code>qd2_mission_step</code>.'],
      [5, '<b>GUARD</b>: ≥ 0.9 m entre drones. <b>RATE LIMITER</b>: 1/3 m/s en recta.'],
    ],
    pasos: 5,
    leyendas: [
      'Paso 0: zoom al área 9 de MISSION CONTROL',
      'Paso 1: OptiTrack (2 rigid bodies) → ROLE & HOME ASSIGNMENT',
      'Paso 2: el MISSION SUPERVISOR: lo que entra y lo que sale',
      'Paso 3: Ctrl+U: debajo de la máscara hay un MATLAB Function',
      'Paso 4: doble clic: el código llama a qd2_mission_step',
      'Paso 5: SEPARATION GUARD y SETPOINT RATE LIMITER → Desired Pose',
    ],
    notas: '<p>El área 9 no existía en el modelo del Equipo2; todo lo que hay aquí lo agrega <code>construir_modelos.m</code>. Arriba está la cadena que convierte la misión en consignas. Los dos rigid bodies de OptiTrack llegan por From (Corrected_Measured_Pose y Corrected_Measured_Pose_D2). ROLE &amp; HOME ASSIGNMENT separa [x y z yaw] e isTracking de cada dron y pinta en el display amarillo una vista previa de los roles: el dron con menor x es el explorador. Si los homes quedan a menos de d_min_h + margen (1.05 m), start_ok vale 0 y el START se rechazaría (alerta 1): hay que separar los drones antes.</p>' +
      '<p>El MISSION SUPERVISOR recibe el Mission Clock, las dos poses, isTracking, los 32 doubles de Python (ya mezclados con las peticiones del operador) y el Onboard Status, que en PID es una constante en ceros porque el dron solo devuelve el eco. Saca la consigna de cada dron, el Guard Context para el guard, Mission Info [40] (lo leen la telemetría, la capa del operador y el limitador), el estado de la misión (0 INIT, 1 WAIT_TRACKING, 2 ASSIGN_ROLES, 3 TAKEOFF, 4 HOVER_READY, 5 MISSION, 6 RETURN_HOME, 7 LANDING, 8 DONE, 9 ABORT, 10 PAUSED) y los comandos [arm takeoff estop] de cada dron.</p>' +
      '<p>El bloque es un subsistema enmascarado de la librería <code>QD2_Mission_Lib</code>; con Ctrl+U se ve que adentro solo hay puertos y un MATLAB Function. Su código acomoda las entradas en un struct y llama a <code>qd2_mission_step</code>; la variable persistent s guarda el estado de la FSM entre pasos. Toda la lógica vive en <code>simulink_qdrone2/lib/*.m</code>, la misma librería que usan la simulación y el simulador 3D.</p>' +
      '<p>Después, en PID, el SEPARATION GUARD corrige las consignas para que nunca queden uno encima del otro (separación horizontal ≥ d_min_h = 0.9 m) y el SETPOINT RATE LIMITER limita x,y por la norma a 1/3 m/s (z a 1/6 m/s y yaw a 30 °/s): el camino es recto y no en L como con el Rate Limiter2 original, que limitaba eje por eje. Las salidas salen por Goto: Desired_Pose_Mission_QDrone1 va al switch del área 4 y Desired_Pose_QDrone2 al área 7.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, ruta = RUTA0, nueva = 1, zoom = '100%';
      const s = (t * 0.45) % 1;
      if (paso === 0) {
        const A = { clave: 'mcMapa', v: 'pid', src: MSRC, blk: MAPA(VA0) }, B = { clave: K9, v: 'pid', src: VA0 };
        const f = clamp((st - 0.3) / 2.6, 0, 1);
        m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
        if (f >= 1) {
          SL.marcar(px, K9, m, { solo: ['role'], a: clamp((st - 3) / 0.5, 0, 1) });
          if (st > 3.5) SL.globo(px, 8, 150, 'AREA 9: NO EXISTIA EN\nEL MODELO DEL EQUIPO2', SL.ORG.nuevo.c);
        }
      } else if (paso === 1) {
        m = SL.panear(px, K9, 'pid', VA0, VA1, st / 1.2);
        SL.marcar(px, K9, m, { solo: ['role'], a: 1, etiquetas: false });
        if (st > 1.2) { pulsos(px, m, ['w_p1', 'w_p2'], s, COL.teal, 0.5); SL.globo(px, 4, 21, '2 RIGID BODIES DE OPTITRACK', COL.teal); }
        if (st > 2.0) { pulsos(px, m, ['w_r4'], (s + 0.3) % 1, COL.amarillo); SL.globo(px, 300, 108, 'MENOR X =\nEXPLORADOR', SL.ORG.nuevo.c, m.X(300), m.Y(92)); }
        if (st > 2.8) SL.globo(px, 292, 150, 'ROLES, HOMES\nY START_OK', COL.amarillo, m.X(281), m.Y(160));
      } else if (paso === 2) {
        m = SL.panear(px, K9, 'pid', VA1, VA2, st / 1.4);
        SL.marcar(px, K9, m, { solo: ['sup'], a: clamp((st - 1.2) / 0.5, 0, 1) });
        if (st > 1.4) {
          pulsos(px, m, ['w_clk', 'w_r1', 'w_r2', 'w_r3'], s, COL.teal, 0.12);
          pulsos(px, m, ['w_py'], (s + 0.5) % 1, COL.ambar); pulsos(px, m, ['w_onb'], (s + 0.65) % 1, C.gris);
        }
        if (st > 2.4) pulsos(px, m, ['w_mi', 'w_ms', 'w_c1', 'w_c2'], (s + 0.2) % 1, COL.amarillo, 0.2);
        const k = st < 1.6 ? 2 : st < 8.8 ? Math.floor((st - 1.6) / 0.8) : 5;
        valor(px, m, 'ms', String(k));
        if (st > 1.6) SL.globo(px, 326, 150, k + '\n' + ESTADOS[k], COL.amarillo, m.X(636), m.Y(122));
        if (st > 2.4) SL.globo(px, 4, 186, 'LA FSM DE LA MISION (0-10)', SL.ORG.nuevo.c);
      } else if (paso === 3) {
        const f = clamp((st - 0.3) / 2.6, 0, 1);
        m = SL.entrar(px, A_SUP, B_IN, f); zoom = SL.zoomTxt(A_SUP, f);
        if (f >= 0.72) { ruta = RUTA_SUP; nueva = clamp((f - 0.72) / 0.28, 0, 1); }
        if (f >= 1) {
          SL.marcar(px, KIN, m, { a: clamp((st - 2.9) / 0.5, 0, 1), etiquetas: false });
          if (st > 3.2) {
            pulsos(px, m, ['i0', 'i1', 'i2', 'i3', 'i4', 'i5'], s, COL.teal, 0.08);
            pulsos(px, m, ['o0', 'o1', 'o2', 'o3', 'o4', 'o5', 'o6'], (s + 0.5) % 1, COL.amarillo, 0.07);
          }
          if (st > 3.6) { SL.globo(px, 4, 190, '6 ENTRADAS > FCN > 7 SALIDAS', SL.ORG.nuevo.c); SL.globo(px, 254, 190, 'BAJO LA MASCARA', COL.amarillo); }
        }
      } else if (paso === 4) {
        const A = { clave: KIN, v: 'pid', src: SL.vista1(0, 0), id: 'fn' }, B = { clave: KFN, v: 'pid', src: VC0 };
        const f = clamp((st - 0.3) / 2.4, 0, 1);
        ruta = RUTA_SUP;
        if (f < 1) { m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f); } else m = SL.panear(px, KFN, 'pid', VC0, VC1, (st - 3.0) / 1.4);
        if (f >= 0.72) { ruta = RUTA_FN; nueva = clamp((f - 0.72) / 0.28, 0, 1); }
        if (st > 4.4) { linea(px, m, 18); SL.globo(px, 230, 128, 'TODA LA FSM VIVE EN\nLIB/QD2_MISSION_STEP.M', COL.ambar, m.X(XC + ANCHO[18] + 2), m.Y(LIN0 + 18 * DL + 2)); }
        if (st > 5.6) { linea(px, m, 5, COL.teal, 8); SL.globo(px, 200, 24, 'PERSISTENT S: EL ESTADO\nSE GUARDA ENTRE PASOS', COL.teal, m.X(XC + ANCHO[5] + 3), m.Y(LIN0 + 5 * DL + 2)); }
      } else {
        if (st < 1.0) {
          const fr = 1 - 0.78 * clamp(st / 1.0, 0, 1);
          m = SL.entrar(px, A_SUP, B_IN, fr); zoom = SL.zoomTxt(A_SUP, fr);
          if (fr >= 0.72) ruta = RUTA_SUP;
        } else {
          m = SL.panear(px, K9, 'pid', VA2, VA5, (st - 1.0) / 1.6);
          if (st > 2.6) {
            SL.marcar(px, K9, m, { solo: ['guard', 'rl1', 'rl2'], a: clamp((st - 2.6) / 0.5, 0, 1), etiquetas: false });
            pulsos(px, m, ['w_s1', 'w_s2', 'w_ctx'], s, COL.amarillo, 0.15);
            pulsos(px, m, ['w_u1', 'w_u2'], (s + 0.4) % 1, COL.teal, 0.2);
            pulsos(px, m, ['w_sp1', 'w_sp2'], (s + 0.55) % 1, SL.ORG.nuevo.c, 0.2);
            pulsos(px, m, ['w_d1', 'w_d2', 'w_ga'], (s + 0.8) % 1, COL.amarillo, 0.2);
            valor(px, m, 'dga', String(Math.floor(t * 0.6) % 2));
          }
          if (st > 3.2) SL.globo(px, 4, 158, 'SEPARACION HORIZONTAL\n>= 0.9 M (D_MIN_H)', SL.ORG.nuevo.c, m.X(760), m.Y(110));
          if (st > 4.0) SL.globo(px, 262, 160, '1/3 M/S POR NORMA:\nRECTA, NO EN L', SL.ORG.nuevo.c, m.X(1011), m.Y(126));
        }
      }
      SL.ventana(px, ruta, Object.assign({ nueva, zoom }, ETQ));
    },
  });

  // ================================================================ diapositiva B: capa del operador y paro
  const VB0 = SL.vista1(400, 213), VB2 = SL.vista1(0, 205), VB3 = SL.vista1(684, 290), VB4 = SL.vista1(800, 290);
  // palanca arriba/abajo de un switch del joystick (ARM, TO = Takeoff/Land, ES = Emergency Stop)
  function palanca(px, x, y, et, arriba, c) {
    px.rect(x, y + 6, 9, 6, '#3a3f4c'); px.box(x, y + 6, 9, 6, C.tinta);
    const yy = arriba ? y : y + 12; px.rect(x + 4, Math.min(yy, y + 9), 2, Math.abs(yy - (y + 9)) + 1, C.tinta);
    px.rect(x + 3, yy - 1, 4, 3, c);
    SL.t3(px, et, x + 5, y + 20, C.tinta, 'center');
  }
  const REGLAS = [
    { lin: [1], c: COL.verde, txt: 'ARM + TAKEOFF ARRIBA = PERMISO\n(EL DESPEGUE LO DA START EN LA UI)', ic: (px, x, y, g) => { palanca(px, x, y, 'ARM', g > 0.4, COL.verde); palanca(px, x + 14, y, 'TO', g > 0.7, COL.verde); } },
    { lin: [2, 3], c: COL.ambar, txt: 'TAKEOFF ABAJO EN VUELO = LAND ALL\nORDENADO: R BAJA PRIMERO, E SE APARTA', ic: (px, x, y, g) => { palanca(px, x, y, 'ARM', true, COL.verde); palanca(px, x + 14, y, 'TO', g < 0.5, COL.ambar); } },
    { lin: [4, 5], c: COL.naranja, txt: 'NO LO ACEPTA EN 2 S (O A LOS 90 S):\nRESPALDO CRUDO, ALERTA 8', ic: (px, x, y, g) => {
      px.circle(x + 12, y + 9, 8, C.tinta); px.circle(x + 12, y + 9, 7, C.papel, true); px.circle(x + 12, y + 9, 8, C.tinta);
      const a = g * Math.PI * 2 - Math.PI / 2; px.line(x + 12, y + 9, x + 12 + Math.cos(a) * 6, y + 9 + Math.sin(a) * 6, COL.rojo); px.dot(x + 12, y + 9, C.tinta);
    } },
    { lin: [6, 7], c: COL.rojo, txt: 'EMERGENCY STOP = CORTE INMEDIATO\n(COMMAND SOURCE SOLO CAMBIA EN TIERRA)', ic: (px, x, y, g) => palanca(px, x + 7, y, 'ES', g > 0.4, COL.rojo) },
  ];

  DECK.add({
    seccion: 'Simulink',
    titulo: 'Área 9: la capa del operador y el paro',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'El <b>OPERATOR SAFETY LAYER</b> decide qué disparos llegan a cada dron; los switches siguen mandando.',
      [2, 'Arm y Takeoff <b>arriba = PERMISO</b>; Takeoff abajo en vuelo = <b>LAND ALL</b> ordenado.'],
      [2, 'Sin respuesta en 2 s: <b>respaldo crudo</b> (alerta 8). <b>E-stop</b> = corte inmediato.'],
      [3, '<b>COMMAND MERGE</b> mete ese LAND ALL (cmd 3) en los comandos de Python.'],
      [4, '<b>END CHECK</b>: paro solo con <b>los dos en el suelo</b>.'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: zoom a la fila de abajo del área 9',
      'Paso 1: lo que entra y sale del OPERATOR SAFETY LAYER',
      'Paso 2: las 4 reglas de la nota (modo MISIÓN)',
      'Paso 3: OPERATOR COMMAND MERGE: el LAND ALL del operador',
      'Paso 4: MISSION END CHECK: paro con los dos en el suelo',
    ],
    notas: '<p>La fila de abajo del área 9 es la capa del operador, también nueva. El OPERATOR SAFETY LAYER (en la librería se llama OPERATOR SAFETY LAYER DUAL) recibe el reloj, los switches del área 1 (Joystick_Signals), los Cmd [arm takeoff estop] que pide el supervisor, el selector Command Source (0 = misión con 2 drones, por defecto; 1 = manual como el Equipo2, solo el dron 1), el Flight State de tierra de los dos drones con un paso de retardo (sin él habría lazo algebraico), las dos poses y Mission Info. Entrega los disparos de cada dron por Goto (Triggers_QDrone1/2, que usan el área 1, el área 8 y los limitadores), la fuente efectiva y el Operator Request.</p>' +
      '<p>Las reglas son las de la nota de la izquierda. En misión, Arm y Takeoff arriba son un permiso: el despegue lo da el START de la estación y el takeoff solo pasa 1 s después de armar. Bajar Takeoff en vuelo no corta de golpe (cada dron caería en su x,y); pide un LAND ALL ordenado al supervisor: R baja primero y E se aparta. Si el supervisor no lo acepta en 2 s, o pasan 90 s con el switch abajo, entra el respaldo crudo (alerta 8): suelta el takeoff, pero nunca el de un dron que tiene al otro debajo a menos de d_min_h. El E-stop es corte inmediato. Las alertas del operador son 5 E-stop, 6 Takeoff abajo, 7 Arm abajo y 8 respaldo crudo, y Command Source solo cambia en tierra, desarmados y con Arm y Takeoff abajo.</p>' +
      '<p>El Operator Request es [contador de peticiones, alerta] y llega con un paso de retardo al OPERATOR COMMAND MERGE. Cuando el contador cambia, el merge escribe cmd = 3 (LAND ALL) con heartbeat y cmd_seq + 0.5 durante un solo paso, así el supervisor lo acepta aunque la estación Python esté caída; en el paso siguiente vuelve a la secuencia real sin comando, para que no se repita un START viejo. La salida va por Python_Commands_Merged a la entrada Python Cmd del supervisor.</p>' +
      '<p>MISSION END CHECK corrige el paro automático del original, que detenía el modelo 3 s después de Land aunque el dron siguiera en el aire. Un dron terminó si su Flight State es 3 (Land) o 9 (MS Stop) y está en el suelo (rastreado, z &lt; 0.10 m) 3 s seguidos, o lleva 60 s seguidos sin rastreo. Stop Allowed sale por un Goto global y el Stop with Message del Flight Plan solo actúa cuando vale 1.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m, zoom = '100%';
      const s = (t * 0.45) % 1;
      if (paso === 0) {
        const A = { clave: 'mcMapa', v: 'pid', src: MSRC, blk: MAPA(VB0) }, B = { clave: K9, v: 'pid', src: VB0 };
        const f = clamp((st - 0.3) / 2.6, 0, 1);
        m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
        if (f >= 1) {
          SL.marcar(px, K9, m, { solo: ['osl'], a: clamp((st - 3) / 0.5, 0, 1) });
          if (st > 3.5) SL.globo(px, 4, 60, 'LA FILA DE ABAJO\nTAMBIEN ES NUEVA', SL.ORG.nuevo.c);
        }
      } else if (paso === 1) {
        m = SL.ver(px, SL.mundo(K9), VB0);
        SL.marcar(px, K9, m, { solo: ['osl'], a: 1, etiquetas: false });
        pulsos(px, m, ['w_joy'], s, COL.teal);
        pulsos(px, m, ['w_c1', 'w_c2'], (s + 0.2) % 1, COL.amarillo, 0.1);
        pulsos(px, m, ['w_cs', 'w_fs', 'w_po1', 'w_po2', 'w_mio', 'w_cko'], (s + 0.4) % 1, C.gris, 0.09);
        if (st > 1.0) pulsos(px, m, ['w_t1', 'w_t2', 'w_se', 'w_or'], (s + 0.6) % 1, SL.ORG.nuevo.c, 0.1);
        if (st > 0.6) SL.globo(px, 4, 24, 'SWITCHES DEL AREA 1', COL.teal, m.X(475), m.Y(240));
        if (st > 1.4) SL.globo(px, 4, 62, '[ARM TAKEOFF ESTOP]\nDEL SUPERVISOR', COL.amarillo, m.X(615), m.Y(250));
        if (st > 2.2) SL.globo(px, 4, 190, 'COMMAND SOURCE 0 = MISION', COL.ambar);
      } else if (paso === 2) {
        m = SL.panear(px, K9, 'pid', VB0, VB2, st / 1.4);
        if (st > 1.4) {
          REGLAS.forEach((r, i) => {
            const t0 = 1.6 + i * 1.1, a = clamp((st - t0) / 0.4, 0, 1); if (a <= 0) return;
            const y = 92 + i * 28, g = ((st - t0) % 2.5) / 2.5;
            const viva = st < t0 + 1.1 || i === REGLAS.length - 1 || st > 1.6 + REGLAS.length * 1.1;
            const y0 = m.Y(224 + r.lin[0] * 6) - 1, hh = (r.lin.length - 1) * 6 + 7;
            px.rect(m.X(17), y0, 3, hh, r.c);
            if (viva && st < 1.6 + REGLAS.length * 1.1) px.box(m.X(21), y0, m.X(321) - m.X(21), hh, r.c);
            r.ic(px, 6, y, st > 1.6 + REGLAS.length * 1.1 ? 0.99 : g);
            SL.globo(px, 40, y, r.txt, r.c);
          });
        }
      } else if (paso === 3) {
        m = SL.panear(px, K9, 'pid', VB2, VB3, st / 1.8);
        if (st > 1.8) {
          SL.marcar(px, K9, m, { solo: ['merge'], a: clamp((st - 1.8) / 0.5, 0, 1) });
          pulsos(px, m, ['w_or', 'w_or3'], s, COL.ambar, 0.25); pulsos(px, m, ['w_or2'], (s + 0.3) % 1, COL.ambar);
          pulsos(px, m, ['w_pc'], (s + 0.5) % 1, COL.teal); pulsos(px, m, ['w_pm'], (s + 0.75) % 1, SL.ORG.nuevo.c);
        }
        if (st > 2.4) SL.globo(px, 262, 22, 'LAND ALL = CMD 3\nDURANTE 1 PASO', COL.ambar, m.X(990), m.Y(337));
        if (st > 3.2) SL.globo(px, 2, 140, 'AUNQUE PYTHON\nESTE CAIDO', COL.teal);
      } else {
        m = SL.panear(px, K9, 'pid', VB3, VB4, st / 1.0);
        if (st > 1.0) {
          SL.marcar(px, K9, m, { solo: ['endc'], a: clamp((st - 1.0) / 0.5, 0, 1) });
          pulsos(px, m, ['w_fe1', 'w_fe2', 'w_mxe', 'w_pe1', 'w_pe2', 'w_ke'], s, C.gris, 0.1);
        }
        const fin = st < 2.5 ? '0 0' : st < 3.5 ? '1 0' : '1 1';
        if (st > 1.0) valor(px, m, 'dqf', fin);
        if (st > 3.5) { pulsos(px, m, ['w_sa', 'w_qf'], (s + 0.5) % 1, SL.ORG.nuevo.c, 0.3); SL.globo(px, 296, 104, 'PARO = LOS 2\nEN EL SUELO', SL.ORG.nuevo.c, m.X(1150), m.Y(409)); }
        if (st > 4.2) SL.globo(px, 4, 24, 'CORRIGE EL PARO\nDEL ORIGINAL', COL.ambar);
      }
      SL.ventana(px, RUTA0, Object.assign({ nueva: 1, zoom }, ETQ));
    },
  });
})();
