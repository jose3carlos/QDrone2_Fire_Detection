// 25 Simulink · 2) Dentro de MISSION CONTROL: el mapa de las 10 areas (1-6 del Equipo2, 7-10 nuestras).
// Mundo 'mcMapa' = la captura dual_pid_mission_control.png escalada x0.289 (+14 en x); los bloques van como siluetas.
// Rect de cada area: SL.rectDe('mcMapa', 'a1'...'a10'). Fuente de lo que cambio: simulink_qdrone2/construir_modelos.m.
(() => {
  const C = SL.C;
  const S = (x, y, w, h, c = 'blanco', extra = {}) => Object.assign({ k: 'blk', x, y, w, h, c, sombra: false }, extra);
  const T = (x, y, w, dir = 'der') => ({ k: 'tag', x, y, w, h: 5, dir });
  const mini = (x, y) => ({ k: 'fn', x, y, fn: px => { px.rect(x, y, 14, 12, '#5a5a5a'); px.box(x, y, 14, 12, C.tinta); px.circle(x + 7, y + 6, 4, '#d0d0d0', true); px.circle(x + 7, y + 6, 2, '#f08a24', true); } });
  const verde = (x, y) => S(x, y, 7, 7, 'verde');
  const AREAS = [
    { id: 'a1', org: 'mod', x: 21, y: 33, w: 152, h: 60, n: '1. JOYSTICK INTERFACE' },
    { id: 'a2', org: 'mod', x: 21, y: 95, w: 152, h: 44, n: '2. LOCALIZATION DATA SERVER' },
    { id: 'a4', org: 'mod', x: 179, y: 33, w: 190, h: 106, n: '4. COMMAND GENERATION' },
    { id: 'a3', org: 'orig', x: 21, y: 145, w: 101, h: 59, n: '3. COMMUNICATION' },
    { id: 'a5', org: 'orig', x: 127, y: 145, w: 100, h: 58, n: '5. SIGNAL CHECK' },
    { id: 'a6', org: 'orig', x: 232, y: 145, w: 129, h: 68, n: '6. BLACKBOX' },
    { id: 'a7', org: 'nuevo', x: 21, y: 218, w: 190, h: 71, n: '7. LOCALIZATION DATA SERVER - QDRONE 2' },
    { id: 'a8', org: 'nuevo', x: 216, y: 218, w: 152, h: 71, n: '8. COMM/CHECK/FLIGHT PLAN - QDRONE 2' },
    { id: 'a9', org: 'nuevo', x: 21, y: 294, w: 347, h: 196, n: '9. MISSION SUPERVISION - 2 QDRONES (PYTHON COMMANDS -> SETPOINTS)' },
    { id: 'a10', org: 'nuevo', x: 21, y: 495, w: 347, h: 82, n: '10. PYTHON BRIDGE TELEMETRY & BLACKBOX - 2 QDRONES' },
  ];
  SL.M.mcMapa = {
    W: 384, H: 580, sinClic: true,   // las areas son anotaciones, no subsistemas: se llega con zoom, sin doble clic
    els(v) {
      const E = AREAS.map(a => Object.assign({ k: 'area' }, a));
      E.push(
        // Group Description y el joystick FrSky (sin usar)
        { k: 'txt', s: 'GROUP DESCRIPTION:', x: 129, y: 2 }, { k: 'fn', fn: px => px.rect(129, 8, 71, 1, C.tinta) },
        { k: 'nota', x: 129, y: 11, c: '#b4b4b4', lin: [80, 74, 82, 70] },
        { k: 'nota', x: 219, y: 2, c: '#b4b4b4', lin: [60, 0, 140, 130, 146, 90] },
        S(20, 17, 30, 12, 'blanco', { c: '#f4f4f4' }),
        // 1. Joystick
        verde(37, 40), verde(37, 52), verde(37, 64), { k: 'bus', x: 50, y: 38, w: 2, h: 49 }, { k: 'bus', x: 64, y: 50, w: 2, h: 30 },
        S(79, 38, 6, 6, 'azul'), S(112, 49, 31, 12), S(86, 74, 11, 3, 'amarillo'), S(86, 81, 20, 5), T(120, 66, 40), T(78, 66, 30),
        // 2. Localization
        { k: 'opti', x: 60, y: 104 }, S(98, 126, 16, 9, 'blanco', { c: '#f2f2f2' }), S(138, 101, 10, 11, 'amarillo'), S(124, 106, 8, 4), S(115, 128, 8, 4), S(152, 117, 8, 4),
        // 4. Command Generation
        S(216, 37, 7, 7, 'naranja'), S(237, 37, 32, 24), S(195, 52, 31, 7), verde(259, 77), S(237, 92, 39, 13), S(287, 52, 10, 53),
        S(185, 107, 26, 13), T(250, 126, 46, 'izq'), { k: 'nota', x: 300, y: 38, c: '#b4b4b4', lin: [60, 56, 62, 50] }, S(330, 55, 32, 25, 'blanco', { sombra: false }),
        { k: 'nota', x: 333, y: 58, c: '#f08080', lin: [20, 26, 24, 26, 18] }, S(326, 92, 7, 4), S(340, 92, 7, 4), T(316, 117, 46, 'izq'),
        // 3. Communication
        S(32, 169, 20, 9), S(57, 158, 5, 5), S(70, 151, 14, 3), S(87, 177, 19, 7), T(81, 164, 36, 'izq'),
        // 5. Signal Check
        S(141, 164, 10, 7, 'q'), S(159, 171, 7, 7), S(196, 166, 8, 7), T(177, 181, 46, 'izq'),
        // 6. Blackbox
        ...[152, 161, 170, 180, 189, 198].map(y => T(245, y, 40, 'der')), { k: 'bus', x: 291, y: 150, w: 2, h: 54 }, mini(311, 168),
        // 7. Localization QD2
        S(75, 240, 27, 15), S(119, 225, 10, 10, 'amarillo'), { k: 'bus', x: 177, y: 227, w: 2, h: 44 }, S(156, 263, 9, 7, 'q'),
        T(28, 245, 38, 'der'), T(135, 229, 28, 'izq'), T(135, 244, 28, 'izq'), T(95, 273, 36, 'izq'), { k: 'nota', x: 30, y: 262, c: '#b4b4b4', lin: [70, 66, 72, 40] },
        // 8. Comm, check y Flight Plan QD2
        S(231, 240, 20, 9), S(270, 223, 10, 3), S(269, 245, 20, 6), S(337, 225, 29, 12), S(222, 262, 9, 7, 'q'), S(240, 266, 7, 7),
        T(220, 230, 34, 'izq'), T(253, 247, 30, 'izq'), T(316, 254, 30, 'izq'), { k: 'nota', x: 318, y: 262, c: '#b4b4b4', lin: [44, 46, 40, 30] },
        // 9. Mission Supervision
        S(71, 304, 30, 21), S(84, 332, 15, 35, 'amarillo'), S(146, 301, 45, 49), S(130, 303, 9, 5), S(197, 331, 11, 3, 'amarillo'),
        S(292, 298, 34, 16), S(292, 319, 34, 16), S(199, 370, 40, 81), S(187, 406, 6, 7, 'naranja'), S(289, 429, 31, 16),
        S(292, 456, 34, 31), S(332, 475, 12, 5, 'amarillo'),
        { k: 'nota', x: 27, y: 330, c: '#b4b4b4', lin: [50, 46, 52, 40] }, { k: 'nota', x: 27, y: 375, c: '#b4b4b4', lin: [76, 70, 74, 72, 66, 70, 60] },
        { k: 'nota', x: 27, y: 460, c: '#b4b4b4', lin: [126, 120, 126, 110, 90] },
        // 10. Python Bridge Telemetry & Blackbox
        S(73, 501, 32, 11), S(73, 518, 32, 11), { k: 'bus', x: 133, y: 536, w: 2, h: 40 }, S(195, 502, 40, 57), mini(311, 523),
        { k: 'nota', x: 248, y: 503, c: '#b4b4b4', lin: [100, 96, 104, 80] }, { k: 'nota', x: 24, y: 536, c: '#b4b4b4', lin: [40, 38, 42, 30] },
        ...[537, 543, 549, 555, 561, 567].map(y => T(96, y, 34, 'izq')),
      );
      if (v === 'mpc') E.push(S(239, 337, 40, 24), S(304, 374, 37, 40), S(226, 361, 6, 7, 'naranja'), S(282, 349, 11, 4, 'amarillo'));
      else E.push(S(224, 301, 43, 31), S(268, 345, 11, 4, 'amarillo'));
      return E;
    },
  };

  const RUTA = ['QD2_MISSIONCTRL_DUAL_PID', 'MISSION CONTROL QDRONE POSITION CONTROL'];
  const V0 = SL.vista1(0, 0), V1 = SL.vista1(0, 30), V2 = SL.vista1(0, 200), V3 = SL.vista1(0, 300), V4 = SL.vista1(0, 394);
  const TODO = SL.aspecto({ x: 0, y: 0, w: 384, h: 580 }, SL.PAPEL, 1.02);
  const GRUPOS = [ // vista general (paso 4): grupos y su texto, en coords del mundo
    { ids: ['a1', 'a2', 'a3', 'a4', 'a5', 'a6'], org: 'orig', txt: '1-6 DEL EQUIPO2\n(1, 2 Y 4 CAMBIARON)', y: 26 },
    { ids: ['a7', 'a8'], org: 'nuevo', txt: '7-8 COPIAS\nPARA EL DRON 2', y: 82 },
    { ids: ['a9'], org: 'nuevo', txt: '9 SUPERVISION\nDE LA MISION', y: 122 },
    { ids: ['a10'], org: 'nuevo', txt: '10 TELEMETRIA\nY CAJA NEGRA', y: 166 },
  ];

  DECK.add({
    seccion: 'Simulink',
    titulo: 'Dentro de MISSION CONTROL: 6 áreas heredadas y 4 nuevas',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'El Equipo2 ordenó su lógica en <b>6 áreas grises</b>, con una "Group Description" arriba. Las dejamos en su lugar.',
      [1, 'Solo tres cambiaron poco: <b>1</b> (los disparos del dron 1 vienen del OPERATOR SAFETY LAYER), <b>2</b> (OptiTrack da 2 rigid bodies) y <b>4</b> (un switch elige de dónde sale la consigna). <b>3, 5 y 6</b> quedaron igual.'],
      [2, 'Áreas <b>7 y 8</b>: copias de 2, 3 y 5 y del Flight Plan, ahora para el <b>dron 2</b>.'],
      [3, 'Área <b>9</b>: Mission Supervision, el cerebro nuevo. Área <b>10</b>: la telemetría de 64 doubles y la caja negra de la misión.'],
      [4, 'El modelo no se dibujó a mano: <code>construir_modelos.m</code> abre el original y le agrega lo nuestro por código.'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: la ventana adentro del bloque cian, con su Group Description',
      'Paso 1: áreas 1-6: azul sin cambios, naranja con cambios chicos',
      'Paso 2: áreas 7 y 8: lo mismo, para el dron 2',
      'Paso 3: áreas 9 y 10: lo que no existía',
      'Paso 4: el subsistema completo de un vistazo',
    ],
    notas: '<p>Entramos al bloque cian. El Equipo2 organizó su lógica en seis áreas grises y arriba dejó una "Group Description" que dice qué hace cada una: 1 lee los switches de armado, despegue y paro; 2 lee OptiTrack; 3 vigila la comunicación; 4 genera la consigna con waypoints; 5 mide el tiempo de ida y vuelta, y 6 guarda la caja negra.</p>' +
      '<p>Esas seis áreas siguen donde estaban. Tres cambiaron poquito: en la 1, el Flight Plan del dron 1 ya no recibe los switches directo sino los "disparos efectivos" que calcula nuestra capa del operador; en la 2, el bloque de OptiTrack ahora entrega dos rigid bodies, 14 valores, y un Selector separa los 7 del dron 1 de los 7 del dron 2; en la 4, un Command Source Switch elige si la consigna del dron 1 sale de los waypoints originales (modo manual) o de nuestra misión.</p>' +
      '<p>Abajo agregamos cuatro áreas: la 7 y la 8 son copias para el dron 2, la 9 es el cerebro de la misión y la 10 arma la telemetría para la estación y la guarda. Todo esto lo genera el script construir_modelos.m, que abre el modelo original y le agrega lo nuestro, así que se puede regenerar igual en cualquier versión de MATLAB.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      let m;
      if (paso === 0) m = SL.panear(px, 'mcMapa', 'pid', V0, V1, (st - 0.8) / 2.5);
      else if (paso === 1) {
        m = SL.ver(px, SL.mundo('mcMapa'), V1);
        SL.marcar(px, 'mcMapa', m, { solo: ['a1', 'a2', 'a3', 'a4', 'a5', 'a6'], a: clamp(st / 0.6, 0, 1) });
        if (st > 0.8) {
          SL.globo(px, 64, 66, 'DISPAROS EFECTIVOS', SL.ORG.mod.c);
          SL.globo(px, 64, 122, '2 RIGID BODIES', SL.ORG.mod.c);
          SL.globo(px, 240, 124, 'COMMAND SOURCE', SL.ORG.mod.c, m.X(292), m.Y(110));
        }
      } else if (paso === 2) {
        m = SL.panear(px, 'mcMapa', 'pid', V1, V2, st / 1.6);
        if (st > 1.4) SL.marcar(px, 'mcMapa', m, { solo: ['a7', 'a8'], a: clamp((st - 1.4) / 0.5, 0, 1) });
        if (st > 2) SL.globo(px, 120, 150, 'COPIAS PARA EL DRON 2', SL.ORG.nuevo.c);
      } else if (paso === 3) {
        if (st < 3.5) m = SL.panear(px, 'mcMapa', 'pid', V2, V3, st / 1.6); else m = SL.panear(px, 'mcMapa', 'pid', V3, V4, (st - 3.5) / 2);
        if (st > 1.4) SL.marcar(px, 'mcMapa', m, { solo: ['a9', 'a10'], a: clamp((st - 1.4) / 0.5, 0, 1) });
      } else {
        const f = ease.inout(st / 1.6);
        m = SL.ver(px, SL.mundo('mcMapa'), SL.mezcla(V4, TODO, f));
        if (f >= 1) {
          GRUPOS.forEach((g, i) => {
            const a = clamp((st - 1.6 - i * 0.35) / 0.4, 0, 1);
            g.ids.forEach(id => SL.contorno(px, m.R(SL.rectDe('mcMapa', id)), SL.el('mcMapa', id).org, a, false));
            if (a > 0) {
              const r = m.R(SL.rectDe('mcMapa', g.ids[0]));
              SL.globo(px, i % 2 ? 6 : 254, SL.PAPEL.y + g.y - 12, g.txt, SL.ORG[g.org === 'orig' ? 'orig' : 'nuevo'].c, i % 2 ? r.x - 2 : r.x + r.w + 2, r.y + 6);
            }
          });
        }
      }
      SL.ventana(px, RUTA, { nueva: paso === 0 ? clamp(st / 0.6, 0, 1) : 1, leyenda: paso >= 1 && paso <= 3, zoom: paso === 4 && st > 0.3 ? Math.round(100 * Math.min(1, SL.PAPEL.w / SL.mezcla(V4, TODO, ease.inout(st / 1.6)).w)) + '%' : '100%' });
    },
  });
})();
