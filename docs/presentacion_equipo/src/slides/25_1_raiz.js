// 25 Simulink · 1) La raiz del modelo de tierra: QD2_MissionCtrl_NoJoystick_2021a (Equipo2) contra
// QD2_MissionCtrl_Dual_PID / _MPC. Mundo 'raiz' (capturas: simulink_qdrone2/capturas/original_raiz.png y dual_pid_raiz.png).
(() => {
  const C = SL.C;
  // versiones: 'orig' (Equipo2), 'pid' y 'mpc' (las nuestras; en la raiz solo cambia la nota de la derecha)
  SL.M.raiz = {
    W: 384, H: 252,
    els(v) {
      const dual = v !== 'orig';
      const E = [
        // instrucciones del Equipo2 (texto de lejos) y logo
        { k: 'txt', s: 'INSTRUCTIONS', x: 55, y: 3, c: C.rojoT, al: 'center', f: 5 },
        { k: 'nota', x: 3, y: 14, c: '#b4b4b4', lin: [104, 70, 104, 96, 50, 0, 104, 100, 104, 88, 104, 60, 104, 98, 0, 104, 104, 86, 104, 72, 0, 90, 104, 96] },
        { k: 'logo', x: 262, y: 2 },
        { k: 'txt', s: 'QUANSER AUTONOMOUS VEHICLES RESEARCH STUDIO', x: 381, y: 21, al: 'right' },
        { k: 'txt', s: 'MISSION CONTROL - QDRONE 2 POSITION CONTROL', x: 381, y: 28, c: C.rojoT, al: 'right' },
        { k: 'txt', s: 'NOTE:', x: 274, y: 42, c: C.rojoT },
        { k: 'nota', x: 274, y: 50, c: '#e9d33a', lin: [100, 96] },
        { k: 'nota', x: 274, y: 60, c: '#b4b4b4', lin: [104, 92, 100, 60, 0, 100, 96, 104, 92, 50] },
        // el bloque cian: MISSION CONTROL
        { k: 'blk', id: 'mc', org: dual ? 'mod' : null, c: 'cian', x: 132, y: 38, w: 104, h: 64,
          ent: ['TIMESTAMP RECEIVED (S)', 'COMMUNICATION ISSUE (0,1)'], pe: [12, 48],
          sal: ['TRIGGERS (0,1) [4]', 'ISTRACKING (0,1)', 'MEASURED POSE (M,RAD) [6]', 'DESIRED POSE (M,RAD) [4]', 'TIMESTAMP TO SEND (S)'], ps: [6, 18, 30, 42, 56],
          n: 'MISSION CONTROL QDRONE POSITION CONTROL' },
        { k: 'bus', id: 'mux', x: 244, y: 38, h: 64 },
        ...[44, 56, 68, 80, 94].map(y => ({ k: 'w', p: [[236, y], [243, y]] })),
        { k: 'w', id: 'w_bus', p: [[247, 70], [264, 70], [264, 137], [241, 137]], bus: dual, et: dual ? '[1X16]' : null, etp: [249, 64] },
        // Communication (dron 1)
        { k: 'disp', id: 'ci', org: dual ? 'orig' : null, x: 124, y: 112, w: 19, h: 8 },
        { k: 'txt', s: dual ? 'COMM ISSUE' : 'COMM ISSUE', x: 146, y: 114 },
        { k: 'blk', id: 'com1', org: v === 'mpc' ? 'mod' : dual ? 'orig' : null, c: 'rojo', x: 136, y: 124, w: 104, h: 26, volteado: true,
          ent: ['DATA IN'], pe: [13], sal: ['COMMUNICATION ISSUE (0,1)', 'TIMESTAMP RECEIVED (S)'], ps: [6, 20],
          n: dual ? 'COMMUNICATION QDRONE 1' : 'COMMUNICATION' },
        { k: 'w', id: 'w_ci', p: [[135, 130], [120, 130], [120, 86], [131, 86]] },
        { k: 'pto', x: 120, y: 116 }, { k: 'w', p: [[120, 116], [123, 116]] },
        { k: 'w', id: 'w_ts', p: [[135, 144], [112, 144], [112, 50], [131, 50]] },
      ];
      if (dual) E.push(
        // notas rojas (izquierda) y DOS QDRONES (derecha)
        { k: 'nota', x: 3, y: 128, c: '#ee8a8a', lin: [104, 96, 100, 92, 104, 86, 70] },
        { k: 'txt', s: 'DOS QDRONES', x: 274, y: 152 },
        { k: 'nota', x: 274, y: 160, c: '#b4b4b4', lin: [104, 100, 104, 80, 0, 104, 96, 104, 60, 0, 104, 104, 92, 0, 100, 104, 70, 0, 104, 90] },
        // Communication QDrone 2 (copia del rojo)
        { k: 'disp', id: 'ci2', org: 'nuevo', x: 124, y: 164, w: 19, h: 8 },
        { k: 'txt', s: 'COMM ISSUE QDRONE 2', x: 146, y: 166 },
        { k: 'blk', id: 'com2', org: 'nuevo', c: 'rojo', x: 136, y: 176, w: 104, h: 26, volteado: true,
          ent: ['DATA IN'], pe: [13], sal: ['COMMUNICATION ISSUE (0,1)', 'TIMESTAMP RECEIVED (S)'], ps: [6, 20], n: 'COMMUNICATION QDRONE 2' },
        { k: 'pto', x: 122, y: 182 }, { k: 'w', p: [[122, 182], [122, 168], [123, 168]] },
        { k: 'w', p: [[135, 182], [107, 182]] }, { k: 'tag', id: 'g_ci2', org: 'nuevo', x: 40, y: 179, w: 66, h: 7, dir: 'der', n: 'QD2 COMM ISSUE' },
        { k: 'w', p: [[135, 196], [107, 196]] }, { k: 'tag', id: 'g_ts2', org: 'nuevo', x: 40, y: 193, w: 66, h: 7, dir: 'der', n: 'QD2 TIMESTAMP' },
        { k: 'tag', id: 'f_d2', org: 'nuevo', x: 252, y: 186, w: 62, h: 7, dir: 'izq', n: 'QD2 DATA IN' }, { k: 'w', id: 'w_d2', p: [[251, 189], [241, 189]], bus: true, et: '[1X16]', etp: [270, 196] },
        // PYTHON BRIDGE
        { k: 'blk', id: 'py', org: 'nuevo', c: 'naranja', x: 136, y: 216, w: 104, h: 26, volteado: true,
          ent: ['TELEMETRY [64]'], pe: [13], sal: ['PYTHON COMMANDS [32]', 'PYTHON CONNECTED (0,1)'], ps: [6, 20], n: 'PYTHON BRIDGE' },
        { k: 'w', id: 'w_pc', p: [[135, 222], [107, 222]], bus: true }, { k: 'tag', id: 'g_pc', org: 'nuevo', x: 40, y: 219, w: 66, h: 7, dir: 'der', n: 'PY COMMANDS' },
        { k: 'disp', id: 'pyc', org: 'nuevo', x: 105, y: 232, w: 19, h: 8, n: 'PYTHON CONNECTED' }, { k: 'w', p: [[135, 236], [125, 236]] },
        { k: 'tag', id: 'f_pt', org: 'nuevo', x: 252, y: 226, w: 62, h: 7, dir: 'izq', n: 'PY TELEMETRY' }, { k: 'w', id: 'w_pt', p: [[251, 229], [241, 229]], bus: true, et: '[64X1]', etp: [270, 236] },
      );
      return E;
    },
  };

  const MODELO = { orig: 'QD2_MISSIONCTRL_NOJOYSTICK_2021A', pid: 'QD2_MISSIONCTRL_DUAL_PID' };
  const ARRIBA = SL.vista1(0, 0), ABAJO = SL.vista1(0, 66);

  DECK.add({
    seccion: 'Simulink',
    titulo: 'La raíz del modelo de tierra: antes y después',
    layout: 'split', lienzo: [384, 216],
    puntos: [
      'Equipo2 (<code>NoJoystick_2021a</code>): en la raíz solo hay <b>MISSION CONTROL</b> (cian) y <b>Communication</b> (rojo), unidos por un bus de 16 doubles.',
      [1, 'En <code>Dual_PID</code> se <b>copió</b> Communication para el dron 2 (<b>:18002</b>) y se agregó el <b>PYTHON BRIDGE</b> (:18700).'],
      [2, 'Nada original se movió: lo nuevo se conecta con <b>Goto/From globales</b>.'],
      [3, 'La estación manda <b>32 doubles</b> de comandos y recibe <b>64</b> de telemetría a 50 Hz.'],
      [4, 'El bloque cian se ve igual por fuera; por dentro vive casi todo lo nuevo. Entremos.'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: la raíz del Equipo2: 2 bloques y un bus de 16 doubles',
      'Paso 1: nuestro modelo dual: abajo aparecen 2 bloques nuevos',
      'Paso 2: azul = del Equipo2, naranja = cambiado, verde = nuevo',
      'Paso 3: quién le habla a quién y por qué puerto',
      'Paso 4: doble clic en MISSION CONTROL',
    ],
    notas: '<p>Así se ve la raíz del modelo de tierra del Equipo2 en Simulink: las instrucciones a la izquierda, el logo de QUARC y solo dos bloques. El cian, MISSION CONTROL QDRONE POSITION CONTROL, decide la consigna; el rojo, Communication, es el Stream Server que se la manda al dron. El bus negro junta triggers, isTracking, pose medida, pose deseada y el timestamp: 16 doubles.</p>' +
      '<p>En nuestro modelo dual la parte de arriba quedó idéntica (solo el rojo se llama ahora Communication QDrone 1 y sigue en el puerto 18001). Abajo agregamos dos bloques: una copia del rojo para el dron 2, en el 18002, y el PYTHON BRIDGE, otro Stream Server en el 18700 al que se conecta la estación Python.</p>' +
      '<p>Una regla que seguimos: no mover ni recablear bloques del Equipo2. Por eso las señales nuevas viajan con Goto/From globales, esas etiquetas con punta: lo que entra a un Goto sale en el From con el mismo nombre, en cualquier nivel del modelo.</p>' +
      '<p>Los colores de los contornos se repiten en toda la sección: azul es del Equipo2 sin cambios, naranja es del Equipo2 pero cambiado, verde es nuestro. En la versión MPC el rojo del dron 1 también cambia (manda 24 doubles), lo vemos al final.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const v = paso === 0 ? 'orig' : 'pid';
      const ruta = [MODELO[v]];
      let m, zoom = '100%';
      if (paso === 0) {
        m = SL.ver(px, SL.mundo('raiz', 'orig'), ARRIBA);
      } else if (paso === 1) {
        const f = ease.inout((st - 0.4) / 2.2);
        SL.ver(px, SL.mundo('raiz', 'orig'), SL.mezcla(ARRIBA, ABAJO, f));
        m = SL.ver(px, SL.mundo('raiz', 'pid'), SL.mezcla(ARRIBA, ABAJO, f), SL.PAPEL, clamp((st - 0.2) / 0.8, 0, 1));
        if (st > 2.6) SL.marcar(px, 'raiz', m, { orgs: ['nuevo'], a: clamp((st - 2.6) / 0.4, 0, 1), etiquetas: false });
      } else if (paso === 2 || paso === 3) {
        m = SL.ver(px, SL.mundo('raiz', 'pid'), ABAJO);
        SL.marcar(px, 'raiz', m, { a: paso === 2 ? clamp(st / 0.6, 0, 1) : 0.6, etiquetas: paso === 2 });
      } else {
        const A = { clave: 'raiz', v: 'pid', src: ABAJO, id: 'mc' }, B = { clave: 'mcMapa', v: 'pid', src: SL.vista1(0, 0) };
        const f = clamp((st - 0.3) / 2.6, 0, 1);
        m = SL.entrar(px, A, B, f); zoom = SL.zoomTxt(A, f);
      }
      // flujo de datos (paso 3): pulsos por los cables y los puertos de cada Stream Server
      if (paso === 3) {
        const P = pts => pts.map(([x, y]) => [m.X(x), m.Y(y)]);
        const s = (t * 0.45) % 1;
        SL.pulso(px, P([[236, 68], [247, 70], [264, 70], [264, 137], [241, 137]]), s, COL.teal, 2, 0.15);
        SL.pulso(px, P([[320, 189], [251, 189], [241, 189]]), (s + 0.3) % 1, COL.teal, 1);
        SL.pulso(px, P([[320, 229], [241, 229]]), (s + 0.5) % 1, COL.amarillo, 1);
        SL.pulso(px, P([[135, 222], [40, 222]]), (s + 0.1) % 1, COL.ambar, 1);
        SL.globo(px, 282, 76, ':18001 > DRON 1', COL.teal, m.X(240), m.Y(137));
        SL.globo(px, 282, 120, ':18002 > DRON 2', COL.teal, m.X(240), m.Y(189));
        SL.globo(px, 268, 166, ':18700 <> ESTACION', COL.ambar, m.X(240), m.Y(229));
      }
      if (paso === 2 && st > 0.8) SL.globo(px, 6, 168, 'GOTO/FROM: SIN\nMOVER NADA', COL.verde, m.X(40), m.Y(182));
      SL.ventana(px, paso === 4 && st > 0.3 + 2.6 * 0.72 ? [MODELO.pid, 'MISSION CONTROL QDRONE POSITION CONTROL'] : ruta,
        { zoom, leyenda: paso >= 2 && paso <= 3, etiqueta: paso === 0 ? 'ORIGINAL EQUIPO2' : 'NUESTRO (DUAL)', etiquetaC: paso === 0 ? SL.ORG.orig.c : SL.ORG.nuevo.c });
    },
  });
})();
