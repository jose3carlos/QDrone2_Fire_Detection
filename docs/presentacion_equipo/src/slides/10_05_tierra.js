// 10 Origen · 05 Original en tierra y su enlace con el dron (Stream Server :18001 <-> Stream Client); el video va aparte
(() => {
  const PC = { x: 6, y: 8, w: 142, h: 90 };
  const AREA = { opti: 24, sw: 42, wp: 60, srv: 78 };   // y de cada area dentro de la PC
  const DR = { x: 268, y: 40, w: 112, h: 60 };
  const LINK_Y = 85, LX0 = PC.x + PC.w, LX1 = DR.x;
  const CAMS = [[196, 2], [246, 2]];
  const DRON = [324, 26];
  const PY = { x: 156, y: 124, w: 106, h: 18 };
  // 9 waypoints del original (x, y en m), vistos desde arriba en una mini arena
  const WP = [[0, 0], [-1.5, -1.5], [0, -1.5], [1.5, -1.5], [-1.5, 1.5], [0, 1.5], [1.5, 1.5], [1.5, 0.75], [0, 0]];

  function area(px, y, num, nombre, on, c) {
    px.panel(PC.x + 6, y, PC.w - 12, 15, on ? COL.panel : COL.noche, on ? c : COL.linea);
    px.text(num, PC.x + 10, y + 4, on ? COL.amarillo : COL.grisO);
    px.text(nombre, PC.x + 20, y + 4, on ? COL.tinta : COL.grisO);
  }
  function tren(px, x0, x1, y, n, c, prog) { // n vagones (1 double = 1 vagon) viajando de x0 a x1
    const L = n * 4, x = lerp(x0 - L, x1, prog);
    for (let i = 0; i < n; i++) { const xi = x + i * 4; if (xi >= Math.min(x0, x1) && xi + 3 <= Math.max(x0, x1)) px.rect(xi, y, 3, 3, c); }
  }
  function foto(px, x, y) { px.rect(x - 3, y - 2, 7, 5, COL.tinta); px.dot(x - 1, y, COL.verdeO); px.dot(x, y - 1, COL.verdeO); px.dot(x + 1, y, COL.verdeO); px.dot(x + 2, y - 1, COL.amarillo); }

  DECK.add({
    seccion: 'Origen',
    titulo: 'Original en tierra y su enlace con el dron',
    layout: 'wide',
    puntos: [
      'La PC corre <b>QD2_MissionCtrl_NoJoystick</b> a 1 kHz: lee <b>OptiTrack</b> y decide la posición deseada. No controla motores.',
      [1, 'Switches Arm, Takeoff/Land y E-Stop (en lugar de joystick), Flight Plan 0/1/2/3/9 y <b>9 waypoints fijos</b>.'],
      [2, '<b>Stream Server :18001</b> (PC) ⇄ <b>Stream Client</b> (dron): 16 doubles de ida a 1 kHz y 1 de eco; loopback p50 4 ms.'],
      [3, 'El <b>video no pasa por aquí</b>: el streamer de la Jetson (:18800, TCP, QDF1) lo escribimos nosotros.'],
    ],
    pasos: 3,
    leyendas: [
      'Paso 0: OptiTrack mide la pose del dron y la PC la recibe',
      'Paso 1: switches + Flight Plan + 9 waypoints = posición deseada',
      'Paso 2: Stream Server :18001 (PC) y Stream Client (dron)',
      'Paso 3: el video viaja por otro canal que escribimos nosotros',
    ],
    notas: '<p>Ahora la otra mitad del original: el modelo de tierra QD2_MissionCtrl_NoJoystick_2021a, que corre en la PC Windows a 1 kHz. Ojo: no controla motores; solo mide, decide y manda.</p>' +
      '<p>Mide con OptiTrack: el bloque Trackables de QUARC lee la pose del rigid body. Decide con los switches del operador (Arm, Takeoff/Land y E-Stop, que sustituyen al joystick; de ahí "NoJoystick"), con el Flight Plan de estados 0, 1, 2, 3 y 9 y con una lista fija de 9 waypoints a 1 m de altura; pasa al siguiente punto después de 5 s dentro de 0.1 m.</p>' +
      '<p>Manda por el enlace original: en la PC un Stream Server escucha en el puerto 18001 y el binario del dron trae un Stream Client que se conecta a él. De ida viajan 16 doubles a 1 kHz (arm, takeoff, e-stop, un 0 del joystick, isTracking, pose medida, pose deseada y un timestamp) y de regreso el dron devuelve solo el timestamp; con ese eco se mide el loopback, que en el vuelo del 20-nov dio una mediana de 4 ms.</p>' +
      '<p>Corrección importante: el video de la cámara NO pasa por estos servidores y clientes. El streamer que corre en la Jetson y manda JPEG por TCP al puerto 18800 lo escribimos nosotros.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.grid(0, 0, 384, 144, 16, 'rgba(38,47,82,0.30)');
      // PC de tierra
      px.panel(PC.x, PC.y, PC.w, PC.h, COL.negro, COL.azul);
      px.text('PC: MISSIONCTRL', PC.x + PC.w / 2, PC.y + 4, COL.azul, 1, 'center');
      area(px, AREA.opti, '2', 'OPTITRACK', true, COL.rojo);
      area(px, AREA.sw, '1', 'SWITCHES', paso >= 1, COL.ambar);
      area(px, AREA.wp, '4', '9 WAYPOINTS', paso >= 1, COL.ambar);
      area(px, AREA.srv, '3', 'STREAM SERVER', paso >= 2, COL.azul);
      // OptiTrack: camaras, rayos al dron y pose hacia la PC
      CAMS.forEach(([x, y], i) => { ART.optitrack(px, x, y, t + i); if (Math.sin(t * 5 + i) > -0.3 || t === 0) px.line(x + 4, y + 9, DRON[0], DRON[1] + 2, 'rgba(255,77,94,0.35)', 2); });
      px.poly([[196, 8], [170, 8], [170, AREA.opti + 7], [PC.x + PC.w, AREA.opti + 7]], COL.rojo, 2);
      const kp = (t * 0.8) % 1; ART.packet(px, ...px.along([[196, 8], [170, 8], [170, AREA.opti + 7], [PC.x + PC.w + 2, AREA.opti + 7]], t === 0 ? 1 : kp), COL.rojo);
      px.text('POSE', 173, 14, COL.rojo);
      // dron (siempre volando; es el original con 1 dron)
      ART.droneSide(px, DRON[0], DRON[1] + Math.round(Math.sin(t * 2)), t, COL.gris, { cam: paso >= 3 });
      // paso 1: switches y waypoints
      if (paso >= 1) {
        ['ARM', 'TKO', 'E-S'].forEach((s, i) => {
          const x = 98 + i * 14, up = i < 2 ? (paso > 1 || st > 0.4 + i * 0.4) : false;
          px.rect(x, AREA.sw + 3, 3, 9, COL.noche); px.rect(x, up ? AREA.sw + 3 : AREA.sw + 8, 3, 4, i === 2 ? COL.rojo : COL.verde);
        });
        // mini arena con los 9 puntos
        const MX = 118, MY = AREA.wp + 7, S = 3.3;
        WP.forEach(([x, y]) => px.dot(MX - y * S, MY - x * S * 0.9, COL.gris));
        const k = t <= 0 ? 0 : (t * 0.25) % 1, i = Math.min(8, Math.floor(k * 9)), j = Math.min(8, i + 1), f = clamp((k * 9 - i) * 2 - 1, 0, 1);
        const p = [lerp(WP[i][0], WP[j][0], f), lerp(WP[i][1], WP[j][1], f)];
        px.rect(MX - p[1] * S - 1, MY - p[0] * S * 0.9 - 1, 3, 3, COL.ambar);
      }
      // paso 2: el dron se conecta y viajan los trenes de doubles
      if (paso >= 2) {
        px.panel(DR.x, DR.y, DR.w, DR.h, COL.negro, COL.gris);
        px.text('JETSON DEL DRON', DR.x + DR.w / 2, DR.y + 4, COL.gris, 1, 'center');
        px.panel(DR.x + 6, LINK_Y - 7, DR.w - 12, 15, COL.panel, COL.gris);
        px.text('STREAM CLIENT', DR.x + DR.w / 2, LINK_Y - 3, COL.tinta, 1, 'center');
        const kc = paso === 2 ? ease.out(st / 0.8) : 1;           // el cliente lanza el "gancho" hacia el servidor
        const xh = lerp(LX1, LX0, kc);
        px.line(xh, LINK_Y, LX1, LINK_Y, COL.gris);
        if (kc < 1) px.rect(xh - 1, LINK_Y - 1, 3, 3, COL.tinta);
        else {
          px.rect(LX0, LINK_Y - 6, 1, 13, COL.gris);
          const kt = t === 0 ? 0.55 : (t * 0.6) % 1;
          tren(px, LX0 + 2, LX1 - 2, LINK_Y - 4, 16, COL.amarillo, kt);
          tren(px, LX1 - 2, LX0 + 2, LINK_Y + 2, 1, COL.teal, kt);
          px.text('16 DOUBLES A 1 KHZ', 208, 62, COL.amarillo, 1, 'center');
          px.text('STREAM :18001', 208, 72, COL.tinta, 1, 'center');
          px.text('ECO: 1 DOUBLE', 208, 93, COL.teal, 1, 'center');
          px.text('LOOPBACK 4 MS', 208, 103, COL.gris, 1, 'center');
        }
      }
      // paso 3: el video va por su propio canal (nuestro)
      if (paso >= 3) {
        const k = ease.out(st / 0.6);
        px.panel(DR.x + 6, 54, DR.w - 12, 15, COL.verdeO, COL.verde);
        px.text('STREAMER QDF1', DR.x + DR.w / 2, 58, COL.tinta, 1, 'center');
        px.panel(PY.x, PY.y, PY.w, PY.h, COL.negro, COL.verde);
        px.text('ESTACION PYTHON', PY.x + PY.w / 2, PY.y + 6, COL.verde, 1, 'center');
        const ruta = [[DR.x + 6, DR.y + DR.h], [DR.x + 6, 133], [PY.x + PY.w, 133]];
        px.poly(ruta, COL.verde);
        if (k >= 1 || t === 0) for (let i = 0; i < 3; i++) foto(px, ...px.along(ruta, t === 0 ? 0.25 + i * 0.3 : ((t * 0.35 + i / 3) % 1)));
        px.text('VIDEO :18800', DR.x + 14, 114, COL.verde); px.text('TCP (NUEVO)', DR.x + 14, 124, COL.verde);
        if (k > 0.5) px.label('AQUI NO VA VIDEO', 208, 114, COL.rojo, COL.negro, 'center');
      }
    },
  });
})();
