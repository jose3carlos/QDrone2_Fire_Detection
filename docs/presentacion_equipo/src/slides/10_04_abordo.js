// 10 Origen · 04 Original a bordo: el dron en rayos X, 5 subsistemas y la consigna que baja hasta las helices
(() => {
  const BX = 46, BW = 136;            // cuerpo (rayos X)
  const CXX = BX + BW / 2;            // 114 (centro del cuerpo)
  const VX = 147;                     // carril de la bolita (entre el nombre y el numero de cada caja)
  const CAJAS = [                      // de arriba (antena) hacia abajo (motores); bloques por conteo recursivo
    { n: 'COMMUNICATION', b: 36, sal: ['CONSIGNA'], c: COL.amarillo },
    { n: 'HORIZON/ESTIM.', b: 182, sal: ['POS + VEL'], c: COL.teal },
    { n: 'COMMANDER', b: 445, sal: ['ANGULOS', '+ EMPUJE'], c: COL.ambar },
    { n: 'STABILIZER', b: 73, sal: ['TORQUES'], c: COL.naranja },
    { n: 'QDRONE2 DAQ', b: 368, sal: [], c: COL.verde },
  ];
  const cajaY = i => 16 + i * 20, CH = 16;
  const MOT_Y = 112, ML = 16, MR = 212;

  // recorrido de la bolita: entra por la antena y baja caja por caja
  const RUTA = [[250, 2], [VX, 2], [VX, 14]].concat(CAJAS.map((c, i) => [VX, cajaY(i) + CH / 2]));
  // cuanto del recorrido se ve en cada paso (indice del ultimo punto)
  const HASTA = [0, 3, 5, 6, 7];

  DECK.add({
    seccion: 'Origen',
    titulo: 'Original a bordo: el dron en rayos X',
    layout: 'split',
    puntos: [
      'Corre en la <b>Jetson</b> del QDrone 2 a <b>1 kHz</b>: <b>1 124 bloques</b> en total, 1 104 dentro de sus 5 subsistemas.',
      [1, '<b>Communication</b> (Stream Client) recibe de la PC la consigna (x, y, z, yaw deseados) y la pose medida.'],
      [2, '<b>HORIZON/ESTIMATION</b> estima posición y velocidad; <b>COMMANDER</b> (PID + FSM) pide ángulos y empuje.'],
      [3, '<b>STABILIZER</b> convierte los ángulos en torques y vigila la seguridad (FLIGHT SAFETY).'],
      [4, '<b>DAQ</b> manda el duty a los 4 motores y lee IMU y batería. El dron no sabe de misiones: solo sigue consignas.'],
    ],
    pasos: 4,
    leyendas: [
      'Paso 0: QD2_DroneStack_PID: 1 124 bloques (1 104 en 5 subsistemas)',
      'Paso 1: la consigna llega de la PC por el Stream Client',
      'Paso 2: se estima el estado y el PID pide ángulos y empuje',
      'Paso 3: el estabilizador convierte ángulos en torques',
      'Paso 4: el DAQ reparte el duty a los motores; se repite cada 1 ms',
    ],
    notas: '<p>Este es el cerebro que vive dentro del dron: el modelo QD2_DroneStack_PID_2021a, compilado para la Jetson. Corre a 1 kHz, o sea mil veces por segundo, y tiene 1 124 bloques en total: 1 104 dentro de sus cinco subsistemas y 20 sueltos en la raíz (demux, constantes, terminadores).</p>' +
      '<p>Sigamos la bolita, que es la consigna. Entra por Communication, el Stream Client que recibe de la PC la posición deseada y la pose que midió OptiTrack. HORIZON/ESTIMATION junta esa pose con la IMU y estima posición y velocidad. COMMANDER es un PID de posición más la máquina de estados de seguridad: si estoy atrás del objetivo, pide inclinar el dron y cierto empuje.</p>' +
      '<p>STABILIZER convierte esos ángulos en torques y vigila que nada salga mal. El DAQ reparte el duty a los cuatro motores y lee la IMU y la batería. Ojo: el dron no sabe nada de misiones, solo obedece una posición deseada que le llega por red. Por eso pudimos reutilizarlo tal cual en el modo PID.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.grid(0, 0, 256, 144, 12, 'rgba(38,47,82,0.35)');
      px.text('1124 BLOQ. (1104 EN 5)', 2, 2, COL.gris);
      px.text('1 KHZ', 188, 2, COL.gris);
      // cuerpo en rayos X
      px.rect(BX, 12, BW, 108, 'rgba(58,209,197,0.06)'); px.box(BX, 12, BW, 108, COL.tealO);
      px.rect(VX, 4, 1, 8, COL.gris); px.dot(VX, 3, Math.floor(t * 3) % 2 ? COL.rojo : COL.amarillo);
      // brazos, motores y helices
      const vel = paso >= 4 ? [26, 12] : [18, 18];
      [[ML, BX], [MR, BX + BW]].forEach(([mx, bx], i) => {
        px.rect(Math.min(mx, bx), MOT_Y, Math.abs(bx - mx), 2, COL.gris);
        px.rect(mx - 3, MOT_Y - 3, 7, 6, COL.grisO); px.box(mx - 3, MOT_Y - 3, 7, 6, COL.gris);
        const f = Math.floor(t * vel[i]) % 2, w = f ? 15 : 7;
        px.rect(mx - Math.floor(w / 2), MOT_Y - 6, w, 1, COL.tinta); px.rect(mx, MOT_Y - 5, 1, 2, COL.gris);
        px.rect(mx - 1, MOT_Y + 3, 1, 6, COL.grisO);
      });
      // cajas de los subsistemas
      CAJAS.forEach((c, i) => {
        const y = cajaY(i), activa = [[], [0], [1, 2], [3], [4]][paso].includes(i);
        px.panel(BX + 6, y, BW - 12, CH, activa ? COL.rejilla : COL.panel, c.c);
        if (activa) px.box(BX + 5, y - 1, BW - 10, CH + 2, c.c);
        px.text(c.n, BX + 10, y + 5, COL.tinta);
        px.text(String(c.b), BX + BW - 10, y + 5, COL.amarillo, 1, 'right');
        if (i < CAJAS.length - 1) px.rect(VX, y + CH, 1, 4, COL.linea);
      });
      // etiquetas de salida de cada caja (lo que lleva la bolita al salir)
      const nivel = [0, 1, 3, 4, 5][paso];   // cuantas cajas ya tienen salida visible
      CAJAS.forEach((c, i) => {
        if (i >= nivel || !c.sal.length) return;
        if (i >= [0, 0, 1, 3, 4][paso] && st < 1.2) return;   // la salida nueva aparece cuando llega la bolita
        const y = cajaY(i) + CH / 2;
        px.line(BX + BW, y, BX + BW + 4, y, c.c);
        c.sal.forEach((s, j) => px.text(s, BX + BW + 6, y - 3 - (c.sal.length - 1) * 4 + j * 9, c.c));
      });
      if (paso >= 1) { px.line(252, 2, 252, 10, COL.amarillo, 2); px.text('PC', 248, 12, COL.amarillo, 1, 'right'); }
      // bolita
      if (paso >= 1) {
        let pts, s, col;
        if (paso < 4) {
          const hasta = HASTA[paso], desde = HASTA[paso - 1];
          pts = RUTA.slice(0, hasta + 1);
          const L = (n) => { let d = 0; for (let i = 1; i <= n; i++) d += Math.hypot(RUTA[i][0] - RUTA[i - 1][0], RUTA[i][1] - RUTA[i - 1][1]); return d; };
          const k = ease.inout(st / 1.4);
          s = lerp(L(desde) / L(hasta), 1, k);
          const p = px.along(pts, s); col = CAJAS[[0, 0, 2, 3][paso]].c;
          px.circle(p[0], p[1], 2, col, true); px.dot(p[0] - 1, p[1] - 1, COL.tinta);
        } else {
          // ciclo completo: antena -> cajas -> motores (se repite; en la realidad cada 1 ms)
          const ciclo = (t * 0.45) % 1, full = RUTA.concat([[VX, MOT_Y + 1]]);
          const p = t === 0 ? [VX, MOT_Y + 1] : px.along(full, Math.min(1, ciclo * 1.15));
          let ci = 0; for (let i = 0; i < CAJAS.length; i++) if (p[1] >= cajaY(i)) ci = i;
          col = p[1] < 14 ? COL.amarillo : CAJAS[ci].c;
          if (p[1] >= MOT_Y - 2) { // se reparte a los motores
            const k = t === 0 ? 1 : clamp((ciclo * 1.15 - 1) / 0.15 + 0.5, 0, 1);
            px.circle(lerp(VX, ML + 6, k), MOT_Y + 1, 1, COL.verde, true); px.circle(lerp(VX, MR - 6, k), MOT_Y + 1, 1, COL.verde, true);
          } else { px.circle(p[0], p[1], 2, col, true); px.dot(p[0] - 1, p[1] - 1, COL.tinta); }
          px.text('DUTY % A LOS 4 MOTORES', CXX, 123, COL.verde, 1, 'center');
          px.text('SE REPITE 1000 VECES/S', CXX, 134, COL.gris, 1, 'center');
        }
      }
    },
  });
})();
