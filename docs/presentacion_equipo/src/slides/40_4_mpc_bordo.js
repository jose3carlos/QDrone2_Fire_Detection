// 40 Modos · 4) MPC a bordo: despegar en PID Backup y cambiar a MPC en HOVER_READY (construir_dron_y_sim.m:542-572)
(() => {
  const PISO = 136, SZ = 36;                 // vista lateral: 36 px por metro
  const XD = 40;                             // x del dron
  const CELDA = i => 72 + (i - 1) * 20;      // celdas de la FSM a bordo (1..9)

  function caja(px, x, y, w, txt, c, on) {
    px.rect(x, y, w, 13, on ? COL.negro : COL.noche);
    px.box(x, y, w, 13, on ? c : COL.linea);
    px.text(txt, x + w / 2, y + 3, on ? c : COL.grisO, 1, 'center');
  }
  // dron de lado que puede girar (para el volteo); (cx, cy) = centro del cuerpo
  function droneRot(px, cx, cy, ang, t, color) {
    const c = Math.cos(ang), s = Math.sin(ang);
    const P = (u, v) => [cx + u * c - v * s, cy + u * s + v * c];
    for (let u = -9; u <= 9; u++) { const [x, y] = P(u, 0); px.dot(x, y, COL.gris); }
    for (let u = -4; u <= 4; u++) for (let v = -1; v <= 1; v++) { const [x, y] = P(u, v); px.dot(x, y, color); }
    const lw = Math.floor(t * 18) % 2 ? 3 : 2;
    for (const u0 of [-7, 7]) for (let du = -lw; du <= lw; du++) { const [x, y] = P(u0 + du, -2); px.dot(x, y, COL.tinta); }
    for (const u0 of [-6, 6]) for (let v = 2; v <= 4; v++) { const [x, y] = P(u0, v); px.dot(x, y, COL.grisO); }
  }
  const yDe = z => PISO - 5 - z * SZ;        // centro del cuerpo para una altura z (patas en el piso con z = 0)

  // estado de la animación según el paso
  function estado(paso, st) {
    const e = { fsm: 5, z: 0.9, ang: 0, mpc: false, lineas: 0, hover: false, volteado: false };
    if (paso === 0) return e;
    if (paso === 1) {                        // vuelo_031346: MPC desde el despegue
      e.mpc = true;
      e.fsm = st < 0.6 ? 1 : st < 1.2 ? 2 : st < 1.8 ? 3 : 4;
      if (st < 1.8) { e.z = 0; }
      else if (st < 2.4) { const a = (st - 1.8) / 0.6; e.z = 0.14 * a; e.ang = (33 * Math.PI / 180) * a; }
      else if (st < 3.8) { const a = (st - 2.4) / 1.4; e.z = lerp(0.14, 0.9, a); e.ang = lerp(33, 58, a) * Math.PI / 180 * Math.cos((st - 2.4) * Math.PI / 0.4); }
      else if (st < 4.8) { const a = (st - 3.8) / 1.0; e.z = lerp(0.9, 0.0, a * a); e.ang = lerp(-58 * Math.PI / 180, Math.PI, a); }
      else { e.z = 0; e.ang = Math.PI; e.volteado = true; }
      e.lineas = st < 1.8 ? 1 : st < 2.4 ? 2 : st < 4.8 ? 3 : 5;
      return e;
    }
    if (paso === 2) {                        // la regla: PID para despegar, MPC en HOVER_READY
      e.fsm = st < 0.4 ? 1 : st < 0.8 ? 2 : st < 1.2 ? 3 : st < 3.0 ? 4 : 5;
      e.z = st < 1.2 ? 0 : lerp(0, 0.9, ease.out((st - 1.2) / 2.2));
      e.hover = st > 3.4;
      e.mpc = st > 4.2;
      e.lineas = st < 1.2 ? 1 : st < 3.4 ? 1 : st < 4.2 ? 2 : 4;
      return e;
    }
    e.mpc = true; e.hover = true; e.lineas = 4;
    return e;
  }

  DECK.add({
    seccion: 'Modos',
    titulo: 'MPC a bordo: despega en PID, cambia en el aire',
    layout: 'split',
    puntos: [
      'A bordo corren <b>los dos</b>: el PID (1 kHz) y el MPC (50 Hz). Un switch (<code>u2 &gt; 0.5</code>) elige cuál llega al estabilizador.',
      'El MPC solo puede mandar en la <b>FSM 4-6</b> del dron (TAKEOFF_HEIGHT, FLIGHT, AUTOLAND).',
      [1, 'En <code>vuelo_031346</code> (pesos viejos: 3.4× más agresivo que el PID; ya se reajustaron) entró a FSM 4 casi en el piso, pidió 33° de pitch, osciló y se volteó.'],
      [2, 'Regla: despegar en <b>PID Backup</b> y pasar MPC Mode a MPC en <b>HOVER_READY</b> (índice 23 = 1, mpc_status 0).'],
      [3, 'El cambio es <b>duro</b>: no hay transición suave (bumpless); el MPC solo reinicia sus observadores.'],
    ],
    pasos: 3,
    leyendas: [
      'dos leyes en paralelo; el switch decide cuál manda (aquí: PID)',
      'vuelo_031346: MPC viejo desde el piso en FSM 4 -> oscila y se voltea',
      'despega con PID; en HOVER_READY el operador pasa a MPC',
      'el comando cambia de golpe: no hay transición suave (esquema)',
    ],
    notas: '<p>En el binario MPC las dos leyes de control corren en paralelo: el PID del Equipo2 a 1 kHz y el MPC a 50 Hz. Un Switch de Simulink con el criterio u2 &gt; 0.5 decide cuál de los dos comandos llega al estabilizador. El MPC manda solo si se cumplen tres cosas: la tierra mandó mpc_mode = 1 en el índice 23, la FSM del dron está entre 4 y 6, y el solver dio un resultado válido; si no, pasa el PID.</p><p>En el primer vuelo con MPC, el vuelo_031346 de las 03:13, el switch estaba en MPC desde el despegue y el binario traía los pesos viejos del MPC: en posición era unas 3.4 veces más agresivo que el PID, demasiada ganancia para el retardo real de actitud. Además, la FSM 4, TAKEOFF_HEIGHT, empieza con el dron casi apoyado: entró a FSM 4 con z = 0.14 m, pidió 33° de pitch todavía en el piso, entró en una oscilación que crecía cada ~0.4 s y el dron 1 se volteó. Después se reajustaron los pesos (el MPC actual es mucho más suave), pero la regla de no encenderlo en el piso se quedó. Hubo otro volteo, el vuelo_051253, pero no hay registro de qué controlador volaba, así que ese sigue sin explicar.</p><p>Por eso la regla es despegar en PID Backup y, ya con los dos drones en HOVER_READY, pasar el switch a MPC; en el vuelo_060324 los dos pasaron a mpc_status 0 a los 1.4 s de HOVER_READY.</p><p>El cambio es duro: de un ciclo a otro se pasa del comando del PID al del MPC. Al activarse, el MPC reinicia sus observadores porque lo que estimó en sombra no vio el empuje real, pero su primer comando no se iguala al último del PID. La gráfica de la derecha es un esquema, no datos medidos.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const e = estado(paso, st);
      // ---- diagrama de bloques a bordo
      caja(px, 2, 18, 52, 'CONSIGNA', COL.amarillo, true);
      caja(px, 66, 4, 60, 'PID 1 KHZ', COL.gris, true);
      caja(px, 66, 31, 60, e.mpc ? 'MPC 50 HZ' : 'MPC ZZ', COL.morado, true);
      px.arrow(54, 22, 65, 11, COL.amarillo); px.arrow(54, 27, 65, 37, COL.amarillo);
      px.line(126, 10, 136, 10, COL.gris); px.line(126, 37, 136, 37, COL.morado);
      px.rect(136, 9, 3, 3, COL.gris); px.rect(136, 36, 3, 3, COL.morado);
      // la cuchilla del switch: se anima en el paso 2 cuando pasa a MPC
      let k = e.mpc ? 1 : 0;
      if (paso === 2 && st > 4.2) k = ease.out((st - 4.2) / 0.3);
      const yb = lerp(10, 37, k);
      const cSw = paso === 1 ? COL.rojo : e.mpc ? COL.morado : COL.gris;
      px.line(152, 24, 139, yb, cSw); px.line(152, 23, 139, yb - 1, cSw);
      px.circle(152, 24, 1, COL.tinta, true);
      px.text('U2 > 0.5', 144, 45, COL.grisO, 1, 'center');
      px.arrow(153, 24, 160, 24, COL.tinta);
      caja(px, 161, 18, 64, 'STABILIZER', COL.teal, true);
      px.arrow(225, 24, 233, 24, COL.tinta);
      const f = Math.floor(t * 14) % 2;
      if (f) { px.rect(236, 23, 13, 1, COL.tinta); px.rect(242, 17, 1, 13, COL.tinta); } else { px.line(237, 18, 247, 29, COL.tinta); px.line(237, 29, 247, 18, COL.tinta); }
      if (paso === 2 && st > 4.2 && st < 5.0) px.box(130, 2, 30, 48, COL.amarillo);

      // ---- FSM a bordo
      px.text('FSM', 2, 58, COL.gris); px.text('A BORDO', 2, 67, COL.grisO);
      for (let i = 1; i <= 9; i++) {
        const x = CELDA(i), act = i === e.fsm, zona = i >= 4 && i <= 6;
        px.rect(x, 55, 18, 13, act ? (paso === 1 && i === 4 ? COL.rojo : COL.ambar) : zona ? 'rgba(199,125,255,0.18)' : COL.fondo);
        px.box(x, 55, 18, 13, zona ? COL.morado : COL.linea);
        px.text(String(i), x + 9, 58, act ? COL.negro : COL.gris, 1, 'center');
      }
      px.line(CELDA(4), 70, CELDA(6) + 17, 70, COL.morado);
      px.text('AQUI PUEDE MANDAR EL MPC', (CELDA(4) + CELDA(6) + 17) / 2, 73, COL.morado, 1, 'center');

      // ---- vista lateral
      px.rect(0, PISO, 256, 8, COL.piso); px.grid(0, PISO, 256, 8, 16, COL.rejilla);
      const bob = e.z > 0.5 && !e.volteado && paso !== 1 ? Math.sin(t * 2) * 0.6 : 0;
      if (e.volteado) droneRot(px, XD, PISO - 3, Math.PI, 0, COL.teal);
      else droneRot(px, XD, yDe(e.z) + bob, e.ang, t, COL.teal);
      const chipTxt = paso === 1 ? 'MPC' : e.mpc ? 'MPC' : 'PID';
      if (!e.volteado) px.label(chipTxt, XD, yDe(e.z) + bob - 14, e.mpc ? COL.morado : COL.gris, COL.negro, 'center');
      if (e.volteado) { ART.cross(px, XD + 14, PISO - 16, COL.rojo); px.label('ALERTA 9', XD, PISO - 28, COL.rojo, COL.negro, 'center'); }
      if (paso === 1 && e.fsm === 4 && st < 2.4) px.label('Z = 0.14 M', XD, 100, COL.rojo, COL.negro, 'center');

      // ---- panel de la derecha
      const X = 100, Y = 86;
      px.panel(X, Y - 4, 154, 54, COL.fondo, COL.linea);
      const out = (i, s, c) => px.text(s, X + 4, Y + 1 + i * 10, c);
      if (paso === 0) {
        out(0, 'SWITCH: PID BACKUP', COL.gris);
        out(1, 'MPC_STATUS 4 = SOMBRA', COL.grisO);
        out(2, 'LOS DOS CALCULAN,', COL.tinta);
        out(3, 'SOLO UNO SE APLICA', COL.tinta);
      } else if (paso === 1) {
        const L = [['VUELO_031346: MPC VIEJO', COL.amarillo], ['FSM 4 CON Z = 0.14 M', COL.tinta], ['PITCH 33° EN EL PISO', COL.rojo],
          ['OSCILA Y SE VOLTEA', COL.rojo], ['(051253: SIN EXPLICAR)', COL.grisO]];
        L.slice(0, e.lineas).forEach(([s, c], i) => out(i, s, c));
      } else if (paso === 2) {
        const L = [['1 DESPEGA EN PID BACKUP', COL.gris], ['2 TIERRA: HOVER_READY', COL.amarillo], ['3 OPERADOR: MPC MODE=MPC', COL.morado], ['4 IDX 23=1: MPC_STATUS 0', COL.morado]];
        L.slice(0, e.lineas).forEach(([s, c], i) => out(i, s, c));
      } else {
        // esquema del comando en el cambio (no son datos)
        px.text('COMANDO (ESQUEMA)', X + 4, Y + 1, COL.gris);
        const gx = X + 6, gw = 142, y0 = Y + 30, y1 = Y + 18, xs = gx + 62;
        px.line(gx, Y + 44, gx + gw, Y + 44, COL.linea);
        const prog = ease.lin(st / 2.0);
        const xe = gx + gw * prog;
        for (let x = gx; x <= Math.min(xe, xs); x++) px.dot(x, y0 + Math.round(Math.sin(x * 0.5) * 0.6), COL.gris);
        if (xe > xs) {
          px.line(xs, y0, xs, y1, COL.rojo);
          for (let x = xs; x <= xe; x++) px.dot(x, y1 + Math.round(4 * Math.exp(-(x - xs) / 14) * Math.sin((x - xs) * 0.35)), COL.morado);
          px.line(xs, Y + 12, xs, Y + 44, COL.amarillo, 2);
          px.text('SALTO', xs + 4, y0 - 2, COL.rojo);
          px.text('PID', gx + 2, y0 + 4, COL.gris); px.text('MPC', xs + 40, y1 + 7, COL.morado);
        }
      }
      if (e.hover && paso === 2) px.label('HOVER_READY', XD, 120, COL.amarillo, COL.negro, 'center');
    },
  });
})();
