// 50 Control (1/3): la cascada a bordo, la ley PIV del Equipo2 y por que queda error en x-y / el despegue.
(() => {
  const SEC = 'Control';

  // dron de lado que se inclina de verdad: ang > 0 = nariz abajo hacia la derecha (acelera hacia +x)
  function droneTilt(px, cx, cy, ang, t, color = COL.teal, o = {}) {
    const c = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * c + w * s, cy + u * s - w * c];
    for (let u = -4; u <= 4; u += 0.5) for (let w = -2.5; w <= 0; w += 0.5) { const p = P(u, w); px.dot(p[0], p[1], color); }
    const a = P(-9, 0), b = P(9, 0); px.line(a[0], a[1], b[0], b[1], COL.gris);
    const f = Math.floor(t * 18) % 2;
    for (const sd of [-1, 1]) {
      const k = sd < 0 ? (o.pL || 1) : (o.pR || 1);
      const bw = (f ? 3.5 : 2) * k;
      const h0 = P(sd * 7, 0), h1 = P(sd * 7, 1.5); px.line(h0[0], h0[1], h1[0], h1[1], COL.gris);
      const q0 = P(sd * 7 - bw, 2), q1 = P(sd * 7 + bw, 2); px.line(q0[0], q0[1], q1[0], q1[1], COL.tinta);
      const l0 = P(sd * 5, -2.5), l1 = P(sd * 5, -5); px.line(l0[0], l0[1], l1[0], l1[1], COL.grisO);
    }
    if (o.thrust) { const p0 = P(0, 4), p1 = P(0, 4 + o.thrust); px.arrow(p0[0], p0[1], p1[0], p1[1], o.thrustC || COL.amarillo); }
  }
  // contorno punteado de un dron inclinado (lo "pedido")
  function ghostTilt(px, cx, cy, ang, c) {
    const co = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * co + w * s, cy + u * s - w * co];
    const a = P(-12, 0), b = P(12, 0); px.line(a[0], a[1], b[0], b[1], c, 2);
    const d0 = P(0, 2), d1 = P(0, 14); px.line(d0[0], d0[1], d1[0], d1[1], c, 2);
  }
  function flag(px, x, y, c = COL.amarillo) {
    px.rect(x, y - 14, 1, 14, COL.gris);
    px.rect(x + 1, y - 14, 6, 1, c); px.rect(x + 1, y - 13, 5, 1, c); px.rect(x + 1, y - 12, 3, 1, c); px.rect(x + 1, y - 11, 1, 1, c);
  }
  function ruler(px, x0, x1, y, lab, c = COL.amarillo) {
    px.line(x0, y, x1, y, c); px.rect(x0, y - 2, 1, 5, c); px.rect(x1, y - 2, 1, 5, c);
    if (lab) px.label(lab, (x0 + x1) / 2, y + 4, c, COL.noche, 'center');
  }
  function tank(px, x, y, w, h, frac, c) {
    px.rect(x, y, w, h, COL.negro); px.box(x, y, w, h, COL.gris);
    const fh = Math.round((h - 2) * clamp(frac, 0, 1));
    px.rect(x + 1, y + h - 1 - fh, w - 2, fh, c);
    if (fh > 1) px.rect(x + 1, y + h - 1 - fh, w - 2, 1, COL.tinta);
  }

  // ------------------------------------------------------------ 1. cascada
  DECK.add({
    seccion: SEC,
    titulo: 'La cascada a bordo: de posición a motores',
    layout: 'split',
    puntos: [
      'Todo corre <b>a bordo</b>, a <b>1 kHz</b>: tierra solo manda la pose de OptiTrack, la consigna y los triggers.',
      [1, '<b>Posición</b>: la consigna se suaviza (límites de velocidad y aceleración) y se le resta la pose: el error <b>e</b>.'],
      [2, '<b>COMMANDER</b> (PIV del Equipo2): convierte <b>e</b> en empuje, roll, pitch y tasa de yaw. No toca motores.'],
      [3, '<b>STABILIZER</b>: compara el ángulo pedido con el de la IMU → tasa de giro → torques.'],
      [4, '<b>Motores</b>: una matriz reparte empuje y torques entre los 4. El MPC solo sustituye al COMMANDER.'],
    ],
    pasos: 4,
    leyendas: [
      'Cascada: cada lazo le da la referencia al siguiente, que es más rápido',
      'La consigna quedó 10 cm adelante del dron: e = 10 cm en x',
      'P: 0.471 rad/m × 0.10 m = 0.047 rad ≈ 2.7° de pitch',
      'El STABILIZER genera el torque que inclina al dron',
      'Motores de atrás más rápidos: el empuje inclinado lo lleva a +x',
    ],
    notas: '<p>El control del QDrone 2 es una cascada: cada lazo le da la referencia al siguiente, que es más rápido. Todo corre a bordo a 1 kHz (paso fijo de 1 ms); la PC de tierra solo manda la pose de OptiTrack, la consigna y los triggers. Primero se suaviza la consigna y se le resta la pose medida: ese es el error. El COMMANDER no mueve motores: con 10 cm de error en x, la P pide 0.471 × 0.10 = 0.047 rad, unos 2.7° de pitch, y en z pide el empuje de equilibrio más una corrección. El STABILIZER compara ese ángulo con el que mide la IMU, calcula una tasa de giro y luego un torque. Al final una matriz reparte empuje y torques entre los 4 motores. Esta estructura viene del código base del curso (basado en el ejemplo de Quanser); en la versión MPC solo se sustituye el bloque COMMANDER. En el dibujo el ángulo está exagerado: 2.7° no se verían.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const B = [
        { n: 'POSICION', s: 'CONSIGNA - POSE', c: COL.azul },
        { n: 'COMMANDER (PIV)', s: 'EMPUJE + ANGULOS', c: COL.verde },
        { n: 'STABILIZER', s: 'ANGULO>TASA>TORQUE', c: COL.teal },
        { n: 'MOTORES', s: 'MATRIZ > ESC', c: COL.ambar },
      ];
      const BY = [4, 40, 76, 112], BX = 4, BW = 116, BH = 22;
      const OUT = ['E = 10 CM', 'PITCH 2.7°', 'TORQUE DE PITCH'];
      const llego = k => paso > k || (paso === k && st > 0.7);
      B.forEach((b, i) => {
        const on = llego(i + 1);
        px.panel(BX, BY[i], BW, BH, on ? COL.panel : COL.fondo, on ? (paso === i + 1 ? COL.amarillo : b.c) : COL.linea);
        px.text(b.n, BX + 4, BY[i] + 4, on ? b.c : COL.grisO);
        px.text(b.s, BX + 4, BY[i] + 13, on ? COL.gris : COL.grisO);
        if (i < 3) {
          px.arrow(12, BY[i] + BH, 12, BY[i + 1] - 1, on ? b.c : COL.linea);
          if (on) px.label(OUT[i], 22, BY[i] + BH + 4, b.c, COL.noche);
        }
      });
      // paquete que baja por la cascada
      if (paso >= 1 && paso <= 4 && st < 0.9) {
        const y0 = paso === 1 ? -4 : BY[paso - 2] + BH, y1 = BY[paso - 1] + 11;
        ART.packet(px, 12, lerp(y0, y1, ease.out(st / 0.7)));
      }
      if (paso === 4 && st > 1) for (let j = 0; j < 3; j++) { const yy = BY[j] + BH + 2 + ((t * 30 + j * 4) % 10); ART.packet(px, 12, yy, COL.amarillo); }

      // lado derecho: el dron
      px.rect(124, 0, 1, 144, COL.linea);
      px.text('1 KHZ = CADA 1 MS', 130, 4, Math.floor(t * 4) % 2 ? COL.amarillo : COL.ambar);
      px.rect(125, 130, 131, 14, COL.piso);
      const XC = 212;
      px.line(XC, 44, XC, 129, COL.amarillo, 2); flag(px, XC, 44);
      px.text('CONSIGNA', XC, 20, COL.amarillo, 1, 'center');
      let x = 166, ang = 0, pL = 1, pR = 1;
      if (paso === 3) ang = 0.25 * ease.out(st / 0.6);
      if (paso >= 4) {
        const u = clamp(st / 2.6, 0, 1);
        x = lerp(166, XC, ease.inout(u));
        ang = u < 0.4 ? 0.25 : u < 0.7 ? lerp(0.25, -0.15, (u - 0.4) / 0.3) : lerp(-0.15, 0, (u - 0.7) / 0.3);
      }
      if (paso >= 3) { pL = 1 + ang * 2.4; pR = 1 - ang * 2.4; }
      if (paso >= 1 && paso < 4) ruler(px, 166, XC, 100, '10 CM');
      if (paso >= 2 && paso < 4) { ghostTilt(px, 166, 66, 0.25, COL.amarillo); px.label('PIDE 2.7°', 168, 40, COL.amarillo, COL.noche, 'center'); }
      if (paso === 3) { // flecha curva del torque
        for (let a = 0.2; a < 0.85; a += 0.04) px.dot(166 + 16 * Math.cos(Math.PI * a), 66 + 16 * Math.sin(Math.PI * a), COL.teal);
        px.arrow(166 + 16 * Math.cos(Math.PI * 0.3), 66 + 16 * Math.sin(Math.PI * 0.3), 166 + 16 * Math.cos(Math.PI * 0.2), 66 + 16 * Math.sin(Math.PI * 0.2), COL.teal);
        px.label('TORQUE', 166, 86, COL.teal, COL.noche, 'center');
      }
      droneTilt(px, x, 66, ang, t, COL.teal, { pL, pR, thrust: paso >= 4 ? 12 : 0 });
      if (paso >= 4 && st > 2.7) ART.check(px, XC + 8, 58);
      // barras de los 4 motores dentro del bloque MOTORES
      if (llego(4)) {
        const d = clamp(ang * 24, -5, 5);
        [d, d, -d, -d].forEach((dd, i) => { const h = Math.round(9 + dd); px.rect(92 + i * 6, BY[3] + 19 - h, 4, h, i < 2 ? COL.ambar : COL.naranja); });
      }
      px.text('(ANGULO EXAGERADO)', 190, 134, COL.grisO, 1, 'center');
    },
  });

  // ------------------------------------------------------------ 2. ley PIV
  // simulacion ilustrativa del eje x: doble integrador + actitud de 1er orden (0.12 s), ganancias reales
  const SIM = (() => {
    function run(Kp, Ki, Kd, dOnE) {
      const dt = 0.001; let x = 0, v = 0, th = 0, I = 0, ep = null; const xs = [], us = [];
      for (let k = 0; k <= 6000; k++) {
        const tt = k * dt, r = tt >= 0.5 ? 0.3 : 0, e = r - x;
        I = clamp(I + Ki * e * dt, -0.195, 0.195);
        const D = dOnE ? (ep === null ? 0 : Kd * (e - ep) / dt) : -Kd * v; ep = e;
        const u = clamp(Kp * e + I + D, -Math.PI / 4, Math.PI / 4);
        if (k % 20 === 0) { xs.push([tt, x]); us.push([tt, u * 180 / Math.PI]); }
        th += (u - th) / 0.12 * dt; v += 9.81 * th * dt; x += v * dt;
      }
      return { xs, us };
    }
    return { P: run(0.471, 0, 0, false), PIV: run(0.471, 0.01, 0.628, false), DE: run(0.471, 0.01, 0.628, true) };
  })();

  DECK.add({
    seccion: SEC,
    titulo: 'La ley PIV del Equipo2 (D sobre la velocidad)',
    layout: 'split',
    puntos: [
      [1, '<b>Solo P</b> (gris): nada frena al dron; con el retraso de la actitud oscila cada vez más.'],
      [2, '<b>+ D sobre la velocidad medida</b> (verde): frena antes de llegar. La I (Ki 0.01) casi no se nota.'],
      [3, 'La D usa <b>v</b>, no de/dt: un salto de consigna no da un golpe de 45° al comando (rojo).'],
    ],
    html: '<div class="ecuacion">u = Kp·e + ∫Ki·e dt − Kd·v<br><span class="c">v = velocidad medida, no de/dt</span></div>' +
      '<table class="tabla" style="margin-top:6px"><tr><th></th><th>x</th><th>y</th><th>z</th><th>yaw</th></tr>' +
      '<tr><td>Kp</td><td class="num">0.471</td><td class="num">0.471</td><td class="num">31.5</td><td class="num">7.5</td></tr>' +
      '<tr><td>Ki</td><td class="num">0.01</td><td class="num">0.01</td><td class="num">6</td><td class="num">0</td></tr>' +
      '<tr><td>Kd</td><td class="num">0.628</td><td class="num">0.628</td><td class="num">28</td><td class="num">0.4</td></tr>' +
      '</table>' +
      '<div class="fuente">x→pitch (rad/m), y→−roll, z→empuje (N/m), yaw→tasa · qd2_params.m:143-148</div>',
    pasos: 3,
    leyendas: [
      'Simulación ilustrativa, eje x: escalón de 0.30 m con ganancias reales',
      'Solo P: nada frena al dron y, con el retraso de actitud, oscila más',
      'PIV completo: llega a la consigna sin pasarse en unos 4 s',
      'Pitch pedido: con D sobre el error habría un golpe de 45° (saturado)',
    ],
    notas: '<p>Cada eje tiene su propio controlador. P e I actúan sobre el error; la D actúa sobre la velocidad medida, por eso se le dice PIV y no PID de libro. La gráfica es una simulación ilustrativa (no es un vuelo): un doble integrador en x, con la actitud como primer orden de 0.12 s y las ganancias reales del eje x, ante un escalón de 30 cm sin el suavizado de la consigna. Solo con P, el dron acelera hacia la consigna pero nadie lo frena, y con el retraso de la actitud la oscilación crece. Al agregar la D sobre la velocidad, frena antes de llegar y se asienta en unos 4 s. Como la D no deriva el error, un salto de consigna no produce un golpe: con D sobre el error el comando saltaría hasta la saturación de 45°. En z la salida es fuerza: 31.5 N por metro de error, sumados al empuje de equilibrio de 14.754 N; la integral está limitada (en z, a 11.25 N) para no acumular de más.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const prog = clamp(st / 3, 0, 1);
      const b1 = { x: 30, y: 12, w: 220, h: 68 }, b2 = { x: 30, y: 96, w: 220, h: 34 };
      const s1 = [{ pts: [[0, 0], [0.5, 0], [0.5, 0.3], [6, 0.3]], color: COL.amarillo, dash: 2 }];
      if (paso > 1) s1.push({ pts: SIM.P.xs, color: COL.gris });
      if (paso > 2) s1.push({ pts: SIM.PIV.xs, color: COL.verde });
      const A = ART.plot(px, b1, [0, 6], [-0.4, 0.8], s1, { yticks: [0, 0.3, 0.6], yfmt: v => v.toFixed(1), ylabel: 'POSICION X (M)' });
      const s2 = paso > 3 ? [{ pts: SIM.DE.us, color: COL.rojo }, { pts: SIM.PIV.us, color: COL.verde }] : [];
      const B = ART.plot(px, b2, [0, 6], [-15, 50], s2, { yticks: [0, 45], xticks: [0, 1, 2, 3, 4, 5, 6], xfmt: v => v + 'S', ylabel: 'PITCH PEDIDO (°)' });
      // curva nueva de este paso, dibujandose
      const curva = (box, M, pts, c, yr) => {
        const xmax = 6 * prog; let prev = null, last = null;
        for (const p of pts) { if (p[0] > xmax) break; const q = [M.X(p[0]), M.Y(clamp(p[1], yr[0], yr[1]))]; if (prev) px.line(prev[0], prev[1], q[0], q[1], c); prev = q; last = q; }
        if (last && prog < 1) px.rect(last[0] - 1, last[1] - 1, 3, 3, COL.tinta);
      };
      if (paso === 1) curva(b1, A, SIM.P.xs, COL.gris, [-0.4, 0.8]);
      if (paso === 2) curva(b1, A, SIM.PIV.xs, COL.verde, [-0.4, 0.8]);
      if (paso === 3) { curva(b2, B, SIM.DE.us, COL.rojo, [-15, 50]); curva(b2, B, SIM.PIV.us, COL.verde, [-15, 50]); }
      px.label('SIMULACION', b1.x + b1.w - 4, b1.y + b1.h - 11, COL.grisO, COL.noche, 'right');
      px.label('CONSIGNA', A.X(5.2), A.Y(0.3) - 11, COL.amarillo, COL.noche, 'center');
      if (paso >= 1 && (paso > 1 || prog > 0.4)) px.label('SOLO P', A.X(2.75), A.Y(0.72) - 2, COL.gris, COL.noche, 'center');
      if (paso >= 2 && (paso > 2 || prog > 0.7)) px.label('PIV', A.X(4.6), A.Y(0.16), COL.verde, COL.noche, 'center');
      if (paso >= 3 && prog > 0.15) {
        px.label('D SOBRE E: 45°', B.X(0.5) + 6, B.Y(45), COL.rojo, COL.noche);
        if (prog > 0.4) px.label('D SOBRE V', B.X(2.6), B.Y(14), COL.verde, COL.noche);
      }
    },
  });

  // ------------------------------------------------------------ 3. error x-y y despegue
  DECK.add({
    seccion: SEC,
    titulo: 'Error en x-y y el despegue: dos integrales',
    layout: 'split',
    puntos: [
      'Un sesgo de ~2° entre la actitud pedida y la lograda lo paga la P con error: 0.035 rad ÷ 0.471 rad/m ≈ <b>7 cm</b>.',
      [1, 'Ki x-y = 0.01: la I tarda Kp/Ki ≈ <b>47 s</b> (en z, 5.25 s). En x-y casi no existe: quedan <b>5-17 cm</b>.'],
      [2, 'FSM 3: el empuje sube en rampa al trim en ~6 s (duró 5.7 s). Ya se despega y, a ~2-3°, se desliza <b>10-50 cm</b> a −x.'],
      [3, 'FSM 4 (TAKEOFF_HEIGHT): la integral se reinicia con el dron <b>ya en el aire</b>, a 9-14 cm del piso.'],
      [4, '<b>Cajas negras</b>: la I no causa el deslizamiento. <b>Hipótesis</b>: la I de z, cargada al subir, da el sobrepaso de ~16 cm.'],
    ],
    pasos: 4,
    leyendas: [
      'Sesgo de ~2°: la P necesita ~7 cm de error para compensarlo (cálculo)',
      'Tanques = integrales: en x-y gotea (Ki 0.01), en z corre (Ki 6)',
      'FSM 3: con la rampa de trim se despega y, a ~2-3°, se desliza hacia −x',
      'FSM 4: reset de la I ya en el aire (z ≈ 0.1 m); la I se carga al subir',
      'Hipótesis: la I cargada en la subida lo hace entrar ~16 cm alto',
    ],
    notas: '<p>Un controlador solo P necesita error para producir acción. En los hovers se midió un sesgo de unos 2° entre la actitud que se pide y la que se logra (contra OptiTrack); para pedir esos 2° extra, la P necesita 0.035 / 0.471 ≈ 7 cm de error. La integral existe para quitar ese error, pero con Ki = 0.01 su tiempo característico (Kp/Ki) es de unos 47 s, mucho más de lo que el dron pasa en cada waypoint; en z es de 5.25 s. Ojo: 47 s y 7 cm son estimaciones de primer orden, no medidas; lo medido es 5-17 cm en el borde de la envolvente. El despegue lo hace la máquina de estados del Equipo2: en FSM 3 sube el empuje en rampa (en los vuelos duró 5.7 s) y en FSM 4 se reinicia el integrador (verificado en el .slx original). El informe proponía que la integral de z se carga con el dron en el piso y que eso lo desliza. Las cajas negras lo descartan: el deslizamiento ocurre en FSM 3, cuando el dron se despega con la rampa de trim sin control de posición (los comandos de actitud valen 0 hasta FSM 4) y con ~2-3° de inclinación; ahí se va 10-50 cm hacia −x. Al entrar a FSM 4 ya va a 0.09-0.14 m de altura. Lo que es plausible, pero no está medido, es que la I de z se cargue durante la subida en FSM 4 (más de 1 m de error) y explique por qué el explorador entra a MISSION unos 16 cm arriba de su consigna.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // ---- panel izquierdo: x-y en hover
      px.text('X-Y EN HOVER', 63, 3, COL.teal, 1, 'center');
      px.text('PIDE 2°, LOGRA ~0°', 63, 14, COL.amarillo, 1, 'center');
      const XC = 80;
      flag(px, XC, 52);
      ghostTilt(px, 44, 38, 0.2, COL.amarillo);
      droneTilt(px, 44, 38, 0, t, COL.teal);
      ruler(px, 44, XC, 53, '~7 CM');
      // tanques de las integrales
      px.text('KP/KI = TIEMPO DE I', 63, 68, paso >= 1 ? COL.gris : COL.grisO, 1, 'center');
      const ts = paso === 1 ? Math.min(st, 10) : paso > 1 ? 10 : 0;
      const fx = 1 - Math.exp(-ts / 47.1), fz = 1 - Math.exp(-ts / 5.25);
      tank(px, 18, 82, 24, 34, fx, COL.teal); tank(px, 84, 82, 24, 34, fz, COL.verde);
      if (paso === 1 && st < 10) {
        if (Math.floor(t * 0.7) % 3 === 0) px.rect(29, 76 + ((t * 30) % 6), 2, 2, COL.teal);       // gota rara
        for (let i = 0; i < 3; i++) px.rect(95, 74 + ((t * 40 + i * 3) % 8), 2, 2, COL.verde);   // chorro
      }
      px.text('I X-Y', 30, 119, COL.teal, 1, 'center'); px.text('I Z', 96, 119, COL.verde, 1, 'center');
      px.text('~47 S', 30, 129, COL.gris, 1, 'center'); px.text('5.25 S', 96, 129, COL.gris, 1, 'center');
      if (paso >= 1) px.label('T=' + ts.toFixed(0) + ' S', 63, 96, COL.tinta, COL.panel, 'center');

      // ---- panel derecho: despegue
      px.rect(127, 0, 1, 144, COL.linea);
      const on = paso >= 2;
      px.text('DESPEGUE (A BORDO)', 192, 3, on ? COL.teal : COL.grisO, 1, 'center');
      px.rect(128, 126, 128, 18, COL.piso);
      const fsm = paso <= 2 ? 3 : paso === 3 ? 4 : 5;
      px.panel(132, 13, 34, 13, COL.negro, on ? COL.ambar : COL.linea);
      px.text('FSM ' + fsm, 149, 16, on ? COL.ambar : COL.grisO, 1, 'center');
      // rampa de trim
      const fTrim = paso === 2 ? ease.lin(st / 3) : paso > 2 ? 1 : 0;
      px.box(132, 32, 52, 6, on ? COL.gris : COL.linea); px.rect(133, 33, Math.round(50 * fTrim), 4, COL.ambar);
      px.text('TRIM ' + (14.75 * fTrim).toFixed(2) + ' N', 132, 41, on ? COL.gris : COL.grisO);
      // I de z: se reinicia en FSM 4 (ya en el aire) y se carga en la subida
      if (paso >= 3) {
        const fI = paso === 3 ? ease.out(st / 2.5) : lerp(1, 0.35, ease.out(st / 3));
        tank(px, 134, 58, 14, 44, fI, COL.verde);
        px.text('I Z', 141, 105, COL.verde, 1, 'center');
        px.text('TOPE 11.25N', 152, 60, COL.gris);
        px.text('RESET FSM 4', 152, 70, COL.ambar);
        px.text('SE CARGA', 152, 80, COL.verde);
        px.text('AL SUBIR', 152, 90, COL.verde);
        if (paso >= 4) px.text('(HIPOTESIS)', 152, 100, COL.grisO);
      }
      // consigna de altura y el dron
      px.line(214, 50, 254, 50, COL.amarillo, 2); px.text('CONSIGNA', 254, 37, COL.amarillo, 1, 'right');
      let x = 248, y = 119, ang = 0;
      // FSM 3: con la rampa de trim se despega (~10 cm) y, inclinado, se desliza hacia -x
      const sDes = paso === 2 ? clamp((fTrim - 0.45) / 0.55, 0, 1) : paso > 2 ? 1 : 0;
      if (paso === 2) {
        x = lerp(248, 236, ease.out(sDes)); y = lerp(119, 112, clamp((fTrim - 0.8) / 0.2, 0, 1)); ang = sDes > 0 ? -0.12 : 0;
        if (sDes > 0 && sDes < 1) for (let i = 0; i < 7; i++) px.dot(238 + i * 3 + Math.round(Math.sin(t * 5 + i)), 124 - (i % 3), COL.cafeC);
        if (fTrim > 0.8) px.label('Z~0.1 M', 222, 108, COL.gris, COL.noche, 'right');
      }
      if (sDes > 0.05) { px.arrow(250, 131, 230, 131, COL.rojo); px.text('-X 10-50 CM', 254, 136, COL.rojo, 1, 'right'); }
      if (paso === 3) { const u = clamp(st / 2.5, 0, 1); x = 236; y = lerp(112, 64, ease.inout(u)); ang = lerp(-0.12, 0, u); }
      if (paso >= 4) {
        const u = clamp(st / 2.5, 0, 1); x = 236;
        y = u < 0.5 ? lerp(64, 34, ease.out(u / 0.5)) : lerp(34, 48, ease.inout((u - 0.5) / 0.5));
        if (u > 0.4) px.label('+16 CM', 236, 23, COL.rojo, COL.noche, 'center');
      }
      droneTilt(px, x, y, ang, t, COL.teal, { thrust: paso === 3 || (paso >= 4 && st < 1.25) ? 10 : 0, thrustC: COL.rojo });
    },
  });
})();
