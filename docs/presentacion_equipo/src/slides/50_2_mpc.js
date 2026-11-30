// 50 Control (2/3): el MPC en una idea, el QP con FISTA (y la leccion del volteo) y los observadores.
(() => {
  const SEC = 'Control';

  function droneTilt(px, cx, cy, ang, t, color = COL.teal, o = {}) {
    const c = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * c + w * s, cy + u * s - w * c];
    for (let u = -4; u <= 4; u += 0.5) for (let w = -2.5; w <= 0; w += 0.5) { const p = P(u, w); px.dot(p[0], p[1], color); }
    const a = P(-9, 0), b = P(9, 0); px.line(a[0], a[1], b[0], b[1], COL.gris);
    const f = Math.floor(t * 18) % 2;
    for (const sd of [-1, 1]) {
      const bw = f ? 3.5 : 2;
      const h0 = P(sd * 7, 0), h1 = P(sd * 7, 1.5); px.line(h0[0], h0[1], h1[0], h1[1], COL.gris);
      const q0 = P(sd * 7 - bw, 2), q1 = P(sd * 7 + bw, 2); px.line(q0[0], q0[1], q1[0], q1[1], COL.tinta);
      const l0 = P(sd * 5, -2.5), l1 = P(sd * 5, -5); px.line(l0[0], l0[1], l1[0], l1[1], COL.grisO);
    }
    if (o.thrust) { const p0 = P(0, 4), p1 = P(0, 4 + o.thrust); px.arrow(p0[0], p0[1], p1[0], p1[1], o.thrustC || COL.amarillo); }
  }
  function ghostDrone(px, cx, cy, c) { // contorno punteado: lo que el modelo predice
    px.line(cx - 9, cy, cx + 9, cy, c, 1); px.line(cx - 4, cy + 3, cx + 4, cy + 3, c, 1);
    px.line(cx - 4, cy, cx - 4, cy + 3, c, 1); px.line(cx + 4, cy, cx + 4, cy + 3, c, 1);
    px.line(cx - 10, cy - 2, cx - 4, cy - 2, c, 1); px.line(cx + 4, cy - 2, cx + 10, cy - 2, c, 1);
  }
  function ghostTilt(px, cx, cy, ang, c) {
    const co = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * co + w * s, cy + u * s - w * co];
    const a = P(-12, 0), b = P(12, 0); px.line(a[0], a[1], b[0], b[1], c, 2);
  }
  function flag(px, x, y, c = COL.amarillo) {
    px.rect(x, y - 14, 1, 14, COL.gris);
    px.rect(x + 1, y - 14, 6, 1, c); px.rect(x + 1, y - 13, 5, 1, c); px.rect(x + 1, y - 12, 3, 1, c); px.rect(x + 1, y - 11, 1, 1, c);
  }

  // ------------------------------------------------------------ 4. MPC en una idea
  // esquema 1D ilustrativo: doble integrador, comando a acotado (la "caja"), 20 pasos de 20 ms
  const DT = 0.02, AMAX = 4, NH = 20;
  function predecir(p, v, k1, k2, lim) {
    const ps = [], as = []; let J = 0, aPrev = null;
    for (let k = 0; k < NH; k++) {
      let a = k1 * (1 - p) - k2 * v; if (lim) a = clamp(a, -AMAX, AMAX);
      p += v * DT + 0.5 * a * DT * DT; v += a * DT; ps.push(p); as.push(a);
      J += 10 * (p - 1) * (p - 1) + 0.02 * a * a + (aPrev === null ? 0 : 0.01 * (a - aPrev) * (a - aPrev)); aPrev = a;
    }
    return { ps, as, J: Math.round(J) };
  }
  const CAND = [
    { n: 'A', nom: 'SUAVE', k1: 3, k2: 3.5, lim: true, c: COL.gris },
    { n: 'B', nom: 'BRUSCA', k1: 30, k2: 10, lim: false, c: COL.rojo },
    { n: 'C', nom: 'OPTIMA', k1: 16, k2: 8, lim: true, c: COL.morado },
  ].map(o => Object.assign(o, predecir(0, 0, o.k1, o.k2, o.lim)));
  const REAL = (() => { // lazo cerrado: aplica el primero, con una perturbacion que el modelo no conoce
    const st = []; let p = 0, v = 0;
    for (let c = 0; c < 100; c++) {
      st.push([p, v]);
      const a = predecir(p, v, 16, 8, true).as[0] - 0.6;
      p += v * DT + 0.5 * a * DT * DT; v += a * DT;
    }
    return st;
  })();

  DECK.add({
    seccion: SEC,
    titulo: 'MPC en una idea: predecir, optimizar, repetir',
    layout: 'split',
    puntos: [
      'Un PID reacciona al error de <b>ahora</b>; un <b>MPC</b> (control predictivo) mira 0.4 s hacia adelante.',
      [1, '<b>Predecir</b>: con un modelo del dron simula <b>N = 20</b> pasos de 20 ms para una secuencia de comandos.'],
      [2, '<b>Optimizar</b>: elige la secuencia de menor costo (error + esfuerzo + cambios bruscos) que respete los límites.'],
      [3, '<b>Aplicar solo el primero</b> de los 20 comandos y tirar el resto.'],
      [4, '<b>Repetir</b> 50 veces por segundo desde la medición nueva: horizonte deslizante. Solo sustituye al COMMANDER.'],
    ],
    pasos: 4,
    leyendas: [
      'Esquema ilustrativo: la consigna acaba de subir a la línea amarilla',
      'Tres secuencias candidatas, cada una con su trayectoria predicha',
      'B costaría menos, pero se sale de la caja: gana C',
      'Del plan de 20 comandos solo se manda el primero (20 ms)',
      'Cámara lenta: cada ciclo vuelve a predecir desde lo medido',
    ],
    notas: '<p>Un PID reacciona al error de ahora; un MPC mira hacia adelante. Con un modelo del dron simula qué pasaría en los próximos 0.4 s (20 pasos de 20 ms) si aplicara cierta secuencia de comandos y la califica con un costo: error, esfuerzo y cambios bruscos. La gran diferencia con el PID es que los límites, como no inclinarse más de 0.25 rad o no pedir más de 30 N (cotas de diseño; el motor da hasta 43 N), están dentro del problema y no se recortan después. En el dibujo, la secuencia B costaría menos pero pide más inclinación de la permitida, así que no se puede usar. El dibujo compara tres candidatas para que se entienda; el MPC real no prueba tres, busca la mejor entre todas con un optimizador (siguiente diapositiva). Como el modelo nunca es perfecto, solo aplica el primer comando y en el siguiente ciclo vuelve a empezar con la medida real: eso es el horizonte deslizante. A bordo corre a 50 Hz en un hilo aparte, conectado al resto del modelo de 1 kHz con Rate Transitions; solo sustituye al COMMANDER, el STABILIZER es el mismo.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const X0 = 110, SP = 6, Y = p => 90 - p * 70, ZB = 122, YA = a => ZB - clamp(a, -5.5, 5.5) * 3;
      // estado actual y ciclo
      let cyc = 0;
      if (paso >= 4) { const n = Math.floor(st / 0.3); cyc = st >= 90 ? 30 : Math.min(n % 110, 95); }
      const [p0, v0] = REAL[cyc];
      const curC = predecir(p0, v0, 16, 8, true);
      // consigna (sube en el ciclo 0) y pasado medido
      const xStep = X0 - cyc * SP;
      px.line(4, Y(0), Math.max(4, xStep), Y(0), COL.amarillo, 2);
      px.line(Math.max(4, xStep), Y(0), Math.max(4, xStep), Y(1), COL.amarillo, 2);
      px.line(Math.max(4, xStep), Y(1), 252, Y(1), COL.amarillo, 2);
      px.text('CONSIGNA', 252, Y(1) + 4, COL.amarillo, 1, 'right');
      let prev = null;
      for (let j = Math.max(-20, cyc - 18); j <= cyc; j++) {
        const q = [X0 - (cyc - j) * SP, Y(j < 0 ? 0 : REAL[j][0])];
        if (q[0] >= 4) { if (prev) px.line(prev[0], prev[1], q[0], q[1], COL.teal); prev = q; }
      }
      px.line(X0, 12, X0, 96, COL.linea, 2);
      px.text('AHORA', X0 - 20, 1, COL.teal, 1, 'center');
      // horizonte
      px.line(X0 + SP, 10, X0 + NH * SP, 10, COL.gris); px.rect(X0 + SP, 8, 1, 5, COL.gris); px.rect(X0 + NH * SP, 8, 1, 5, COL.gris);
      px.text('N=20 PASOS (0.4 S)', X0 + 11 * SP, 1, COL.gris, 1, 'center');
      // panel de comandos
      px.rect(4, 102, 248, 1, COL.linea);
      px.line(X0, ZB, 252, ZB, COL.rejilla); px.line(X0, YA(AMAX), 252, YA(AMAX), COL.rojo, 2); px.line(X0, YA(-AMAX), 252, YA(-AMAX), COL.rojo, 2);
      px.text('COMANDOS', 6, 106, COL.gris); px.text('CAJA |TH|<=0.25', 6, 115, COL.rojo);
      const dots = (ps, c, from = 0) => { for (let k = from; k < NH; k++) px.rect(X0 + (k + 1) * SP - 1, Y(ps[k]) - 1, 2, 2, c); };
      const cmdLine = (as, c, nk = NH) => { for (let k = 1; k < nk; k++) px.line(X0 + k * SP, YA(as[k - 1]), X0 + (k + 1) * SP, YA(as[k]), c); };
      if (paso >= 1 && paso <= 2) {
        const show = paso === 1 ? ease.out(st / 1.2) : 1;
        CAND.forEach((o, i) => {
          const dim = paso === 2 && o.n !== 'C';
          const c = dim ? (o.n === 'B' ? COL.rojo : COL.grisO) : o.c;
          const nk = Math.round(NH * show);
          for (let k = 0; k < nk; k++) px.rect(X0 + (k + 1) * SP - 1, Y(o.ps[k]) - 1, 2, 2, c);
          if (show >= 1) px.text(o.n, X0 + NH * SP + 5, Y(o.ps[NH - 1]) - 3, c);
          cmdLine(o.as, dim && o.n !== 'B' ? COL.grisO : o.c, nk);
          px.text(paso === 2 && o.n === 'B' ? 'B J=' + o.J + ': SE SALE' : o.n + ' ' + o.nom + ' J=' + o.J, 6, 16 + i * 10, c);
          if (paso === 2 && o.n === 'B') ART.cross(px, X0 + NH * SP + 4, Y(o.ps[NH - 1]) + 6, COL.rojo);
          if (paso === 2 && o.n === 'C') ART.check(px, 92, 36);
        });
      }
      if (paso === 3) {
        dots(curC.ps, COL.grisO, 1); px.rect(X0 + SP - 2, Y(curC.ps[0]) - 2, 4, 4, COL.amarillo);
        for (let k = 0; k < NH; k++) { const h = ZB - YA(curC.as[k]); px.rect(X0 + (k + 1) * SP - 2, Math.min(ZB, ZB - h), 4, Math.abs(h) || 1, k === 0 ? COL.amarillo : COL.grisO); }
        px.text('SOLO EL PRIMERO', 6, 126, COL.amarillo); px.text('SE MANDA', 6, 135, COL.amarillo);
        px.label('C', 6, 16, COL.morado, COL.noche); px.text('ELEGIDA', 16, 16, COL.morado);
      }
      if (paso >= 4) {
        const fase = (st / 0.3) % 1;
        if (cyc > 0 && fase < 0.45) { const old = predecir(REAL[cyc - 1][0], REAL[cyc - 1][1], 16, 8, true); for (let k = 1; k < NH; k++) px.rect(X0 + k * SP - 1, Y(old.ps[k]) - 1, 2, 2, COL.grisO); }
        dots(curC.ps, COL.morado);
        for (let k = 0; k < NH; k++) { const h = ZB - YA(curC.as[k]); px.rect(X0 + (k + 1) * SP - 2, Math.min(ZB, ZB - h), 4, Math.abs(h) || 1, k === 0 ? COL.amarillo : COL.morado); }
        px.text('CICLO ' + cyc, 10, 30, COL.morado); px.text('CAMARA LENTA', 10, 40, COL.gris);
        px.text('CADA 20 MS', 6, 126, COL.amarillo); px.text('50 HZ', 6, 135, COL.amarillo);
      }
      // el dron (AHORA)
      px.circle(X0, Y(p0), 3, COL.teal, true); px.dot(X0, Y(p0), COL.tinta);
    },
  });

  // ------------------------------------------------------------ 5. QP, FISTA y la leccion del volteo
  const QP = (() => {
    const H = [[2.0, 0.9], [0.9, 1.2]], m = [0.85, 0.3], B = 0.5;
    const f = [-(H[0][0] * m[0] + H[0][1] * m[1]), -(H[1][0] * m[0] + H[1][1] * m[1])];
    const tr = H[0][0] + H[1][1], det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
    const L = 1.02 * (tr / 2 + Math.sqrt(tr * tr / 4 - det));
    const proj = u => [clamp(u[0], -B, B), clamp(u[1], -B, B)];
    let x = [-0.45, -0.4], y = x.slice(), tk = 1; const it = [{ x: x.slice(), z: x.slice() }];
    for (let k = 0; k < 40; k++) {
      const g = [H[0][0] * y[0] + H[0][1] * y[1] + f[0], H[1][0] * y[0] + H[1][1] * y[1] + f[1]];
      const z = [y[0] - g[0] / L, y[1] - g[1] / L], xn = proj(z);
      let tn = (1 + Math.sqrt(1 + 4 * tk * tk)) / 2;
      if (g[0] * (xn[0] - x[0]) + g[1] * (xn[1] - x[1]) > 0) { tn = 1; y = xn.slice(); }
      else y = [xn[0] + (tk - 1) / tn * (xn[0] - x[0]), xn[1] + (tk - 1) / tn * (xn[1] - x[1])];
      x = xn; tk = tn; it.push({ x: xn.slice(), z });
    }
    const J = (a, b) => { const d0 = a - m[0], d1 = b - m[1]; return 0.5 * (H[0][0] * d0 * d0 + 2 * H[0][1] * d0 * d1 + H[1][1] * d1 * d1); };
    return { m, B, it, J };
  })();
  let CONT = null; // pixeles de las curvas de nivel (se calculan una vez)
  const CX = 78, CY = 72, SC = 52;
  const UX = u => CX + u * SC, UY = u => CY - u * SC;
  function contornos() {
    if (CONT) return CONT;
    CONT = [];
    const lev = (x, y) => Math.floor(Math.sqrt(2 * QP.J((x - CX) / SC, (CY - y) / SC)) / 0.2);
    for (let y = 13; y < 131; y++) for (let x = 13; x < 143; x++) {
      const l = lev(x, y);
      if (l !== lev(x + 1, y) || l !== lev(x, y + 1)) CONT.push([x, y, l]);
    }
    return CONT;
  }

  const colNivel = l => (l < 2 ? COL.verde : l % 2 ? COL.tealO : COL.verdeO);
  let CONT_IMG = null; // en el navegador las curvas se pintan una sola vez en un lienzo aparte
  function dibujaContornos(px) {
    if (typeof document !== 'undefined' && document.createElement) {
      if (!CONT_IMG) {
        CONT_IMG = document.createElement('canvas'); CONT_IMG.width = px.W; CONT_IMG.height = px.H;
        const g = CONT_IMG.getContext('2d');
        for (const [x, y, l] of contornos()) { g.fillStyle = colNivel(l); g.fillRect(x, y, 1, 1); }
      }
      px.ctx.drawImage(CONT_IMG, 0, 0); return;
    }
    for (const [x, y, l] of contornos()) px.dot(x, y, colNivel(l));
  }

  DECK.add({
    seccion: SEC,
    titulo: 'Modelo, costo, cajas y FISTA en 20 ms',
    layout: 'split',
    puntos: [
      'Cada 20 ms el MPC resuelve un <b>QP</b>: un costo cuadrático (un tazón) con una caja de límites para cada comando.',
      [2, '<b>FISTA</b>: paso de gradiente con impulso; si se sale de la caja, se recorta. 40 iteraciones fijas por eje.'],
      [4, 'Lección: pesos viejos = 1.6 rad/m (3.4× el PID) sin el retardo real de ~0.10 s en el modelo → <b>volteo</b>. Nuevos: 0.30.'],
    ],
    html: '<div class="ecuacion">v′ = g·θ, θ′ = (θc − θ)/0.12 s <span class="c">x-y</span><br>J = Σ Q(x−r)² + R·u² + Rd·Δu²<br>' +
      '<span class="c">x-y: Q [1 1.5 0], R 10, Rd 40</span><br>|θ| ≤ 0.25 rad · 5 N ≤ T ≤ 30 N</div>' +
      '<div class="fuente">qd2_mpc_build.m:23-79 · HALLAZGOS_PC_LAB_23NOV.md:94-123</div>',
    pasos: 4,
    leyendas: [
      'El costo J es un tazón: su mínimo sin límites queda fuera de la caja',
      'La caja: cada comando entre su mínimo y su máximo (aquí 2 de 20)',
      'FISTA: baja con impulso; si un paso se sale, se recorta a la orilla',
      'Termina en la orilla: la restricción está activa. mpc_status = 0',
      'vuelo_031346: pitch +13°, +33°, −19°, +40°, −58° y se volteó',
    ],
    notas: '<p>El modelo es el más simple que tiene sentido físico: si el dron se inclina un ángulo θ, su empuje lo acelera g·θ; la actitud responde como un primer orden de 0.12 s, y en z es un doble integrador. Con ese modelo, el costo y las restricciones, el problema de cada ciclo es un QP: un tazón con una caja. El dibujo muestra solo 2 de los 20 comandos para poder verlo. Como las restricciones son cajas, se usa FISTA: un paso en contra del gradiente con impulso y, si el punto se sale de la caja, se recorta a la orilla. Con 40 iteraciones fijas el tiempo de cálculo es predecible, que es lo que importa en tiempo real. Los pesos son las perillas: Q castiga el error, R el esfuerzo y Rd los cambios bruscos. Con los pesos originales el MPC equivalía a 1.6 rad/m, 3.4 veces más agresivo que el PID; como el modelo no trae el retardo real de la actitud, en el primer vuelo (03:13, vuelo_031346) el dron 1 oscilaba cada vez más y se volteó. Se suavizaron a Q [1 1.5 0], R 10, Rd 40 y la inclinación máxima bajó de 0.35 a 0.25 rad: equivalen a 0.30 rad/m y en simulación aguantan más retardo que el propio PID.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      px.text('J SOBRE 2 COMANDOS', CX, 2, COL.gris, 1, 'center');
      dibujaContornos(px);
      // minimo sin restricciones
      const mx = UX(QP.m[0]), my = UY(QP.m[1]);
      px.line(mx - 3, my, mx + 3, my, COL.amarillo); px.line(mx, my - 3, mx, my + 3, COL.amarillo);
      px.label('SIN CAJA', mx, my + 7, COL.amarillo, COL.noche, 'center');
      if (paso >= 1) {
        const a = paso === 1 ? ease.out(st / 0.8) : 1, B = QP.B * SC * a;
        px.box(CX - B, CY - B, 2 * B + 1, 2 * B + 1, COL.rojo); px.box(CX - B - 1, CY - B - 1, 2 * B + 3, 2 * B + 3, COL.rojo);
        if (a >= 1) px.label('CAJA', CX - B + 13, CY + B + 4, COL.rojo, COL.noche, 'center');
      }
      let n = 0;
      if (paso === 2) n = Math.min(40, Math.floor(st / 0.15));
      if (paso >= 3) n = 40;
      if (paso >= 2) {
        let prev = null;
        for (let k = 0; k <= n; k++) { const q = [UX(QP.it[k].x[0]), UY(QP.it[k].x[1])]; if (prev) px.line(prev[0], prev[1], q[0], q[1], COL.amarillo); px.rect(q[0] - 1, q[1] - 1, 2, 2, COL.amarillo); prev = q; }
        const cur = QP.it[n];
        if (n > 0 && paso === 2) { const zx = UX(cur.z[0]), zy = UY(cur.z[1]); if (Math.abs(cur.z[0]) > QP.B || Math.abs(cur.z[1]) > QP.B) { px.line(zx, zy, prev[0], prev[1], COL.rojo, 1); px.rect(zx - 1, zy - 1, 2, 2, COL.rojo); } }
        px.rect(prev[0] - 1, prev[1] - 1, 3, 3, COL.tinta);
        if (paso >= 3) { px.circle(prev[0], prev[1], 4, COL.verde); px.label('U*', prev[0] - 6, prev[1] - 13, COL.verde, COL.noche, 'right'); }
      }
      // panel derecho: presupuesto de tiempo
      px.rect(152, 0, 1, 144, COL.linea);
      px.text('CADA 20 MS', 204, 4, COL.ambar, 1, 'center');
      for (let k = 0; k < 40; k++) { const gx = 160 + (k % 8) * 11, gy = 16 + Math.floor(k / 8) * 7; px.rect(gx, gy, 9, 5, k < n ? COL.amarillo : COL.panel); }
      px.text('ITER ' + n + '/40', 204, 53, paso >= 2 ? COL.tinta : COL.grisO, 1, 'center');
      if (paso >= 3) px.text('STATUS 0 = OK', 204, 64, COL.verde, 1, 'center');
      if (paso >= 4) {
        px.rect(153, 75, 103, 1, COL.linea);
        px.rect(153, 138, 103, 6, COL.piso);
        px.text('VIEJOS', 178, 79, COL.rojo, 1, 'center'); px.text('NUEVOS', 230, 79, COL.verde, 1, 'center');
        px.text('K=1.6', 178, 88, COL.gris, 1, 'center'); px.text('K=0.30', 230, 88, COL.gris, 1, 'center');
        const KF = [0, 13, 33, -19, 40, -58];
        const s = st / 0.45;
        let ang, y = 110, deg;
        if (s < KF.length - 1) { const i = Math.floor(s); deg = lerp(KF[i], KF[i + 1], ease.inout(s - i)); ang = deg * Math.PI / 180; }
        else { const u = clamp((s - (KF.length - 1)) / 1.5, 0, 1); ang = lerp(-58, -180, u) * Math.PI / 180; y = lerp(110, 131, u * u); deg = null; }
        droneTilt(px, 178, y, ang, t, COL.morado);
        if (deg !== null) px.text((deg > 0 ? '+' : '') + Math.round(deg) + '°', 178, 126, COL.tinta, 1, 'center');
        else { ART.cross(px, 193, 120); px.text('VOLTEO', 178, 98, COL.rojo, 1, 'center'); }
        droneTilt(px, 230, 110, 0.022 * Math.sin(t * 2), t, COL.morado);
        px.text('~1°', 230, 126, COL.tinta, 1, 'center');
      }
    },
  });

  // ------------------------------------------------------------ 6. observadores
  DECK.add({
    seccion: SEC,
    titulo: 'Observadores: lo que el modelo no sabe',
    layout: 'wide',
    puntos: [
      '<b>Observador de z</b>: compara la velocidad predicha con la medida; la diferencia es una fuerza <b>d</b> que el MPC cancela.',
      [1, '04:10, pesos suaves (binario de las 04:02): ya no oscila, pero queda <b>12 cm</b> corrido. 04:31, + observador x-y: ~13 cm.'],
      [3, 'Con el dron quieto y pitch ≈ 0, el modelo "cuadraba": el estabilizador lograba ~2° menos de lo pedido (sesgo).'],
      [4, '04:59, + <b>estimador de sesgo</b> (τ = 3 s, tope 0.1 rad; binario de las 04:46): error x-y <b>0.030 m</b> y Etapa 9a cumplida.'],
    ],
    pasos: 4,
    leyendas: [
      'Observador de z: la diferencia entre predicho y medido se vuelve d',
      '04:10, pesos suaves: ya no oscila, pero queda 0.124 m corrido',
      '04:31, + observador x-y: el error no se fue (~0.13 m)',
      'Diagnóstico: el estabilizador logra ~2° menos de lo que se le pide',
      '04:59, + estimador de sesgo: 0.030 m y Etapa 9a cumplida',
    ],
    notas: '<p>El MPC por sí solo es como un P muy bien afinado: si hay una fuerza constante que el modelo no conoce, queda error. Para quitarlo, compara la velocidad que predijo con la que midió, atribuye la diferencia a una perturbación d y la mete en la predicción; en z eso funciona con un polo doble de 6 rad/s y es la razón de que siga la altura mucho mejor que el PID. En x-y la historia fue de una madrugada, el 29-nov, con hovers de un solo dron. En el hover de las 04:10, los pesos suaves ya no oscilaban, pero el dron se quedaba 0.124 m corrido. En el de las 04:31, con un observador x-y (2 rad/s, más lento por el retardo), tampoco: en simulación quitaba el error, en el dron no. Revisando los datos se vio que el estabilizador no lograba la actitud pedida: un sesgo de unos 2°, medido contra OptiTrack. Como el dron estaba quieto y su pitch medido era ≈ 0, el observador no veía nada raro. El estimador de sesgo compara lo pedido con lo logrado (filtro de 3 s, tope 0.1 rad) y lo descuenta del comando: en el hover de las 04:59 el error bajó a 0.030 m con el binario 3ca89ed2 (compilado a las 04:46), el que vuela hoy. Es un buen ejemplo de que el modelo nunca es perfecto y hay que escuchar a los datos.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // ---- panel A: observador de z
      px.text('OBSERVADOR Z', 60, 3, COL.teal, 1, 'center');
      const ZC = 46;
      px.line(14, ZC + 1, 106, ZC + 1, COL.amarillo, 2); px.text('CONSIGNA', 60, 14, COL.amarillo, 1, 'center');
      const s0 = paso === 0 ? st : 99;
      const baja = s0 < 1.2 ? ease.out(s0 / 1.2) : s0 < 2 ? 1 : 1 - ease.inout((s0 - 2) / 1.2);
      const yr = ZC + 12 * baja;
      if (s0 < 3.2) { ghostDrone(px, 54, ZC, COL.gris); px.text('PREDICHO', 68, ZC - 9, COL.gris); }
      px.arrow(20, 22, 20, 36, COL.grisO); px.text('?', 24, 24, COL.grisO);
      droneTilt(px, 54, yr, 0, t, COL.morado, { thrust: s0 > 2 ? 10 : 0, thrustC: COL.morado });
      if (s0 < 3.2) px.text('MEDIDO', 68, yr + 4, COL.morado);
      if (s0 > 1.2) { px.arrow(34, ZC - 4, 34, ZC + 12, COL.amarillo); px.label('D', 28, ZC + 2, COL.amarillo, COL.noche, 'right'); }
      px.text('V PREDICHA', 60, 86, COL.gris, 1, 'center');
      px.text('- V MEDIDA', 60, 96, COL.gris, 1, 'center');
      px.text('= D', 60, 106, COL.amarillo, 1, 'center');
      px.text('POLO 6 RAD/S', 60, 122, COL.grisO, 1, 'center');

      // ---- panel B: hover x-y
      px.rect(121, 0, 1, 144, COL.linea);
      const onB = paso >= 1;
      px.text('HOVER X-Y (DRON 1)', 192, 3, onB ? COL.teal : COL.grisO, 1, 'center');
      const XF = 236, Ky = 320;
      let err = 0.124;
      if (paso >= 2) err = 0.13;
      if (paso >= 4) err = lerp(0.13, 0.030, ease.inout(st / 2.5));
      const xd = XF - err * Ky;
      if (onB) {
        px.line(XF, 50, XF, 80, COL.amarillo, 2); flag(px, XF, 50);
        const ang = paso === 4 ? 0.12 * Math.sin(Math.PI * clamp(st / 2.5, 0, 1)) : 0;
        if (paso === 3) { ghostTilt(px, xd, 56, 0.2, COL.amarillo); px.text('PIDE ~2°, LOGRA ~0°', 192, 28, COL.amarillo, 1, 'center'); }
        droneTilt(px, xd, 56, ang, t, COL.morado);
        px.line(xd, 84, XF, 84, COL.amarillo); px.rect(xd, 82, 1, 5, COL.amarillo); px.rect(XF, 82, 1, 5, COL.amarillo);
        const lab = paso >= 4 && st > 2.5 ? '0.030 M' : paso >= 2 ? '~0.13 M' : '0.124 M';
        px.label(lab, (xd + XF) / 2, 90, COL.amarillo, COL.noche, 'center');
        px.label('PESOS SUAVES', 128, 106, COL.morado, COL.noche);
        if (paso >= 2) px.label('+ OBS X-Y', 128, 118, COL.morado, COL.noche);
        if (paso >= 4) px.label('+ SESGO', 128, 130, COL.verde, COL.noche);
        if (paso === 2 || paso === 3) px.text('EL OBS. VE D~0', 192, 15, COL.rojo, 1, 'center');
      }

      // ---- panel C: barras del error x-y medio
      px.rect(265, 0, 1, 144, COL.linea);
      px.text('ERROR X-Y MEDIO', 325, 3, onB ? COL.teal : COL.grisO, 1, 'center');
      const BARS = [
        { v: 0.124, s: '0.124', h: '04:10', b: '49C17', q: 'PESOS', c: COL.morado, p: 1 },
        { v: 0.13, s: '~0.13', h: '04:31', b: '8A426', q: 'OBS', c: COL.morado, p: 2 },
        { v: 0.030, s: '0.030', h: '04:59', b: '3CA89', q: 'SESGO', c: COL.verde, p: 4 },
      ];
      px.line(270, 110, 382, 110, COL.gris);
      BARS.forEach((B, i) => {
        const cx = 291 + i * 34;
        if (paso < B.p) { px.text(B.h, cx, 114, COL.linea, 1, 'center'); return; }
        const g = paso === B.p ? ease.out(st / 0.8) : 1, h = Math.round(B.v * 538 * g);
        px.rect(cx - 11, 110 - h, 22, h, B.c);
        px.text(B.s, cx, 110 - h - 10, COL.tinta, 1, 'center');
        px.text(B.h, cx, 114, COL.gris, 1, 'center'); px.text(B.b, cx, 124, COL.grisO, 1, 'center'); px.text(B.q, cx, 134, B.c, 1, 'center');
      });
      if (paso >= 4 && st > 1) { px.label('ETAPA 9A', 359, 64, COL.verde, COL.noche, 'center'); ART.check(px, 355, 75); }
    },
  });
})();
