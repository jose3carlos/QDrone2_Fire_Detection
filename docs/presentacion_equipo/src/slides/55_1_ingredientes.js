// 55 MPC a fondo (2/6): capitulo II del seminario, ingredientes: mapa de un paso, mapa de N pasos con la
// matriz de seleccion Pi y la funcion de costo, con los modelos y pesos de qd2_mpc_build.m.
(() => {
  const SEC = 'MPC a fondo';
  const TAU = 0.12, G = 9.81;

  function droneT(px, cx, cy, ang, t, color) {
    const c = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * c + w * s, cy + u * s - w * c];
    for (let u = -4; u <= 4; u += 0.5) for (let w = -2.5; w <= 0; w += 0.5) { const p = P(u, w); px.dot(p[0], p[1], color); }
    const a = P(-9, 0), b = P(9, 0); px.line(a[0], a[1], b[0], b[1], COL.gris);
    const f = Math.floor(t * 18) % 2;
    for (const sd of [-1, 1]) { const bw = f ? 3.5 : 2; const q0 = P(sd * 7 - bw, 2), q1 = P(sd * 7 + bw, 2); px.line(q0[0], q0[1], q1[0], q1[1], COL.tinta); }
    return P;
  }

  // ------------------------------------------------------------ II.1 mapa de un paso
  DECK.add({
    seccion: SEC,
    titulo: 'II · Mapa de un paso: x(k+1) = f(x(k), u(k))',
    layout: 'split',
    puntos: [
      'Seminario: la predicción usa el <b>modelo dinámico</b> discreto f: ℝ<sup>n</sup>×ℝ<sup>n<sub>u</sub></sup> → ℝ<sup>n</sup>.',
      [1, '<b>Horizontal</b> (x e y iguales, marco del yaw): x = [p v θ]<sup>T</sup>, u = θ<sub>c</sub>.'],
      [2, 'ṗ = v,  v̇ = g·θ,  θ̇ = (θ<sub>c</sub> − θ)/τ, con <b>τ = 0.12 s</b> identificado en vuelo.'],
      [3, '<b>Vertical</b>: x = [z − z<sub>r</sub>, v<sub>z</sub>]<sup>T</sup>, u = ΔT + m·d (empuje "neto"): z̈ = u/m.'],
      [4, 'Linealizado en hover, un eje a la vez: tres QP pequeños, no uno grande no lineal.'],
    ],
    html: '<div class="sem"><div class="eq t">A<sub>c</sub> = <span class="mat" style="grid-template-columns:repeat(3,auto)"><span>0</span><span>1</span><span>0</span><span>0</span><span>0</span><span>g</span><span>0</span><span>0</span><span>−1/τ</span></span>  B<sub>c</sub> = <span class="mat"><span>0</span><span>0</span><span>1/τ</span></span></div></div>',
    pasos: 4,
    leyendas: [
      'f: con el estado de ahora y la acción aplicada en [k, k+1] se obtiene el estado siguiente',
      'Si el dron se inclina θ, el empuje tiene una componente horizontal',
      'Esa componente acelera g·θ; la actitud sigue al comando con τ = 0.12 s',
      'En z: el empuje neto acelera; la perturbación d ya va dentro de u',
      'Un modelo simple, pero físico: tres QP chicos',
    ],
    notas: '<p>El seminario define el mapa de un paso: con el estado actual y la acción aplicada durante el periodo de muestreo, se obtiene el estado en el siguiente instante. El dron real es no lineal, pero alrededor del hover se comporta casi como un modelo lineal por eje. En x y y: la posición cambia con la velocidad, la velocidad cambia con g por el ángulo (si se inclina, parte del empuje empuja de lado) y el ángulo sigue al comando con un retraso de primer orden de 0.12 s, identificado con datos de vuelo. Ese tercer estado es importante: el MPC no manda el ángulo, manda lo que pide al estabilizador, y sabe que el ángulo tarda en llegar. En z usamos un doble integrador cuya entrada es el empuje "neto": el empuje extra sobre el de hover más m·d, donde d es la perturbación estimada. Ese truco lo explotamos en el capítulo de restricciones.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 0) {
        px.text('X(K)', 40, 64, COL.teal, 2, 'center'); px.arrow(70, 70, 110, 70, COL.gris); px.text('U(K)', 90, 52, COL.amarillo, 1, 'center');
        px.panel(112, 58, 34, 24, COL.panel, COL.morado); px.text('F', 129, 66, COL.morado, 2, 'center');
        px.arrow(148, 70, 184, 70, COL.gris); px.text('X(K+1)', 216, 64, COL.teal, 2, 'center');
        px.text('[K, K+1] = 20 MS', 128, 100, COL.gris, 1, 'center');
        return;
      }
      if (paso <= 2) {
        const thc = 0.25 * (Math.sin(t * 0.9) > 0 ? 1 : -1);
        const dt = (st % 3);
        const th = thc * (1 - Math.exp(-dt / TAU * 0.25));
        const P = droneT(px, 80, 74, th, t, COL.teal);
        const p0 = P(0, 2), p1 = P(0, 26); px.arrow(p0[0], p0[1], p1[0], p1[1], COL.amarillo); px.text('T', p1[0] + 4, p1[1], COL.amarillo);
        px.arrow(80, 80, 80, 108, COL.gris); px.text('MG', 84, 104, COL.gris);
        if (paso >= 2) { px.arrow(80, 60, 80 + th * 120, 60, COL.rojo); px.text('G*TH', 80 + th * 60, 48, COL.rojo, 1, 'center'); }
        // grafica del primer orden
        const box = { x: 150, y: 20, w: 100, h: 70 };
        const pts = [], ptc = [];
        for (let k = 0; k <= 60; k++) { const tt = k * 0.01; ptc.push([tt, 0.25]); pts.push([tt, 0.25 * (1 - Math.exp(-tt / TAU))]); }
        ART.plot(px, box, [0, 0.6], [0, 0.3], [{ pts: ptc, color: COL.amarillo, dash: 2 }, { pts, color: COL.teal }], { prog: clamp(st / 2, 0, 1), xticks: [0, 0.12, 0.6], xfmt: v => v === 0.12 ? 'TAU' : String(v), yticks: [0.25], xlabel: 'S' });
        px.text('TH_C', 246, 24, COL.amarillo, 1, 'right'); px.text('TH', 246, 60, COL.teal, 1, 'right');
        return;
      }
      // vertical
      const z = 70 + 8 * Math.sin(t * 1.3);
      droneT(px, 80, z, 0, t, COL.teal);
      px.arrow(80, z - 4, 80, z - 30, COL.amarillo); px.text('U = DT + M*D', 92, z - 30, COL.amarillo);
      px.arrow(64, 20, 64, z - 8, COL.azul); px.text('D', 56, 30, COL.azul);
      px.text('Z" = U / M', 180, 50, COL.teal, 1, 'center');
      px.text('2 ESTADOS', 180, 66, COL.gris, 1, 'center');
      if (paso >= 4) { ['X', 'Y', 'Z'].forEach((a, i) => { px.panel(150 + i * 26, 90, 22, 18, COL.panel, COL.morado); px.text(a, 161 + i * 26, 96, COL.morado, 1, 'center'); }); px.text('3 QP', 189, 114, COL.morado, 1, 'center'); }
    },
  });

  // ------------------------------------------------------------ II.2 mapa de N pasos y Pi
  DECK.add({
    seccion: SEC,
    titulo: 'II · Mapa de N pasos y la matriz de selección Π',
    layout: 'split',
    puntos: [
      'En vez de mirar un paso, se calcula la secuencia de <b>N = 20</b> acciones: ũ(k) = [u(k) … u(k+19)]<sup>T</sup> ∈ ℝ<sup>N·n<sub>u</sub></sup> = ℝ<sup>20</sup>.',
      [1, 'Aplicando f 20 veces: x̃(k|ũ) := X(x(k), ũ, τ = 0.02 s, N = 20) = [x(k+1) … x(k+20)]<sup>T</sup> ∈ ℝ<sup>60</sup> (horizontal) o ℝ<sup>40</sup> (z).'],
      [2, 'Π<sub>γ</sub><sup>(α,β)</sup> ∈ ℝ<sup>α×(β·α)</sup> saca el bloque γ: x(k+i) = Π<sub>i</sub><sup>(3,20)</sup>·x̃(k) y u(k+i−1) = Π<sub>i</sub><sup>(1,20)</sup>·ũ(k).'],
      [3, 'El ejercicio del seminario con nuestros números: lo que se manda al dron es <b>Π<sub>1</sub><sup>(1,20)</sup>·ũ</b> = [1 0 … 0]·ũ = u(k).'],
    ],
    pasos: 3,
    leyendas: [
      'ũ: 20 bloques de n_u = 1 (un ángulo por paso)',
      'x̃: 20 bloques de n = 3 (p, v, θ), 60 números',
      'Π_i^(3,20) = [0 … 0  I_3  0 … 0] toma el bloque i',
      'Π_1^(1,20) toma el primer comando: el único que se aplica',
    ],
    notas: '<p>Es el mismo dibujo de las columnas del seminario. ũ es la decisión: 20 ángulos (uno por cada 20 ms) para x, otros 20 para y y 20 empujes para z. Con el mapa de un paso aplicado 20 veces obtenemos la trayectoria predicha x̃, que en horizontal son 20 bloques de 3 estados: 60 números. La matriz de selección Π es solo una forma compacta de escribir "dame el bloque i": tiene una identidad en la posición i y ceros en lo demás. Su tamaño es α por β·α: para el estado, 3 por 60; para la acción, 1 por 20. El ejercicio con huecos del seminario, con nuestros números: el horizonte es N = 20 y el bloque que sí se manda al dron es el primero, Π sub 1 por ũ. En el código no se construyen las Π explícitamente: se indexa el arreglo (Ux(1)), que es exactamente lo mismo.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const N = 20, hb = 6, y0 = 10;
      // u tilde
      const ux = 40;
      px.text('U~', ux + 4, 2, COL.amarillo, 1, 'center');
      for (let k = 0; k < N; k++) { px.rect(ux, y0 + k * hb, 9, hb - 1, k === 0 && paso >= 3 ? COL.amarillo : COL.panel); px.box(ux, y0 + k * hb, 9, hb - 1, COL.linea); }
      px.text('R20', ux - 6, y0 + 56, COL.gris, 1, 'right'); px.text('N=20', ux - 6, y0 + 66, COL.gris, 1, 'right');
      // x tilde
      const xx = 150;
      if (paso >= 1) {
        px.text('X~', xx + 12, 2, COL.teal, 1, 'center');
        const n = paso === 1 ? Math.min(N, Math.floor(st / 0.08)) : N;
        for (let k = 0; k < n; k++) for (let j = 0; j < 3; j++) { px.rect(xx + j * 8, y0 + k * hb, 7, hb - 1, COL.tealO); }
        px.text('R60', xx + 30, y0 + 56, COL.gris);
        px.text('P V TH', xx + 12, y0 + N * hb + 2, COL.gris, 1, 'center');
        px.arrow(ux + 14, 70, xx - 6, 70, COL.gris, 2); px.text('X(X(K),U~,0.02,20)', 95, 60, COL.gris, 1, 'center');
      }
      if (paso >= 2) {
        const i = Math.floor(st / 0.5) % N;
        const ii = paso === 2 ? i : 0;
        px.box(xx - 2, y0 + ii * hb - 1, 28, hb + 1, COL.amarillo);
        px.arrow(xx + 28, y0 + ii * hb + 2, xx + 50, y0 + ii * hb + 2, COL.amarillo);
        px.text('PI ' + (ii + 1), xx + 54, y0 + ii * hb - 1, COL.amarillo);
        px.text('X(K+' + (ii + 1) + ')', xx + 54, y0 + ii * hb + 8, COL.teal);
        // la Pi en pixeles
        px.text('PI_' + (ii + 1) + '^(3,20)', 82, 110, COL.amarillo, 1, 'center');
        for (let k = 0; k < N; k++) px.rect(30 + k * 5, 122, 4, 4, k === ii ? COL.amarillo : COL.panel);
        px.text('3X60', 140, 122, COL.gris);
      }
      if (paso >= 3) { px.arrow(ux - 2, y0 + 2, ux - 20, y0 + 2, COL.amarillo); px.text('U(K)', 2, y0 - 1, COL.amarillo); px.text('AL DRON', 2, y0 + 9, COL.amarillo); }
    },
  });

  // ------------------------------------------------------------ II.3 funcion de costo
  // dos trayectorias con el mismo estado final (figura del seminario)
  const TR1 = [], TR2 = [];
  for (let i = 0; i <= 20; i++) { const s = i / 20; TR1.push([s, 0.9 * Math.exp(-3 * s) * Math.cos(2.4 * s) + 0.55 * Math.exp(-((s - 0.15) ** 2) / 0.01) * 0.6]); TR2.push([s, Math.exp(-9 * s)]); }

  DECK.add({
    seccion: SEC,
    titulo: 'II · La función de costo J',
    layout: 'split',
    puntos: [
      'Dos secuencias ũ<sup>(1)</sup>, ũ<sup>(2)</sup> dan dos trayectorias. ¿Cuál elegir? Se le asigna <b>un número</b> a cada una y gana la menor.',
      [1, 'Si solo cuenta el estado final, las dos cuestan lo mismo: por eso J suma <b>todo el horizonte</b>.'],
      [2, 'Nuestro costo, en la forma del seminario (C<sub>r</sub> = I, referencia en todo el estado):'],
      [3, 'Pesos reales: x-y Q = diag(1, 1.5, 0), R = 10, R<sub>d</sub> = 40; z Q = diag(60, 10), R = 0.05, R<sub>d</sub> = 0.2.'],
    ],
    html: '<div class="sem"><div class="eq" data-paso="2" style="font-size:15px">J(ũ|x(k)) = <span class="sm"><small>N−1</small><span class="s">Σ</span><small>i=1</small></span>‖x(k+i)−r‖²<sub>Q</sub> + ‖x(k+N)−r‖²<sub class="hm">P</sub><br>   + <span class="sm"><small>N</small><span class="s">Σ</span><small>i=1</small></span><i>R</i>·u(k+i−1)² + <span class="hl"><i>R<sub>d</sub></i>·(Δu)²</span></div></div>',
    pasos: 3,
    leyendas: [
      'Dos secuencias candidatas desde el mismo x(k)',
      'Con solo el estado final cuestan igual: la azul se aleja antes de volver',
      'Costo de etapa + costo terminal P + esfuerzo + cambios bruscos',
      'Q castiga error, R esfuerzo, R_d cambios; P viene de Riccati',
    ],
    notas: '<p>Es la pregunta del seminario: dadas dos secuencias, ¿cuál elijo? Tengo que decidir qué es importante y convertirlo en un número. Si solo me importa el estado final, la trayectoria azul, que se va lejos y regresa, cuesta lo mismo que la roja, que va directo; por eso el costo suma el error en todo el horizonte. Nuestro costo tiene la forma del seminario con tres diferencias. Primera, el último paso no se pesa con Q sino con P, la solución de la ecuación de Riccati discreta: así, sin restricciones activas, el horizonte de 0.4 s se comporta como uno infinito (equivale a un LQR), que es la forma estándar de dar estabilidad. Segunda, agregamos R_d por el cambio entre comandos consecutivos, que suaviza y fue clave para no excitar el retardo de actitud. Tercera, trabajamos en desviación respecto a la referencia, así que r = 0 y la acción deseada u^d es el ángulo de equilibrio que da el observador (lo vemos más adelante). Los pesos son los reajustados tras el volteo del 29-nov.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const box = { x: 30, y: 12, w: 160, h: 96 };
      const xd = 0.02;
      const pr = paso === 0 ? clamp(st / 2, 0, 1) : 1;
      const { X, Y } = ART.plot(px, box, [0, 1], [-0.2, 1.1], [
        { pts: TR1, color: COL.azul, dash: 2 }, { pts: TR2, color: COL.rojo },
      ], { prog: pr, xticks: [0, 1], xfmt: v => v ? 'K+N' : 'K', yticks: [0], yfmt: () => 'XD' });
      px.circle(X(0), Y(1), 2, COL.tinta, true); px.text('X(K)', X(0) + 4, Y(1) - 2, COL.tinta);
      if (paso >= 1) { px.circle(X(1), Y(xd), 3, COL.amarillo); px.text('MISMO FINAL', X(1) - 2, Y(xd) - 12, COL.amarillo, 1, 'right'); }
      px.text('U~(1)', 150, 30, COL.azul); px.text('U~(2)', 150, 40, COL.rojo);
      // barras de costo
      const J1f = 1, J2f = 1, J1 = 9.5, J2 = 3.1;
      px.text('J', 222, 6, COL.gris, 1, 'center');
      const bar = (x, v, c) => { const h = Math.round(v * 9); px.rect(x, 108 - h, 10, h, c); };
      if (paso === 1) { bar(206, J1f, COL.azul); bar(226, J2f, COL.rojo); px.text('SOLO FINAL', 222, 112, COL.gris, 1, 'center'); }
      if (paso >= 2) { bar(206, J1, COL.azul); bar(226, J2, COL.rojo); px.text('TODO EL', 222, 112, COL.gris, 1, 'center'); px.text('HORIZONTE', 222, 121, COL.gris, 1, 'center'); ART.check(px, 228, 18, COL.verde); }
      if (paso >= 3) { px.text('Q R RD P', 110, 126, COL.ambar, 1, 'center'); }
    },
  });
})();
