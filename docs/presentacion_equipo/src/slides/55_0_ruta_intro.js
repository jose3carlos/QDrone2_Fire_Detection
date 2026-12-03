// 55 MPC a fondo (1/6): estilos de las ecuaciones, la ruta del seminario y el capitulo I (por que MPC y la
// definicion intuitiva). Sigue la estructura de los seminarios "Model Predictive Control" S1 y S2 (Dres. Sotelo)
// con los numeros reales de simulink_qdrone2/lib/qd2_mpc_build.m.
(() => {
  // estilos de esta seccion (no se toca base.html): matrices con corchetes, sumatorias y cajas de resumen
  if (typeof document !== 'undefined' && !document.getElementById('estilo-sem')) {
    const st = document.createElement('style'); st.id = 'estilo-sem';
    st.textContent = `
.sem { font-size: 18px; line-height: 1.45; color: var(--tinta); }
.sem p { margin: 0 0 8px; }
.sem .eq { font-family: var(--f-mono); font-size: 18px; background: var(--noche); border: 1px solid var(--linea); border-left: 4px solid var(--ambar); padding: 8px 12px; margin: 6px 0; line-height: 1.55; }
.sem .eq.t { border-left-color: var(--teal); } .sem .eq.m { border-left-color: var(--morado); } .sem .eq.v { border-left-color: var(--verde); }
.sem .vb { font-weight: 600; font-style: normal; color: var(--tinta); }
.sem .hl { color: var(--ambar); } .sem .ht { color: var(--teal); } .sem .hm { color: var(--morado); } .sem .hr { color: var(--rojo); } .sem .hv { color: var(--verde); } .sem .hg { color: var(--gris); }
.sem .mat { display: inline-grid; vertical-align: middle; position: relative; padding: 1px 10px; column-gap: 14px; text-align: right; margin: 0 3px; line-height: 1.3; }
.sem .mat::before, .sem .mat::after { content: ""; position: absolute; top: 0; bottom: 0; width: 5px; border: 2px solid var(--gris); }
.sem .mat::before { left: 0; border-right: none; } .sem .mat::after { right: 0; border-left: none; }
.sem .sm { display: inline-flex; flex-direction: column; align-items: center; vertical-align: middle; line-height: 1; margin: 0 2px; }
.sem .sm .s { font-size: 26px; } .sem .sm small { font-size: 11px; color: var(--gris); }
.sem .resumen { border: 2px solid var(--tinta); padding: 8px 14px; font-size: 17px; line-height: 1.45; background: var(--fondo); }
.sem .resumen h4 { margin: 0 0 4px; font-family: var(--f-etiqueta); font-weight: 400; font-size: 13px; color: var(--ambar); letter-spacing: .05em; }
.sem .g2 { display: grid; grid-template-columns: 1fr 1fr; gap: 14px; } .sem .g3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 12px; }
.sem .tabla { font-size: 16px; } .sem .tabla td, .sem .tabla th { padding: 5px 8px; }
.sem sub, .sem sup { font-size: 70%; } .sem .cap { font-family: var(--f-etiqueta); font-size: 12px; color: var(--teal); letter-spacing: .05em; }
`;
    document.head.appendChild(st);
  }

  const SEC = 'MPC a fondo';

  // ------------------------------------------------------------ 0. ruta del seminario
  DECK.add({
    seccion: SEC,
    titulo: 'El MPC como lo enseña el seminario',
    layout: 'texto',
    html: '<div class="sem">' +
      '<p>Seguimos los capítulos de los seminarios <i>Model Predictive Control</i> S1 y S2 (Dres. C. y D. Sotelo), con su notación, y en cada paso ponemos <b>el número real de nuestro dron</b>.</p>' +
      '<table class="tabla"><tr><th>CAPÍTULO DEL SEMINARIO</th><th>LO QUE ENSEÑA</th><th>EN NUESTRO MPC A BORDO</th><th>DÓNDE</th></tr>' +
      '<tr><td>I · Introducción</td><td>restricciones y genericidad; medir → calcular → aplicar</td><td>sustituye al COMMANDER del QDrone 2 y corre a 50 Hz</td><td class="num">chart_225</td></tr>' +
      '<tr><td>II · Ingredientes</td><td>mapa de un paso <i>f</i>, mapa de N pasos, matriz de selección Π, costo <i>J</i></td><td>modelo por eje, N = 20, τ = 0.02 s, Q / R / R<sub>d</sub> / P</td><td class="num">qd2_mpc_build.m</td></tr>' +
      '<tr><td>III · Costo para LTI</td><td><b>A</b>, <b>B</b>, Φ, Ψ y el QP ½ũ<sup>T</sup><b>H</b>ũ + <b>F</b><sup>T</sup>ũ</td><td>ZOH exacto, <code>condensar()</code>, H de 20×20 por eje</td><td class="num">qd2_mpc_build.m</td></tr>' +
      '<tr><td>IV · Restricciones</td><td>restricciones de entrada y de estado</td><td>cajas en θ y en el empuje; la caja de z <b>se mueve</b> con la perturbación</td><td class="num">qd2_mpc_position.m</td></tr>' +
      '<tr><td><span class="hm">Más allá</span></td><td>(no está en S1-S2)</td><td>FISTA, observadores sin offset, downwash en la predicción, fase de despegue</td><td class="num">qd2_mpc_position.m</td></tr>' +
      '<tr><td>V-VI · Resultados</td><td>simulación y conclusión</td><td>vuelos del 29/30-nov, simulación del 1-dic y qué es nuevo</td><td class="num">HALLAZGOS_PC_LAB</td></tr></table>' +
      '<div class="fuente">MPC S1. Introduction y MPC S2. Cost Function (27 y 30-nov-2026) · simulink_qdrone2/lib/qd2_mpc_*.m</div></div>',
    notas: '<p>Esta sección es para explicar el MPC con el mismo rigor del seminario. Usamos su orden: primero por qué MPC, luego los ingredientes (mapa de un paso, mapa de N pasos con la matriz de selección, función de costo), luego cómo se vuelve un problema cuadrático para sistemas lineales, y luego las restricciones. Lo que el seminario todavía no cubre y nosotros sí tuvimos que hacer (el solver, los observadores, el downwash y el despegue) va marcado como "más allá del seminario". Todos los números salen de qd2_mpc_build.m ejecutado en MATLAB, no son ilustrativos.</p>',
  });

  // ------------------------------------------------------------ I.1 restricciones (por que MPC)
  function droneT(px, cx, cy, ang, t, color) {
    const c = Math.cos(ang), s = Math.sin(ang);
    const P = (u, w) => [cx + u * c + w * s, cy + u * s - w * c];
    for (let u = -4; u <= 4; u += 0.5) for (let w = -2.5; w <= 0; w += 0.5) { const p = P(u, w); px.dot(p[0], p[1], color); }
    const a = P(-9, 0), b = P(9, 0); px.line(a[0], a[1], b[0], b[1], COL.gris);
    const f = Math.floor(t * 18) % 2;
    for (const sd of [-1, 1]) {
      const bw = f ? 3.5 : 2;
      const q0 = P(sd * 7 - bw, 2), q1 = P(sd * 7 + bw, 2); px.line(q0[0], q0[1], q1[0], q1[1], COL.tinta);
      const l0 = P(sd * 5, -2.5), l1 = P(sd * 5, -5); px.line(l0[0], l0[1], l1[0], l1[1], COL.grisO);
    }
  }

  DECK.add({
    seccion: SEC,
    titulo: 'I · ¿Por qué MPC? Por las restricciones',
    layout: 'split',
    puntos: [
      'El seminario: el MPC es <b>el único</b> método de diseño que maneja restricciones <b>de forma sistemática</b>.',
      [1, '<b>a) Físicas</b> (actuadores): empuje 5 N ≤ T ≤ 30 N (el motor da 43 N) y |roll|, |pitch| ≤ 0.25 rad.'],
      [2, '<b>b) De seguridad</b>: cerca del piso, |θ| ≤ 0.20 rad (fase de despegue); bajo el chorro del otro dron, el empuje no puede salirse de la caja.'],
      [3, '<b>c) De misión</b> y <b>d) de tiempo</b>: deriva &lt; 0.10 m y z ± 0.05 m (Etapa 9a), Δz ≥ 0.8 m al apilarse; fase de despegue ≤ 3 s.'],
      [4, '<b>Genericidad</b>: el mismo código resuelve x, y (idénticos) y z; cambiar un límite es cambiar un número.'],
    ],
    pasos: 4,
    leyendas: [
      'Un PID no sabe de límites: los recorta después (y se pelea con ellos)',
      'a) Físicas: la barra de empuje y el abanico de inclinación',
      'b) Seguridad: cerca del piso el abanico se cierra a 0.20 rad',
      'c-d) Misión y tiempo: la zona de 10 cm y el reloj de despegue',
      'Genericidad: un solo solver, tres ejes',
    ],
    notas: '<p>El seminario arranca con una idea: en los cursos clásicos se diseña para estabilidad y rechazo de perturbaciones, pero nadie habla de restricciones. Ellos las clasifican en físicas, de seguridad, contractuales y de tiempo final. En nuestro dron las cuatro existen. Las físicas son los límites de empuje y de inclinación que le pasamos al estabilizador. Las de seguridad aparecieron en los vuelos: cerca del piso, el PIV llegó a pedir 27° de pitch, y bajo el chorro del otro dron el empuje se fue al tope. Las de misión son los criterios de la checklist: deriva menor a 10 cm, z dentro de 5 cm y al menos 0.8 m de separación vertical al apilarse. La segunda ventaja que menciona el seminario es la genericidad: el mismo QP con distintos números sirve para los tres ejes.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      px.rect(0, 128, 256, 16, COL.piso); px.rect(0, 128, 256, 1, COL.linea);
      const cx = 92, cy = paso >= 2 ? 112 : 70;
      // abanico de inclinacion
      if (paso >= 1) {
        const lim = paso >= 2 ? 0.20 : 0.25, R = 34;
        for (const sg of [-1, 1]) { px.line(cx, cy, cx + R * Math.sin(sg * lim), cy - R * Math.cos(lim), paso >= 2 ? COL.rojo : COL.ambar, 2); }
        px.text((paso >= 2 ? '0.20' : '0.25') + ' RAD', cx, cy - R - 10, paso >= 2 ? COL.rojo : COL.ambar, 1, 'center');
      }
      const ang = 0.22 * Math.sin(t * 1.6) * (paso >= 2 ? 0.85 : 1);
      droneT(px, cx, cy, ang, t, COL.teal);
      // barra de empuje
      const bx = 196, by0 = 120, hb = 96, Tm = 43, y = T => by0 - T / Tm * hb;
      px.text('EMPUJE', bx + 6, 6, COL.gris, 1, 'center');
      px.rect(bx, y(43), 12, hb, COL.panel); px.box(bx, y(43), 12, hb, COL.linea);
      const T = 14.75 + 6 * Math.sin(t * 1.1) + (paso >= 2 ? 7 : 0);
      px.rect(bx + 2, y(clamp(T, 0, 43)), 8, by0 - y(clamp(T, 0, 43)), COL.amarillo);
      if (paso >= 1) {
        px.line(bx - 6, y(30), bx + 18, y(30), COL.rojo); px.line(bx - 6, y(5), bx + 18, y(5), COL.rojo);
        px.text('30 N', bx + 21, y(30) - 3, COL.rojo); px.text('5 N', bx + 21, y(5) - 3, COL.rojo); px.text('43 FIS', bx + 21, y(43) - 1, COL.grisO);
      }
      // otro dron arriba con chorro
      if (paso >= 2) {
        ART.droneSide(px, cx, 20, t, COL.ambar);
        for (let k = 0; k < 10; k++) { const yy = 28 + ((t * 40 + k * 9) % 70); px.dot(cx - 4 + (k % 3) * 4, yy, COL.azul); }
        px.text('CHORRO', cx + 14, 30, COL.azul);
      }
      if (paso >= 3) {
        px.box(cx - 15, cy - 14, 31, 26, COL.verde); px.text('10 CM', cx - 15, cy - 24, COL.verde);
        const r = clamp(st / 3, 0, 1); px.circle(40, 24, 9, COL.gris); px.line(40, 24, 40 + 8 * Math.sin(r * 6.28), 24 - 8 * Math.cos(r * 6.28), COL.amarillo);
        px.text('3 S', 40, 37, COL.amarillo, 1, 'center');
      }
      if (paso >= 4) { px.label('X  Y  Z', 40, 60, COL.morado, COL.noche, 'center'); px.text('1 QP', 40, 72, COL.morado, 1, 'center'); }
      if (paso === 0) { px.text('PID: SATURA', 16, 16, COL.rojo); px.text('DESPUES', 16, 26, COL.rojo); }
    },
  });

  // ------------------------------------------------------------ I.2 definicion intuitiva
  // figura del seminario (circulos = restricciones de estado), en pixeles
  const OB = [[96, 100, 9], [150, 76, 9], [196, 46, 9]];
  const DES = [228, 28];
  const PLAN0 = [[60, 118], [98, 88], [148, 64], [186, 44], DES];
  const REAL = [[60, 118], [88, 104], [128, 84], [170, 60], [204, 40], DES];

  DECK.add({
    seccion: SEC,
    titulo: 'I · Definición intuitiva: medir, calcular, aplicar',
    layout: 'split',
    puntos: [
      'Primero se fija una <b>función de costo</b> que expresa el objetivo de control. Con ella, cada 20 ms:',
      [1, '<b class="ht">a) Medir</b> el estado en el instante <i>k</i>: x̂ = [x y z v<sub>x</sub> v<sub>y</sub> v<sub>z</sub> φ θ ψ] y la pose del otro dron.'],
      [2, '<b>b) Calcular</b> la secuencia de 20 acciones que minimiza el costo (FISTA, 40 iteraciones).'],
      [3, '<b>c) Aplicar</b> solo la primera, u(k), durante [k, k+1] = 20 ms: [T, roll, pitch] al estabilizador.'],
      [4, '<b>d) En k+1</b> volver a medir y repetir. El lazo cerrado (rojo) no es el plan inicial (azul).'],
    ],
    pasos: 4,
    leyendas: [
      'Estado actual, estado deseado y restricciones de estado (círculos)',
      'a) Medir: el estado actual',
      'b) Calcular: la secuencia óptima S0 desde k = 0',
      'c) Aplicar un paso; d) medir y recalcular (círculos movidos = el mundo cambió)',
      'El MPC necesita predecir el efecto de cada secuencia sobre el costo',
    ],
    notas: '<p>Es la misma figura del seminario. El MPC es la estrategia que queda definida una vez que tenemos una función de costo. En cada instante mide, calcula la mejor secuencia y aplica solo el primer movimiento; en el siguiente instante vuelve a medir. En la figura, después del primer paso los círculos se movieron un poco (el mundo no es igual al modelo) y el nuevo plan corrige. Al final la trayectoria en lazo cerrado, en rojo, es distinta del plan que se calculó al principio, en azul. En nuestro dron "medir" es leer el estimado a bordo de posición, velocidad y actitud, más la pose del otro dron que manda tierra; "calcular" son 40 iteraciones de FISTA por eje; "aplicar" es mandar empuje, roll y pitch al estabilizador original durante 20 ms. La palabra "predictivo" viene de que hay que predecir el costo de cada secuencia posible.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const mov = paso >= 3 ? 1 : 0;
      OB.forEach(([x, y, r], i) => { px.circle(x + (mov && i > 0 ? 3 : 0), y + (mov && i > 0 ? 2 : 0), r, paso === 0 ? COL.rojo : COL.gris); if (mov && i > 0) px.circle(x, y, r, COL.grisO); });
      if (paso === 0) px.text('RESTRICCIONES', 120, 104, COL.rojo);
      px.circle(DES[0], DES[1], 2, COL.amarillo, true); px.text('DESEADO', DES[0], DES[1] - 12, COL.amarillo, 1, 'center');
      px.circle(60, 118, 2, COL.teal, true); px.text('ACTUAL', 44, 126, COL.teal, 1, 'center');
      if (paso >= 2) {
        const n = paso === 2 ? clamp(st / 1.5, 0, 1) : 1;
        let prev = PLAN0[0];
        for (let i = 1; i < PLAN0.length; i++) { const q = i <= n * (PLAN0.length - 1) ? PLAN0[i] : null; if (!q) break; px.line(prev[0], prev[1], q[0], q[1], COL.azul, 2); prev = q; }
        if (paso === 2) px.text('S0 (K=0)', 100, 60, COL.azul);
      }
      if (paso >= 3) {
        const c = paso === 3 ? Math.min(REAL.length - 1, 1 + Math.floor(st / 1.1)) : REAL.length - 1;
        for (let i = 1; i <= c; i++) px.arrow(REAL[i - 1][0], REAL[i - 1][1], REAL[i][0], REAL[i][1], COL.rojo);
        const cur = REAL[c];
        if (paso === 3 && c < REAL.length - 1) { px.line(cur[0], cur[1], DES[0], DES[1], COL.morado, 1); px.text('MEDIR Y RECALCULAR', 8, 8, COL.morado); }
        px.circle(cur[0], cur[1], 2, COL.tinta, true);
        if (paso >= 4) { px.text('LAZO CERRADO', 70, 66, COL.rojo); px.text('PLAN INICIAL', 150, 98, COL.azul); }
      }
      if (paso >= 1) { const k = paso >= 3 ? Math.min(5, 1 + Math.floor(st / 1.1)) : 0; px.text('K = ' + (paso >= 4 ? 5 : k), 8, 132, COL.gris); px.text('CADA 20 MS', 248, 132, COL.gris, 1, 'right'); }
    },
  });
})();
