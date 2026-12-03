// 55 MPC a fondo (4/6): capitulo IV del seminario: las restricciones (cajas en theta y en el empuje, y la caja
// de z que se mueve con la perturbacion) y como se resuelve el QP con FISTA en 20 ms.
(() => {
  const SEC = 'MPC a fondo';
  const T_TRIM = 14.75, T_MIN = 5, T_MAX = 30, MASA = 1.504;
  // downwash del controlador (m.dw): F0 14 N, sigma 0.20 m, dz_on 0.10, l_dec 1.0
  const dw = (r, dz) => dz <= 0 ? 0 : 14 * Math.exp(-r * r / (2 * 0.04)) * (1 - Math.exp(-dz / 0.1)) / (1 + dz / 1.0);

  // ------------------------------------------------------------ IV.1 cajas
  DECK.add({
    seccion: SEC,
    titulo: 'IV · Restricciones: cajas, y una caja que se mueve',
    layout: 'split',
    puntos: [
      '<b>Horizontal</b>: −θ<sub>máx</sub> ≤ u(k+i) ≤ θ<sub>máx</sub> para los 20 pasos, θ<sub>máx</sub> = 0.25 rad (0.20 en la fase de despegue): <b>lb ≤ ũ ≤ ub</b>.',
      [1, '<b>Vertical</b>: el empuje real es T = T<sub>trim</sub> + u − m·d<sub>k</sub>, y debe cumplir 5 N ≤ T ≤ 30 N.'],
      [2, 'Despejando u: <b>(T<sub>mín</sub> − T<sub>trim</sub>) + m·d<sub>k</sub> ≤ u<sub>k</sub> ≤ (T<sub>máx</sub> − T<sub>trim</sub>) + m·d<sub>k</sub></b>. La perturbación solo <b>mueve la caja</b>; H no cambia.'],
      [3, 'd<sub>k</sub> = d̂ (observador) + a<sub>ff,k</sub> (downwash predicho en el paso k): cuando el otro dron pasa encima, la caja se corre en el horizonte <b>antes</b> de que llegue el chorro.'],
    ],
    pasos: 3,
    leyendas: [
      'Cajas de entrada: 20 ángulos dentro de ±0.25 rad',
      'En z, la restricción es sobre el empuje real T, no sobre u',
      'Con el empuje "neto", la perturbación corre la caja',
      'Paso k a paso k: la caja se corre con el downwash predicho',
    ],
    notas: '<p>El seminario distingue restricciones de entrada y de estado (los círculos de la figura). Nosotros solo usamos de entrada, y en forma de caja, porque eso hace que el QP se pueda resolver con un método muy barato. En horizontal es directo: cada uno de los 20 ángulos entre menos y más 0.25 rad. En vertical hay un detalle bonito: el límite físico es sobre el empuje real, y el empuje real es el de trim más la entrada menos m por la perturbación. Si la perturbación es conocida en cada paso del horizonte, la restricción sigue siendo una caja, solo que corrida. Por eso elegimos esa entrada "neta": la perturbación estimada y el downwash predicho no tocan la matriz H, que se calculó al compilar; solo corren los límites. Cuando el otro dron va a pasar por encima, el MPC ya ve en el horizonte que en ciertos pasos va a necesitar más empuje y que le va a quedar menos margen hasta 30 N.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 0) {
        const box = { x: 24, y: 16, w: 216, h: 100 };
        const pts = []; for (let k = 0; k < 20; k++) pts.push([k, 0.3 * Math.sin(k * 0.45 + t)]);
        const { X, Y } = ART.plot(px, box, [-0.5, 19.5], [-0.35, 0.35], [], { yticks: [-0.25, 0, 0.25], xticks: [0, 19], xfmt: v => 'K+' + v });
        px.line(X(-0.5), Y(0.25), X(19.5), Y(0.25), COL.rojo); px.line(X(-0.5), Y(-0.25), X(19.5), Y(-0.25), COL.rojo);
        pts.forEach(([k, v]) => { const vv = clamp(v, -0.25, 0.25); px.rect(X(k) - 2, Y(vv) - 2, 4, 4, Math.abs(v) > 0.25 ? COL.ambar : COL.teal); if (Math.abs(v) > 0.25) px.line(X(k), Y(v), X(k), Y(vv), COL.ambar, 1); });
        px.text('U(K+I) = TH_C', 132, 4, COL.teal, 1, 'center');
        return;
      }
      // eje del tiempo del horizonte y dron de arriba que pasa
      const box = { x: 30, y: 14, w: 210, h: 100 };
      const vo = 1.2; // m/s del otro dron
      const ph = paso >= 3 ? ((st * 0.35) % 1.6) - 0.8 : 0.6;
      const dk = [];
      for (let k = 0; k < 20; k++) { const r = Math.abs(ph + vo * k * 0.02 - 0); dk.push(paso >= 3 ? -dw(r, 0.8) / MASA : 0); } // d < 0: el chorro empuja hacia abajo
      const lb = dk.map(d => T_MIN - T_TRIM + MASA * d), ub = dk.map(d => T_MAX - T_TRIM + MASA * d);
      const { X, Y } = ART.plot(px, box, [-0.5, 19.5], [-20, 18], [], { yticks: [-15, 0, 15], xticks: [0, 19], xfmt: v => 'K+' + v });
      for (let k = 0; k < 20; k++) {
        const x = X(k);
        px.rect(x - 3, Y(ub[k]), 6, Y(lb[k]) - Y(ub[k]), paso >= 2 ? COL.panel : COL.noche);
        px.rect(x - 3, Y(ub[k]), 6, 1, COL.rojo); px.rect(x - 3, Y(lb[k]), 6, 1, COL.rojo);
        if (paso >= 3 && dk[k] < -0.3) px.rect(x - 1, Y(MASA * dk[k]), 2, 2, COL.azul);
      }
      px.text('U (N)', 34, 4, COL.amarillo);
      if (paso === 1) { px.text('T = 14.75 + U - M*D', 135, 120, COL.amarillo, 1, 'center'); px.text('5 <= T <= 30', 135, 130, COL.rojo, 1, 'center'); }
      if (paso >= 2) px.text('CAJA EN U: [-9.75, 15.25] + M*D', 135, 122, COL.rojo, 1, 'center');
      if (paso >= 3) {
        px.text('M*D_K (DOWNWASH)', 135, 132, COL.azul, 1, 'center');
        const xo = 30 + (ph + 0.8) / 1.6 * 210; ART.droneTop(px, clamp(xo, 34, 236), 8, t, COL.ambar);
      }
    },
  });

  // ------------------------------------------------------------ IV.2 FISTA
  DECK.add({
    seccion: SEC,
    titulo: 'IV · Resolver min ½ũᵀHũ + fᵀũ s.a. lb ≤ ũ ≤ ub en 20 ms',
    layout: 'texto',
    html: '<div class="sem"><div class="g2"><div>' +
      '<p>Con solo cajas, proyectar es recortar: Π<sub>caja</sub>(u) = mín(máx(u, lb), ub). Eso permite un método de gradiente acelerado, <b>FISTA</b> (Beck y Teboulle, 2009), sin factorizar matrices:</p>' +
      '<div class="eq t" style="line-height:1.5">U ← Π<sub>caja</sub>(U<sub>0</sub>),  Y ← U,  t ← 1<br>repetir 40 veces:<br>  G ← H·Y + f                  <span class="hg">(gradiente)</span><br>  U<sub>n</sub> ← Π<sub>caja</sub>(Y − G/L)          <span class="hg">(paso y recorte)</span><br>  si G<sup>T</sup>(U<sub>n</sub> − U) &gt; 0:  t ← 1, Y ← U<sub>n</sub>  <span class="hr">(reinicio)</span><br>  si no: t<sub>n</sub> = (1+√(1+4t²))/2<br>        Y ← U<sub>n</sub> + ((t−1)/t<sub>n</sub>)(U<sub>n</sub> − U)<br>  U ← U<sub>n</sub></div>' +
      '</div><div>' +
      '<p data-paso="1"><b>Arranque en caliente</b>: U<sub>0</sub> = la solución anterior recorrida un paso, [U<sub>2</sub> … U<sub>20</sub>, U<sub>20</sub>]. El problema de hoy se parece al de hace 20 ms.</p>' +
      '<p data-paso="1"><b>Reinicio adaptativo</b> (O\'Donoghue y Candès, 2015): si el impulso empuja cuesta arriba, se reinicia.</p>' +
      '<p data-paso="2"><b>Tiempo fijo</b>: 40 iteraciones × (20×20 multiplicaciones) ≈ 32 000 flops por eje, unos 100 000 por ciclo: el tiempo es el mismo en cada ciclo, lo que pide el tiempo real.</p>' +
      '<p data-paso="3"><b>¿Convergió?</b> residuo = máx|U − Π<sub>caja</sub>(U − ∇J/L)|. Si es &gt; 10<sup>−3</sup> (10<sup>−2</sup> en z) sale <code>mpc_status = 1</code> (se aplica igual la última iteración). En las pruebas, FISTA coincide con <code>quadprog</code>.</p>' +
      '</div></div></div>',
    pasos: 3,
    leyendas: [
      'FISTA: gradiente con impulso y recorte a la caja',
      'Arranque en caliente y reinicio adaptativo',
      'Iteraciones fijas: tiempo de cálculo predecible',
      'El residuo KKT se vuelve mpc_status',
    ],
    notas: '<p>El seminario se queda en la definición del problema; aquí va cómo lo resolvemos en el dron. Como solo hay cajas, proyectar un punto a la región factible es recortarlo componente por componente. Eso abre la puerta a métodos de primer orden: un paso de gradiente con tamaño 1 sobre L, donde L es el valor propio más grande de H (calculado al compilar), seguido de un recorte. FISTA le agrega impulso, lo que acelera de 1/k a 1/k². Dos mejoras prácticas: arrancamos desde la solución del ciclo anterior corrida un paso (porque el problema casi no cambia en 20 ms) y reiniciamos el impulso si empieza a subir cuesta arriba. Usamos exactamente 40 iteraciones, nunca más ni menos, para que el tiempo de cómputo sea fijo; y medimos cuánto le faltó con el residuo del gradiente proyectado: si no llegó a la tolerancia, el estado lo reporta, pero el comando se aplica igual. En la prueba unitaria, la solución coincide con quadprog de MATLAB.</p>',
  });
})();
