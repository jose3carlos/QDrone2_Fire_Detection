// 55 MPC a fondo (5/6): mas alla del seminario: MPC sin offset (observadores + sesgo de actitud), el downwash
// dentro de la prediccion y la fase de despegue. Numeros: qd2_mpc_build.m y HALLAZGOS_PC_LAB_23NOV.md (29-nov, 1-dic).
(() => {
  const SEC = 'MPC a fondo';
  const dw = (r, dz) => dz <= 0 ? 0 : 14 * Math.exp(-r * r / (2 * 0.04)) * (1 - Math.exp(-dz / 0.1)) / (1 + dz / 1.0);
  const dwViejo = (r, dz) => dz <= 0 ? 0 : 5.9 * Math.exp(-r * r / (2 * 0.0625)) * (1 - Math.exp(-dz / 0.1)) / (1 + dz / 1.0);

  // ------------------------------------------------------------ observadores (offset-free)
  DECK.add({
    seccion: SEC,
    titulo: 'Más allá del seminario: MPC sin error permanente',
    layout: 'texto',
    html: '<div class="sem"><div class="g2"><div>' +
      '<p>Un MPC nominal es como un P muy bien afinado: si hay una fuerza constante que el modelo no tiene, queda error. Se aumenta el modelo con una perturbación constante <b>d</b> y se estima:</p>' +
      '<div class="eq">v(k+1) = v(k) + T<sub>s</sub>·(a<sub>cmd</sub> + a<sub>ff</sub> + <span class="hl">d</span>),   d(k+1) = d(k)</div>' +
      '<div class="eq t" data-paso="1">v<sub>pred</sub> = v̂ + T<sub>s</sub>(a<sub>cmd</sub> + a<sub>ff</sub> + d̂),  e = v<sub>medida</sub> − v<sub>pred</sub><br>v̂ ← v<sub>pred</sub> + ℓ<sub>1</sub>·e,   d̂ ← d̂ + ℓ<sub>2</sub>·e</div>' +
      '<p data-paso="1" style="font-size:16px">Polo doble en λ = e<sup>−ωT<sub>s</sub></sup>: ℓ<sub>1</sub> = 2 − 2λ, ℓ<sub>2</sub> = (λ² − 1 + ℓ<sub>1</sub>)/T<sub>s</sub>.</p>' +
      '<table class="tabla" data-paso="1"><tr><th>EJE</th><th>ω</th><th>ℓ₁</th><th>ℓ₂</th><th>TOPE</th></tr>' +
      '<tr><td>z</td><td class="num">6 rad/s</td><td class="num">0.226</td><td class="num">0.639</td><td class="num">±10 m/s²</td></tr>' +
      '<tr><td>x, y</td><td class="num">2 rad/s</td><td class="num">0.078</td><td class="num">0.077</td><td class="num">±1.5 m/s²</td></tr></table>' +
      '</div><div>' +
      '<div class="eq m" data-paso="2">θ<sub>ss</sub> = −d̂<sub>xy</sub>/g   <span class="hg">← es la u<sup>d</sup> del seminario</span></div>' +
      '<p data-paso="2" style="font-size:16px">El QP se resuelve en desviación de θ<sub>ss</sub>: el equilibrio con la fuerza estimada ya no tiene error.</p>' +
      '<div class="eq v" data-paso="3">b ← b + (T<sub>s</sub>/τ<sub>b</sub>)·(θ<sub>medido</sub> − θ<sub>modelo</sub>(θ<sub>mandado</sub>) − b),  τ<sub>b</sub> = 3 s, |b| ≤ 0.1 rad<br>θ<sub>mandado</sub> = θ<sub>QP</sub> − b</div>' +
      '<p data-paso="3" style="font-size:16px">El estabilizador lograba ~2° menos de lo pedido; con el dron quieto el observador no lo veía. Hover del 29-nov, dron 1: <b>0.124 m → 0.030 m</b> de deriva media, z rms 0.007 m.</p>' +
      '</div></div></div>',
    pasos: 3,
    leyendas: [
      'Modelo aumentado con una perturbación constante d',
      'Observador de Luenberger de polo doble (z rápido, x-y lento)',
      'El equilibrio se corre: θ_ss es la acción deseada u^d',
      'Sesgo de actitud: lo pedido contra lo logrado',
    ],
    notas: '<p>Esto ya no está en los seminarios S1 y S2, pero es estándar en MPC industrial: se llama MPC sin offset (offset-free). Se agrega al modelo una perturbación constante y un observador la estima comparando la velocidad que el modelo predijo con la que se midió. Los dos números ℓ1 y ℓ2 se eligen para que el error del observador tenga un polo doble: 6 rad/s en z, rápido, y 2 rad/s en x-y, más lento para no comerse el margen frente al retardo de actitud. En horizontal la perturbación se traduce en un ángulo de equilibrio: si hay una fuerza que empuja, el dron tiene que inclinarse un poco para quedarse quieto, y ese ángulo es exactamente la acción deseada u^d que el seminario pone en el costo. El tercer ingrediente apareció en el laboratorio: el estabilizador no lograba el ángulo pedido, había un sesgo de unos 2°, y como el dron estaba quieto el observador no veía nada raro. El estimador de sesgo compara lo pedido, pasado por el modelo de primer orden, contra lo medido, y lo descuenta del comando.</p>',
  });

  // ------------------------------------------------------------ downwash en la prediccion
  DECK.add({
    seccion: SEC,
    titulo: 'Más allá del seminario: el chorro del otro dron dentro de la predicción',
    layout: 'split',
    puntos: [
      'Modelo de chorro gaussiano: F<sub>z</sub> = −F<sub>0</sub>·e<sup>−r²/2σ²</sup>·(1 − e<sup>−Δz/0.1</sup>)/(1 + Δz/1.0).',
      [1, 'Ajustado a 4 vuelos apilados (29/30-nov): <b>F<sub>0</sub> = 14 N, σ = 0.20 m</b>. A Δz = 0.8 m da <b>7.8 N</b>, más de la mitad del peso (14.75 N); el supuesto viejo daba 3.3 N.'],
      [2, 'En cada paso k del horizonte se propagan <b>los dos drones</b> con su velocidad: a<sub>ff,k</sub> = F<sub>z</sub>(p + v·t<sub>k</sub>, p<sub>o</sub> + v<sub>o</sub>·t<sub>k</sub>)/m → d<sub>k</sub> = d̂ + a<sub>ff,k</sub> (la caja que se mueve).'],
      [3, 'Simulación, paso a 14 N: hundimiento <b>0.046 → 0.029 m</b>; rebote al salir del chorro 0.051 → 0.029 m. Ráfaga ×2: aún satura en 30 N.'],
    ],
    pasos: 3,
    leyendas: [
      'El dron de arriba empuja aire hacia abajo',
      'La fuerza medida: gaussiana en r, ~7.8 N a 0.8 m',
      'El MPC ve venir el chorro en los próximos 20 pasos',
      'Simulación del 1-dic: menos hundimiento y menos rebote',
    ],
    notas: '<p>Este es el ingrediente más particular de nuestro MPC. Cuando el dron explorador pasa por encima del respondedor, su chorro de aire empuja hacia abajo al de abajo. Con los datos de los cuatro vuelos apilados del 29 y 30 de noviembre medimos esa fuerza: el empuje que el dron tuvo que poner, menos su peso y su aceleración. Sale una gaussiana con 14 N de pico y 0.20 m de ancho: a 0.8 m de separación son casi 8 N, más de la mitad del peso del dron; el modelo que habíamos supuesto daba 3.3. Tierra le manda a cada dron la posición y velocidad del otro, así que en cada uno de los 20 pasos del horizonte el MPC propaga los dos drones a velocidad constante, evalúa el chorro y lo mete como perturbación conocida en la caja de empuje. Así el MPC empieza a subir el empuje antes de que el chorro llegue, en vez de reaccionar cuando ya se hundió. Lo que todavía no resuelve: si el chorro es el doble de fuerte, el empuje igual se va a 30 N; y arriba de unos 22 N los datos sugieren que el empuje pedido no se entrega completo.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso <= 1) {
        // vista lateral con chorro
        const xo = 70 + (paso === 0 ? 0 : 30 * Math.sin(t * 0.7));
        ART.droneSide(px, xo, 18, t, COL.ambar, { label: 'E' });
        for (let k = 0; k < 26; k++) { const yy = 26 + ((t * 45 + k * 13) % 80); const sp = (yy - 26) * 0.12; px.dot(xo - sp + ((k * 7) % 9) * sp / 4, yy, COL.azul); }
        ART.droneSide(px, 70, 104, t, COL.teal, { label: 'R' });
        px.line(30, 20, 30, 104, COL.gris); px.text('DZ 0.8', 32, 60, COL.gris);
        const F = dw(Math.abs(xo - 70) / 100, 0.8);
        px.arrow(96, 100, 96, 100 + F * 2, COL.rojo); px.text(F.toFixed(1) + ' N', 100, 112, COL.rojo);
        if (paso >= 1) {
          const box = { x: 150, y: 14, w: 98, h: 80 };
          const pn = [], pv = []; for (let i = 0; i <= 40; i++) { const r = -0.6 + i * 0.03; pn.push([r, dw(Math.abs(r), 0.8)]); pv.push([r, dwViejo(Math.abs(r), 0.8)]); }
          ART.plot(px, box, [-0.6, 0.6], [0, 9], [{ pts: pv, color: COL.grisO, dash: 2 }, { pts: pn, color: COL.azul }], { yticks: [0, 4, 8], xticks: [-0.4, 0, 0.4], xlabel: 'R (M)' });
          px.text('MEDIDO 7.8', 248, 18, COL.azul, 1, 'right'); px.text('SUPUESTO 3.3', 248, 60, COL.grisO, 1, 'right');
        }
        return;
      }
      // vista superior: los dos drones propagados en el horizonte
      const X = m => 128 + m * 90, Yy = 46;
      const ph = ((st * 0.25) % 2) - 1;
      ART.droneTop(px, X(0), Yy, t, COL.teal, 'R');
      const vo = 0.8;
      for (let k = 0; k < 20; k += 2) px.dot(X(ph + vo * k * 0.02), Yy, COL.ambar);
      ART.droneTop(px, X(ph), Yy, t, COL.ambar, 'E');
      px.text('E ENCIMA A DZ 0.8 M', 128, 70, COL.gris, 1, 'center');
      // barras a_ff,k en el horizonte
      px.text('A_FF,K EN LOS 20 PASOS', 128, 82, COL.azul, 1, 'center');
      for (let k = 0; k < 20; k++) { const r = Math.abs(ph + vo * k * 0.02); const h = Math.round(dw(r, 0.8) * 3); px.rect(38 + k * 9, 120 - h, 6, h, k === 0 ? COL.amarillo : COL.azul); }
      px.line(36, 121, 220, 121, COL.gris); px.text('K', 222, 118, COL.gris); px.text('K+19', 210, 126, COL.gris);
      if (paso >= 3) { px.label('0.046 -> 0.029 M', 128, 132, COL.verde, COL.noche, 'center'); }
    },
  });

  // ------------------------------------------------------------ fase de despegue
  DECK.add({
    seccion: SEC,
    titulo: 'Más allá del seminario: despegar en MPC sin PID Backup',
    layout: 'split',
    puntos: [
      'Problema: al entrar a FSM 4 el dron ya flota a 0.09-0.135 m (efecto suelo) y se desliza hasta 0.7 m/s; el observador y el sesgo "aprenden" del piso.',
      [1, '<b>Fase de despegue</b> si el MPC arranca con z &lt; 0.25 m: |θ| ≤ <b>0.20 rad</b> (en el QP y en el comando), observador x-y y sesgo <b>congelados</b>.'],
      [2, 'd̂ arranca en g − T<sub>hover,medido</sub>/m (13.9 N medidos, no 14.75) y queda acotado a ±3 m/s². Termina en z ≥ 0.25 m o a los 3 s.'],
      [3, 'Simulación, 40 despegues: inclinación con z &lt; 0.25 m <b>9.9° → 7.7°</b> (máx. 11.9° → 9.4°); el PID llega a 27-30°. 0 volteos. Falta probarlo en el lab (Etapa 9e).'],
    ],
    pasos: 3,
    leyendas: [
      'Antes: en el piso el MPC pedía mucha inclinación (y por eso despegaba el PID)',
      'Fase de despegue: la caja de θ se cierra y los estimadores lentos se congelan',
      'El observador de z arranca con el empuje de hover real',
      'Simulación: menos inclinación que el MPC anterior y que el PID',
    ],
    notas: '<p>Hasta el 30-nov la regla era despegar siempre en PID Backup y pasar a MPC ya en el aire, porque en el primer vuelo MPC el dron se volteó cerca del piso. Con los datos vimos por qué: el despegue del FSM 3 dura 5.7 s con una rampa de empuje y sin control de actitud; cuando el MPC toma el mando el dron ya flota por efecto suelo y se va de lado. Además, los estimadores lentos interpretan el roce y el efecto suelo como perturbaciones. La fase de despegue es una lógica pequeña: si el MPC arranca abajo de 25 cm, cierra la caja de inclinación a 0.20 rad, congela los estimadores horizontales, arranca el observador de z con el empuje de hover que medimos en vuelo y lo acota para que, si el dron queda atorado, no lleve el empuje al tope. Termina al pasar 25 cm o a los 3 s. En 40 despegues simulados la inclinación bajó de 9.9 a 7.7 grados en promedio y no hubo volteos. Ojo: la simulación no tiene contacto de patas con el piso, por eso la primera prueba real es con un dron, manual y con la mano en el switch.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      px.rect(0, 120, 256, 24, COL.piso); px.rect(0, 120, 256, 1, COL.linea);
      px.line(0, 96, 256, 96, COL.amarillo, 2); px.text('Z = 0.25 M', 252, 88, COL.amarillo, 1, 'right');
      const cols = [
        { x: 50, nom: 'PID', deg: 28, c: COL.rojo },
        { x: 128, nom: 'MPC ANTES', deg: 11.9, c: COL.morado },
        { x: 206, nom: 'MPC + FASE', deg: 9.4, c: COL.verde },
      ];
      const sub = clamp(st / 3, 0, 1);
      cols.forEach((o, i) => {
        if (i === 2 && paso < 1) return;
        const z = 112 - sub * 34;
        const a = (o.deg * Math.PI / 180) * Math.sin(Math.PI * clamp(st / 2.2, 0, 1)) * (paso >= 3 ? 1 : 0.9);
        const c = Math.cos(a), s = Math.sin(a);
        const P = (u, w) => [o.x + u * c + w * s, z + u * s - w * c];
        for (let u = -4; u <= 4; u += 0.5) for (let w = -2.5; w <= 0; w += 0.5) { const p = P(u, w); px.dot(p[0], p[1], o.c); }
        const A = P(-9, 0), B = P(9, 0); px.line(A[0], A[1], B[0], B[1], COL.gris);
        px.text(o.nom, o.x, 126, o.c, 1, 'center');
        if (paso >= 3) px.text('MAX ' + (i === 0 ? '27-30' : o.deg) + '°', o.x, 135, COL.tinta, 1, 'center');
      });
      if (paso >= 1) { const R = 26; for (const sg of [-1, 1]) px.line(206, 86, 206 + R * Math.sin(sg * 0.2), 86 - R * Math.cos(0.2), COL.verde, 2); px.text('0.20 RAD', 206, 50, COL.verde, 1, 'center'); }
      if (paso >= 1) { px.label('OBS XY', 170, 10, COL.azul, COL.noche); px.label('SESGO', 214, 10, COL.azul, COL.noche); px.text('CONGELADOS', 206, 22, COL.azul, 1, 'center'); }
      if (paso >= 2) { px.text('D0 = G - 13.9/M', 90, 10, COL.amarillo, 1, 'center'); px.text('|D| <= 3', 90, 22, COL.amarillo, 1, 'center'); }
    },
  });
})();
