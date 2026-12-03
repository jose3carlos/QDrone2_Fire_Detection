// 55 MPC a fondo (3/6): capitulo III del seminario: modelo LTI discreto con numeros reales, el mapa de N pasos
// por induccion (Phi, Psi) y el costo como QP (H, F). Numeros: qd2_params() + qd2_mpc_build.m en MATLAB.
(() => {
  const SEC = 'MPC a fondo';
  const M = (rows, cols) => '<span class="mat" style="grid-template-columns:repeat(' + cols + ',auto)">' + rows.flat().map(v => '<span>' + v + '</span>').join('') + '</span>';

  // ------------------------------------------------------------ III.1 modelo LTI con numeros
  DECK.add({
    seccion: SEC,
    titulo: 'III · El modelo LTI: de (A<sub>c</sub>, B<sub>c</sub>) a (A, B)'.replace(/<[^>]+>/g, ''),
    layout: 'texto',
    html: '<div class="sem">' +
      '<p>El seminario: un modelo LTI tiene el mapa de un paso <span class="hl">x(k+1) = A·x(k) + B·u(k)</span>, con A y B constantes "de una vez y para siempre". Casi siempre se conoce el modelo continuo ẋ = A<sub>c</sub>x + B<sub>c</sub>u; lo pasamos a discreto <b>exacto</b> con retenedor de orden cero (la acción es constante durante los 20 ms):</p>' +
      '<div class="eq t">' + M([['A', 'B'], ['0', 'I']], 2) + ' = exp( ' + M([['A<sub>c</sub>', 'B<sub>c</sub>'], ['0', '0']], 2) + '·T<sub>s</sub> ),   T<sub>s</sub> = 0.02 s   <span class="hg">(discretizar_zoh, qd2_mpc_build.m)</span></div>' +
      '<div class="g2" style="margin-top:10px">' +
      '<div data-paso="1"><span class="cap">HORIZONTAL (X Y Y)  ·  g = 9.81, τ = 0.12 s</span><div class="eq">A = ' + M([['1', '0.02', '0.00186'], ['0', '1', '0.1807'], ['0', '0', '<span class="hl">0.8465</span>']], 3) + '  B = ' + M([['0.000105'], ['0.01548'], ['0.1535']], 1) + '</div>' +
      '<p style="font-size:16px"><span class="hl">0.8465 = e<sup>−T<sub>s</sub>/τ</sup></span>: en 20 ms la actitud recorre 15 % del camino al comando. El 0.1807 = g·τ(1−e<sup>−T<sub>s</sub>/τ</sup>) dice cuánto acelera ese ángulo.</p></div>' +
      '<div data-paso="2"><span class="cap">VERTICAL  ·  m = 1.504 kg</span><div class="eq">A = ' + M([['1', '0.02'], ['0', '1']], 2) + '  B = ' + M([['0.000133'], ['0.01330']], 1) + '</div>' +
      '<p style="font-size:16px">B = [T<sub>s</sub>²/2m, T<sub>s</sub>/m]: 1 N de empuje neto durante 20 ms sube la velocidad 1.33 cm/s. T<sub>trim</sub> = m·g = 14.75 N.</p></div></div>' +
      '<div class="resumen" data-paso="3"><h4>PARA RESUMIR</h4>n = 3, n<sub>u</sub> = 1 en x y en y; n = 2, n<sub>u</sub> = 1 en z. Todo es constante: se calcula una vez, al compilar (<code>coder.const</code>), y a bordo solo se multiplican matrices.</div>' +
      '</div>',
    pasos: 3,
    leyendas: [
      'Discretización exacta con retenedor de orden cero',
      'Horizontal: los números reales de A y B',
      'Vertical: doble integrador con m = 1.504 kg',
      'Todo fijo: se calcula al compilar',
    ],
    notas: '<p>Este es el inicio del capítulo III del seminario. Nuestro modelo continuo es el de la diapositiva anterior; para pasarlo a discreto no usamos Euler, sino la exponencial de una matriz aumentada, que es exacta si la acción se mantiene constante durante el periodo, y eso es justo lo que pasa: el MPC manda un comando y el sistema lo sostiene 20 ms. Vale la pena leer los números: el 0.8465 de la esquina significa que en un paso la actitud solo recorre el 15 % de la distancia al comando, por eso el MPC tiene que pensar varios pasos adelante; el 0.1807 es cuánto cambia la velocidad por radián de inclinación en un paso. En z, B es la física de secundaria: un newton de empuje neto durante 20 ms. Todo esto lo calcula qd2_mpc_build al compilar el modelo del dron; a bordo no se resuelve ninguna exponencial.</p>',
  });

  // ------------------------------------------------------------ III.2 Phi y Psi por induccion
  DECK.add({
    seccion: SEC,
    titulo: 'III · Por inducción: todo el horizonte con Φ y Ψ',
    layout: 'texto',
    html: '<div class="sem"><div class="g2"><div>' +
      '<div class="eq">x(k+1) = A·x(k) + B·u(k)</div>' +
      '<div class="eq" data-paso="1">x(k+2) = A·<span class="hl">x(k+1)</span> + B·u(k+1)<br>        = A²·x(k) + AB·u(k) + B·u(k+1)</div>' +
      '<div class="eq" data-paso="2">x(k+3) = A³·x(k) + A²B·u(k) + AB·u(k+1) + B·u(k+2)</div>' +
      '<div class="eq m" data-paso="3">x(k+i) = <span class="hm">[A<sup>i</sup>]</span>·x(k) + <span class="ht">[A<sup>i−1</sup>B … AB B]</span>' + M([['Π<sub>1</sub><sup>(1,20)</sup>'], ['⋮'], ['Π<sub>i</sub><sup>(1,20)</sup>']], 1) + '·ũ(k)<br>       = <span class="hm">Φ<sub>i</sub></span>·x(k) + <span class="ht">Ψ<sub>i</sub></span>·ũ(k)</div>' +
      '</div><div data-paso="4">' +
      '<div class="eq v" style="font-size:20px">x̃(k) = Φ·x(k) + Ψ·ũ(k)</div>' +
      '<p>Φ ∈ ℝ<sup>60×3</sup> apila las A<sup>i</sup>; Ψ ∈ ℝ<sup>60×20</sup> es <b>triangular inferior por bloques</b> (el futuro no afecta al pasado). En z: Φ ∈ ℝ<sup>40×2</sup>, Ψ ∈ ℝ<sup>40×20</sup>.</p>' +
      '<p>Primer bloque con nuestros números: Φ<sub>1</sub> = A, Ψ<sub>1</sub> = [B 0 … 0] = [[0.000105], [0.0155], [0.1535]] en la columna 1.</p>' +
      '<div class="eq t" style="font-size:14px;line-height:1.35">for k = 1:N<br>  Ak = A*Ak;  Phi(bloque k,:) = Ak;<br>  for j = 1:k<br>    Gam(bloque k, j) = A^(k-j)*B;<br>  end<br>end  <span class="hg">% condensar(), Gam = Ψ</span></div>' +
      '</div></div></div>',
    pasos: 4,
    leyendas: [
      'Un paso: el modelo LTI',
      'Dos pasos: se sustituye x(k+1)',
      'Tres pasos: aparece el patrón',
      'Por inducción, con la Π del capítulo II',
      'Todo el horizonte en una sola ecuación (así está en el código)',
    ],
    notas: '<p>Es la misma deducción del seminario. Aplicando el mapa de un paso, luego otra vez sustituyendo x(k+1), y otra vez, aparece el patrón: el estado en el paso i depende de A a la i por el estado actual, más una suma de las acciones pasadas multiplicadas por potencias de A por B. Con la matriz de selección se escribe compacto: Φ_i por x(k) más Ψ_i por ũ. Apilando las 20 ecuaciones: x̃ = Φ x(k) + Ψ ũ. Ψ es triangular inferior por bloques porque una acción futura no puede cambiar un estado anterior: es causalidad. En nuestro código esas matrices se llaman Phi y Gam y se construyen con dos for anidados en la función condensar.</p>',
  });

  // ------------------------------------------------------------ III.3 de J a un QP
  DECK.add({
    seccion: SEC,
    titulo: 'III · De J a un QP: H y F se calculan fuera de línea',
    layout: 'texto',
    html: '<div class="sem"><div class="g2"><div>' +
      '<p>Sustituyendo x(k+i) = Φ<sub>i</sub>x(k) + Ψ<sub>i</sub>ũ en J, el costo queda cuadrático en ũ:</p>' +
      '<div class="eq v" style="font-size:20px">J(ũ|x(k)) = ½ ũ<sup>T</sup><b>H</b>ũ + f<sup>T</sup>ũ + cte</div>' +
      '<div class="eq" data-paso="1">H = Ψ<sup>T</sup>Q̄Ψ + R·I<sub>20</sub> + R<sub>d</sub>·D<sup>T</sup>D<br>F = Ψ<sup>T</sup>Q̄Φ<br>f = F·x(k) − R<sub>d</sub>·u<sub>prev</sub>·e<sub>1</sub></div>' +
      '<p data-paso="1" style="font-size:16px">Q̄ = diag(Q, …, Q, <span class="hm">P</span>); D = matriz de diferencias (fila 1: u(k) − u<sub>prev</sub>). En el seminario es H = 2Σ[…], F<sub>1</sub>, F<sub>2</sub>, F<sub>3</sub>: aquí F<sub>2</sub> desaparece porque trabajamos en error x − r, y F<sub>3</sub> lo hace el corrimiento θ<sub>ss</sub> del observador.</p>' +
      '</div><div>' +
      '<table class="tabla" data-paso="2"><tr><th>NÚMERO</th><th>X-Y</th><th>Z</th></tr>' +
      '<tr><td>tamaño de H</td><td class="num">20×20</td><td class="num">20×20</td></tr>' +
      '<tr><td>valores propios de H</td><td class="num">12.6 … 169</td><td class="num">0.085 … 1.09</td></tr>' +
      '<tr><td>número de condición</td><td class="num">13.4</td><td class="num">12.8</td></tr>' +
      '<tr><td>L = 1.02·λ<sub>máx</sub> (paso 1/L)</td><td class="num">172.4</td><td class="num">1.113</td></tr>' +
      '<tr><td>H(1,1), H(1,2)</td><td class="num">92.7, −37.4</td><td class="num">0.565, −0.090</td></tr>' +
      '<tr><td>LQR equivalente K</td><td class="num">[0.30 0.48 0.46]</td><td class="num">[30.9 15.9]</td></tr></table>' +
      '<div class="resumen" data-paso="3" style="margin-top:10px"><h4>OBSERVACIÓN (COMO EN EL SEMINARIO)</h4>H y F <b>no dependen</b> de x(k) ni de la referencia: se calculan al compilar. A bordo, cada 20 ms solo se calcula f = F·x(k) (60 multiplicaciones por eje) y se resuelve el QP. H es definida positiva (λ<sub>mín</sub> &gt; 0): el QP es convexo y tiene una sola solución.</div>' +
      '</div></div></div>',
    pasos: 3,
    leyendas: [
      'El costo en forma de QP: ½ ũᵀHũ + fᵀũ',
      'Nuestras H, F y f (con el término de R_d)',
      'Los números reales de las matrices',
      'H y F fuera de línea; f en línea',
    ],
    notas: '<p>Esta es la última diapositiva del seminario S2, con nuestro caso. Al sustituir la predicción en el costo, todo queda como una forma cuadrática en ũ: una H por ũ por ũ, más un término lineal f por ũ, más una constante que no importa para minimizar. La H tiene tres partes: lo que pesa el error de estado a través de Ψ, el esfuerzo R y la suavidad R_d. El seminario escribe 2 por la suma y separa F1, F2 y F3; nosotros usamos la convención de un medio, y como trabajamos en error respecto a la referencia, el término de la referencia desaparece. Los números importan para el solver: el número de condición de 13 significa que el tazón no está muy aplastado, y por eso FISTA converge bien en 40 iteraciones. La observación del seminario es la clave de por qué esto cabe en el dron: H y F se calculan una vez fuera de línea, y en vuelo solo se actualiza f con el estado medido.</p>',
  });
})();
