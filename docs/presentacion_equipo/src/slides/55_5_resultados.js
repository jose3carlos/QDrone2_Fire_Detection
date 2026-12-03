// 55 MPC a fondo (6/6): capitulos V y VI del seminario: resultados (vuelo y simulacion, separados) y conclusion.
(() => {
  const SEC = 'MPC a fondo';

  DECK.add({
    seccion: SEC,
    titulo: 'V · Resultados: qué está medido en vuelo y qué en simulación',
    layout: 'texto',
    html: '<div class="sem"><table class="tabla">' +
      '<tr><th>QUÉ</th><th>ANTES</th><th>DESPUÉS</th><th>FUENTE</th></tr>' +
      '<tr><td>Primer vuelo MPC (pesos agresivos, LQR equiv. 1.6 rad/m)</td><td class="num">oscila, volteo</td><td class="num">0.30 rad/m, estable</td><td><span class="hv">VUELO</span> 29-nov (vuelo_031346)</td></tr>' +
      '<tr><td>Deriva x-y en hover, dron 1</td><td class="num">0.124 m</td><td class="num">0.030 m (máx. 0.072)</td><td><span class="hv">VUELO</span> 29-nov, binario 3ca89ed2</td></tr>' +
      '<tr><td>Error z en hover (rms)</td><td class="num">—</td><td class="num">0.007 m</td><td><span class="hv">VUELO</span> 29-nov</td></tr>' +
      '<tr><td>Retardo de actitud tolerable</td><td class="num">0.15 s (PID Equipo2 ~0.15)</td><td class="num">0.25 s</td><td><span class="ht">SIMULACIÓN</span></td></tr>' +
      '<tr><td>Margen de retardo del empuje (lazo z)</td><td class="num">~25 ms con ω = 9</td><td class="num">~40 ms con ω = 6</td><td><span class="ht">SIMULACIÓN</span> 1-dic</td></tr>' +
      '<tr><td>Hundimiento bajo el chorro (14 N / 17.7 N)</td><td class="num">0.046 / 0.071 m</td><td class="num">0.029 / 0.043 m</td><td><span class="ht">SIMULACIÓN</span> 1-dic</td></tr>' +
      '<tr><td>Inclinación al despegar, z &lt; 0.25 m (40 despegues)</td><td class="num">9.9° (máx. 11.9°)</td><td class="num">7.7° (máx. 9.4°)</td><td><span class="ht">SIMULACIÓN</span> 1-dic; PID 27-30°</td></tr>' +
      '<tr><td>Pruebas automáticas de la librería</td><td class="num">—</td><td class="num">65 / 70</td><td>4 de apilado fallan desde el 29-nov</td></tr>' +
      '</table>' +
      '<div class="resumen" style="margin-top:12px"><h4>LÍMITES HONESTOS</h4>El modelo no tiene el retardo de ~0.10 s de la actitud (por eso los pesos son suaves), ni contacto de patas con el piso, ni la caída de empuje arriba de ~22 N bajo el chorro. La fase de despegue y el downwash medido aún no vuelan: Etapa 9e.</div>' +
      '</div>',
    notas: '<p>Como en el capítulo V del seminario, resultados; pero separando con cuidado lo que medimos volando de lo que solo vimos en simulación. En vuelo tenemos el volteo del primer intento y el hover del 29-nov con 3 cm de deriva media y 7 mm de error en z. En simulación tenemos los márgenes de retardo, el efecto del downwash medido y la fase de despegue. Las cuatro pruebas de apilado que fallan son de antes: con los pesos suaves, cuando el dron de arriba falla, el de abajo no escapa lo suficientemente rápido en simulación; por eso la misión apilada en MPC sigue en pausa. Los límites son importantes de decir: si alguien pregunta por qué los pesos son tan suaves, la respuesta es el retardo que el modelo no tiene.</p>',
  });
  // ------------------------------------------------------------ VI conclusion: que es estandar y que es nuestro
  DECK.add({
    seccion: SEC,
    titulo: 'VI · Conclusión: qué ya está publicado y qué aportamos',
    layout: 'texto',
    html: '<div class="sem"><div class="g2"><div>' +
      '<span class="cap">IDEAS DE CONTROL: TODAS PUBLICADAS</span>' +
      '<table class="tabla" style="font-size:14px"><tr><th>PIEZA</th><th>DÓNDE ESTÁ</th></tr>' +
      '<tr><td>MPC lineal condensado, QP de caja</td><td>seminario S1-S2; Richter, Jones y Morari 2012</td></tr>' +
      '<tr><td>FISTA + reinicio + arranque en caliente</td><td>Beck y Teboulle 2009; O\'Donoghue y Candès 2015</td></tr>' +
      '<tr><td>Observadores sin error permanente (la perturbación corre la caja)</td><td>Muske y Badgwell 2002; Pannocchia 2015; Kamel et al. 2017</td></tr>' +
      '<tr><td>Chorro del vecino predicho en el horizonte</td><td>Li et al. 2023; Chee et al. 2024; Gao et al. 2024 (a bordo)</td></tr>' +
      '<tr><td>Chorro gaussiano medido en vuelo</td><td>Jain et al. 2019; Bauersfeld et al. 2024</td></tr>' +
      '<tr><td>Despegue con inclinación limitada</td><td>práctica de autopilotos (PX4, ArduPilot)</td></tr>' +
      '<tr><td><b>MPC lineal a bordo de un QDrone 2</b></td><td><b>Borbolla-Burillo, Sotelo et al. 2024</b> (MDPI <i>Mathematics</i> 12(5) 739) y su repositorio de 2026: en cascada, la caja se recorta después</td></tr></table>' +
      '</div><div>' +
      '<div class="resumen" data-paso="1"><h4>LO NUESTRO: EXPERIMENTAL Y DE INTEGRACIÓN</h4>Las cajas <b>dentro</b> del QP (FISTA, 50 Hz a bordo); <b>dos</b> QDrone 2 con el chorro del otro en la predicción, medido en vuelo apilado: <b>~7.8 N a 0.8 m</b> (media del peso) y un techo aparente de <b>~22 N</b>; y despegue en MPC. No lo encontramos publicado en esta plataforma, pero es <b>aplicación, no un método nuevo</b>.</div>' +
      '<p data-paso="2" style="margin-top:10px"><b>Para que sea de vanguardia</b> (propuestas, sin probar):</p>' +
      '<ol data-paso="2" style="font-size:16px;line-height:1.4;margin:0;padding-left:22px">' +
      '<li><span class="hl">Tubo de downwash calibrado con predicción conformal</span>: la caja se aprieta con un margen con cobertura medible, mayor en el borde del chorro. <span class="hv">Hueco abierto</span> (provisional).</li>' +
      '<li><span class="hl">Downwash + efecto suelo adaptativos</span> (RLS + conjunto de parámetros) que aprietan las cotas al despegar bajo el chorro. <span class="ht">Combinación nueva</span>, piezas conocidas.</li></ol>' +
      '<div class="resumen" data-paso="3" style="margin-top:10px"><h4>ANTES DE CUALQUIERA</h4>Meter el retardo de ~0.10 s de la actitud en el modelo, y leer completo el artículo de MDPI 2024: es de los mismos profesores del seminario.</div>' +
      '</div></div></div>',
    pasos: 3,
    leyendas: [
      'Cada pieza de control ya tiene referencia',
      'Lo que no está publicado es la integración y los datos',
      'Dos caminos hacia un MPC nuevo',
      'Lo que hay que hacer primero',
    ],
    notas: '<p>Como el capítulo VI del seminario, conclusiones; y aquí hay que ser honestos. Buscamos a fondo en la literatura abierta y cada idea de control que usamos ya está publicada: el MPC condensado es el del seminario, FISTA tiene más de 15 años, los observadores sin error permanente son de libro, y hay al menos tres grupos que ya meten el chorro del dron vecino en la predicción del MPC, uno incluso en un microcontrolador. Y ojo: los mismos profesores del seminario ya publicaron un MPC lineal en el QDrone 2, en cascada, en MDPI Mathematics 2024, con un repositorio de 2026; ahí la caja se recorta después de resolver, no dentro del QP. Lo que no encontramos publicado en esta plataforma es: restricciones dentro del QP con FISTA a 50 Hz, dos QDrone con el chorro del otro en la predicción, nuestras mediciones del chorro (casi 8 N a 80 cm y un techo cerca de 22 N) y despegar en MPC. Eso es un buen artículo experimental, pero no un método nuevo. Si queremos un MPC de vanguardia hay dos caminos que pasaron la revisión adversarial y que no tocan el solver: un tubo calibrado con predicción conformal, que es el hueco más claro, y una versión adaptativa con efecto suelo. Una tercera idea, la envolvente de empuje, resultó ya publicada (Jain 2019, Bauersfeld 2024). Antes de cualquiera, hay que meter el retardo de la actitud al modelo y leer completo el artículo previo de MPC en QDrone 2. (Esta diapositiva se puede quitar si no se quiere hablar de publicación.)</p>',
  });
})();
