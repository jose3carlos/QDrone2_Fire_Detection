// 01 Agenda: el recorrido de la presentacion, una parada por seccion
(() => {
  const PARADAS = [
    { n: 'ORIGEN', c: COL.gris, sub: 'DE DONDE PARTIMOS' },
    { n: 'ARQUITECTURA', c: COL.azul, sub: 'QUIEN HABLA CON QUIEN' },
    { n: 'SIMULINK', c: COL.tinta, sub: 'BLOQUE POR BLOQUE' },
    { n: 'MISION', c: COL.teal, sub: 'EL DIAGRAMA DE FLUJO' },
    { n: 'MODOS', c: COL.ambar, sub: 'PID, CRACKHEAD, MPC' },
    { n: 'CONTROL', c: COL.morado, sub: 'LAS LEYES DE CONTROL' },
    { n: 'MPC A FONDO', c: COL.amarillo, sub: 'EL SEMINARIO, PASO A PASO' },
    { n: 'VISION', c: COL.verde, sub: 'EL MODELO YOLO' },
    { n: 'CIERRE', c: COL.rojo, sub: 'RESULTADOS Y LO QUE SIGUE' },
  ];

  function icono(px, i, x, y, t, c) {
    if (i === 2) { // mini diagrama: bloque cian, bus y bloque rojo
      px.rect(x - 9, y - 6, 9, 6, '#00cdd0'); px.box(x - 9, y - 6, 9, 6, COL.negro);
      px.rect(x + 2, y - 6, 1, 6, COL.tinta); px.line(x, y - 3, x + 1, y - 3, COL.tinta);
      px.line(x + 3, y - 3, x + 6, y - 3, COL.tinta); px.line(x + 6, y - 3, x + 6, y + 3, COL.tinta);
      px.rect(x - 7, y + 1, 9, 5, '#e20000'); px.box(x - 7, y + 1, 9, 5, COL.negro); px.line(x + 3, y + 3, x + 6, y + 3, COL.tinta);
      return;
    }
    if (i === 6) { // mini horizonte: puntos predichos y el primero resaltado
      for (let k = 0; k < 5; k++) px.rect(x - 9 + k * 4, y + 3 - k * 2, 2, 2, k === 0 ? COL.amarillo : c);
      px.line(x - 10, y + 6, x + 10, y + 6, COL.gris); return;
    }
    if (i > 6) i--;
    if (i > 2) i--;
    if (i === 0) { px.rect(x - 7, y - 3, 14, 8, COL.cafeC); px.rect(x - 7, y - 6, 14, 3, COL.cafe); px.rect(x - 1, y - 2, 3, 3, COL.amarillo); }
    else if (i === 1) { ART.pc(px, x - 9, y - 9, t, '', c); }
    else if (i === 2) { for (let k = 0; k < 3; k++) { px.box(x - 9 + k * 7, y - 3, 5, 5, c); if (k < 2) px.rect(x - 4 + k * 7, y - 1, 2, 1, c); } }
    else if (i === 3) { ART.droneSide(px, x, y - 4, t, COL.teal); ART.droneSide(px, x + 2, y + 4, t + .2, COL.ambar); }
    else if (i === 4) { px.circle(x, y, 6, c); px.arrow(x + 6, y, x + 6, y + 3, c); px.dot(x, y, c); }
    else if (i === 5) { px.rect(x - 7, y - 2, 14, 5, COL.negro); px.box(x - 7, y - 2, 14, 5, c); px.rect(x - 1, y - 1, 3, 3, c); }
    else { px.rect(x - 4, y - 8, 1, 14, COL.gris); px.rect(x - 3, y - 8, 9, 5, Math.floor(t * 2) % 2 ? c : COL.ambar); }
  }

  DECK.add({
    seccion: 'Inicio', titulo: 'El recorrido de hoy', layout: 'wide',
    puntos: [
      '<b>Origen</b>, <b>arquitectura</b> y <b>Simulink</b>: lo que nos dieron, cómo se conectan las piezas y qué bloques son originales o nuevos.',
      '<b>Misión</b> y <b>modos</b>: el diagrama de flujo estado por estado y la diferencia entre PID, crackhead y MPC a bordo.',
      '<b>Control</b>, <b>MPC a fondo</b> y <b>visión</b>: el control con datos de vuelo, el MPC como en el seminario y la cámara con YOLO.',
      '<b>Cierre</b>: el estándar del 29-nov, márgenes justos, emergencias y lo que sigue.',
    ],
    notas: '<p>El orden va de lo general a lo particular: primero de dónde partimos y cómo está armado el sistema; luego entramos al Simulink de tierra bloque por bloque, marcando qué venía del Equipo2 y qué agregamos; después qué decide la misión, luego los tres modos de vuelo, y al final las dos piezas técnicas más pesadas: el control y la visión. Cada sección tiene su botón en la barra de arriba para saltar directo. Si alguien se pierde con un término, la penúltima diapositiva es el glosario.</p>',
    escena(px, t) {
      px.clear(COL.noche); px.stars(t, 50, 9);
      const y = 78, x0 = 30, dx = 40;
      px.line(x0, y, x0 + dx * (PARADAS.length - 1), y, COL.linea, 3);
      PARADAS.forEach((p, i) => {
        const x = x0 + i * dx;
        px.panel(x - 19, y - 52, 38, 34, COL.panel, p.c);
        icono(px, i, x, y - 35, t, p.c);
        px.circle(x, y, 4, p.c, true);
        px.text(String(i + 1), x, y - 3, COL.noche, 1, 'center');
        const yl = y + (i % 2 ? 26 : 12);
        px.line(x, y + 5, x, yl - 3, p.c, 1);
        px.text(p.n, x, yl, p.c, 1, 'center');
      });
      // dron que recorre las paradas
      const s = (t * 0.06) % 1;
      const xd = x0 + s * dx * (PARADAS.length - 1);
      ART.droneTop(px, xd, y - 64 + Math.sin(t * 3) * 2, t, COL.teal);
      px.text('AVANZA CON LA FLECHA > O LA BARRA ESPACIADORA', 192, 132, COL.grisO, 1, 'center');
    },
  });
})();
