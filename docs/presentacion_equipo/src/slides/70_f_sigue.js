// 70f Cierre: lo que sigue (reporte, presentacion final y pendientes del laboratorio)
(() => {
  // Fuentes: ESTANDAR_29NOV.md:74-82 (.cal del Team3 pendiente de copiar), :151 (candado probado en R2025a, falta R2022a);
  // HALLAZGOS_PC_LAB_23NOV.md:372, 387, 414 (F0 medido 15.7 N, binario 16c924ff guardado fuera del repo);
  // INFORME_VUELO_DUAL_29NOV.md:3-6 (base para el documento del proyecto). La rubrica NO esta en el repo.
  // Vuelos del 30-nov: docs/informe_vuelos_30nov/README.md ("Antes del próximo vuelo", tomas pegadas, colocación del estándar).
  const PISO = 118, H1 = 40, H2 = 214, ZE = 34, ZR = 76;

  function doc(px, x, y, c, s) {
    px.rect(x, y, 18, 22, COL.tinta); px.rect(x + 13, y, 5, 5, COL.gris);
    for (let i = 0; i < 4; i++) px.rect(x + 3, y + 7 + i * 3, 12 - (i % 2) * 4, 1, c);
    if (s) px.text(s, x + 9, y + 25, c, 1, 'center');
  }
  function carpeta(px, x, y, s) {
    px.rect(x, y + 2, 9, 3, COL.cafeC); px.rect(x, y + 4, 26, 16, COL.cafeC); px.rect(x + 1, y + 7, 24, 12, COL.amarillo);
    px.text(s, x + 13, y + 23, COL.amarillo, 1, 'center');
  }
  function candado(px, x, y, c) {
    px.box(x + 2, y, 7, 7, c); px.rect(x, y + 5, 11, 8, c); px.rect(x + 5, y + 8, 1, 3, COL.negro);
  }

  const VIN = [
    // 0. reporte y presentacion final: el material existe; la rubrica hay que pedirla
    (px, t, st) => {
      const piezas = [['INFORME', 72, COL.azul], ['FIGURAS', 116, COL.verde], ['VIDEOS', 160, COL.morado]];
      piezas.forEach(([s, x, c], i) => {
        const k = ease.out((st - i * 0.3) / 0.6);
        if (k <= 0) return;
        doc(px, x - 9, 6, c, s);
        px.arrow(x, 39, lerp(x, 112, k), lerp(39, 52, k), c);
      });
      const kk = ease.out((st - 1.1) / 0.6);
      if (kk > 0) { doc(px, 103, 54, COL.ambar, ''); px.text('REPORTE', 112, 80, COL.ambar, 1, 'center'); }
      // la rubrica: pendiente de pedir al profesor
      px.rect(150, 54, 22, 26, COL.cafeC); px.rect(155, 52, 12, 4, COL.gris); px.rect(152, 58, 18, 20, COL.tinta);
      px.text('?', 161, 64, Math.floor(t * 2) % 2 ? COL.rojo : COL.ambar, 1, 'center');
      px.arrow(148, 66, 125, 66, COL.ambar, 2);
      px.text('RUBRICA', 161, 84, COL.ambar, 1, 'center'); px.text('PEDIRLA', 161, 94, COL.gris, 1, 'center');
    },
    // 1. copiar el .cal del Team3 al repo
    (px, t, st) => {
      ART.pc(px, 76, 14, t, 'PC LAB', COL.azul);
      carpeta(px, 146, 14, 'REPO');
      const k = ease.inout(st / 1.6), x = lerp(98, 150, k), y = 20 - Math.sin(k * Math.PI) * 10;
      doc(px, x - 2, y - 2, COL.verde, '');
      px.text('.CAL TEAM3', 128, 52, COL.verde, 1, 'center');
      px.text('+ SU MD5', 128, 62, COL.gris, 1, 'center');
      px.text('CONFIG/OPTITRACK', 128, 76, COL.grisO, 1, 'center');
    },
    // 2. antes de volar (vuelos del 30-nov): rastreo al 100 %, tomas pegadas al tubo y piezas del estandar
    (px, t, st) => {
      ART.optitrack(px, 78, 6, t); ART.optitrack(px, 170, 6, t + 0.4);
      px.text('RASTREO', 128, 8, COL.tinta, 1, 'center');
      [['DRON 1', COL.teal], ['DRON 2', COL.ambar]].forEach(([s, c], i) => {
        const y = 22 + i * 10, k = ease.out((st - i * 0.3) / 1.2);
        px.text(s, 72, y, c);
        px.box(112, y, 52, 7, COL.gris); px.rect(113, y + 1, Math.round(50 * k), 5, c);
        if (k > 0.95) px.text('100%', 168, y, COL.verde);
      });
      // tubo con una toma pegada (bien) y otra separada (la rechazada el 30-nov)
      ART.pipe(px, 76, 150, 60);
      ART.toma(px, 100, 60, t); ART.check(px, 96, 46, COL.verde);
      const k = ease.out((st - 0.8) / 0.8), tx = lerp(146, 168, k);
      ART.toma(px, tx, 60, t + 0.5);
      if (k > 0.5) { px.line(151, 56, tx - 3, 56, COL.ambar, 2); ART.cross(px, 166, 44, COL.rojo); }
      px.text('TOMAS PEGADAS AL TUBO', 128, 70, COL.ambar, 1, 'center');
      px.text('PIEZAS DEL ESTANDAR', 128, 82, COL.tinta, 1, 'center');
      px.text('ESTANDAR_29NOV.MD', 128, 92, COL.grisO, 1, 'center');
    },
    // 3. candado del crackhead: probarlo en R2022a
    (px, t, st) => {
      const x = 96, y = 14;
      px.panel(x, y, 40, 40, COL.panel, COL.naranja);
      px.text('MPC MODE', x + 20, y - 10, COL.naranja, 1, 'center');
      px.text('PID', x + 4, y + 6, COL.verde); px.text('MPC', x + 4, y + 28, COL.grisO);
      // un "fantasma" (el InitFcn) intenta bajar la palanca; el candado la detiene
      const g = Math.sin(st * 6) * (st < 2 ? 1 : 0);
      px.rect(x + 26, y + 6 + Math.round(Math.max(0, g) * 2), 6, 14, COL.naranja);
      candado(px, x + 24, y + 22, COL.amarillo);
      const gx = x + 50 + Math.round(Math.sin(t * 3) * 2);
      px.rect(gx, y + 8, 10, 10, 'rgba(238,241,251,0.35)'); px.rect(gx, y + 18, 2, 3, 'rgba(238,241,251,0.35)'); px.rect(gx + 4, y + 18, 2, 3, 'rgba(238,241,251,0.35)'); px.rect(gx + 8, y + 18, 2, 3, 'rgba(238,241,251,0.35)');
      px.dot(gx + 3, y + 11, COL.negro); px.dot(gx + 6, y + 11, COL.negro);
      px.text('INITFCN', gx + 5, y + 25, COL.gris, 1, 'center');
      px.text('R2025A', 106, 64, COL.gris); ART.check(px, 146, 64, COL.verde);
      px.text('R2022A', 106, 76, COL.ambar); px.text('?', 149, 76, Math.floor(t * 2) % 2 ? COL.rojo : COL.ambar);
    },
    // 4. F0 = 15.7 N: que el MPC compense el downwash medido
    (px, t, st) => {
      const cx = 104;
      ART.droneSide(px, cx, 12, t, COL.teal);
      for (let i = 0; i < 4; i++) for (let j = 0; j < 3; j++) px.rect(cx - 8 + j * 7 + (i % 2), 18 + ((t * 18 + i * 5 + j * 2) % 18), 1, 2, 'rgba(91,140,255,0.8)');
      ART.droneSide(px, cx, 44, t + 0.3, COL.ambar);
      px.line(cx - 16, 54, cx + 16, 54, COL.rojo, 2); px.text('-0.10', cx, 58, COL.rojo, 1, 'center');
      // barras: fuerza del chorro que cubre el feedforward
      const k = ease.out(st / 1.4), bx = 132, w = 44;
      px.text('F0', bx, 10, COL.gris);
      px.text('5.9 N USADO', bx, 22, COL.gris); px.rect(bx, 31, Math.round(w * 5.9 / 15.7 * k), 4, COL.grisO);
      px.text('15.7 N', bx, 40, COL.morado); px.rect(bx, 49, Math.round(w * k), 4, COL.morado);
      px.text('MEDIDO', bx, 57, COL.morado);
      px.text('MEDIR: R < 0.10 M?', 128, 76, COL.ambar, 1, 'center');
      px.text('CON MPC MANDANDO (OPC. 3)', 128, 86, COL.morado, 1, 'center');
      px.text('9C EN PAUSA: REHACER PRUEBAS', 128, 96, COL.gris, 1, 'center');
    },
    // 5. cierre
    (px, t, st) => {
      const k = ease.out((st - 2.4) / 0.8);
      if (k > 0) {
        px.text('DONE', 128, 16, COL.verde, 2, 'center');
        px.text('GRACIAS', 128, 40, COL.ambar, 3, 'center');
        px.text('PREGUNTAS?', 128, 72, COL.gris, 1, 'center');
      }
    },
  ];

  DECK.add({
    seccion: 'Cierre', titulo: 'Lo que sigue', layout: 'split',
    puntos: [
      'Pedir al profesor la <b>rúbrica</b> del reporte y de la presentación final (no está en el repo).',
      'Para el reporte: informes del 29 y del <span style="white-space:nowrap">30-nov</span>, ficha del estándar, figuras y 4 videos.',
      [1, 'Lab: copiar al repo el <code>.cal</code> del Team3 con su md5; hoy solo vive en la PC del lab.'],
      [2, 'Antes de volar: <b>rastreo al 100 %</b>, tomas pegadas al tubo y piezas del estándar.'],
      [3, 'Lab: probar el candado del crackhead en MATLAB R2022a con el modelo real (solo se probó en R2025a).'],
      [4, 'Propuesto: volar F0&nbsp;=&nbsp;15.7&nbsp;N con el MPC mandando (opción 3) y medir si R baja &lt; 0.10 m.'],
    ],
    pasos: 5,
    leyendas: [
      'Reporte: la rúbrica la da el profesor; el material ya está en docs/',
      'Pendiente 1: el .cal del Team3 vive solo en la PC del laboratorio',
      'Pendiente 2: rastreo al 100 %, tomas pegadas al tubo, piezas del estándar',
      'Pendiente 3: el candado del switch se probó en R2025a; falta R2022a',
      'Pendiente 4: F0 de 15.7 N, solo con el MPC mandando (opción 3)',
      'LAND ALL: R aterriza primero y luego E. DONE. ¡Gracias!',
    ],
    notas: '<p>Para cerrar, lo que falta. La rúbrica de la presentación final y del reporte la pone el profesor; no está escrita en el repositorio, así que lo primero es pedirla y armar el reporte siguiéndola punto por punto. El material ya existe: el informe técnico del 29-nov, que dice ser la base del documento del proyecto, el informe de los vuelos del 30-nov, la ficha del estándar, las figuras de cada vuelo y los cuatro videos de la interfaz.</p><p>En el laboratorio quedan varias cosas. Copiar al repositorio la calibración del Team3 con su md5, porque hoy solo vive en la PC del lab y es lo más frágil del estándar. Antes de cada vuelo, revisar en el piso que los dos drones se rastreen al 100 %: el 30-nov el dron 1 tuvo 26 y 33 cortes cortos, quizá porque el Equipo1 recalibró OptiTrack a las 18:30; si no se rastrean bien, usar la calibración más reciente. También poner las tomas pegadas al tubo, porque el 30-nov una quedó a 0.25 a 0.33 m y se rechazó, y repetir la colocación de piezas del estándar, porque con otra colocación el crackhead volvió a apilarse. Probar el candado del crackhead en MATLAB R2022a con el modelo real, porque solo se probó en R2025a sobre una copia del switch.</p><p>Y, como experimento propuesto, volar el binario del MPC con F0 = 15.7 N, que está guardado fuera del repo, pero con el MPC mandando a bordo: opción 3, pasando MPC Mode a MPC ya en el aire, nunca al despegar. En crackhead el MPC solo calcula en sombra, así que el F0 no cambia nada. Antes hay que volver a correr las pruebas, porque la Etapa 9c, la misión MPC apilada, sigue en pausa. Gracias.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.stars(t, 40, 7);
      px.rect(0, PISO, 256, 26, COL.piso); px.rect(0, PISO, 256, 1, COL.linea);
      ART.pipe(px, 0, 256, PISO + 10);
      for (const [hx, c, s] of [[H1, COL.teal, 'H1'], [H2, COL.ambar, 'H2']]) { px.rect(hx - 8, PISO, 17, 2, c); px.text(s, hx + 12, PISO + 2, c); }
      // los dos drones esperan en hover sobre su home; en el ultimo paso aterrizan (R primero, luego E)
      const kR = paso >= 5 ? ease.inout(st / 1.2) : 0, kE = paso >= 5 ? ease.inout((st - 1.0) / 1.4) : 0;
      const yR = lerp(ZR, PISO - 6, kR) + (kR ? 0 : Math.sin(t * 2.2) * 1.5);
      const yE = lerp(ZE, PISO - 6, kE) + (kE ? 0 : Math.sin(t * 1.8) * 1.5);
      ART.droneSide(px, H2, yR, kR >= 1 ? 0 : t + 0.3, COL.ambar, { label: 'R', labelColor: COL.ambar });
      ART.droneSide(px, H1, yE, kE >= 1 ? 0 : t, COL.teal, { cam: true, label: 'E', labelColor: COL.teal });
      VIN[paso](px, t, st);
    },
  });
})();
