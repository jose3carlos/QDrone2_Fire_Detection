// 10 Origen · 02 De donde partimos: tres capas de codigo (torre de bloques)
(() => {
  const SUELO = 132;
  const BASE = { x: 10, y: 106, w: 126, h: 26 };
  // capa 3: bloques del sistema dual (caen como Tetris sobre el original)
  const DUAL = [
    { x: 10, y: 92, w: 54, t: 'SIMULINK', c: COL.azul },
    { x: 64, y: 92, w: 26, t: 'MPC', c: COL.morado },
    { x: 90, y: 92, w: 46, t: 'PYTHON', c: COL.verde },
    { x: 10, y: 78, w: 42, t: 'VISION', c: COL.naranja },
    { x: 52, y: 78, w: 42, t: 'MISION', c: COL.azul },
    { x: 94, y: 78, w: 42, t: 'JETSON', c: COL.verde },
    { x: 10, y: 64, w: 72, t: 'SIMULADORES', c: COL.teal },
    { x: 82, y: 64, w: 54, t: 'PRUEBAS', c: COL.verdeO },
  ];

  function bloque(px, x, y, w, h, fill, txt, tc = COL.noche) {
    px.rect(x, y, w, h, fill); px.rect(x, y, w, 1, 'rgba(255,255,255,0.35)'); px.box(x, y, w, h, COL.noche);
    if (txt) px.text(txt, x + w / 2, y + Math.floor((h - 7) / 2), tc, 1, 'center');
  }
  function candado(px, x, y, c) {
    px.box(x + 2, y, 5, 5, c); px.rect(x, y + 4, 9, 7, c); px.rect(x + 4, y + 6, 1, 3, COL.noche);
  }

  DECK.add({
    seccion: 'Origen',
    titulo: '¿De dónde partimos? Tres capas de código',
    layout: 'split',
    puntos: [
      'Capa 1, <b>original</b>: <code>Equipo2.zip</code>, el código base del curso (basado en el ejemplo de Quanser).',
      [1, 'Capa 2, <b>pre-proyecto</b> (19-20 nov): detector de fuego FOMO y una web en Flask. Nunca habló con el dron.'],
      [2, 'Capa 3, <b>sistema dual</b> (22-30 nov): 2 drones, misión, visión YOLO, estación Python y 3 modos de vuelo.'],
      [3, 'Regla de oro: el original <b>no se edita</b>; un script lo copia y le agrega bloques.'],
    ],
    html: '<p class="fuente" data-paso="3">Intacto en simulink_qdrone2/equipo2_original/ · copias: construir_modelos.m y construir_dron_y_sim.m · git log: 3 + 2 + 46 = 51 commits</p>',
    pasos: 3,
    leyendas: [
      'Paso 0: la base es el código del curso, y no se toca',
      'Paso 1: el pre-proyecto FOMO quedó aparte, sin enlace con el dron',
      'Paso 2: el sistema dual se construye encima del original',
      'Paso 3: los modelos nuevos se generan copiando el original por script',
    ],
    notas: '<p>Antes de explicar qué hicimos conviene separar el código en tres capas, porque en el repo conviven.</p>' +
      '<p>La base es el código original del curso: el paquete Equipo2.zip, con dos modelos de Simulink y QUARC (uno para el dron y otro para la PC) y el binario ya compilado. Está basado en el ejemplo de Quanser y vive intacto en equipo2_original.</p>' +
      '<p>La segunda capa es un pre-proyecto del 19 y 20 de noviembre: un detector de fuego FOMO en MATLAB y una versión web en Flask. Corría en la PC y nunca habló con el dron; por eso la dibujamos flotando, con el cable cortado.</p>' +
      '<p>La tercera capa es el sistema dual, del 22 al 30 de noviembre: tierra dual en Simulink, MPC, estación Python, visión, streamer en la Jetson, simuladores y pruebas. La regla de oro: el original nunca se edita; los scripts construir_modelos.m y construir_dron_y_sim.m lo copian y le agregan bloques.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.stars(t, 30, 7);
      px.rect(4, SUELO, 136, 1, COL.linea);
      // capa 1: el original cae primero
      const k0 = paso === 0 ? ease.out(st / 0.7) : 1;
      const by = Math.round(lerp(-30, BASE.y, k0));
      px.rect(BASE.x, by, BASE.w, BASE.h, COL.grisO); px.rect(BASE.x, by, BASE.w, 1, COL.gris); px.box(BASE.x, by, BASE.w, BASE.h, COL.gris);
      px.text('ORIGINAL', 60, by + 5, COL.tinta, 1, 'center');
      px.text('EQUIPO2.ZIP', 60, by + 15, COL.tinta, 1, 'center');
      if (paso > 0 || st > 0.8) {
        candado(px, 114, by + 8, COL.amarillo);
        px.text('ORIGINAL: NO SE EDITA', 73, 136, COL.amarillo, 1, 'center');
      }
      // capa 2: pre-proyecto, flotando aparte y sin enlace
      if (paso >= 1) {
        const k = paso === 1 ? ease.out(st / 0.7) : 1, bob = Math.round(Math.sin(t * 1.6) * 1.5);
        const y = Math.round(lerp(-12, 60, k)) + bob;
        px.text('PRE-PROYECTO', 199, y - 11, COL.amarillo, 1, 'center');
        bloque(px, 156, y, 86, 10, COL.amarillo, 'FOMO+FLASK');
        px.box(152, y - 4, 94, 18, 'rgba(255,224,102,0.45)');
        px.text('19-20 NOV', 199, y + 18, COL.gris, 1, 'center');
        px.text('5 COMMITS', 199, y + 28, COL.gris, 1, 'center');
        // cables cortados
        px.poly([[246, y + 5], [250, y + 5], [250, 120], [168, 120]], COL.amarillo);
        px.poly([[136, 120], [150, 120]], COL.gris);
        px.rect(150, 119, 3, 3, COL.gris); px.rect(165, 119, 3, 3, COL.amarillo);
        for (let i = 0; i < 4; i++) if (Math.sin(t * 11 + i * 2.1) > 0.2 || t === 0) px.dot(156 + i * 2 + (i % 2), 117 + ((i * 3) % 6), i % 2 ? COL.amarillo : COL.tinta);
        px.text('SIN ENLACE', 200, 124, COL.rojo, 1, 'center');
      }
      // capa 3: sistema dual
      if (paso >= 2) {
        DUAL.forEach((b, i) => {
          const d = i * 0.16, k = paso === 2 ? ease.out((st - d) / 0.45) : 1;
          if (k <= 0) return;
          const y = Math.round(lerp(-16, b.y, k));
          bloque(px, b.x, y, b.w, 14, b.c, b.t);
          if (k >= 1) for (let x = b.x + 6; x < b.x + b.w - 4; x += 14) px.rect(x, b.y + 13, 3, 2, COL.tinta); // conectores
        });
        const k = paso === 2 ? ease.out((st - 1.4) / 0.4) : 1;
        if (k > 0) {
          px.text('SISTEMA DUAL', 150, 6, COL.teal);
          px.text('22-30 NOV', 150, 16, COL.gris); px.text('46 COMMITS', 150, 26, COL.gris);
          px.arrow(148, 30, 138, 62, COL.teal, 2);
        }
      }
      // paso 3: copia por script
      if (paso >= 3) {
        const k = ease.inout(st / 1.2);
        const x = lerp(BASE.x, 24, k), y = lerp(BASE.y, 38, k), w = lerp(BASE.w, 98, k), h = lerp(BASE.h, 18, k);
        px.line(5, 119, 5, 47, COL.gris, 2); px.arrow(5, 47, 22, 47, COL.gris, 2);
        if (k < 1) px.box(x, y, w, h, COL.gris);
        else {
          px.panel(24, 38, 98, 18, COL.azulO, COL.azul);
          px.text('COPIA + NUEVO', 73, 44, COL.tinta, 1, 'center');
          px.label('CONSTRUIR_MODELOS.M', 73, 26, COL.gris, COL.negro, 'center');
          ART.check(px, 102, 114, COL.verde);
        }
      }
    },
  });
})();
