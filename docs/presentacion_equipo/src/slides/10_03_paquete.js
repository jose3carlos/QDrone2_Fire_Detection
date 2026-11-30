// 10 Origen · 03 El paquete original Equipo2.zip: el cofre suelta 5 objetos con su tamano real
(() => {
  const CX = 36, CY = 104;                 // cofre (esquina superior del cuerpo)
  const FX = 76, FW = 176, FH = 17;        // filas del inventario
  const filaY = i => 4 + i * 19;
  // tamanos reales (unzip -l Equipo2.zip)
  const ITEMS = [
    { n: 'DRONESTACK.SLX', s: '258 KB', ic: 'dron' },     // 258 074 B
    { n: 'MISSIONCTRL.SLX', s: '385 KB', ic: 'pc' },      // 384 737 B
    { n: 'BINARIO DRON', s: '285 KB', ic: 'chip' },       // 285 168 B
    { n: 'MOTOR_MAPPING.M', s: '645 B', ic: 'hoja' },     // 645 B, 13 lineas
    { n: '7 LOGS .MAT', s: '298 MB', ic: 'disco' },       // 298 020 024 B
  ];

  function icono(px, tipo, x, y, t) { // caja de 15x15
    if (tipo === 'dron') {
      px.rect(x + 5, y + 7, 5, 3, COL.gris); px.line(x + 2, y + 6, x + 12, y + 6, COL.gris);
      const f = Math.floor(t * 12) % 2; px.rect(x + (f ? 0 : 1), y + 4, f ? 5 : 3, 1, COL.tinta); px.rect(x + (f ? 10 : 11), y + 4, f ? 5 : 3, 1, COL.tinta);
      px.rect(x + 4, y + 10, 1, 2, COL.grisO); px.rect(x + 10, y + 10, 1, 2, COL.grisO);
    } else if (tipo === 'pc') {
      px.rect(x + 1, y + 2, 13, 9, COL.negro); px.box(x + 1, y + 2, 13, 9, COL.azul);
      px.rect(x + 3, y + 4, 6, 1, COL.azul); px.rect(x + 3, y + 6, 8, 1, COL.azul); px.rect(x + 6, y + 11, 3, 2, COL.grisO); px.rect(x + 4, y + 13, 7, 1, COL.gris);
    } else if (tipo === 'chip') {
      px.rect(x + 2, y + 2, 11, 11, COL.negro); px.box(x + 2, y + 2, 11, 11, COL.verde);
      for (let i = 0; i < 4; i++) { px.rect(x, y + 3 + i * 3, 2, 1, COL.gris); px.rect(x + 13, y + 3 + i * 3, 2, 1, COL.gris); }
      px.text('1', x + 2, y + 4, COL.verde); px.dot(x + 9, y + 6, COL.verde); px.dot(x + 10, y + 7, COL.verde);
    } else if (tipo === 'hoja') {
      px.rect(x + 2, y, 11, 15, COL.tinta); px.rect(x + 10, y, 3, 3, COL.gris);
      for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) px.dot(x + 4 + c * 2, y + 5 + r * 2, (r + c) % 2 ? COL.azulO : COL.rojo);
    } else {
      px.rect(x + 1, y + 1, 13, 13, COL.azulO); px.box(x + 1, y + 1, 13, 13, COL.azul);
      px.rect(x + 4, y + 1, 7, 4, COL.gris); px.rect(x + 3, y + 8, 9, 6, COL.tinta); px.rect(x + 4, y + 10, 7, 1, COL.grisO);
    }
  }
  function cofre(px, t, abierto) {
    const x = CX - 22, y = CY;
    px.rect(x, y + 10, 44, 20, COL.cafe); px.box(x, y + 10, 44, 20, COL.cafeC);
    px.rect(x, y + 17, 44, 2, COL.cafeC); px.rect(x + 8, y + 10, 2, 20, COL.cafeC); px.rect(x + 34, y + 10, 2, 20, COL.cafeC);
    if (abierto) {
      px.rect(x, y - 2, 44, 4, COL.cafeC); px.box(x, y - 2, 44, 4, COL.cafe); // tapa levantada
      px.rect(x + 2, y + 6, 40, 4, COL.negro);
      for (let i = 0; i < 5; i++) { const a = -0.5 + i * 0.25, L = 4 + 1.5 * Math.sin(t * 5 + i); px.line(CX + Math.sin(a) * 8, y + 4, CX + Math.sin(a) * (8 + L * 2), y + 4 - L, COL.amarillo); }
    } else {
      px.rect(x, y + 2, 44, 9, COL.cafeC); px.box(x, y + 2, 44, 9, COL.cafe);
      px.rect(CX - 3, y + 8, 7, 6, COL.amarillo); px.dot(CX, y + 11, COL.negro);
    }
  }

  DECK.add({
    seccion: 'Origen',
    titulo: 'El paquete original: Equipo2.zip',
    layout: 'split',
    puntos: [
      'Es el <b>código base del curso</b> (lo entregó el Dr. Félix), basado en el ejemplo de Quanser «QDrone 2 Position Control».',
      [1, 'Dos modelos de Simulink: uno corre <b>dentro del dron</b> y otro en la <b>PC de tierra</b>; más el binario ya compilado.'],
      [2, 'De 309.5 MB, el <b>96 %</b> son 7 logs .mat del vuelo de 1 dron del 20-nov; los modelos pesan menos de 1 MB.'],
      [3, 'Los .slx se crearon en <b>2017</b> (Quanser) y el curso los adaptó: el joystick pasó a switches («NoJoystick»).'],
      [3, 'El binario PID que voló el 29-nov es <b>el mismo, byte por byte</b> (md5 <code>00d4d46e…</code>).'],
    ],
    pasos: 3,
    leyendas: [
      'Paso 0: un zip de 303 archivos, 309.5 MB sin comprimir',
      'Paso 1: adentro, 5 piezas clave con su tamaño real',
      'Paso 2: casi todo el peso son logs de vuelo; los modelos son ligeros',
      'Paso 3: base de Quanser (2017); el binario PID voló tal cual',
    ],
    notas: '<p>Todo lo que heredamos venía en un solo zip, Equipo2.zip, que nos dieron en el curso. Tiene 303 archivos y 309.5 MB sin comprimir.</p>' +
      '<p>Lo importante son cinco piezas: el modelo del dron (QD2_DroneStack_PID_2021a), el modelo de la PC de tierra (QD2_MissionCtrl_NoJoystick_2021a), el binario ya compilado para el dron, la matriz de motores Motor_Mapping_7_Inch.m de 13 líneas y los logs del vuelo de un dron del 20 de noviembre.</p>' +
      '<p>Fíjense en los tamaños: el 96 % del zip son siete logs .mat; los dos modelos y el binario juntos pesan menos de 1 MB. Lo que mantiene al dron en el aire es chiquito en bytes, pero muy denso: todo está dibujado en bloques.</p>' +
      '<p>Los metadatos de los .slx dicen que se crearon en 2017 y la pantalla principal trae la marca del ejemplo de Quanser «Mission Control – QDrone 2 Position Control». O sea, es código base del curso basado en ese ejemplo; por ejemplo, el joystick se cambió por switches. El binario PID que volamos el 29-nov es exactamente el de este zip: tiene el mismo md5.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.stars(t, 25, 4);
      // cofre
      cofre(px, t, paso >= 1);
      px.label('EQUIPO2.ZIP', CX, 82, COL.amarillo, COL.negro, 'center');
      px.text('303 ARCHIVOS', CX, 93, COL.gris, 1, 'center');
      if (paso === 0) {
        const s = Math.sin(t * 6) > 0 ? 1 : 0; // el cofre tiembla un poco
        px.rect(CX - 24 + s, CY + 31, 48, 1, COL.linea);
        px.text('?', CX + 26, CY - 4 - s, COL.amarillo, 2);
      }
      // filas del inventario y objetos que salen volando
      if (paso >= 1) {
        ITEMS.forEach((it, i) => {
          const y = filaY(i), d = 0.15 + i * 0.35, k = paso === 1 ? ease.out((st - d) / 0.55) : 1;
          px.panel(FX, y, FW, FH, k >= 1 ? COL.panel : COL.noche, COL.linea);
          if (k <= 0) return;
          if (k < 1) { // vuelo en arco desde el cofre
            const x0 = CX - 7, y0 = CY - 6, x1 = FX + 2, y1 = y + 1;
            const x = lerp(x0, x1, k), yy = lerp(y0, y1, k) - Math.sin(Math.PI * k) * 26;
            icono(px, it.ic, x, yy, t); return;
          }
          icono(px, it.ic, FX + 2, y + 1, t);
          px.text(it.n, FX + 21, y + 5, COL.tinta);
          px.text(it.s, FX + FW - 4, y + 5, i === 4 ? COL.amarillo : COL.teal, 1, 'right');
        });
      }
      // paso 2: barra de peso (309.5 MB sin comprimir)
      if (paso >= 2) {
        const k = paso === 2 ? ease.out(st / 1.2) : 1, X0 = 76, W = 174, Y = 115;
        px.text('309.5 MB SIN COMPRIMIR', X0, 104, COL.gris);
        px.rect(X0, Y, W, 10, COL.panel); px.box(X0 - 1, Y - 1, W + 2, 12, COL.linea);
        const wm = 2, wb = Math.round(W * 0.0342), wl = Math.round(W * 0.9629 * k);
        px.rect(X0, Y, wm, 10, COL.ambar);
        px.rect(X0 + wm, Y, wb, 10, COL.grisO);
        px.rect(X0 + wm + wb, Y, Math.min(wl, W - wm - wb), 10, COL.azul);
        if (k > 0.7) px.text('LOGS 96%', X0 + wm + wb + 84, Y + 2, COL.noche, 1, 'center');
        px.line(X0 + 1, Y + 11, X0 + 1, Y + 15, COL.ambar);
        px.text('MODELOS+BINARIO 0.3%', X0, Y + 17, COL.ambar);
      }
      // paso 3: de donde viene y que se reutiliza tal cual
      if (paso >= 3) {
        const k = ease.out(st / 0.6);
        if (k > 0) {
          px.panel(2, 2, 66, 30, COL.negro, COL.gris);
          px.text('BASE', 35, 5, COL.gris, 1, 'center'); px.text('QUANSER', 35, 14, COL.tinta, 1, 'center'); px.text('2017', 35, 23, COL.amarillo, 1, 'center');
          px.line(68, 10, FX - 1, filaY(0) + 8, COL.gris, 2); px.line(68, 20, FX - 1, filaY(1) + 8, COL.gris, 2);
        }
        const k2 = ease.out((st - 0.6) / 0.6);
        if (k2 > 0) {
          px.panel(2, 40, 66, 30, COL.negro, COL.verde);
          px.text('MISMO MD5', 35, 43, COL.verde, 1, 'center'); px.text('VOLO EL', 35, 52, COL.tinta, 1, 'center'); px.text('29-NOV', 35, 61, COL.tinta, 1, 'center');
          px.line(68, 55, FX - 1, filaY(2) + 8, COL.verde, 2);
          ART.check(px, FX + FW - 46, filaY(2) + 6, COL.verde);
        }
      }
    },
  });
})();
