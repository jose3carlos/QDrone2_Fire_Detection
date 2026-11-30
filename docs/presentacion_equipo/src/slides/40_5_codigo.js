// 40 Modos · 5) Qué cambia en el código entre modos y cómo comparar sin hacer trampa (052649 vs 060324)
(() => {
  const C_PID = COL.azul, C_CR = COL.naranja, C_MPC = COL.morado;
  const FILAS = [
    ['GUARD 0.9 M', 'SIN GUARD (=0)'],
    ['Z_E 1.50 M', 'Z_E 1.55 M'],
    ['HOMES >= 1.05', 'HOMES >= 0.8'],
    ['FALLA: POSE', 'FALLA: FSM'],
    ['16 DATOS', '24 DATOS'],
  ];
  function tarjeta(px, cx, y, l1, l2, c, on = true) {
    px.rect(cx - 36, y, 72, 22, on ? COL.negro : COL.noche); px.box(cx - 36, y, 72, 22, on ? c : COL.linea);
    px.text(l1, cx, y + 4, on ? c : COL.grisO, 1, 'center'); px.text(l2, cx, y + 13, on ? COL.tinta : COL.grisO, 1, 'center');
  }
  function barra(px, x, y, w, c, a) { px.rect(x, y, Math.max(1, Math.round(w * a)), 5, c); }

  DECK.add({
    seccion: 'Modos',
    titulo: 'Qué cambia en el código y cómo comparar',
    layout: 'wide',
    puntos: [
      'Tierra: solo el modelo PID trae el guard; en <code>qd2_mission_step</code>, <code>version &gt; 1.5</code> sube z_E y baja los homes.',
      [2, 'A bordo, el binario MPC lee el índice 23 (<code>mpc_mode</code>): 0 = crackhead (manda el PID), 1 = manda el MPC.'],
      [3, 'Trampa: comparar el MPC a bordo (06:03) con el estándar (16:45): otra calibración, otras piezas, otros homes.'],
      [4, 'Par justo, 05:26 vs 06:03 (misma tierra, binario y piezas): MPC <b>7 % más lento</b>, error z p95 de <b>8.3 a 1.2 cm</b>.'],
    ],
    pasos: 4,
    leyendas: [
      'dos modelos de tierra: version = 1 (PID_2D) o version = 2 (Dual_MPC)',
      'lo que cambia en tierra; FSM, ruta, objetivos y regreso son iguales',
      'en tierra MPC, el índice 23 separa crackhead (0) de MPC a bordo (1)',
      'vuelo MPC de la mañana: no se compara con el estándar de la tarde',
      '05:26 vs 06:03: solo cambia quién manda a bordo',
    ],
    notas: '<p>Los tres modos comparten casi todo el código: la misma máquina de estados, la misma ruta de 36 waypoints, la misma tabla de objetivos y la misma planeación del regreso. En tierra hay dos modelos. El PID_2D tiene el bloque del guard; el Dual_MPC lo sustituye por una constante "No Guard (MPC)" = 0. Además, dentro de <code>qd2_mission_step</code> el parámetro version decide con <code>version &gt; 1.5</code>: sube z_E a z_R + 0.8 = 1.55 m, acepta START con homes a 0.8 m en lugar de 1.05 m, y detecta fallas con la FSM que reporta el dron en lugar de por la pose. El paquete pasa de 16 a 24 datos porque incluye la pose y la velocidad del otro dron, el mpc_mode y una etiqueta.</p><p>Entre crackhead y MPC a bordo la tierra es idéntica: solo cambia el índice 23 que manda el switch MPC Mode.</p><p>Para comparar controladores hay que cuidar el par. El único vuelo de misión con MPC a bordo es el de las 06:03, antes de la recalibración del Team3 y con otra colocación de piezas, así que no se compara con el estándar de las 16:45. Su par justo es el de las 05:26: misma tierra, mismo binario, mismas piezas y misma ruta. Ahí el MPC hizo la misión 7 % más lenta (112.1 contra 119.7 s; el explorador recorrió la ruta 12 % más despacio), pero bajó el error de altura del explorador de 8.3 a 1.2 cm (p95). Ojo: es un vuelo por condición, con homes y baterías un poco distintos.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // ---------------- izquierda: la bifurcación en tierra
      px.panel(46, 2, 104, 13, COL.negro, COL.amarillo);
      px.text('TIERRA: VERSION', 98, 5, COL.amarillo, 1, 'center');
      px.line(98, 15, 98, 19, COL.amarillo); px.line(48, 19, 148, 19, COL.amarillo);
      px.line(48, 19, 48, 23, COL.amarillo); px.line(148, 19, 148, 23, COL.amarillo);
      px.text('1 = PID_2D', 48, 25, C_PID, 1, 'center');
      px.text('2 = DUAL_MPC', 148, 25, C_MPC, 1, 'center');
      px.rect(98, 23, 1, 112, COL.linea);
      FILAS.forEach(([a, b], i) => {
        const y = 38 + i * 11;
        const on = paso >= 1;
        const brillo = paso === 1 ? ease.out((st - i * 0.25) / 0.4) : 1;
        if (!on || brillo <= 0) { px.text('· · ·', 48, y, COL.rejilla, 1, 'center'); px.text('· · ·', 148, y, COL.rejilla, 1, 'center'); return; }
        px.text(a, 48, y, C_PID, 1, 'center');
        px.text(b, 148, y, C_MPC, 1, 'center');
      });
      // índice 23 dentro de la tierra MPC
      if (paso >= 2) {
        const a = paso === 2 ? ease.out(st / 0.6) : 1;
        px.panel(102, 94, 94, 12, COL.negro, C_MPC);
        px.text('IDX 23 MPC MODE', 149, 97, C_MPC, 1, 'center');
        px.line(130, 106, 130, 112, COL.gris); px.line(170, 106, 170, 112, COL.gris);
        if (a > 0.3) px.text('0 CRACK', 130, 115, C_CR, 1, 'center');
        if (a > 0.6) px.text('1 MPC', 172, 115, C_MPC, 1, 'center');
        px.text('BINARIO PID', 48, 97, C_PID, 1, 'center');
        px.text('MODO PID', 48, 115, C_PID, 1, 'center');
      }
      px.text('IGUAL: FSM, RUTA, REGRESO', 98, 134, COL.gris, 1, 'center');

      // ---------------- derecha: comparar sin trampa
      const X0 = 204, CX = 292;
      px.rect(X0 - 4, 0, 1, 144, COL.linea);
      px.text('COMPARAR SIN TRAMPA', CX, 3, paso >= 3 ? COL.tinta : COL.grisO, 1, 'center');
      if (paso < 3) {
        tarjeta(px, CX - 52, 26, '16:45', 'CRACKHEAD', C_CR, false);
        tarjeta(px, CX + 52, 26, '06:03', 'MPC A BORDO', C_MPC, false);
        px.text('?', CX, 34, COL.linea, 2, 'center');
        return;
      }
      // fase A: par tramposo (inclinado); fase B: par justo (nivelado)
      const fA = paso === 3 ? clamp(st / 2.2, 0, 1) : 1;
      const justo = paso >= 4 || st > 2.2;
      const k = justo ? ease.out(paso >= 4 ? 1 : (st - 2.2) / 0.8) : ease.out(st / 0.6);
      const incl = justo ? lerp(9, 0, k) : lerp(0, 9, k);          // px que baja el plato derecho
      const yb = 52;
      px.line(CX - 52, yb - incl, CX + 52, yb + incl, COL.gris); px.line(CX - 52, yb - incl + 1, CX + 52, yb + incl + 1, COL.gris);
      px.poly([[CX, yb + 1], [CX - 7, yb + 16], [CX + 7, yb + 16], [CX, yb + 1]], COL.gris);
      px.rect(CX - 12, yb + 16, 25, 2, COL.gris);
      const yl = yb - incl - 24, yr = yb + incl - 24;
      if (justo) tarjeta(px, CX - 52, yl, '05:26', 'PID BACKUP', C_CR);
      else tarjeta(px, CX - 52, yl, '16:45', 'CRACKHEAD', C_CR);
      tarjeta(px, CX + 52, yr, '06:03', 'MPC A BORDO', C_MPC);
      if (!justo) {
        if (fA > 0.3) { ART.cross(px, CX - 3, 30, COL.rojo); }
        if (fA > 0.5) px.text('OTRA CALIBRACION', CX, 74, COL.rojo, 1, 'center');
        if (fA > 0.7) px.text('OTRAS PIEZAS Y HOMES', CX, 84, COL.rojo, 1, 'center');
      } else {
        ART.check(px, CX - 3, 30, COL.verde);
        px.text('MISMA TIERRA, BINARIO', CX, 74, COL.verde, 1, 'center');
        px.text('Y PIEZAS', CX, 84, COL.verde, 1, 'center');
      }
      // números del par justo
      if (paso >= 4) {
        const a = ease.out(st / 1.2);
        px.text('START->DONE (S)', X0, 96, COL.gris);
        barra(px, X0, 105, 112.1, C_CR, a); px.text('112.1', X0 + 116, 104, C_CR);
        barra(px, X0, 112, 119.7, C_MPC, a); px.text('119.7', X0 + 124, 111, C_MPC);
        if (a > 0.9) px.text('+7%', X0 + 156, 111, COL.rojo);
        px.text('ERROR Z P95 (CM)', X0, 121, COL.gris);
        barra(px, X0, 130, 83, C_CR, a); px.text('8.3', X0 + 87, 129, C_CR);
        barra(px, X0, 137, 12, C_MPC, a); px.text('1.2', X0 + 16, 136, C_MPC);
      }
    },
  });
})();
