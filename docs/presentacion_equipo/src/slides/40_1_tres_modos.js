// 40 Modos · 1) Tres modos, una pregunta: quién manda en tierra y quién a bordo
(() => {
  const MODO = [
    { n: '1 · PID', c: COL.azul, pc: 'PID_2D', apila: false, datos: '16 DATOS' },
    { n: '2 · CRACKHEAD', c: COL.naranja, pc: 'MPC', apila: true, datos: '24 DATOS' },
    { n: '3 · MPC A BORDO', c: COL.morado, pc: 'MPC', apila: true, datos: '24 DATOS' },
  ];
  const X0 = [92, 190, 288], W = 92;

  function chip(px, x, y, w, txt, c, on) {
    px.rect(x, y, w, 11, on ? COL.negro : COL.noche);
    px.box(x, y, w, 11, on ? c : COL.linea);
    px.text(txt, x + w / 2, y + 2, on ? c : COL.grisO, 1, 'center');
  }
  // separación horizontal (guard): dos drones lado a lado con una cota roja
  function iconoGuard(px, x, t) {
    ART.droneTop(px, x + 46, 30, t, COL.teal);
    ART.droneTop(px, x + 80, 30, t + 0.2, COL.ambar);
    px.line(x + 54, 30, x + 72, 30, COL.rojo);
    px.line(x + 54, 30, x + 57, 27, COL.rojo); px.line(x + 54, 30, x + 57, 33, COL.rojo);
    px.line(x + 72, 30, x + 69, 27, COL.rojo); px.line(x + 72, 30, x + 69, 33, COL.rojo);
    px.text('0.9 M', x + 63, 40, COL.rojo, 1, 'center');
    px.text('GUARD', x + 63, 50, COL.rojo, 1, 'center');
  }
  // separación vertical (apilar): uno encima del otro con Δz
  function iconoApila(px, x, t) {
    ART.droneSide(px, x + 52, 22, t, COL.teal);
    ART.droneSide(px, x + 52, 40, t + 0.3, COL.ambar);
    px.line(x + 66, 24, x + 66, 42, COL.verde);
    px.line(x + 66, 24, x + 64, 27, COL.verde); px.line(x + 66, 24, x + 68, 27, COL.verde);
    px.line(x + 66, 42, x + 64, 39, COL.verde); px.line(x + 66, 42, x + 68, 39, COL.verde);
    px.text('ΔZ', x + 70, 26, COL.verde);
    px.text('0.8', x + 70, 35, COL.verde);
    px.text('APILA', x + 60, 50, COL.verde, 1, 'center');
  }

  DECK.add({
    seccion: 'Modos',
    titulo: 'Tres modos: ¿quién manda en tierra y a bordo?',
    layout: 'wide',
    puntos: [
      'La <b>tierra</b> (Simulink en la PC) decide <i>a dónde</i> va cada dron; <b>a bordo</b>, el controlador decide <i>cómo</i> llegar.',
      [1, '<b>PID</b>: tierra <code>Dual_PID_2D</code> con guard horizontal + el PID original del Equipo2 a bordo. Opción 1.'],
      [2, '<b>CRACKHEAD</b>: tierra <code>Dual_MPC</code>, que deja apilar, + el <b>mismo</b> PID (switch en PID Backup). Opción 2.'],
      [3, '<b>MPC a bordo</b>: la misma tierra MPC; en HOVER_READY el switch pasa a MPC y manda el MPC. Opción 3.'],
    ],
    pasos: 4,
    leyendas: [
      'tierra manda la consigna; el controlador a bordo la sigue',
      'modo 1: tierra PID_2D (guard 0.9 m) + PID del Equipo2',
      'modo 2: tierra MPC (apila) + el mismo PID; el MPC solo calcula',
      'modo 3: misma tierra MPC; en HOVER_READY manda el MPC',
      'PID vs CRACKHEAD: misma ley. CRACKHEAD vs MPC: misma tierra',
    ],
    notas: '<p>Antes de comparar modos hay que separar dos preguntas. La primera es quién decide <b>a dónde</b> va cada dron: eso lo hace la tierra, el modelo de Simulink en la PC, que le manda a cada dron una consigna (x, y, z, yaw). La segunda es quién decide <b>cómo</b> llegar: eso lo hace el controlador a bordo de cada dron, que convierte el error en empuje y ángulos.</p><p>En el modo PID, a bordo vuela el PID original del Equipo2 (del curso); en tierra corre nuestra lógica de misión con el guard, montada sobre el modelo de tierra del curso. En el crackhead cambia solo la tierra: es la versión MPC, que deja apilar, pero a bordo vuela exactamente el mismo PID del Equipo2 (en el modelo se llama PIV porque la D usa la velocidad medida). En el MPC a bordo la tierra es la misma del crackhead y lo que cambia es el controlador: desde HOVER_READY manda el MPC.</p><p>Por eso el crackhead mide el efecto de la tierra (mismo controlador) y el MPC a bordo mide el efecto del controlador (misma tierra). Los números del lanzador INICIAR_DUAL.bat son 1, 2 y 3.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // ---- columna de etiquetas
      px.text('MODO:', 4, 5, COL.grisO);
      px.panel(2, 16, 84, 56, COL.fondo, COL.azulO);
      px.text('TIERRA', 6, 21, COL.azul);
      px.text('PC SIMULINK', 6, 32, COL.gris);
      px.text('A DONDE IR', 6, 43, COL.tinta);
      px.panel(2, 78, 84, 51, COL.fondo, COL.linea);
      px.text('A BORDO', 6, 83, COL.teal);
      px.text('EN EL DRON', 6, 94, COL.gris);
      px.text('COMO LLEGAR', 6, 105, COL.tinta);
      px.text('CONSIGNA', 74, 58, COL.amarillo, 1, 'right');
      px.arrow(79, 54, 79, 90, COL.amarillo, 2);
      ART.packet(px, 79, 55 + ((t * 0.7) % 1) * 32, COL.amarillo);

      // ---- columnas
      for (let i = 0; i < 3; i++) {
        const x = X0[i], m = MODO[i], vis = paso >= i + 1;
        const aT = i === paso - 1 ? ease.out(st / 0.6) : 1; // aparición
        px.text(vis ? m.n : '?', x + W / 2, 5, vis ? m.c : COL.grisO, 1, 'center');
        const borde4 = paso >= 4;
        px.panel(x, 16, W, 56, COL.fondo, borde4 && i > 0 ? COL.azul : vis ? COL.linea : COL.rejilla);
        px.panel(x, 78, W, 51, COL.fondo, borde4 && i < 2 ? COL.gris : vis ? COL.linea : COL.rejilla);
        if (!vis) { px.text('?', x + W / 2, 40, COL.linea, 2, 'center'); px.text('?', x + W / 2, 97, COL.linea, 2, 'center'); continue; }
        if (aT < 1 && Math.floor(st * 10) % 2) continue; // parpadeo breve al aparecer
        // tierra
        ART.pc(px, x + 4, 20, t + i, m.pc, COL.azul);
        if (m.apila) iconoApila(px, x, t); else iconoGuard(px, x, t);
        // consigna hacia el dron
        px.line(x + 17, 54, x + 17, 83, COL.amarillo, 2);
        ART.packet(px, x + 17, 55 + ((t * 0.7 + 0.33 * (i + 1)) % 1) * 27, COL.amarillo);
        px.text(m.datos, x + 22, 61, COL.amarillo);
        // a bordo
        let mpcManda = false;
        if (i === 2) mpcManda = paso > 3 || st > 1.6;
        ART.droneSide(px, x + 20, 89, t + i * 0.4, COL.teal);
        px.rect(x + 19, 90, 3, 1, mpcManda ? COL.morado : COL.gris); // "chip" encendido en el cuerpo
        if (i === 0) {
          chip(px, x + 44, 82, 44, 'PID', COL.gris, true);
          px.text('PIV EQUIPO2', x + 46, 111, COL.gris, 1, 'center');
          px.text('SIN MPC', x + 46, 120, COL.grisO, 1, 'center');
        } else if (i === 1) {
          chip(px, x + 44, 82, 44, 'PID', COL.gris, true);
          chip(px, x + 44, 96, 44, 'MPC ZZ', COL.morado, false);
          px.text('PID BACKUP', x + 46, 111, COL.gris, 1, 'center');
          px.text('MPC_STATUS 4', x + 46, 120, COL.grisO, 1, 'center');
        } else {
          chip(px, x + 44, 82, 44, 'PID', COL.gris, !mpcManda);
          chip(px, x + 44, 96, 44, mpcManda ? 'MPC' : 'MPC ZZ', COL.morado, mpcManda);
          if (paso === 3 && st > 1.6 && st < 2.2) px.box(x + 42, 94, 48, 15, COL.amarillo);
          px.text(mpcManda ? 'EN HOVER_READY' : 'DESPEGA EN PID', x + 46, 111, mpcManda ? COL.morado : COL.gris, 1, 'center');
          px.text(mpcManda ? 'MPC_STATUS 0' : 'MPC_STATUS 4', x + 46, 120, COL.grisO, 1, 'center');
        }
      }
      // ---- paso 4: qué es igual entre columnas vecinas
      if (paso >= 4) {
        const a = ease.out(st / 0.8);
        const c1 = X0[0] + W / 2, c2 = X0[1] + W / 2, c3 = X0[2] + W / 2;
        const y = 131;
        px.line(c1, y, lerp(c1, c2, a), y, COL.gris); px.rect(c1, y - 2, 1, 3, COL.gris); if (a > 0.95) px.rect(c2 - 1, y - 2, 1, 3, COL.gris);
        px.line(c2 + 1, y, lerp(c2 + 1, c3, a), y, COL.azul); px.rect(c2 + 1, y - 2, 1, 3, COL.azul); if (a > 0.95) px.rect(c3, y - 2, 1, 3, COL.azul);
        if (a > 0.6) {
          px.label('MISMO PID', (c1 + c2) / 2, 135, COL.gris, COL.noche, 'center');
          px.label('MISMA TIERRA', (c2 + c3) / 2, 135, COL.azul, COL.noche, 'center');
        }
      }
    },
  });
})();
