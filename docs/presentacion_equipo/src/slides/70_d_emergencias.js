// 70d Cierre: si algo sale mal (emergencias, de la mas suave a la mas dura)
(() => {
  // Fuentes: CHECKLIST_LABORATORIO.md:12-33 (abortos de emergencia); qd2_params.m:57-61 (hb_timeout 1 s,
  // t_perdida_aterrizar_s 0.2 s); ARQUITECTURA.md:158-176 (capa del operador, alertas 5-7).
  const PISO = 120, YB = PISO - 6;          // YB: altura del cuerpo cuando el dron esta apoyado
  const E0 = [100, 36], R0 = [128, 80];    // posiciones en vuelo (E a 1.55 m, R a 0.75 m; 1 m = 54 px)
  const H1 = 40, H2 = 150;                  // homes (E a la izquierda, R a la derecha, como en la arena)

  // trayectorias de cada caso: [puntos, inicio, fin] en fraccion de la animacion
  const CASOS = [
    null,
    { E: [[E0, [70, 36], [70, YB]], 0.15, 1], R: [[R0, [128, YB]], 0.05, 0.5], tit: 'ALERTA 6: LAND ALL', c: COL.ambar },
    { E: [[E0, [H1, 36], [H1, YB]], 0.05, 1], R: [[R0, [H2, 80], [H2, YB]], 0.05, 0.85], tit: 'ABORT: CADA UNO A SU HOME', c: COL.ambar },
    { E: [[E0, [73, YB]], 0.2, 0.75], R: [[R0, [H2 + 20, 80], [H2 + 20, YB]], 0.3, 1], tit: 'ALERTA 2: SIN RASTREO', c: COL.rojo },
    { E: [[E0, [E0[0], YB]], 0.12, 0.42], R: [[R0, [R0[0], YB]], 0.12, 0.3], tit: 'ALERTA 5: SIN MOTORES', c: COL.rojo },
  ];

  function mover(px, def, u, caida) {
    const [pts, a, b] = def; let k = clamp((u - a) / (b - a), 0, 1);
    k = caida ? k * k : ease.inout(k);
    return { p: px.along(pts, k), k, pts };
  }

  function consola(px, t, paso, st) {
    const x = 196;
    px.panel(x - 4, 2, 256 - x + 2, 140, COL.fondo, COL.linea);
    px.text('SIMULINK', x, 6, COL.azul);
    const sw = (y, nombre, abajo, act) => {
      px.rect(x, y, 7, 13, COL.negro); px.box(x, y, 7, 13, act ? COL.ambar : COL.grisO);
      px.rect(x + 1, abajo ? y + 7 : y + 1, 5, 5, act ? COL.ambar : COL.gris);
      px.text(nombre, x + 11, y + 3, act ? COL.ambar : COL.tinta);
      px.text(abajo ? 'ABAJO' : 'ARRIBA', x + 11, y + 11, abajo ? COL.ambar : COL.grisO);
    };
    sw(17, 'ARM', false, false);
    const tlAbajo = paso === 1 && st > 0.15;
    sw(38, 'T/LAND', tlAbajo, paso === 1);
    // E-STOP: boton rojo
    const pres = paso === 4 && st > 0.1;
    px.circle(x + 4, 66, 5, pres ? COL.naranja : COL.rojo, true); px.circle(x + 4, 66, 6, paso === 4 ? COL.ambar : COL.grisO);
    if (!pres) px.rect(x + 1, 63, 3, 1, 'rgba(255,255,255,0.5)');
    px.text('E-STOP', x + 13, 63, paso === 4 ? COL.rojo : COL.tinta);
    px.rect(x - 2, 80, 58, 1, COL.linea);
    px.text('ESTACION', x, 85, COL.verde);
    const bt = (y, s, act) => { px.rect(x, y, 54, 11, act ? COL.ambar : COL.panel); px.box(x, y, 54, 11, act ? COL.ambar : COL.linea); px.text(s, x + 27, y + 2, act ? COL.negro : COL.tinta, 1, 'center'); };
    bt(96, 'LAND ALL', false);
    bt(110, 'ABORT/RTH', paso === 2);
    if (paso === 2 && st < 0.6) px.label('CONFIRMAR', x + 27, 127, COL.amarillo, COL.negro, 'center');
    // corazon del heartbeat de Python (se detiene si la estacion se cae)
    const late = paso === 3 ? false : Math.floor(t * 2) % 2 === 0;
    const hx = x + 2, hy = 128;
    px.rect(hx, hy, 2, 2, COL.rojo); px.rect(hx + 3, hy, 2, 2, COL.rojo); px.rect(hx, hy + 2, 5, 2, COL.rojo); px.rect(hx + 1, hy + 4, 3, 1, COL.rojo); px.dot(hx + 2, hy + 5, COL.rojo);
    if (late) px.box(hx - 1, hy - 1, 7, 8, 'rgba(255,77,94,0.5)');
    px.text('HB 1 S', x + 10, hy, COL.gris);
    // mano que acciona el control del paso
    const objetivo = { 1: [x + 3, 50], 2: [x + 50, 116], 4: [x + 4, 72] }[paso];
    if (objetivo) {
      const k = ease.out(st / 0.5), [hx2, hy2] = [objetivo[0] + 10 * (1 - k), objetivo[1] + 10 * (1 - k)];
      px.rect(hx2, hy2, 3, 6, COL.cafeC); px.rect(hx2 - 1, hy2 + 5, 6, 5, COL.cafeC);
    }
  }

  DECK.add({
    seccion: 'Cierre', titulo: 'Si algo sale mal: el botón rojo', layout: 'split',
    puntos: [
      'De la opción más suave a la más dura. <b>Nunca</b> bajes Arm para aterrizar ni detengas la tierra con un dron en el aire.',
      [1, '<b>Takeoff/Land abajo</b> = LAND ALL ordenado (alerta 6): R baja primero y E se aparta. Funciona sin Python.'],
      [2, 'En la estación, <b>ABORT/RTH</b> regresa a cada dron a su home y <b>LAND ALL</b> los baja donde están; ambos piden confirmar.'],
      [3, 'Automático: sin heartbeat &gt; 1 s, PAUSED. Sin OptiTrack &gt; 0.2 s, ese dron aterriza y el otro se aparta.'],
      [4, '<b>E-STOP</b> corta los motores de los dos al instante y <b>los drones caen</b> (alerta 5). Solo si van a golpear algo.'],
    ],
    pasos: 4,
    leyendas: [
      'Vuelo normal: los switches arriba y la estación mandando heartbeat',
      'Takeoff/Land abajo: R aterriza primero y E se aparta y luego baja',
      'ABORT/RTH en la estación: cada dron regresa a su home y aterriza',
      'E pierde OptiTrack 0.2 s: baja sin control de posición; R se aparta',
      'E-STOP: se cortan los motores y los dos drones caen',
    ],
    notas: '<p>Antes de volar, todo el equipo debe saber qué hacer si algo sale mal, y la regla es usar la capa más suave que alcance.</p><p>Si algo no se ve bien pero los drones están estables, se baja el switch Takeoff/Land en Simulink: eso es un LAND ALL ordenado, el respondedor aterriza primero y el explorador se aparta, y funciona aunque la estación de Python esté caída. Desde la estación hay dos botones con confirmación: ABORT/RTH los regresa a su home y LAND ALL los baja donde están.</p><p>Hay cosas que pasan solas: si la estación deja de mandar el heartbeat más de 1 s, la misión se queda en PAUSED en hover y no reanuda sola; si OptiTrack pierde a un dron más de 0.2 s, ese dron baja sin control de posición (deriva unos 50 cm) y el otro se aparta, regresa y aterriza.</p><p>El E-STOP es el último recurso: corta los motores de los dos y los drones caen. Y nunca se baja Arm para aterrizar ni se detiene el modelo de tierra con drones en el aire: a bordo eso es un error y el dron puede caer.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // arena vista de lado
      px.rect(0, PISO, 192, 24, COL.piso); px.rect(0, PISO, 192, 1, COL.linea);
      for (const [hx, c, s] of [[H1, COL.teal, 'H1'], [H2, COL.ambar, 'H2']]) { px.rect(hx - 8, PISO, 17, 2, c); px.text(s, hx, PISO + 6, c, 1, 'center'); }
      ART.optitrack(px, 3, 3, t); ART.optitrack(px, 178, 3, t + 1);
      consola(px, t, paso, st);
      const u = clamp(st / 3.6, 0, 1);
      if (paso === 0) {
        const ex = E0[0] + Math.sin(t * 0.8) * 6;
        ART.droneSide(px, ex, E0[1], t, COL.teal, { cam: true, label: 'E', labelColor: COL.teal });
        ART.droneSide(px, R0[0], R0[1] + Math.sin(t * 2) * 1, t + 0.3, COL.ambar, { label: 'R', labelColor: COL.ambar });
        px.label('MISSION', 96, 5, COL.verde, COL.negro, 'center');
        return;
      }
      const C = CASOS[paso];
      const caida = paso === 4;
      const e = mover(px, C.E, u, caida), r = mover(px, C.R, u, caida);
      // rastro de lo que paso
      px.poly([C.E[0][0], ...C.E[0].slice(1).filter((_, i) => e.k * (C.E[0].length - 1) > i), e.p], 'rgba(58,209,197,0.55)', 2);
      px.poly([C.R[0][0], ...C.R[0].slice(1).filter((_, i) => r.k * (C.R[0].length - 1) > i), r.p], 'rgba(255,179,71,0.55)', 2);
      if (paso === 3) {
        // la camara pierde al explorador
        ART.optitrack(px, 92, 16, t); if (st < 0.6 || Math.floor(t * 3) % 2 === 0) ART.cross(px, 94, 16, COL.rojo);
        px.text('NO VE A E', 104, 17, COL.rojo);
      }
      const apagE = caida ? st > 0.12 : e.k >= 1, apagR = caida ? st > 0.12 : r.k >= 1;
      const tiltE = (paso === 3 && e.k > 0 && e.k < 1) ? Math.sin(t * 9) : (caida && e.k >= 1 ? 1 : 0);
      ART.droneSide(px, e.p[0], e.p[1], apagE ? 0 : t, COL.teal, { cam: true, label: 'E', labelColor: COL.teal, tilt: tiltE });
      ART.droneSide(px, r.p[0], r.p[1], apagR ? 0 : t + 0.3, COL.ambar, { label: 'R', labelColor: COL.ambar, tilt: caida && r.k >= 1 ? -1 : 0 });
      if (paso === 1) { px.label('1', R0[0] + 10, 96, COL.ambar); px.label('2', 76, 26, COL.teal); }
      if (caida) {
        for (const [pp, k] of [[e.p, e.k], [r.p, r.k]]) if (k >= 1) for (let i = 0; i < 5; i++) px.dot(pp[0] - 10 + i * 5, PISO - 2 - (i % 2) * 2, COL.gris);
        if (r.k >= 1) px.text('PLOP', 114, PISO + 6, COL.rojo, 1, 'center');
      }
      px.label(C.tit, 96, 5, C.c, COL.negro, 'center');
    },
  });
})();
