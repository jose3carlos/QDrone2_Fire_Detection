// 10 Overview: portada con el equipo, el reto y el sistema completo de un vistazo.
(() => {
  const SEC = 'Overview';
  const { fase, rnd } = U;

  // ------------------------------------------------------------------ 1. portada
  DECK.add({
    seccion: SEC, titulo: 'Drones Against Fuel Theft', kicker: 'Team 2 · Academic Minor final presentation', layout: 'full', seg: 30,
    puntos: [],
    html: `<div class="equipo">
      <div><div class="persona"><span class="r">CALIBRATION &amp; PLANNING · overview, OptiTrack, flight ops, comms</span></div>
        <div class="persona"><span class="n">Rigoberto Said Soto Quiroga</span><span class="m">A01571662</span></div>
        <div class="persona"><span class="n">Valeria Fernanda Tovar Jasso</span><span class="m">A01198917</span></div></div>
      <div><div class="persona"><span class="r">EXPLORATION &amp; COMMUNICATION · missions, coordination, tests</span></div>
        <div class="persona"><span class="n">Enrique Amir González Hernández</span><span class="m">A01178473</span></div>
        <div class="persona"><span class="n">Guillermo De La Torre Goldaracena</span><span class="m">A01286032</span></div></div>
      <div><div class="persona"><span class="r">VISION &amp; MONITORING · dataset, YOLO, geolocation, UI</span></div>
        <div class="persona"><span class="n">Ezequiel Castro Carrillo</span><span class="m">A00838479</span></div>
        <div class="persona"><span class="n">Alonso Orozco Ramos</span><span class="m">A00839421</span></div></div>
      <div><div class="persona"><span class="r">TEAM MANAGER (LEADER) · planning, integration, lab days</span></div>
        <div class="persona"><span class="n">José Carlos Cano Bárcenas</span><span class="m">A00838486</span></div></div>
    </div>`,
    notas: '<p>Team 2, final presentation of the Academic Minor: automated detection of illegal taps on fuel pipelines with two autonomous Quanser QDrone 2 drones. The talk follows our roles: Calibration &amp; Planning opens with the project overview, the lab setup and the communication backbone; Exploration &amp; Communication explains the missions; Vision &amp; Monitoring closes the technical part with the detector and the localisation.</p>',
    escena(px, t) {
      px.clear(COL.noche); px.stars(t, 80, 7);
      px.rect(0, 150, 320, 30, COL.piso); px.grid(0, 150, 320, 30, 16, COL.rejilla);
      ART.pipe(px, 196, 320, 142);
      ART.toma(px, 236, 142, t); ART.fire(px, 296, 141, t, 1.2);
      ART.optitrack(px, 214, 8, t); ART.optitrack(px, 304, 8, t + 1);
      const s = (Math.sin(t * 0.45) + 1) / 2;
      const xe = lerp(226, 300, s), ye = 44 + Math.sin(t * 2) * 2;
      U.cono(px, xe, ye + 7, xe - 26, xe + 26, 140, 'rgba(255,224,102,0.07)');
      ART.droneSide(px, xe, ye, t, COL.teal, { cam: true, label: 'EXPLORER' });
      const xr = lerp(xe, 236, 0.6), yr = 100 + Math.sin(t * 2.4) * 2;
      ART.droneSide(px, xr, yr, t + .3, COL.ambar, { label: 'RESPONDER', labelColor: COL.ambar });
      // caja de deteccion intermitente sobre la toma
      if (Math.abs(xe - 236) < 26) { U.caja(px, 230, 129, 13, 14, COL.azul, 'TAP'); }
      if (Math.abs(xe - 296) < 26) { U.caja(px, 289, 127, 15, 16, COL.naranja, 'FIRE'); }
      px.text('TEAM 2', 314, 160, COL.teal, 1, 'right'); px.text('TEC · QUANSER', 314, 170, COL.gris, 1, 'right');
    },
  });

  // ------------------------------------------------------------------ 2. el reto
  DECK.add({
    seccion: SEC, titulo: 'The challenge and what we delivered', layout: 'split', pasos: 3, seg: 35,
    puntos: [
      'Illegal taps on fuel pipelines (<b>huachicol</b>) steal fuel and can cause fires; kilometres of pipe cannot be patrolled on foot.',
      [1, 'Lab model: <b>3 × 3 m</b> OptiTrack arena, PVC pipe laid as an inverted <b>N</b>, 3D-printed <b>fires</b> and <b>valves</b>.'],
      [2, '<b>QDrone 1 (explorer)</b> inspects the route at 1.5 m and geolocates every finding; <b>QDrone 2 (responder)</b> flies to each one, hovers 3 s and marks it.'],
      [3, 'On 29 Nov, two of our dual missions were adopted as the <b>reference standard</b>: both found and visited <b>6/6</b> targets with no alerts.'],
    ],
    leyendas: ['The problem: illegal taps on a pipeline', 'Our scale model of the pipeline', 'Two drones, two jobs, one mission', 'Result: 6 of 6 anomalies, twice, screen-recorded'],
    notas: '<p>The problem: illegal valves clamped onto fuel pipelines. Our lab version is a 3 by 3 metre arena tracked by OptiTrack, a 26.7 mm PVC pipe laid out as an inverted N, and 3D-printed props: three fires and three valves. The explorer flies the N at 1.5 m with a downward-facing RealSense camera and geolocates the anomalies; the responder, at 0.75 m, goes to each one, hovers 3 s and marks it as visited. On 29 November the professor adopted two of our missions (PID and the "crackhead" mode) as the standard: both ended DONE with 6 of 6 targets detected and visited.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 0) {
        px.rect(0, 112, 256, 32, COL.cafe); for (let x = 0; x < 256; x += 9) px.rect(x, 112 + (x * 7) % 5, 4, 1, COL.cafeC);
        ART.pipe(px, 0, 256, 104);
        for (const [x, k] of [[70, 0], [150, 1], [215, 2]]) {
          ART.toma(px, x, 104, t + k);
          const f = fase(st, 0.6 + k * 0.5, 0.6);
          if (f > 0) { for (let i = 0; i < 4; i++) px.rect(x + 3, 107 + i * 2 + Math.floor(t * 6 + i) % 2, 1, 1, COL.cafe); }
        }
        ART.fire(px, 215, 103, t, 1.6 * fase(st, 2, 0.8));
        px.text('ILLEGAL TAPS = STOLEN FUEL + FIRE RISK', 128, 20, COL.ambar, 1, 'center');
        px.text('KM OF PIPE, NOBODY WATCHING', 128, 34, COL.gris, 1, 'center');
        return;
      }
      // maqueta vista desde arriba
      const M = U.mapa({ x: 8, y: 8, w: 128, h: 128 });
      U.arena(px, M); U.tubos(px, M);
      const pz = [[-1.16, -1.56, 1], [-0.52, -1.47, 0], [1.22, -1.19, 0], [-1.10, 1.37, 1], [0.30, 1.38, 0], [1.01, 1.47, 1]];
      pz.forEach(([x, y, c], i) => { if (fase(st, i * 0.15, .3) > 0 || paso > 1) { const [a, b] = M.P(x, y); U.piezaTop(px, a, b, c, t); } });
      px.text('3 X 3 M', 150, 128, COL.gris);
      if (paso >= 2) {
        const s = ((paso === 2 ? st : st + 4) * 0.06) % 1, [ex, ey] = px.along(U.ruta(px, M, 1).map(p => p), s);
        ART.droneTop(px, ex, ey, t, COL.teal);
        const i = Math.floor(((paso === 2 ? st : 99) / 2) % 6), [rx, ry] = M.P(pz[i][0], pz[i][1]);
        ART.droneTop(px, rx + 6, ry + 6, t + 1, COL.ambar);
        px.text('EXPLORER', 150, 20, COL.teal); px.text('1.5 M · CAMERA', 150, 30, COL.gris);
        px.text('· INSPECT ROUTE', 150, 40, COL.gris); px.text('· GEOLOCATE', 150, 50, COL.gris);
        px.text('RESPONDER', 150, 66, COL.ambar); px.text('0.75 M', 150, 76, COL.gris);
        px.text('· FLY TO TARGET', 150, 86, COL.gris); px.text('· HOVER 3 S, MARK', 150, 96, COL.gris);
      } else {
        px.text('PVC PIPE', 150, 30, COL.tinta); px.text('INVERTED N', 150, 40, COL.gris);
        px.text('3 FIRES', 150, 60, COL.rojo); px.text('3 TAPS (VALVES)', 150, 70, COL.rojo);
        px.text('OPTITRACK', 150, 90, COL.teal); px.text('INSTEAD OF GPS', 150, 100, COL.gris);
      }
      if (paso >= 3) {
        const f = fase(st, 0, .5);
        px.panel(146, 108, 104, 30, COL.noche, COL.verde);
        px.text('6/6 FOUND', 152, 113, COL.verde); px.text('6/6 VISITED', 152, 125, COL.verde);
        if (f < 1) px.rect(146 + 104 * f, 108, 104 * (1 - f), 30, COL.noche);
      }
    },
  });

  // ------------------------------------------------------------------ 3. el sistema de un vistazo
  const CAPAS = [
    { n: 'OPTITRACK', d: '6 IR CAMERAS · 120 HZ', c: COL.morado },
    { n: 'GROUND · SIMULINK', d: 'MISSION LOGIC · 1 KHZ', c: COL.azul },
    { n: 'DRONES · JETSON', d: 'POSITION + ATTITUDE CTRL', c: COL.teal },
    { n: 'PYTHON STATION', d: 'YOLO11N · GEOLOCATION · UI', c: COL.ambar },
  ];
  DECK.add({
    seccion: SEC, titulo: 'The whole system at a glance', layout: 'split', pasos: 3, seg: 35,
    puntos: [
      '<b>Ground</b> decides <i>where</i> each drone goes; the <b>drone</b> decides <i>how</i> to get there.',
      [1, 'Built on the course base code (1 drone, 9 fixed waypoints, no camera) <b>without editing the originals</b>: scripts copy them and add blocks.'],
      [2, '<b>~47,300 new lines</b>: web station 23.3K, MATLAB 14.7K, 3D simulator 5.1K, vision 3.5K.'],
      [3, 'Three flight modes: <b>PID</b>, <b>crackhead</b> (stacking ground logic + PID on board) and <b>onboard MPC</b>.'],
    ],
    leyendas: ['Four layers, one loop', 'What we started from', 'What we added', 'Same mission, three ways to fly it'],
    notas: '<p>Four layers. OptiTrack provides every pose. The ground Simulink model runs at 1 kHz on the lab PC; it is the only reader of OptiTrack and the brain of the mission: roles, state machine, separation and setpoints. Each drone\'s Jetson only tracks those setpoints. The Python station runs YOLO, geolocates the detections, publishes targets and serves the operator UI. We never edited the course base code: our build scripts copy it, add our blocks and export the models to five MATLAB versions. All three flight modes fly the same mission.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso <= 0) {
        CAPAS.forEach((c, i) => {
          const f = fase(st, i * 0.35, .5), y = 12 + i * 32, x = 12 - (1 - f) * 60;
          px.panel(x, y, 170, 24, COL.panel, c.c); px.text(c.n, x + 6, y + 4, c.c); px.text(c.d, x + 6, y + 14, COL.gris);
          if (i > 0 && f >= 1) { const k = (t * 1.4 + i * .3) % 1; ART.packet(px, 100, y - 6 + Math.round(k * 4), COL.amarillo); px.rect(99, y - 8, 1, 8, COL.linea); }
        });
        px.text('POSE', 250, 20, COL.morado, 1, 'right'); px.text('SETPOINT', 250, 52, COL.azul, 1, 'right'); px.text('MOTORS', 250, 84, COL.teal, 1, 'right'); px.text('TARGETS', 250, 116, COL.ambar, 1, 'right');
        return;
      }
      if (paso === 1 || paso === 2) {
        const col = [['BASE CODE', COL.gris, [['MODELS', 2], ['DRONES', 1], ['WAYPOINTS', 9], ['CAMERA', 0], ['MATLAB LINES', 880]]],
          ['OURS', COL.teal, [['NEW MODELS', 5], ['DRONES', 2], ['WAYPOINTS', 36], ['CAMERA', 1], ['NEW LINES', 47300]]]];
        col.forEach(([n, c, filas], j) => {
          if (j === 1 && paso < 2) return;
          const x = 12 + j * 124; px.panel(x, 10, 114, 124, COL.panel, c); px.text(n, x + 57, 16, c, 1, 'center');
          filas.forEach(([k, v], i) => {
            const y = 34 + i * 19; px.text(k, x + 6, y, COL.gris);
            const val = j === 1 ? Math.round(v * fase(st, .2 + i * .15, .8)) : v;
            px.text(String(val), x + 108, y, j === 1 ? COL.tinta : COL.gris, 1, 'right');
          });
        });
        return;
      }
      // paso 3: tres modos
      const modos = [['1 · PID', 'GUARD 0.9 M', 'ORIGINAL PID', COL.teal, '140.0 S'], ['2 · CRACKHEAD', 'STACKING 0.8 M', 'ORIGINAL PID', COL.ambar, '106.9 S'], ['3 · ONBOARD MPC', 'STACKING 0.8 M', 'MPC 50 HZ', COL.morado, 'EXPERIM.']];
      modos.forEach(([n, g, c, k, tt], i) => {
        const f = fase(st, i * .3, .5), y = 10 + i * 44;
        px.panel(8, y, 240, 38, COL.panel, k); px.text(n, 14, y + 5, k);
        px.text('GROUND: ' + g, 14, y + 16, COL.gris); px.text('ON BOARD: ' + c, 14, y + 26, COL.gris);
        px.text(tt, 242, y + 5, COL.tinta, 1, 'right');
        U.barra(px, 170, y + 26, 72, 4, f * (i === 0 ? 1 : i === 1 ? 0.76 : 0.8), k);
        ART.droneSide(px, 214, y + 16 + Math.sin(t * 2 + i) * 1.5, t + i, k);
      });
    },
  });
})();
