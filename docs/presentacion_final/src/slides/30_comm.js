// 30 Communication: arquitectura de red, puertos, vectores y seguridad del enlace (version breve).
(() => {
  const SEC = 'Communication';
  const { fase } = U;
  // nodos en el lienzo wide (384x144)
  const N = {
    opt: [30, 26], pc: [230, 70], d1: [500, 34], d2: [500, 150], py: [230, 172], jet: [440, 192], ui: [60, 172],
  };
  const LINKS = [
    { a: 'opt', b: 'pc', c: COL.morado, s: 0, txt: 'CAMS 120 HZ · READ AT 100 HZ' },
    { a: 'pc', b: 'd1', c: COL.teal, s: 1, txt: ':18001  16/24 DOUBLES' },
    { a: 'pc', b: 'd2', c: COL.teal, s: 1, txt: ':18002' },
    { a: 'pc', b: 'py', c: COL.ambar, s: 2, txt: ':18700  64 UP 50 HZ / 32 DOWN 20 HZ' },
    { a: 'jet', b: 'py', c: COL.verde, s: 3, txt: ':18800 JPEG' },
    { a: 'py', b: 'ui', c: COL.azul, s: 3, txt: ':8080 WEBSOCKET' },
  ];
  DECK.add({
    seccion: SEC, titulo: 'Communication: who talks to whom', layout: 'wide', lienzo: [576, 216], pasos: 3, seg: 45,
    puntos: [
      'Simulink is the <b>TCP server</b>; drones (:18001 / :18002) and the station (:18700) connect as clients.',
      [1, 'Ground → drone: <b>16 doubles at 1 kHz</b> (pose, setpoint, triggers); 24 in MPC modes. Round trip ≈ <b>4 ms</b>.'],
      [2, '<b>64</b> telemetry doubles up at 50 Hz, <b>32</b> command doubles down at 20 Hz; acks in 72–107 ms; heartbeat lost > 1 s → <b>PAUSED</b>.'],
      [3, 'Our own video channel (Jetson JPEG, :18800), operator UI (:8080), a <b>50 Hz black box</b>; debugged a hung QUARC Target Manager (:17000).'],
    ],
    leyendas: ['One server, many clients', 'The drone link: pose + setpoint at 1 kHz', 'The bridge: telemetry up, commands down, with acks', 'Video and operator UI'],
    notas: '<p>The ground Simulink model is the TCP server: each drone connects on port 18001 or 18002, and the Python station on 18700. Each drone receives 16 doubles at 1 kHz: triggers, its OptiTrack pose, its setpoint and a timestamp; the MPC modes add the other drone\'s position and velocity, for 24. The station receives 64 telemetry doubles at 50 Hz and sends 32 command doubles at 20 Hz. A command runs only when its sequence number changes, so a stale START never launches anyone, and Simulink acknowledges it in 72 to 107 ms. If the heartbeat stops for more than a second, both drones pause in hover.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      for (const l of LINKS) {
        const A = N[l.a], B = N[l.b], on = l.s <= paso, hot = l.s === paso;
        px.line(A[0], A[1], B[0], B[1], on ? l.c : COL.rejilla, on ? 0 : 3);
        if (on) {
          const k = ((t * (hot ? 0.9 : 0.4)) + l.s * .2) % 1;
          ART.packet(px, lerp(A[0], B[0], k), lerp(A[1], B[1], k), l.c);
          if (l.s >= 2 || l.a === 'pc') ART.packet(px, lerp(B[0], A[0], (k + .5) % 1), lerp(B[1], A[1], (k + .5) % 1), COL.tinta);
          if (hot) px.label(l.txt, (A[0] + B[0]) / 2, (A[1] + B[1]) / 2 - 4, l.c, COL.negro, 'center');
        }
      }
      ART.optitrack(px, N.opt[0] - 4, N.opt[1] - 4, t); px.text('OPTITRACK', N.opt[0] + 10, N.opt[1] - 3, COL.morado);
      px.panel(N.pc[0] - 50, N.pc[1] - 14, 100, 28, COL.panel, COL.azul); px.text('SIMULINK 1 KHZ', N.pc[0], N.pc[1] - 9, COL.azul, 1, 'center'); px.text('MISSION LOGIC', N.pc[0], N.pc[1] + 2, COL.gris, 1, 'center');
      ART.droneSide(px, N.d1[0], N.d1[1] - 2, t, COL.teal, { label: 'DRONE 1' });
      ART.droneSide(px, N.d2[0], N.d2[1] - 2, t + .5, COL.ambar, { label: 'DRONE 2', labelColor: COL.ambar });
      px.panel(N.py[0] - 50, N.py[1] - 12, 100, 24, COL.panel, COL.ambar); px.text('PYTHON STATION', N.py[0], N.py[1] - 7, COL.ambar, 1, 'center'); px.text('YOLO + TARGETS', N.py[0], N.py[1] + 3, COL.gris, 1, 'center');
      ART.jetson(px, N.jet[0] - 11, N.jet[1] - 14, t, false); px.text('JETSON CAM', N.jet[0] + 16, N.jet[1] - 10, COL.verde);
      ART.pc(px, N.ui[0] - 13, N.ui[1] - 12, t, 'UI', COL.azul);
      if (paso >= 2) {
        const f = fase(st, .3, .4);
        px.panel(300, 84, 124, 40, COL.noche, COL.ambar);
        const seq = 7 + Math.floor(st / 1.5);
        px.text('CMD START SEQ ' + seq, 306, 89, COL.tinta);
        px.text((st % 1.5) > .1 ? 'ACK ' + seq + ' (72-107 MS)' : 'WAITING ACK', 306, 100, (st % 1.5) > .1 ? COL.verde : COL.grisO);
        px.text('HEARTBEAT ' + Math.floor(t * 20) % 1000, 306, 111, COL.gris);
        if (f < 1) px.rect(300, 84, 124 * (1 - f), 40, COL.noche);
      }
    },
  });
})();
