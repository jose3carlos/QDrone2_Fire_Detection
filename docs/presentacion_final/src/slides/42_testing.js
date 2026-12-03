// 42 Missions (3): pruebas, problemas resueltos y mejora del control (MPC a bordo).
(() => {
  const SEC = 'Missions';
  const { fase } = U;

  // ------------------------------------------------------------------ 13. como probamos
  const PIR = [
    { n: 'REAL DUAL FLIGHTS', d: '18 LOGGED · 9 DONE', c: COL.verde },
    { n: 'STAGED LAB CHECKLIST', d: 'STAGES 0-10 · GO / NO-GO', c: COL.teal },
    { n: 'SIL END-TO-END', d: 'REAL STATION + SIMULINK', c: COL.ambar },
    { n: '3D SIMULATOR', d: 'SYNTHETIC CAMERA + MAP', c: COL.morado },
    { n: 'UNIT + CLOSED LOOP', d: '70 MATLAB · 392 PYTHON', c: COL.azul },
  ];
  DECK.add({
    seccion: SEC, titulo: 'How we tested it', layout: 'split', pasos: 2, seg: 40,
    puntos: [
      'Bottom-up: <b>70 MATLAB</b> and <b>392 Python</b> unit and closed-loop tests, then software-in-the-loop with the <b>real station driving the real Simulink model</b>.',
      [1, 'Scenarios with <b>0, 1 and several</b> targets, random homes, lost heartbeat, lost tracking, onboard failure, ABORT / LAND ALL — each with an automatic pass / fail.'],
      [2, 'In the lab, flights escalate: dry run → single hover → dual PID → crackhead → MPC, recording a <b>black box</b> of every flight.'],
    ],
    leyendas: ['A test pyramid, from functions to flights', 'Scenarios, not just the happy path', 'Real flights, always recorded'],
    capa: `<div class="foto t" data-paso="1" style="left:28px;top:132px;width:768px;height:432px;box-sizing:border-box;padding:18px 22px"><table class="tabla" style="font-size:19px"><tr><th>Scenario (software in the loop)</th><th>Result</th></tr>
      <tr><td>0 targets, dual mission, random homes</td><td>DONE, both land at home</td></tr>
      <tr><td>1 tap at the arena edge (0.46, 1.40)</td><td>visited from the geofence, y = 1.2</td></tr>
      <tr><td>Real station + Simulink, 4 targets (PID / MPC)</td><td>4/4 · DONE 142.5 s / 96.5 s</td></tr>
      <tr><td>0–8 random targets, 6 missions</td><td>no false drone-down alert</td></tr>
      <tr><td>Tracking lost in 25 states · heartbeat lost</td><td>lands, other steps away · PAUSED → RESUME</td></tr>
      <tr><td>Drone 2 onboard failure at 45 s</td><td>alert 9 in 0.06 s; explorer stays safe and lands</td></tr>
      <tr><td>Geolocation, 36-waypoint mock</td><td>4/4 targets within 5 cm of truth</td></tr></table></div>`,
    notas: '<p>We tested from the bottom up. The mission library has 70 MATLAB tests, from unit tests of the guard and role assignment to closed-loop missions with random homes and zero to eight targets; the Python station has 392. Then software-in-the-loop: the real web station, driven like an operator, against the real-time Simulink model, with automatic pass or fail. The table shows the key scenarios: no targets, a tap at the edge, a drone failing at 45 s, and geolocation within 5 cm. Only then the lab: a staged checklist and flights that escalate in risk, each recorded in a black box.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      PIR.forEach((p, i) => {
        const k = PIR.length - 1 - i, f = fase(st, k * .25, .5), w = 120 + i * 26, y = 8 + i * 26;
        const x = 128 - w / 2;
        px.panel(x, y + (1 - f) * 10, w, 22, COL.panel, f >= 1 ? p.c : COL.linea);
        px.text(p.n, 128, y + 3 + (1 - f) * 10, p.c, 1, 'center'); px.text(p.d, 128, y + 13 + (1 - f) * 10, COL.gris, 1, 'center');
      });
      if (paso >= 1) { const k = Math.floor(t * 2) % 5; px.text('PASS', 238, 12 + 26 * 2, COL.verde, 1, 'right'); ART.check(px, 240, 64); }
      if (paso >= 2) { const y = 8 + (Math.sin(t * 2) + 1) * 2; ART.droneSide(px, 26, y + 6, t, COL.teal); ART.droneSide(px, 230, y + 6, t + .4, COL.ambar); }
    },
  });

  // ------------------------------------------------------------------ 14. problemas y arreglos
  const PROB = [
    ['Two drones swapped in OptiTrack', 'identical marker triangles (0.7 mm)', 'moved 2 markers, new 5-marker bodies', '13 dropouts → 1 in 155 s'],
    ['Responder crashed at 0.5 m', 'ground effect + −x slide on takeoff', 'responder altitude 0.75 m', 'stable takeoff'],
    ['Drone drifted out after tracking loss', 'no pose → no hover', 'tracking lost > 0.2 s → that drone lands, the other steps away', 'tested in 25 closed-loop cases'],
    ['First MPC flight flipped drone 1', 'gains 3.4× the PID, 0.10 s attitude delay', 'softer weights, take off in PID, switch at hover', 'stable hover'],
    ['MPC hover kept 0.12 m offset', '≈ 2° attitude bias of the stabiliser', 'attitude-bias estimator', '0.124 → 0.030 m'],
    ['A tap was never confirmed', 'placed 0.25–0.35 m off the pipe', 'taps must sit on the pipe (filter 0.25 m)', 'documented limit'],
  ];
  DECK.add({
    seccion: SEC, titulo: 'Problems we hit and how we fixed them', layout: 'texto', pasos: 2, seg: 40,
    puntos: [],
    html: `<table class="tabla"><tr><th>Symptom</th><th>Root cause</th><th>Fix</th><th>Evidence</th></tr>${PROB.map((p, i) => `<tr data-paso="${i < 3 ? 0 : i < 5 ? 1 : 2}"><td><b>${p[0]}</b></td><td>${p[1]}</td><td>${p[2]}</td><td class="num">${p[3]}</td></tr>`).join('')}</table>
      <p class="fuente">Every finding is dated in docs/HALLAZGOS_PC_LAB_23NOV.md and docs/INFORME_VUELO_DUAL_29NOV.md (flight logs in web/datos/vuelos/).</p>`,
    leyendas: ['Tracking, takeoff and safety', 'Control', 'Vision in the real arena'],
    notas: '<p>A summary of our troubleshooting log; every line is backed by a date, a flight and data. OptiTrack swapped our drones because their marker triangles were nearly identical. The responder crashed twice at 0.5 m because of ground effect, so it now flies at 0.75 m. After a tracking loss a drone drifted out, so now it lands and the other steps away. Our first MPC flight flipped a drone: gains 3.4 times the PID\'s against a 0.1 s attitude delay; softer weights and a PID takeoff fixed it, and a bias estimator removed a 12 cm offset. Finally, a tap placed off the pipe was rejected by our own filter, by design.</p>',
  });

  // ------------------------------------------------------------------ 15. mejora: MPC a bordo
  DECK.add({
    seccion: SEC, titulo: 'Improvement: an onboard MPC', layout: 'split', pasos: 2, seg: 35,
    puntos: [
      'Replaces only the position PID: a <b>0.4 s horizon</b> (20 steps × 20 ms), one small QP per axis at <b>50 Hz</b> with tilt and thrust limits, and only the first command is applied.',
      [1, 'Hover tuning, 29 Nov: mean xy offset <b>0.124 → 0.030 m</b> once an attitude-bias estimator was added; altitude rms 7 mm.'],
      [2, 'Since then (simulation only): velocity reference, delay compensation, wall braking and a measured-downwash feed-forward; latest library run 63/63. PID and crackhead untouched.'],
    ],
    leyendas: ['Receding horizon: predict, optimise, apply the first step', 'From flip to centimetre hover in one night', 'Final version, validated in simulation'],
    notas: '<p>The onboard MPC replaces only the position controller; the stabiliser and the safety logic are unchanged. Every 20 ms it predicts 20 steps ahead with a linear model identified from flight data, solves a small quadratic program per axis with tilt and thrust limits, applies the first command and repeats. On the night of 29 November it went from flipping a drone to hovering within 3 cm, thanks to the attitude-bias estimator. Since then we improved it in simulation: velocity reference, delay compensation, wall braking and the downwash feed-forward.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 1) {
        const v = [['04:10 SOFT WEIGHTS', .124], ['04:31 + XY OBSERVER', .13], ['04:59 + ATT. BIAS EST.', .030]];
        px.text('MEAN XY HOVER OFFSET (M)', 8, 8, COL.gris);
        v.forEach(([n, x], i) => { const y = 28 + i * 30, f = fase(st, i * .4, .7); px.text(n, 8, y, COL.tinta); U.barra(px, 8, y + 10, 200 * x / .14 * f, 8, 1, i === 2 ? COL.verde : COL.ambar, COL.noche); px.text(x.toFixed(3), 214, y + 10, i === 2 ? COL.verde : COL.ambar); });
        px.text('GOAL < 0.10 M  ·  Z RMS 0.007 M', 8, 126, COL.verde);
        return;
      }
      // horizonte deslizante
      const box = { x: 20, y: 14, w: 224, h: 100 };
      px.rect(box.x, box.y, box.w, box.h, COL.noche); px.box(box.x, box.y, box.w, box.h, COL.linea);
      const ref = x => box.y + 30 + Math.sin(x * .03) * 10;
      for (let x = 0; x < box.w; x++) px.dot(box.x + x, ref(x), COL.grisO);
      const k = (st * 20) % 120, x0 = box.x + 40 + k * .8;
      // pasado
      for (let x = box.x; x < x0; x++) px.dot(x, ref(x - box.x) + 8 * Math.exp(-(x - box.x) / 30), COL.teal);
      // prediccion N = 20
      for (let i = 0; i < 20; i++) { const xx = x0 + i * 4; if (xx < box.x + box.w) px.rect(xx, ref(xx - box.x) + 3 * Math.exp(-i / 6) - 1, 2, 2, COL.ambar); }
      px.rect(x0, box.y, 1, box.h, COL.ambar); px.rect(x0, box.y + box.h - 18, Math.min(80, box.x + box.w - x0), 1, COL.morado);
      px.text('NOW', x0 + 2, box.y + 4, COL.ambar); px.text('N = 20 X 20 MS', x0 + 2, box.y + box.h - 14, COL.morado);
      px.text('APPLY FIRST, REPEAT AT 50 HZ', 128, 126, COL.tinta, 1, 'center');
      if (paso === 2) { px.panel(140, 56, 108, 36, COL.noche, COL.morado); px.text('+ V REF', 146, 60, COL.morado); px.text('+ DELAY COMP.', 146, 70, COL.morado); px.text('+ WALL BRAKE, FF', 146, 80, COL.morado); }
    },
  });
})();
