// 60 Wrap-up: trabajo en equipo, cobertura de la rubrica con conclusiones y cierre.
(() => {
  const SEC = 'Wrap-up';
  const { fase } = U;

  // ------------------------------------------------------------------ 21. equipo
  const AREAS = [
    { n: 'CALIBRATION & PLANNING', c: COL.teal, d: ['OptiTrack, frames, network', 'lab checklist, test plan'] },
    { n: 'EXPLORATION & COMMUNICATION', c: COL.ambar, d: ['mission logic, links', 'route, coordination'] },
    { n: 'VISION & MONITORING', c: COL.morado, d: ['dataset, YOLO, geolocation', 'operator UI, black box'] },
    { n: 'TEAM MANAGER (LEADER)', c: COL.verde, d: ['planning, integration', 'lab days, standard'] },
  ];
  DECK.add({
    seccion: SEC, titulo: 'How we worked as a team', layout: 'split', lienzo: [384, 216], pasos: 2, seg: 35,
    puntos: [
      'Four areas with a clear owner each, and <b>one shared repository</b>: code, configs, flight logs and reports in the same place.',
      [1, 'Knowledge sharing: an internal <b>81-slide training deck</b> so every member can explain the whole system, a dated <b>findings log</b>, and a lab <b>checklist</b> anyone can run.'],
      [2, 'Integration happened in the lab, together: 28–30 Nov, 18 recorded flights; we flew Team 3\'s OptiTrack calibration.'],
    ],
    leyendas: ['Four areas, one system', 'Everyone can explain everything', 'Integration in the lab'],
    notas: '<p>We split the work into four areas, each with an owner, but everything lives in one repository: code, configurations, flight logs and reports. To make sure every member can explain the full system, not only their part, we wrote an internal training deck of 81 slides, kept a dated log of every finding, and wrote the lab checklist so that anyone can run a lab day. Integration was done together in the lab between 28 and 30 November, with 18 recorded flights, and in coordination with Team 3, whose OptiTrack calibration we used.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const pos = [[10, 10], [200, 10], [10, 112], [200, 112]];
      AREAS.forEach((a, i) => {
        const [x, y] = pos[i], f = fase(st, i * .25, .4);
        px.panel(x, y, 174, 94, COL.panel, f >= 1 ? a.c : COL.linea);
        px.text(a.n.replace('&', '+'), x + 87, y + 7, a.c, 1, 'center');
        px.text(a.d[0].toUpperCase(), x + 87, y + 24, COL.gris, 1, 'center'); px.text(a.d[1].toUpperCase(), x + 87, y + 36, COL.gris, 1, 'center');
        const np = i === 3 ? 1 : 2; for (let k = 0; k < np; k++) U.persona(px, x + 87 + k * 18 - (np - 1) * 9, y + 80, a.c, t, i + k);
      });
      if (paso >= 1) {
        px.circle(192, 108, 18, COL.ambar, true); px.circle(192, 108, 16, COL.noche, true); px.text('REPO', 192, 105, COL.ambar, 1, 'center');
        const k = (t * .7) % 1; pos.forEach(([x, y], i) => { const cx = x + 87, cy = y + 60; ART.packet(px, lerp(cx, 192, k), lerp(cy, 108, k), AREAS[i].c); });
      }
    },
  });

  // ------------------------------------------------------------------ 22. rubrica y conclusiones
  const RUB = [
    ['1 · Setup & flight', '10 %', 'OptiTrack 0.505 mm, frames, network, takeoff / hover / coordinated landing'],
    ['2 · Communication', '15 %', '16/24 + 64/32 doubles, cmd_seq + ack, heartbeat → PAUSED'],
    ['3 · Navigation', '15 %', '11-state machine, 36 waypoints, return without crossing'],
    ['4 · Vision', '15 %', '6/6 props in flight, 0 false positives, pose-based geolocation; mAP50 0.995 (synthetic val)'],
    ['5 · Multi-agent', '20 %', '6/6 found and visited, twice; guard vs stacking (−24 %)'],
    ['6 · Testing', '10 %', '70 + 392 tests, SIL e2e, fault injection, 18 logged flights'],
    ['7 · Teamwork', '10 %', 'four areas, shared repo, training deck, lab checklist'],
    ['8 · Documentation', '5 %', 'flight technical report, reproducible standard (git tag), architecture, lab checklist, findings log'],
  ];
  DECK.add({
    seccion: SEC, titulo: 'Conclusions', layout: 'texto', pasos: 2, seg: 40,
    puntos: [],
    html: `<div class="rub">${RUB.map(r => `<div data-paso="0"><i>${r[0]} · ${r[1]}</i>${r[2]}</div>`).join('')}</div>
      <div class="cols2" style="margin-top:16px">
        <div class="tarjeta" data-paso="1"><h4>WHAT WE LEARNED</h4>The ground logic decides the speed (stacking −24 %); the controller decides the precision (MPC altitude p95 8.3 → 1.2 cm); and physical filters plus negatives matter more than a saturated mAP.</div>
        <div class="tarjeta" data-paso="2"><h4>NEXT STEPS</h4>Label 300–500 real lab photos and retrain; measure the camera intrinsics; fly the final MPC; survey the props for a true localisation error; record external video of the flights.</div>
      </div>`,
    leyendas: ['Evidence for each rubric criterion', 'What we take away', 'What we would do next'],
    notas: '<p>To close, the evidence mapped to each criterion of the rubric: setup and calibration, the communication protocol with acknowledgements and a watchdog, an 11-state mission machine with 36 waypoints, a detector with zero false taps and pose-based geolocation, two complete multi-agent missions with six of six, a test pyramid with fault injection and 18 logged flights, our teamwork practices and the documentation. What we learned: the mission logic decides the speed, the controller decides the precision, and in vision, negatives and physical filters mattered more than a high mAP on synthetic data. Next steps: real labelled photos, measured intrinsics, the final MPC in flight and an independent survey of the props.</p>',
  });

  // ------------------------------------------------------------------ 23. gracias
  DECK.add({
    seccion: SEC, titulo: 'Thank you. Questions?', kicker: 'Team 2', layout: 'full', seg: 15,
    puntos: ['Two drones, one pipeline: <b>every tap and fire found, located and visited</b>.'],
    notas: '<p>Thank you. We are happy to take questions; the index (key I) jumps to any slide.</p>',
    escena(px, t) {
      px.clear(COL.noche); px.stars(t, 90, 11);
      px.rect(0, 150, 320, 30, COL.piso); px.grid(0, 150, 320, 30, 16, COL.rejilla);
      ART.pipe(px, 196, 320, 142);
      const pz = [[220, 1], [262, 0], [300, 1]];
      pz.forEach(([x, c], i) => { if (c) ART.toma(px, x, 142, t + i); else ART.fire(px, x, 141, t, 1); px.circle(x, 128, 5, COL.verde); });
      const k = (t * .25) % 1, xr = lerp(212, 304, k);
      ART.droneSide(px, 262 + Math.sin(t * .5) * 22, 40, t, COL.teal, { cam: true, label: 'EXPLORER' });
      ART.droneSide(px, xr, 96 + Math.sin(t * 2) * 2, t + .3, COL.ambar, { label: 'RESPONDER', labelColor: COL.ambar });
    },
  });
})();
