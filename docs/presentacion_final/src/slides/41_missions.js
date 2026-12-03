// 41 Missions (2): navegacion, coordinacion, repeticion del vuelo real y resultados.
(() => {
  const SEC = 'Missions';
  const { fase, mapa, arena, tubos, ruta, WP, telEn, ESTADO, piezaTop } = U;
  const PZ = [[-1.16, -1.56, 1], [-0.52, -1.47, 0], [1.22, -1.19, 0], [-1.10, 1.37, 1], [0.30, 1.38, 0], [1.01, 1.47, 1]];

  // ------------------------------------------------------------------ 9. navegacion del explorador
  DECK.add({
    seccion: SEC, titulo: 'Explorer navigation and decisions', layout: 'split', pasos: 3, seg: 40,
    puntos: [
      'Route = 7 vertices along the measured pipes, kept inside the geofence (inverted N, 7.96 m), cut into steps ≤ 0.25 m → <b>36 waypoints</b>.',
      [1, 'Next waypoint when the explorer stays <b>within 0.12 m for 0.3 s</b>; setpoints move in straight lines at ≤ 1/3 m/s inside a geofence.'],
      [2, 'The responder takes the <b>nearest</b> pending target, not the oldest: real flight at 78 s → target 6 (2.78 m) before 5 (2.82 m) and 4 (3.51 m).'],
      [3, 'Return home is planned for both: together if the straight paths stay <b>≥ 1.10 m</b> apart, otherwise one at a time. Standard PID flight: landed <b>0.07 m</b> (E) and 0.15 m (R) from home.'],
    ],
    leyendas: ['36 waypoints over the pipe', 'Advance rule: 0.12 m for 0.3 s', 'Decision: nearest target first', 'Return home without crossing'],
    notas: '<p>We capture the pipe vertices in the lab from the UI, keep the route inside the geofence, and the ground model cuts each segment into steps of at most 25 cm, giving 36 waypoints. The explorer advances after staying within 12 cm of a waypoint for 0.3 s; setpoints move in straight lines at up to a third of a metre per second. The responder\'s rule is greedy but effective: always the nearest pending target. In the real PID flight, at 78 s it picked target 6 at 2.78 m over target 5 at 2.82 m. At the end, both returns are planned so the paths never cross; the drones landed 7 and 15 cm from their homes.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const M = mapa({ x: 6, y: 6, w: 132, h: 132 });
      arena(px, M, { env: paso === 1 }); tubos(px, M);
      ruta(px, M, paso === 0 ? fase(st, 0, 2) : 1, COL.grisO);
      const nW = paso === 0 ? Math.floor(36 * fase(st, .5, 2.5)) : 36;
      WP.slice(0, nW).forEach(([x, y], i) => { const [a, b] = M.P(x, y); px.rect(a - 1, b - 1, 2, 2, i % 5 === 0 ? COL.amarillo : COL.ambar); });
      if (paso < 2) { px.text('WAYPOINTS', 150, 12, COL.gris); px.text(String(nW) + ' / 36', 150, 22, COL.ambar, 2); }
      if (paso === 1) {
        const per = 1.4, i = Math.floor(st / per) % 35, f = (st % per) / per, A = WP[i], B = WP[i + 1];
        const mv = clamp(f / .55, 0, 1), [x, y] = M.P(lerp(A[0], B[0], ease.inout(mv)), lerp(A[1], B[1], ease.inout(mv)));
        const [bx, by] = M.P(B[0], B[1]); px.circle(bx, by, Math.round(0.12 * M.k), COL.verde);
        ART.droneTop(px, x, y, t, COL.teal);
        const dwell = clamp((f - .55) / .45, 0, 1);
        px.text('DWELL', 150, 52, COL.gris); U.barra(px, 150, 62, 90, 5, dwell, COL.verde); px.text((dwell * 0.3).toFixed(2) + ' / 0.30 S', 150, 70, COL.verde);
        px.text('TOL 0.12 M', 150, 84, COL.gris); px.text('V <= 1/3 M/S', 150, 94, COL.gris); px.text('- - GEOFENCE', 150, 104, COL.grisO);
      }
      if (paso === 2) {
        PZ.forEach(([x, y, c], i) => { const [a, b] = M.P(x, y); piezaTop(px, a, b, c, t); px.text(String(i + 1), a + 4, b - 8, i < 3 ? COL.verde : COL.ambar); });
        const R = M.P(1.22, -1.19); ART.droneTop(px, R[0] - 6, R[1] + 4, t, COL.ambar);
        const opc = [[5, 2.78], [4, 2.82], [3, 3.51]];
        opc.forEach(([j, d], k) => {
          const [a, b] = M.P(PZ[j][0], PZ[j][1]), win = k === 0 && st > 1.5;
          px.line(R[0], R[1], a, b, win ? COL.verde : COL.grisO, win ? 0 : 3);
          px.text(`TARGET ${j + 1}: ${d.toFixed(2)} M`, 150, 52 + k * 12, win ? COL.verde : COL.gris);
        });
        px.text('AT 78 S, 3 PENDING', 150, 30, COL.tinta);
        if (st > 1.5) px.text('-> NEAREST: 6', 150, 96, COL.verde);
        px.text('ORDER 1-2-3-6-5-4', 150, 112, COL.ambar);
      }
      if (paso === 3) {
        const E0 = [0.99, -1.01], R0 = [0.30, 1.30], HE = [-0.92, 0.02], HR = [0.59, -0.05];
        const f = fase(st, .3, 3);
        const pe = M.P(lerp(E0[0], HE[0], f), lerp(E0[1], HE[1], f)), pr = M.P(lerp(R0[0], HR[0], fase(st, .3, 2.6)), lerp(R0[1], HR[1], fase(st, .3, 2.6)));
        const a = M.P(...E0), b = M.P(...HE), c = M.P(...R0), d = M.P(...HR);
        px.line(a[0], a[1], b[0], b[1], COL.teal, 3); px.line(c[0], c[1], d[0], d[1], COL.ambar, 3);
        px.rect(b[0] - 3, b[1] - 3, 6, 6, COL.teal); px.rect(d[0] - 3, d[1] - 3, 6, 6, COL.ambar);
        ART.droneTop(px, pe[0], pe[1], t, COL.teal); ART.droneTop(px, pr[0], pr[1], t, COL.ambar);
        px.text('MIN GAP OF PATHS', 150, 40, COL.gris); px.text('>= 1.10 M ?', 150, 50, COL.tinta);
        px.text('YES: TOGETHER', 150, 66, COL.verde); px.text('NO: ONE FIRST,', 150, 80, COL.ambar); px.text('    THE OTHER AFTER', 150, 90, COL.ambar);
      }
    },
  });

  // ------------------------------------------------------------------ 10. coordinacion: guardia vs apilado
  DECK.add({
    seccion: SEC, titulo: 'Two drones, one airspace', layout: 'split', pasos: 2, seg: 40,
    puntos: [
      '<b>PID mode</b>: a ground <b>separation guard</b> keeps ≥ 0.9 m horizontally between poses <i>and</i> setpoints; the responder waits or evades. Safe but slow: guard active <b>66 of 109 s</b>.',
      [1, '<b>Crackhead mode</b>: the responder may fly <b>under</b> the explorer if dz ≥ 0.8 m (explorer at 1.55 m). First visit at <b>15 s</b> (vs 61 s); mission <b>24 % shorter</b>.'],
      [2, 'The price: downwash. The responder sank <b>0.12–0.19 m</b> (our limit 0.10 m); with the explorer right above we measured <b>8.5 N</b> (~60 % of its weight). So homes stay ≥ 1.4 m apart and the MPC adds a feed-forward.'],
    ],
    leyendas: ['PID: horizontal separation, the responder waits', 'Crackhead: vertical stacking with dz ≥ 0.8 m', 'Stacking has a cost: the explorer\'s downwash'],
    notas: '<p>Both drones share nine square metres: that is the core of the multi-agent problem. In PID mode a ground separation guard keeps at least 0.9 m horizontally and gives the explorer priority; the responder waits or evades. In the standard PID flight the guard was active 66 of 109 seconds and the first visit came at 61 s. Crackhead mode allows stacking with 0.8 m of vertical separation: first visit at 15 s, 24 % faster overall. The cost is downwash: in the crackhead flights the responder sank 12 to 19 cm, beyond our own 10 cm limit, and on the onboard-MPC flight we measured 8.5 newtons pushing it down, about 60 % of its weight. That is why we keep homes at least 1.4 m apart and the MPC has a downwash feed-forward.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.rect(0, 130, 256, 14, COL.piso); px.grid(0, 130, 256, 14, 16, COL.rejilla);
      const Y = z => 128 - z * 62;
      if (paso === 0) {
        const xe = 60 + ((st * 18) % 160), xr = Math.min(200, Math.max(xe + 0.9 * 62, 120 + Math.sin(t) * 6));
        px.rect(xe - 0.9 * 62, 20, 0.9 * 62 * 2, 108, 'rgba(91,140,255,0.08)'); px.line(xe - 56, 20, xe - 56, 128, COL.azul, 2); px.line(xe + 56, 20, xe + 56, 128, COL.azul, 2);
        px.text('0.9 M', xe + 58, 30, COL.azul);
        ART.droneSide(px, xe, Y(1.5) - 4, t, COL.teal, { label: 'E' });
        ART.droneSide(px, Math.min(244, xr), Y(0.75) - 4, t + .4, COL.ambar, { label: xr >= 200 ? 'R WAITS' : 'R', labelColor: COL.ambar });
        px.text('GUARD 66 S / 109 S', 6, 6, COL.azul); px.text('FIRST VISIT 61 S', 6, 16, COL.gris);
        return;
      }
      const xs = 128 + Math.sin(t * .5) * 50;
      ART.droneSide(px, xs, Y(1.55) - 4, t, COL.teal, { label: 'E 1.55 M' });
      ART.droneSide(px, 128, Y(0.75) - 4 + (paso === 2 ? Math.max(0, 6 - Math.abs(xs - 128) * .3) : 0), t + .4, COL.ambar, { label: 'R 0.75 M', labelColor: COL.ambar });
      px.line(232, Y(1.55), 232, Y(0.75), COL.verde); px.text('DZ 0.8 M', 230, Y(1.15) - 3, COL.verde, 1, 'right');
      if (paso === 2) {
        for (let i = 0; i < 26; i++) { const k = (t * 1.6 + i / 26) % 1, w = 4 + k * 26; px.rect(xs - w / 2 + U.rnd(i) * w, Y(1.55) + 4 + k * 46, 1, 2, 'rgba(91,140,255,0.6)'); }
        px.text('DOWNWASH UP TO 8.5 N', 6, 6, COL.azul); px.text('R SANK 0.12-0.19 M', 6, 16, COL.rojo); px.text('MPC: FEED-FORWARD', 6, 26, COL.morado);
      } else { px.text('FIRST VISIT 15 S', 6, 6, COL.verde); px.text('MISSION 79.7 S', 6, 16, COL.gris); }
    },
  });

  // ------------------------------------------------------------------ 11. repeticion del vuelo real
  const VIS = [1, 2, 3, 6, 5, 4]; // orden de visita del vuelo 16:25
  DECK.add({
    seccion: SEC, titulo: 'Replay: the real standard mission (29 Nov, 16:25)', layout: 'split', lienzo: [384, 216], pasos: 1, seg: 50,
    puntos: [
      'Pixel replay of the <b>actual black-box telemetry</b> (recorded at 50 Hz, replayed at 6× speed): explorer, responder, every accepted detection and every target.',
      'Both take off and hover at their assigned altitudes; the explorer inspects the N and stores <b>global coordinates</b>; the responder visits each target and returns.',
      '<b>376</b> accepted observations → <b>6 targets</b> (3 fires, 3 taps), <b>6/6 visited</b>, DONE in 140 s with no alerts. Minimum horizontal separation <b>1.21 m</b>.',
      [1, 'The same flight in our operator UI (screen recording, 2 min 21 s): 3D view, 2D map with detected / assigned / visited targets, separation and state.'],
    ],
    leyendas: ['Black box → pixels: the mission exactly as it was flown', 'Operator view of the same mission'],
    capa: `<figure class="foto t" data-paso="1" style="left:28px;top:128px;width:740px;pointer-events:auto"><video src="../informe_vuelo_dual_29nov/videos/vuelo_162546_interfaz_PID.mp4" poster="${IMG.ui_pid}" controls muted playsinline preload="none" style="display:block;width:100%"></video><figcaption>Operator UI screen recording, 29 Nov 16:25 (PID). Press play; if the video file is not next to the deck, the still frame stays.</figcaption></figure>`,
    notas: '<p>Everything you see here is real data: the black box records the 64-double telemetry at 50 Hz and the station logs every accepted detection. We replay the PID standard mission at six times speed. Both drones take off, reach their altitudes and the mission starts. The orange and blue dots are individual detections already projected to the floor; when a cluster has at least three, it becomes a numbered target and is sent to Simulink; the responder, in amber, goes to the nearest one, hovers three seconds, and the target turns green. 376 observations became exactly six targets: three fires and three taps, all visited. Then both return home without crossing and land, responder first. On the next step, the same flight in our operator interface.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const T0 = -6, T1 = 146, vel = 6, ciclo = (T1 - T0) / vel + 3;
      const ts = clamp(T0 + ((st % ciclo) * vel), T0, T1);
      const M = mapa({ x: 6, y: 6, w: 204, h: 204 });
      arena(px, M, { env: true }); tubos(px, M); ruta(px, M, 1, COL.rejilla);
      const T = VUELO.tel;
      for (let i = 0; i < T.length && T[i][0] <= ts; i += 2) {
        const r = T[i]; if (r[2] == null) continue;
        const a = M.P(r[2], r[3]), b = M.P(r[5], r[6]);
        if (r[4] > .2) px.dot(a[0], a[1], 'rgba(58,209,197,0.45)');
        if (r[7] > .2) px.dot(b[0], b[1], 'rgba(255,179,71,0.45)');
      }
      for (const o of VUELO.obs) { if (o[0] > ts) break; const [a, b] = M.P(o[2], o[3]); px.dot(a, b, o[1] === 0 ? COL.naranja : COL.azul); }
      const r = telEn(ts), known = r[8] || 0, vis = r[9] || 0;
      VUELO.obj.forEach((o, k) => {
        if (k >= known) return;
        const [a, b] = M.P(o[2], o[3]), visto = VIS.indexOf(o[0]) < vis, c = visto ? COL.verde : COL.ambar;
        px.circle(a, b, 5, c); px.text(String(o[0]), a + 6, b - 11, c);
      });
      const e = M.P(r[2], r[3]), q = M.P(r[5], r[6]);
      if (r[1] === 5) px.box(e[0] - 0.74 * M.k, e[1] - 0.555 * M.k, 1.48 * M.k, 1.11 * M.k, 'rgba(255,224,102,0.5)');
      ART.droneTop(px, e[0], e[1], t, COL.teal); ART.droneTop(px, q[0], q[1], t, COL.ambar);
      const X = 220;
      px.panel(X - 4, 6, 162, 62, COL.noche, COL.linea);
      px.text(ESTADO[r[1]] || '', X, 11, COL.ambar, 2);
      px.text('T ' + (ts < 0 ? '-' : '+') + Math.abs(ts).toFixed(1) + ' S', X, 30, COL.tinta);
      px.text('REPLAY 6X', 374, 30, COL.grisO, 1, 'right');
      px.text('TARGETS ' + known + '/6', X, 42, COL.ambar); px.text('VISITED ' + vis + '/6', X + 82, 42, COL.verde);
      px.text('OBS ' + VUELO.obs.filter(o => o[0] <= ts).length, X, 54, COL.gris);
      px.text('DIST H ' + (r[10] != null ? r[10].toFixed(2) : '-') + ' M', X + 82, 54, COL.azul);
      px.text('ALTITUDE (M)', X, 80, COL.gris);
      const box = { x: X + 16, y: 92, w: 136, h: 70 };
      const s1 = [], s2 = [];
      for (let i = 0; i < T.length; i += 4) { if (T[i][0] > ts) break; if (T[i][4] != null) s1.push([T[i][0], T[i][4]]); if (T[i][7] != null) s2.push([T[i][0], T[i][7]]); }
      ART.plot(px, box, [T0, T1], [0, 1.8], [{ pts: s1, color: COL.teal }, { pts: s2, color: COL.ambar }], { yticks: [0, 0.75, 1.5], yfmt: v => v.toFixed(2) });
      px.text('E', box.x + box.w + 3, box.y + 12, COL.teal); px.text('R', box.x + box.w + 3, box.y + 38, COL.ambar);
      px.text('TIME ->', box.x + box.w, box.y + box.h + 4, COL.grisO, 1, 'right');
      px.dot(X + 2, 190, COL.naranja); px.text('FIRE OBS', X + 6, 187, COL.gris);
      px.dot(X + 72, 190, COL.azul); px.text('TAP OBS', X + 76, 187, COL.gris);
      px.circle(X + 3, 202, 3, COL.ambar); px.text('PENDING', X + 9, 199, COL.gris);
      px.circle(X + 73, 202, 3, COL.verde); px.text('VISITED', X + 79, 199, COL.gris);
    },
  });

  // ------------------------------------------------------------------ 12. resultados
  const BAR = [['START → DONE', 140.0, 106.9], ['MISSION phase', 108.9, 79.7], ['First visit', 61, 15], ['Return home', 12.8, 9.0]];
  DECK.add({
    seccion: SEC, titulo: 'Results: two standard missions, repeated', layout: 'split', pasos: 2, seg: 40,
    puntos: [
      'Both standard flights: <b>DONE, no alerts, 6/6 detected, 6/6 visited</b>, props in the same places (≤ 6.3 cm). Crackhead was <b>24 % faster</b>, almost all of it in the MISSION phase.',
      [1, 'Repeatability over PID flights: explorer xy error mean / p95 <b>0.13 / 0.32</b>, 0.14 / 0.33, 0.13 / 0.35 m; altitude p95 ≈ 5 cm.'],
      [1, '28–30 Nov: <b>9 complete missions</b> (DONE) across PID, crackhead and onboard MPC, on several prop layouts; 4 screen-recorded.'],
      [2, 'Fair controller test (same ground logic, props and route): the onboard MPC cut the explorer altitude error p95 from <b>8.3 to 1.2 cm</b>, but was 7 % slower.'],
    ],
    leyendas: ['PID vs crackhead: same props, same day', 'It works more than once', 'The controller matters for precision, the logic for speed'],
    notas: '<p>The two standard flights of 29 November used the same six props: both ended DONE with no alerts, six of six detected and visited. Crackhead was 24 % faster, almost entirely in the mission phase, because the responder does not wait for the guard: first visit at 15 instead of 61 s. Across three PID missions on two different days the explorer\'s horizontal error stayed at a mean of 13 to 14 cm, and altitude within 5 cm. We completed nine missions between 28 and 30 November. With everything else fixed, the onboard MPC cut the explorer\'s altitude error p95 from 8.3 to 1.2 cm, but was 7 % slower.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso >= 1) {
        const datos = [['02:28 PID', .13, .32], ['16:25 PID', .14, .33], ['30-11 PID', .13, .35]];
        px.text('EXPLORER XY ERROR (M)', 8, 6, COL.gris);
        datos.forEach(([n, m, p], i) => {
          const y = 22 + i * 18; px.text(n, 8, y, COL.tinta);
          U.barra(px, 70, y, 60, 6, m / .4 * fase(st, i * .2, .6), COL.teal, COL.noche); U.barra(px, 70, y + 7, 60, 2, p / .4 * fase(st, i * .2, .6), COL.grisO, COL.noche);
          px.text(m.toFixed(2) + ' / ' + p.toFixed(2), 134, y, COL.gris);
        });
        if (paso === 2) {
          px.text('ALT ERROR P95 (CM)', 8, 84, COL.gris);
          const f = fase(st, .2, 1);
          px.text('PID (SAME BIN.)', 8, 98, COL.tinta); U.barra(px, 70, 98, 8.3 * 8 * f, 6, 1, COL.ambar, COL.noche); px.text('8.3', 72 + 66 * f, 98, COL.ambar);
          px.text('ONBOARD MPC', 8, 112, COL.tinta); U.barra(px, 70, 112, 1.2 * 8 * f, 6, 1, COL.morado, COL.noche); px.text('1.2', 82, 112, COL.morado);
        }
        return;
      }
      px.text('PID', 120, 6, COL.teal); px.text('CRACKHEAD', 150, 6, COL.ambar); px.text('(S)', 248, 6, COL.gris, 1, 'right');
      BAR.forEach(([n, a, b], i) => {
        const y = 22 + i * 30, f = fase(st, i * .3, .9), k = 1.15;
        px.text(n.toUpperCase().replace('→', '->'), 8, y, COL.gris);
        px.rect(8, y + 9, a * k * f, 6, COL.teal); px.text(String(a), 12 + a * k * f, y + 9, COL.teal);
        px.rect(8, y + 17, b * k * f, 6, COL.ambar); px.text(String(b), 12 + b * k * f, y + 17, COL.ambar);
      });
      if (st > 2) { px.panel(176, 116, 74, 22, COL.noche, COL.verde); px.text('-24 %', 213, 123, COL.verde, 1, 'center'); }
    },
  });
})();
