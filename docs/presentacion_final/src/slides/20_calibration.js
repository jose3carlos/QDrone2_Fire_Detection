// 20 Calibration: arena y OptiTrack, camara y carga util, operacion de vuelo.
(() => {
  const SEC = 'Calibration';
  const { fase } = U;

  // ------------------------------------------------------------------ 4. arena, red y OptiTrack
  DECK.add({
    seccion: SEC, titulo: 'Lab setup: network, OptiTrack and frames', layout: 'split', pasos: 3, seg: 40,
    puntos: [
      'Lab PC: <b>QUARC 4.3 + Simulink R2022a</b>. Drones on a dedicated router via an Alfa USB Wi-Fi adapter (PC .11, drones .16 / .13). GO = both answer ping.',
      [1, '<b>OptiTrack</b>: 6 IR cameras at 120 Hz. We fly the newest lab calibration (Team 3, MeanErr <b>0.505 mm</b>), check 100 % tracking on the floor, and built our own <b>5-marker rigid bodies</b>.'],
      [2, 'Both drones carried nearly identical marker triangles (<b>0.7 mm</b> apart), so Motive swapped them. We moved 2 markers (now <b>12.8 mm</b> apart) → 100 % tracking.'],
      [3, 'Motive is Y-up, the arena is Z-up: <code>x = −z<sub>M</sub>, y = −x<sub>M</sub>, z = y<sub>M</sub></code>, corrected by a measured height bias (−0.111 / −0.114 m) so z ≈ 0 on the floor.'],
    ],
    leyendas: ['Network: one router, static IPs, ping as the GO check', '6 cameras, 2 rigid bodies, 120 Hz', 'Troubleshooting: two drones that looked identical', 'Frame calibration: from Motive to the arena'],
    notas: '<p>The lab PC runs QUARC with Simulink R2022a, plus Motive for OptiTrack. The drones sit on a dedicated router reached through a USB Wi-Fi adapter, so the PC keeps internet on its internal card; GO means both drones answer ping. OptiTrack has six infrared cameras at 120 Hz; we always load the newest lab calibration, check 100 % tracking on the floor and built our own rigid bodies. Our own bug: both drones had almost the same marker triangle, 0.7 mm apart, so Motive swapped them; we moved two markers and rebuilt the rigid bodies. Finally, Motive is Y-up and the arena is Z-up, so we remap the axes and subtract a height bias measured on the floor.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 0) {
        ART.pc(px, 18, 50, t, 'LAB PC .11'); ART.router(px, 118, 56, t);
        px.text('ROUTER', 127, 74, COL.gris, 1, 'center');
        ART.droneSide(px, 214, 40, t, COL.teal, { label: 'DRONE 1 .16' });
        ART.droneSide(px, 214, 100, t + .5, COL.ambar, { label: 'DRONE 2 .13', labelColor: COL.ambar });
        px.line(46, 60, 116, 62, COL.linea); px.line(138, 62, 200, 42, COL.linea, 2); px.line(138, 64, 200, 100, COL.linea, 2);
        const k = (st * 0.8) % 1;
        if (st > .4) { const [a, b] = px.along([[46, 60], [116, 62], [200, 42]], k); ART.packet(px, a, b, COL.verde); const [c, d] = px.along([[46, 60], [116, 62], [200, 100]], (k + .5) % 1); ART.packet(px, c, d, COL.verde); }
        px.text('PING .16 OK', 18, 112, COL.verde); px.text('PING .13 OK', 18, 124, st > 1 ? COL.verde : COL.grisO);
        px.text('ALFA USB = "WI-FI 2"', 18, 136, COL.gris);
        return;
      }
      if (paso === 1) {
        const cams = [[12, 8], [124, 4], [236, 8], [12, 120], [124, 128], [236, 120]];
        px.rect(40, 40, 176, 76, COL.piso); px.grid(40, 40, 176, 76, 22, COL.rejilla);
        const d1 = [100 + Math.sin(t) * 20, 70], d2 = [160, 86 + Math.cos(t * .8) * 8];
        cams.forEach(([x, y], i) => {
          ART.optitrack(px, x, y, t + i);
          if (Math.sin(t * 5 + i) > -0.2) { px.line(x + 4, y + 4, d1[0], d1[1], 'rgba(199,125,255,0.35)', 2); px.line(x + 4, y + 4, d2[0], d2[1], 'rgba(199,125,255,0.25)', 3); }
        });
        ART.droneTop(px, d1[0], d1[1], t, COL.teal, 'D1'); ART.droneTop(px, d2[0], d2[1], t, COL.ambar, 'D2');
        px.text('MEANERR 0.505 MM', 128, 106, COL.morado, 1, 'center');
        return;
      }
      if (paso === 2) {
        // dos triangulos de marcadores
        const tri = (cx, cy, s, c, mov) => {
          const p = [[cx - 14 * s, cy + 10], [cx + 14 * s, cy + 10], [cx + (mov ? 6 : 0), cy - 14 + (mov ? 4 : 0)]];
          px.poly([...p, p[0]], COL.linea); p.forEach(q => px.circle(q[0], q[1], 2, c, true));
        };
        const f = fase(st, 1.2, .8);
        px.text('BEFORE', 64, 12, COL.rojo, 1, 'center'); px.text('AFTER', 192, 12, COL.verde, 1, 'center');
        tri(64, 50, 1, COL.teal, false); tri(64, 50, 1.0, Math.sin(t * 8) > 0 ? COL.ambar : COL.teal, false);
        px.text('0.7 MM APART', 64, 74, COL.gris, 1, 'center'); px.text('TRACKING 0-95 %', 64, 86, COL.rojo, 1, 'center');
        tri(176, 50, 1, COL.teal, false); tri(208, 50, 1, COL.ambar, f > .5);
        px.text('12.8 MM APART', 192, 74, COL.gris, 1, 'center'); px.text('TRACKING 100 %', 192, 86, f > .9 ? COL.verde : COL.grisO, 1, 'center');
        px.text('+ NEW 5-MARKER D1:', 192, 100, f > .9 ? COL.verde : COL.grisO, 1, 'center'); px.text('13 DROPOUTS -> 1', 192, 110, f > .9 ? COL.verde : COL.grisO, 1, 'center');
        px.text('ALWAYS LOAD THE NEWEST .CAL', 128, 128, COL.ambar, 1, 'center');
        return;
      }
      // paso 3: ejes Motive -> arena
      const ax = (ox, oy, ejes, tt) => { px.text(tt, ox, oy - 52, COL.tinta, 1, 'center'); ejes.forEach(([dx, dy, n, c]) => { px.arrow(ox, oy, ox + dx, oy + dy, c); px.text(n, ox + dx * 1.25 - 2, oy + dy * 1.25 - 3, c); }); };
      ax(64, 76, [[0, -34, 'Y', COL.verde], [30, 0, 'X', COL.rojo], [-20, 18, 'Z', COL.azul]], 'MOTIVE (Y UP)');
      const f = fase(st, .4, 1);
      ax(192, 76, [[0, -34 * f, 'Z', COL.azul], [-30 * f, 0, 'Y', COL.verde], [20 * f, 18 * f, 'X', COL.rojo]], 'ARENA (Z UP)');
      px.arrow(100, 76, 152, 76, COL.ambar);
      px.text('X = -ZM  Y = -XM  Z = YM', 128, 112, COL.ambar, 1, 'center');
      px.text('BIAS Z: -0.111 / -0.114 M', 128, 126, COL.gris, 1, 'center');
    },
  });

  // ------------------------------------------------------------------ 5. camara y carga
  DECK.add({
    seccion: SEC, titulo: 'Camera, mount and props', layout: 'split', pasos: 2, seg: 35,
    puntos: [
      'Explorer camera: <b>RealSense D435i</b> looking straight down, colour at <b>640×480</b>; the Jetson only streams JPEG frames, the PC runs the detector.',
      [1, 'Pinhole model at 640×480: <code>f = 617.1 px</code>, HFOV ≈ 55° (the 16:9 datasheet FOV does <b>not</b> apply); lens 20 cm ahead of and 5 cm below the pose point.'],
      [2, 'We designed and 3D-printed the <b>camera T-mount</b> (reinforced v2), plus the <b>3 fires</b> and the <b>clamp-on valve</b> the detector is trained on.'],
    ],
    leyendas: ['A downward camera on the explorer', 'Intrinsics: what one pixel means on the floor', 'Hardware we designed and printed'],
    capa: `<figure class="foto t" data-paso="2" style="left:40px;top:160px;width:236px"><img src="${IMG.soporte}" alt="Render of the 3D-printed T camera mount"><figcaption>Camera T-mount (PETG)</figcaption></figure>
      <figure class="foto a" data-paso="2" style="left:296px;top:160px;width:236px"><img src="${IMG.valvula}" alt="Render of the 3D-printed valve clamped to the pipe"><figcaption>Illegal tap: valve clamped on the pipe</figcaption></figure>
      <figure class="foto" data-paso="2" style="left:552px;top:160px;width:236px"><img src="${IMG.fuegos}" alt="Render of the three printed fire props"><figcaption>Fire props A, B, C (red + yellow)</figcaption></figure>`,
    notas: '<p>The explorer carries a RealSense D435i looking straight down. The Jetson only captures colour at 640 by 480 and streams JPEG frames over our own TCP protocol; the ground PC runs the neural network. At 640 by 480 the image is cropped, so the 16:9 datasheet field of view does not apply: the focal length is 617 pixels, about 55 degrees horizontally, so at 1.5 m we see roughly 1.5 by 1.1 m of floor. We also designed and printed the camera mount, the fires and the clamp-on valve.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 2) { px.text('PRINTED IN THE LAB', 128, 70, COL.grisO, 1, 'center'); return; }
      px.rect(0, 130, 256, 14, COL.piso); ART.pipe(px, 20, 236, 124);
      ART.fire(px, 70, 123, t); ART.toma(px, 180, 124, t);
      const x = 150 + Math.sin(t * .6) * 30, y = 30;
      if (paso === 0) {
        U.cono(px, x + 2, y + 7, x - 60, x + 64, 128);
        ART.droneSide(px, x, y, t, COL.teal, { cam: true, label: 'D435I DOWN' });
        px.panel(4, 4, 74, 40, COL.noche, COL.teal); px.text('JETSON:', 8, 8, COL.teal); px.text('CAPTURE +', 8, 18, COL.gris); px.text('JPEG ONLY', 8, 28, COL.gris);
        return;
      }
      // paso 1: plano de imagen y rayo
      px.panel(6, 6, 96, 74, COL.noche, COL.linea); px.text('IMAGE 640X480', 54, 10, COL.gris, 1, 'center');
      px.rect(10, 20, 88, 56, COL.tuboO); px.rect(10, 52, 88, 2, COL.tinta);
      const u = 74 + Math.sin(t) * 10, v = 44; U.caja(px, u - 4, v - 4, 9, 9, COL.azul);
      px.rect(53, 47, 2, 2, COL.amarillo); px.text('C', 57, 41, COL.amarillo);
      px.line(54, 48, u, v, COL.amarillo, 2);
      ART.droneSide(px, 170, 40, t, COL.teal, { cam: true });
      px.line(171, 47, 171 + (u - 54) * 2.4, 124, COL.amarillo);
      px.text('F = 617.1 PX', 110, 92, COL.tinta); px.text('HFOV ~55 DEG', 110, 102, COL.gris);
      px.text('1.5 M -> 1.5 X 1.1 M', 110, 112, COL.gris);
    },
  });

  // ------------------------------------------------------------------ 6. operacion de vuelo
  DECK.add({
    seccion: SEC, titulo: 'Flight operations: takeoff, hover, land', layout: 'split', pasos: 3, seg: 35,
    puntos: [
      'Two-step takeoff as in the base code: <b>arm</b>, then <b>takeoff</b> 2 s later; both climb over their home positions (a 10–50 cm slide near the floor is recovered in the air).',
      [1, '<b>HOVER_READY</b> when both are within <b>±0.12 m</b> of their target altitudes (explorer 1.5 m, responder 0.75 m) for 2 s; no hover in 30 s → alert and abort.'],
      [2, 'Coordinated landing on <b>LAND ALL</b> (kept manual as a safety gate; auto-land is implemented and tested): the <b>lower drone lands first</b>; landed = z ≤ 0.08 m for 1 s.'],
      [3, 'Lab-day checklist with <b>GO / NO-GO per stage</b>: network → OptiTrack → ground build → camera → dry run → single hover → dual PID → MPC. Batteries ≥ 15.5 V and a preflight script before every flight.'],
    ],
    leyendas: ['Arm, then takeoff', 'Hover band ±0.12 m before the mission starts', 'Responder lands first, explorer after', 'A procedure, not improvisation'],
    notas: '<p>Takeoff keeps the base-code protocol: arm, then takeoff two seconds later. The mission only starts when both drones are inside a ±12 cm band around their altitudes for 2 s. Landing is coordinated: the responder, which is lower, lands first, then the explorer, so nobody descends through the other. Landing is triggered by the operator with LAND ALL (auto_land is off on purpose). Every lab day follows a staged checklist with GO or NO-GO criteria, from network and OptiTrack up to dual missions and MPC.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.rect(0, 128, 256, 16, COL.piso); px.grid(0, 128, 256, 16, 16, COL.rejilla);
      const zE = 1.5, zR = 0.75, Y = z => 126 - z * 70;
      if (paso === 3) {
        const st8 = ['NETWORK', 'OPTITRACK', 'GROUND BUILD', 'CAMERA', 'DRY RUN', 'SINGLE HOVER', 'DUAL PID', 'MPC'];
        st8.forEach((s, i) => {
          const f = fase(st, i * .3, .3), y = 8 + i * 15;
          px.panel(30, y, 150, 12, COL.panel, f >= 1 ? COL.verde : COL.linea); px.text(s, 36, y + 3, f >= 1 ? COL.tinta : COL.grisO);
          if (f >= 1) { px.text('GO', 196, y + 3, COL.verde); ART.check(px, 212, y + 3); }
        });
        return;
      }
      let ze, zr;
      if (paso === 0) { const f = fase(st, .8, 3); ze = zE * f; zr = zR * fase(st, .8, 2.4); }
      else if (paso === 1) { ze = zE + Math.sin(t * 1.7) * .05; zr = zR + Math.sin(t * 1.3) * .04; }
      else { const fr = fase(st, .3, 2), fe = fase(st, 2.6, 2.4); zr = zR * (1 - fr); ze = zE * (1 - fe); }
      if (paso === 1) {
        for (const [z, c] of [[zE, COL.teal], [zR, COL.ambar]]) { px.rect(20, Y(z + .12), 216, Y(z - .12) - Y(z + .12), 'rgba(123,217,104,0.10)'); px.line(20, Y(z), 236, Y(z), c, 3); }
        px.text('+/-0.12 M', 236, Y(zE - .12) + 3, COL.verde, 1, 'right');
        const k = Math.min(2, st); U.barra(px, 20, 116, 80, 5, k / 2, COL.verde); px.text('HOVER_READY ' + k.toFixed(1) + ' / 2 S', 104, 115, COL.verde);
      }
      ART.droneSide(px, 80, Y(ze) - 4, t, COL.teal, { label: 'E ' + ze.toFixed(2) + ' M' });
      ART.droneSide(px, 176, Y(zr) - 4, t + .4, COL.ambar, { label: 'R ' + zr.toFixed(2) + ' M', labelColor: COL.ambar });
      if (paso === 0) { px.text(st < .8 ? 'ARM' : 'TAKEOFF', 128, 115, COL.ambar, 1, 'center'); }
      if (paso === 2) { px.text(st < 2.4 ? '1. RESPONDER LANDS' : '2. EXPLORER LANDS', 128, 104, COL.ambar, 1, 'center'); if (st > 5) px.text('DISARMED · DONE', 128, 115, COL.verde, 1, 'center'); }
    },
  });
})();
