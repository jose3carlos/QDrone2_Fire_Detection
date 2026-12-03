// 50 Vision: detector y dataset, curvas de entrenamiento (YOLO de results.csv), negativos, geolocalizacion y resultados.
(() => {
  const SEC = 'Vision';
  const { fase, rnd, caja } = U;

  // ------------------------------------------------------------------ 16. detector y dataset
  DECK.add({
    seccion: SEC, titulo: 'Detector and dataset: a digital twin', layout: 'split', pasos: 2, seg: 40,
    puntos: [
      '<b>YOLO11n</b>, 2 classes: <code>0 = fire</code>, <code>1 = tap</code> (a valve clamped on the pipe). It replaced a 1-class, 180×180 grayscale FOMO model.',
      [1, 'No lab photos → we rendered our own: a headless <b>Blender</b> script builds random tracks from the <b>same STL files we printed</b>, plus our mat, lights, blur, noise and distractors.'],
      [1, 'Labels are exact and automatic: vertices projected to the image, occlusion by ray casting. <b>10,600 images</b>, 7,357 fires, 7,157 taps, 2,179 empty.'],
      [2, 'Validation predictions: boxes on synthetic overhead views and <b>none</b> on COCO photos (negatives).'],
    ],
    leyendas: ['Why YOLO11n with two classes', 'Synthetic data from our own CAD', 'What the model predicts on validation images'],
    capa: `<figure class="foto t" data-paso="2" style="left:28px;top:132px;width:768px"><img src="${IMG.val_pred}" alt="YOLO validation mosaic with predicted boxes for fuego (fire) and toma (tap)"><figcaption>Validation batch, predicted boxes (labels in Spanish: fuego = fire, toma = tap)</figcaption></figure>`,
    notas: '<p>Our detector is YOLO11n with two classes: fire and tap. The course repo only had a one-class FOMO model that sees a tiny grayscale image and could not detect valves. Since we had no labelled lab photos, we built a digital twin: a Blender script renders random inverted-N tracks with the same STL files we 3D-printed, our floor mat, random lights, blur, noise and distractors such as plants, toy cars and tape. Labels are computed, not drawn: every vertex of each prop is projected and occlusion is ray-cast, so every box is exact. That gave 10,600 images with about 7,000 instances of each class, plus 2,179 deliberately empty images.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 2) return;
      if (paso === 0) {
        // FOMO vs YOLO
        px.panel(6, 8, 116, 110, COL.panel, COL.grisO); px.text('FOMO (BEFORE)', 64, 13, COL.gris, 1, 'center');
        for (let j = 0; j < 9; j++) for (let i = 0; i < 9; i++) px.rect(19 + i * 10, 26 + j * 9, 10, 9, (i + j) % 3 ? COL.grisO : COL.tuboO);
        px.rect(42, 66, 9, 9, COL.gris); px.text('1 CLASS · GRAY', 64, 108, COL.gris, 1, 'center');
        px.panel(134, 8, 116, 110, COL.panel, COL.teal); px.text('YOLO11N (NOW)', 192, 13, COL.teal, 1, 'center');
        px.rect(142, 26, 100, 72, COL.tuboO); px.rect(142, 70, 100, 3, COL.tinta);
        U.piezaTop(px, 170, 48, 0, t); U.piezaTop(px, 214, 71, 1, t);
        if (fase(st, .6, .2) >= 1) { caja(px, 164, 42, 13, 13, COL.naranja, 'FIRE 0.92'); caja(px, 209, 64, 11, 14, COL.azul, 'TAP 0.93'); }
        px.text('2 CLASSES · COLOR', 192, 108, COL.teal, 1, 'center');
        return;
      }
      // paso 1: generador sintetico
      const n = Math.floor(st / 1.3), f = (st % 1.3) / 1.3;
      px.panel(6, 6, 150, 112, COL.noche, COL.linea);
      const x0 = 12, y0 = 14, w = 138, h = 96;
      px.rect(x0, y0, w, h, ['#2a2f45', '#2f3a3a', '#3a3328'][n % 3]);
      for (let i = 1; i < 4; i++) px.rect(x0 + i * w / 4 + rnd(n, i) * 6, y0, 1, h, COL.grisO);
      const pts = [[x0 + 10, y0 + 20 + rnd(n) * 20], [x0 + 60 + rnd(n, 2) * 30, y0 + 15], [x0 + 30 + rnd(n, 3) * 20, y0 + 80], [x0 + 125, y0 + 70 + rnd(n, 4) * 15]];
      px.poly(pts, COL.tinta); px.poly(pts.map(p => [p[0] + 1, p[1]]), COL.tubo);
      const props = [0, 1, 2].map(i => { const s = rnd(n, i + 7), [a, b] = px.along(pts, s); return [Math.round(a), Math.round(b), i % 2]; });
      props.forEach(([a, b, c]) => U.piezaTop(px, a, b, c, t));
      if (rnd(n, 9) > .4) { px.rect(x0 + 100 + rnd(n, 5) * 20, y0 + 30, 6, 4, COL.amarillo); px.rect(x0 + 20, y0 + 60 + rnd(n, 6) * 20, 5, 5, COL.verdeO); }
      if (f > .45) props.forEach(([a, b, c]) => caja(px, a - 5, b - 5, 11, 11, c ? COL.azul : COL.naranja));
      if (f < .15) px.rect(x0, y0, w, h, 'rgba(255,255,255,' + (0.15 - f) * 2 + ')');
      px.text('BLENDER · SCENE ' + (1000 + n * 37), 82, 112, COL.gris, 1, 'center');
      const N = Math.min(10600, Math.round(10600 * fase(st, 0, 6)));
      px.text('IMAGES', 166, 12, COL.gris); px.text(String(N), 166, 22, COL.teal, 2);
      px.text('FIRES  7357', 166, 50, COL.naranja); px.text('TAPS   7157', 166, 62, COL.azul); px.text('EMPTY  2179', 166, 74, COL.gris);
      px.text('TRAIN  9144', 166, 92, COL.tinta); px.text('VAL    1456', 166, 104, COL.tinta);
    },
  });

  // ------------------------------------------------------------------ 17. curvas de entrenamiento
  const ep = YOLO.box_tr.map((_, i) => i + 1);
  const S = (k) => YOLO[k].map((v, i) => [i + 1, v]);
  DECK.add({
    seccion: SEC, titulo: 'Training: losses, mAP and learning rate per epoch', layout: 'wide', lienzo: [576, 216], pasos: 3, seg: 40,
    puntos: [
      '<b>80 epochs</b> on synthetic data (111 min) + <b>25-epoch fine-tune</b> with negatives (44 min).',
      [1, 'Val <b>mAP50 0.995</b> · mAP50-95 0.933 · P 0.991 · R 0.983 (validation set mostly synthetic).'],
      [2, 'LR: 3-epoch warm-up to <b>0.029</b>, linear decay; fine-tune SGD <b>lr0 = 0.002</b>.'],
      [3, 'Loss drops at epochs 76 and 101: mosaic augmentation off for the last 5 epochs of each stage.'],
    ],
    leyendas: ['Box loss: train vs validation', 'Validation mAP per epoch', 'Learning-rate schedule', 'Two stages, one model'],
    notas: '<p>These curves come straight from the results.csv of our two training runs. Stage one: 80 epochs starting from YOLO11n pretrained on COCO, synthetic data only, 111 minutes on the laptop GPU. Stage two: a 25-epoch fine-tune adding negative images. The box loss falls steadily for train and validation; the step at epoch 76 is when mosaic augmentation is switched off for the last five epochs. Validation mAP50 saturates near 0.995 after about 20 epochs, while the stricter mAP50-95 keeps improving up to 0.93. The learning rate warms up for three epochs to 0.029 and then decays linearly; the fine-tune restarts with SGD at 0.002. Validation here is mostly synthetic, so it is saturated: the real test of the fine-tune is the false-positive rate on photos the model never saw.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      const n = YOLO.n, n1 = YOLO.n1;
      const caixa = [{ x: 36, y: 22, w: 150, h: 140 }, { x: 222, y: 22, w: 150, h: 140 }, { x: 412, y: 22, w: 150, h: 140 }];
      const marca = (b, X) => { const xx = Math.round(X(n1 + .5)); for (let y = b.y + 1; y < b.y + b.h - 1; y += 3) px.dot(xx, y, COL.grisO); };
      const p0 = paso === 0 ? fase(st, .2, 3) : 1;
      const a = ART.plot(px, caixa[0], [0, n], [0.3, 0.92], [{ pts: S('box_tr'), color: COL.teal }, { pts: S('box_va'), color: COL.ambar }], { prog: p0, yticks: [0.4, 0.6, 0.8], yfmt: v => v.toFixed(1), xticks: [0, 20, 40, 60, 80, 100], ylabel: 'BOX LOSS' });
      marca(caixa[0], a.X);
      px.text('TRAIN', 180, 36, COL.teal, 1, 'right'); px.text('VAL', 180, 46, COL.ambar, 1, 'right');
      if (p0 >= 1) px.text('MOSAIC OFF', a.X(62), a.Y(0.36) - 12, COL.gris);
      if (paso >= 1) {
        const p1 = paso === 1 ? fase(st, .2, 3) : 1;
        const b = ART.plot(px, caixa[1], [0, n], [0.74, 1.0], [{ pts: S('map50'), color: COL.teal }, { pts: S('map5095'), color: COL.ambar }], { prog: p1, yticks: [0.8, 0.9, 1.0], yfmt: v => v.toFixed(1), xticks: [0, 20, 40, 60, 80, 100], ylabel: 'VALIDATION MAP' });
        marca(caixa[1], b.X);
        if (p1 >= 1) { px.text('MAP50 0.995', b.X(30), b.Y(0.995) + 5, COL.teal); px.text('MAP50-95 0.933', b.X(28), b.Y(0.933) + 6, COL.ambar); }
      }
      if (paso >= 2) {
        const p2 = paso === 2 ? fase(st, .2, 3) : 1;
        const c = ART.plot(px, caixa[2], [0, n], [0, 0.031], [{ pts: S('lr'), color: COL.morado }], { prog: p2, yticks: [0, 0.01, 0.02, 0.03], yfmt: v => v ? v.toFixed(2).slice(1) : '0', xticks: [0, 20, 40, 60, 80, 100], ylabel: 'LEARNING RATE' });
        marca(caixa[2], c.X);
        if (p2 >= 1) { px.text('PEAK 0.029 (EPOCH 3)', c.X(6), c.Y(0.029) - 1, COL.tinta); px.text('FINE-TUNE', c.X(60), c.Y(0.009), COL.tinta); px.text('SGD 0.002', c.X(60), c.Y(0.0065), COL.tinta); }
      }
      px.text('EPOCH', 186, 178, COL.grisO, 1, 'right'); px.text('EPOCH', 372, 178, COL.grisO, 1, 'right'); px.text('EPOCH', 562, 178, COL.grisO, 1, 'right');
      if (paso >= 3) {
        const f = fase(st, 0, .6);
        [0, 1, 2].forEach(i => { const b = caixa[i], X = v => b.x + 1 + v / n * (b.w - 3); px.rect(X(n1 + .5), b.y + 1, (X(n) - X(n1 + .5)) * f, b.h - 2, 'rgba(255,179,71,0.12)'); });
      }
      px.text('STAGE 1: SYNTHETIC (EPOCHS 1-80)', 36, 200, COL.teal); px.text('STAGE 2: + NEGATIVES (81-105)', 562, 200, COL.ambar, 1, 'right');
    },
  });

  // ------------------------------------------------------------------ 18. falsos positivos
  const FP = [['False tap, 500 COCO photos (%)', 28.8, 0], ['False fire, same photos (%)', 12.2, 0.2], ['Faces with a detection (%)', 88, 0], ['Fire recall, 56 captures (%)', 89.3, 87.5]];
  DECK.add({
    seccion: SEC, titulo: 'Making it robust: negatives', layout: 'split', pasos: 1, seg: 35,
    puntos: [
      'The synthetic-only model had never seen people: it called <b>faces "taps"</b> with 0.5–0.9 confidence.',
      'Fine-tune with <b>empty-label images</b>: 1,500 COCO photos (1,000 with people; no hydrants) + 82 prop-free and 16 fire webcam captures, plus all the synthetic data.',
      [1, 'Held-out 500 COCO photos: false taps <b>28.8 % → 0 %</b>, false fires <b>12.2 % → 0.2 %</b>. Webcam checks (not fully independent): faces <b>44/50 → 0/50</b>, fire recall 50 → 49 of 56.'],
    ],
    leyendas: ['Before: the model hallucinated taps on people', 'After: false positives gone, recall kept'],
    notas: '<p>A model trained only on synthetic overhead images had never seen a person, so on a webcam it labelled faces as taps. We fine-tuned it with images that contain nothing: 1,500 COCO photos, mostly of people, plus webcam captures of our room. On 500 held-out COCO photos, false taps went from 28.8 % to zero, false fires from 12.2 to 0.2 %, and faces from 44 of 50 to zero, while fire recall stayed almost the same. These numbers are at confidence 0.5; in flight we use 0.9 plus physical filters.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 0) {
        px.panel(40, 10, 176, 110, COL.panel, COL.linea);
        px.rect(104, 30, 48, 56, COL.cafeC); px.rect(98, 86, 60, 30, COL.azulO);
        px.rect(114, 48, 6, 4, COL.negro); px.rect(136, 48, 6, 4, COL.negro); px.rect(120, 70, 16, 3, COL.rojo);
        if (Math.sin(t * 3) > -0.3) caja(px, 100, 26, 56, 64, COL.azul, 'TAP 0.87 ?!');
        px.text('SYNTHETIC-ONLY MODEL', 128, 126, COL.rojo, 1, 'center');
        return;
      }
      FP.forEach(([n, a, b], i) => {
        const y = 8 + i * 33, f = fase(st, i * .35, .9);
        px.text(n.toUpperCase().slice(0, 40), 6, y, COL.gris);
        px.rect(6, y + 10, a * 2.2, 6, COL.rojo); px.text(String(a), 10 + a * 2.2, y + 10, COL.rojo);
        const bb = lerp(a, b, f); px.rect(6, y + 18, bb * 2.2, 6, i === 3 ? COL.verde : COL.teal); px.text(bb.toFixed(1), 10 + bb * 2.2, y + 18, i === 3 ? COL.verde : COL.teal);
      });
      px.text('BEFORE', 8, 136, COL.rojo); px.text('AFTER', 56, 136, COL.teal);
    },
  });

  // ------------------------------------------------------------------ 19. de pixel a coordenadas globales
  DECK.add({
    seccion: SEC, titulo: 'From a pixel to a global coordinate', layout: 'split', pasos: 2, seg: 45,
    puntos: [
      'Box centre → pinhole ray (f = 617.1 px), rotated by the explorer\'s <b>full OptiTrack pose</b> from <b>0.12 s earlier</b> (video latency), then intersected with the floor (z = 0.02 m).',
      [1, 'Physical filters: confidence ≥ 0.9, footprint ≤ 0.35 m, tilt ≤ 15°, altitude ≥ 0.4 m, and a <b>tap must lie ≤ 0.25 m from the measured pipe</b>.'],
      [2, 'Same-class points within <b>0.25 m</b> are clustered; <b>3 observations</b> confirm a target (id 1–32) at the running mean, published to Simulink.'],
    ],
    leyendas: ['Ray casting with the drone\'s pose', 'Filters: physics, not just confidence', 'Clustering: three sightings make a target'],
    html: '<div class="ecuacion" data-paso="0" style="font-size:16px;padding:7px 12px">p = c + s·R<sub>z</sub>R<sub>y</sub>R<sub>x</sub>·r<sub>cam</sub> &nbsp;<span class="c">tap box → (0.996, 1.421) m; ignoring roll/pitch: 3.5 cm off</span></div>',
    notas: '<p>Geolocation. The centre of each box becomes a ray through the pinhole model. We rotate it with the full OptiTrack pose of the explorer, not just the yaw, because the drone tilts while flying, and we look that pose up 0.12 s back in time to match the video latency. The ray starts at the lens and we intersect it with the floor. A real example from the standard flight: a tap box at pixel 97, 352 landed at 0.996, 1.421 m, exactly the logged value; ignoring roll and pitch would have moved it 3.5 cm. Then physical filters: size on the floor, tilt, altitude, and a tap must be on the pipe. Finally, clustering: three sightings of the same class within 25 cm make a target, published to Simulink with an id.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 0) {
        px.rect(0, 124, 256, 20, COL.piso); ART.pipe(px, 0, 256, 120);
        const tilt = Math.sin(t * .8) * .12, cx = 90, cy = 22;
        ART.droneSide(px, cx, cy, t, COL.teal, { cam: true, tilt: tilt * 8 });
        const ang = .35 + tilt, X = cx + 2 + Math.tan(ang) * 98;
        U.cono(px, cx + 2, cy + 7, cx - 40 + tilt * 100, cx + 44 + tilt * 100, 120);
        px.line(cx + 2, cy + 7, X, 120, COL.amarillo); px.circle(X, 120, 3, COL.amarillo);
        ART.toma(px, Math.round(X), 120, t);
        px.text('Z = 1.5 M', 20, 60, COL.gris); px.text('POSE (X Y Z YAW PITCH ROLL)', 128, 4, COL.teal, 1, 'center');
        px.text('-> ( ' + (0.996 + tilt * .2).toFixed(3) + ' , 1.421 ) M', 150, 100, COL.amarillo);
        return;
      }
      const M = U.mapa({ x: 6, y: 6, w: 132, h: 132 });
      U.arena(px, M); U.tubos(px, M);
      if (paso === 1) {
        const casos = [[-0.5, -1.47, 0, 'OK', COL.verde], [-1.16, -1.55, 1, 'OK', COL.verde], [0.2, 0.6, 1, 'FAR FROM PIPE', COL.rojo], [0.9, -0.4, 0, 'TOO BIG 0.6 M', COL.rojo], [-0.6, 1.0, 0, 'TILT 18 DEG', COL.rojo]];
        casos.forEach(([x, y, c, s, k], i) => {
          if (fase(st, i * .5, .3) <= 0) return; const [a, b] = M.P(x, y);
          U.piezaTop(px, a, b, c, t); if (k === COL.rojo) ART.cross(px, a - 3, b - 3); else ART.check(px, a - 3, b - 3);
          px.text(s, 146, 14 + i * 14, k);
        });
        return;
      }
      // paso 2: agrupamiento con las observaciones reales del vuelo
      const k = Math.min(VUELO.obs.length, Math.floor(st * 40));
      for (let i = 0; i < k; i++) { const o = VUELO.obs[i], [a, b] = M.P(o[2], o[3]); px.dot(a, b, o[1] === 0 ? COL.naranja : COL.azul); }
      VUELO.obj.forEach(o => {
        const vistos = VUELO.obs.slice(0, k).filter(q => q[1] === o[1] && Math.hypot(q[2] - o[2], q[3] - o[3]) < .25).length;
        const [a, b] = M.P(o[2], o[3]); px.circle(a, b, Math.round(.25 * M.k), vistos >= 3 ? COL.verde : COL.grisO);
        if (vistos >= 3) px.text(String(o[0]), a + 5, b - 12, COL.verde);
      });
      px.text('OBS ' + k + ' / ' + VUELO.obs.length, 146, 14, COL.tinta);
      px.text('R = 0.25 M', 146, 30, COL.gris); px.text('>= 3 OBS', 146, 40, COL.gris);
      px.text('-> TARGET ID', 146, 50, COL.verde);
      px.text('REAL FLIGHT', 146, 120, COL.grisO); px.text('16:25 PID', 146, 130, COL.grisO);
    },
  });

  // ------------------------------------------------------------------ 20. vision en vuelo
  DECK.add({
    seccion: SEC, titulo: 'Vision in flight: evidence and limits', layout: 'split', pasos: 2, seg: 40,
    puntos: [
      'Real explorer frame (left): tap and fire at 0.94 on the real pipe. Standard flights: <b>6/6 props</b>, <b>0 false positives</b>, each confirmed within 1.3 s; ~9 frames/s.',
      [1, 'Accuracy proxies: the same 6 targets in two flights differ by a <b>median of 1.1 cm</b>; taps land <b>3.6–6.9 cm</b> from the pipe line; in simulation, <b>6–8 mm</b> median error.'],
      [2, 'Known limits: nominal intrinsics; no labelled lab photos yet; a tap at the image edge was missed once, and taps off the pipe are rejected by design.'],
    ],
    leyendas: ['What the camera delivered in the standard flights', 'How accurate the coordinates are', 'What is still missing'],
    capa: `<figure class="foto t" data-paso="0" data-hasta="0" style="left:36px;top:146px;width:376px"><img src="${IMG.frame_real}" alt="Real frame from the explorer RealSense with a tap and a fire detected on the lab pipe"><figcaption>Real explorer frame, lab pipe: toma (tap) 0.94 · fuego (fire) 0.94</figcaption></figure>
      <figure class="foto" data-paso="1" data-hasta="1" style="left:200px;top:140px;width:400px"><img src="${IMG.planta}" alt="Plan view of the 29-Nov PID mission with trajectories and detected targets"><figcaption>Flight report, 29-Nov 16:25: trajectories, pipe and the 6 geolocated targets</figcaption></figure>`,
    notas: '<p>On the left, a real frame from the explorer\'s RealSense over the lab pipe: a tap and a fire, both at 0.94. In the two standard flights the camera found all six props with zero false positives, each confirmed within 1.3 s of first sight. We did not survey the props independently, so we use proxies: the same six targets, geolocated in two different flights, differ by a median of 1.1 cm, and the taps, which sit on the pipe, were geolocated 4 to 7 cm from the pipe line, consistent with the valve size. In simulation, with known truth, the median error is 6 to 8 mm. Limits: nominal intrinsics, no labelled lab photos yet, and one tap missed at the image edge.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      if (paso === 1) return;
      if (paso === 2) {
        const L = [['NOMINAL INTRINSICS', 'MEASURE GET_INTRINSICS()'], ['NO LABELLED LAB PHOTOS', '300-500 PLANNED'], ['EDGE OF FIELD OF VIEW', 'ONE TAP MISSED'], ['TAP OFF THE PIPE', 'REJECTED BY DESIGN']];
        L.forEach(([a, b], i) => { const y = 10 + i * 30; px.panel(10, y, 236, 24, COL.panel, COL.ambar); px.text(a, 16, y + 4, COL.ambar); px.text('-> ' + b, 16, y + 14, COL.gris); });
        return;
      }
      const K = [['PROPS FOUND', '6/6', COL.verde], ['FALSE POS.', '0', COL.verde], ['OBSERVATIONS', '376', COL.teal], ['MEAN CONF.', '0.92', COL.teal], ['CONFIRM', '<1.3 S', COL.ambar], ['FRAMES/S', '~9', COL.ambar]];
      K.forEach(([n, v, c], i) => {
        const x = 140, y = 4 + i * 23, f = fase(st, i * .2, .4);
        px.panel(x, y, 112, 20, COL.panel, f >= 1 ? c : COL.linea); px.text(n, x + 5, y + 7, COL.gris); if (f >= 1) px.text(v, x + 107, y + 7, c, 1, 'right');
      });
    },
  });
})();
