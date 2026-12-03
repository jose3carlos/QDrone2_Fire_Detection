// 40 Missions (1): el diagrama de flujo del equipo (docs/diagrama_flujo_lucid.mmd), pulido y en ingles, como SVG animado.
// Altura del respondedor corregida a la vigente (0.75 m; el .mmd todavia dice 0.5 m).
(() => {
  const SEC = 'Missions';
  const W = 1200, H = 560;
  const C = { t: '#3ad1c5', a: '#ffb347', r: '#ff4d5e', v: '#7bd968', b: '#5b8cff', m: '#c77dff', g: '#6b7596', ink: '#eef1fb', pan: '#1e2542', noc: '#0d1020' };
  const nodes = [], edges = [];
  // tipo: p proceso, d decision, t terminal, o salida; paso = cuando aparece
  const n = (id, x, y, w, h, txt, tipo, paso, col = C.ink) => nodes.push({ id, x, y, w, h, txt, tipo, paso, col });
  const e = (pts, paso, lab, opts = {}) => edges.push({ pts, paso, lab, ...opts });
  const R = id => nodes.find(q => q.id === id);
  const at = (id, lado, k = .5) => { const q = R(id); return lado === 'r' ? [q.x + q.w, q.y + q.h * k] : lado === 'l' ? [q.x, q.y + q.h * k] : lado === 'b' ? [q.x + q.w * k, q.y + q.h] : [q.x + q.w * k, q.y]; };

  // ---- fila A: arranque (paso 0)
  const A = [
    ['A0', 'Start|ground model + station', 't'], ['A1', 'Load config|IPs · Motive · route ·|altitudes · filters', 'p'],
    ['A2', 'Both drones|tracked 1 s?', 'd'], ['A3', 'ASSIGN ROLES|lower x = explorer|home = current pose', 'p'],
    ['A4', 'START|from UI?', 'd'], ['A5', 'START valid?|homes ≥ 1.05 m PID|≥ 0.8 m MPC', 'd'],
    ['A6', 'TAKEOFF|arm, +2 s takeoff|E 1.5 m · R 0.75 m', 'p'], ['A7', 'Hover reached|in 30 s, no abort?', 'd'], ['A8', 'HOVER READY|hold 2 s', 'p'],
  ];
  A.forEach(([id, txt, tipo], i) => n(id, i * 134, 6, 122, 62, txt, tipo, 0, tipo === 't' ? C.t : C.ink));
  for (let i = 0; i < 8; i++) e([at(A[i][0], 'r'), at(A[i + 1][0], 'l')], 0, ['A2', 'A4', 'A5', 'A7'].includes(A[i][0]) ? 'yes' : '');
  e([at('A4', 't', .3), [A[4] && R('A4').x + 36, -2], [R('A3').x + 86, -2], at('A3', 't', .7)], 0, 'no', { dash: 1 });
  e([at('A5', 'b', .5), [R('A5').x + 61, 80], [R('A3').x + 61, 80], at('A3', 'b', .5)], 0, 'rejected · alert 1', { dash: 1, col: C.r });

  // ---- carril del explorador (paso 1)
  const yE = 120;
  n('B0', 40, yE, 128, 62, 'Fly to next|waypoint of the N|at 1.5 m', 'p', 1);
  n('B1', 196, yE, 136, 62, 'RealSense ↓ → JPEG|→ YOLO11n on PC', 'p', 1);
  n('B2', 360, yE, 110, 62, 'Fire or|tap?', 'd', 1);
  n('B3', 500, yE, 196, 62, 'Geolocate with full pose|→ floor z = 0.02 m · filters|cluster ≥ 3 obs in 0.25 m', 'p', 1);
  n('B4', 726, yE, 150, 62, 'Publish target|id 1–32 · class · x · y', 'o', 1, C.a);
  n('B5', 906, yE, 104, 62, 'End of|the N?', 'd', 1);
  n('B6', 1040, yE, 156, 62, 'Explorer returns|home, yields priority', 'p', 1);
  e([at('A8', 'b'), [R('A8').x + 61, 92], [104, 92], at('B0', 't')], 1, 'MISSION: both lanes run in parallel', { col: C.v, labAt: [700, 88] });
  [['B0', 'B1'], ['B1', 'B2'], ['B2', 'B3', 'yes'], ['B3', 'B4'], ['B4', 'B5'], ['B5', 'B6', 'yes']].forEach(([a, b, l]) => e([at(a, 'r'), at(b, 'l')], 1, l || ''));
  e([at('B2', 'b'), [415, 196], [958, 196], at('B5', 'b')], 1, 'no', { dash: 1 });
  e([at('B5', 't'), [958, 108], [104, 108], at('B0', 't', .5)], 1, 'no: next waypoint', { dash: 1 });

  // ---- carril del respondedor (paso 2)
  const yR = 236;
  n('C0', 40, yR, 128, 62, 'Pending targets|in the queue?', 'd', 2);
  n('C2', 210, yR, 176, 62, 'Take the NEAREST one|(new id < 0.25 m from|another = alias)', 'p', 2);
  n('C3', 416, yR, 140, 62, 'Fly to target x, y|at 0.75 m', 'p', 2);
  n('C4', 586, yR, 170, 62, 'Hover t_mark = 3 s|(clock runs only|within 0.18 m)', 'p', 2);
  n('C5', 786, yR, 180, 62, 'Mark VISITED|Simulink table + UI map', 'o', 2, C.v);
  e([at('C0', 'r'), at('C2', 'l')], 2, 'yes'); e([at('C2', 'r'), at('C3', 'l')], 2, ''); e([at('C3', 'r'), at('C4', 'l')], 2, ''); e([at('C4', 'r'), at('C5', 'l')], 2, '');
  e([at('C5', 'b'), [876, 312], [104, 312], at('C0', 'b')], 2, 'next target', { dash: 1 });
  e([at('C0', 'l', .3), [26, yR + 18], [26, yR - 8], [70, yR - 8], at('C0', 't', .23)], 2, '', { dash: 1 });
  e([at('B4', 'b'), [801, 214], [140, 214], at('C0', 't', .78)], 2, 'new target', { col: C.a, dash: 1 });

  // ---- cierre (paso 3)
  const yD = 340;
  n('D0', 40, yD, 150, 62, 'E finished N, queue|empty and R free?', 'd', 3);
  n('D1', 220, yD, 190, 62, 'RETURN HOME|together if paths ≥ 1.10 m|apart, else one at a time', 'p', 3);
  n('D2', 440, yD, 150, 62, 'Hover at home ·|operator LAND ALL', 'p', 3);
  n('D3', 620, yD, 150, 62, 'E within 0.9 m|above R’s spot?', 'd', 3);
  n('D4', 800, yD, 112, 62, 'R lands|first', 'p', 3);
  n('D5', 940, yD, 90, 62, 'E lands', 'p', 3);
  n('D6', 1056, yD, 140, 62, 'DONE|disarmed · map', 't', 3, C.v);
  e([at('B6', 'b'), [1118, 326], [115, 326], at('D0', 't')], 3, '', { col: C.v });
  [['D0', 'D1', 'yes'], ['D1', 'D2'], ['D2', 'D3'], ['D3', 'D4', 'no'], ['D4', 'D5'], ['D5', 'D6']].forEach(([a, b, l]) => e([at(a, 'r'), at(b, 'l')], 3, l || ''));
  e([at('D0', 'l', .3), [26, yD + 18], [26, yR + 44], at('C0', 'l', .7)], 3, 'no: R keeps serving', { dash: 1 });
  e([at('D3', 'b', .3), [665, 416], [740, 416], at('D3', 'b', .8)], 3, 'yes: R waits', { dash: 1 });

  // ---- capas de seguridad (paso 4)
  const P = [
    { x: 0, t: 'SAFETY (ALL MODES)', c: C.r, l: ['Heartbeat lost > 1 s → PAUSED, both hover', 'Tracking lost > 0.2 s → that drone lands,', '   the other steps away, returns, lands', 'ABORT → home without crossing · switches', '   down / E-stop → ordered LAND ALL'] },
    { x: 404, t: 'SEPARATION', c: C.b, l: ['PID: guard keeps ≥ 0.9 m horizontally', '   between poses and setpoints; E first', 'Crackhead / MPC: stacking allowed with', '   dz ≥ 0.8 m (feed-forward only with MPC)'] },
    { x: 808, t: 'ONBOARD FAILURE (MPC ONLY)', c: C.m, l: ['Failed drone never gets takeoff again', 'Healthy one moves ≥ 1.10 m away (≤ 8 s),', '   returns home and lands', 'Both failed → land in place'] },
  ];

  function svg() {
    const esc = s => s.replace(/&/g, '&amp;').replace(/</g, '&lt;');
    const forma = q => {
      const { x, y, w, h, tipo, col } = q, st = `stroke="${col === C.ink ? C.g : col}" stroke-width="2" fill="${C.pan}"`;
      if (tipo === 'd') return `<polygon points="${x},${y + h / 2} ${x + 14},${y} ${x + w - 14},${y} ${x + w},${y + h / 2} ${x + w - 14},${y + h} ${x + 14},${y + h}" ${st} fill="${C.noc}"/>`;
      if (tipo === 't') return `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${h / 2}" ${st}/>`;
      if (tipo === 'o') return `<polygon points="${x + 10},${y} ${x + w},${y} ${x + w - 10},${y + h} ${x},${y + h}" ${st}/>`;
      return `<rect x="${x}" y="${y}" width="${w}" height="${h}" ${st}/>`;
    };
    const texto = q => {
      const ls = q.txt.split('|'), y0 = q.y + q.h / 2 - (ls.length - 1) * 7.5 + 4;
      return ls.map((l, i) => `<text x="${q.x + q.w / 2}" y="${y0 + i * 15}" text-anchor="middle" class="${i === 0 ? 'fc-t1' : 'fc-t'}" ${i === 0 && q.col !== C.ink ? `fill="${q.col}"` : ''}>${esc(l)}</text>`).join('');
    };
    const flecha = (ed, i) => {
      const d = 'M' + ed.pts.map(p => p.join(',')).join(' L');
      const c = ed.col || C.g, m = ed.labAt ? ed.labAt : ed.pts.length > 2 ? ed.pts[1] : [(ed.pts[0][0] + ed.pts[1][0]) / 2, (ed.pts[0][1] + ed.pts[1][1]) / 2];
      const lab = ed.lab ? `<text x="${m[0] + (ed.pts.length > 2 ? 6 : 0)}" y="${m[1] - 4}" class="fc-l" ${ed.pts.length > 2 ? '' : 'text-anchor="middle"'} fill="${c === C.g ? '#a9b2cc' : c}">${esc(ed.lab)}</text>` : '';
      return `<path d="${d}" fill="none" stroke="${c}" stroke-width="1.6" ${ed.dash ? 'stroke-dasharray="5 4"' : ''} marker-end="url(#fc-m${c.slice(1)})"/>${lab}`;
    };
    const cols = [...new Set([C.g, ...edges.map(x => x.col).filter(Boolean)])];
    const defs = '<defs>' + cols.map(c => `<marker id="fc-m${c.slice(1)}" viewBox="0 0 8 8" refX="7" refY="4" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0 L8,4 L0,8 z" fill="${c}"/></marker>`).join('') + '</defs>';
    const fichas = [ // recorrido del punto por paso
      'M61,37 L1000,37 L1100,37', 'M104,151 L1100,151', 'M104,267 L870,267 L870,312 L104,312', 'M115,371 L1120,371', null,
    ];
    let out = `<svg viewBox="-6 -10 ${W + 12} ${H + 14}" width="1200" height="562" class="fc">${defs}`;
    out += `<text x="-2" y="${yE - 6}" class="fc-lane" fill="${C.t}">EXPLORER · QDRONE 1</text><text x="-2" y="${yR - 6}" class="fc-lane" fill="${C.a}">RESPONDER · QDRONE 2</text>`;
    for (let p = 0; p <= 4; p++) {
      out += `<g data-paso="${p}" class="fc-g">`;
      if (p === 1) out += `<rect x="-4" y="${yE - 18}" width="${W + 8}" height="96" fill="rgba(58,209,197,0.05)"/>`;
      if (p === 2) out += `<rect x="-4" y="${yR - 18}" width="${W + 8}" height="98" fill="rgba(255,179,71,0.05)"/>`;
      edges.forEach((ed, i) => { if (ed.paso === p) out += flecha(ed, i); });
      nodes.forEach(q => { if (q.paso === p) out += forma(q) + texto(q); });
      if (p === 4) P.forEach(b => {
        out += `<rect x="${b.x}" y="440" width="392" height="116" fill="${C.noc}" stroke="${b.c}" stroke-width="2"/><text x="${b.x + 12}" y="460" class="fc-h" fill="${b.c}">${b.t}</text>`;
        b.l.forEach((l, i) => { out += `<text x="${b.x + 12}" y="${480 + i * 16}" class="fc-t" text-anchor="start" xml:space="preserve">${esc(l)}</text>`; });
      });
      if (fichas[p]) out += `<circle r="5" fill="${p === 2 ? C.a : p === 3 ? C.v : C.t}" stroke="${C.noc}" stroke-width="2"><animateMotion dur="${p === 0 ? 5 : 4}s" repeatCount="indefinite" path="${fichas[p]}"/></circle>`;
      out += '</g>';
    }
    return out + '</svg>';
  }

  DECK.add({
    seccion: SEC, titulo: 'Our mission flowchart', layout: 'texto', pasos: 4, seg: 50,
    puntos: [],
    capa: `<style>
      .fc text { font-family: var(--f-texto); }
      .fc-t1 { font-size: 13px; font-weight: 600; fill: var(--tinta); }
      .fc-t { font-size: 12px; fill: var(--gris); }
      .fc-l { font-family: var(--f-mono) !important; font-size: 11px; }
      .fc-h, .fc-lane { font-family: var(--f-etiqueta) !important; font-size: 12px; letter-spacing: .05em; }
      #capa g.fc-g { transition: opacity .5s; } #capa g.fc-g.apagado { opacity: 0; transform: none; }
    </style><div style="left:40px;top:104px;width:1200px">${svg()}</div>`,
    leyendas: ['Start-up: tracking, roles and a validated START', 'Explorer lane: fly, see, geolocate, publish', 'Responder lane: nearest target, fly, hover 3 s, mark', 'End: return without crossing, lower drone lands first', 'Safety layers that can interrupt any state'],
    notas: '<p>This is our flowchart, the contract between the ground model and the station. Start-up: the ground model waits until OptiTrack has tracked both drones for one second, assigns roles by position (the lower x is the explorer) and accepts START only if the homes are far enough apart for the selected mode. During MISSION both lanes run in parallel: the explorer flies the N waypoint by waypoint, the camera feeds YOLO, each detection is geolocated, filtered and clustered, and confirmed targets are published to Simulink; the responder always takes the nearest pending target, flies to it, hovers three seconds and marks it visited. When the explorer has finished, the queue is empty and the responder is free, both return home without crossing paths, and on LAND ALL the lower drone lands first. Underneath, safety layers can interrupt any state: heartbeat or tracking loss, ABORT, the hardware switches, and the onboard-failure logic of the MPC mode.</p>',
  });
})();
