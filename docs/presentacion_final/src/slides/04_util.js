// Utilidades compartidas por las diapositivas de la presentacion final.
const U = (() => {
  const fase = (st, a, d) => ease.out((st - a) / d);           // 0..1 entre a y a + d segundos del paso
  const rnd = (a, b = 0) => { const x = Math.sin(a * 127.1 + b * 311.7) * 43758.5453; return x - Math.floor(x); };
  const mmss = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  // mapa de la arena 3x3 m (x a la derecha, y hacia arriba) dentro de una caja de pixeles
  function mapa(box, lim = 1.6) {
    const k = Math.min(box.w, box.h) / (2 * lim);
    const cx = box.x + box.w / 2, cy = box.y + box.h / 2;
    return { k, P: (x, y) => [cx + x * k, cy - y * k] };
  }
  function arena(px, M, opts = {}) {
    const [x0, y0] = M.P(-1.5, 1.5), [x1, y1] = M.P(1.5, -1.5);
    px.rect(x0, y0, x1 - x0, y1 - y0, COL.piso);
    for (let v = -1; v <= 1; v += 0.5) { const [a] = M.P(v, 0); const [, b] = M.P(0, v); px.rect(a, y0, 1, y1 - y0, COL.rejilla); px.rect(x0, b, x1 - x0, 1, COL.rejilla); }
    px.box(x0, y0, x1 - x0 + 1, y1 - y0 + 1, COL.linea);
    if (opts.env) { const [a, b] = M.P(-1.35, 1.2), [c, d] = M.P(1.2, -1.4); px.poly([[a, b], [c, b], [c, d], [a, d], [a, b]], COL.grisO, 2); }
  }
  // tubos y ruta de la N del vuelo real (VUELO.pista)
  function tubos(px, M, prog = 1) {
    for (const t of VUELO.pista.tubos) {
      const pts = t.map(p => M.P(p[0], p[1]));
      for (let i = 1; i < pts.length; i++) {
        const a = pts[i - 1], b = pts[i];
        px.line(a[0], a[1], b[0], b[1], COL.tubo); px.line(a[0] + 1, a[1], b[0] + 1, b[1], COL.tuboO);
      }
    }
  }
  function ruta(px, M, prog = 1, c = COL.grisO) {
    const pts = VUELO.pista.vertices.map(p => M.P(p[0], p[1]));
    if (prog >= 1) { px.poly(pts, c, 2); return pts; }
    const L = []; let tot = 0; for (let i = 1; i < pts.length; i++) { const d = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]); L.push(d); tot += d; }
    let rest = prog * tot;
    for (let i = 1; i < pts.length && rest > 0; i++) {
      const f = Math.min(1, rest / L[i - 1]); rest -= L[i - 1];
      px.line(pts[i - 1][0], pts[i - 1][1], lerp(pts[i - 1][0], pts[i][0], f), lerp(pts[i - 1][1], pts[i][1], f), c, 2);
    }
    return pts;
  }
  // 36 waypoints de la N: cada tramo en m = ceil(L / 0.25) partes iguales
  const WP = (() => {
    const v = VUELO.pista.vertices, out = [v[0]];
    for (let i = 1; i < v.length; i++) {
      const L = Math.hypot(v[i][0] - v[i - 1][0], v[i][1] - v[i - 1][1]), m = Math.ceil(L / 0.25);
      for (let j = 1; j <= m; j++) out.push([lerp(v[i - 1][0], v[i][0], j / m), lerp(v[i - 1][1], v[i][1], j / m)]);
    }
    return out;
  })();
  // fila de telemetria interpolada en el tiempo t (s)
  function telEn(t) {
    const T = VUELO.tel, hz = VUELO.hz, i = clamp(Math.floor((t - T[0][0]) * hz), 0, T.length - 2);
    let a = T[i], b = T[i + 1];
    const f = clamp((t - a[0]) / Math.max(1e-6, b[0] - a[0]), 0, 1);
    return a.map((v, j) => (v == null || b[j] == null) ? v : (j === 1 || j >= 8 && j <= 9) ? v : lerp(v, b[j], f));
  }
  const ESTADO = ['INIT', 'WAIT TRACKING', 'ASSIGN ROLES', 'TAKEOFF', 'HOVER READY', 'MISSION', 'RETURN HOME', 'LANDING', 'DONE', 'ABORT', 'PAUSED'];
  function chip(px, s, x, y, c, fg = COL.negro) { const w = px.textW(s); px.rect(x - 2, y - 2, w + 5, 11, c); px.text(s, x, y, fg); return w + 5; }
  function piezaTop(px, x, y, cls, t) { // fuego (0) o toma (1) vista desde arriba
    if (cls === 0) { px.circle(x, y, 2, COL.rojo, true); px.dot(x, y, Math.sin(t * 9) > 0 ? COL.amarillo : COL.naranja); }
    else { px.rect(x - 1, y - 2, 3, 5, COL.rojo); px.rect(x - 2, y - 3, 5, 1, COL.cafeC); }
  }
  function cono(px, x0, y0, xa, xb, yb, c = 'rgba(255,224,102,0.10)') {
    for (let y = Math.ceil(y0); y <= yb; y++) { const k = (y - y0) / Math.max(1, yb - y0); const a = lerp(x0, xa, k), b = lerp(x0, xb, k); px.rect(Math.min(a, b), y, Math.abs(b - a) + 1, 1, c); }
  }
  function caja(px, x, y, w, h, c, s) { px.box(x, y, w, h, c); if (s) { const tw = px.textW(s); px.rect(x, y - 9, tw + 4, 9, c); px.text(s, x + 2, y - 8, COL.negro); } }
  function persona(px, x, y, c, t, k = 0) { // muneco de 9 px de alto
    const b = Math.round(Math.sin(t * 3 + k) * 0.6);
    px.rect(x - 1, y - 9 + b, 3, 3, COL.cafeC); px.rect(x - 2, y - 6 + b, 5, 4, c); px.rect(x - 2, y - 2, 2, 2, COL.grisO); px.rect(x + 1, y - 2, 2, 2, COL.grisO);
  }
  function barra(px, x, y, w, h, frac, c, fondo = COL.panel) { px.rect(x, y, w, h, fondo); px.rect(x, y, Math.round(w * clamp(frac, 0, 1)), h, c); }
  function contador(v, st, a, d, dec = 0) { const f = fase(st, a, d); return (v * f).toFixed(dec); }
  return { fase, rnd, mmss, mapa, arena, tubos, ruta, WP, telEn, ESTADO, chip, piezaTop, cono, caja, persona, barra, contador };
})();
