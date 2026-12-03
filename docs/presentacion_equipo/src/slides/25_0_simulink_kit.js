// 25 Simulink · 0) Kit: diagramas de Simulink en pixel art (bloques, cables, Goto/From, ventana con ruta,
// mundos cacheados, camara y la animacion de "entrar a un bloque"). No agrega diapositivas.
//
// Convenciones para las diapositivas 25_*:
//  - layout 'split' con lienzo [384, 216] (se ve a 2x). SL.ventana() dibuja la ventana de Simulink y devuelve el
//    "papel" (x 0..383, y 20..205). Todo lo de adentro se dibuja en un MUNDO (canvas aparte, cacheado) y se copia al
//    papel con SL.ver(); a escala 1 el texto chico (fuente 3x5) se ve nitido. Las escalas no enteras solo durante
//    transiciones.
//  - Cada elemento de un mundo puede llevar org: 'orig' (del Equipo2 sin cambios), 'mod' (del Equipo2 pero cambiado)
//    o 'nuevo' (lo agregamos nosotros). SL.marcar() pinta esos contornos encima, en coordenadas de pantalla.
//  - Los mundos se registran en SL.M[clave] = { W, H, els(v) }; otra diapositiva puede entrar desde ellos.
'use strict';
const SL = (() => {
  // ------------------------------------------------------------------ colores de Simulink
  const C = {
    papel: '#ffffff', area: '#eeeeee', areaB: '#a3a3a3', tinta: '#141414', gris: '#7a7a7a', grisC: '#c8c8c8',
    sombra: '#b9b9b9', cian: '#00cdd0', rojo: '#e20000', dag: '#808080', naranja: '#ff8000', amarillo: '#e8c84a',
    amarilloO: '#a88a1c', verde: '#19c419', azul: '#4fa9f2', link: '#1a5fb4', rojoT: '#d40000', resalte: '#ffff3c',
    barra: '#2b2f3a', barra2: '#dfe3ea', estado: '#e8ebf0',
  };
  // origen de cada bloque (colores que se leen sobre blanco y sobre el fondo oscuro)
  const ORG = {
    orig: { c: '#4f7cff', n: 'EQUIPO2' },
    mod: { c: '#ff9d1c', n: 'MODIFICADO' },
    nuevo: { c: '#13c48a', n: 'NUEVO' },
  };

  // ------------------------------------------------------------------ fuente 3x5 (texto de los puertos)
  const R3 = {
    A: '.1.1.11111.11.1', B: '11.1.111.1.111.', C: '.111..1..1...11', D: '11.1.11.11.111.', E: '1111..11.1..111',
    F: '1111..11.1..1..', G: '.111..1.11.1.11', H: '1.11.1111.11.11', I: '111.1..1..1.111', J: '..1..1..11.1.1.',
    K: '1.11.111.1.11.1', L: '1..1..1..1..111', M: '1.1111111.11.11', N: '11.1.11.11.11.1', O: '.1.1.11.11.1.1.',
    P: '11.1.111.1..1..', Q: '.1.1.11.111..11', R: '11.1.111.1.11.1', S: '.111...1...111.', T: '111.1..1..1..1.',
    U: '1.11.11.11.1111', V: '1.11.11.11.1.1.', W: '1.11.11111111.1', X: '1.11.1.1.1.11.1', Y: '1.11.1.1..1..1.',
    Z: '111..1.1.1..111', 0: '1111.11.11.1111', 1: '.1.11..1..1.111', 2: '11...1.1.1..111', 3: '11...1.1...111.',
    4: '1.11.1111..1..1', 5: '1111..11...111.', 6: '.111..1111.1111', 7: '111..1.1..1..1.', 8: '1111.11111.1111',
    9: '1111.1111..111.', ' ': '...............', '(': '.1.1..1..1...1.', ')': '.1...1..1..1.1.', '[': '11.1..1..1..11.',
    ']': '.11..1..1..1.11', ',': '...........1.1.', '.': '.............1.', '-': '......111......',
    '+': '....1.111.1....', '/': '..1..1.1.1..1..', ':': '....1.....1....', '=': '...111...111...', '>': '1...1...1.1.1..',
    '<': '..1.1.1...1...1', '_': '............111', "'": '.1..1..........', '"': '1.11.1.........', '#': '1.11111.11111.1',
    '?': '11...1.1.....1.', '!': '.1..1..1.....1.', '%': '1.1..1.1.1..1.1', '*': '...1.1.1.1.1...', '&': '.1.1.1.1.1.1.11',
    '|': '.1..1..1..1..1.', 'Δ': '....1.1.11.1111', '^': '.1.1.1.........', '~': '......1111.....', '≥': '1...1.1..1.111.',
    '·': '.......1.......', '°': '.1.1.1.1.......', '@': '.1.1.11111...11', '$': '.111.1.1.1.111.', ';': '....1.....1.1..',
  };
  const B3 = {};
  for (const [k, s] of Object.entries(R3)) B3[k] = [...s].map(ch => ch === '1');
  const ACENTO = { 'Á': 'A', 'É': 'E', 'Í': 'I', 'Ó': 'O', 'Ú': 'U', 'Ü': 'U', 'Ñ': 'N', '▸': '>', '→': '>', '←': '<', '≤': '<' };
  function g3(ch) { let c = ch.toUpperCase(); if (ACENTO[c]) c = ACENTO[c]; return B3[c] || B3['?']; }
  const ADV3 = 4;
  function t3w(s) { s = String(s); return s.length ? s.length * ADV3 - 1 : 0; }
  function t3(px, s, x, y, c = C.tinta, align = 'left') {
    s = String(s); const w = t3w(s);
    if (align === 'center') x -= w / 2; else if (align === 'right') x -= w;
    x = Math.round(x); y = Math.round(y); px.ctx.fillStyle = c;
    for (const ch of s) {
      const b = g3(ch);
      for (let i = 0; i < 15; i++) if (b[i]) px.ctx.fillRect(x + (i % 3), y + Math.floor(i / 3), 1, 1);
      x += ADV3;
    }
    return w;
  }
  // texto 5x7 (el de la presentacion) para titulos grandes dentro de un mundo
  function t5(px, s, x, y, c = C.tinta, align = 'left') { return px.text(s, x, y, c, 1, align); }

  // ------------------------------------------------------------------ piezas sueltas
  function flechaPunta(px, x, y, dir, c) { // triangulo relleno de 3 px de lado
    x = Math.round(x); y = Math.round(y);
    for (let i = 0; i < 3; i++) {
      if (dir === 'r') px.rect(x - i, y - i, 1, 2 * i + 1, c);
      else if (dir === 'l') px.rect(x + i, y - i, 1, 2 * i + 1, c);
      else if (dir === 'd') px.rect(x - i, y - i, 2 * i + 1, 1, c);
      else px.rect(x - i, y + i, 2 * i + 1, 1, c);
    }
  }
  function cable(px, pts, o = {}) {
    const c = o.c || C.tinta, g = o.bus ? 2 : 1;
    for (let i = 1; i < pts.length; i++) {
      const [x0, y0] = pts[i - 1], [x1, y1] = pts[i];
      if (g === 1 || (x0 !== x1 && y0 !== y1)) px.line(x0, y0, x1, y1, c, o.dash || 0);
      if (g === 2) {
        if (y0 === y1) px.rect(Math.min(x0, x1), y0, Math.abs(x1 - x0) + 1, 2, c);
        else if (x0 === x1) px.rect(x0, Math.min(y0, y1), 2, Math.abs(y1 - y0) + 1, c);
      }
    }
    if (o.flecha !== false && pts.length > 1) {
      const [xa, ya] = pts[pts.length - 2], [xb, yb] = pts[pts.length - 1];
      const dir = xb > xa ? 'r' : xb < xa ? 'l' : yb > ya ? 'd' : 'u';
      const off = g === 2 ? 0.5 : 0;
      flechaPunta(px, xb, yb + (dir === 'r' || dir === 'l' ? off : 0), dir, c);
    }
  }
  function cuadro(px, x, y, w, h, fill, borde = C.tinta, sombra = true) {
    if (sombra) px.rect(x + 2, y + 2, w, h, C.sombra);
    px.rect(x, y, w, h, fill); px.box(x, y, w, h, borde);
  }
  function logoQ(px, x, y, s = 1) { // la Q gris de los bloques de QUARC
    px.circle(x, y, 7 * s, '#dadada'); px.circle(x, y, 6 * s, '#dadada'); px.line(x + 3 * s, y + 3 * s, x + 7 * s, y + 8 * s, '#dadada');
  }
  function quarc(px, x, y) { // logo "Q QUARC" rojo
    px.circle(x + 7, y + 7, 7, C.rojo); px.circle(x + 7, y + 7, 6, C.rojo); px.rect(x + 9, y + 11, 4, 3, C.rojo);
    px.box(x + 19, y + 4, 54, 11, C.tinta); px.rect(x + 19, y + 3, 6, 1, C.tinta);
    t5(px, 'QUARC', x + 26, y + 6, C.rojo);
  }
  function disco(px, x, y) { // bloque To File (disco duro)
    px.rect(x, y, 22, 18, '#5a5a5a'); px.box(x, y, 22, 18, C.tinta);
    px.circle(x + 11, y + 9, 6, '#d0d0d0', true); px.circle(x + 11, y + 9, 4, '#f08a24', true); px.dot(x + 11, y + 9, C.tinta);
    px.line(x + 15, y + 4, x + 18, y + 13, '#e0e0e0');
  }
  function opti(px, x, y) { // bloque Trackables de OptiTrack
    cuadro(px, x, y, 34, 20, C.papel);
    t3(px, 'OPTITRACK', x + 2, y + 2, C.rojoT);
    px.circle(x + 9, y + 13, 3, '#f2b24a', true); px.circle(x + 16, y + 11, 2, '#ddd', true); px.circle(x + 15, y + 16, 2, '#ddd', true);
    px.line(x + 9, y + 13, x + 16, y + 11, '#555'); px.line(x + 9, y + 13, x + 15, y + 16, '#555');
  }
  function mfunIcono(px, x, y) { // el icono naranja/azul de MATLAB Function
    px.rect(x + 2, y, 3, 1, '#e5772c'); px.rect(x + 1, y + 1, 5, 1, '#e5772c'); px.rect(x, y + 2, 7, 2, '#c9522a');
    px.rect(x + 3, y + 4, 4, 2, '#2c6bb3');
  }
  function squiggle(px, x, y, w, c) { // una linea de texto de lejos
    let xx = x; let k = 0;
    while (xx < x + w) { const lw = Math.min(x + w - xx, 4 + ((k * 7 + Math.round(x + y)) % 9)); px.rect(xx, y, lw, 2, c); xx += lw + 2; k++; }
  }

  // ------------------------------------------------------------------ elementos de un mundo
  // e.k: area · blk · w · tag · disp · sw · bus · txt · nota · pto · cte · port · logo · disco · opti · op
  const RELLENO = { cian: C.cian, rojo: C.rojo, gris: C.dag, naranja: C.naranja, blanco: C.papel, amarillo: C.amarillo, verde: C.verde, azul: C.azul, mfun: C.papel, q: C.papel };
  function pines(e) { // posiciones de los puertos de un bloque: { ent: [[x,y]...], sal: [[x,y]...] }
    const ne = (e.ent || []).length, ns = (e.sal || []).length;
    const yIn = (i, n) => Math.round(e.y + e.h * (i + 0.5) / n);
    const xl = e.x - 1, xr = e.x + e.w;
    const L = (e.ent || []).map((_, i) => [e.volteado ? xr + 0 : xl, e.pe ? e.y + e.pe[i] : yIn(i, ne)]);
    const S = (e.sal || []).map((_, i) => [e.volteado ? xl : xr, e.ps ? e.y + e.ps[i] : yIn(i, ns)]);
    return { ent: L, sal: S };
  }
  function blk(px, e) {
    const f = RELLENO[e.c || 'blanco'] || e.c;
    cuadro(px, e.x, e.y, e.w, e.h, f, C.tinta, e.sombra !== false);
    if (e.gruesa) px.box(e.x + 1, e.y + 1, e.w - 2, e.h - 2, C.tinta);
    if (e.c === 'q') logoQ(px, e.x + e.w / 2, e.y + e.h / 2, Math.max(1, Math.min(e.w, e.h) / 18));
    const tc = e.c === 'rojo' || e.c === 'gris' ? '#1a1a1a' : C.tinta;
    const P = pines(e);
    (e.ent || []).forEach((n, i) => { const [x, y] = P.ent[i]; if (n) t3(px, n, e.volteado ? e.x + e.w - 2 : e.x + 2, y - 2, tc, e.volteado ? 'right' : 'left'); });
    (e.sal || []).forEach((n, i) => { const [x, y] = P.sal[i]; if (n) t3(px, n, e.volteado ? e.x + 2 : e.x + e.w - 2, y - 2, tc, e.volteado ? 'left' : 'right'); });
    if (e.c === 'mfun') mfunIcono(px, e.x + e.w / 2 - 3, e.y + e.h / 2 - (e.txt ? 8 : 3));
    if (e.txt) String(e.txt).split('\n').forEach((l, i, a) => t3(px, l, e.x + e.w / 2, e.y + e.h / 2 - a.length * 3 + i * 6 + 1, tc, 'center'));
    if (e.n) {
      const lin = String(e.n).split('\n');
      lin.forEach((l, i) => e.nArriba ? t3(px, l, e.x + e.w / 2, e.y - 7 - (lin.length - 1 - i) * 6, C.tinta, 'center')
        : t3(px, l, e.x + e.w / 2, e.y + e.h + 3 + i * 6, C.tinta, 'center'));
    }
  }
  function tag(px, e) { // Goto (punta a la derecha si dir='der') / From
    const { x, y, w, h } = e, p = Math.min(8, Math.floor(w / 4)), mid = y + Math.floor(h / 2);
    px.ctx.fillStyle = C.papel; px.ctx.fillRect(x, y, w, h);
    if (e.dir === 'izq') { px.line(x, mid, x + p, y, C.tinta); px.line(x, mid, x + p, y + h - 1, C.tinta); px.rect(x + p, y, w - p, 1, C.tinta); px.rect(x + p, y + h - 1, w - p, 1, C.tinta); px.rect(x + w - 1, y, 1, h, C.tinta); }
    else { px.line(x + w - 1, mid, x + w - 1 - p, y, C.tinta); px.line(x + w - 1, mid, x + w - 1 - p, y + h - 1, C.tinta); px.rect(x, y, w - p, 1, C.tinta); px.rect(x, y + h - 1, w - p, 1, C.tinta); px.rect(x, y, 1, h, C.tinta); }
    if (e.n) t3(px, e.n, x + w / 2 + (e.dir === 'izq' ? 2 : -2), mid - 2, C.tinta, 'center');
  }
  function disp(px, e) {
    const f = e.c === 'amarillo' ? C.amarillo : e.c === 'azul' ? C.azul : C.papel;
    cuadro(px, e.x, e.y, e.w, e.h, f);
    px.box(e.x + 2, e.y + 2, e.w - 4, e.h - 4, e.c === 'amarillo' ? C.amarilloO : C.tinta);
    if (e.val != null) t3(px, e.val, e.x + e.w - 4, e.y + e.h / 2 - 2, C.tinta, 'right');
    if (e.n) String(e.n).split('\n').forEach((l, i) => t3(px, l, e.x + e.w / 2, e.y + e.h + 2 + i * 6, C.tinta, 'center'));
  }
  function sw(px, e) { // Manual Switch verde/naranja de 11x11
    const f = e.c === 'naranja' ? C.naranja : C.verde, x = e.x, y = e.y;
    cuadro(px, x, y, 11, 11, f);
    px.dot(x + 2, y + 3, C.tinta); px.dot(x + 2, y + 7, C.tinta); px.dot(x + 8, y + 5, C.tinta);
    if (e.on) px.line(x + 2, y + 7, x + 8, y + 5, C.tinta); else px.line(x + 2, y + 3, x + 8, y + 5, C.tinta);
    if (e.n) String(e.n).split('\n').forEach((l, i) => t3(px, l, x + 5, y + 13 + i * 6, C.tinta, 'center'));
  }
  function port(px, e) { // In/Out port: ovalo con numero
    const w = e.w || 9; px.rect(e.x + 1, e.y, w - 2, 7, C.papel); px.box(e.x + 1, e.y, w - 2, 7, C.tinta);
    px.dot(e.x, e.y + 3, C.tinta); px.dot(e.x + w - 1, e.y + 3, C.tinta); px.rect(e.x, e.y + 2, 1, 3, C.tinta); px.rect(e.x + w - 1, e.y + 2, 1, 3, C.tinta);
    t3(px, e.s || '1', e.x + w / 2, e.y + 1, C.tinta, 'center');
    if (e.n) String(e.n).split('\n').forEach((l, i) => t3(px, l, e.x + w / 2, e.y + 9 + i * 6, C.tinta, 'center'));
  }
  function op(px, e) { // bloque chico con un simbolo (x, +-, ==2, U Y, Time, 1/z ...)
    cuadro(px, e.x, e.y, e.w, e.h, e.c === 'q' ? C.papel : (RELLENO[e.c] || C.papel));
    if (e.c === 'q') logoQ(px, e.x + e.w / 2, e.y + e.h / 2, 1);
    if (e.s) String(e.s).split('\n').forEach((l, i, a) => t3(px, l, e.x + e.w / 2, e.y + e.h / 2 - a.length * 3 + 1 + i * 6, C.tinta, 'center'));
    if (e.n) String(e.n).split('\n').forEach((l, i) => t3(px, l, e.x + e.w / 2, e.y + e.h + 2 + i * 6, C.tinta, 'center'));
  }
  function dibujarEl(px, e) {
    switch (e.k) {
      case 'area':
        px.rect(e.x, e.y, e.w, e.h, e.c || C.area); px.box(e.x, e.y, e.w, e.h, C.areaB); break;
      case 'blk': blk(px, e); break;
      case 'w': cable(px, e.p, e); if (e.et) t3(px, e.et, e.etp[0], e.etp[1], C.tinta, e.eta || 'left'); break;
      case 'tag': tag(px, e); break;
      case 'disp': disp(px, e); break;
      case 'sw': sw(px, e); break;
      case 'bus': px.rect(e.x, e.y, e.w || 3, e.h, C.tinta); break;
      case 'txt': (e.f === 5 ? t5 : t3)(px, e.s, e.x, e.y, e.c || C.tinta, e.al || 'left'); break;
      case 'nota': {
        let y = e.y;
        (e.lin || []).forEach(l => {
          if (typeof l === 'number') { if (l > 0) squiggle(px, e.x, y, l, e.c || C.grisC); y += e.dy || 5; }
          else { t3(px, l, e.x, y, e.ct || e.c || C.tinta); y += 6; }
        });
        break;
      }
      case 'pto': px.rect(e.x - 1, e.y - 1, 3, 3, C.tinta); break;
      case 'cte': cuadro(px, e.x, e.y, e.w || 9, e.h || 7, C.papel); if (e.s) t3(px, e.s, e.x + (e.w || 9) / 2, e.y + 1, C.tinta, 'center'); break;
      case 'port': port(px, e); break;
      case 'logo': quarc(px, e.x, e.y); break;
      case 'disco': disco(px, e.x, e.y); if (e.n) t3(px, e.n, e.x + 25, e.y + 7, C.tinta); break;
      case 'opti': opti(px, e.x, e.y); break;
      case 'op': op(px, e); break;
      case 'fn': e.fn(px, e); break;
      default: break;
    }
  }
  const vale = (e, v) => !e.v || e.v.includes(v);
  function dibujar(px, els, v = 'pid') {
    els.forEach(e => { if (vale(e, v)) dibujarEl(px, e); });
    // los titulos de las areas van al final, con su fondo, para que ningun bloque los tape
    els.forEach(e => { if (e.k === 'area' && e.n && vale(e, v)) { px.rect(e.x + 1, e.y + 1, t3w(e.n) + 4, 7, e.c || C.area); t3(px, e.n, e.x + 3, e.y + 2, '#555'); } });
  }
  function caja(e) { // rectangulo que ocupa un elemento (para marcar / entrar)
    if (e.k === 'sw') return { x: e.x, y: e.y, w: 11, h: 11 };
    if (e.k === 'port') return { x: e.x, y: e.y, w: e.w || 9, h: 7 };
    if (e.k === 'disco') return { x: e.x, y: e.y, w: 22, h: 18 };
    if (e.k === 'opti') return { x: e.x, y: e.y, w: 34, h: 20 };
    if (e.k === 'logo') return { x: e.x, y: e.y, w: 74, h: 16 };
    if (e.w != null && e.h != null) return { x: e.x, y: e.y, w: e.w, h: e.h };
    return null;
  }

  // ------------------------------------------------------------------ mundos (canvas cacheados)
  const M = {};           // registro: M[clave] = { W, H, els(v) -> [...] , fondo }
  const cache = {};
  function lienzo(W, H) {
    const cv = document.createElement('canvas'); cv.width = W; cv.height = H;
    const ctx = cv.getContext('2d'); ctx.imageSmoothingEnabled = false; return { cv, px: makePX(ctx, W, H) };
  }
  function mundo(clave, v = 'pid') { // canvas del mundo ya dibujado
    const k = clave + '|' + v; if (cache[k]) return cache[k];
    const m = M[clave]; if (!m) throw new Error('mundo desconocido: ' + clave);
    const { cv, px } = lienzo(m.W, m.H);
    px.clear(m.fondo || C.papel);
    dibujar(px, m.els(v), v);
    if (m.extra) m.extra(px, v);
    cache[k] = cv; cv._W = m.W; cv._H = m.H;
    return cv;
  }
  function el(clave, id, v = 'pid') { return M[clave].els(v).find(e => e.id === id); }
  function rectDe(clave, id, v = 'pid') { const e = el(clave, id, v); if (!e) throw new Error(`no hay "${id}" en ${clave}`); return caja(e); }

  // ------------------------------------------------------------------ ventana de Simulink y camara
  const PAPEL = { x: 0, y: 20, w: 384, h: 186 };
  // ruta: ['QD2_MissionCtrl_Dual_PID', 'MISSION CONTROL ...']; o.nueva = 0..1 (aparece el ultimo tramo);
  // o.zoom = '100%'; o.leyenda = true; o.modelo = texto de la barra de titulo
  function ventana(px, ruta, o = {}) {
    const W = px.W;
    px.rect(0, 0, W, 10, C.barra);
    px.rect(3, 3, 4, 4, '#ff5f56'); px.rect(9, 3, 4, 4, '#ffbd2e'); px.rect(15, 3, 4, 4, '#27c93f');
    t3(px, (o.modelo || ruta[0] || '') + ' - SIMULINK', W / 2, 3, '#d6dbe6', 'center');
    if (o.etiqueta) t3(px, o.etiqueta, W - 4, 3, o.etiquetaC || COL.ambar, 'right');
    px.rect(0, 10, W, 10, C.barra2); px.rect(0, 19, W, 1, '#b5bccb');
    let x = 4; const n = ruta.length;
    ruta.forEach((r, i) => {
      let s = String(r);
      if (i === n - 1 && o.nueva != null && o.nueva < 1) s = s.slice(0, Math.floor(s.length * clamp(o.nueva, 0, 1)));
      const c = i === n - 1 ? C.tinta : C.link;
      if (i) { t3(px, '>', x, 13, '#6c7486'); x += 7; }
      x += t3(px, s, x, 13, c) + 5;
    });
    // barra de estado
    px.rect(0, 206, W, 10, C.estado); px.rect(0, 206, W, 1, '#b5bccb');
    t3(px, o.estado || 'READY', 4, 209, '#555');
    t3(px, o.zoom || '100%', W - 4, 209, '#555', 'right');
    if (o.leyenda) leyenda(px, 100, 208, o.leyenda === true ? null : o.leyenda);
    return PAPEL;
  }
  function leyenda(px, x, y, solo) {
    for (const k of ['orig', 'mod', 'nuevo']) {
      if (solo && !solo.includes(k)) continue;
      px.rect(x, y + 1, 5, 5, ORG[k].c); x += 8; x += t3(px, ORG[k].n, x, y + 1, '#333') + 8;
    }
  }
  // ajusta un rectangulo al aspecto (w/h) de dst, creciendo alrededor de su centro
  function aspecto(r, dst, margen = 1.15) {
    const a = dst.w / dst.h; let w = r.w * margen, h = r.h * margen;
    if (w / h > a) h = w / a; else w = h * a;
    return { x: r.x + r.w / 2 - w / 2, y: r.y + r.h / 2 - h / 2, w, h };
  }
  function mezcla(a, b, f) { return { x: lerp(a.x, b.x, f), y: lerp(a.y, b.y, f), w: lerp(a.w, b.w, f), h: lerp(a.h, b.h, f) }; }
  // copia la region src (coords del mundo) del canvas cv al rect dst de la pantalla; devuelve el mapeo mundo->pantalla
  // sinFondo = true: no pinta el papel antes (para fundir una version encima de otra)
  function ver(px, cv, src, dst = PAPEL, alfa = 1, sinFondo = false) {
    const ctx = px.ctx; ctx.save();
    ctx.beginPath(); ctx.rect(dst.x, dst.y, dst.w, dst.h); ctx.clip();
    if (!sinFondo) { ctx.fillStyle = C.papel; ctx.fillRect(dst.x, dst.y, dst.w, dst.h); }
    ctx.globalAlpha = alfa; ctx.imageSmoothingEnabled = false;
    const k = dst.w / src.w;
    // drawImage con origen fuera del canvas no dibuja nada en algunos navegadores: se recorta a mano
    let sx = src.x, sy = src.y, sw = src.w, sh = src.h, dx = dst.x, dy = dst.y, dw = dst.w, dh = dst.h;
    if (sx < 0) { dx -= sx * k; dw += sx * k; sw += sx; sx = 0; }
    if (sy < 0) { dy -= sy * k; dh += sy * k; sh += sy; sy = 0; }
    if (sx + sw > cv.width) { const d = sx + sw - cv.width; sw -= d; dw -= d * k; }
    if (sy + sh > cv.height) { const d = sy + sh - cv.height; sh -= d; dh -= d * k; }
    if (sw > 0 && sh > 0) ctx.drawImage(cv, sx, sy, sw, sh, Math.round(dx), Math.round(dy), Math.round(dw), Math.round(dh));
    ctx.restore();
    return mapa(src, dst);
  }
  function mapa(src, dst) {
    const k = dst.w / src.w;
    return { k, X: wx => dst.x + (wx - src.x) * k, Y: wy => dst.y + (wy - src.y) * k, R: r => ({ x: dst.x + (r.x - src.x) * k, y: dst.y + (r.y - src.y) * k, w: r.w * k, h: r.h * k }) };
  }
  // vista a escala 1 con la esquina (x, y) del mundo arriba a la izquierda del papel
  function vista1(x, y) { return { x, y, w: PAPEL.w, h: PAPEL.h }; }
  // vista a escala 1 centrada en un rect del mundo (recortada a los limites del mundo)
  function centrar(clave, r) {
    const m = M[clave];
    let x = r.x + r.w / 2 - PAPEL.w / 2, y = r.y + r.h / 2 - PAPEL.h / 2;
    x = clamp(x, Math.min(0, m.W - PAPEL.w), Math.max(0, m.W - PAPEL.w)); y = clamp(y, Math.min(0, m.H - PAPEL.h), Math.max(0, m.H - PAPEL.h));
    return { x: Math.round(x), y: Math.round(y), w: PAPEL.w, h: PAPEL.h };
  }

  // ------------------------------------------------------------------ cursor, clic, pulsos y marcas
  const FLECHA = ['1.........', '11........', '1w1.......', '1ww1......', '1www1.....', '1wwww1....', '1wwwww1...', '1wwwwww1..', '1wwww111..', '1w11w1....', '11..1w1...', '.....1w1..', '......11..'];
  function cursor(px, x, y) {
    FLECHA.forEach((row, j) => [...row].forEach((ch, i) => { if (ch === '1') px.dot(x + i, y + j, '#000'); else if (ch === 'w') px.dot(x + i, y + j, '#fff'); }));
  }
  function clic(px, x, y, f) { // dos anillos (doble clic) para f en 0..1
    for (const d of [0, 0.45]) { const g = (f - d) / 0.45; if (g > 0 && g < 1) px.circle(x, y, 2 + g * 7, g < 0.5 ? COL.amarillo : COL.ambar); }
  }
  function pulso(px, ptsPantalla, s, c = COL.amarillo, n = 1, sep = 0.12) {
    for (let i = 0; i < n; i++) {
      const q = s - i * sep; if (q < 0 || q > 1) continue;
      const [x, y] = px.along(ptsPantalla, q); px.rect(x - 2, y - 2, 5, 5, '#000'); px.rect(x - 1, y - 1, 3, 3, c);
    }
  }
  // contorno de origen alrededor de un rect de pantalla; a = 0..1 (aparece), conEtiqueta pone la banderita
  function contorno(px, r, org, a = 1, conEtiqueta = true, t = 0) {
    if (a <= 0) return;
    const c = ORG[org].c, g = 2;
    const ctx = px.ctx, ga = ctx.globalAlpha; ctx.globalAlpha = ga * clamp(a, 0, 1);
    const x = Math.round(r.x) - 3, y = Math.round(r.y) - 3, w = Math.round(r.w) + 6, h = Math.round(r.h) + 6;
    px.rect(x, y, w, g, c); px.rect(x, y + h - g, w, g, c); px.rect(x, y, g, h, c); px.rect(x + w - g, y, g, h, c);
    if (conEtiqueta) {
      const s = ORG[org].n, tw = t3w(s) + 4;
      px.rect(x, y - 7, tw, 7, c); t3(px, s, x + 2, y - 6, '#fff');
    }
    ctx.globalAlpha = ga;
  }
  // marca todos los elementos con org de un mundo, a traves del mapeo m (de ver()); filtro opcional
  function marcar(px, clave, m, o = {}) {
    const v = o.v || 'pid';
    M[clave].els(v).forEach(e => {
      if (!e.org || !vale(e, v)) return;
      if (o.solo && !o.solo.includes(e.id)) return;
      if (o.orgs && !o.orgs.includes(e.org)) return;
      const r = caja(e); if (!r) return;
      contorno(px, m.R(r), e.org, o.a == null ? 1 : o.a, o.etiquetas !== false, o.t || 0);
    });
  }
  // atenua todo menos un rect (pantalla): para enfocar un bloque
  function foco(px, r, dst = PAPEL, a = 0.55) {
    const c = `rgba(13,16,32,${a})`;
    px.rect(dst.x, dst.y, dst.w, Math.max(0, r.y - dst.y), c);
    px.rect(dst.x, r.y + r.h, dst.w, Math.max(0, dst.y + dst.h - r.y - r.h), c);
    px.rect(dst.x, r.y, Math.max(0, r.x - dst.x), r.h, c);
    px.rect(r.x + r.w, r.y, Math.max(0, dst.x + dst.w - r.x - r.w), r.h, c);
  }
  // globo de texto 5x7 con fondo oscuro, apuntando a (ax, ay)
  function globo(px, x, y, s, c = COL.amarillo, ax, ay) {
    const lines = String(s).split('\n'); const w = Math.max(...lines.map(l => px.textW(l))) + 8, h = lines.length * 10 + 5;
    if (ax != null) px.line(ax, ay, clamp(ax, x, x + w), clamp(ay, y, y + h), c);
    px.rect(x, y, w, h, COL.negro); px.box(x, y, w, h, c);
    lines.forEach((l, i) => px.text(l, x + 4, y + 4 + i * 10, c));
    return { w, h };
  }

  // ------------------------------------------------------------------ entrar a un bloque
  // A = { clave, v, src, blk } (blk = rect del bloque en el mundo A, o id con A.id); B = { clave, v, src }
  // f en 0..1: 0-0.22 cursor y doble clic; 0.22-0.72 zoom hacia el bloque; 0.6-1 aparece el interior.
  // Si A.sinClic (o el mundo A tiene sinClic, como 'mcMapa': un area no es un subsistema) solo se resalta y hace zoom.
  // Devuelve el mapeo del mundo que quedo visible (A o B) para dibujar encima.
  function entrar(px, A, B, f, dst = PAPEL, _sinCursor = false) {
    const sinClic = _sinCursor || A.sinClic || (M[A.clave] && M[A.clave].sinClic);
    const cvA = mundo(A.clave, A.v), cvB = mundo(B.clave, B.v);
    const blkA = A.blk || rectDe(A.clave, A.id, A.v);
    const fin = aspecto(blkA, dst, 1.02);
    const fz = ease.inout((f - 0.22) / 0.5);
    let m;
    if (f < 0.72) {
      m = ver(px, cvA, mezcla(A.src, fin, fz), dst);
      const r = m.R(blkA);
      if (f < 0.22) {
        const g = f / 0.22, cx = lerp(dst.x + dst.w * 0.82, r.x + r.w / 2, ease.out(g / 0.6)), cy = lerp(dst.y + dst.h * 0.9, r.y + r.h / 2, ease.out(g / 0.6));
        px.box(Math.round(r.x) - 1, Math.round(r.y) - 1, Math.round(r.w) + 2, Math.round(r.h) + 2, COL.ambar);
        if (!sinClic) {
          if (g > 0.6) clic(px, cx, cy, (g - 0.6) / 0.4);
          cursor(px, Math.round(cx), Math.round(cy));
        }
      } else if (fz < 0.9) px.box(Math.round(r.x) - 1, Math.round(r.y) - 1, Math.round(r.w) + 2, Math.round(r.h) + 2, COL.ambar);
    }
    if (f >= 0.6) {
      const g = ease.out((f - 0.6) / 0.4);
      const ini = aspecto({ x: B.src.x + B.src.w * 0.06, y: B.src.y + B.src.h * 0.06, w: B.src.w * 0.88, h: B.src.h * 0.88 }, dst, 1);
      m = ver(px, cvB, f >= 1 ? B.src : mezcla(ini, B.src, g), dst, f >= 0.72 ? 1 : clamp((f - 0.6) / 0.12, 0, 1));
      if (f >= 1) m = mapa(B.src, dst);
    }
    return m;
  }
  // salir = entrar al reves (f de 0 a 1)
  function salir(px, A, B, f, dst = PAPEL) { return entrar(px, A, B, 1 - f, dst, true); }
  // porcentaje de zoom para la barra de estado durante entrar()
  function zoomTxt(A, f, dst = PAPEL) {
    const blkA = A.blk || rectDe(A.clave, A.id, A.v); const fin = aspecto(blkA, dst, 1.02);
    if (f >= 0.72 || f < 0.22) return '100%';
    const s = mezcla(A.src, fin, ease.inout((f - 0.22) / 0.5));
    return Math.round(100 * dst.w / s.w) + '%';
  }

  // camara entre dos vistas del mismo mundo (paneo); f 0..1
  function panear(px, clave, v, s0, s1, f, dst = PAPEL) { return ver(px, mundo(clave, v), mezcla(s0, s1, ease.inout(f)), dst); }

  return {
    C, ORG, M, PAPEL, t3, t3w, t5, cable, flechaPunta, cuadro, squiggle, pines, dibujar, dibujarEl, caja, mundo, el, rectDe,
    ventana, leyenda, aspecto, mezcla, ver, mapa, vista1, centrar, cursor, clic, pulso, contorno, marcar, foco, globo,
    entrar, salir, zoomTxt, panear, lienzo,
  };
})();
