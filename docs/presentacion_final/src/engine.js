// Motor de la presentacion final (copia del de docs/presentacion_equipo con capa de fotos, orador, reloj y transiciones).
'use strict';

const COL = {
  noche: '#0d1020', fondo: '#151a30', panel: '#1e2542', rejilla: '#262f52', linea: '#3a4570',
  tinta: '#eef1fb', gris: '#a9b2cc', grisO: '#6b7596', negro: '#070910',
  teal: '#3ad1c5', tealO: '#1d8a87', ambar: '#ffb347', naranja: '#ff7b29', rojo: '#ff4d5e',
  amarillo: '#ffe066', azul: '#5b8cff', azulO: '#2b3f8c', verde: '#7bd968', verdeO: '#3e8f45',
  morado: '#c77dff', tubo: '#8c95a8', tuboO: '#5d6577', cafe: '#4a3520', cafeC: '#8a6a3a', piso: '#232a47',
};

const ease = {
  lin: t => Math.max(0, Math.min(1, t)),
  out: t => { t = Math.max(0, Math.min(1, t)); return 1 - (1 - t) * (1 - t) * (1 - t); },
  inout: t => { t = Math.max(0, Math.min(1, t)); return t < .5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2; },
};
const lerp = (a, b, t) => a + (b - a) * t;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

// ---------------------------------------------------------------- lienzo de pixeles
function makePX(ctx, W, H) {
  const px = {
    W, H, ctx,
    clear(c = COL.fondo) { ctx.fillStyle = c; ctx.fillRect(0, 0, W, H); },
    rect(x, y, w, h, c) { ctx.fillStyle = c; ctx.fillRect(Math.round(x), Math.round(y), Math.round(w), Math.round(h)); },
    dot(x, y, c) { ctx.fillStyle = c; ctx.fillRect(Math.round(x), Math.round(y), 1, 1); },
    box(x, y, w, h, c) { // contorno de 1 px
      x = Math.round(x); y = Math.round(y); w = Math.round(w); h = Math.round(h);
      ctx.fillStyle = c; ctx.fillRect(x, y, w, 1); ctx.fillRect(x, y + h - 1, w, 1);
      ctx.fillRect(x, y, 1, h); ctx.fillRect(x + w - 1, y, 1, h);
    },
    panel(x, y, w, h, fill = COL.panel, edge = COL.linea) { px.rect(x, y, w, h, fill); px.box(x, y, w, h, edge); },
    line(x0, y0, x1, y1, c, dash = 0) { // Bresenham
      x0 = Math.round(x0); y0 = Math.round(y0); x1 = Math.round(x1); y1 = Math.round(y1);
      const dx = Math.abs(x1 - x0), dy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
      let err = dx + dy, n = 0; ctx.fillStyle = c;
      for (;;) {
        if (!dash || Math.floor(n / dash) % 2 === 0) ctx.fillRect(x0, y0, 1, 1);
        n++;
        if (x0 === x1 && y0 === y1) break;
        const e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
      }
    },
    circle(cx, cy, r, c, fill = false) {
      cx = Math.round(cx); cy = Math.round(cy); r = Math.round(r); ctx.fillStyle = c;
      for (let y = -r; y <= r; y++) for (let x = -r; x <= r; x++) {
        const d = x * x + y * y;
        if (fill ? d <= r * r + r : (d <= r * r + r && d >= r * r - r)) ctx.fillRect(cx + x, cy + y, 1, 1);
      }
    },
    text(s, x, y, c = COL.tinta, scale = 1, align = 'left') {
      s = String(s); const adv = FONT5x7.adv * scale; let w = s.length * adv - scale;
      if (align === 'center') x -= w / 2; else if (align === 'right') x -= w;
      x = Math.round(x); y = Math.round(y); ctx.fillStyle = c;
      for (const ch of s) {
        const gl = FONT5x7.glyph(ch);
        for (let r = 0; r < 7; r++) for (let q = 0; q < 5; q++) if (gl[r][q]) ctx.fillRect(x + q * scale, y + r * scale, scale, scale);
        x += adv;
      }
      return w;
    },
    textW(s, scale = 1) { return String(s).length * FONT5x7.adv * scale - scale; },
    label(s, x, y, c = COL.tinta, bg = COL.negro, align = 'left') { // texto con fondo
      const w = px.textW(s); let bx = align === 'center' ? x - w / 2 : align === 'right' ? x - w : x;
      px.rect(bx - 2, y - 2, w + 4, 11, bg); px.text(s, bx, y, c);
    },
    arrow(x0, y0, x1, y1, c, dash = 0) {
      px.line(x0, y0, x1, y1, c, dash);
      const a = Math.atan2(y1 - y0, x1 - x0), L = 4;
      px.line(x1, y1, x1 - L * Math.cos(a - 0.5), y1 - L * Math.sin(a - 0.5), c);
      px.line(x1, y1, x1 - L * Math.cos(a + 0.5), y1 - L * Math.sin(a + 0.5), c);
    },
    // punto a lo largo de una polilinea, s en [0,1]
    along(pts, s) {
      let L = 0; const seg = [];
      for (let i = 1; i < pts.length; i++) { const d = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]); seg.push(d); L += d; }
      let d = clamp(s, 0, 1) * L;
      for (let i = 0; i < seg.length; i++) {
        if (d <= seg[i] || i === seg.length - 1) { const t = seg[i] ? d / seg[i] : 0; return [lerp(pts[i][0], pts[i + 1][0], t), lerp(pts[i][1], pts[i + 1][1], t)]; }
        d -= seg[i];
      }
      return pts[pts.length - 1];
    },
    poly(pts, c, dash = 0) { for (let i = 1; i < pts.length; i++) px.line(pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1], c, dash); },
    stars(t, n = 40, seed = 3) { // fondo con puntos que parpadean
      for (let i = 0; i < n; i++) {
        const x = (i * 97 + seed * 31) % W, y = (i * 57 + seed * 13) % H;
        if (Math.sin(t * 1.3 + i) > 0.6) px.dot(x, y, COL.rejilla);
      }
    },
    grid(x, y, w, h, step, c = COL.rejilla) {
      for (let gx = x; gx <= x + w; gx += step) px.rect(gx, y, 1, h, c);
      for (let gy = y; gy <= y + h; gy += step) px.rect(x, gy, w, 1, c);
    },
  };
  return px;
}

// ---------------------------------------------------------------- dibujos del proyecto
const ART = {
  // dron visto de lado; cx = centro, y = altura del cuerpo; spin anima las helices
  droneSide(px, cx, y, t, color = COL.teal, opts = {}) {
    cx = Math.round(cx); y = Math.round(y);
    const tilt = opts.tilt || 0; // -1..1 inclina la carroceria visualmente
    px.rect(cx - 4, y, 9, 3, color);                 // cuerpo
    px.rect(cx - 3, y + 3, 7, 1, COL.grisO);
    px.rect(cx - 9, y + 1 + (tilt > 0.3 ? 1 : 0), 5, 1, COL.gris);  // brazos
    px.rect(cx + 5, y + 1 + (tilt < -0.3 ? 1 : 0), 5, 1, COL.gris);
    const f = Math.floor(t * 18) % 2;
    const lw = f ? 7 : 4;
    px.rect(cx - 7 - Math.floor(lw / 2), y - 1, lw, 1, COL.tinta);     // helices
    px.rect(cx + 7 - Math.floor(lw / 2), y - 1, lw, 1, COL.tinta);
    px.rect(cx - 7, y, 1, 1, COL.gris); px.rect(cx + 7, y, 1, 1, COL.gris);
    px.rect(cx - 6, y + 4, 1, 2, COL.grisO); px.rect(cx + 6, y + 4, 1, 2, COL.grisO); // patas
    if (opts.cam) { px.rect(cx - 1, y + 4, 3, 2, COL.negro); px.dot(cx, y + 5, COL.rojo); }
    if (opts.label) px.text(opts.label, cx, y - 10, opts.labelColor || color, 1, 'center');
  },
  // dron visto desde arriba (mapa)
  droneTop(px, cx, cy, t, color = COL.teal, label) {
    cx = Math.round(cx); cy = Math.round(cy);
    px.line(cx - 4, cy - 4, cx + 4, cy + 4, COL.gris); px.line(cx - 4, cy + 4, cx + 4, cy - 4, COL.gris);
    px.rect(cx - 1, cy - 1, 3, 3, color);
    const f = Math.floor(t * 14) % 2;
    for (const [dx, dy] of [[-4, -4], [4, -4], [-4, 4], [4, 4]]) {
      if (f) { px.rect(cx + dx - 2, cy + dy, 5, 1, COL.tinta); px.rect(cx + dx, cy + dy - 2, 1, 5, COL.tinta); }
      else px.circle(cx + dx, cy + dy, 2, COL.tinta);
    }
    if (label) px.text(label, cx, cy - 13, color, 1, 'center');
  },
  // tubo horizontal visto de lado
  pipe(px, x0, x1, y) {
    px.rect(x0, y, x1 - x0, 4, COL.tubo); px.rect(x0, y, x1 - x0, 1, COL.tinta); px.rect(x0, y + 3, x1 - x0, 1, COL.tuboO);
    for (let x = x0 + 18; x < x1; x += 32) px.rect(x, y - 1, 2, 6, COL.tuboO);
  },
  fire(px, cx, by, t, s = 1) { // llama que parpadea, base en by
    cx = Math.round(cx); by = Math.round(by);
    const h = Math.round((8 + 2 * Math.sin(t * 9)) * s);
    for (let i = 0; i < h; i++) {
      const w = Math.max(1, Math.round((h - i) * 0.55 * (0.8 + 0.3 * Math.sin(t * 13 + i))));
      const c = i < h * 0.35 ? COL.rojo : i < h * 0.7 ? COL.naranja : COL.amarillo;
      px.rect(cx - Math.floor(w / 2) + Math.round(Math.sin(t * 7 + i) * 0.8), by - i, w, 1, c);
    }
  },
  toma(px, cx, by, t) { // toma clandestina: valvula sobre el tubo con fuga
    cx = Math.round(cx); by = Math.round(by);
    px.rect(cx - 2, by - 6, 5, 6, COL.cafeC); px.rect(cx - 4, by - 8, 9, 2, COL.rojo); px.rect(cx, by - 10, 1, 2, COL.gris);
    const d = (t * 1.5) % 1;
    px.rect(cx + 3, by - 3 + Math.round(d * 8), 1, 2, COL.cafe);
    px.rect(cx + 3 + 2, by - 1 + Math.round(((d + 0.5) % 1) * 6), 1, 1, COL.cafe);
  },
  optitrack(px, x, y, t) { // camara del sistema de captura
    px.rect(x, y, 9, 6, COL.grisO); px.box(x, y, 9, 6, COL.gris);
    px.circle(x + 4, y + 3, 2, COL.negro, true); px.dot(x + 4, y + 3, Math.sin(t * 6) > 0 ? COL.rojo : COL.ambar);
    px.rect(x + 3, y + 6, 3, 3, COL.grisO);
  },
  jetson(px, x, y, t, label = true) {
    px.rect(x, y, 22, 14, COL.verdeO); px.box(x, y, 22, 14, COL.verde);
    px.rect(x + 6, y + 3, 10, 8, COL.negro); px.rect(x + 8, y + 5, 6, 4, COL.grisO);
    for (let i = 0; i < 4; i++) px.rect(x + 2, y + 3 + i * 2, 2, 1, COL.amarillo);
    px.dot(x + 19, y + 2, Math.floor(t * 3) % 2 ? COL.verde : COL.negro);
    if (label) px.text('JETSON', x + 11, y + 17, COL.verde, 1, 'center');
  },
  pc(px, x, y, t, label = 'PC', color = COL.azul) {
    px.rect(x, y, 26, 18, COL.negro); px.box(x, y, 26, 18, color);
    for (let i = 0; i < 4; i++) px.rect(x + 3, y + 3 + i * 3, 6 + ((i * 7 + Math.floor(t * 2)) % 12), 1, color);
    px.rect(x + 10, y + 18, 6, 3, COL.grisO); px.rect(x + 6, y + 21, 14, 1, COL.gris);
    if (label) px.text(label, x + 13, y + 25, color, 1, 'center');
  },
  router(px, x, y, t) {
    px.rect(x, y + 6, 18, 6, COL.grisO); px.box(x, y + 6, 18, 6, COL.gris);
    px.rect(x + 3, y, 1, 6, COL.gris); px.rect(x + 14, y, 1, 6, COL.gris);
    px.dot(x + 5, y + 9, Math.floor(t * 4) % 2 ? COL.verde : COL.verdeO);
    px.dot(x + 8, y + 9, Math.floor(t * 5) % 2 ? COL.verde : COL.verdeO);
  },
  packet(px, x, y, c = COL.amarillo) { px.rect(x - 2, y - 2, 4, 4, c); px.box(x - 2, y - 2, 4, 4, COL.negro); },
  marker(px, x, y, c, t) { // objetivo marcado en el mapa
    const r = 3 + Math.floor((t * 3) % 2);
    px.circle(x, y, r, c); px.dot(x, y, c);
  },
  check(px, x, y, c = COL.verde) { px.line(x, y + 2, x + 2, y + 4, c); px.line(x + 2, y + 4, x + 6, y - 1, c); },
  cross(px, x, y, c = COL.rojo) { px.line(x, y, x + 5, y + 5, c); px.line(x, y + 5, x + 5, y, c); },
  battery(px, x, y, frac, c = COL.verde) {
    px.box(x, y, 12, 6, COL.gris); px.rect(x + 12, y + 2, 1, 2, COL.gris);
    px.rect(x + 1, y + 1, Math.round(10 * clamp(frac, 0, 1)), 4, frac < 0.25 ? COL.rojo : c);
  },
  // grafica en pixeles: series = [{pts:[[x,y]...], color, dash}], ejes con escalas reales
  plot(px, box, xr, yr, series, opts = {}) {
    const { x, y, w, h } = box; const prog = opts.prog == null ? 1 : opts.prog;
    px.rect(x, y, w, h, COL.noche); px.box(x, y, w, h, COL.linea);
    const X = v => x + 1 + (v - xr[0]) / (xr[1] - xr[0]) * (w - 3);
    const Y = v => y + h - 2 - (v - yr[0]) / (yr[1] - yr[0]) * (h - 3);
    for (const tk of (opts.yticks || [])) {
      const yy = Math.round(Y(tk)); px.line(x + 1, yy, x + w - 2, yy, COL.rejilla, 2);
      px.text(opts.yfmt ? opts.yfmt(tk) : String(tk), x - 2, yy - 3, COL.gris, 1, 'right');
    }
    for (const tk of (opts.xticks || [])) {
      const xx = Math.round(X(tk)); px.rect(xx, y + h, 1, 2, COL.gris);
      px.text(opts.xfmt ? opts.xfmt(tk) : String(tk), xx, y + h + 4, COL.gris, 1, 'center');
    }
    const xmax = xr[0] + (xr[1] - xr[0]) * prog;
    for (const s of series) {
      let prev = null;
      for (const p of s.pts) {
        if (p[0] > xmax) break;
        const q = [X(p[0]), Y(clamp(p[1], yr[0], yr[1]))];
        if (prev) px.line(prev[0], prev[1], q[0], q[1], s.color, s.dash || 0);
        prev = q;
      }
    }
    if (opts.xlabel) px.text(opts.xlabel, x + w, y + h + 13, COL.gris, 1, 'right');
    if (opts.ylabel) px.text(opts.ylabel, x + 2, y - 10, COL.gris);
    return { X, Y };
  },
};

// ---------------------------------------------------------------- mazo
const DECK = (() => {
  const slides = [];
  const reduced = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  let idx = 0, step = 0, stepStart = performance.now(), raf = 0, scene = null, px = null, trans = 0, reloj0 = null;
  const t0 = performance.now();
  const ST_FIJO = (() => { try { const m = /[?&]st=([\d.]+)/.exec(location.search || ''); return m ? +m[1] : null; } catch (e) { return null; } })();
  const $ = s => document.querySelector(s);

  function add(def) { slides.push(def); }

  function buildDots() {
    const nav = $('#secciones'); nav.innerHTML = '';
    const secs = [];
    slides.forEach((s, i) => { if (!secs.length || secs[secs.length - 1].nombre !== s.seccion) secs.push({ nombre: s.seccion, i }); });
    secs.forEach(sec => {
      const b = document.createElement('button'); b.type = 'button'; b.className = 'sec'; b.textContent = sec.nombre;
      b.addEventListener('click', () => go(sec.i, 0)); b.dataset.i = sec.i; nav.appendChild(b);
    });
    const ov = $('#indice-lista'); ov.innerHTML = '';
    slides.forEach((s, i) => {
      const b = document.createElement('button'); b.type = 'button'; b.className = 'ind';
      b.innerHTML = `<span class="ind-n">${String(i + 1).padStart(2, '0')}</span><span class="ind-s">${s.seccion}</span><span class="ind-t">${s.titulo}</span>`;
      b.addEventListener('click', () => { toggleIndice(false); go(i, 0); }); ov.appendChild(b);
    });
  }

  function render() {
    const s = slides[idx];
    const st = $('#stage');
    st.dataset.layout = s.layout || 'split';
    $('#kicker').textContent = s.kicker || s.seccion;
    $('#orador').textContent = s.orador ? '▶ ' + s.orador : '';
    const ti = $('#titulo'); ti.textContent = s.titulo; ti.classList.remove('entra'); void ti.offsetWidth; ti.classList.add('entra');
    $('#capa').innerHTML = s.capa || '';
    const ocultas = [...document.querySelectorAll('#capa [data-paso], #extra [data-paso]')].filter(el => +el.dataset.paso > step || (el.dataset.hasta != null && step > +el.dataset.hasta));
    ocultas.forEach(el => { el.style.transition = 'none'; el.classList.add('apagado'); }); void document.body.offsetWidth; ocultas.forEach(el => { el.style.transition = ''; });
    trans = performance.now();
    const pts = $('#puntos'); pts.innerHTML = '';
    (s.puntos || []).forEach((p, i) => {
      const li = document.createElement('li');
      const paso = Array.isArray(p) ? p[0] : 0; const txt = Array.isArray(p) ? p[1] : p;
      li.innerHTML = txt; li.dataset.paso = paso; pts.appendChild(li);
    });
    const ext = $('#extra'); ext.innerHTML = s.html || '';
    $('#notas-texto').innerHTML = s.notas || '';
    $('#contador').textContent = `${idx + 1} / ${slides.length}`;
    document.querySelectorAll('#secciones .sec').forEach(b => {
      const i = +b.dataset.i; const nxt = [...document.querySelectorAll('#secciones .sec')].map(x => +x.dataset.i).filter(v => v > i)[0] ?? slides.length;
      b.classList.toggle('on', idx >= i && idx < nxt);
    });
    // lienzo
    const cv = $('#escena');
    const [W, H] = s.lienzo || ({ split: [256, 144], wide: [384, 144], full: [320, 180], texto: [256, 144] }[s.layout || 'split']);
    cv.width = W; cv.height = H; cv.hidden = !s.escena;
    const ctx = cv.getContext('2d'); ctx.imageSmoothingEnabled = false;
    px = makePX(ctx, W, H);
    scene = s.escena || null;
    try { history.replaceState(null, '', '#d' + (idx + 1)); } catch (e) { }
    applyStep();
  }

  function applyStep() {
    const s = slides[idx];
    document.querySelectorAll('#puntos li').forEach(li => {
      li.classList.toggle('apagado', +li.dataset.paso > step);
      if (+li.dataset.paso === step) { li.classList.remove('entra'); void li.offsetWidth; li.classList.add('entra'); }
    });
    document.querySelectorAll('#extra [data-paso], #capa [data-paso]').forEach(el => el.classList.toggle('apagado', +el.dataset.paso > step || (el.dataset.hasta != null && step > +el.dataset.hasta)));
    const n = s.pasos || 0;
    $('#pasos').innerHTML = n ? Array.from({ length: n + 1 }, (_, i) => `<i class="${i <= step ? 'on' : ''}"></i>`).join('') : '';
    $('#paso-txt').textContent = s.leyendas && s.leyendas[step] ? s.leyendas[step] : '';
    stepStart = performance.now();
    if (s.alPaso) try { s.alPaso(step); } catch (e) { console.error(e); }
  }

  function frame(now) {
    raf = requestAnimationFrame(frame);
    if (!scene || !px) return;
    let t = Math.max(0, (now - t0) / 1000), st = Math.max(0, (now - stepStart) / 1000);
    if (ST_FIJO != null) { st = ST_FIJO; t = 10 + ST_FIJO; } // depuracion: ?st=2.5 congela la animacion en ese segundo del paso
    try { scene(px, reduced ? 0 : t, step, reduced ? 99 : st); } catch (e) { console.error(e); cancelAnimationFrame(raf); }
    const k = (now - trans) / 420; // disolucion en bloques al cambiar de diapositiva
    if (!reduced && k < 1 && ST_FIJO == null) {
      const B = 8;
      for (let by = 0; by < px.H; by += B) for (let bx = 0; bx < px.W; bx += B) {
        const h = Math.sin(bx * 12.9898 + by * 78.233) * 43758.5453; if (h - Math.floor(h) > k) px.rect(bx, by, B, B, COL.noche);
      }
    }
  }

  function go(i, s = 0) {
    idx = clamp(i, 0, slides.length - 1); step = s === 'fin' ? (slides[idx].pasos || 0) : s; render();
  }
  function relojTxt() {
    const el = $('#reloj'); if (!el) return;
    const mmss = v => `${String(Math.floor(v / 60)).padStart(2, '0')}:${String(Math.floor(v % 60)).padStart(2, '0')}`;
    let plan = 0; for (let i = 0; i <= idx; i++) plan += slides[i].seg || 0;
    const tot = slides.reduce((a, s) => a + (s.seg || 0), 0);
    if (reloj0 == null) { el.innerHTML = `plan ${mmss(plan)} / ${mmss(tot)}`; return; }
    const e = (performance.now() - reloj0) / 1000;
    el.innerHTML = `<span class="${e > plan + 20 ? 'tarde' : 'bien'}">${mmss(e)}</span> · plan ${mmss(plan)} / ${mmss(tot)}`;
  }
  function next() { if (reloj0 == null) reloj0 = performance.now(); const n = slides[idx].pasos || 0; if (step < n) { step++; applyStep(); } else if (idx < slides.length - 1) go(idx + 1, 0); }
  function prev() { if (step > 0) { step--; applyStep(); } else if (idx > 0) go(idx - 1, 'fin'); }
  function toggleNotas(v) { const p = $('#notas'); p.hidden = v == null ? !p.hidden : !v; $('#btn-notas').setAttribute('aria-pressed', String(!p.hidden)); }
  function toggleIndice(v) { const p = $('#indice'); p.hidden = v == null ? !p.hidden : !v; }

  function fit() {
    const st = $('#stage'); const wrap = $('#marco');
    const k = Math.min(wrap.clientWidth / 1280, wrap.clientHeight / 720);
    st.style.transform = `scale(${k})`;
  }

  function start() {
    buildDots();
    const m = /^#d(\d+)(?:-p(\d+))?$/.exec(location.hash || '');
    go(m ? +m[1] - 1 : 0, m && m[2] ? Math.min(+m[2], slides[+m[1] - 1] ? (slides[+m[1] - 1].pasos || 0) : 0) : 0);
    $('#btn-sig').addEventListener('click', next);
    $('#btn-ant').addEventListener('click', prev);
    $('#btn-notas').addEventListener('click', () => toggleNotas());
    $('#btn-indice').addEventListener('click', () => toggleIndice());
    $('#indice-cerrar').addEventListener('click', () => toggleIndice(false));
    $('#escena').addEventListener('click', next);
    document.addEventListener('keydown', e => {
      if (e.target.closest && e.target.closest('input,textarea')) return;
      if (['ArrowRight', 'PageDown', ' ', 'Enter'].includes(e.key)) { e.preventDefault(); next(); }
      else if (['ArrowLeft', 'PageUp', 'Backspace'].includes(e.key)) { e.preventDefault(); prev(); }
      else if (e.key === 'n' || e.key === 'N') toggleNotas();
      else if (e.key === 'Escape' || e.key === 'i' || e.key === 'I') toggleIndice();
      else if (e.key === 't' || e.key === 'T') { reloj0 = null; relojTxt(); }
      else if (e.key === 'Home') go(0, 0); else if (e.key === 'End') go(slides.length - 1, 'fin');
    });
    let x0 = null;
    $('#marco').addEventListener('touchstart', e => { x0 = e.touches[0].clientX; }, { passive: true });
    $('#marco').addEventListener('touchend', e => { if (x0 == null) return; const dx = e.changedTouches[0].clientX - x0; if (Math.abs(dx) > 40) (dx < 0 ? next : prev)(); x0 = null; });
    window.addEventListener('resize', fit); fit();
    window.addEventListener('hashchange', () => { const m2 = /^#d(\d+)$/.exec(location.hash || ''); if (m2 && +m2[1] - 1 !== idx) go(+m2[1] - 1, 0); });
    raf = requestAnimationFrame(frame);
    setInterval(relojTxt, 250); relojTxt();
  }
  return { add, start, slides, get idx() { return idx; } };
})();
