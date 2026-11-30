// 10 Origen · 07 Antes/despues en numeros y linea de tiempo de git (51 commits)
(() => {
  // lineas de codigo agregadas (git ls-files, wc -l; resumen de origen). Total ~47 269
  const PARTES = [
    { n: 'WEB', v: 23310, c: COL.verde },
    { n: 'MATLAB', v: 14705, c: COL.azul },
    { n: 'SIM 3D', v: 5066, c: COL.teal },
    { n: 'VISION', v: 3488, c: COL.naranja },
    { n: 'LAB', v: 700, c: COL.cafeC },
  ];
  const BASE_Y = 132, ESC = 110 / 47300;       // px por linea
  const ANTES = 882;                             // 13 de Motor_Mapping + ~869 en MATLAB Function de los .slx
  const fmt = v => (v / 1000).toFixed(1) + 'K';
  // commits por dia (git log --date=short)
  const DIAS = [[19, 3], [20, 2], [21, 0], [22, 6], [23, 6], [24, 6], [25, 3], [26, 3], [27, 0], [28, 3], [29, 18], [30, 1]];
  const TX = d => 214 + (d - 19) * 14, TB = 112, TS = 4.4;
  const HITOS = [
    { d: 20, txt: '1 DRON', y: 72, c: COL.gris },
    { d: 22, txt: 'DUAL', y: 52, c: COL.teal },
    { d: 23, txt: 'PC LAB', y: 38, c: COL.azul },
    { d: 29, txt: '6/6', y: 13, c: COL.verde },
    { d: 30, txt: 'ESTANDAR', y: 2, c: COL.amarillo, der: true },
  ];

  DECK.add({
    seccion: 'Origen',
    titulo: 'Antes y después, en números y en git',
    layout: 'wide',
    puntos: [
      'Antes: 2 modelos .slx (1 124 + 378 bloques), 1 binario, unas 880 líneas de MATLAB, 1 dron y 9 waypoints fijos.',
      [1, 'Hoy: ≈ 47 300 líneas nuevas (Python, MATLAB, JS) y 5 modelos nuevos exportados a 5 versiones de MATLAB.'],
      [2, '<b>51 commits</b> en 12 días: pre-proyecto 19-20 nov (5) y sistema dual 22-30 nov (46).'],
      [3, '29-nov: primer vuelo dual, primera misión <b>6/6</b> (02:28), MPC a bordo (06:03) y estándares de las 16:25 y 16:45.'],
    ],
    pasos: 3,
    leyendas: [
      'Paso 0: antes: 2 modelos, 1 binario, 1 dron y 9 waypoints fijos',
      'Paso 1: hoy: unas 47 300 líneas de código nuevo encima del original',
      'Paso 2: 51 commits del 19 al 30-nov; el 29-nov tuvo 18',
      'Paso 3: hitos: dual (22), PC del lab (23), 6/6 (29), estándar (30)',
    ],
    notas: '<p>Para cerrar el origen, la proporción. El original es pequeño en texto pero muy denso: 1 124 bloques en el dron y 378 en tierra, un binario y unas 880 líneas de MATLAB; resuelve el vuelo de un dron que sigue 9 puntos fijos.</p>' +
      '<p>Lo nuestro son unas 47 300 líneas de código versionado, sin contar datos, imágenes ni los .slx: casi la mitad es la estación web en Python con sus pruebas, luego la librería y los scripts de MATLAB, el simulador 3D, la visión y los lanzadores del laboratorio. Es una cifra aproximada e incluye unas 1 200 líneas del pre-proyecto del 20-nov.</p>' +
      '<p>En git son 51 commits en 12 días. El 22-nov entró el sistema dual en un solo commit de 313 archivos; el 23-nov la PC del laboratorio compiló la tierra PID; el 29-nov concentra 18 commits: primer vuelo dual, la primera misión 6 de 6 a las 02:28, el MPC a bordo a las 06:03 y por la tarde los dos vuelos estándar. El 30-nov se congeló ese estándar.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.grid(0, 0, 384, 144, 16, 'rgba(38,47,82,0.30)');
      // ---- izquierda: antes
      px.panel(2, 2, 84, 76, COL.negro, COL.gris);
      ['ANTES', '2 MODELOS', '1502 BLOQUES', '1 BINARIO', '1 DRON', '9 WAYPOINTS', 'SIN CAMARA'].forEach((s, i) => px.text(s, 7, 6 + i * 10, i === 0 ? COL.amarillo : COL.gris));
      px.rect(84, BASE_Y, 120, 1, COL.linea);
      const ha = Math.max(2, Math.round(ANTES * ESC));
      px.rect(87, BASE_Y - ha, 14, ha, COL.gris);
      px.text('0.9K', 94, BASE_Y - ha - 10, COL.gris, 1, 'center');
      px.text('ANTES', 94, 135, COL.gris, 1, 'center');
      // ---- despues: bloques de lineas que se apilan
      if (paso >= 1) {
        let y = BASE_Y; const ly = [104, 58, 36, 26, 16];
        PARTES.forEach((p, i) => {
          const h = Math.max(2, Math.round(p.v * ESC)), d = i * 0.3, k = paso === 1 ? ease.out((st - d) / 0.5) : 1;
          if (k <= 0) { y -= h; return; }
          const yy = Math.round(lerp(-h, y - h, k));
          px.rect(112, yy, 18, h, p.c); px.rect(112, yy, 18, 1, 'rgba(255,255,255,0.35)');
          if (k >= 1) {
            px.line(131, y - h / 2, 136, ly[i] + 3, p.c);
            px.text(p.n + ' ' + fmt(p.v), 138, ly[i], p.c);
          }
          y -= h;
        });
        px.text('HOY', 121, 135, COL.tinta, 1, 'center');
        if (paso > 1 || st > 1.8) px.text('47.3K', 119, y - 11, COL.amarillo, 1, 'center');
      }
      // ---- derecha: commits por dia
      if (paso >= 2) {
        px.text('COMMITS POR DIA: 51', 214, 2, COL.tinta);
        px.rect(210, TB, 172, 1, COL.linea);
        DIAS.forEach(([d, n], i) => {
          const x = TX(d), k = paso === 2 ? ease.out((st - i * 0.08) / 0.5) : 1;
          const h = Math.round(n * TS * clamp(k, 0, 1));
          const c = d <= 20 ? COL.amarillo : d === 29 ? COL.verde : COL.teal;
          if (h > 0) { px.rect(x, TB - h, 8, h, c); px.rect(x, TB - h, 8, 1, 'rgba(255,255,255,0.35)'); }
          if (k >= 1 && n > 0) px.text(String(n), x + 4, TB - h - 9, COL.gris, 1, 'center');
          px.text(String(d), x + 4, 116, d === 21 || d === 27 ? COL.grisO : COL.gris, 1, 'center');
        });
        px.text('NOVIEMBRE 2026', 297, 127, COL.gris, 1, 'center');
        px.text('PRE', TX(19) + 11, 136, COL.amarillo, 1, 'center');
        px.text('SISTEMA DUAL', TX(26), 136, COL.teal, 1, 'center');
      }
      // ---- hitos
      if (paso >= 3) {
        HITOS.forEach((h, i) => {
          const k = ease.out((st - i * 0.25) / 0.4);
          if (k <= 0) return;
          const n = DIAS.find(r => r[0] === h.d)[1], x = TX(h.d) + 4, top = TB - Math.round(n * TS) - 10;
          px.line(x, h.y + 9, x, top, h.c, 1);
          if (h.der) px.text(h.txt, 382, h.y, h.c, 1, 'right');
          else px.label(h.txt, x, h.y, h.c, COL.negro, 'center');
        });
      }
    },
  });
})();
