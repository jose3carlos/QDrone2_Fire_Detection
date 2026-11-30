// 40 Modos · 6) Los números de los vuelos estándar: vuelo_162546 (PID) vs vuelo_164516 (crackhead)
// Datos: docs/informe_vuelo_dual_29nov/{pid_1625,mpc_1645}/metricas.json (s desde que empieza MISSION) y ESTANDAR_29NOV.md
(() => {
  const V = [
    { n: 'PID', h: '16:25', c: COL.azul, mision: 108.93, total: 140.0,
      det: [3.64, 3.31, 16.59, 49.88, 56.28, 63.81], vis: [60.52, 67.56, 78.44, 91.26, 98.35, 108.95],
      fases: [9.82, 1.98, 108.93, 12.84, 6.36] },
    { n: 'CRACKHEAD', h: '16:45', c: COL.naranja, mision: 79.68, total: 106.9,
      det: [3.69, 4.35, 16.04, 45.59, 52.24, 58.46], vis: [15.14, 30.74, 40.26, 59.96, 73.66, 79.70],
      fases: [9.90, 1.98, 79.68, 8.96, 6.30] },
  ];
  const FASES = [['TAKEOFF', COL.gris], ['HOVER', COL.amarillo], ['MISSION', COL.tealO], ['RETURN', COL.verde], ['LANDING', COL.cafeC]];
  const X0 = 80, KM = 2.6, KT = 1.9;   // px por segundo: línea de MISSION y barra START->DONE
  const XM = s => X0 + s * KM;

  function moneda(px, x, y) { px.circle(x, y, 2, COL.ambar, true); px.dot(x, y - 1, COL.amarillo); }

  DECK.add({
    seccion: 'Modos',
    titulo: 'Los números de los vuelos estándar',
    layout: 'wide',
    puntos: [
      'Mismas piezas y cámara: E detecta casi a los mismos segundos. Los dos: DONE sin alertas, <b>6/6</b> detectados y visitados.',
      [1, 'Lo que cambia es el respondedor: primera visita a los <b>61 s</b> en PID contra <b>15 s</b> en crackhead.'],
      [2, 'START→DONE: <b>140.0 s contra 106.9 s (−24 %)</b>; casi todo sale de MISSION: 108.9 contra 79.7 s.'],
      [3, 'Ojo: RETURN_HOME (12.8 contra 9.0 s) incluye lo que tarda el operador en apretar LAND ALL.'],
    ],
    pasos: 3,
    leyendas: [
      'MISSION de cada vuelo; marcas teal = cuándo E ve cada pieza',
      'monedas = visitas de R; en PID la primera llega hasta los 61 s',
      'START->DONE por fase: la diferencia está casi toda en MISSION',
      'crackhead: -24 %; el regreso incluye el tiempo del operador',
    ],
    notas: '<p>Estos son los dos vuelos que el profesor tomó como estándar el 29-nov: vuelo_162546 en modo PID a las 16:25 y vuelo_164516 en crackhead a las 16:45. Las seis piezas estaban en el mismo lugar (a 6 cm o menos) y los dos terminaron en DONE sin alertas, con 6 de 6 detectadas y visitadas.</p><p>Fíjense en las marcas de arriba de cada barra: son el primer segundo en que la cámara del explorador vio cada pieza, y salen casi iguales en los dos vuelos. La diferencia está en las monedas, que son las visitas del respondedor: en PID la primera fue a los 61 s, porque el guard lo tuvo esperando a que el explorador se alejara; en crackhead fue a los 15 s, porque podía pasar por debajo.</p><p>Por eso MISSION bajó de 108.9 a 79.7 s, y de START a DONE de 140.0 a 106.9 s, un 24 % menos. Un detalle honesto: auto_land está apagado, así que RETURN_HOME y el total incluyen lo que tardó el operador en apretar LAND ALL.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      // leyenda
      px.rect(X0, 3, 1, 6, COL.teal); px.text('E VE LA PIEZA', X0 + 4, 3, COL.teal);
      moneda(px, X0 + 96, 6); px.text('R LA VISITA', X0 + 101, 3, COL.ambar);
      px.text('S DESDE MISSION', 380, 3, COL.grisO, 1, 'right');

      const crece = paso === 0 ? ease.out(st / 1.4) : 1;
      const cabeza = paso === 1 ? lerp(0, 112, ease.lin(st / 4)) : paso > 1 ? 999 : -1; // segundo que barre las visitas
      V.forEach((v, i) => {
        const y = 13 + i * 28;
        px.text(v.n, 4, y + 7, v.c); px.text(v.h, 4, y + 16, COL.grisO);
        // detecciones
        v.det.forEach(s => { if (s * KM <= v.mision * KM * crece) px.rect(XM(s), y, 1, 5, COL.teal); });
        // barra de MISSION
        const w = v.mision * KM * crece;
        px.rect(X0, y + 6, w, 9, v.c);
        if (crece > 0.8) px.text('MISSION ' + v.mision.toFixed(1) + ' S', X0 + w - 3, y + 7, COL.negro, 1, 'right');
        // visitas
        v.vis.forEach((s, k) => {
          if (s > cabeza) return;
          const caida = paso === 1 ? ease.out((cabeza - s) / 6) : 1;
          moneda(px, XM(s), lerp(y + 6, y + 19, caida));
        });
        if (cabeza >= v.vis[0]) px.text('1A ' + Math.round(v.vis[0]) + ' S', XM(v.vis[0]) - 5, y + 17, COL.ambar, 1, 'right');
      });
      if (paso === 1 && cabeza < 111) px.rect(XM(cabeza), 11, 1, 50, COL.amarillo);
      // eje
      px.rect(X0, 66, 110 * KM, 1, COL.linea);
      for (let s = 0; s <= 100; s += 20) { px.rect(XM(s), 66, 1, 3, COL.gris); px.text(String(s), XM(s), 70, COL.gris, 1, 'center'); }

      // START -> DONE por fase
      px.text('START -> DONE POR FASE', 4, 82, paso >= 2 ? COL.tinta : COL.grisO);
      if (paso >= 2) {
        const a = paso === 2 ? ease.out(st / 1.6) : 1;
        V.forEach((v, i) => {
          const y = 92 + i * 12;
          px.text(v.n, 4, y + 1, v.c);
          let x = X0;
          const lim = X0 + v.total * KT * a;
          v.fases.forEach((d, k) => {
            const w = d * KT, x1 = Math.min(x + w, lim);
            if (x1 > x) px.rect(x, y, x1 - x - (k < 4 ? 1 : 0), 9, FASES[k][1]);
            if (paso >= 3 && k === 3) px.box(x - 1, y - 1, w + 1, 11, COL.amarillo);
            x += w;
          });
          if (a > 0.95) px.text(v.total.toFixed(1), X0 + v.total * KT + 4, y + 1, COL.tinta);
        });
        // leyenda de fases
        let lx = X0;
        FASES.forEach(([n, c]) => { px.rect(lx, 119, 5, 5, c); px.text(n, lx + 8, 118, COL.gris); lx += 14 + px.textW(n); });
      }
      if (paso >= 3) {
        const a = ease.out(st / 0.6);
        if (a > 0.2) px.label('-24 %', X0 + 106.9 * KT + 62, 105, COL.verde, COL.negro, 'center');
        px.text('RETURN INCLUYE ESPERAR A QUE EL OPERADOR APRIETE LAND ALL', 192, 134, COL.amarillo, 1, 'center');
      } else {
        px.text('LOS DOS: DONE SIN ALERTAS, 6/6 DETECTADOS Y 6/6 VISITADOS', 192, 134, COL.verde, 1, 'center');
      }
    },
  });
})();
