// 70c Cierre: margenes del estandar que quedaron justos y lo que falta (MPC, Etapa 9c)
(() => {
  // Fuentes: ESTANDAR_29NOV.md:153-167 (Margenes conocidos); INFORME_VUELO_DUAL_29NOV.md:370-386 (§7.7);
  // CHECKLIST_LABORATORIO.md:303-307 (9c en pausa) y 316-324 (pendientes del MPC); HALLAZGOS_PC_LAB_23NOV.md:372, 414.
  // Vuelos del 30-nov: docs/informe_vuelos_30nov/README.md (tabla de comparación: 0.191 m, 0.785 m, 5.6 s, 13.4°).
  const PW = 122, PH = 67;
  const POS = [[4, 4], [131, 4], [258, 4], [4, 74], [131, 74], [258, 74]];
  const TIT = ['HUNDIMIENTO DE R', 'ΔZ SIN MARGEN', 'PITCH MAXIMO DE E', 'BATERIA DEL DRON 1', 'R EN EL BORDE (PID)', 'ETAPA 9C: EN PAUSA'];

  function lineas(px, x, y, l1, c1, l2) {
    px.text(l1, x + PW / 2, y + 48, c1, 1, 'center');
    px.text(l2, x + PW / 2, y + 57, COL.gris, 1, 'center');
  }

  const DIB = [
    // 1. el downwash del explorador hunde al respondedor: 0.122 m en el estándar y 0.191 m el 30-nov (60 px/m)
    (px, x, y, t, st) => {
      const cx = x + 50, ref = y + 30, k = ease.out(st / 1.4), k2 = ease.out((st - 1.8) / 1.2);
      ART.droneSide(px, cx, y + 12, t, COL.teal);
      for (let i = 0; i < 4; i++) for (let j = 0; j < 3; j++) {
        const yy = y + 18 + ((t * 18 + i * 5 + j * 2) % 9);
        px.rect(cx - 8 + j * 7 + (i % 2), yy, 1, 2, 'rgba(91,140,255,0.8)');
      }
      px.line(cx - 26, ref, cx + 26, ref, COL.ambar, 2);
      px.line(cx - 26, ref + 6, cx + 26, ref + 6, COL.rojo, 2);
      px.text('-0.10', cx + 30, ref + 3, COL.rojo);
      px.text('Z_R', cx + 30, ref - 6, COL.ambar);
      ART.droneSide(px, cx, ref - 2 + Math.round(7.3 * k + 4.2 * k2), t + 0.3, COL.ambar);
      lineas(px, x, y, '0.122 / 0.191 M', COL.rojo, 'ESTANDAR / 30-NOV');
    },
    // 2. las consignas quedan exactamente en dz_min: el error de altura cruza el minimo
    (px, x, y, t) => {
      const cx = x + 44, yE = y + 18, yR = y + 42;            // 0.80 m = 24 px
      px.line(cx - 30, yE, cx + 20, yE, COL.teal, 2); px.line(cx - 30, yR, cx + 20, yR, COL.ambar, 2);
      const dE = Math.round(2 * Math.sin(t * 2)), dR = -Math.round(2 + 1.5 * Math.sin(t * 2.6 + 1));
      ART.droneSide(px, cx - 8, yE - 2 + dE, t, COL.teal); ART.droneSide(px, cx - 8, yR - 2 + dR, t + 0.3, COL.ambar);
      const gap = (yR + dR) - (yE + dE), rojo = gap < yR - yE;
      const rx = cx + 30;
      px.line(rx, yE + dE + 1, rx, yR + dR - 1, rojo ? COL.rojo : COL.verde);
      px.rect(rx - 2, yE + dE, 5, 1, rojo ? COL.rojo : COL.verde); px.rect(rx - 2, yR + dR, 5, 1, rojo ? COL.rojo : COL.verde);
      px.text(rojo ? '<0.8' : '0.80', rx + 5, (yE + yR) / 2 - 3, rojo ? COL.rojo : COL.verde);
      lineas(px, x, y, 'CONSIGNAS: 0.80 M', COL.ambar, 'APILADOS 0.81/0.785');
    },
    // 3. el explorador se inclina 12.8 grados en el estandar y 13.4 el 30-nov (crackhead); la vision descarta arriba de 15
    (px, x, y, t, st) => {
      const cx = x + 40, cy = y + 30, L = 26, k = ease.out(st / 1.2);
      const a = (13.4 * k) * Math.PI / 180, a15 = 15 * Math.PI / 180;
      px.line(cx - L, cy, cx + L, cy, COL.grisO, 2);
      px.line(cx, cy, cx + L * Math.cos(a15), cy - L * Math.sin(a15), COL.rojo, 2);
      for (const o of [-1, 0, 1]) px.line(cx - (L - 6) * Math.cos(a), cy + (L - 6) * Math.sin(a) + o, cx + (L - 6) * Math.cos(a), cy - (L - 6) * Math.sin(a) + o, o ? COL.teal : COL.tealO);
      px.rect(cx - 3, cy - 2, 7, 5, COL.teal);
      px.text('15°', cx + L + 4, cy - 12, COL.rojo);
      px.text('13.4°', cx + L + 4, cy - 2, COL.teal);
      lineas(px, x, y, '13.4° DE 15° MAX', COL.ambar, 'ESTANDAR: 12.8°');
    },
    // 4. bateria: 14.32 V en el aire contra el AUTOLAND en 14.0 V
    (px, x, y, t, st) => {
      const bx = x + 10, by = y + 16, bw = 96, bh = 12, k = ease.inout(st / 1.8);
      const V = v => bx + 1 + (v - 13.5) / (16.5 - 13.5) * (bw - 2);
      const v = lerp(16.42, 14.32, k);
      px.box(bx, by, bw, bh, COL.gris); px.rect(bx + bw, by + 3, 2, bh - 6, COL.gris);
      px.rect(bx + 1, by + 1, Math.round(V(v) - bx - 1), bh - 2, v < 14.8 ? COL.ambar : COL.verde);
      px.rect(Math.round(V(14.0)), by - 3, 1, bh + 6, COL.rojo);
      px.text('14.0', V(14.0), by + bh + 4, COL.rojo, 1, 'center');
      px.text(v.toFixed(2) + ' V', bx + bw - 2, by + bh + 4, COL.tinta, 1, 'right');
      lineas(px, x, y, '14.32 V EN EL AIRE', COL.ambar, 'AUTOLAND A 14.0 V');
    },
    // 5. vista desde arriba del borde superior: arena 1.5, envolvente 1.2, R llego a 1.42
    (px, x, y, t, st) => {
      const Y = v => y + 14 + (1.5 - v) * 80;   // 1.5 -> y+14 ; 1.2 -> y+38
      px.rect(x + 6, Y(1.5), PW - 12, Y(1.1) - Y(1.5), COL.piso);
      px.rect(x + 6, Y(1.5), PW - 12, 1, COL.tinta);
      px.line(x + 6, Y(1.2), x + PW - 6, Y(1.2), COL.gris, 2);
      px.text('ARENA 1.5', x + PW - 8, Y(1.5) + 3, COL.tinta, 1, 'right');
      px.text('ENV. 1.2', x + PW - 8, Y(1.2) - 9, COL.gris, 1, 'right');
      const yy = lerp(Y(1.2), Y(1.42), ease.out(st / 1.4));
      ART.droneTop(px, x + 20, yy, t, COL.ambar);
      px.arrow(x + 20, Y(1.2) + 6, x + 20, yy + 6, COL.amarillo);
      px.text('1.42', x + 30, yy - 3, COL.ambar);
      lineas(px, x, y, 'Y = 1.42 M', COL.ambar, 'MAS ALLA DE 1.2 M');
    },
    // 6. escalera de etapas: la 9c esta en pausa
    (px, x, y, t) => {
      const et = ['7', '8', '9A', '9B', '9C'];
      et.forEach((s, i) => {
        const sx = x + 6 + i * 22, sy = y + 37 - i * 6;
        px.rect(sx, sy, 22, y + 43 - sy, i === 4 ? COL.panel : COL.piso); px.rect(sx, sy, 22, 1, COL.gris);
        px.text(s, sx + 11, sy + 3, i === 4 ? COL.grisO : COL.tinta, 1, 'center');
        if (i < 3) ART.check(px, sx + 7, sy - 8, COL.verde);
        else if (i === 3) px.text('?', sx + 11, sy - 9, COL.gris, 1, 'center');
      });
      // cinta de "en pausa" sobre el escalon 9c
      const sx = x + 6 + 4 * 22, sy = y + 22;
      for (let i = 0; i < 26; i++) px.rect(sx - 2 + i, sy + 3 + (i % 4 < 2 ? 0 : 0), 1, 5, Math.floor((i + t * 4) / 3) % 2 ? COL.amarillo : COL.negro);
      lineas(px, x, y, '4 PRUEBAS FALLAN', COL.rojo, 'ESCAPE < 0.9 M (SIM)');
    },
  ];

  DECK.add({
    seccion: 'Cierre', titulo: 'Márgenes justos y lo que falta', layout: 'wide',
    puntos: [
      'Apilados, el PID de a bordo no compensa el <b>downwash</b>: R bajó 0.122 m (0.191 m el 30-nov); la 9c pide ≤ 0.10 m.',
      [1, 'Δz ≥ 0.8 m se revisa en las <b>consignas</b> (0.80 exactos). Apilados bajó a 0.81 m (0.785 m el 30-nov); en otro cruce, a 0.784 m.'],
      [2, 'También justos: pitch de 12.8° (13.4° el 30-nov), 14.32 V de batería (AUTOLAND en 14.0 V) y R en y = 1.42 m.'],
      [5, 'El MPC aún no lo arregla: su modelo no trae el retardo (~0.10 s) y supone F0 = 5.9 N (medido: ~15.7 N).'],
    ],
    pasos: 5,
    leyendas: [
      'Apilados, R se hunde: 0.122 m en el estándar, 0.191 m el 30-nov (límite 0.10)',
      'Consignas a 0.80 m exactos: apilados, Δz de 0.81 m (0.785 m el 30-nov)',
      'Pitch máximo de E: 12.8° en el estándar y 13.4° el 30-nov; la visión acepta ≤ 15°',
      'Batería del dron 1 en el aire: 14.32 V; con 14.0 V aterriza solo',
      'En PID, R esperando en el borde llegó a y = 1.42 m (envolvente: 1.2 m)',
      'Etapa 9c en pausa: en simulación el dron sano no escapa a tiempo',
    ],
    notas: '<p>El estándar tiene 100, pero no tiene márgenes amplios, y eso hay que decirlo con honestidad. En crackhead vuela el PID del Equipo2, que no sabe nada del chorro del dron de arriba: al apilarse, el respondedor bajó 0.122 m, más que los 0.10 m que la checklist pone como criterio de la Etapa 9c.</p><p>La regla de apilado (Δz ≥ 0.8 m) se revisa sobre las consignas, no sobre las alturas medidas, y la tierra pone las consignas justo en 0.80 m. Basta un error de altura de cualquiera de los dos para cruzar el mínimo: apilados, la Δz medida bajó a 0.81 m, y en otro cruce, con 0.64 a 0.9 m de separación horizontal, hubo 1.9 s con Δz menor a 0.8 m, con un mínimo de 0.784 m.</p><p>Otros tres números quedaron cerca de su límite: 12.8° de pitch al despegar contra los 15° que acepta la visión, 14.32 V de batería contra los 14.0 V del AUTOLAND, y el respondedor a y = 1.42 m cuando la envolvente es 1.2 m.</p><p>Los vuelos del 30-nov confirman que estos márgenes son reales. En crackhead hubo una segunda pasada apilados y el respondedor bajó 0.191 m, casi lo mismo que con el MPC a bordo el 29-nov (0.185 m); apilados, la Δz bajó a 0.785 m (0.81 m en el estándar), y hubo 5.6 s con menos de 0.9 m de separación horizontal y Δz &lt; 0.8 m a la vez (1.9 s en el estándar). El pitch máximo del explorador llegó a 13.4°, ya cerca de los 15°. La batería, en cambio, quedó mejor que en el estándar: 14.65 V mínimo en el aire.</p><p>El MPC sí sostiene mejor la altura, pero no resuelve esto todavía: su modelo no tiene el retardo de ~0.10 s, supone un downwash de 5.9 N cuando se midió ~15.7 N, y en simulación el dron sano no alcanza a escapar si falla el de arriba. Por eso la 9c, la misión MPC apilada, sigue en pausa con 4 pruebas fallando.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche);
      POS.forEach(([x, y], i) => {
        if (i > paso) {
          px.panel(x, y, PW, PH, COL.noche, COL.rejilla);
          px.text(String(i + 1), x + PW / 2, y + PH / 2 - 7, COL.rejilla, 2, 'center');
          return;
        }
        px.panel(x, y, PW, PH, COL.fondo, i === paso ? COL.ambar : COL.linea);
        px.text(TIT[i], x + 4, y + 3, i === paso ? COL.ambar : COL.gris);
        DIB[i](px, x, y, t, i === paso ? st : 99);
      });
    },
  });
})();
