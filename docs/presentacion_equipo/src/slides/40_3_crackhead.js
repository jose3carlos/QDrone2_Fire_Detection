// 40 Modos · 3) Modo CRACKHEAD: tierra MPC que deja apilar + el PID del Equipo2 a bordo (MPC Mode en PID Backup)
(() => {
  const PISO = 137, SZ = 56;                          // 56 px por metro en vertical
  const yDe = z => PISO - z * SZ - 1;                 // y del cuerpo del dron para una altura z
  const XS = 170;                                     // x donde quedan apilados
  const SIG = 16;                                     // ~0.25 m en horizontal, para el hundimiento ilustrativo

  function candado(px, x, y, c) {
    px.box(x + 1, y, 5, 4, c); px.rect(x, y + 3, 7, 5, c); px.dot(x + 3, y + 5, COL.noche);
  }
  function chip(px, x, y, txt, c, on) {
    const w = px.textW(txt) + 6;
    px.rect(x, y, w, 11, on ? COL.negro : COL.noche); px.box(x, y, w, 11, on ? c : COL.linea);
    px.text(txt, x + 3, y + 2, on ? c : COL.grisO);
    return w;
  }
  function downwash(px, xe, ye, yr, t) {
    for (let i = 0; i < 26; i++) {
      const f = (t * 1.1 + i * 0.137) % 1;
      const y = ye + 7 + f * (yr - ye - 6);
      const x = xe + (((i * 37) % 17) - 8) * (0.45 + f * 0.7);
      px.rect(x, y, 1, 2, f < 0.5 ? 'rgba(91,140,255,0.9)' : 'rgba(91,140,255,0.5)');
    }
  }

  DECK.add({
    seccion: 'Modos',
    titulo: 'Modo CRACKHEAD: apilar con el PID de siempre',
    layout: 'split',
    puntos: [
      'Tierra <code>Dual_MPC</code> sin guard: deja <b>apilar</b> si Δz ≥ dz_min = 0.8 m. z_E sube a 0.75 + 0.8 = <b>1.55 m</b>.',
      [1, 'E pasa encima de R y su chorro de aire (<b>downwash</b>) empuja a R hacia abajo; el PID no lo compensa.'],
      [2, 'A bordo, binario MPC con <b>MPC Mode = PID Backup</b> todo el vuelo: vuela el PID del Equipo2 (mpc_status 4).'],
      [2, 'Nació por accidente: a las 05:26 y a las 16:45 el switch se quedó en PID Backup y salió la misión más rápida. Hoy es la opción 2 del lanzador, con candado.'],
      [3, 'Costo: R se hundió <b>0.122 m</b> (límite 0.10) y la Δz mínima fue 0.81 m: <b>sin margen</b>.'],
    ],
    pasos: 3,
    leyendas: [
      'tierra MPC: guard = 0; E sube de 1.50 a 0.75 + 0.8 = 1.55 m',
      'E pasa encima de R; el downwash lo hunde (el PID no lo prevé)',
      'una palanca en tierra (índice 23) manda PID Backup a los dos',
      'medido: R 0.122 m bajo su consigna; Δz mínima 0.81 m',
    ],
    notas: '<p>El crackhead es una mezcla: la lógica de misión de la tierra MPC con el PID del Equipo2 a bordo. Como la tierra MPC no tiene guard (la constante "No Guard (MPC)" vale 0), el respondedor puede pasar por debajo del explorador siempre que las consignas estén separadas al menos dz_min = 0.8 m. Para asegurarlo, antes de START la tierra sube al explorador de 1.50 a 0.75 + 0.8 = 1.55 m.</p><p>No se diseñó. El banner del lanzador pedía pasar el switch MPC Mode a MPC en HOVER_READY; en el vuelo de las 16:45 nadie lo movió, y el registro del dron muestra mpc_status = 4 (manda el PID) en los dos drones todo el vuelo. Ese vuelo tardó 24 % menos que el PID (106.9 contra 140.0 s) y el profesor lo tomó como estándar, así que se congeló como la opción 2 de INICIAR_DUAL.bat.</p><p>Implicaciones: hay una sola palanca en tierra y manda el mismo valor a los dos drones por el índice 23 del paquete. El PID no sabe que hay otro dron arriba, así que no compensa el downwash: el respondedor quedó 0.122 m bajo su consigna, más que los 0.10 m de la Etapa 9c, y la Δz mínima fue 0.81 m con las consignas exactamente en 0.80 m. Por eso se pide no acercar los homes a menos de 1.4 m.</p><p>El candado: el lanzador le quita al switch el InitFcn que lo regresaba a MPC, fija PID Backup antes de compilar y bloquea el doble clic.</p>',
    escena(px, t, paso, st) {
      px.clear(COL.noche); px.stars(t, 30, 7);
      px.rect(0, PISO, 256, 7, COL.piso); px.grid(0, PISO, 256, 7, 16, COL.rejilla);

      // alturas
      const zE = paso === 0 ? lerp(1.50, 1.55, ease.out((st - 0.6) / 1.0)) : 1.55;
      let xE, xR;
      if (paso === 0) { xE = 125; xR = 226; } else if (paso === 1) { const a = ease.inout(st / 3); xE = lerp(125, XS, a); xR = lerp(226, XS, a); } else { xE = XS; xR = XS; }
      const dx = xE - xR;
      const hund = 0.122 * Math.exp(-dx * dx / (2 * SIG * SIG));      // ilustrativo: máximo = 0.122 m medido
      const yE = yDe(zE) + Math.sin(t * 2) * 0.6, yR0 = yDe(0.75), yR = yR0 + hund * SZ + Math.sin(t * 2.3) * 0.4;

      // carriles y regla de Δz entre consignas
      px.line(100, yDe(1.55) + 1, 250, yDe(1.55) + 1, COL.tealO, 3);
      px.line(100, yR0 + 1, 250, yR0 + 1, 'rgba(255,179,71,0.45)', 3);
      px.line(102, yDe(zE) + 1, 102, yR0 + 1, COL.verde);
      px.rect(100, yDe(zE) + 1, 5, 1, COL.verde); px.rect(100, yR0 + 1, 5, 1, COL.verde);
      px.text('Z_E ' + zE.toFixed(2), 97, yDe(1.55) - 2, COL.teal, 1, 'right');
      px.text('Z_R 0.75', 97, yR0 - 2, COL.ambar, 1, 'right');
      px.text('ΔZ ' + (zE - 0.75).toFixed(2), 97, 60, COL.verde, 1, 'right');
      if (paso >= 3) {
        px.text('MIN 0.81', 97, 70, COL.gris, 1, 'right');
        if (Math.floor(t * 2) % 2 === 0 || t === 0) px.label('SIN MARGEN', 66, 80, COL.rojo, COL.negro, 'center');
      }

      // panel de tierra
      const PY = 2;
      px.panel(2, PY, 96, 41, COL.fondo, COL.azulO);
      px.text('TIERRA DUAL_MPC', 6, PY + 4, COL.azul);
      px.text('GUARD = 0', 6, PY + 13, COL.verde);
      if (paso >= 2) {
        px.text('MPC MODE', 6, PY + 22, COL.gris);
        px.rect(62, PY + 21, 3, 10, COL.grisO); px.rect(59, PY + 28, 9, 3, COL.ambar);
        candado(px, 72, PY + 22, COL.ambar);
        px.text('PID BACKUP', 6, PY + 31, COL.ambar);
      } else {
        px.text('APILAR SI:', 6, PY + 22, COL.verde);
        px.text('ΔZ >= 0.8 M', 6, PY + 31, COL.verde);
      }

      // downwash y drones
      if (Math.abs(dx) < 34) downwash(px, xE, yE, yR, t);
      ART.droneSide(px, xE, yE, t, COL.teal, { cam: true });
      ART.droneSide(px, xR, yR, t + 0.3, COL.ambar);
      px.text('E', xE - 14, yE - 2, COL.teal); px.text('R', xR - 14, yR - 2, COL.ambar);
      if (paso === 0 && st < 2.2 && zE < 1.549) px.arrow(xE + 14, yE + 6, xE + 14, yE - 2, COL.teal);

      // chips a bordo y "una palanca para los dos"
      if (paso >= 2) {
        const on = paso > 2 || st > 1.1;
        // una sola palanca: un bus que llega a los dos drones (índice 23 del paquete)
        const yb = PY + 26, xb = 251, yE2 = Math.round(yE) + 2, yR2 = Math.round(yR) + 2;
        const lh = lerp(98, xb, ease.out(st / 0.6)), lv = lerp(yb, yR2, ease.out((st - 0.5) / 0.6));
        px.line(98, yb, paso > 2 ? xb : lh, yb, COL.azul, 2);
        if (paso > 2 || st > 0.5) px.line(xb, yb, xb, paso > 2 ? yR2 : lv, COL.azul, 2);
        if (on) {
          for (const [y, d] of [[yE, 0], [yR, 1]]) {
            const w = chip(px, 181, Math.round(y) - 3, 'PID', COL.gris, true);
            chip(px, 181 + w + 2, Math.round(y) - 3, 'MPC ZZ', COL.morado, false);
            px.rect(247, Math.round(y) + 2, 4, 1, COL.azul);
          }
          px.label('IDX 23 = 0', 172, yb - 4, COL.azul, COL.noche, 'center');
          px.text('MPC_STATUS 4', 213, yR + 13, COL.grisO, 1, 'center');
        }
      }
      // hundimiento medido
      if (paso >= 3) {
        const y0 = yR0 + 1, y1 = yR0 + 1 + Math.round(0.122 * SZ), yl = yR0 + 1 + Math.round(0.10 * SZ);
        px.line(152, y0, 152, y1, COL.rojo); px.rect(150, y1, 5, 1, COL.rojo); px.rect(150, y0, 5, 1, COL.rojo);
        px.line(136, yl, 150, yl, COL.rojo, 2);
        px.text('R BAJA 0.122 M', 36, 110, COL.rojo);
        px.text('LIMITE 0.10 M', 36, 120, COL.gris);
        px.arrow(121, 113, 148, y1, COL.rojo);
      } else if (paso === 1 && hund > 0.03) {
        px.label('DOWNWASH', XS, yE - 16, COL.azul, COL.noche, 'center');
      }
    },
  });
})();
