// 00 Portada
DECK.add({
  seccion: 'Inicio', titulo: 'Drones contra el huachicol', layout: 'full',
  puntos: [
    'Dos <b>QDrone 2</b> patrullan un ducto: uno <b>busca</b> fuegos y tomas clandestinas con su cámara, el otro <b>va y las marca</b>.',
    'Aquí está todo el proyecto paso a paso: de dónde partimos, cómo se decide cada movimiento, cómo ve la cámara y cómo se controla cada dron.',
  ],
  notas: 'Bienvenida. La idea es que al terminar cualquiera del equipo pueda explicar el sistema completo: qué hace cada dron, qué decide la tierra, qué hace la estación en Python y por qué tenemos tres modos de vuelo. Se avanza con la flecha derecha o la barra espaciadora; cada diapositiva tiene pasos (los cuadritos ámbar de abajo). La tecla N muestra estas notas e I abre el índice.',
  escena(px, t) {
    px.clear(COL.noche); px.stars(t, 70, 5);
    px.rect(0, 150, 320, 30, COL.piso); px.grid(0, 150, 320, 30, 16, COL.rejilla);
    ART.pipe(px, 0, 320, 142);
    ART.toma(px, 236, 142, t);
    ART.fire(px, 292, 141, t, 1.2);
    ART.optitrack(px, 220, 8, t); ART.optitrack(px, 305, 8, t + 1);
    const s = (Math.sin(t * 0.45) + 1) / 2;
    const xe = lerp(222, 300, s), ye = 46 + Math.sin(t * 2) * 2;
    for (let i = 0; i < 88; i++) { const w = i * 0.32; px.rect(xe - w, ye + 7 + i, 2 * w + 1, 1, i % 2 ? 'rgba(255,224,102,0.08)' : 'rgba(255,224,102,0.05)'); }
    ART.droneSide(px, xe, ye, t, COL.teal, { cam: true, label: 'EXPLORADOR' });
    const xr = lerp(xe, 236, 0.6), yr = 100 + Math.sin(t * 2.4) * 2;
    ART.droneSide(px, xr, yr, t + .3, COL.ambar, { label: 'RESPONDEDOR', labelColor: COL.ambar });
    px.text('29-NOV: CALIFICACION 100', 236, 156, COL.verde, 1, 'center');
  },
});
