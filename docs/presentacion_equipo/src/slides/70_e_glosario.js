// 70e Cierre: glosario (layout texto, 2 columnas)
(() => {
  // Fuentes: glosarios de investigacion/{origen,arquitectura,flujo,control,vision,critico}.md; ESTANDAR_29NOV.md:55-61;
  // INFORME_VUELO_DUAL_29NOV.md:35 (OptiTrack 6 camaras a 120 Hz); vision/modelos/metricas.json (mAP50 0.9945).
  DECK.add({
    seccion: 'Cierre', titulo: 'Glosario', layout: 'texto',
    lienzo: [256, 144],   // engine.js no trae tamano para 'texto' y render() fallaba al destructurar; el lienzo queda oculto
    puntos: [
      '<b>PID / PIV</b>: control de posición del Equipo2; su D usa la velocidad medida, no la derivada del error.',
      '<b>MPC</b>: control predictivo; predice 20 pasos (0.4 s) con un modelo y elige el mejor comando.',
      '<b>FSM</b>: máquina de estados. En tierra va de TAKEOFF a DONE; a bordo, de 1 IDLE a 9 DISABLE.',
      '<b>OptiTrack</b>: 6 cámaras infrarrojas a 120 Hz que miden la pose de cada dron por sus marcadores.',
      '<b>Rigid body / bias_z</b>: patrón de marcadores de un dron; bias_z corrige la altura de su pivote.',
      '<b>Stream Server / Client</b>: bloques QUARC que mandan vectores por TCP; la PC sirve, el dron se conecta.',
      '<b>QUARC</b>: software de Quanser que vuelve un modelo de Simulink un programa de tiempo real.',
      '<b>YOLO</b>: red que detecta objetos en una pasada; usamos YOLO11n con 2 clases: fuego y toma.',
      '<b>mAP50</b>: calidad media de detección con traslape ≥&nbsp;50&nbsp;%; 0.9945, medido casi todo en sintético.',
      '<b>Downwash</b>: chorro de aire del dron de arriba que empuja al de abajo (F0 medido: ~15.7 N).',
      '<b>Δz / d_min_h</b>: separación mínima: 0.8 m en vertical para apilarse; 0.9 m en horizontal (PID).',
      '<b>Heartbeat</b>: contador de la estación Python; si no cambia en &gt; 1 s, la misión pasa a PAUSED.',
      '<b>Caja negra</b>: archivo <code>.tel.jsonl.gz</code> con la telemetría a 50 Hz para analizar o repetir un vuelo.',
      '<b>Crackhead</b>: tierra MPC (deja apilarse) con MPC Mode en PID Backup: a bordo vuela el PID.',
    ],
    notas: '<p>Este glosario es la referencia rápida para el reporte y para las preguntas. Los términos que más confunden son tres.</p><p>Primero, PID contra PIV: es el mismo controlador del Equipo2, pero su parte derivativa usa la velocidad medida del dron, así que un salto de consigna no da un golpe de comando.</p><p>Segundo, Δz y d_min_h: la tierra MPC deja apilar si las consignas están separadas al menos 0.8 m en vertical; la tierra PID exige 0.9 m en horizontal con el guard.</p><p>Tercero, crackhead: no es un controlador nuevo. Es la lógica de tierra de la versión MPC con el switch MPC Mode en PID Backup todo el vuelo, así que a bordo vuela el mismo PID del Equipo2. Y el mAP50 de 0.9945 se midió casi todo en imágenes sintéticas: la prueba real fueron los vuelos, con 6 de 6.</p>',
  });
})();
