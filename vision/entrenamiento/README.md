# Entrenamiento de YOLO11n: evidencia de las corridas

Copia **ligera** de las corridas de `vision/runs/` (que no va a git) para tener en el repo cómo se entrenó el detector:
configuración, curvas por época, matrices de confusión y ejemplos de validación. **No hay pesos** (`*.pt`): el modelo
vigente es `vision/modelos/mejor.pt` / `mejor.onnx`, y los pesos de las demás corridas siguen solo en la laptop.
Qué se hizo y por qué, con la evaluación externa de falsos positivos: `vision/README.md` §3 y "Negativos".

| Carpeta | Qué es | Épocas | Tiempo (RTX 4060 Laptop) | Época final: P / R / mAP50 / mAP50-95 |
|---|---|---|---|---|
| `smoke_30ep` | Prueba inicial: solo `sintetico_smoke` (600 imágenes), desde `yolo11n.pt` de COCO | 30 | 3.5 min | 0.949 / 0.953 / 0.952 / 0.802 |
| `yolo11n_20261122_0545` | **Etapa 1**: sintético grande (`sintetico_10k` + smoke: 9 144 train / 1 456 val), desde `yolo11n.pt` de COCO, `optimizer=auto`, lr0 0.01 (pico 0.029 tras 3 épocas de calentamiento, decaimiento lineal) | 80 | 110.8 min | 0.992 / 0.985 / 0.995 / 0.935 |
| `ft_negativos_20261122` | Primer afinado con negativos; se detuvo en la época 11 y **no se usó** | 11 de 30 | 19.1 min | 0.992 / 0.979 / 0.994 / 0.916 |
| `ft_negativos_v2_20261122` | **Etapa 2 (modelo vigente)**: afinado desde la etapa 1 con todo el sintético + 1 500 fotos COCO sin piezas + 98 capturas de webcam (×3); SGD, lr0 0.002, 1 época de calentamiento. `mejor.pt` = `last.pt` de la época 25 | 25 | 43.6 min | 0.991 / 0.983 / 0.995 / 0.933 |

En cada carpeta:

- `args.yaml`: los argumentos exactos de ultralytics (épocas, lote, imgsz, optimizador, lr0, lrf, calentamiento, aumentos). Las rutas son las de la laptop donde se entrenó.
- `data_combinada.yaml`: qué carpetas de datos entraron a train y val.
- `results.csv`: pérdidas (box, cls, dfl) de train y val, precisión, recall, mAP50, mAP50-95 y learning rate de cada época.
- `results.png`, `confusion_matrix*.png`, `Box{F1,P,R,PR}_curve.png`: las gráficas de ultralytics.
- `labels.jpg`: distribución de las cajas del dataset.
- `val_batch0_labels.jpg` / `val_batch0_pred.jpg`: un lote de validación con las etiquetas y con lo que predice el modelo (clases en español: `fuego` = fuego, `toma` = toma clandestina).

`metricas_candidatos/`: las métricas y el `results.csv` de los dos candidatos del afinado (en `vision/modelos/` el
`.gitignore` los excluye a propósito). Las métricas del modelo vigente y de los anteriores sí están en `vision/modelos/`
(`metricas.json`, `metricas_20261122_*.json`, `results_entrenamiento.csv`).

Gráficas de las dos etapas juntas (pérdidas, mAP y learning rate por época), en inglés:
`docs/presentacion_final/graficas/`, generadas con `python docs/presentacion_final/src/graficas_yolo.py`.

Ojo: la validación de estas corridas es casi toda sintética y está saturada (mAP50 ≈ 0.995). Lo que mide de verdad el
efecto de los negativos es la evaluación externa de `vision/README.md` §3 (falsas "toma" en 500 fotos COCO apartadas:
28.8 % → 0 %).
