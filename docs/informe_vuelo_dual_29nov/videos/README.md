# Videos de la interfaz (29-nov-2026)

Grabaciones de pantalla de la estación web (`http://127.0.0.1:8080`) durante dos misiones duales de la tarde del
29-nov. Se copiaron sin cambios desde la carpeta `Equipo2` de la PC del laboratorio; solo se les cambió el
nombre para ligarlos a su vuelo.

| Archivo | Nombre original | Vuelo | Versión | Duración | Resolución |
|---|---|---|---|---|---|
| `vuelo_162546_interfaz_PID.mp4` | `29Nov26_PID.mp4` | `vuelo_162546` (16:25) | PID | 2 min 21 s | 1364 × 766, 30 fps |
| `vuelo_164516_interfaz_version_MPC.mp4` | `29Nov26_CrackheadMode.mp4` | `vuelo_164516` (16:45) | versión MPC, `MPC Mode` en PID Backup todo el vuelo | 2 min 33 s | 1364 × 716, 30 fps |

- `vuelo_162546_cuadro.jpg` y `vuelo_164516_cuadro.jpg` son un cuadro de cada video en plena MISSION, para verlos
  sin descargar el video.
- Las dos misiones terminaron en DONE con 6 detecciones y 6 visitas. Análisis en
  `docs/INFORME_VUELO_DUAL_29NOV.md` §7.7, y datos de vuelo en `web/datos/vuelos/2026-11-29/`.

## Git LFS

Los `.mp4` se guardan con Git LFS (`*.mp4` en `.gitattributes`) porque pesan ~60 MB cada uno. Para bajarlos en un
clon:

```
git lfs install
git lfs pull
```

Sin Git LFS, cada `.mp4` queda como un pequeño archivo puntero de texto; el resto del repo funciona igual.
