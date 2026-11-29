# Hovers 9a del MPC (29-nov-2026, dron 1)

Logs de tierra de los tres hovers de la Etapa 9a (`docs/CHECKLIST_LABORATORIO.md`). En modo manual (Command Source = 1) no se da START, así que la estación no abre caja negra. Estos archivos vienen del bloque *To Host File* de `QD2_MissionCtrl_Dual_MPC`: `simulink_qdrone2/versiones/R2022a/saved_data/QD2_MissionCtrl_Dual_MPC/`, copiados sin cambios.

| Archivo | Binario del dron (md5) | Qué tenía el MPC | Error xy medio con MPC |
|---|---|---|---|
| `log_29-Nov-2026_04-08-29_MissionDual.mat` | `49c17ebf…` | pesos reajustados | 0.124 m |
| `log_29-Nov-2026_04-29-24_MissionDual.mat` | `8a426671…` | + observador de perturbación xy | ~0.13 m |
| `log_29-Nov-2026_04-58-12_MissionDual.mat` | `3ca89ed2…` | + estimador de sesgo de actitud | **0.030 m** |

En los tres: despegue en PID Backup y cambio a MPC en el aire. El cambio no viaja en la telemetría; se infiere por el salto del error en z a ~0. Análisis completo en `docs/HALLAZGOS_PC_LAB_23NOV.md` (apartados del 29-nov, 04:10, 04:31 y 04:59).

## Formato

MAT v5 con una sola variable, `mission_dual_data`, de 65 filas por N columnas (50 Hz):
- fila 1: tiempo de Simulink (s);
- filas 2 a 65: los 64 campos de telemetría, en el mismo orden que `campos.nombres` de la cabecera de una caja negra (`*.tel.jsonl.gz`) y que `TEL_FIELDS` en `web/app/protocol.py`.

La fila 2 repite el tiempo (`t`). El dron 1 está en `d1_x`, `d1_xd`, `d1_z`… y su roll y pitch medidos en `explorer_roll` y `explorer_pitch` (rad).

```matlab
d = load('log_29-Nov-2026_04-58-12_MissionDual.mat');
M = d.mission_dual_data;          % 65 x N
t = M(1,:);
x = M(1+17,:); xd = M(1+21,:);    % d1_x es el campo 17 y d1_xd el 21 de campos.nombres (base 1)
```
