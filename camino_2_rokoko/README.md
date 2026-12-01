# Camino 2 — Flujo industrial freemium (Rokoko Vision → FBX → Blender → ROS 2)

## Contenido
| Archivo | Descripción |
|---|---|
| `informe_comparativo_industrial.pdf` | Informe técnico: Camino A + Camino B + comparativa (carátula, formato EMI y referencias APA 7) |
| `animacion_capturada.fbx` | Animación fuente exportada de Rokoko (273 frames, 30 fps) |
| `retargeting_humanoide.blend` | MOON con acción horneada `MOON_retarget_rokoko` |
| `retarget_rokoko.py` | Retargeting por dirección de segmentos (ejecutar dentro de Blender) |
| `extract_telemetry_ros.py` | Extrae ángulos y verifica límites |
| `joint_telemetry_ros.csv` | 272 filas, 6 articulaciones (rad) |

## Reproducir
1. Para ver la animación: abrir `retargeting_humanoide.blend` y pulsar Espacio. No ejecutar `retarget_rokoko.py` dentro de este archivo (borra la animación existente).
2. Para regenerarla: abrir `../avatar_humanoide.blend`, *File > Import > FBX* → `animacion_capturada.fbx`, ejecutar `retarget_rokoko.py` (Alt+P) y luego `extract_telemetry_ros.py`.

## Resultados
Rangos (°): hombro pitch −19…86, roll 7…171, codo 23…74. **0 valores fuera de límites**, salto máx. 10.1°/frame.

## Nota
- Tiempo de procesamiento de Rokoko: **1 min 14 s** para el clip de 9 s (cronometrado al volver a subir el mismo video).
