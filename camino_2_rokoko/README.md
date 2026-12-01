# Camino 2 — Flujo industrial freemium (Rokoko Vision → FBX → Blender → ROS 2)

## Contenido
| Archivo | Entregable de la guía |
|---|---|
| `informe_comparativo_industrial.pdf` | Informe técnico comparativo (3 págs.: justificación, latencia, límites free-tier, diagrama, contraste con Camino 1) |
| `animacion_capturada.fbx` | Animación fuente exportada de Rokoko (273 frames, 30 fps) |
| `retargeting_humanoide.blend` | MOON con acción horneada `MOON_retarget_rokoko` |
| `retarget_rokoko.py` | Retargeting por dirección de segmentos (ejecutar dentro de Blender) |
| `extract_telemetry_ros.py` | Extrae ángulos y verifica límites |
| `joint_telemetry_ros.csv` | 272 filas, 6 articulaciones (rad) |
| `joint_trajectory_ros.json` | Misma trayectoria en forma de `JointTrajectory` |
| `demo_camino_B.mp4` | Video 1080p/60 fps (~63 s): robot + curvas con límites, tiempo real y cámara lenta |
| `evidencias/` | Imágenes de verificación de límites y fotogramas |

## Reproducir
1. Blender: abrir `avatar_humanoide.blend`, *File > Import > FBX* → `animacion_capturada.fbx`.
2. Ejecutar `retarget_rokoko.py` (Alt+P) y luego `extract_telemetry_ros.py`.

## Resultados
Rangos (°): hombro pitch −19…86, roll 7…171, codo 23…74. **0 valores fuera de límites**, salto máx. 10.1°/frame.

## Notas y pendientes
- Tiempo de procesamiento de Rokoko: **1 min 14 s** para el clip de 9 s (cronometrado al volver a subir el mismo video).
- [ ] Falta el nombre del segundo integrante en la portada del informe (dímelo y regenero el PDF).
- [ ] Git (4–6 commits de ambos) y bitácora de prompts.
- El demo muestra la animación + telemetría reales; si el docente pide pantalla de Blender, grábala con OBS siguiendo la misma secuencia.
