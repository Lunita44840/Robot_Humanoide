# Camino 1 — Captura en vivo con visión artificial (MediaPipe → UDP → Blender)

Robot humanoide **MOON**. Cámara web → MediaPipe Pose → One Euro Filter → JSON por UDP (127.0.0.1:5005) → operador modal no bloqueante en Blender.

## Contenido
| Archivo | Entregable de la guía |
|---|---|
| `spec.md` | Especificación (contrato UDP, marcos de coordenadas, límites, tolerancia a fallos, pruebas) |
| `mocap_producer.py` | Productor: captura, filtrado, tracker de persona objetivo, cabeza, cadera/rodillas |
| `blender_consumer_modal.py` | Consumidor modal para Blender (brazos, piernas, cabeza, regreso a reposo) |
| `../avatar_humanoide.blend` (en la raíz) | MOON con rig de 18 huesos y pesos |
| `teleop_joint_state_payload.json` | Muestra `sensor_msgs/JointState` (8 articulaciones) — **ver pendientes** |
| `modelo/` | Script de rigging y vistas previas |
| `guion_video_demo.md` | Guion para grabar el video de 1–2 min |

## Ejecución
1. `pip install -r requirements.txt` (Python 3.10–3.12).
2. En Blender: abrir `../avatar_humanoide.blend` → Text Editor → abrir `blender_consumer_modal.py` → **Alt+P**.
3. En terminal: `python mocap_producer.py` (opciones: `--max-poses 3`, `--camera 0`).
4. Teclas en la ventana: `c` calibrar cabeza (mirar al frente 1 s), `s` guardar muestra JointState, `r` reiniciar, `q` salir.

## Funciones de la versión final
- Ignora a otras personas: se fija en la de mayor área y descarta saltos > 0.30; re-engancha tras 1.5 s sin ver al objetivo.
- Cabeza (yaw/pitch) a partir de nariz y orejas con calibración.
- Sin persona > 2 s → MOON vuelve suavemente a la pose de reposo.
- Hombro con descomposición pitch/roll sin bloqueo de cardán.

## Pendientes que solo puedes hacer tú (necesitan tu cámara)
- [ ] Grabar el video demo (guion incluido).
- [ ] Capturar una muestra real con la tecla `s` y reemplazar `teleop_joint_state_payload.json` (el actual es sintético).
- [ ] Repositorio Git con 4–6 commits progresivos de ambos integrantes + bitácora de prompts.
