# prompt_history_ai.md — Registro de la conversación con la IA

**Práctica:** Captura de movimiento corporal con visión artificial, retargeting a Blender y preparación para ROS 2 (robot MOON)
**Herramienta de IA:** Claude (Anthropic), en sesión con acceso a un espacio de trabajo con Python, Blender (`bpy`) y MediaPipe
**Autora del registro:** Luna Arebalo Carlos David (C10202-4) · Segundo integrante: Carlos Ronald Villca Calcina

> **Nota de procedencia.** Los mensajes de la autora de las secciones 2 y 3 están copiados tal como se escribieron (con sus erratas). La sección 1 (21–22 nov.) y los resúmenes de respuestas de la IA son una **reconstrucción resumida**, no un volcado textual, porque la sesión fue larga y se compactó. Quien presente este archivo debe poder explicar cada decisión: ver la sección 4.

---

## 1. Fase inicial (21–22 nov.): modelo, rig y Camino 1

| Qué aportó la autora (contexto) | Qué hizo la IA | Verificación / corrección de la autora |
|---|---|---|
| Entregó la guía de la práctica (PDF), la rúbrica y su modelo `etapa3_MOON.blend` (robot MOON ya modelado en una práctica anterior) | Propuso el plan: rig de 18 huesos con pesos limpios; estructura Camino 1 (MediaPipe → UDP → Blender) y Camino 2 (herramienta freemium) | La autora decidió hacer **los dos caminos** para una presentación comparativa |
| Pidió un consumidor modal para Blender y compartió un primer `blender_consumer_modal.py` y notas (`attachment.txt`) | Escribió y ajustó el productor (`mocap_producer.py`) y el consumidor modal con cuaterniones y filtro One Euro | Probó el sistema con su cámara y adjuntó una grabación del 22 nov.; los ajustes de ejes izquierda/derecha, cámara e iluminación quedaron documentados en `spec.md` y el informe (**completar aquí con tus propias observaciones**) |

## 2. Camino 1 — mejoras pedidas por la autora (nov.)

Mensaje de la autora (textual):

> "antes de pasar con ROKOKO podrias hacer unas modificaciones a la visison por computadora que anteriormente hicimos con bleder, necesito que la camara sea capaz ignorar a otros cuerpos, deseo que tambien sea capaz de mover la cabeza, incluyendo tambien la opcion de que si no se detecta movimeinto el robot vuleva a su posicion inicial"

Requisitos que ella fijó y cómo se resolvieron:

| Requisito (contexto aportado por la autora) | Solución de ingeniería |
|---|---|
| Ignorar a otras personas | `TargetTracker`: bloquea a la persona de mayor tamaño, salto máx. 0.30 entre frames, re-enganche tras 1.5 s |
| Mover la cabeza | Orientación de cabeza desde nariz y orejas, con calibración de 30 frames (tecla `c`) y cuaternión relativo al neutro |
| Volver a reposo sin persona | Paquete latido `tracking:false`; el consumidor interpola (slerp) a la pose de reposo tras 2 s |

Corrección posterior pedida por la autora: llevar la corrección del hombro al Camino 1 (ver sección 4, error 1).

## 3. Camino 2 y entrega final (30 nov.), mensajes textuales

1. Elección de herramienta y grabación: *"voy con rokoko"*, *"mi celular"*; envió su video de prueba y capturas de Rokoko Studio y de las opciones de exportación (*"esta config esta bien?"*); entregó el FBX (*"listo"*).
2. *"realiza las modificaciones al camino A y dame un .zip con todos los archivos ya actualizados y finales"* y *"y como puedo ver el tiempo que le tomo a rokoko hacer el modelo, no es ocmo que me quedara viendo el reloj para cronometrar"*.
3. *"te hago recuerdo de los entregables y todo lo que debe tener nuestra practica, porfa te pido 2 carpestas .zip una con todos los archivos, scripts, entregables,documentacion para el camino A y otra con los del B y el informe final porfi"*.
4. *"perfecto, en base a lo que me mandaste realiza solo una revision al documento entregables.pdf si nos falta algo, en caso de ser asi lo añadiremos a una lista de pendientes y otra cosita mas: podrias realizarme un documento con informacion para exponer los puntos que se me piden en el archivo de defensa.pdf porfi, indica en que documento/archivo encuentro el componenrte o script"*
5. *"primero renombra los archivos"* → *"ok arma la presentacion porfi"*.
6. *"acaba de cronometrar el video que le pase nuevamente y tardo 1 minuto con 14 seg en darme el modelo"* (la autora aportó el dato medido; se actualizó el informe).
7. *"oki perfecto todo esto debe estar en le github no?"* → *"te permito que controles mi maquina y organices ahi todos los documento y que todo este en una carpeta"*.
8. Envió sus fotos de referencia (frente, perfil, brazos abiertos) y un video de demostración; pidió este registro (*"como obtenemos el prompt_history_ai.md"*).

## 4. Rol de Ingeniero de Contexto: errores detectados y corregidos

| # | Problema observado | Diagnóstico | Corrección |
|---|---|---|---|
| 1 | Telemetría con saltos de ≈357° por frame en el hombro | Bloqueo de cardán: pitch con `atan2` con el brazo lateral | Descomposición `d = Rx(roll)·Ry(pitch)·(0,0,−1)`, desenrollado del roll y banda singular 0.30; aplicada al productor y al extractor |
| 2 | Frame 1 del FBX distorsiona la telemetría | Rokoko inserta un frame de T-pose de referencia | `SKIP_FIRST_FRAMES = 1` |
| 3 | Brazos torcidos al copiar rotaciones de Rokoko | T-pose del FBX vs. reposo casi colgante de MOON | Retargeting por **direcciones** de segmento en espacio mundo (`solve_bone`) |
| 4 | Huesos de piernas sin mapear | Rokoko usa `Thigh/Shin`, no `UpLeg/Leg` | Mapeo y alias actualizados; autodetección de orientación con los muslos |
| 5 | El tracker adoptaba a otra persona tras una ausencia corta | El margen de aceptación crecía con el tiempo | Salto máximo fijo 0.30 y relock solo tras 1.5 s |
| 6 | Interpolación hacia reposo daba el camino largo | Cuaterniones con `w < 0` | Negar el cuaternión para tomar el camino corto |
| 7 | Comparación visual avatar/robot ilegible | La malla de Rokoko está en cm y con movimiento en huesos | Se descartó la imagen y se generó una lámina solo con MOON |
| 8 | Dos datos de tiempo de Rokoko contradictorios | La primera cota (≈9 min) incluía la espera de la autora | Se sustituyó por el tiempo cronometrado: 1 min 14 s |
| 9 | Primer dato de cuota del plan gratuito mal dicho (segundos) | Capturas de Studio indicaban 30 minutos | Corregido en el informe |

**Cómo se verificó:** pruebas con datos sintéticos, ejecución de los scripts en Blender sin interfaz, comprobación de límites sobre las 272 filas del CSV (0 fuera de rango, salto máx. 10.1° por frame) y revisión del informe y de los entregables contra la lista oficial.
