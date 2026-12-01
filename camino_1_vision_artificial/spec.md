# spec.md — Captura de movimiento con visión artificial → Blender → ROS 2

**Práctica:** Captura de Movimiento Corporal, Retargeting a Blender y Preparación Cinemática para ROS 2
**Camino:** A (Ingeniería pura, Spec-Driven Development)
**Versión del contrato:** 1.0
**Archivos que implementan esta especificación:** `mocap_producer.py`, `blender_consumer_modal.py`, `teleop_joint_state_payload.json`

---

## 1. Objetivo y alcance

Capturar el movimiento de un usuario con una cámara web, calcular las rotaciones articulares de brazos (y piernas, opcional) y transferirlas en tiempo real a la `Armature` del robot humanoide de Blender, dejando además los ángulos serializados en el formato de `sensor_msgs/msg/JointState` de ROS 2.

**Requisitos de rendimiento (criterios de aceptación):**

| Métrica | Objetivo |
|---|---|
| Frecuencia del productor | ≥ 25 FPS |
| Latencia productor → Blender (localhost) | < 50 ms promedio (medida en Blender con `timestamp_ms`) |
| Latencia total percibida (movimiento → robot) | < 150 ms |
| Interfaz de Blender | Nunca se congela (socket no bloqueante) |

**Fuera de alcance:** manos y dedos, traslación global del cuerpo (el robot permanece anclado), rotación de torsión (twist) del antebrazo y del brazo sobre su propio eje.

---

## 2. Variables cinemáticas y unidades

| Variable | Símbolo | Unidad | Notas |
|---|---|---|---|
| Posición de landmark | `P = (x, y, z)` | metros (m) | MediaPipe *world landmarks*, origen en el punto medio de las caderas |
| Visibilidad | `vis` | adimensional [0, 1] | Confianza de MediaPipe de que el punto es visible |
| Ángulo articular | `θ` | radianes (rad) | Rango [0, π] para flexión de codo |
| Cuaternión | `q = [w, x, y, z]` | adimensional, ‖q‖ = 1 | Orden **w primero** (igual que `mathutils.Quaternion` y `rotation_quaternion` de Blender) |
| Marca de tiempo | `timestamp_ms` | milisegundos (ms) | Época Unix (`time.time()·1000`) |
| Velocidad articular | `ω` | rad/s | Derivada numérica de la posición articular |
| Frecuencia | `f` | Hz | |

**Decisión de diseño:** el campo `landmarks` transporta las coordenadas *world* de MediaPipe (metros) y no las coordenadas normalizadas de imagen [0, 1]. Motivo: las coordenadas normalizadas se escalan distinto en X (÷ancho) y en Y (÷alto) y distorsionan las direcciones de los huesos; las *world* son métricas e isótropas, lo que cumple el requisito de definir unidades en metros.

---

## 3. Sistemas de referencia y transformaciones

### 3.1 Los tres marcos

| Marco | X | Y | Z | Mano |
|---|---|---|---|---|
| **MediaPipe (world)** | derecha de la imagen | **abajo** | hacia el fondo (se aleja de la cámara) | derecha |
| **Blender** | derecha (vista Front) | hacia el fondo (profundidad) | **arriba** | derecha |
| **ROS REP 103** | **adelante** | izquierda | arriba | derecha |

Supuestos: la persona está de frente a la cámara y la cámara **no** está espejada; el robot mira hacia **−Y** (convención estándar de Blender). Entonces la izquierda anatómica de la persona es +X de la imagen y +X de Blender.

### 3.2 Matrices de conversión (vectores columna)

MediaPipe → Blender, `v_bl = M_mp→bl · v_mp`:

```
        | 1  0  0 |
M_mp→bl = | 0  0  1 |      (x, y, z)_mp → (x, z, −y)
        | 0 −1  0 |
```

Blender → ROS REP 103, `v_ros = M_bl→ros · v_bl`:

```
         | 0 −1  0 |
M_bl→ros = | 1  0  0 |     (x, y, z)_bl → (−y, x, z)
         | 0  0  1 |
```

Ambas tienen determinante +1 (son rotaciones propias, no reflexiones); se verificó que preservan la mano derecha.

Comprobaciones de sentido físico (usadas en las pruebas):
- Mano bajando (+Y MediaPipe) → −Z en Blender y en ROS.
- Persona avanzando hacia la cámara (−Z MediaPipe) → +X en ROS.
- Izquierda de la persona (+X MediaPipe) → +Y en ROS.

### 3.3 Dónde se aplica cada conversión

| Dato | Marco en el paquete / archivo | Quién convierte |
|---|---|---|
| `landmarks` (UDP) | MediaPipe world | El productor **no** convierte; el consumidor aplica `M_mp→bl` |
| `joint_rotations` (UDP) | Blender | El productor |
| `JointState` (ROS 2) | ROS REP 103 | El productor (`M_mp→bl` y luego `M_bl→ros`) |

---

## 4. Contrato de datos (UDP)

- **Transporte:** UDP, `127.0.0.1`, puerto configurable (por defecto `5005`).
- **Un datagrama = un frame = un objeto JSON UTF-8**, sin saltos de línea obligatorios.
- **Tamaño típico:** ≈ 1.3 KB (muy por debajo del límite de 65 507 bytes).
- **Frecuencia:** un paquete por frame procesado por MediaPipe.

### 4.1 Esquema

```json
{
  "timestamp_ms": 1718020945120,
  "frame_id": 482,
  "tracking": true,
  "landmarks": {
    "11": {"name": "LEFT_SHOULDER", "x": 0.2, "y": -0.2, "z": 0.0, "visibility": 0.99},
    "13": {"name": "LEFT_ELBOW",    "x": 0.2, "y":  0.1, "z": 0.0, "visibility": 0.98},
    "15": {"name": "LEFT_WRIST",    "x": 0.2, "y":  0.4, "z": 0.0, "visibility": 0.97}
  },
  "joint_rotations": {
    "left_elbow_angle_rad": 1.42,
    "left_shoulder_quaternion": [0.7071, 0.0, 0.7071, 0.0],
    "head_quaternion": [0.9659, 0.0, 0.0, 0.2588]
  }
}
```

| Campo | Tipo | Descripción |
|---|---|---|
| `timestamp_ms` | entero | Instante de captura. **Estrictamente creciente**; el consumidor lo usa para descartar duplicados y paquetes fuera de orden y para medir latencia |
| `frame_id` | entero ≥ 0 | Contador secuencial; permite contar paquetes perdidos (`ΔID − 1`) |
| `tracking` | booleano | `true` = hay persona objetivo; `false` = paquete **latido** sin persona (`landmarks` y `joint_rotations` vacíos). Si falta (contrato v1) se asume `true` |
| `landmarks` | objeto | Clave = índice MediaPipe (cadena). Subconjunto transmitido: 0, 7, 8 (nariz y orejas), 11–16 (brazos), 23–28 (piernas) |
| `landmarks.<i>.name` | cadena | Nombre oficial del landmark MediaPipe |
| `landmarks.<i>.x,y,z` | real (m) | Posición filtrada (One Euro) en marco MediaPipe world |
| `landmarks.<i>.visibility` | real [0,1] | Visibilidad original (sin filtrar) |
| `joint_rotations.<lado>_elbow_angle_rad` | real (rad) | Flexión de codo, 0 = brazo recto |
| `joint_rotations.<lado>_shoulder_quaternion` | `[w,x,y,z]` | Rotación que lleva el brazo colgando `(0,0,−1)` a la dirección actual hombro→codo, marco Blender |

| `joint_rotations.<lado>_hip_quaternion` | `[w,x,y,z]` | Rotación que lleva la pierna colgando `(0,0,−1)` a la dirección actual cadera→rodilla, marco Blender (articulación esférica → cuaternión, igual que el hombro) |
| `joint_rotations.<lado>_knee_angle_rad` | real (rad) | Flexión de rodilla (ángulo cadera–rodilla–tobillo), 0 = pierna recta |
| `joint_rotations.head_quaternion` | `[w,x,y,z]` | Rotación de la cabeza **respecto a su postura neutra** (calibrada con ~1 s mirando de frente), en marco Blender y espacio mundo. Neutro = `[1,0,0,0]` |

`<lado>` ∈ {`left`, `right`}. Si una articulación no puede calcularse (oclusión), su clave **se omite** de `joint_rotations`.

---

## 5. Especificación matemática

### 5.1 Vectores de eslabones
Con hombro `P_h`, codo `P_c` y muñeca `P_m` (ya en marco Blender):

```
v1 = P_c − P_h        v2 = P_m − P_c
```

### 5.2 Ángulo articular (producto escalar)

```
cos θ = (v1 · v2) / (‖v1‖ ‖v2‖)
θ = arccos( clamp( v1 · v2 / (‖v1‖ ‖v2‖), −1, 1 ) )
```

El `clamp` evita `NaN` por error de redondeo. Con esta definición `θ = 0` es brazo recto y `θ = π` es antebrazo totalmente plegado. Si `‖v1‖` o `‖v2‖` < 1e-9, el ángulo no se calcula.

### 5.3 Eje y cuaternión (producto vectorial)
Para una articulación esférica (hombro, cadera) se rota desde la dirección de reposo `a` hasta la dirección actual `b`:

```
u = (a × b) / ‖a × b‖
θ = arccos( clamp( â · b̂, −1, 1 ) )
q = [ cos(θ/2),  u_x·sin(θ/2),  u_y·sin(θ/2),  u_z·sin(θ/2) ]
```

Casos degenerados:
- `‖a × b‖ < 1e-8` y `a·b > 0` → vectores paralelos → `q = [1, 0, 0, 0]`.
- `‖a × b‖ < 1e-8` y `a·b < 0` → vectores opuestos → se toma como eje cualquier perpendicular a `a`.

Se usan cuaterniones para evitar el **bloqueo de cardán** de los ángulos de Euler: no existe ninguna orientación singular y la composición/interpolación (slerp) es continua.

### 5.4 Descomposición pitch/roll del hombro (solo para ROS)
Los controladores de ROS usan ángulos articulares escalares, no cuaterniones. Con `d = (dx, dy, dz)` la dirección unitaria hombro→codo en marco ROS, se modela

```
d = Rx(roll) · Ry(pitch) · (0, 0, −1)      ⇒   d = ( sin p,  cos p · sin r,  −cos p · cos r )     (brazo izq.)

pitch = asin(dx)               ∈ [−90°, 90°]      (flexión hacia adelante positiva)
roll  = atan2(±dy, −dz)        ∈ (−180°, 180°]    (+dy brazo izq., −dy brazo der.; abducción positiva)
```

Reposo (brazo colgando, `d = (0,0,−1)`) → pitch = 0, roll = 0. T-pose → roll = 90°. Brazo arriba → roll = 180°.

**Por qué este orden (gimbal lock).** Con la descomposición inversa (`pitch = atan2(dx, −dz)`, `roll = atan2(dy, √(dx²+dz²))`) la singularidad cae con el brazo casi lateral (roll ≈ 90°), justo la T-pose y el movimiento de subir el brazo de lado: al cruzar la horizontal el pitch saltaba de ~0° a ~160° en dos frames, y `atan2` además daba saltos de ±360°. Con el orden `Rx·Ry` la singularidad queda en **pitch = ±90°** (brazo recto al frente o atrás), donde el roll es indefinido; el levantamiento lateral es continuo.

**Tratamiento de la singularidad y continuidad.**
- Si `cos(pitch) = √(dy² + dz²) < 0.30` (≈ pitch > 72°) el roll se **mantiene** en su valor anterior.
- El roll se **desenvuelve** (unwrap) eligiendo el equivalente módulo 2π más cercano al valor previo (con un sesgo de +0.5 rad que desempata hacia +180°), de modo que la trayectoria enviada a ROS sea continua.
- Medido sobre una captura real de Rokoko (9 s): saltos máximos de 10°/frame en las 6 articulaciones y 0 valores fuera de límites.

### 5.5 Retargeting en Blender (de dirección a cuaternión local)
Los cuaterniones de `rotation_quaternion` son **locales** al hueso, relativos a su pose de reposo y a su padre. Para cada hueso con landmarks `(i0 → i1)`:

1. Dirección objetivo en espacio mundo: `d = M_mp→bl · (P_i1 − P_i0)`; luego a espacio armature: `d_a = R_obj⁻¹ · d`.
2. Dirección de reposo del hueso: `r = R_rest · (0,1,0)` (en Blender el eje Y local va a lo largo del hueso).
3. Rotación mínima `Q = rotation_difference(r, d_a)`; orientación objetivo `R_obj_pose = Q · R_rest`.
4. Orientación con `basis = identidad`: `R_ref = R_pose_padre · R_rest_padre⁻¹ · R_rest`.
5. Rotación local: `R_basis = R_ref⁻¹ · R_obj_pose` → `pose_bone.rotation_quaternion = R_basis.to_quaternion()`.

Los huesos se procesan **padre antes que hijo**, guardando `R_obj_pose` de cada uno para el siguiente. Limitación: se alinea la dirección del hueso pero no la torsión alrededor de su propio eje.

---

## 6. Arquitectura y flujo de datos

```
┌──────────────────────── PROCESO PRODUCTOR (Python externo) ───────────────────────┐
│ Webcam ─► OpenCV ─► MediaPipe Pose ─► One Euro Filter ─► Cálculo de ángulos       │
│ (BGR)     (cv2)     (33 world lm.)    (por coordenada)   y cuaterniones           │
│                                                              │                    │
│                                                    JSON ◄───┴───► JointState ROS  │
└──────────────────────────────────────────────────────┼────────────────────────────┘
                                                       │  UDP 127.0.0.1:5005
                                                       ▼  (sin conexión, sin acuse)
┌──────────────────────── PROCESO CONSUMIDOR (Blender bpy) ─────────────────────────┐
│ Timer (60 Hz) ─► recvfrom NO bloqueante ─► ¿paquete válido y más reciente?        │
│                                              │ sí                │ no             │
│                                              ▼                   ▼                │
│                              MediaPipe→Blender, retargeting   mantiene pose       │
│                              pose.bones[n].rotation_quaternion                    │
└───────────────────────────────────────────────────────────────────────────────────┘
```

**Separación de responsabilidades:**

- **Productor:** captura, inferencia, filtrado, cálculo de rotaciones, serialización y envío. No conoce Blender.
- **Consumidor:** recepción, validación, conversión de marcos y escritura de la pose. No conoce MediaPipe ni OpenCV.
- **Contrato:** la única interfaz entre ambos es el JSON de la sección 4.

### 6.1 Filtro One Euro (productor, obligatorio)
Filtro pasa-bajos de primer orden con frecuencia de corte adaptativa, aplicado a cada coordenada (x, y, z) de cada landmark:

```
α(fc, Δt) = 1 / (1 + τ/Δt),  τ = 1/(2π·fc)
dx̂ᵢ = α(f_d)·(xᵢ − x̂ᵢ₋₁)/Δt + (1 − α(f_d))·dx̂ᵢ₋₁
fc  = f_min + β·|dx̂ᵢ|
x̂ᵢ  = α(fc)·xᵢ + (1 − α(fc))·x̂ᵢ₋₁
```

Parámetros iniciales: `f_min = 1.5 Hz`, `β = 8.0`, `f_d = 1.0 Hz`. Con ruido de 1 cm en reposo reduce la desviación a ≈ 0.4 cm, y con un movimiento de 1.5 m/s el retraso residual es ≈ 1 cm. En MediaPipe se usa `smooth_landmarks=False` para no filtrar dos veces.

### 6.2 Consumidor con Operator Modal
Clase `MOCAP_OT_udp_consumer(bpy.types.Operator)`:

- `execute()`: crea el socket UDP, `bind`, `setblocking(False)`, registra `event_timer_add(1/60)` y `modal_handler_add`.
- `modal()`: en cada `TIMER` vacía el buffer con `recvfrom` hasta `BlockingIOError`, **aplica solo el paquete más reciente** (evita acumular retraso) y devuelve `{'PASS_THROUGH'}` para que Blender siga procesando eventos.
- `ESC` → `cancel()`: elimina el timer y cierra el socket.
- Prohibido: `while True` bloqueante, `time.sleep`, `recv` en modo bloqueante.

---

## 7. Tolerancia a fallos y concurrencia

| Fallo | Detección | Comportamiento |
|---|---|---|
| Pérdida de paquetes UDP | salto en `frame_id` | Se contabiliza; no se retransmite. El siguiente paquete corrige la pose (cada paquete es un estado completo, no un delta) |
| Paquetes duplicados o desordenados | `timestamp_ms ≤ último` | Se descartan |
| Paquete corrupto | `ValueError/KeyError/TypeError` al parsear | Se descarta sin interrumpir el bucle |
| Reinicio del productor | `frame_id` vuelve a 0 con `timestamp_ms` creciente | Se acepta (la decisión usa `timestamp_ms`) |
| Oclusión de una extremidad | `visibility < 0.5` | El productor congela el último valor filtrado y omite la rotación afectada; el consumidor no mueve el hueso con visibilidad baja y conserva su pose |
| Landmark nunca visto | no hay valor previo | No se transmite |
| Sin paquetes (productor detenido) | > 500 ms sin datos | El robot mantiene la última pose; se avisa por consola una sola vez |
| Consumidor no escucha | `OSError` en `sendto` | El productor lo ignora y sigue capturando |
| Persona no detectada | ninguna detección o el objetivo no está | Se envía el paquete latido `tracking=false`. El consumidor mantiene la pose `REST_AFTER_S` (2 s) y luego vuelve suavemente a la pose inicial (decaimiento exponencial, τ = 0,25 s); al reaparecer la persona, la sigue de nuevo |
| Varias personas en cuadro | `num_poses > 1` | `TargetTracker` bloquea al cuerpo de mayor área y solo acepta detecciones a menos de 0,30 (imagen normalizada) de su último centro; las demás se ignoran. Si el objetivo falta > 1,5 s se elige de nuevo al más grande y se reinician filtros y calibración de cabeza |
| Cabeza con oreja o nariz ocluida | `visibility < 0.5` en 0, 7 u 8 | Se omite `head_quaternion`; la cabeza conserva su pose |
| Ángulo fuera de límites mecánicos | comparación con límites del URDF | Se recorta (clamp) en la salida ROS |

**Concurrencia:** dos procesos independientes, sin memoria compartida ni locks; la sincronización es solo por el flujo de datagramas. El consumidor corre en el hilo principal de Blender (obligatorio para modificar `bpy.data`), por eso el sondeo debe ser no bloqueante.

---

### 7.1 Piernas inestables (temblor)

Las piernas son lo que peor detecta la cámara cuando quedan cortadas por el borde del cuadro, tapadas o muy cerca del límite inferior: MediaPipe las estima con ruido y su visibilidad oscila alrededor del umbral, así que la pierna aparecía y desaparecía y temblaba. Medidas (constantes `LEG_*` en `mocap_producer.py`):

| Medida | Efecto |
|---|---|
| One Euro propio para cadera, rodilla y tobillo (`min_cutoff` 0.4, `beta` 0.8) | Más suavizado que en brazos, que sí necesitan baja latencia |
| Histéresis de visibilidad (se activa con ≥ 0.75, se desactiva con < 0.55) y landmark a más de 3 % del borde de la imagen | La pierna no parpadea; si no es fiable se omite y Blender conserva la última pose |
| EMA (α = 0.30) y zona muerta de 2.5° sobre la dirección del muslo; igual para la rodilla (3°) | Elimina micro-movimientos sin impedir los gestos reales |

En una prueba sintética con ruido de 3 cm, el movimiento medio de la cadera entre frames bajó de 3.9° a 0.75°. Recomendación de captura: situarse a 2–3 m para que se vean cadera, rodillas y tobillos, y con buena luz (con poca luz la cámara baja a ≈ 15 FPS).

## 8. Preparación para ROS 2

Mensaje: `sensor_msgs/msg/JointState` en el tópico `/joint_states`.

| Campo | Contenido |
|---|---|
| `header.stamp` | `sec` y `nanosec` del instante de captura |
| `header.frame_id` | `base_link` |
| `name` | `left_shoulder_pitch`, `left_shoulder_roll`, `left_elbow_flex`, `right_shoulder_pitch`, `right_shoulder_roll`, `right_elbow_flex`, `head_yaw`, `head_pitch` |
| `position` | rad, recortados al límite mecánico |
| `velocity` | rad/s, derivada numérica entre frames consecutivos |
| `effort` | `[]` (control puramente cinemático) |

**Límites mecánicos (ajustar al URDF real del humanoide):**

| Articulación | Mínimo (rad) | Máximo (rad) |
|---|---|---|
| `*_shoulder_pitch` | −1.57 | 1.57 |
| `*_shoulder_roll` | −0.35 | 3.14 |
| `*_elbow_flex` | 0.00 | 2.60 |
| `head_yaw` (+ = mira a su izquierda) | −1.40 | 1.40 |
| `head_pitch` (REP 103: + = nariz hacia abajo) | −0.80 | 0.80 |

En Blender la cabeza se limita además a 75° de giro total (`HEAD_MAX_DEG`).

El productor puede publicar con `rclpy` (`--ros`) y la tecla `s` guarda el último mensaje en `teleop_joint_state_payload.json`.

---

## 9. Plan de pruebas

| # | Prueba | Resultado esperado |
|---|---|---|
| 1 | Brazo colgando frente a la cámara | pitch ≈ 0, roll ≈ 0, codo ≈ 0 |
| 2 | Brazo izquierdo en T | roll ≈ π/2, pitch = 0 |
| 3 | Brazo izquierdo al frente | pitch ≈ π/2 (el roll se mantiene: singularidad) |
| 3b | Subir el brazo izquierdo de lado, de colgando a vertical | roll sube continuo de 0 a π; sin saltos mayores de ~10° por frame |
| 4 | Codo a 90° | `elbow_flex` ≈ 1.57 |
| 5 | Persona quieta 10 s | Robot sin temblor visible |
| 6 | Movimiento rápido de brazo | Robot sigue sin retraso perceptible |
| 7 | Tapar una mano con la otra | El hueso ocluido conserva pose; no hay saltos |
| 8 | Cerrar el productor | Robot se detiene, Blender sigue respondiendo |
| 9 | Levantar el brazo izquierdo | Se mueve el brazo `.L` del robot (el izquierdo anatómico) |
| 10 | Girar la cabeza a mi izquierda | La cabeza del robot gira hacia su izquierda (+X); `head_yaw` > 0 |
| 11 | Mirar hacia arriba | La cabeza del robot sube; `head_pitch` < 0 |
| 12 | Otra persona entra al cuadro | Se dibuja "IGNORADO" y el robot no cambia de objetivo |
| 13 | Salir del cuadro > 2 s | El robot vuelve suavemente a la pose inicial; al volver, me sigue otra vez |

---

## 10. Supuestos y dependencias

- Python ≥ 3.9 con `opencv-python`, `mediapipe`, `numpy` (productor); Blender ≥ 3.x (consumidor).
- La `Armature` usa los nombres de hueso configurados en `BONE_CHAIN` y el robot mira hacia −Y.
- Cámara frontal, persona entera o torso completo en cuadro, buena iluminación.
