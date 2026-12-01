#!/usr/bin/env python3
"""
mocap_producer.py  --  PROCESO PRODUCTOR (Camino A, Spec-Driven Development)

Captura la webcam con OpenCV, extrae los 33 pose landmarks con MediaPipe Pose,
filtra con One Euro Filter, calcula rotaciones articulares (producto escalar,
producto vectorial y cuaterniones) y envia un datagrama UDP JSON por frame hacia
el consumidor (Blender). Implementa el contrato definido en spec.md.

NOVEDADES (v2)
    * Seguimiento de UNA sola persona: se detectan hasta --max-poses cuerpos, se "bloquea"
      el objetivo (el mas grande/cercano al iniciar) y el resto se IGNORA.
    * Cabeza: orientacion de la cabeza (yaw/pitch/roll) a partir de nariz y orejas,
      enviada como "head_quaternion" y como head_yaw/head_pitch en el JointState.
    * Sin persona: se envia un paquete "latido" con tracking=false; el consumidor devuelve
      al robot a la pose inicial.

Instalacion:
    pip install opencv-python mediapipe numpy
    (MediaPipe >= 1.0 usa la API "Tasks": la primera vez el script descarga solo el modelo
     pose_landmarker_full.task junto a este archivo; hace falta internet esa vez.)

Uso:
    python mocap_producer.py                    # camara 0, UDP 127.0.0.1:5005
    python mocap_producer.py --camera 1 --port 5005
    python mocap_producer.py --max-poses 4      # mas personas candidatas a ignorar
    python mocap_producer.py --ros              # ademas publica /joint_states (si hay rclpy)

Teclas en la ventana de preview:
    q = salir     s = guardar teleop_joint_state_payload.json con el ultimo JointState
    r = soltar el objetivo y volver a elegir (el cuerpo mas grande)
    c = recalibrar la cabeza (mira de frente a la camara ~1 s)

Sistemas de referencia (ver spec.md, seccion 3):
    - "landmarks" del paquete UDP  -> marco MediaPipe world (metros, origen en caderas,
                                      X derecha de la imagen, Y abajo, Z hacia el fondo)
    - "joint_rotations"            -> marco Blender (Z arriba, Y profundidad)
    - JointState                   -> marco ROS REP 103 (X adelante, Y izquierda, Z arriba)
"""
import argparse
import json
import math
import socket
import time

import numpy as np

# --------------------------------------------------------------------------
# CONFIGURACION
# --------------------------------------------------------------------------
UDP_HOST = "127.0.0.1"
UDP_PORT = 5005
VIS_MIN = 0.5  # por debajo de esta visibilidad el landmark se considera ocluido

# Landmarks que se transmiten (indices oficiales de MediaPipe Pose)
LANDMARKS = {
    0: "NOSE", 7: "LEFT_EAR", 8: "RIGHT_EAR",
    11: "LEFT_SHOULDER", 12: "RIGHT_SHOULDER",
    13: "LEFT_ELBOW",    14: "RIGHT_ELBOW",
    15: "LEFT_WRIST",    16: "RIGHT_WRIST",
    23: "LEFT_HIP",      24: "RIGHT_HIP",
    25: "LEFT_KNEE",     26: "RIGHT_KNEE",
    27: "LEFT_ANKLE",    28: "RIGHT_ANKLE",
}

# One Euro Filter (coordenadas en metros). Ajustar con la camara real:
#   min_cutoff  (Hz): mas bajo = menos temblor en reposo, mas lag
#   beta             : mas alto = menos lag en movimientos rapidos
ONE_EURO = dict(min_cutoff=1.5, beta=8.0, d_cutoff=1.0)

# Piernas: son lo que peor ve la camara (suelen quedar medio fuera de cuadro, ocultas por la
# mesa o muy cerca del borde) y MediaPipe las "inventa" con ruido. Se filtran mucho mas fuerte,
# solo se usan si se ven con claridad (histeresis, para que no parpadeen) y la direccion del
# muslo y el angulo de rodilla llevan ademas suavizado y zona muerta.
LEG_IDS = (23, 24, 25, 26, 27, 28)
LEG_ONE_EURO = dict(min_cutoff=0.4, beta=0.8, d_cutoff=1.0)
LEG_VIS_ON = 0.75          # visibilidad minima para ACTIVAR una pierna
LEG_VIS_OFF = 0.55         # por debajo de esto se DESACTIVA (histeresis)
LEG_FRAME_MARGIN = 0.03    # el landmark debe estar a mas de este margen del borde de la imagen
LEG_DIR_ALPHA = 0.30       # suavizado exponencial de la direccion del muslo (0..1; menor = mas suave)
LEG_DEADBAND_DEG = 2.5     # cambios menores a esto no mueven la pierna
LEG_KNEE_ALPHA = 0.30
LEG_KNEE_DEADBAND_DEG = 3.0

# Limites mecanicos (rad) -- AJUSTAR a los limites del URDF de tu humanoide
JOINT_LIMITS = {
    "shoulder_pitch": (-1.57, 1.57),   # asin(dx): nunca pasa de +-90 deg
    "shoulder_roll":  (-0.35, 3.14),   # abduccion positiva en ambos lados
    "elbow_flex":     (0.0, 2.60),
    "head_yaw":       (-1.40, 1.40),   # + = mira a su izquierda
    "head_pitch":     (-0.80, 0.80),   # REP 103: + = nariz hacia abajo
}
ROS_JOINT_NAMES = [
    "left_shoulder_pitch", "left_shoulder_roll", "left_elbow_flex",
    "right_shoulder_pitch", "right_shoulder_roll", "right_elbow_flex",
    "head_yaw", "head_pitch",
]
ROS_FRAME_ID = "base_link"

# Hombro: si cos(pitch) < SINGULAR_BAND (brazo casi recto al frente) el roll es indefinido/ruidoso
# y se mantiene el roll anterior (ver shoulder_pitch_roll)
SINGULAR_BAND = 0.30

# Cabeza: la nariz queda unos cm por debajo de la linea de las orejas, asi que "mirar de
# frente" no da identidad. Se calibra la postura neutra promediando estos frames.
HEAD_CAL_FRAMES = 30

# Seguimiento de objetivo (coordenadas de imagen normalizadas 0..1)
TRACK_MAX_JUMP = 0.30     # desplazamiento maximo del centro entre frames para seguir siendo "el mismo"
TRACK_RELOCK_S = 1.5      # sin ver al objetivo este tiempo -> se elige de nuevo al mas grande


# --------------------------------------------------------------------------
# FILTRO ONE EURO  (Casiez et al., CHI 2012)
# --------------------------------------------------------------------------
def _alpha(cutoff, dt):
    tau = 1.0 / (2.0 * math.pi * cutoff)
    return 1.0 / (1.0 + tau / dt)


class OneEuroFilter:
    """Pasa-bajos de primer orden con frecuencia de corte adaptativa a la velocidad."""

    def __init__(self, min_cutoff=1.0, beta=0.0, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.t_prev = None
        self.x_prev = 0.0
        self.dx_prev = 0.0

    def __call__(self, x, t):
        if self.t_prev is None:
            self.t_prev, self.x_prev, self.dx_prev = t, x, 0.0
            return x
        dt = max(t - self.t_prev, 1e-6)
        dx = (x - self.x_prev) / dt
        a_d = _alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = _alpha(cutoff, dt)
        x_hat = a * x + (1.0 - a) * self.x_prev
        self.t_prev, self.x_prev, self.dx_prev = t, x_hat, dx_hat
        return x_hat


# --------------------------------------------------------------------------
# TRANSFORMACION DE COORDENADAS
# --------------------------------------------------------------------------
def mp_to_blender(p):
    """MediaPipe (x der, y abajo, z fondo) -> Blender (x der, y fondo, z arriba)."""
    return np.array([p[0], p[2], -p[1]], dtype=float)


def blender_to_ros(v):
    """Blender (persona de frente a -Y) -> ROS REP 103 (x adelante, y izq, z arriba)."""
    return np.array([-v[1], v[0], v[2]], dtype=float)


# --------------------------------------------------------------------------
# MATEMATICA VECTORIAL
# --------------------------------------------------------------------------
def _clamp(x, lo=-1.0, hi=1.0):
    return max(lo, min(hi, x))


def unit(v):
    n = float(np.linalg.norm(v))
    return None if n < 1e-9 else v / n


def joint_angle(p_a, p_b, p_c):
    """Angulo de flexion en p_b: 0 = segmento recto, pi = totalmente plegado."""
    v1, v2 = p_b - p_a, p_c - p_b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return None
    return math.acos(_clamp(float(np.dot(v1, v2) / (n1 * n2))))


def quat_from_to(a, b):
    """Cuaternion [w,x,y,z] que rota el vector a hacia b: q=[cos(t/2), u*sin(t/2)]."""
    a, b = unit(a), unit(b)
    if a is None or b is None:
        return [1.0, 0.0, 0.0, 0.0]
    d = _clamp(float(np.dot(a, b)))
    theta = math.acos(d)
    axis = np.cross(a, b)
    n = float(np.linalg.norm(axis))
    if n < 1e-8:
        if d > 0:                       # vectores paralelos: sin rotacion
            return [1.0, 0.0, 0.0, 0.0]
        axis = np.cross(a, [1.0, 0.0, 0.0])      # antiparalelos: eje perpendicular
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, [0.0, 1.0, 0.0])
        axis = unit(axis)
    else:
        axis = axis / n
    s = math.sin(theta / 2.0)
    return [math.cos(theta / 2.0), float(axis[0] * s), float(axis[1] * s), float(axis[2] * s)]


def shoulder_pitch_roll(d_ros, side, prev_roll=0.0):
    """
    Descompone la direccion unitaria hombro->codo (marco ROS) en pitch y roll con el modelo
        d = Rx(roll) . Ry(pitch) . (0, 0, -1)        (reposo: brazo colgando)
              =>  d = ( sin p,  cos p * sin r,  -cos p * cos r )   [brazo izquierdo]
    de donde:   pitch = asin(dx)            en [-90, 90] deg  (sin saltos de +-180)
                roll  = atan2(lateral, -dz) en (-180, 180]    (pasa de 90 a 180 al subir el brazo)
    La singularidad (gimbal lock) queda en pitch = +-90 deg (brazo recto al frente/atras), donde
    el roll es indefinido: ahi se mantiene el roll previo. El levantamiento lateral del brazo
    (T-pose, brazos arriba) NO pasa por una singularidad.
    pitch + = hacia adelante, roll + = abduccion lateral (+dy brazo izq., -dy brazo der.).
    """
    dx, dy, dz = d_ros
    lateral = dy if side == "left" else -dy
    pitch = math.asin(_clamp(float(dx)))
    if math.hypot(lateral, dz) > SINGULAR_BAND:              # cos(pitch) > banda
        roll = math.atan2(lateral, -dz)
        roll += 2.0 * math.pi * round((prev_roll + 0.5 - roll) / (2.0 * math.pi))   # +0.5: desempata hacia +180 (continuidad)
    else:
        roll = prev_roll
    return pitch, roll


def _limit(value, joint_type):
    lo, hi = JOINT_LIMITS[joint_type]
    return max(lo, min(hi, value))


# --------------------------------------------------------------------------
# CABEZA: marco de la cabeza a partir de nariz y orejas
# --------------------------------------------------------------------------
def head_frame(nose, ear_l, ear_r):
    """
    Marco ortonormal de la cabeza en coordenadas Blender (columnas = ejes):
        X = izquierda del personaje   (oreja izq - oreja der)
        Y = hacia atras               (-adelante)
        Z = arriba
    Con la persona de frente a la camara y mirando al frente: X=(1,0,0), Y=(0,1,0), Z=(0,0,1).
    Devuelve None si los puntos son degenerados.
    """
    x = unit(ear_l - ear_r)
    if x is None:
        return None
    f0 = nose - 0.5 * (ear_l + ear_r)
    f0 = f0 - float(np.dot(f0, x)) * x          # adelante, ortogonal al eje de las orejas
    f = unit(f0)
    if f is None:
        return None
    z = unit(np.cross(f, x))                    # adelante x izquierda = arriba
    if z is None:
        return None
    y = np.cross(z, x)                          # = -adelante
    return np.column_stack([x, y, z])


def orthonormalize(m):
    """Matriz 3x3 aproximada -> rotacion pura mas cercana (SVD)."""
    u, _, vt = np.linalg.svd(m)
    r = u @ vt
    if np.linalg.det(r) < 0:
        u[:, -1] *= -1
        r = u @ vt
    return r


def mat_to_quat(m):
    """Rotacion 3x3 -> cuaternion [w,x,y,z] (metodo de Shepperd), con w >= 0."""
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    q /= np.linalg.norm(q)
    return [float(c) for c in (q if q[0] >= 0 else -q)]


# --------------------------------------------------------------------------
# SELECCION DE OBJETIVO (ignora a las demas personas)
# --------------------------------------------------------------------------
class TargetTracker:
    """
    Elige UNA persona entre las detectadas y la sigue; el resto se ignora.

    - Sin objetivo: se bloquea al cuerpo con mayor area en pantalla (el mas cercano).
    - Con objetivo: en cada frame se toma la deteccion cuyo centro esta mas cerca del ultimo
      centro conocido. Si esta a mas de TRACK_MAX_JUMP, NO es el objetivo y se ignora.
      (Limite conocido: dos personas pegadas, a menos de TRACK_MAX_JUMP, pueden confundirse.)
    - Si el objetivo desaparece mas de TRACK_RELOCK_S, se vuelve a elegir al mas grande.
    """

    def __init__(self, max_jump=TRACK_MAX_JUMP, relock_s=TRACK_RELOCK_S):
        self.max_jump, self.relock_s = max_jump, relock_s
        self.center = None
        self.last_seen = None

    def release(self):
        self.center = None

    @staticmethod
    def summarize(pts):
        """pts: 33 tuplas (x, y, visibilidad) normalizadas -> (centro, area) o None."""
        vis = [(x, y) for x, y, v in pts if v >= 0.3]
        if len(vis) < 4:
            return None
        xs, ys = [p[0] for p in vis], [p[1] for p in vis]
        area = (max(xs) - min(xs)) * (max(ys) - min(ys))
        torso = [(pts[i][0], pts[i][1]) for i in (11, 12, 23, 24) if pts[i][2] >= 0.3]
        pool = torso if torso else vis
        center = (sum(p[0] for p in pool) / len(pool), sum(p[1] for p in pool) / len(pool))
        return center, area

    def _lock(self, center, t):
        self.center, self.last_seen = center, t

    def select(self, poses, t):
        """poses: lista de poses (cada una = 33 tuplas). Devuelve (indice|None, bloqueo_nuevo)."""
        infos = []
        for i, pts in enumerate(poses):
            s = self.summarize(pts)
            if s:
                infos.append((i, s[0], s[1]))
        if not infos:
            if self.center is not None and t - self.last_seen > self.relock_s:
                self.center = None
            return None, False
        if self.center is None:
            i, c, _ = max(infos, key=lambda r: r[2])
            self._lock(c, t)
            return i, True
        gap = t - self.last_seen
        if gap > self.relock_s:                      # el objetivo no volvio: nuevo objetivo
            i, c, _ = max(infos, key=lambda r: r[2])
            self._lock(c, t)
            return i, True
        i, c, _ = min(infos, key=lambda r: math.dist(r[1], self.center))
        if math.dist(c, self.center) <= self.max_jump:
            self._lock(c, t)
            return i, False
        return None, False                            # otra persona: se ignora


# --------------------------------------------------------------------------
# PROCESADOR DE POSE  (independiente de camara/MediaPipe -> testeable)
# --------------------------------------------------------------------------
class PoseProcessor:
    """Convierte 33 landmarks crudos en (paquete UDP, JointState)."""

    REST_DIR_BLENDER = np.array([0.0, 0.0, -1.0])   # brazo colgando

    def __init__(self):
        self.filters = {}
        self.last = {}            # idx -> ultimo valor filtrado (para oclusion)
        self.frame_id = 0
        self.prev_pos = None
        self.prev_t = None
        self.prev_roll = {"left": 0.0, "right": 0.0}   # estado del unwrap del roll (sin recortar)
        self.leg_on = {"left": False, "right": False}      # estado con histeresis
        self.leg_dir = {"left": None, "right": None}       # direccion del muslo suavizada
        self.leg_knee = {"left": None, "right": None}      # angulo de rodilla suavizado
        self.head_M0 = None       # marco neutro de la cabeza (calibracion)
        self.calibrating = False
        self._cal = []

    # -- calibracion de la cabeza -------------------------------------------------
    def start_head_calibration(self):
        self.head_M0, self._cal, self.calibrating = None, [], True
        print("[CABEZA] calibrando: mira de frente a la camara ~1 s")

    def reset(self):
        """Nuevo objetivo: se descartan filtros y ultimos valores, y se recalibra la cabeza."""
        self.filters.clear()
        self.last.clear()
        self.prev_roll = {"left": 0.0, "right": 0.0}
        self.leg_on = {"left": False, "right": False}
        self.leg_dir = {"left": None, "right": None}
        self.leg_knee = {"left": None, "right": None}
        self.start_head_calibration()

    # -- internos -----------------------------------------------------------------
    def _filt(self, idx, raw, t_s):
        out = []
        for ax in range(3):
            params = LEG_ONE_EURO if idx in LEG_IDS else ONE_EURO
            f = self.filters.setdefault((idx, ax), OneEuroFilter(**params))
            out.append(f(float(raw[ax]), t_s))
        return np.array(out)

    def _head_rotation(self, visible):
        """Rotacion (mundo, Blender) de la cabeza respecto a su postura neutra, o None."""
        if not all(visible.get(i, False) and i in self.last for i in (0, 7, 8)):
            return None
        nose, ear_l, ear_r = (mp_to_blender(self.last[i]) for i in (0, 7, 8))
        M = head_frame(nose, ear_l, ear_r)
        if M is None:
            return None
        if self.head_M0 is None:
            if not self.calibrating:
                self.start_head_calibration()
            self._cal.append(M)
            if len(self._cal) >= HEAD_CAL_FRAMES:
                self.head_M0 = orthonormalize(sum(self._cal))
                self.calibrating = False
                print("[CABEZA] calibrada (c = recalibrar)")
            return None
        return M @ self.head_M0.T          # Q tal que Q @ M0 = M  (neutro -> identidad)

    # -- API ----------------------------------------------------------------------
    def _leg_usable(self, side, idxs, world_lms, image_lms):
        """Pierna usable: visible con histeresis y dentro del cuadro de la camara."""
        thr = LEG_VIS_OFF if self.leg_on[side] else LEG_VIS_ON
        ok = all(world_lms[i][3] >= thr for i in idxs)
        if ok and image_lms is not None:
            m = LEG_FRAME_MARGIN
            ok = all(m <= image_lms[i][0] <= 1 - m and m <= image_lms[i][1] <= 1 - m for i in idxs)
        if ok != self.leg_on[side]:
            self.leg_on[side] = ok
            if not ok:                       # al perderse, se olvida el suavizado
                self.leg_dir[side] = None
                self.leg_knee[side] = None
        return ok

    def _smooth_dir(self, side, d):
        """EMA + zona muerta sobre la direccion unitaria del muslo."""
        prev = self.leg_dir[side]
        if prev is None:
            self.leg_dir[side] = d
            return d
        new = unit((1.0 - LEG_DIR_ALPHA) * prev + LEG_DIR_ALPHA * d)
        if new is None:
            return prev
        ang = math.degrees(math.acos(_clamp(float(np.dot(new, prev)))))
        if ang < LEG_DEADBAND_DEG:
            return prev
        self.leg_dir[side] = new
        return new

    def _smooth_knee(self, side, k):
        prev = self.leg_knee[side]
        if prev is None:
            self.leg_knee[side] = k
            return k
        new = (1.0 - LEG_KNEE_ALPHA) * prev + LEG_KNEE_ALPHA * k
        if abs(math.degrees(new - prev)) < LEG_KNEE_DEADBAND_DEG:
            return prev
        self.leg_knee[side] = new
        return new

    def process(self, world_lms, t_s=None, image_lms=None):
        """world_lms: lista de 33 tuplas (x, y, z, visibility) en metros (MediaPipe world).
        image_lms (opcional): 33 tuplas (x, y, vis) normalizadas, para saber si la pierna esta en cuadro."""
        t_s = time.time() if t_s is None else t_s
        landmarks_out, visible = {}, {}
        for idx, name in LANDMARKS.items():
            x, y, z, vis = world_lms[idx]
            if vis >= VIS_MIN:
                self.last[idx] = self._filt(idx, (x, y, z), t_s)
            elif idx not in self.last:
                continue                     # nunca visto: no se transmite
            p = self.last[idx]               # ocluido: se congela el ultimo valor
            visible[idx] = vis >= VIS_MIN
            landmarks_out[str(idx)] = {
                "name": name, "x": round(float(p[0]), 5), "y": round(float(p[1]), 5),
                "z": round(float(p[2]), 5), "visibility": round(float(vis), 3),
            }

        rotations, ros_pos = {}, []
        for side, (s_i, e_i, w_i) in (("left", (11, 13, 15)), ("right", (12, 14, 16))):
            if not all(i in self.last and visible.get(i, False) for i in (s_i, e_i, w_i)):
                ros_pos += [None, None, None]
                continue
            S, E, W = (mp_to_blender(self.last[i]) for i in (s_i, e_i, w_i))
            elbow = joint_angle(S, E, W)
            upper = unit(E - S)
            if elbow is None or upper is None:
                ros_pos += [None, None, None]
                continue
            rotations[f"{side}_elbow_angle_rad"] = round(elbow, 5)
            rotations[f"{side}_shoulder_quaternion"] = [
                round(c, 5) for c in quat_from_to(self.REST_DIR_BLENDER, upper)]
            pitch, roll = shoulder_pitch_roll(blender_to_ros(upper), side, self.prev_roll[side])
            self.prev_roll[side] = roll
            ros_pos += [_limit(pitch, "shoulder_pitch"), _limit(roll, "shoulder_roll"),
                        _limit(elbow, "elbow_flex")]

        # Piernas: la cadera es articulacion esferica -> cuaternion (igual que el hombro);
        # la rodilla es bisagra -> angulo. Reposo: pierna colgando (0, 0, -1) en marco Blender.
        for side, (h_i, k_i, a_i) in (("left", (23, 25, 27)), ("right", (24, 26, 28))):
            if not self._leg_usable(side, (h_i, k_i), world_lms, image_lms) \
                    or not all(i in self.last for i in (h_i, k_i)):
                continue                     # pierna poco fiable: se omite y Blender conserva la ultima pose
            Hp, Kp = (mp_to_blender(self.last[i]) for i in (h_i, k_i))
            thigh = unit(Kp - Hp)
            if thigh is None:
                continue
            thigh = self._smooth_dir(side, thigh)
            rotations[f"{side}_hip_quaternion"] = [
                round(c, 5) for c in quat_from_to(self.REST_DIR_BLENDER, thigh)]
            m = LEG_FRAME_MARGIN
            ankle_ok = a_i in self.last and world_lms[a_i][3] >= LEG_VIS_ON and (
                image_lms is None or (m <= image_lms[a_i][0] <= 1 - m and m <= image_lms[a_i][1] <= 1 - m))
            if ankle_ok:
                knee = joint_angle(Hp, Kp, mp_to_blender(self.last[a_i]))
                if knee is not None:
                    rotations[f"{side}_knee_angle_rad"] = round(self._smooth_knee(side, knee), 5)

        Q = self._head_rotation(visible)
        if Q is None:
            ros_pos += [None, None]
        else:
            rotations["head_quaternion"] = [round(c, 5) for c in mat_to_quat(Q)]
            f_ros = blender_to_ros(Q @ np.array([0.0, -1.0, 0.0]))     # hacia donde mira
            yaw = math.atan2(f_ros[1], f_ros[0])
            pitch = -math.asin(_clamp(float(f_ros[2])))                  # REP 103: + = abajo
            ros_pos += [_limit(yaw, "head_yaw"), _limit(pitch, "head_pitch")]

        packet = {
            "timestamp_ms": int(t_s * 1000),
            "frame_id": self.frame_id,
            "tracking": True,
            "landmarks": landmarks_out,
            "joint_rotations": rotations,
        }
        self.frame_id += 1
        return packet, self._joint_state(ros_pos, t_s)

    def empty_packet(self, t_s=None):
        """Latido cuando no hay objetivo: el consumidor sabe que no hay persona (no que el
        productor se cayo) y devuelve al robot a la pose inicial."""
        t_s = time.time() if t_s is None else t_s
        packet = {"timestamp_ms": int(t_s * 1000), "frame_id": self.frame_id,
                  "tracking": False, "landmarks": {}, "joint_rotations": {}}
        self.frame_id += 1
        return packet

    def _joint_state(self, positions, t_s):
        """Estructura equivalente a sensor_msgs/msg/JointState (None -> se mantiene el previo)."""
        if self.prev_pos is None:
            self.prev_pos = [0.0] * len(positions)
        pos = [p if p is not None else self.prev_pos[i] for i, p in enumerate(positions)]
        dt = (t_s - self.prev_t) if self.prev_t else 0.0
        vel = [(pos[i] - self.prev_pos[i]) / dt if dt > 1e-6 else 0.0 for i in range(len(pos))]
        self.prev_pos, self.prev_t = pos, t_s
        return {
            "header": {"stamp": {"sec": int(t_s), "nanosec": int((t_s % 1) * 1e9)},
                       "frame_id": ROS_FRAME_ID},
            "name": list(ROS_JOINT_NAMES),
            "position": [round(p, 5) for p in pos],
            "velocity": [round(v, 5) for v in vel],
            "effort": [],
        }


# --------------------------------------------------------------------------
# PUBLICADOR ROS 2 OPCIONAL
# --------------------------------------------------------------------------
class RosPublisher:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        rclpy.init()
        self._rclpy = rclpy
        self._msg_cls = JointState
        self.node = Node("mocap_producer")
        self.pub = self.node.create_publisher(JointState, "/joint_states", 10)

    def publish(self, st):
        m = self._msg_cls()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = st["header"]["frame_id"]
        m.name, m.position, m.velocity = st["name"], st["position"], st["velocity"]
        self.pub.publish(m)

    def close(self):
        self.node.destroy_node()
        self._rclpy.shutdown()


# --------------------------------------------------------------------------
# BUCLE PRINCIPAL
# --------------------------------------------------------------------------
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
             "pose_landmarker_{v}/float16/latest/pose_landmarker_{v}.task")
# Pares de landmarks que se dibujan en la vista previa (torso, brazos, piernas y cabeza)
DRAW_PAIRS = [(11, 12), (11, 13), (13, 15), (12, 14), (14, 16), (11, 23), (12, 24),
              (23, 24), (23, 25), (25, 27), (24, 26), (26, 28), (7, 0), (0, 8)]


def ensure_model(path, variant):
    """MediaPipe >= 1.0 ya no incluye el modelo: se descarga una sola vez junto al script."""
    import os
    import urllib.request
    if os.path.isfile(path) and os.path.getsize(path) > 100_000:
        return path
    url = MODEL_URL.format(v=variant)
    print(f"[PRODUCTOR] descargando modelo de pose ({variant}) -> {path}")
    try:
        urllib.request.urlretrieve(url, path + ".part")
        os.replace(path + ".part", path)
    except Exception as e:
        raise SystemExit(f"No se pudo descargar el modelo ({e}).\n"
                         f"Descargalo a mano desde:\n  {url}\ny guardalo como:\n  {path}")
    return path


def image_poses_from_result(res):
    """PoseLandmarkerResult -> lista de poses; cada pose = 33 tuplas (x, y, visibilidad) normalizadas."""
    return [[(l.x, l.y, l.visibility if l.visibility is not None else 0.0) for l in pose]
            for pose in (res.pose_landmarks or [])]


def world_landmarks_from_result(res, idx=0):
    """PoseLandmarkerResult -> 33 tuplas (x, y, z, visibility) en metros de la persona idx, o None."""
    if not res.pose_world_landmarks or idx >= len(res.pose_world_landmarks):
        return None
    return [(l.x, l.y, l.z, l.visibility if l.visibility is not None else 0.0)
            for l in res.pose_world_landmarks[idx]]


def draw_pose(frame, res, cv2, target=None):
    """Dibuja el esqueleto. El objetivo va en amarillo/rojo; las demas personas, en gris."""
    if not res.pose_landmarks:
        return
    h, w = frame.shape[:2]
    for n, pts in enumerate(res.pose_landmarks):
        is_target = (target is None and n == 0) or n == target
        line_c, dot_c, th = ((0, 255, 255), (0, 0, 255), 2) if is_target else ((130, 130, 130), (130, 130, 130), 1)
        for a, b in DRAW_PAIRS:
            pa, pb = pts[a], pts[b]
            if min(pa.visibility or 0.0, pb.visibility or 0.0) < VIS_MIN:
                continue
            cv2.line(frame, (int(pa.x * w), int(pa.y * h)), (int(pb.x * w), int(pb.y * h)), line_c, th)
        for i in LANDMARKS:
            p = pts[i]
            if (p.visibility or 0.0) >= VIS_MIN:
                cv2.circle(frame, (int(p.x * w), int(p.y * h)), 4 if is_target else 2, dot_c, -1)
        if not is_target:
            xs = [p.x for p in pts if (p.visibility or 0.0) >= 0.3]
            ys = [p.y for p in pts if (p.visibility or 0.0) >= 0.3]
            if xs:
                cv2.putText(frame, "IGNORADO", (int(min(xs) * w), max(15, int(min(ys) * h) - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (130, 130, 130), 1)


def run(args):
    import os
    import sys

    import cv2
    import mediapipe as mp
    from mediapipe.tasks.python import BaseOptions, vision

    model_path = args.model or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                            f"pose_landmarker_{args.variant}.task")
    ensure_model(model_path, args.variant)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = (args.host, args.port)

    cap = (cv2.VideoCapture(args.camera, cv2.CAP_DSHOW) if sys.platform == "win32"
           else cv2.VideoCapture(args.camera))
    if not cap.isOpened():
        raise SystemExit(f"No se pudo abrir la camara {args.camera}")
    if args.mjpg:   # MJPG suele permitir 30 FPS donde el formato por defecto se queda en 15
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if args.fps:
        cap.set(cv2.CAP_PROP_FPS, args.fps)
    if args.exposure is not None:
        # DirectShow: 0.25 = exposicion manual (0.75 = automatica). El valor suele ir de -13 a 0
        # (log2 de segundos): -5 = 31 ms, -6 = 16 ms, -7 = 8 ms. Mas negativo = mas oscuro y mas FPS.
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
        cap.set(cv2.CAP_PROP_EXPOSURE, args.exposure)
    if args.settings:
        cap.set(cv2.CAP_PROP_SETTINGS, 1)   # abre el panel del driver (solo Windows/DirectShow)
    print(f"[CAMARA] FPS reportados: {cap.get(cv2.CAP_PROP_FPS):.0f} | exposicion: "
          f"{cap.get(cv2.CAP_PROP_EXPOSURE):.1f} | auto-exposicion: {cap.get(cv2.CAP_PROP_AUTO_EXPOSURE):.2f}")

    # Modo VIDEO: el suavizado lo hace nuestro One Euro (MediaPipe Tasks no filtra en este modo).
    # num_poses > 1 permite VER a otras personas para poder ignorarlas explicitamente.
    pose = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=model_path),
        running_mode=vision.RunningMode.VIDEO, num_poses=max(1, args.max_poses),
        min_pose_detection_confidence=0.5, min_pose_presence_confidence=0.5,
        min_tracking_confidence=0.5))
    last_ts_ms = 0

    proc = PoseProcessor()
    tracker = TargetTracker()
    ros = None
    if args.ros:
        try:
            ros = RosPublisher()
            print("[ROS] publicando en /joint_states")
        except Exception as e:  # rclpy no instalado u otro error
            print(f"[ROS] no disponible ({e}); se continua sin publicar")

    last_state, t_fps, n_fps, fps = None, time.time(), 0, 0.0
    print(f"[PRODUCTOR] enviando a udp://{args.host}:{args.port}  "
          f"(q=salir, s=guardar JointState, r=re-elegir objetivo, c=calibrar cabeza)")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            ts_ms = max(int(time.monotonic() * 1000), last_ts_ms + 1)   # estrictamente creciente
            last_ts_ms = ts_ms
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            res = pose.detect_for_video(mp_image, ts_ms)

            # --- elegir UNA persona e ignorar el resto ---
            idx, new_lock = tracker.select(image_poses_from_result(res), time.time())
            if new_lock:
                proc.reset()
                print(f"[OBJETIVO] persona bloqueada ({len(res.pose_landmarks or [])} detectada(s))")
            lms = world_landmarks_from_result(res, idx) if idx is not None else None

            if lms:
                img_poses = image_poses_from_result(res)
                packet, last_state = proc.process(
                    lms, image_lms=img_poses[idx] if idx < len(img_poses) else None)
                if ros:
                    ros.publish(last_state)
            else:
                packet = proc.empty_packet()          # latido: sin persona objetivo
            try:
                sock.sendto(json.dumps(packet, separators=(",", ":")).encode("utf-8"), addr)
            except OSError:
                pass  # UDP: si no hay consumidor escuchando, se ignora
            if not args.no_preview:
                draw_pose(frame, res, cv2, idx)

            n_fps += 1
            if time.time() - t_fps >= 1.0:
                fps, n_fps, t_fps = n_fps / (time.time() - t_fps), 0, time.time()
            if not args.no_preview:
                head = "calibrando" if proc.calibrating else ("ok" if proc.head_M0 is not None else "-")
                status = "OBJETIVO" if idx is not None else "SIN OBJETIVO"
                cv2.putText(frame, f"{fps:4.1f} FPS | {status} | cabeza: {head}", (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.imshow("mocap_producer", frame)
                k = cv2.waitKey(1) & 0xFF
                if k == ord("q"):
                    break
                if k == ord("r"):
                    tracker.release()
                    print("[OBJETIVO] liberado: se elegira de nuevo al cuerpo mas grande")
                if k == ord("c"):
                    proc.start_head_calibration()
                if k == ord("s") and last_state:
                    with open(args.sample_out, "w", encoding="utf-8") as f:
                        json.dump(last_state, f, indent=2)
                    print(f"[PRODUCTOR] guardado {args.sample_out}")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        pose.close()
        if ros:
            ros.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Productor de mocap (OpenCV + MediaPipe + UDP)")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--host", default=UDP_HOST)
    ap.add_argument("--port", type=int, default=UDP_PORT)
    ap.add_argument("--no-preview", action="store_true")
    ap.add_argument("--ros", action="store_true", help="publicar sensor_msgs/JointState con rclpy")
    ap.add_argument("--sample-out", default="teleop_joint_state_payload.json")
    ap.add_argument("--settings", action="store_true",
                    help="abre el panel del driver de la camara (brillo, exposicion automatica...)")
    ap.add_argument("--exposure", type=float, default=None,
                    help="fija exposicion manual (p. ej. -6); desactiva la exposicion automatica")
    ap.add_argument("--fps", type=int, default=0, help="pide N FPS a la camara (p. ej. 30)")
    ap.add_argument("--mjpg", action="store_true", help="pide formato MJPG (suele dar mas FPS)")
    ap.add_argument("--variant", choices=("lite", "full", "heavy"), default="full",
                    help="modelo de pose: lite (rapido) / full / heavy (preciso)")
    ap.add_argument("--model", default=None, help="ruta a un .task propio (si no, se descarga)")
    ap.add_argument("--max-poses", type=int, default=3,
                    help="maximo de personas detectadas a la vez (las no elegidas se ignoran)")
    run(ap.parse_args())
