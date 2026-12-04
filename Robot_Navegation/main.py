#!/usr/bin/env python3
"""Programa maestro: odometria + evasion + conos. Ejecutar con F5, sin argumentos.

Archivos necesarios en la misma carpeta:
  Evasion.py, conos.py, vision_MT9005_C270_v10_optimizada.py, Navegation_Utils.py
No ejecutar esos scripts al mismo tiempo que este.

Marco de odometria (se reinicia en cada nodo): x adelante, y IZQUIERDA (mm),
theta antihorario (rad).
"""
import math
import signal
import struct
import time
from collections import deque
from dataclasses import dataclass
from control_robusto import clamp

from i2c_compat import SMBus

import Evasion as E
import vision_MT9005_C270_v10_optimizada as V
from conos import NavegadorConos
from Navegation_Utils import Robot
print("vision file:", V.__file__)


# ======================================================================
#  RUTA
# ======================================================================
@dataclass
class Nodo:
    nombre: str
    x: float          # recta: distancia a recorrer (mm)
    y: float          # solo informativo
    theta: float      # giro: angulo a girar (rad)
    vx: float         # recta: velocidad de crucero. giro: se envia tal cual
    vy: float         # giro: se envia tal cual a la TeensyA
    w: float          # distinto de 0 = giro
    puerta: bool = False   # la recta termina en una puerta de conos
    aruco: bool = False    # el nodo termina alineado y estacionado frente a un ArUco
    exposicion: int = None  # override por nodo
    perfil: str = ""       # "" = no cambiar; "fusion", "original" o "tolerante"

PI = math.pi

RUTA = [
    #    nombre        x     y      theta   vx    vy     w
    Nodo("recta3m",    3000,    0,      0,   70,    0,     0, puerta=True),
    Nodo("giroDer90",   808, -936, -1.134,  187,  -56, -0.17),
    Nodo("recta4m",    4000,    0,      0,   70,    0,     0, puerta=True),
    Nodo("recta1.8m",  1200,    0,      0,   70,    0,     0, puerta=True),
    Nodo("giroIzq90",   0,  0,  2.268,  0,   0,  0.25),
    Nodo("recta1m_a",  1000,    0,      0,   70,    0,     0, puerta=True),
    Nodo("recta30cm", 300, 0, 0, 70, 0, 0),
    Nodo("giroIzq45",   606,  581,  0.945,  150,   -45,  0.17, perfil="original"),
    Nodo("recta4m_b",  4000,    0,      0,   70,    0,     0, puerta=True),
    Nodo("giroDer75",   606, -581, -0.945,  150,  -45, -0.17),
    Nodo("recta3.5a",  3500,    0,      0,   70,    0,     0, puerta=True),
    Nodo("giroDer15",   200,  -83, -0.189,  187,  -56, -0.17),
    Nodo("recta3.5b",  2000,    0,      0,   70,    0,     0, puerta=False),
    Nodo("fin", 0, 0, 0, 0, 0, 0, aruco=True),
]

NODO_INICIAL = "recta3.5b"     # cambiar para probar a partir de otro nodo


# ======================================================================
#  PARAMETROS GENERALES
# ======================================================================
DT = 0.1                    # periodo del ciclo (s)
RETARDO_INICIO_S = 3.0      # cuenta regresiva despues de abrir la camara
TOL_RECTA_MM = 10
TOL_GIRO_RAD = 0.025

SIGNO_VY = -1               # 1 si +vy de la Teensy mueve a la izquierda

# --- Puertas ---
ESPERA_PAR_S = 3.0          # quieto al iniciar una recta con puerta
CONFIRMAR_CONOS = 1         # fotogramas seguidos con conos (despues de evadir)
TIMEOUT_CONOS_S = 60.0     # tiempo maximo con la vision al mando
TIMEOUT_CAMARA_S = 2.0
TIMEOUT_PROCESAMIENTO_S = 5.0
TIMEOUT_ARRANQUE_CAMARA_S = 15.0
# --- Exposicion manual (se aplica 10000*2**valor) ---
EXPOSICION_EXTERIOR = -8     # desde el inicio hasta antes del nodo con perfil
EXPOSICION_INTERIOR = -7     # desde el nodo con perfil (giroIzq45)
EXPOSICION_AJUSTE = 0        # se suma a ambas: +1 = mas luz, -1 = menos
# --- ArUco final ---
ARUCO_DIST_FINAL_MM = 190    # distancia final medida con el ToF
ARUCO_X_CAMARA_FIN_CM = 20   # a esta distancia la camara cede al ToF
ARUCO_V_FINAL = 40           # mm/s en el tramo final
ARUCO_ANG_TOF = 30           # grados: solo ToF dentro de +/- esto
ARUCO_AVANCE_MAX_MM = 1000    # maximo avance en el tramo final
ARUCO_BUSQUEDA_S = 10
ARUCO_TIMEOUT_S = 60
ARUCO_PERDIDA_S = 1.0
ARUCO_Y_MAX_CM = 100
ARUCO_GANANCIA_LAT = 0.5
ARUCO_USAR_YAW = False       # el yaw del ArUco es ruidoso: solo centrar

# --- Evasion: filtro y proteccion lateral ---
ANGULO_FRONTAL = 80         # +/- grados que activan evasion tras la 1a puerta
LARGO_ROBOT_MM = 380        # AJUSTAR: largo real del robot
HOLGURA_LADO_MM = 60        # espacio libre exigido para moverse de lado
HOLGURA_ATRAS_MM = 120      # cuanto debe quedar atras algo antes de regresar
HOLGURA_FRENTE_MM = 50      # espacio libre exigido al frente
HOLGURA_ESQUINA_MM = 40     # margen a los costados al avanzar
DIST_MEMORIA_MM = 400       # puntos de la torreta que se recuerdan
VIDA_MEMORIA_S = 30.0
MIN_PUNTOS_BLOQUEO = 3      # puntos necesarios para considerar algo ocupado
HOLGURA_LAT_FRENTE_MM = 10
AVANCE_EXTRA_MAX_MM = 600   # avance extra maximo esperando poder regresar
TIMEOUT_BLOQUEO_S = 15     # bloqueado y quieto mas de esto = detener

# --- Evasion (sustituye los valores de Evasion.py) ---
EVASION = dict(
    ANCHO_ROBOT_MM=230,     # AJUSTAR: ancho real del robot
    UMBRAL_MM=235,
    MIN_MM=50,
    MIN_TOF_MM=80,
    DESPLAZAMIENTO_MM=300,
    MARGEN_CERCA_MM=23,
    TOL_NODO_MM=30,
    PASO_MM=220,
    V_EVASION=120,
    V_REGRESO=145,
    SENSOR_X_MM=10,
    SENSOR_Y_MM=0,
    ANCHO_PASILLO_MM=1850,  # AJUSTAR al pasillo real
    MARGEN_PARED_MM=5,
    ZONA_PARED_MM=100,
    SIGNO_SERVO=-1,
    SERVO_MAX_DER=111,
    K_IZQ=30 / 18,
    K_TOF=30 / 34,
    K_DER=30 / 14,
    OMEGA_CORR=0.05,
    TIMEOUT_TORRETA_S=1.0,
)

# --- Vision (sustituye los valores del script de vision) ---
VISION = dict(
    # camara
    CAMARA=0,
    CAMARA_INVERTIDA=True,
    EXPOSICION_AUTOMATICA_INICIAL=False,
	EXPOSICION_MANUAL=-8,
	BRILLO_CAMARA=88,
	GANANCIA=10,

	HSV_ORIGINAL={"H min": 0, "H max": 22, "S min": 85,
              "S max": 255, "V min": 80, "V max": 255},
    PERFIL_INICIAL="original",
    SOLAR_ACTIVO=False,
    CLAHE_INICIAL=True,
    # deteccion de la pareja
    DIST_MAX_CONO_CM=300,
    SEPARACION_MIN_CM=30.0,
    SEPARACION_MAX_CM=85.0,
    FRAMES_ESTABLES=1,
    TIEMPO_ESTABLE_S=0.25,
    TIEMPO_PERDIDA_S=0.9,
    # alineacion y acercamiento
    KP_LAT=0.20,
    KP_W=0.25,
    KP_AV=3.00,
    V_MAX=100,
    W_MAX=0.4,
    TOL_E_CM=3.0,
    TOL_GIRO_DEG=1.5,
    LIM_RUMBO_DEG=20,
    CAM_OFFSET_X_CM=15.0,
    DIST_FINAL_CM=10,
    BANDA_AVANCE_CM=100,
    SIGNO_W=1,
    # un solo cono lejos
    DIST_CONO_SOLO_CM=100,
    TOL_CONO_DEG=5,
    KP_CONO=0.25,
    W_CONO_MIN=0.12,
    W_CONO_MAX=0.2,
    FRAMES_CONO_SOLO=4,
    # un solo cono cerca, centrado naranja y avance ciego
    DIST_CONO_CERCA_CM=100,
    W_BUSQUEDA=0.25,
    GIRO_MAX_S=12,
    FRAMES_CERCA=3,
    ANCHO_PUERTA_CM=50,
    DIST_ENTRADA_CM=120,
    DISPARO_CM=65,
    AREA_MIN_NARANJA=400,
    SEP_MIN_PX=200,
    V_NARANJA=60,
    V_CIEGO=80,
    AVANCE_CIEGO_CM=65,
    # Teensy
    LIN_SCALE=1,
    ANG_SCALE=100,
)


# ======================================================================
#  LOGICA
# ======================================================================
class Fallo(Exception):
    """Cualquier condicion que detiene la mision."""


def configurar():
    """Aplica los parametros de este archivo a los modulos."""
    for modulo, valores in ((E, EVASION), (V, VISION)):
        for nombre, valor in valores.items():
            if not hasattr(modulo, nombre):
                raise Fallo(f"Parametro desconocido: {modulo.__name__}.{nombre}")
            setattr(modulo, nombre, valor)
    E.SIGNO_VY = V.SIGNO_VY = SIGNO_VY
    E.DT = DT
    E.LIMITE_Y_MM = (E.ANCHO_PASILLO_MM - E.ANCHO_ROBOT_MM) / 2 - E.MARGEN_PARED_MM
    V.EXPOSICION_MANUAL = EXPOSICION_EXTERIOR + EXPOSICION_AJUSTE


class Maestro:
    # Fases de evasion dentro de una recta
    LIBRE = "LIBRE"          # sin obstaculo todavia
    ESQUIVAR = "ESQUIVAR"    # hacia el nodo lateral
    PASAR = "PASAR"          # avanzar junto al obstaculo
    REGRESAR = "REGRESAR"    # volver de lado a la linea del nodo
    HECHO = "HECHO"          # evasion completa, ya no se usa en esta recta

    def __init__(self, bus, inicio=None):
        self.bus = bus
        self.pose = Robot(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.t_odom = time.monotonic()
        self.conos = None
        self.n_camara = None
        self.t_camara = time.monotonic()
        self.puertas_superadas = 0
        self.terminado = False
        nombres = [n.nombre for n in RUTA]
        if NODO_INICIAL not in nombres:
            raise Fallo(f"NODO_INICIAL desconocido: {NODO_INICIAL}")
        self.i = nombres.index(inicio or NODO_INICIAL)
        self.puertas_superadas = sum(n.puerta for n in RUTA[:self.i])
        # Toda orden a la Teensy (incluidas las de la vision) pasa por _enviar
        self._enviar_original = V.send_velocity
        V.send_velocity = self._enviar

    # ---------------------------------------------------------- Teensy
    def _integrar(self):
        ahora = time.monotonic()
        self.pose.update(ahora - self.t_odom)
        self.t_odom = ahora

    def _enviar(self, bus, vx, vy, w):
        """Velocidades en ejes de la Teensy. Un NACK o error I2C detiene todo."""
        self._integrar()
        try:
            ack = self._enviar_original(bus, vx, vy, w)
        except OSError as exc:
            raise Fallo(f"Error I2C con la Teensy: {exc}") from exc
        if not ack:
            raise Fallo("La Teensy respondio NACK")
        # Odometria con lo realmente enviado (limitado y truncado)
        ex, ey, ew = struct.unpack(">hhh", V.pack_velocity(*V.limit_velocity(vx, vy, w)))
        self.pose.set_speed({"x": ex / V.LIN_SCALE,
                             "y": ey / V.LIN_SCALE * SIGNO_VY,
                             "ω": ew / V.ANG_SCALE * V.SIGNO_W})
        return True

    def mover(self, vx, vy=0.0, w=0.0):
        """vy en ejes de odometria (+ izquierda)."""
        self._enviar(self.bus, vx, SIGNO_VY * vy, w)

    def parar(self):
        self._enviar(self.bus, 0, 0, 0)

    def detener_seguro(self):
        for _ in range(5):
            try:
                if self._enviar_original(self.bus, 0, 0, 0):
                    return True
            except OSError:
                pass
            time.sleep(0.05)
        print("ATENCION: no se pudo confirmar la parada. Usar el boton de la Teensy.")
        return False

    def restaurar(self):
        V.send_velocity = self._enviar_original

    # ---------------------------------------------------------- Nodos
    @property
    def nodo(self):
        return RUTA[self.i]

    def iniciar_nodo(self):
        n = self.nodo
        self.pose.changeX(0.0)
        self.pose.changeY(0.0)
        self.pose.changeZ(0.0)
        self.pose.set_speed({"x":0.,"y":0.,"ω":0.})
        self.t_odom = time.monotonic()
        if n.perfil:
            V.PERFIL_INICIAL = n.perfil
            V.EXPOSICION_AUTOMATICA_INICIAL = False
            V.EXPOSICION_MANUAL = EXPOSICION_INTERIOR + EXPOSICION_AJUSTE
        interior = any(k.perfil for k in RUTA[:self.i+1])
        exp = next((k.exposicion for k in reversed(RUTA[:self.i+1]) if k.exposicion is not None), (EXPOSICION_INTERIOR if interior else EXPOSICION_EXTERIOR)+EXPOSICION_AJUSTE)
        perfil = next((k.perfil for k in reversed(RUTA[:self.i+1]) if k.perfil), VISION["PERFIL_INICIAL"])
        self.conos.set_exposure(exp,perfil)
        self.conos.reiniciar()          # olvidar lo visto antes
        ahora = time.monotonic()
        self.estado = "RECTA" if n.w == 0 else "GIRO"
        self.conos.aruco = n.aruco
        self.conos.analizar = n.puerta or n.aruco
        self.t_camara = ahora
        self.paquete_anterior = None
        self.t_torreta = ahora
        self.memoria = deque(maxlen=400)
        self.ultimas_lecturas = []
        if n.aruco:
            self.estado = "ARUCO"
            self.t_aruco = ahora
            self.t_visto = ahora
            self.x_visto = None
            self.fase_aruco = "CAMARA"
            self.tof_bajos = 0
            self.paquete_anterior = None
            self.t_torreta = ahora
        if n.w == 0 and n.vx == 0 and n.vy == 0 and not n.aruco:
            self.parar()
            self.terminado = True
            print(f"== Nodo final '{n.nombre}': mision terminada ==")
            return
        if self.estado == "RECTA":
            E.V_CRUCERO = n.vx
            self.ev = E.Evasor()
            self.ev.origen = (0.0, 0.0, 0.0)    # la linea de regreso es la del nodo
            self.fase = self.LIBRE
            self.memoria = deque(maxlen=400)    # (t, x, y)
            self.paquete_anterior = None
            self.t_torreta = ahora
            self.t_inicio = ahora
            self.bloqueado_desde = None
            self.esperando_par = n.puerta
            self.meta_paso = 0.0
        self.frames_nuevos = 0
        self.frames_conos = 0
        self.hay_par = False
        print(f"== Nodo '{n.nombre}' ({self.estado}{', con puerta' if n.puerta else ''}) ==")
    def avanzar(self, motivo):
        self.parar()
        time.sleep(0.15)
        print(f"Nodo '{self.nodo.nombre}' completado: {motivo}")
        if self.nodo.puerta:
            self.puertas_superadas += 1
        self.i += 1
        if self.i >= len(RUTA):
            self.terminado = True
            return
        self.iniciar_nodo()

    # ---------------------------------------------------------- Camara
    def observar(self):
        """Revisa el ultimo resultado de la camara sin consumirlo."""
        ahora = time.monotonic()
        r = self.conos.ultimo
        if r is not None and r[0] != self.n_camara:
            self.n_camara = r[0]
            _, gen, _, datos, puerta, captura = r
            if gen == self.conos.gen and ahora-captura <= .55:
                self.t_camara = ahora
                self.frames_nuevos += 1
                self.frames_conos = self.frames_conos + 1 if datos["n_conos"] > 0 else 0
                self.hay_par = puerta is not None
        if r is None or r[1]!=self.conos.gen or ahora-r[5]>.55:
            self.hay_par=False; self.frames_conos=0
        if self.conos.error:
            raise Fallo(self.conos.error)
        raw = getattr(self.conos, "raw", None)
        if self.conos.analizar:
            if (raw is None and ahora - self.t_camara > TIMEOUT_CAMARA_S) or (raw is not None and ahora - raw[2] > TIMEOUT_CAMARA_S):
                raise Fallo("La camara dejo de entregar imagenes (captura USB)")
            if ahora - self.t_camara > TIMEOUT_PROCESAMIENTO_S:
                raise Fallo("Procesamiento visual atrasado: no hay resultados frescos")
        return bool(r is not None and r[1] == self.conos.gen and ahora-r[5] <= .55)

    def tomar_vision(self, motivo):
        self.parar()
        self.conos.iniciar()
        r = self.conos.ultimo
        if r is not None and r[1] == self.conos.gen and r[4] is not None and time.monotonic()-r[5] <= .55:
            self.conos.maniobra.recordar_puerta(r[4], r[5])
        self.estado = "CONOS"
        self.t_conos = time.monotonic()
        print(f"-> Vision al mando: {motivo}")

    def paso_conos(self):
        if self.conos.paso(self.bus):       # incluye el avance ciego
            self.t_camara = time.monotonic()
            self.avanzar("puerta cruzada")
            return
        if self.conos.maniobra.modo == "FIN":
            raise Fallo("La vision no encontro la puerta")
        if self.conos.blind_until is None and time.monotonic() - self.t_conos > TIMEOUT_CONOS_S:
            raise Fallo("Tiempo maximo de aproximacion a los conos superado")

    # ---------------------------------------------------------- Torreta
    def leer_torreta(self):
        """Devuelve las lecturas nuevas [(dist_mm, angulo, sensor)],
        [] si no hay nada nuevo, None si fallo la comunicacion."""
        ahora = time.monotonic()
        try:
            paquete = E.read_turret(self.bus)
        except OSError as exc:
            print("Error I2C torreta:", exc)
            paquete = None
        valido = paquete is not None and 45 <= paquete[3] <= 135
        if valido and paquete != self.paquete_anterior:
            self.t_torreta = ahora
        if ahora - self.t_torreta > E.TIMEOUT_TORRETA_S:
            raise Fallo("Torreta sin comunicacion")
        if paquete is None or not valido:
            return None
        if paquete == self.paquete_anterior:
            return []                       # corrupto o repetido: se omite
        self.paquete_anterior = paquete

        izq, tof, der, servo = paquete
        giro = E.SIGNO_SERVO * (servo - 90)
        crudas = ((izq * E.K_IZQ * 10, giro - 90, "Sharp izq"),
                  (tof * E.K_TOF * 10, giro, "ToF"),
                  (der * E.K_DER * 10, giro + 90, "Sharp der"))
        lecturas = [p for p in crudas
                    if p[0] >= (E.MIN_TOF_MM if p[2] == "ToF" else E.MIN_MM)
                    and not (p[2] == "Sharp der" and servo > E.SERVO_MAX_DER)]
        self.ultimas_lecturas = lecturas
        self.recordar(lecturas)
        return lecturas

    def recordar(self, lecturas):
        c, s = math.cos(self.pose.θ), math.sin(self.pose.θ)
        for dist, angulo, _ in lecturas:
            if dist >= DIST_MEMORIA_MM:
                continue
            rumbo = math.radians(-angulo)
            px = E.SENSOR_X_MM + dist * math.cos(rumbo)
            py = E.SENSOR_Y_MM + dist * math.sin(rumbo)
            x = self.pose.x + c * px - s * py
            y = self.pose.y + s * px + c * py
            if abs(y) <= E.ANCHO_PASILLO_MM / 2 - E.ZONA_PARED_MM:   # no es pared
                self.memoria.append((time.monotonic(), x, y))

    def disparo(self, lecturas):
        """Punto mas cercano que activa la evasion."""
        frontal = self.puertas_superadas > 0
        cercanas = [p for p in lecturas if p[0] < E.UMBRAL_MM
                    and (not frontal or abs(p[1]) <= ANGULO_FRONTAL)]
        return min(cercanas) if cercanas else None

    def _relativos(self):
        """Puntos recordados en el marco del robot (adelante, izquierda)."""
        limite = time.monotonic() - VIDA_MEMORIA_S
        c, s = math.cos(self.pose.θ), math.sin(self.pose.θ)
        for t, x, y in self.memoria:
            if t >= limite:
                dx, dy = x - self.pose.x, y - self.pose.y
                yield c * dx + s * dy, -s * dx + c * dy

    def lado_ocupado(self, lado):
        """Hay algo al costado? lado: +1 izquierda, -1 derecha."""
        l2, a2 = LARGO_ROBOT_MM / 2, E.ANCHO_ROBOT_MM / 2
        n = sum(-(l2 + HOLGURA_ATRAS_MM) <= dx <= l2 + HOLGURA_LAT_FRENTE_MM
                and 0.6 * a2 <= lado * dy <= a2 + HOLGURA_LADO_MM
                for dx, dy in self._relativos())
        return n >= MIN_PUNTOS_BLOQUEO

    def puntos_frente(self):
        """Puntos que impiden avanzar (lista vacia = frente libre)."""
        l2, a2 = LARGO_ROBOT_MM / 2, E.ANCHO_ROBOT_MM / 2
        p = [(dx, dy) for dx, dy in self._relativos()
             if 0.6 * l2 <= dx <= l2 + HOLGURA_FRENTE_MM
             and abs(dy) <= a2 + HOLGURA_ESQUINA_MM]
        return p if len(p) >= MIN_PUNTOS_BLOQUEO else []

    # ---------------------------------------------------------- Recta
    def paso_recta(self):
        n = self.nodo
        lecturas = self.leer_torreta()

        if lecturas is None:
            self.parar()
            return
        if self.esperando_par:              # inicio de una recta con puerta
            if self.hay_par and self.disparo(lecturas) is None and not self.puntos_frente():
                self.tomar_vision("pareja visible, camino despejado")
                return
            if (time.monotonic() - self.t_inicio < ESPERA_PAR_S
                    or self.frames_nuevos <= V.FRAMES_ESTABLES):
                self.parar()
                return
            self.esperando_par = False
            self.bloqueado_desde = None

        if lecturas is None:                # fallo momentaneo de la torreta
            self.parar()
            return

        if self.fase in (self.LIBRE, self.ESQUIVAR):
            punto = self.disparo(lecturas)
            if punto is not None:
                self.ev.procesar(self.pose, punto)
                if self.fase == self.LIBRE and self.ev.nodo is not None:
                    self.cambiar_fase(self.ESQUIVAR)

        if self.fase == self.PASAR and self.pose.x >= self.meta_paso:
            self.cambiar_fase(self.REGRESAR)
        if self.fase == self.REGRESAR and abs(self.pose.y) < E.TOL_NODO_MM:
            self.cambiar_fase(self.HECHO)

        if n.puerta:
            if self.fase == self.LIBRE and self.hay_par and not self.puntos_frente():
                self.tomar_vision("pareja visible, camino despejado")
                return
            if (self.fase == self.REGRESAR and self.hay_par
                    and not self.lado_ocupado(-1 if self.pose.y > 0 else 1)):
                self.tomar_vision("obstaculo superado y pareja visible")
                return
            if self.fase == self.HECHO and self.frames_conos >= CONFIRMAR_CONOS:
                self.tomar_vision("evasion completa y conos a la vista")
                return

        if self.fase in (self.LIBRE, self.HECHO) and self.pose.x >= n.x - TOL_RECTA_MM:
            if n.puerta:
                raise Fallo("Fin de distancia nominal sin cruce de puerta confirmado")
            self.avanzar("distancia por odometria")
            return

        self.conducir_recta()

    def cambiar_fase(self, fase):
        self.fase = fase
        self.bloqueado_desde = None
        print(f"   evasion: {fase} (x={self.pose.x:.0f}, y={self.pose.y:.0f})")

    def esquivar_punto(self, relativo):
        """Inicia la evasion a partir de un punto en el marco del robot."""
        dx, dy = relativo[0] - E.SENSOR_X_MM, relativo[1] - E.SENSOR_Y_MM
        self.ev.procesar(self.pose, (math.hypot(dx, dy),
                                     round(-math.degrees(math.atan2(dy, dx))),
                                     "memoria"))
        if self.ev.nodo is not None:
            self.cambiar_fase(self.ESQUIVAR)

    def conducir_recta(self):
        n = self.nodo
        lado = None                         # lado hacia el que se esquivo
        if self.fase == self.ESQUIVAR:
            lado = self.ev.lado
            vx, vy = self.ev.velocidad(self.pose)
            if self.ev.nodo is None:        # nodo lateral alcanzado
                self.meta_paso = self.ev.paso_hasta
                self.cambiar_fase(self.PASAR)
                vx, vy = n.vx, 0
        elif self.fase == self.PASAR:
            lado = self.ev.lado
            vx, vy = n.vx, 0
        elif self.fase == self.REGRESAR:
            vy = clamp(-0.65*self.pose.y,-min(E.V_REGRESO,50),min(E.V_REGRESO,50))
            vx = abs(vy)                              
            if self.lado_ocupado(1 if vy > 0 else -1):
                vx, vy = n.vx, 0                       
                lado = self.ev.lado         # permite abrirse si roza al avanzar
                if self.pose.x - self.meta_paso > AVANCE_EXTRA_MAX_MM:
                    raise Fallo("No hay espacio para regresar a la linea")
        else:                               # LIBRE o HECHO
            vx, vy = n.vx, clamp(-0.5*self.pose.y,-35,35)
            if abs(self.pose.y)<15: vy=0

        quiere_moverse = bool(vx or vy)

        # Proteccion para no rozar obstaculos
        lateral_bloqueado = bool(vy) and self.lado_ocupado(1 if vy > 0 else -1)
        if lateral_bloqueado:
            vy = 0
        frente = self.puntos_frente()
        if vx > 0 and frente:
            vx = 0
            if self.fase == self.LIBRE:
                # algo en la esquina que el umbral no activo: esquivarlo
                self.esquivar_punto(min(frente, key=lambda p: math.hypot(*p)))
            # abrirse mas hacia el lado de la evasion
            elif (not vy and lado is not None and not self.lado_ocupado(lado)
                    and lado * self.pose.y < E.LIMITE_Y_MM):
                vy = lado * E.V_REGRESO
                if self.ev.nodo is not None:
                    self.ev.nodo.odom["y"] += vy * DT
        # demasiado cerca para moverse de lado: retroceder un poco
        if self.fase == self.ESQUIVAR and lateral_bloqueado and frente:
            vx = 0  # no retroceder a ciegas

        if quiere_moverse and not (vx or vy):
            self.bloqueado_desde = self.bloqueado_desde or time.monotonic()
            if time.monotonic() - self.bloqueado_desde > TIMEOUT_BLOQUEO_S:
                raise Fallo("Robot bloqueado por un obstaculo")
        else:
            self.bloqueado_desde = None

        w = 0.0
        if vy and self.fase != self.LIBRE and E.OMEGA_CORR:
            w = E.OMEGA_CORR * math.copysign(1, SIGNO_VY * vy)
        self.mover(vx, vy, w)

    # ---------------------------------------------------------- Giro
    def paso_giro(self):
        n = self.nodo
        self._integrar()
        sentido = math.copysign(1, n.w)
        falta = (n.theta - self.pose.θ) * sentido
        if falta <= TOL_GIRO_RAD:
            self.avanzar(f"giro de {math.degrees(self.pose.θ):.0f} grados")
            return
        k = min(1.0, falta / (abs(n.w) * max(DT,0.15)))    # recortar el ultimo paso
        self._enviar(self.bus, n.vx * k, n.vy * k, n.w * k)

    def paso_aruco(self):
        self._integrar()
        if time.monotonic() - self.t_aruco > ARUCO_TIMEOUT_S:
            raise Fallo("Tiempo maximo del ArUco superado")
        lecturas = self.leer_torreta()
        if lecturas is None:
            self.parar()
            return
        for dist, ang, sensor in lecturas:       # ToF proyectado hacia el frente
            if sensor == "ToF" and abs(ang) <= ARUCO_ANG_TOF:
                frente = dist * math.cos(math.radians(ang))
                self.tof_bajos = self.tof_bajos + 1 if frente <= ARUCO_DIST_FINAL_MM else 0
        if self.tof_bajos >= 2 and self.fase_aruco == "FINAL":
            self.parar()
            self.terminado = True
            print(f"== ArUco: estacionado a ~{ARUCO_DIST_FINAL_MM / 10:.0f} cm ==")
            return
        if self.fase_aruco == "CAMARA":
            ahora = time.monotonic()
            pose = self.conos.pose_aruco()

            if pose is not None:
                self.t_visto, self.x_visto = ahora, pose["x_cm"]
            perdido = (pose is None and self.x_visto is not None
                       and self.x_visto < ARUCO_X_CAMARA_FIN_CM + 25
                       and ahora - self.t_visto > ARUCO_PERDIDA_S)
            if pose is None:
                if ahora - self.t_visto > ARUCO_BUSQUEDA_S:
                    raise Fallo("No se ve el ArUco")
                self.parar()
                return
            if pose is not None and pose["x_cm"] > ARUCO_X_CAMARA_FIN_CM:
                f = dict(pose)
                if not ARUCO_USAR_YAW or f["yaw_deg"] is None:
                    f["yaw_deg"] = 0.0
                vx, vy, w = V.calcular_velocidad(f)
                if abs(f["y_cm"]) > min(ARUCO_Y_MAX_CM,10):
                    vx = 0.0
                self._enviar(self.bus, vx, vy * ARUCO_GANANCIA_LAT, w)
                return
            if abs(pose["y_cm"]) > 3:
                self._enviar(self.bus,0,V.calcular_velocidad(dict(pose,yaw_deg=0.0))[1],0)
                return
            self.fase_aruco = "FINAL"
            self.tof_bajos=0
            self.x0, self.y0 = self.pose.x, self.pose.y
            print("   ArUco: tramo final con ToF")
        if math.hypot(self.pose.x - self.x0, self.pose.y - self.y0) > ARUCO_AVANCE_MAX_MM:
            raise Fallo("El ToF no detecto la pared en el tramo final")
        self._enviar(self.bus, 0 if self.tof_bajos else ARUCO_V_FINAL, 0, 0)


    # ---------------------------------------------------------- Ciclo
    def esperar_camara(self):
        inicio = time.monotonic()
        while self.conos.ultimo is None:
            if time.monotonic() - inicio > TIMEOUT_ARRANQUE_CAMARA_S:
                raise Fallo("La camara no entrego ninguna imagen")
            time.sleep(0.1)
        for s in range(int(RETARDO_INICIO_S), 0, -1):
            print(f"Inicio en {s}...")
            time.sleep(1)
        self.t_camara = time.monotonic()

    def ciclo(self):
        self._integrar()
        # The committed blind crossing is independent of subsequent frames.
        # STOP and I2C errors remain handled by the worker and _enviar.
        if self.estado == "CONOS" and self.conos.blind_until is not None:
            self.paso_conos()
            return
        if self.conos.analizar:
            fresco = self.observar()
            if not fresco:
                # Finish ONLY an already authorized bounded lateral pulse.
                # observar() still raises on real capture/processing faults.
                if (self.estado == "CONOS" and getattr(self.conos,"lat_active",False)
                        and self.conos.maniobra_gen == self.conos.gen):
                    self.paso_conos()
                    return
                self.parar()
                if self.estado == "CONOS":
                    estaba_moviendo = any(self.conos.vel)
                    self.conos.vel = (0., 0., 0.)
                    self.conos.until = 0.
                    if estaba_moviendo:
                        self.conos.next_frame_after = max(self.conos.next_frame_after, time.monotonic() + .12)
                return
        if self.estado == "CONOS":
            self.paso_conos()
        elif self.estado == "RECTA":
            self.paso_recta()
        elif self.estado == "ARUCO":
            self.paso_aruco()        
        else:
            self.paso_giro()


def _interrumpir(*_):
    raise KeyboardInterrupt


def main():
    from interfaz import launch
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('--sim','--no-run',action='store_true',help='sin hardware')
    p.add_argument('--run',action='store_true',help='compatibilidad; modo real por defecto')
    p.add_argument('--camara',type=int,default=0)
    args=p.parse_args()
    configurar(); V.CAMARA=args.camara
    launch(args.sim)

if __name__ == "__main__":
    # Avoid importing a second copy with separate globals from interfaz.
    import sys
    sys.modules['main']=sys.modules[__name__]
    main()
