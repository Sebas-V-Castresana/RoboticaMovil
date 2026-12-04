"""Evasion de obstaculos con la torreta (ESP32, 0x66) y la Teensy (0x65).
 
Marco de odometria: x adelante, y IZQUIERDA (mm), theta antihorario (rad).
Angulo de deteccion: 0 = frente, NEGATIVO = izquierda, POSITIVO = derecha.
"""
import math
import struct
from time import monotonic, sleep
 
from i2c_compat import SMBus, i2c_msg
 
from Navegation_Utils import Node, Robot
 
# --- I2C ---
I2C_BUS = 1
TEENSY_ADDR = 101      # 0x65
TURRET_ADDR = 0x66
LIN_SCALE = 1          # igual que en la Teensy
ANG_SCALE = 100        # igual que en la Teensy
LIMITE_MM_S = 450
SUMA_LW = 125
 
# --- Signos: verificar en el robot ---
SIGNO_VY = -1          # 1 si +vy mueve a la izquierda (mismo valor que en vision)
SIGNO_SERVO = 1        # 1 si al subir el angulo del servo la torreta gira a la derecha
 
# --- Evasion ---
UMBRAL_MM = 210        # distancia que activa la evasion
MIN_MM = 50            # lecturas menores se descartan (0 = fallo del ToF)
DESPLAZAMIENTO_MM = 300
MARGEN_CERCA_MM = 23  # cuanto mas cerca debe estar un punto para actualizar
TOL_NODO_MM = 30
IGNORAR_MM = 200       # ignora puntos junto al obstaculo ya esquivado (0 = no)
V_EVASION = 125        # mm/s
V_CRUCERO = 70         # mm/s hacia adelante sin nodo (0 = quieto)
SENSOR_X_MM = 10        # posicion de la torreta respecto al centro del robot
SENSOR_Y_MM = 0
DT = 0.1
 
# --- Pasillo ---
ANCHO_PASILLO_MM = 1500
ANCHO_ROBOT_MM = 250   # AJUSTAR: ancho real del robot
MARGEN_PARED_MM = 50   # holgura minima entre el robot y la pared
ZONA_PARED_MM = 100    # puntos a menos de esto de una pared se ignoran
PASO_MM = 250          # avance tras esquivar antes de volver al centro
V_REGRESO = 70         # mm/s lateral al volver al centro
LIMITE_Y_MM = (ANCHO_PASILLO_MM - ANCHO_ROBOT_MM) / 2 - MARGEN_PARED_MM
TIMEOUT_TORRETA_S = 1.0
MIN_TOF_MM = 100       # lecturas del ToF menores se ignoran
 
#correcccion escalado
 
K_IZQ = 30 / 18
K_TOF = 30 / 34
K_DER = 30 / 25

SERVO_MAX_DER = 111    # ignora el Sharp derecho con el servo por encima de esto
 
# correccion de giro en movimientos laterales/diagonales (pasos de 0.01 rad/s)
OMEGA_CORR = 0
 
def limit_velocity(vx, vy, omega):
    worst = abs(vx) + abs(vy) + SUMA_LW * abs(omega)
    k = min(1.0, LIMITE_MM_S / worst) if worst else 1.0
    return vx * k, vy * k, omega * k
 
 
def send_velocity(bus, vx, vy, omega):
    """Envia un comando. Devuelve True si hay ACK."""
    vx, vy, omega = limit_velocity(vx, vy, omega)
    frame = struct.pack(">hhh", int(round(vx * LIN_SCALE, 6)),
                        int(round(vy * LIN_SCALE, 6)),
                        int(round(omega * ANG_SCALE, 6)))
    bus.i2c_rdwr(i2c_msg.write(TEENSY_ADDR, frame))
    sleep(0.02)
    reply = i2c_msg.read(TEENSY_ADDR, 1)
    bus.i2c_rdwr(reply)
    return list(reply)[0] == 1
 
 
def read_turret(bus):
    """Devuelve (izq_cm, tof_cm, der_cm, servo_deg)."""
    msg = i2c_msg.read(TURRET_ADDR, 7)
    bus.i2c_rdwr(msg)
    return struct.unpack(">HHHB", bytes(list(msg)))
 
 
def punto_mas_cercano(paquete):
    """(distancia_mm, angulo_deg, sensor) de la lectura valida mas cercana."""
    izq, tof, der, servo = paquete
    if not 45 <= servo <= 135:      # paquete corrupto
        return None

    # escalado
    izq *= K_IZQ
    tof *= K_TOF
    der *= K_DER

    giro = SIGNO_SERVO * (servo - 90)
    lecturas = ((izq * 10, giro - 90, "Sharp izq"), (tof * 10, giro, "ToF"),
                (der * 10, giro + 90, "Sharp der"))
    cercanas = [p for p in lecturas
                if (MIN_TOF_MM if p[2] == "ToF" else MIN_MM) <= p[0] < UMBRAL_MM
                and not (p[2] == "Sharp der" and servo > SERVO_MAX_DER)]
    return min(cercanas) if cercanas else None
 
class Evasor:
    def __init__(self):
        self.nodo = None
        self.obstaculo = None      # (x, y) en el marco de odometria
        self.lado = None           # +1 = +y, -1 = -y
        self.esquivado = None      # ultimo obstaculo cuyo nodo se alcanzo
        self.origen = None         # (x, y, θ) del robot en el primer obstaculo
        self.paso_hasta = None     # avance a superar antes de volver al centro
 
    def _pasillo(self, x, y):
        """(avance, lateral) respecto al centro del pasillo; lateral + = izquierda."""
        x0, y0, th = self.origen
        dx, dy = x - x0, y - y0
        c, s = math.cos(th), math.sin(th)
        return c * dx + s * dy, -s * dx + c * dy
 
    def _elegir_lado(self, lat_obstaculo, lat_robot):
        """Alejarse del obstaculo; si esta justo al frente, ir hacia el centro."""
        dif = lat_obstaculo - lat_robot
        if abs(dif) > TOL_NODO_MM:
            return -1 if dif > 0 else 1
        if abs(lat_robot) > TOL_NODO_MM:
            return -1 if lat_robot > 0 else 1
        return -1                          # centrado: por defecto a la derecha
 
    def procesar(self, bot, punto):
        if punto is None:
            return
        dist, angulo, sensor = punto
        rumbo = math.radians(-angulo)      # positivo = izquierda
        px = SENSOR_X_MM + dist * math.cos(rumbo)
        py = SENSOR_Y_MM + dist * math.sin(rumbo)
        c, s = math.cos(bot.θ), math.sin(bot.θ)
        obstaculo = (bot.x + c * px - s * py, bot.y + s * px + c * py)
 
        if self.origen is None:            # primer obstaculo: robot en el centro
            self.origen = (bot.x, bot.y, bot.θ)
        lat_obstaculo = self._pasillo(*obstaculo)[1]
        if abs(lat_obstaculo) > ANCHO_PASILLO_MM / 2 - ZONA_PARED_MM:
            return                         # es la pared
 
        if (self.esquivado is not None
                and math.dist(obstaculo, self.esquivado) < IGNORAR_MM):
            return
 
        if self.nodo is None:
            lado = self._elegir_lado(lat_obstaculo, self._pasillo(bot.x, bot.y)[1])
        else:                              # solo actualizar si esta mas cerca
            actual = math.hypot(self.obstaculo[0] - bot.x, self.obstaculo[1] - bot.y)
            if math.hypot(px, py) >= actual - MARGEN_CERCA_MM:
                return
            lado = self.lado
 
        # si el nodo queda fuera del pasillo, esquivar por el otro lado
        for lado in (lado, -lado):
            ny = py + lado * DESPLAZAMIENTO_MM
            odom = {"x": bot.x + c * px - s * ny,
                    "y": bot.y + s * px + c * ny,
                    "θ": bot.θ}
            if abs(self._pasillo(odom["x"], odom["y"])[1]) <= LIMITE_Y_MM:
                break
        else:
            print("Sin espacio para esquivar")
            return
        self.lado = lado
        self.paso_hasta = None
        self.obstaculo = obstaculo
        self.nodo = Node(name="evasion", odom=odom, vel={})
        print(f"Disparo: {sensor} | {dist / 10:.0f} cm | {angulo} deg | "
              f"nodo x={odom['x']:.0f} y={odom['y']:.0f}")
 
    def velocidad(self, bot):
        """(vx, vy): medio lateral, diagonal a 45 grados, resto recto."""
        if self.nodo is None:
            return self._regresar(bot)
        dx = self.nodo.odom["x"] - bot.x
        dy = self.nodo.odom["y"] - bot.y
        c, s = math.cos(bot.θ), math.sin(bot.θ)
        ex, ey = c * dx + s * dy, -s * dx + c * dy
        # mitad del recorrido lateral, se fija al crear o actualizar el nodo
        mitad = self.nodo.vel.setdefault("mitad", abs(ey) / 2)
 
        # 1) primera mitad: solo lateral
        if abs(ey) - mitad > 2:
            v = min(V_EVASION, (abs(ey) - mitad) / DT)
            return 0, int(round(math.copysign(v, ey)))
 
        # 2) segunda mitad: diagonal a 45 grados
        if abs(ey) > 2 and abs(ex) > 2:
            v = min(V_EVASION * 0.707, abs(ey) / DT, abs(ex) / DT)
            return (int(round(math.copysign(v, ex))),
                    int(round(math.copysign(v, ey))))
 
        # 3) lo que falte: lateral (si quedo) y luego avance
        if abs(ey) >= TOL_NODO_MM:
            v = min(V_EVASION, abs(ey) / DT)
            return 0, int(round(math.copysign(v, ey)))
        if abs(ex) >= TOL_NODO_MM:
            v = min(V_EVASION, abs(ex) / DT)
            return int(round(math.copysign(v, ex))), 0
 
        print("Nodo de evasion alcanzado")
        self.nodo = None
        self.esquivado = self.obstaculo
        self.paso_hasta = self._pasillo(*self.obstaculo)[0] + PASO_MM
        return V_CRUCERO, 0
 
    def _regresar(self, bot):
        """Sin nodo: pasar el obstaculo y luego volver al centro avanzando."""
        if self.origen is None:
            return V_CRUCERO, 0
        avance, lateral = self._pasillo(bot.x, bot.y)
        if self.paso_hasta is not None:
            if avance < self.paso_hasta:
                return V_CRUCERO, 0
            self.paso_hasta = None
        if abs(lateral) < TOL_NODO_MM:
            return V_CRUCERO, 0
        v = min(V_REGRESO, abs(lateral) / DT)
        return V_CRUCERO, int(round(math.copysign(v, -lateral)))
 
 
def main():
    bot = Robot(0, 0, 0, 0, 0, 0)
    evasor = Evasor()
    anterior = None
    with SMBus(I2C_BUS) as bus:
        t_ant = t_torreta = monotonic()
        try:
            while True:
                t0 = monotonic()
                bot.update(t0 - t_ant)     # con la velocidad enviada antes
                t_ant = t0
                try:
                    paquete = read_turret(bus)
                    izq, tof, der, servo = paquete
                    print(f"servo={servo} izq={izq * K_IZQ:.1f} "
                          f"tof={tof * K_TOF:.1f} der={der * K_DER:.1f}")
                    t_torreta = t0
                    if paquete != anterior:    # un punto nuevo a la vez
                        anterior = paquete
                        evasor.procesar(bot, punto_mas_cercano(paquete))
                except OSError as exc:
                    print("Error I2C torreta:", exc)
 
                vx, vy = evasor.velocidad(bot)
                if t0 - t_torreta > TIMEOUT_TORRETA_S:   # sin torreta: parar
                    vx, vy = 0, 0
                try:
                    vy_env = SIGNO_VY * vy
                    omega = OMEGA_CORR * math.copysign(1, vy_env) if vy_env else 0
                    send_velocity(bus, vx, vy_env, omega)
                    bot.set_speed({"x": vx, "y": vy, "ω": 0})
                except OSError as exc:
                    print("Error I2C Teensy:", exc)
                    bot.set_speed({"x": 0, "y": 0, "ω": 0})
                sleep(max(0.0, DT - (monotonic() - t0)))
        except KeyboardInterrupt:
            pass
        finally:
            send_velocity(bus, 0, 0, 0)
 
 
if __name__ == "__main__":
    main()
