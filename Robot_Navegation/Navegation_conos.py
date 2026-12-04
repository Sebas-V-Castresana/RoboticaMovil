import math
import struct
from time import monotonic, sleep
import vision_MT9005_C270_v10_optimizada as V
from conos import NavegadorConos

from numpy import pi
from smbus2 import SMBus, i2c_msg

from Navegation_Utils import Map, Node, Robot

TEENSY_ADDR = 101  # 0x65
I2C_BUS = 1  # GPIO2 = SDA, GPIO3 = SCL

R, W, L = 30, 50, 75
MAX_REF = 5  # firmware limit on (wheel rad/s) / 3
LIN_SCALE = 1  # must match the Teensy
ANG_SCALE = 100  # must match the Teensy


proximity = 20
rad_prox = 0.025



# Definición de los nodos del mapa
def create_node(name: str, odom: dict, vel: dict, prev: Node):
    node = Node(name=name, odom=odom, left=prev, vel=vel)
    prev.update("right", node)
    return node


def limit_velocity(vx, vy, omega):
    """Scale all three down together if any wheel would saturate."""
    if not all(math.isfinite(v) for v in (vx, vy, omega)):
        raise ValueError("values must be finite numbers")
    worst = abs(vx) + abs(vy) + (L + W) * abs(omega)  # fastest wheel * R
    limit = MAX_REF * 3 * R  # 450
    k = min(1.0, limit / worst) if worst else 1.0
    return vx * k, vy * k, omega * k


def pack_velocity(vx, vy, omega):
    # int() truncates toward zero, so the speed limit is never exceeded
    return struct.pack(
        ">hhh",
        int(round(vx * LIN_SCALE, 6)),
        int(round(vy * LIN_SCALE, 6)),
        int(round(omega * ANG_SCALE, 6)),
    )


def node_reached(bot, node, pos_tol=proximity, ang_tol=rad_prox):
    """True only if both position and orientation match the node's target."""
    target = node.odom
    dist = math.hypot(target["x"] - bot.x, target["y"] - bot.y)
    # Shortest angle difference, wrapped to [-pi, pi]
    ang_error = math.remainder(target["θ"] - bot.θ, math.tau)
    return dist < pos_tol and abs(ang_error) < ang_tol

def send_velocity(bus, vx, vy, omega):
    """Send one command. Returns (values_sent, ack)."""

    frame = pack_velocity(*limit_velocity(vx, vy, omega))
    # Raw write: exactly 6 bytes, no register/command byte
    bus.i2c_rdwr(i2c_msg.write(TEENSY_ADDR, frame))

    sleep(0.02)  # give loop() time to update SendData

    reply = i2c_msg.read(TEENSY_ADDR, 1)
    bus.i2c_rdwr(reply)
    x, y, w = struct.unpack(">hhh", frame)
    sent = (x / LIN_SCALE, y / LIN_SCALE, w / ANG_SCALE)
    return sent, list(reply)[0] == 1


def command(bus, text):
    """Parse 'vx vy omega' (spaces or commas) or 'stop', then send it."""
    try:
        if text.strip().lower() in ("stop", "s"):
            values = [0.0, 0.0, 0.0]
        else:
            values = [float(a) for a in text.replace(",", " ").split()]
        if len(values) != 3:
            raise ValueError("expected 3 numbers: vx vy omega")
        (vx, vy, omega), ack = send_velocity(bus, *values)
    except ValueError as e:
        print(f"Invalid command: {e}")
    except OSError as e:
        print(f"I2C error: {e}")
    
    #else:
        
        #print(f"Sent vx={vx} vy={vy} omega={omega} -> " f"{'ACK' if ack else 'NACK'}")


start = Node(
    name="start", odom={"x": 1200, "y": 0, "θ": 0}, 
    vel={"x": 200, "y": 0, "ω": 0}
)
doblezSala = create_node(
    name="doblezSala",
    odom={"x": 448, "y": 430, "θ": pi / 2},
    vel={"x": 177, "y": -6, "ω": 0.4},
    prev=start,
)
doblezCocina = create_node(
    name="doblezCocina",
    odom={"x": 174, "y": 185, "θ": pi / 2},
    vel={"x": 177, "y": -6, "ω": 0.8},
    prev=doblezSala,
)
lab_entrance = create_node(
    name="lab entrance",
    odom={"x": 1250, "y": 0, "θ": 0},
    vel={"x": 200, "y": 0, "ω": 0.0},
    prev=doblezCocina,
)
lab2 = create_node(
    name="lab 2", 
    odom={"x": 1250, "y": 0, "θ": 0},
    vel={"x": 0, "y": 0, "ω": 0.0},
    prev=lab_entrance,
)
lab3 = create_node(name="lab 3", odom={}, vel={}, prev=lab2)

# Inicializando mapa
map = Map(start)

print(map.current)

# Inicializando robot
bot = Robot(0, 0, 0, 0, 0, 0)
bot.set_speed(map.current.vel)


def siguiente_nodo():
    nxt = map.current.right
    if nxt is None or not nxt.odom or not nxt.vel:
        return False
    map.forward()
    bot.set_speed(map.current.vel)
    print(f"Now heading to: {map.current}")
    return True


dt = 0.1
estado = "ODOM"
conos = NavegadorConos()

try:
    with SMBus(I2C_BUS) as bus:
        t_ant = monotonic()
        try:
            while True:
                t0 = monotonic()
                try:
                    if estado == "ODOM":
                        bot.update(t0 - t_ant)
                        t_ant = t0
                        if conos.hay_conos():
                            estado = "CONOS"
                            conos.iniciar()
                            print("-> CONOS")
                        elif node_reached(bot, map.current):
                            if not siguiente_nodo():
                                break
                    if estado == "ODOM":
                        V.send_velocity(bus, bot.vx, bot.vy, bot.ω)
                    elif conos.paso(bus):
                        # The current node counts as reached: correct the pose
                        target = map.current.odom
                        bot.changeX(0)
                        bot.changeY(0)
                        bot.changeZ(0)
                        if not siguiente_nodo():
                            break
                        conos.reiniciar()
                        estado = "ODOM"
                        t_ant = monotonic()
                        print("-> ODOM")
                except OSError as exc:
                    print("I2C error:", exc)
                sleep(max(0.0, dt - (monotonic() - t0)))
        finally:
            V.send_velocity(bus, 0, 0, 0)
finally:
    conos.cerrar()
