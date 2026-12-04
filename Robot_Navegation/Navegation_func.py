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
rad_prox = 0.03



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
    name="start", odom={"x": 0, "y": 0, "θ": 0}, 
    vel={"x": 70, "y": 0, "ω": 0}
)
doblezSala = create_node(
    name="doblezSala",    
    odom={"x": 420, "y": -465, "θ": -1.07},
    vel={"x": 100, "y": -30, "ω": -0.17},
    prev=start,
)
doblezCocina0 = create_node(
    name="doblezCocina",
    odom={"x": 900, "y": 0, "θ": 0},
    vel={"x": 70, "y": 0, "ω": 0},
    prev=doblezSala,
)
doblezCocina = create_node(
    name="doblezCocina",
    odom={"x": 419, "y": -461, "θ": -pi / 2},
    vel={"x": 177, "y": -6, "ω": -0.4},
    prev=doblezCocina0,
)
lab_entrance = create_node(
    name="lab entrance",
    odom={"x": 500, "y": 0, "θ": 0},
    vel={"x": 70, "y": 0, "ω": 0.0},
    prev=doblezCocina,
)
lab2 = create_node(
    name="lab 2",     
    odom={"x": 310, "y": -151, "θ": -pi / 4},
    vel={"x": 177, "y": -6, "ω": -0.4},
    prev=lab_entrance,
)
lab_mid= create_node(
    name="lab mid",
    odom={"x": 900, "y": 0, "θ": 0},
    vel={"x": 70, "y": 0, "ω": 0.0},
    prev=lab2,
)
lab3 = create_node(
    name="lab 3",         
    odom={"x": 319, "y": 130, "θ": pi / 4},
    vel={"x": 177, "y": -6, "ω": 0.4},
    prev=lab_mid,
)
fin= create_node(
    name="fin",
    odom={"x": 0, "y": 0, "θ": 0},
    vel={"x": 0, "y": 0, "ω": 0.0},
    prev=lab3
)




"""NODOS OFICIALES
start = Node(
    name="start", odom={"x": 1000, "y": 0, "θ": 0}, 
    vel={"x": 240, "y": 0, "ω": 0}
)
turn1 = create_node(
    name="hallway",
    odom={"x": 1430, "y": -430, "θ": -pi / 2},
    vel={"x": 177, "y": 6, "ω": -0.4},
    prev=start,
)
hallway = create_node(
    name="hallway",
    odom={"x": 1430, "y": -2000, "θ": -pi / 2},
    vel={"x": 240, "y": 0, "ω": 0},
    prev=turn1,
)
lab_entrance = create_node(
    name="lab entrance",
    odom={"x": 4430, "y": -6730, "θ": pi / 2},
    vel={"x": 0, "y": 0, "ω": 0.45},
    prev=hallway,
)
lab1 = create_node(name="lab 1", odom={}, vel={}, prev=lab_entrance)
lab2 = create_node(
    name="lab 2", odom={"x": 11330, "y": -2660, "θ": 0}, vel={}, prev=lab1
)
lab3 = create_node(name="lab 3", odom={}, vel={}, prev=lab2)
"""
# Inicializando mapa
map = Map(start)

print(map.current)

# Inicializando robot
bot = Robot(0, 0, 0, 0, 0, 0)
bot.set_speed(map.current.vel)


dt = 0.1 # Periodo de la RPI: 100 ms

deadline = monotonic()

while 1:
    deadline += dt
    with SMBus(I2C_BUS) as bus:
        text = str(bot.vx) + " " + str(bot.vy) + " " + str(bot.ω)
        command(bus, text)

    bot.update(dt)

    #verificar si el robot llego al nodo actual y si es asi avanzar al siguiente nodo*
    print(bot.get_cords())

    target = map.current.odom
        
    if node_reached(bot, map.current):
        nxt = map.current.right
        if nxt is None or not nxt.odom or not nxt.vel:
            with SMBus(I2C_BUS) as bus:
                command(bus, "stop")
            break
        map.forward()        
        bot.changeX(0)
        bot.changeY(0)
        bot.changeZ(0)
        
        bot.set_speed(map.current.vel)
        print(f"Now heading to: {map.current}")
        bot.set_speed(map.current.vel)
        print(f"Now heading to: {map.current}")


    timer = deadline - monotonic()
    if timer > 0:
        sleep(timer)

    else:
        print(f"ERROR dt escogido muy pequeño usar un valor mayor a dt = {dt}")
        break
