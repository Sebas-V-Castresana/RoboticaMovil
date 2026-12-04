from numpy import abs, pi
import time

from Navegation_Utils import Map, Node, Robot

###dependencias para enviar i2c
#!/usr/bin/env python3
"""Send (vx, vy, omega) from a Raspberry Pi to the Teensy 4.1 over I2C.

Frame: 6 bytes = 3 x int16, big-endian (MSB first):
    vx * 10, vy * 10, omega * 1000
Units: vx, vy in mm/s (0.1 steps); omega in rad/s (0.001 steps).

Usage:
    python3 send_velocity.py               
    python3 send_velocity.py VX VY OMEGA   send one vector
"""
import math
import struct
import sys
import time

TEENSY_ADDR = 101          # 0x65
I2C_BUS = 1                # GPIO2 = SDA, GPIO3 = SCL

R, W, L = 30, 50, 75
MAX_REF = 5                # firmware limit on (wheel rad/s) / 3
LIN_SCALE = 10             # must match the Teensy
ANG_SCALE = 1000           # must match the Teensy


# Definición de los nodos del mapa
def create_node(name: str, odom: dict, vel: dict, prev: Node):
    node = Node(name=name, odom=odom, left=prev, vel=vel)
    prev.update("right", node)
    return node


start = Node(
    name="start", odom={"x": 3000, "y": 0, "θ": 0}, vel={"x": 240, "y": 0, "ω": 0}
)
hallway = create_node(
    name="hallway",
    odom={"x": 3430, "y": -4200, "θ": -pi / 2},
    vel={"x": 90, "y": 360, "ω": -1.44},
    prev=start,
)
lab_entrance = create_node(
    name="lab entrance",
    odom={"x": 4430, "y": -6730, "θ": pi / 2},
    vel={"x": 90, "y": 360, "ω": 1.44},
    prev=hallway,
)
lab1 = create_node(name="lab 1", odom={}, vel={}, prev=lab_entrance)
lab2 = create_node(
    name="lab 2", odom={"x": 11330, "y": -2660, "θ": 0}, vel={}, prev=lab1
)
lab3 = create_node(name="lab 3", odom={}, vel={}, prev=lab2)

###Funciones comunicación i2c

def limit_velocity(vx, vy, omega):
    """Scale all three down together if any wheel would saturate."""
    if not all(math.isfinite(v) for v in (vx, vy, omega)):
        raise ValueError("values must be finite numbers")
    worst = abs(vx) + abs(vy) + (L + W) * abs(omega)   # fastest wheel * R
    limit = MAX_REF * 3 * R                            # 450
    k = min(1.0, limit / worst) if worst else 1.0
    return vx * k, vy * k, omega * k


def pack_velocity(vx, vy, omega):
    # int() truncates toward zero, so the speed limit is never exceeded
    return struct.pack(">hhh", int(round(vx * LIN_SCALE, 6)),
                       int(round(vy * LIN_SCALE, 6)),
                       int(round(omega * ANG_SCALE, 6)))


def send_velocity(bus, vx, vy, omega):
    """Send one command. Returns (values_sent, ack)."""
    from smbus2 import i2c_msg

    frame = pack_velocity(*limit_velocity(vx, vy, omega))
    # Raw write: exactly 6 bytes, no register/command byte
    bus.i2c_rdwr(i2c_msg.write(TEENSY_ADDR, frame))

    time.sleep(0.02)       # give loop() time to update SendData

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
        #print(f"Sent vx={vx} vy={vy} omega={omega} -> "
         #     f"{'ACK' if ack else 'NACK'}")


# Inicializando mapa
map = Map(start)

print(map.current)

# Inicializando robot
bot = Robot(0, 0, 0, 0, 0, 0)
bot.set_speed(map.current.vel)


dt = 0.1  # Tiempo de calculos



def main():
    bot.update(dt)
    print(bot.x)
    if bot.x>=3000:
        command(bus, "stop")
        return 1

    if len(sys.argv) not in (1, 4):
        sys.exit("Usage: python3 send_velocity.py [VX VY OMEGA]")
        
    
    from smbus2 import SMBus

    with SMBus(I2C_BUS) as bus:
        if len(sys.argv) == 4:
            command(bus, " ".join(sys.argv[1:]))
            return

        ##print("Type: vx vy omega  |  stop  |  q (stops and quits)")
        try:
            text = str(bot.vx) + " " + str(bot.vy) + " " + str(bot.ω)
            print(text)
            if text.lower() in ("q", "quit", "exit"):
                return
            if text:
                command(bus, text)
        except (KeyboardInterrupt, EOFError):
            print()
        finally:
            command(bus, "stop")
    time.sleep(0.05)
    


while 1:
    if main()== 1: break
    



"""
for i in range(271):
    bot.update(dt)
    bot.get_cords()

    if (bot.x >= map.current.odom["x"]) & (bot.y <= map.current.odom["y"]):
        changeY = True
        changeZ = True
        bot.changeX(map.current.odom["x"])
        bot.changeY(map.current.odom["y"])
        bot.changeZ(map.current.odom["θ"])
        bot.get_cords()
        map.forward()
        bot.set_speed(map.current.vel)
        if bot.ω != 0:
            bot.speedX(0)
            bot.speedY(0)
        n += 1
        if n == 2:
            break

    if abs(bot.θ) > abs(map.current.odom["θ"]):
        changeY = False
        bot.set_speed(map.current.vel)
        bot.speedZ(0)

    if abs(bot.y) >= abs(map.current.odom["y"]):
        changeY = False
        bot.speedY(0)

    if bot.x >= map.current.odom["x"]:
        bot.speedX(0)
"""
