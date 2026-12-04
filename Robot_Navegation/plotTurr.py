"""Grafica en vivo la torreta por I2C (Raspberry Pi). Uso: python3 plot_turret_i2c.py
Requiere: smbus2 y matplotlib."""
import math
import struct

import matplotlib.pyplot as plt
from smbus2 import SMBus, i2c_msg

I2C_BUS = 1
TURRET_ADDR = 0x66
SIGNO_SERVO = -1        # igual que en evasion.py
MAX_CM = 100           # lecturas mayores no se grafican
UMBRAL_CM = 30
MIN_CM = {"Sharp izq": 5, "ToF": 10, "Sharp der": 5}
DESFASE = {"Sharp izq": -90, "ToF": 0, "Sharp der": 90}
COLOR = {"Sharp izq": "tab:blue", "ToF": "tab:red", "Sharp der": "tab:green"}


###correccion
K_IZQ = 30 / 24
K_TOF = 30 / 34
K_DER = 30 / 24

def read_turret(bus):
    """Devuelve (izq_cm, tof_cm, der_cm, servo_deg)."""
    msg = i2c_msg.read(TURRET_ADDR, 7)
    bus.i2c_rdwr(msg)
    return struct.unpack(">HHHB", bytes(list(msg)))


def main():
    puntos = {nombre: {} for nombre in DESFASE}   # angulo_servo -> (x, y)
    fig, ax = plt.subplots(figsize=(7, 7))
    graficas = {n: ax.plot([], [], "o", ms=4, color=COLOR[n], label=n)[0] for n in DESFASE}
    ax.add_patch(plt.Circle((0, 0), UMBRAL_CM, fill=False, ls="--", color="gray"))
    ax.plot(0, 0, "k^", ms=10)
    ax.set_xlim(-MAX_CM, MAX_CM)
    ax.set_ylim(-MAX_CM, MAX_CM)
    ax.set_aspect("equal")
    ax.set_xlabel("cm (derecha +)")
    ax.set_ylabel("cm (frente +)")
    ax.grid(True)
    ax.legend(loc="lower right")
    plt.show(block=False)

    anterior = None
    with SMBus(I2C_BUS) as bus:
        try:
            while plt.fignum_exists(fig.number):
                try:
                    paquete = read_turret(bus)
                except OSError as exc:
                    print("Error I2C torreta:", exc)
                    plt.pause(0.5)
                    continue
                izq, tof, der, servo = paquete
                if paquete != anterior and 45 <= servo <= 135:   # descarta corruptos
                    anterior = paquete
                    izq *= K_IZQ
                    tof *= K_TOF
                    der *= K_DER
                    print(f"servo={servo} izq={izq} tof={tof} der={der}")
                    for nombre, d in zip(DESFASE, (izq, tof, der)):
                        ang = math.radians(SIGNO_SERVO * (servo - 90) + DESFASE[nombre])
                        if MIN_CM[nombre] <= d <= MAX_CM:
                            puntos[nombre][servo] = (d * math.sin(ang), d * math.cos(ang))
                        else:
                            puntos[nombre].pop(servo, None)   # borra el punto viejo
                    for nombre, g in graficas.items():
                        xy = list(puntos[nombre].values())
                        g.set_data([p[0] for p in xy], [p[1] for p in xy])
                plt.pause(0.05)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
