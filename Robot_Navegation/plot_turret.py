#!/usr/bin/env python3
"""
Live polar plot of the ESP32 turret. Redraws after every completed sweep.

    python3 plot_turret.py

Needs: pip install smbus2 matplotlib   (or apt: python3-smbus2 python3-matplotlib)
"""
import binascii
import math
import struct
import time

ESP32_ADDR = 0x66
I2C_BUS = 1

POINTS = 91
PACKET_SIZE = 32
PER_PACKET = 13
CHUNKS = 21
CMD_GET_CHUNK = 0x01
MAGIC = 0xA5

MAX_CM = 150
CLOCKWISE = True
POLL_S = 0.5

SENSORS = (("Sharp left", -90, "tab:blue"),
           ("VL53L1X", 0, "tab:red"),
           ("Sharp right", 90, "tab:green"))


def read_chunk(bus, chunk, retries=5):
    """Return (sweep_id, 13 values in mm). Raises OSError if all tries fail."""
    from smbus2 import i2c_msg

    error = "no reply"
    for _ in range(retries):
        try:
            bus.i2c_rdwr(i2c_msg.write(ESP32_ADDR, [CMD_GET_CHUNK, chunk]))
            time.sleep(0.01)
            reply = i2c_msg.read(ESP32_ADDR, PACKET_SIZE)
            bus.i2c_rdwr(reply)
        except OSError as e:
            error = str(e)
        else:
            pkt = bytes(reply)
            crc = struct.unpack(">H", pkt[-2:])[0]
            if (pkt[0] == MAGIC and pkt[2] == chunk
                    and binascii.crc_hqx(pkt[:-2], 0xFFFF) == crc):
                return pkt[1], struct.unpack(">13h", pkt[4:30])
            error = "bad packet"
        time.sleep(0.02)
    raise OSError(f"chunk {chunk}: {error}")


def read_sweep(bus, last_id):
    """Return (sweep_id, [left, vl, right] in cm), or None if nothing new."""
    sweep_id, values = read_chunk(bus, 0)
    if sweep_id == 0 or sweep_id == last_id:
        return None

    data = list(values)
    for chunk in range(1, CHUNKS):
        this_id, values = read_chunk(bus, chunk)
        if this_id != sweep_id:
            return None
        data.extend(values)

    cm = [v / 10 if 0 < v <= MAX_CM * 10 else math.nan for v in data]
    cm[90] = cm[180] = math.nan
    return sweep_id, [cm[0:91], cm[90:181], cm[180:271]]


def make_plot(plt):
    fig, ax = plt.subplots(figsize=(8, 8), subplot_kw={"projection": "polar"})

    ax.set_theta_zero_location("W" if CLOCKWISE else "E")
    ax.set_theta_direction(-1 if CLOCKWISE else 1)
    ax.set_ylim(0, MAX_CM)
    ax.set_title("Waiting for first sweep...")

    lines = []
    for name, offset, color in SENSORS:
        theta = [math.radians(45 + i + offset) for i in range(POINTS)]
        line, = ax.plot(theta, [math.nan] * POINTS, ".", color=color,
                        markersize=5, label=name)
        lines.append(line)
    ax.legend(loc="lower center", ncol=3, bbox_to_anchor=(0.5, -0.1))
    return fig, ax, lines


def main():
    import matplotlib.pyplot as plt
    from smbus2 import SMBus

    plt.ion()
    fig, ax, lines = make_plot(plt)
    plt.show()
    last_id = None

    with SMBus(I2C_BUS) as bus:
        try:
            while plt.fignum_exists(fig.number):
                try:
                    result = read_sweep(bus, last_id)
                except OSError as e:
                    print(f"I2C error: {e}")
                    result = None
                if result:
                    last_id, sweep = result
                    for line, distances in zip(lines, sweep):
                        line.set_ydata(distances)
                    ax.set_title(f"Sweep {last_id}  (cm)")
                    fig.canvas.draw_idle()
                    print(f"Plotted sweep {last_id}")
                plt.pause(POLL_S)
        except KeyboardInterrupt:
            print()


if __name__ == "__main__":
    main()
