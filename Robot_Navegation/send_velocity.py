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
LIN_SCALE = 1             # must match the Teensy
ANG_SCALE = 100         # must match the Teensy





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
    else:
        print(f"Sent vx={vx} vy={vy} omega={omega} -> "
              f"{'ACK' if ack else 'NACK'}")


def main():
    if len(sys.argv) not in (1, 4):
        sys.exit("Usage: python3 send_velocity.py [VX VY OMEGA]")

    from smbus2 import SMBus

    with SMBus(I2C_BUS) as bus:
        if len(sys.argv) == 4:
            command(bus, " ".join(sys.argv[1:]))
            return

        print("Type: vx vy omega  |  stop  |  q (stops and quits)")
        try:
            while True:
                text = input("> ").strip()
                if text.lower() in ("q", "quit", "exit"):
                    break
                if text:
                    command(bus, text)
        except (KeyboardInterrupt, EOFError):
            print()
        finally:
            command(bus, "stop")


if __name__ == "__main__":
    main()
