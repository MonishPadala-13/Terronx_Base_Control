#!/usr/bin/env python3
"""Live target / ramped setpoint / actual RPM plots for the 4 drive motors (run on the LAPTOP).

1) Open an SSH tunnel to the Jetson and leave it open (this is also where you run the bridge):
       ssh -L 5555:localhost:5555 <user>@<jetson-ip>
       python3 teensy_bridge.py
2) On the laptop:
       pip install matplotlib
       python3 motor_plot.py

Drive the rover with teleop as usual (second ssh session on the Jetson).
Tuning commands can be typed in this terminal:  kp 0.6 | ki 2 | kd 0 | kp 2 1.2 (one motor) | acc 10 | c | ?
"""
import socket
import sys
import threading
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

HOST = "127.0.0.1"
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 5555

NAMES = ["M0 front-left (50 rpm)", "M1 front-right (50 rpm)",
         "M2 rear-left (100 rpm)", "M3 rear-right (100 rpm)"]
WINDOW = 600  # samples kept (~30 s at 20 Hz)

HELP = """Tuning commands (sent to the Teensy through the Jetson):
  kp|ki|kd|acc <v>        all motors        kp|ki|kd|acc <i> <v>   one motor (0..3)
  c                       clear faults      ?                      show settings
"""

try:
    sock = socket.create_connection((HOST, PORT), timeout=5)
except OSError as e:
    sys.exit(f"Cannot connect to {HOST}:{PORT} ({e}).\n"
             "Is the SSH tunnel open (ssh -L 5555:localhost:5555 ...) and the bridge running on the Jetson?")
sock.settimeout(None)

lock = threading.Lock()
ts = deque(maxlen=WINDOW)
data = [[deque(maxlen=WINDOW) for _ in range(3)] for _ in range(4)]  # command, ramped, actual
duty = [0.0] * 4


def reader():
    f = sock.makefile("r", encoding="utf-8", errors="ignore")
    for line in f:
        line = line.strip()
        if not line:
            continue
        if line.startswith("D,"):
            try:
                v = [float(x) for x in line.split(",")[1:]]
            except ValueError:
                continue
            if len(v) != 17:
                continue
            with lock:
                ts.append(v[0] / 1000.0)
                for i in range(4):
                    b = 1 + 4 * i
                    for k in range(3):
                        data[i][k].append(v[b + k])
                    duty[i] = v[b + 3]
        else:
            print(line)
    print("Connection closed (bridge stopped or tunnel dropped).")


def sender():
    print(HELP)
    while True:
        try:
            cmd = input("> ")
        except EOFError:
            break
        try:
            sock.sendall((cmd.strip() + "\n").encode())
        except OSError:
            print("Not connected.")
            break


threading.Thread(target=reader, daemon=True).start()
threading.Thread(target=sender, daemon=True).start()

fig, axs = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
axs = axs.flatten()
lines = []
for ax in axs:
    l_cmd, = ax.plot([], [], "--", label="command")
    l_sp, = ax.plot([], [], label="ramped setpoint")
    l_act, = ax.plot([], [], label="actual")
    ax.set_ylabel("RPM")
    ax.grid(True)
    ax.legend(loc="upper left", fontsize=8)
    lines.append((l_cmd, l_sp, l_act))
axs[2].set_xlabel("time (s)")
axs[3].set_xlabel("time (s)")


def update(_):
    with lock:
        if not ts:
            return
        x = list(ts)
        ys = [[list(d) for d in m] for m in data]
        dty = list(duty)
    for i, ax in enumerate(axs):
        for ln, y in zip(lines[i], ys[i]):
            ln.set_data(x, y)
        ax.relim()
        ax.autoscale_view(scalex=False)
        ax.set_title(f"{NAMES[i]}   cmd {ys[i][0][-1]:.1f} | actual {ys[i][2][-1]:.1f} rpm | duty {dty[i] * 100:.0f}%",
                     fontsize=9)
    axs[0].set_xlim(x[0], x[-1] + 0.5)


ani = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
plt.tight_layout()
plt.show()
sock.close()
