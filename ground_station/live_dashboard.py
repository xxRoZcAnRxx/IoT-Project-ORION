
import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque
from datetime import datetime
import numpy as np

# ==========================================
# ORION LIVE GROUND STATION
# ==========================================

PORT = "COM6"
BAUD = 115200

WINDOW = 60
MAX_POINTS = 300

time_data = deque(maxlen=MAX_POINTS)
ax_data = deque(maxlen=MAX_POINTS)
ay_data = deque(maxlen=MAX_POINTS)
az_data = deque(maxlen=MAX_POINTS)
magnitude_data = deque(maxlen=MAX_POINTS)
temperature_data = deque(maxlen=MAX_POINTS)
pressure_data = deque(maxlen=MAX_POINTS)

start_time = None
records = 0

print("Connecting to ORION...")

esp32 = serial.Serial(PORT, BAUD, timeout=0.1)

print("[CONNECTED] Live telemetry started.")

# ==========================================
# FIGURE
# ==========================================

fig, axes = plt.subplots(3, 1, figsize=(12, 9))

fig.suptitle(
    "ORION - LIVE GROUND STATION",
    fontsize=16,
    fontweight="bold"
)

ax1, ax2, ax3 = axes

# Acceleration axes
line_ax, = ax1.plot([], [], label="Ax")
line_ay, = ax1.plot([], [], label="Ay")
line_az, = ax1.plot([], [], label="Az")

ax1.set_ylabel("Acceleration (m/s²)")
ax1.set_title("Three-axis acceleration")
ax1.legend()
ax1.grid(True)

# Acceleration magnitude
line_mag, = ax2.plot([], [], label="Magnitude")

ax2.axhline(
    9.80665,
    linestyle="--",
    label="Standard gravity"
)

ax2.set_ylabel("Acceleration (m/s²)")
ax2.set_title("Acceleration magnitude")
ax2.legend()
ax2.grid(True)

# Environmental measurements
line_temp, = ax3.plot([], [], label="Temperature (°C)")
line_pressure, = ax3.plot(
    [], [],
    label="Pressure (Pa)"
)

ax3.set_xlabel("Time (s)")
ax3.set_title("Environmental sensors")
ax3.legend()
ax3.grid(True)

plt.tight_layout()

# ==========================================
# TELEMETRY RECEPTION
# ==========================================

def receive_data():

    global start_time, records

    while esp32.in_waiting:

        raw = esp32.readline().decode(
            "utf-8",
            errors="replace"
        ).strip()

        if not raw.startswith("DATA,"):
            continue

        fields = raw.split(",")

        if len(fields) != 8:
            continue

        try:
            timestamp = datetime.strptime(
                fields[2],
                "%Y-%m-%d %H:%M:%S"
            )

            ax = float(fields[3])
            ay = float(fields[4])
            az = float(fields[5])
            temperature = float(fields[6])
            pressure = float(fields[7])

        except ValueError:
            continue

        if start_time is None:
            start_time = timestamp

        elapsed = (
            timestamp - start_time
        ).total_seconds()

        magnitude = np.sqrt(
            ax**2 + ay**2 + az**2
        )

        time_data.append(elapsed)
        ax_data.append(ax)
        ay_data.append(ay)
        az_data.append(az)
        magnitude_data.append(magnitude)
        temperature_data.append(temperature)
        pressure_data.append(pressure)

        records += 1


# ==========================================
# LIVE UPDATE
# ==========================================

def update(frame):

    receive_data()

    if not time_data:
        return (
            line_ax, line_ay, line_az,
            line_mag, line_temp, line_pressure
        )

    t = list(time_data)

    line_ax.set_data(t, list(ax_data))
    line_ay.set_data(t, list(ay_data))
    line_az.set_data(t, list(az_data))

    line_mag.set_data(t, list(magnitude_data))

    line_temp.set_data(t, list(temperature_data))
    line_pressure.set_data(t, list(pressure_data))

    latest = t[-1]
    earliest = max(0, latest - WINDOW)

    for axis in axes:
        axis.set_xlim(earliest, max(WINDOW, latest))

    ax1.relim()
    ax1.autoscale_view(scalex=False, scaley=True)

    ax2.relim()
    ax2.autoscale_view(scalex=False, scaley=True)

    # Separate scales: temperature and pressure
    # are displayed on different vertical axes.
    ax3.relim()
    ax3.autoscale_view(scalex=False, scaley=True)

    fig.suptitle(
        f"ORION LIVE GROUND STATION | "
        f"Records: {records}",
        fontsize=15,
        fontweight="bold"
    )

    return (
        line_ax, line_ay, line_az,
        line_mag, line_temp, line_pressure
    )


# ==========================================
# START
# ==========================================

ani = animation.FuncAnimation(
    fig,
    update,
    interval=200,
    blit=False,
    cache_frame_data=False
)

try:
    plt.show()

finally:
    esp32.close()
    print("\n[DISCONNECTED] ORION ground station stopped.")
    print(f"Total records received: {records}")
