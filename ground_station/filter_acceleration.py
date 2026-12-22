
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path

# ==========================================
# ORION ACCELEROMETER FILTER
# ==========================================

FOLDER = Path(__file__).parent

INPUT_FILE = FOLDER / "orion_usb.csv"
OUTPUT_FILE = FOLDER / "orion_filtered.csv"

FS = 1.0
CUTOFF = 0.2

# ==========================================
# LOAD DATA
# ==========================================

df = pd.read_csv(INPUT_FILE)

dt = 1.0 / FS

alpha = (
    1.0 - np.exp(-2.0 * np.pi * CUTOFF * dt)
)

print("ORION ACCELERATION FILTER")
print("-------------------------")
print(f"Sampling frequency: {FS} Hz")
print(f"Cutoff frequency: {CUTOFF} Hz")
print(f"Alpha: {alpha:.5f}")

# ==========================================
# FILTER
# ==========================================

axes = ["ax", "ay", "az"]

for axis in axes:

    raw = df[axis].to_numpy()

    filtered = np.zeros(len(raw))

    if len(raw) == 0:
        continue

    filtered[0] = raw[0]

    for i in range(1, len(raw)):

        filtered[i] = (
            alpha * raw[i]
            + (1 - alpha) * filtered[i - 1]
        )

    df[f"{axis}_filtered"] = filtered

# ==========================================
# ACCELERATION MAGNITUDE
# ==========================================

df["accel_magnitude_raw"] = np.sqrt(
    df["ax"]**2 +
    df["ay"]**2 +
    df["az"]**2
)

df["accel_magnitude_filtered"] = np.sqrt(
    df["ax_filtered"]**2 +
    df["ay_filtered"]**2 +
    df["az_filtered"]**2
)

# ==========================================
# SAVE
# ==========================================

df.to_csv(OUTPUT_FILE, index=False)

print(f"\nFiltered data saved: {OUTPUT_FILE}")

# ==========================================
# VISUALIZATION
# ==========================================

time = np.arange(len(df)) / FS

fig, axes_plot = plt.subplots(3, 1, figsize=(12, 9))

for axis, plot in zip(axes, axes_plot):

    plot.plot(
        time,
        df[axis],
        label="Raw"
    )

    plot.plot(
        time,
        df[f"{axis}_filtered"],
        label="Filtered"
    )

    plot.set_title(f"{axis.upper()} acceleration")
    plot.set_ylabel("m/s²")
    plot.legend()
    plot.grid(True)

axes_plot[-1].set_xlabel("Time (s)")

plt.tight_layout()

plt.savefig(
    FOLDER / "acceleration_filter_comparison.png",
    dpi=150
)

plt.show()

print("\nFiltering complete.")
