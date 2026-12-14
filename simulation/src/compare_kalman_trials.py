
import numpy as np
import matplotlib.pyplot as plt

# --------------------------------------------------
# ORION - KALMAN FILTER: THREE-TRIAL COMPARISON
# --------------------------------------------------

trials = ["Trial 1", "Trial 2", "Trial 3"]

# Altitude RMSE (m)
altitude_2state = [0.2008, 0.2065, 0.1767]
altitude_3state = [0.1220, 0.1426, 0.1075]

# Velocity RMSE (m/s)
velocity_accel = [0.8814, 0.8393, 0.9125]
velocity_2state = [0.2428, 0.2662, 0.2184]
velocity_3state = [0.1700, 0.1967, 0.1291]

# Final estimated accelerometer bias (m/s²)
true_bias = 0.15
estimated_bias = [0.1307, 0.1268, 0.1334]

# --------------------------------------------------
# FIGURE 1: ALTITUDE RMSE
# --------------------------------------------------

x = np.arange(len(trials))
width = 0.35

plt.figure(figsize=(9, 5))

plt.bar(
    x - width / 2,
    altitude_2state,
    width,
    label="2-state KF"
)

plt.bar(
    x + width / 2,
    altitude_3state,
    width,
    label="3-state KF"
)

plt.xticks(x, trials)
plt.ylabel("Altitude RMSE (m)")
plt.title("ORION - Altitude Estimation Accuracy")
plt.legend()
plt.grid(axis="y", alpha=0.3)
plt.tight_layout()
plt.savefig("simulation/altitude_comparison.png", dpi=300)
plt.show()

# --------------------------------------------------
# FIGURE 2: VELOCITY RMSE
# --------------------------------------------------

plt.figure(figsize=(9, 5))

plt.plot(
    trials,
    velocity_accel,
    marker="o",
    label="Accelerometer integration"
)

plt.plot(
    trials,
    velocity_2state,
    marker="o",
    label="2-state KF"
)

plt.plot(
    trials,
    velocity_3state,
    marker="o",
    label="3-state KF"
)

plt.ylabel("Velocity RMSE (m/s)")
plt.title("ORION - Velocity Estimation Accuracy")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("simulation/velocity_comparison.png", dpi=300)
plt.show()

# --------------------------------------------------
# FIGURE 3: ACCELEROMETER BIAS ESTIMATION
# --------------------------------------------------

plt.figure(figsize=(9, 5))

plt.plot(
    trials,
    estimated_bias,
    marker="o",
    linewidth=2,
    label="Estimated bias"
)

plt.axhline(
    true_bias,
    linestyle="--",
    label="True simulated bias (0.15 m/s²)"
)

plt.ylabel("Accelerometer bias (m/s²)")
plt.title("ORION - Bias Estimation Across Three Trials")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("simulation/bias_comparison.png", dpi=300)
plt.show()

# --------------------------------------------------
# NUMERICAL SUMMARY
# --------------------------------------------------

print("\nORION - THREE-TRIAL SUMMARY")
print("---------------------------")

print(f"Mean altitude RMSE (2-state): {np.mean(altitude_2state):.4f} m")
print(f"Mean altitude RMSE (3-state): {np.mean(altitude_3state):.4f} m")

print(f"\nMean velocity RMSE (2-state): {np.mean(velocity_2state):.4f} m/s")
print(f"Mean velocity RMSE (3-state): {np.mean(velocity_3state):.4f} m/s")

print(f"\nMean estimated bias: {np.mean(estimated_bias):.4f} m/s²")
print(f"True simulated bias: {true_bias:.4f} m/s²")

altitude_improvement = (
    1 - np.mean(altitude_3state) / np.mean(altitude_2state)
) * 100

velocity_improvement = (
    1 - np.mean(velocity_3state) / np.mean(velocity_2state)
) * 100

print(f"\nAltitude RMSE improvement: {altitude_improvement:.2f}%")
print(f"Velocity RMSE improvement: {velocity_improvement:.2f}%")
