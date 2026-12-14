
import numpy as np
import matplotlib.pyplot as plt

G = 9.81  # m/s²



def simulate(dt=0.01, duration=30.0):

    time = np.arange(0, duration + dt, dt)

    altitude = np.zeros_like(time)
    velocity = np.zeros_like(time)
    acceleration = np.zeros_like(time)

    # Artificial prescribed upward acceleration
    acceleration[time < 1] = G
    acceleration[(time >= 1) & (time < 5)] = 15.0

    for i in range(1, len(time)):

        net_acceleration = acceleration[i - 1] - G

        velocity[i] = velocity[i - 1] + net_acceleration * dt

        altitude[i] = (
            altitude[i - 1]
            + 0.5 * (velocity[i - 1] + velocity[i]) * dt
        )

        # Stop the simulation at ground contact
        if altitude[i] <= 0 and velocity[i] < 0:

            previous_altitude = altitude[i - 1]
            previous_velocity = velocity[i - 1]

            # Estimate the fraction of the time step
            # required to reach ground level.
            fraction = previous_altitude / (
                previous_altitude - altitude[i]
            )

            # Interpolate the impact state
            time[i] = time[i - 1] + fraction * dt
            altitude[i] = 0.0

            velocity[i] = (
                previous_velocity
                + net_acceleration * fraction * dt
            )

            time = time[:i + 1]
            altitude = altitude[:i + 1]
            velocity = velocity[:i + 1]
            acceleration = acceleration[:i + 1]

            break

    return time, altitude, velocity, acceleration


def plot_results(time, altitude, velocity, acceleration):

    fig, axes = plt.subplots(3, 1, figsize=(10, 9))

    axes[0].plot(time, altitude)
    axes[0].set_ylabel("Altitude (m)")
    axes[0].set_title("ORION - Simplified Vertical Motion Simulation")
    axes[0].grid()

    axes[1].plot(time, velocity)
    axes[1].set_ylabel("Velocity (m/s)")
    axes[1].grid()

    axes[2].plot(time, acceleration)
    axes[2].set_ylabel("Prescribed acceleration (m/s²)")
    axes[2].set_xlabel("Time (s)")
    axes[2].grid()

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":

    print("Starting ORION simulation...")

    t, h, v, a = simulate()

    print(f"Maximum altitude: {np.max(h):.2f} m")
    print(f"Maximum velocity: {np.max(v):.2f} m/s")

    print("Generating plots...")

    plot_results(t, h, v, a)

    print("Simulation completed.")
