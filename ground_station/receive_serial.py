
import csv
import serial
import time
from pathlib import Path
from datetime import datetime

# ---------------- CONFIGURATION ----------------

SERIAL_PORT = "COM6"
BAUD_RATE = 115200

OUTPUT_FILE = Path(__file__).parent / "orion_usb.csv"

CSV_HEADER = [
    "sample",
    "timestamp",
    "ax",
    "ay",
    "az",
    "temperature_C",
    "pressure_Pa"
]

# ------------------------------------------------


def main():

    print("=" * 45)
    print("       ORION GROUND STATION")
    print("=" * 45)

    print(f"Serial port: {SERIAL_PORT}")
    print(f"Baud rate:   {BAUD_RATE}")
    print(f"Output:      {OUTPUT_FILE}")
    print("\nConnecting to ESP32...")

    try:
        with serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=2
        ) as esp32:

            # Allow the ESP32 serial connection to stabilize
            time.sleep(2)

            print("[CONNECTED] ESP32 communication established.")
            print("[RECORDING] Receiving telemetry...")
            print("Press CTRL+C to stop.\n")

            with open(
                OUTPUT_FILE,
                "w",
                newline="",
                encoding="utf-8"
            ) as csv_file:

                writer = csv.writer(csv_file)
                writer.writerow(CSV_HEADER)

                records_received = 0

                try:
                    while True:

                        line = esp32.readline().decode(
                            "utf-8",
                            errors="replace"
                        ).strip()

                        if not line:
                            continue

                        if not line.startswith("DATA,"):
                            continue

                        fields = line.split(",")

                        if len(fields) != 8:
                            print("[WARNING] Invalid data:", line)
                            continue

                        try:
                            sample = int(fields[1])

                            # Validate numeric sensor fields
                            ax, ay, az, temperature, pressure = (
                                float(value) for value in fields[3:8]
                            )

                            row = [
                                sample,
                                fields[2],
                                ax,
                                ay,
                                az,
                                temperature,
                                pressure
                            ]

                            writer.writerow(row)
                            csv_file.flush()

                            records_received += 1

                            print(
                                f"[{records_received:05d}] "
                                f"Sample {sample:04d} | "
                                f"Accel: ({ax:7.3f}, "
                                f"{ay:7.3f}, {az:7.3f}) m/s² | "
                                f"Temp: {temperature:.2f} °C | "
                                f"Pressure: {pressure:.2f} Pa"
                            )

                        except ValueError:
                            print("[WARNING] Could not parse:", line)

                except KeyboardInterrupt:
                    print("\n[STOPPED] Recording interrupted.")

                finally:
                    print(f"\nTotal records saved: {records_received}")
                    print(f"CSV location: {OUTPUT_FILE}")

    except serial.SerialException as error:
        print("\n[ERROR] Could not open serial connection.")
        print(error)
        print("Check COM6 and ensure Serial Monitor is closed.")

    except OSError as error:
        print("\n[ERROR] File operation failed.")
        print(error)


if __name__ == "__main__":
    main()
