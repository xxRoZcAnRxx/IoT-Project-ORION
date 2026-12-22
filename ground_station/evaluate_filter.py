
import pandas as pd
import numpy as np
from pathlib import Path

FOLDER = Path(__file__).parent
FILE = FOLDER / "orion_filtered.csv"

df = pd.read_csv(FILE)

# Initial stationary segment
stationary = df.iloc[:55]

axes = ["ax", "ay", "az"]

print("\n===== ORION FILTER EVALUATION =====")
print("Stationary samples:", len(stationary))

for axis in axes:
    raw_std = stationary[axis].std()
    filtered_std = stationary[f"{axis}_filtered"].std()

    reduction = (1 - filtered_std / raw_std) * 100

    print(f"\n{axis.upper()} acceleration:")
    print(f"Raw standard deviation:      {raw_std:.5f} m/s²")
    print(f"Filtered standard deviation: {filtered_std:.5f} m/s²")
    print(f"Variation reduction:         {reduction:.2f}%")

print("\n===== EVALUATION COMPLETE =====")
