"""
minMaxValues.py
---------------
Quick helper to read min/max values from coordinates.mot in radians.
Useful when you need to set state bounds for the Moco problem in sweep_N.py.

Edit the filter string in the list comprehension to match any coordinate name
(e.g., 'ankle', 'hip_rotation', 'knee', etc.).

Run from the main/input/ directory:
    python minMaxValues.py
"""

import pandas as pd
import numpy as np

# Skip the OpenSim header block to reach the actual data
filas_a_saltar = 0
with open('coordinates.mot', 'r') as archivo:
    for i, linea in enumerate(archivo):
        if linea.strip() == 'endheader':
            filas_a_saltar = i + 1
            break

df = pd.read_csv('coordinates.mot', skiprows=filas_a_saltar, sep=r'\s+')

# Change 'ankle' to any coordinate name you want to inspect
columnas_hip_rotation = [col for col in df.columns if 'ankle' in col.lower()]

for col in columnas_hip_rotation:
    minimo_grados = df[col].min()
    maximo_grados = df[col].max()

    minimo_rad = np.deg2rad(minimo_grados)
    maximo_rad = np.deg2rad(maximo_grados)

    print(f"Column '{col}':")
    print(f"  Min = {minimo_rad:.5f} rad  ({minimo_grados:.2f} deg)")
    print(f"  Max = {maximo_rad:.5f} rad  ({maximo_grados:.2f} deg)\n")