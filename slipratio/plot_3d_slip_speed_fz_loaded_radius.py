#!/usr/bin/env python3
"""
3D Scatter Plot: Slip Ratio vs Speed vs Fz (color: Fx) - Loaded Radius Method
Data source: out_3d_slip_speed_fz_loaded_radius.csv
"""

import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

DATA_FILE = 'out_3d_slip_speed_fz_loaded_radius.csv'
CAR_NAME = 'baseline but wider acc range wot'

try:
    df = pd.read_csv(DATA_FILE)
    print(f'Loaded {len(df)} data points from {DATA_FILE}')
except FileNotFoundError:
    print(f'Error: Data file {DATA_FILE} not found!')
    exit(1)

slips = df['slip_ratio_loaded_radius'].values
speeds = df['speed_kph'].values
fz = df['Fz_N'].values
fx = df['Fx_N'].values

print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')
print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')
print(f'Fz range: {fz.min():.0f} - {fz.max():.0f} N')
print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')

fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(111, projection='3d')

scatter = ax.scatter(slips, speeds, fz, c=fx, cmap='viridis', s=2, alpha=0.6, edgecolors='none')

ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)
ax.set_ylabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)
ax.set_zlabel('Vertical Load Fz [N]', fontsize=12, fontweight='bold', labelpad=10)
ax.set_title(f'3D Scatter: Slip vs Speed vs Fz (color: Fx) - {CAR_NAME} ({len(df)} points)', fontsize=14, fontweight='bold', pad=20)

fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')

ax.view_init(elev=25, azim=45)

plt.tight_layout()
plt.savefig('plot_3d_slip_speed_fz_loaded_radius.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_3d_slip_speed_fz_loaded_radius.png')
plt.show()
