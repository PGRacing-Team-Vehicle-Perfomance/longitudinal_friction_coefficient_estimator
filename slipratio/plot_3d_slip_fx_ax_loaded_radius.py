#!/usr/bin/env python3
"""
3D Scatter Plot: Slip Ratio vs Fx vs Acceleration (Loaded Radius Method)
Data source: out_3d_slip_fx_ax_loaded_radius.csv
"""

import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

DATA_FILE = 'out_3d_slip_fx_ax_loaded_radius.csv'
CAR_NAME = 'baseline'

try:
    df = pd.read_csv(DATA_FILE)
    print(f'Loaded {len(df)} data points from {DATA_FILE}')
except FileNotFoundError:
    print(f'Error: Data file {DATA_FILE} not found!')
    exit(1)

slips = df['slip_ratio_loaded_radius'].values
fx = df['Fx_N'].values
ax_vals = df['ax_mps2'].values

print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')
print(f'Fx range: {fx.min():.0f} - {fx.max():.0f} N')
print(f'ax range: {ax_vals.min():.2f} - {ax_vals.max():.2f} m/s?')

fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(111, projection='3d')

scatter = ax.scatter(slips, fx, ax_vals, c=fx, cmap='viridis', s=2, alpha=0.6, edgecolors='none')

ax.set_xlabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)
ax.set_ylabel('Longitudinal Force Fx [N]', fontsize=12, fontweight='bold', labelpad=10)
ax.set_zlabel('Acceleration ax [m/s?]', fontsize=12, fontweight='bold', labelpad=10)
ax.set_title(f'3D Scatter: Slip vs Fx vs Acceleration (Loaded Radius) - {CAR_NAME} ({len(df)} points)', fontsize=14, fontweight='bold', pad=20)

fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='Fx [N]')

ax.view_init(elev=25, azim=45)

plt.tight_layout()
plt.savefig('plot_3d_slip_fx_ax_loaded_radius.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_3d_slip_fx_ax_loaded_radius.png')
plt.show()
