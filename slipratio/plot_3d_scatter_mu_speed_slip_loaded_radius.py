#!/usr/bin/env python3
"""
3D Scatter Plot: ? vs Speed vs Slip (Loaded Radius Method)
Data source: out_3d_mu_plot_data_loaded_radius.csv
"""

import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

DATA_FILE = 'out_3d_mu_plot_data_loaded_radius.csv'
CAR_NAME = 'PGR09'

try:
    df = pd.read_csv(DATA_FILE)
    print(f'Loaded {len(df)} data points from {DATA_FILE}')
except FileNotFoundError:
    print(f'Error: Data file {DATA_FILE} not found!')
    exit(1)

speeds = df['speed_kph'].values
slips = df['slip_ratio_loaded_radius'].values
mu = df['mu'].values

print(f'Speed range: {speeds.min():.1f} - {speeds.max():.1f} km/h')
print(f'Slip range: {slips.min():.4f} - {slips.max():.4f}')
print(f'? range: {mu.min():.3f} - {mu.max():.3f}')

fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(111, projection='3d')

scatter = ax.scatter(speeds, slips, mu, c=mu, cmap='plasma', s=2, alpha=1.0, edgecolors='none')

ax.set_xlabel('Speed [km/h]', fontsize=12, fontweight='bold', labelpad=10)
ax.set_ylabel('Slip Ratio (Loaded Radius)', fontsize=12, fontweight='bold', labelpad=10)
ax.set_zlabel('Friction Coefficient ? [-]', fontsize=12, fontweight='bold', labelpad=10)
ax.set_title(f'3D Scatter: ? vs Speed vs Slip (Loaded Radius) - {CAR_NAME} ({len(df)} points)', fontsize=14, fontweight='bold', pad=20)

fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='? [-]')

ax.view_init(elev=25, azim=45)

plt.tight_layout()
plt.savefig('plot_3d_scatter_mu_speed_slip_loaded_radius.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_3d_scatter_mu_speed_slip_loaded_radius.png')
plt.show()
