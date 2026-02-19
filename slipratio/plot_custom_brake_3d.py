#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

# Load brake data
df = pd.read_csv('unified_brake_plot_data.csv')
print(f'Loaded {len(df)} brake data points')

# Extract channels
x = df['slip_ratio'].values
y = df['Fx_N'].values
z = df['brake_pressure_bar'].values
mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
c = z  # Color by z-axis if no color channel specified
x, y, z = x[mask], y[mask], z[mask]
c = c[mask]
print(f'{mask.sum()} valid points')

# Create 3D plot
fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(111, projection='3d')

scatter = ax.scatter(x, y, z, c=c, cmap='viridis', s=2, alpha=0.6, edgecolors='none')
fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='brake_pressure_bar')

ax.set_xlabel('slip_ratio', fontsize=12, fontweight='bold', labelpad=10)
ax.set_ylabel('Fx_N', fontsize=12, fontweight='bold', labelpad=10)
ax.set_zlabel('brake_pressure_bar', fontsize=12, fontweight='bold', labelpad=10)
ax.set_title('Custom Brake 3D Plot - baseline rb', fontsize=14, fontweight='bold', pad=20)
ax.view_init(elev=25, azim=45)
plt.tight_layout()
plt.savefig('plot_custom_brake_3d.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_custom_brake_3d.png')
plt.show()
