#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import numpy as np

# Load unified data
df = pd.read_csv('unified_plot_data.csv')
print(f'Loaded {len(df)} total data points')

# Filter mask
mask = np.isfinite(df['slip_relative']) & np.isfinite(df['mu']) & np.isfinite(df['speed_kph'])
x = df['speed_kph'][mask].values
y = df['slip_relative'][mask].values
z = df['mu'][mask].values
c = df['mu'][mask].values
print(f'{mask.sum()} valid points for this plot')

fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(111, projection='3d')

scatter = ax.scatter(x, y, z, c=c, cmap='viridis', s=2, alpha=0.6, edgecolors='none')
fig.colorbar(scatter, ax=ax, shrink=0.5, aspect=5, label='mu')

ax.set_xlabel('speed_kph', fontsize=12, fontweight='bold', labelpad=10)
ax.set_ylabel('slip_relative', fontsize=12, fontweight='bold', labelpad=10)
ax.set_zlabel('mu', fontsize=12, fontweight='bold', labelpad=10)
ax.set_title('3D Scatter: mu vs Speed vs Slip (OLD Method) - baseline', fontsize=14, fontweight='bold', pad=20)
ax.view_init(elev=25, azim=45)
plt.tight_layout()
plt.savefig('plot_3d_scatter_mu_speed_slip.png', dpi=300, bbox_inches='tight')
print('Plot saved as: plot_3d_scatter_mu_speed_slip.png')
plt.show()
