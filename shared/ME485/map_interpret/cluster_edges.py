"""Find the grey/white (unknown/free) edges of an occupancy-grid map image and
cluster them with K-Means and HDBSCAN.

Usage (from any folder):
    python3 cluster_edges.py [--map PATH/TO/map.pgm] [--out result.png] [--no-show]

By default it reads map.pgm next to this script and writes
cluster_edges_result.png next to this script.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import matplotlib.pyplot as plt
from sklearn.cluster import KMeans

try:
    # scikit-learn >= 1.3 ships HDBSCAN, so no extra package is needed.
    from sklearn.cluster import HDBSCAN
except ImportError:  # older scikit-learn: fall back to the standalone package
    from hdbscan import HDBSCAN

HERE = Path(__file__).resolve().parent

parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
parser.add_argument('--map', type=Path, default=HERE / 'map.pgm', help='map image to analyse')
parser.add_argument('--out', type=Path, default=HERE / 'cluster_edges_result.png', help='result image to write')
parser.add_argument('--no-show', action='store_true', help='save the figure without opening a window')
args = parser.parse_args()

# Load the map image in grayscale
img = cv2.imread(str(args.map), cv2.IMREAD_GRAYSCALE)
if img is None:
    raise SystemExit(f'Could not read map image: {args.map}')

# --- Edge extraction using Laplacian ---
# Known-empty = white (254), unknown = grey (205)
# Apply Laplacian directly on the original image
laplacian = cv2.Laplacian(img, cv2.CV_64F, ksize=3)
edges = np.absolute(laplacian)

# Grey-white edges produce Laplacian magnitudes in multiples of 2*|254-205|=98,
# up to ~392. Black-related edges are 410+. Band-pass to isolate grey-white.
edges_binary = np.where((edges >= 50) & (edges <= 450), 255, 0).astype(np.uint8)

# Get (row, col) coordinates of edge pixels
edge_coords = np.column_stack(np.where(edges_binary == 255))

print(f"Edge pixels found: {len(edge_coords)}")

# --- K-Means clustering (k=5) ---
kmeans = KMeans(n_clusters=5, random_state=42, n_init=10)
kmeans_labels = kmeans.fit_predict(edge_coords)

# --- HDBSCAN clustering ---
clusterer = HDBSCAN(min_cluster_size=50, min_samples=5)
hdbscan_labels = clusterer.fit_predict(edge_coords)

n_hdbscan_clusters = len(set(hdbscan_labels) - {-1})
n_noise = np.sum(hdbscan_labels == -1)
print(f"HDBSCAN clusters: {n_hdbscan_clusters}, noise points: {n_noise}")

# --- Cluster statistics ---
print("\n=== K-Means Cluster Statistics ===")
print(f"Inertia (sum of squared distances): {kmeans.inertia_:.1f}")
print(f"Iterations: {kmeans.n_iter_}")
for i in range(kmeans.n_clusters):
    pts = edge_coords[kmeans_labels == i]
    print(f"  Cluster {i}: {len(pts)} points, "
          f"center=({pts.mean(axis=0)[0]:.1f}, {pts.mean(axis=0)[1]:.1f}), "
          f"std=({pts.std(axis=0)[0]:.1f}, {pts.std(axis=0)[1]:.1f})")

print("\n=== HDBSCAN Cluster Statistics ===")
for i in range(n_hdbscan_clusters):
    pts = edge_coords[hdbscan_labels == i]
    probs = clusterer.probabilities_[hdbscan_labels == i]
    print(f"  Cluster {i}: {len(pts)} points, "
          f"center=({pts.mean(axis=0)[0]:.1f}, {pts.mean(axis=0)[1]:.1f}), "
          f"std=({pts.std(axis=0)[0]:.1f}, {pts.std(axis=0)[1]:.1f}), "
          f"mean membership prob={probs.mean():.3f}")
if n_noise > 0:
    print(f"  Noise: {n_noise} points")

# --- Visualization ---
fig, axes = plt.subplots(1, 3, figsize=(18, 6))

# Original map with edges overlaid
axes[0].imshow(img, cmap='gray')
axes[0].scatter(edge_coords[:, 1], edge_coords[:, 0], s=1, c='red', alpha=0.5)
axes[0].set_title('Detected Grey-White Edges')
axes[0].axis('off')

# K-Means result
axes[1].imshow(img, cmap='gray')
scatter_km = axes[1].scatter(edge_coords[:, 1], edge_coords[:, 0],
                             s=1, c=kmeans_labels, cmap='tab10', alpha=0.7)
axes[1].set_title(f'K-Means (k={kmeans.n_clusters})')
axes[1].axis('off')
plt.colorbar(scatter_km, ax=axes[1], shrink=0.6, label='Cluster')

# HDBSCAN result
axes[2].imshow(img, cmap='gray')
# Noise points (label -1) shown in grey, clusters in color
colors = hdbscan_labels.copy().astype(float)
colors[hdbscan_labels == -1] = np.nan
scatter_hdb = axes[2].scatter(edge_coords[:, 1], edge_coords[:, 0],
                              s=1, c=colors, cmap='tab10', alpha=0.7)
# Plot noise points separately
noise_mask = hdbscan_labels == -1
if noise_mask.any():
    axes[2].scatter(edge_coords[noise_mask, 1], edge_coords[noise_mask, 0],
                    s=1, c='lightgrey', alpha=0.3, label='Noise')
    axes[2].legend(markerscale=5, loc='lower right')
axes[2].set_title(f'HDBSCAN ({n_hdbscan_clusters} clusters)')
axes[2].axis('off')
plt.colorbar(scatter_hdb, ax=axes[2], shrink=0.6, label='Cluster')

plt.tight_layout()
plt.savefig(args.out, dpi=150)
print(f'Saved {args.out}')
if not args.no_show:
    plt.show()
