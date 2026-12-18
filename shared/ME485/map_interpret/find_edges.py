"""Laplacian edge detection on an occupancy-grid map image.

Usage (from any folder):
    python3 find_edges.py [--map PATH/TO/map.pgm] [--out result.png] [--no-show]

By default it reads map.pgm next to this script and writes edges_result.png
next to this script.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent

parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
parser.add_argument('--map', type=Path, default=HERE / 'map.pgm', help='map image to analyse')
parser.add_argument('--out', type=Path, default=HERE / 'edges_result.png', help='result image to write')
parser.add_argument('--no-show', action='store_true', help='save the figure without opening a window')
args = parser.parse_args()

# Load the map image in grayscale
img = cv2.imread(str(args.map), cv2.IMREAD_GRAYSCALE)
if img is None:
    raise SystemExit(f'Could not read map image: {args.map}')

# Apply Laplacian edge detection kernel directly on the original image using the built-in function
laplacian = cv2.Laplacian(img, cv2.CV_64F, ksize=3)
edges = np.absolute(laplacian)
# With ksize=3, the Laplacian kernel has diagonal weights of 2 and center of -8.
# Grey-white edges (|254-205|=49) produce values in multiples of 2*49=98,
# up to ~392 for a pixel surrounded by opposite values.
# Black-related edges (|205-0|=205, |254-0|=254) produce much higher values.
# Threshold to keep only grey-white magnitude edges.
edges_binary = np.where((edges >= 50) & (edges <= 450), 255, 0).astype(np.uint8)


# Apply the laplacian using a kernel and the filter2D function
# This matches the kernel used internally by cv2.Laplacian(ksize=3)
kernel = np.array([[2, 0, 2],
                   [0, -8, 0],
                   [2, 0, 2]], dtype=np.float32)
edges = cv2.filter2D(img, cv2.CV_64F, kernel)
edges = np.absolute(edges)

# Threshold to keep only grey-white magnitude edges.
# Grey-white edges produce values in multiples of 2*|254-205|=98,
# up to ~392. Black-related edges are 410+.
edges_binary = np.where((edges >= 50) & (edges <= 450), 255, 0).astype(np.uint8)



# Display results
fig, axes = plt.subplots(1, 3, figsize=(15, 5))

axes[0].imshow(img, cmap='gray')
axes[0].set_title('Original Map')
axes[0].axis('off')

axes[1].imshow(edges, cmap='gray')
axes[1].set_title('Laplacian Edges')
axes[1].axis('off')

axes[2].imshow(edges_binary, cmap='gray')
axes[2].set_title('Binary Edges (Grey-White Boundary)')
axes[2].axis('off')

plt.tight_layout()
plt.savefig(args.out, dpi=150)
if not args.no_show:
    plt.show()

print(f"Edge pixels found: {np.count_nonzero(edges_binary)}")
