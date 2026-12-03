#!/usr/bin/env python3
import sys
import csv
import yaml
import cv2
import numpy as np
from PIL import Image
from scipy.ndimage import label
from skimage.morphology import skeletonize, remove_small_holes
import matplotlib.pyplot as plt

def prune_skeleton(skel, max_iterations=45):
    skel = skel.copy().astype(np.uint8)
    kernel = np.array([[1, 1, 1],
                       [1, 10, 1],
                       [1, 1, 1]], dtype=np.uint8)
    for _ in range(max_iterations):
        endpoints = (cv2.filter2D(skel, -1, kernel) == 11).astype(np.uint8)
        if not np.any(endpoints):
            break
        skel = cv2.subtract(skel, endpoints)
    return skel

def trace_skeleton_loop(skel):
    ys, xs = np.where(skel > 0)
    pts = np.column_stack([xs, ys]).astype(float)
    n = len(pts)
    visited = np.zeros(n, dtype=bool)
    order = [int(np.argmax(pts[:, 0]))]
    visited[order[0]] = True
    for _ in range(n - 1):
        rem = np.where(~visited)[0]
        dists = np.linalg.norm(pts[rem] - pts[order[-1]], axis=1)
        bi = int(np.argmin(dists))
        if dists[bi] > 4.5:
            break
        nxt = int(rem[bi])
        visited[nxt] = True
        order.append(nxt)
    return pts[order]

def extract_clean_centerline(yaml_file='track_map.yaml', output_csv='centerline_waypoints.csv'):
    try:
        with open(yaml_file, 'r') as f:
            meta = yaml.safe_load(f)
    except FileNotFoundError:
        print(f"Error: Map metadata file {yaml_file} not found.")
        return

    res = meta['resolution']
    origin = meta['origin']
    img_path = meta['image']
    img_arr = np.array(Image.open(img_path).convert('L'))

    free = (img_arr > 235).astype(np.uint8) * 255
    free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (17, 17)))
    free = remove_small_holes(free.astype(bool), max_size=25)
    lbl, num = label(free)
    if num == 0:
        print("Error: No valid track corridor detected.")
        return
    free = (lbl == (int(np.argmax(np.bincount(lbl.flat)[1:])) + 1))

    skeleton = skeletonize(free).astype(np.uint8)
    clean_skel = prune_skeleton(skeleton, max_iterations=45)
    ordered = trace_skeleton_loop(clean_skel)
    if len(ordered) < 20:
        print("Error: Extracted skeleton too short.")
        return

    step = max(1, len(ordered) // 200)
    sampled = ordered[::step]

    h, w = img_arr.shape
    wx = origin[0] + sampled[:, 0] * res
    wy = origin[1] + (h - 1 - sampled[:, 1]) * res
    win = 7
    sx = np.convolve(np.pad(wx, win // 2, mode='wrap'), np.ones(win) / win, mode='valid')
    sy = np.convolve(np.pad(wy, win // 2, mode='wrap'), np.ones(win) / win, mode='valid')

    start_idx = int(np.argmin(np.hypot(sx, sy)))
    sx = np.roll(sx, -start_idx)
    sy = np.roll(sy, -start_idx)
    if len(sx) > 3 and (sx[2] - sx[0]) < 0.0:
        sx = np.concatenate([[sx[0]], sx[1:][::-1]])
        sy = np.concatenate([[sy[0]], sy[1:][::-1]])

    sx = np.append(sx, sx[0])
    sy = np.append(sy, sy[0])

    dx = np.gradient(sx)
    dy = np.gradient(sy)
    yaws_deg = np.degrees(np.arctan2(dy, dx))
    velocities = np.full_like(sx, 1.5)

    with open(output_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        for x, y, deg, v in zip(sx, sy, yaws_deg, velocities):
            writer.writerow([round(x, 4), round(y, 4), round(deg, 2), round(v, 2)])

    print(f"Centerline waypoints saved to {output_csv}")

    plt.figure(figsize=(10, 8))
    plt.imshow(img_arr, cmap='gray', extent=[origin[0], origin[0] + w * res, origin[1], origin[1] + h * res])
    plt.plot(sx, sy, 'r-', linewidth=2, label='Centerline')
    plt.plot(sx[0], sy[0], 'go', markersize=10, label='Start')
    plt.title('Extracted Track Centerline')
    plt.xlabel('X [m]')
    plt.ylabel('Y [m]')
    plt.legend()
    plt.savefig('centerline_preview.png', dpi=150)
    print("Preview figure saved to centerline_preview.png")

if __name__ == '__main__':
    map_yaml = sys.argv[1] if len(sys.argv) > 1 else 'track_map.yaml'
    extract_clean_centerline(yaml_file=map_yaml)
