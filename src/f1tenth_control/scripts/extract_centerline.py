#!/usr/bin/env python3
"""Extract a closed map loop without filling obstacles; export x, y and yaw review waypoints."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, gaussian_filter1d, label, binary_dilation
from skimage.morphology import skeletonize
import networkx as nx
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def cycles(mask):
    sk = skeletonize(mask)
    g = nx.Graph()
    h, w = sk.shape
    for y, x in np.argwhere(sk):
        for dy, dx in ((0, 1), (1, -1), (1, 0), (1, 1)):
            yy, xx = int(y+dy), int(x+dx)
            if not (0 <= yy < h and 0 <= xx < w and sk[yy, xx]):
                continue
            # Prefer the orthogonal connection over a diagonal triangle shortcut.
            if dy and dx and (sk[y, xx] or sk[yy, x]):
                continue
            g.add_edge((int(y), int(x)), (yy, xx))
    out = []
    for c in nx.cycle_basis(g):
        p = np.asarray(c, dtype=float)[:, ::-1]  # x, row
        area = abs(np.sum(p[:, 0]*np.roll(p[:, 1], -1)-p[:, 1]*np.roll(p[:, 0], -1)))/2
        if len(c) >= 20:
            out.append((area, p))
    return sorted(out, key=lambda x: x[0], reverse=True)


def resample(p, spacing):
    closed = np.vstack([p, p[0]])
    seg = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    arc = np.r_[0, np.cumsum(seg)]
    count = max(30, int(np.ceil(arc[-1]/spacing)))
    u = np.arange(count)*arc[-1]/count
    return np.column_stack([np.interp(u, arc, closed[:, i]) for i in (0, 1)])


def clearance(p, blocked, resolution):
    """Exact point-to-closed-cell-square distances, with the image border blocked."""
    result = []
    for chunk in np.array_split(p, max(1, int(np.ceil(len(p)/128)))):
        delta = np.maximum(np.abs(chunk[:, None, :]-blocked[None, :, :])-.5, 0.)
        result.extend(np.sqrt(np.sum(delta*delta, axis=2)).min(axis=1)*resolution)
    return np.asarray(result)


def validate_loop(p, blocked, resolution):
    dense = resample(p, .005/resolution)
    values = clearance(dense, blocked, resolution)
    # Distance to obstacles is 1-Lipschitz: allow half the dense sample interval.
    gap = np.linalg.norm(np.roll(p, -1, axis=0)-p, axis=1).sum()*resolution/len(dense)
    return max(0., float(values.min()-gap/2)), dense, values


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('map_yaml')
    ap.add_argument('--output-dir', default='.')
    ap.add_argument('--remove-isolated-speckles', action='store_true', help='Explicitly treat isolated single occupied pixels surrounded by known free cells as mapping noise; preserve original map')
    ap.add_argument('--car-width', type=float, default=.35)
    ap.add_argument('--margin', type=float, default=.05)
    ap.add_argument('--direction', choices=['ccw', 'cw'], default='ccw')
    args = ap.parse_args()
    if args.car_width <= 0 or args.margin < 0:
        ap.error('car-width must be positive and margin nonnegative')
    source = Path(args.map_yaml).expanduser().resolve()
    meta = yaml.safe_load(source.read_text())
    if meta.get('mode', 'trinary') != 'trinary':
        raise ValueError('Only trinary map images are supported')
    image = np.asarray(Image.open(source.parent/meta['image']).convert('L'))
    resolution = float(meta['resolution'])
    if resolution <= 0:
        raise ValueError('Map resolution must be positive')
    origin = np.asarray(meta['origin'], dtype=float)
    probability = image.astype(float)/255. if meta.get('negate', 0) else 1-image.astype(float)/255.
    free = probability < float(meta.get('free_thresh', .196))
    original_free = free.copy()
    removed = []
    if args.remove_isolated_speckles:
        occupied = probability > float(meta.get('occupied_thresh', .65))
        labels, count = label(occupied, structure=np.ones((3, 3)))
        for number in range(1, count+1):
            component = labels == number
            if int(component.sum()) != 1:
                continue
            row, col = np.argwhere(component)[0]
            if row in (0, free.shape[0]-1) or col in (0, free.shape[1]-1):
                continue
            ring = binary_dilation(component, structure=np.ones((3, 3))) & ~component
            if np.all(original_free[ring]):
                free[component] = True
                removed.append([int(col), int(row)])
        image = image.copy()
        for col, row in removed:
            image[row, col] = 0 if meta.get('negate', 0) else 255
    # Unknown and occupied cells remain blocked. Never close/fill map obstacles.
    padded = np.pad(free, 1, constant_values=False)
    d = distance_transform_edt(padded)[1:-1, 1:-1]*resolution
    initial = cycles(free)
    if not initial:
        raise ValueError('No closed corridor loop exists in mapped free cells')
    reference_area = initial[0][0]
    chosen = initial[0][1]
    threshold = 0.
    # Erode toward the widest surviving loop, rejecting small loops around speckles.
    for radius in np.arange(.01, float(d.max())+.001, .01):
        candidates = cycles(free & (d >= radius))
        valid = [c for c in candidates if c[0] >= .5*reference_area]
        if not valid:
            break
        chosen = valid[0][1]
        threshold = float(radius)
    h, w = image.shape
    blocked = np.argwhere(~np.pad(free, 1, constant_values=False))[:, ::-1].astype(float)-1
    p = resample(chosen, .05/resolution)
    base_min, _, _ = validate_loop(p, blocked, resolution)
    smooth = gaussian_filter1d(p, sigma=1., axis=0, mode='wrap')
    for blend in (1., .5, .25, .125):
        trial = p*(1-blend)+smooth*blend
        value, _, _ = validate_loop(trial, blocked, resolution)
        if value >= base_min-.001:
            p = trial
            break
    # Convert pixel centers using YAML origin yaw, then choose explicit travel direction.
    local = np.column_stack([(p[:, 0]+.5)*resolution, (h-.5-p[:, 1])*resolution])
    yaw0 = origin[2]
    rotation = np.array([[np.cos(yaw0), -np.sin(yaw0)], [np.sin(yaw0), np.cos(yaw0)]])
    world = local@rotation.T+origin[:2]
    signed_area = np.sum(world[:, 0]*np.roll(world[:, 1], -1)-world[:, 1]*np.roll(world[:, 0], -1))
    if (signed_area > 0) != (args.direction == 'ccw'):
        p = p[::-1]; world = world[::-1]
    start = int(np.argmin(np.linalg.norm(world, axis=1)))
    p = np.roll(p, -start, axis=0); world = np.roll(world, -start, axis=0)
    minimum, dense, distances = validate_loop(p, blocked, resolution)
    required = args.car_width/2+args.margin
    clearance_ok = minimum >= required
    out = Path(args.output_dir).expanduser().resolve(); out.mkdir(parents=True, exist_ok=True)
    tangent = np.roll(world, -1, axis=0)-np.roll(world, 1, axis=0)
    angles = np.degrees(np.arctan2(tangent[:, 1], tangent[:, 0]))
    # Headerless CSV: x_m,y_m,yaw_deg. The controller manages speed separately.
    rows = np.column_stack([world, angles])
    rows = np.vstack([rows, rows[0]])
    with (out/'centerline_waypoints.csv').open('w', newline='') as f:
        csv.writer(f, lineterminator='\n').writerows(rows)
    original_blocked = np.argwhere(~np.pad(original_free, 1, constant_values=False))[:, ::-1].astype(float)-1
    original_minimum, _, _ = validate_loop(p, original_blocked, resolution)
    if args.remove_isolated_speckles:
        Image.fromarray(image).save(out/'car2_track_cleaned.pgm')
        cleaned_meta = dict(meta, image='car2_track_cleaned.pgm')
        (out/'car2_track_cleaned.yaml').write_text(yaml.safe_dump(cleaned_meta, sort_keys=False))
    report = dict(removed_single_pixel_obstacles_xy=removed, original_map_clearance_lower_bound_m=original_minimum, minimum_clearance_lower_bound_m=minimum, required_clearance_m=required,
                  clearance_check_passed=bool(clearance_ok), map_resolution_m=resolution,
                  waypoints=len(world), closed=True, direction=args.direction,
                  track_length_m=float(np.linalg.norm(np.roll(world, -1, axis=0)-world, axis=1).sum()),
                  csv_columns=['x_m', 'y_m', 'yaw_deg'], csv_has_header=False,
                  skeleton_erosion_threshold_m=threshold,
                  vehicle_validation='Not performed; width-only clearance does not check full vehicle footprint or steering limits')
    (out/'centerline_report.json').write_text(json.dumps(report, indent=2)+'\n')
    fig, ax = plt.subplots(figsize=(9, 9))
    # Plot in pixel coordinates so image and path cannot disagree on origin/flip/rotation.
    ax.imshow(image, cmap='gray', vmin=0, vmax=255, origin='upper')
    closed = np.vstack([p, p[0]])
    ax.plot(closed[:, 0], closed[:, 1], color='tab:blue', lw=1.8, label='Review centerline')
    bad = distances < required
    ax.scatter(dense[bad, 0], dense[bad, 1], s=4, c='red', label='Below requested clearance')
    if removed:
        removed_xy = np.asarray(removed)
        ax.scatter(removed_xy[:, 0], removed_xy[:, 1], marker='x', c='orange', s=40, label='Explicitly removed isolated noise')
    ax.plot(p[0, 0], p[0, 1], 'go', label='Start')
    ax.set_title(f'Closed loop: minimum clearance >= {minimum:.3f} m; required {required:.3f} m')
    ax.set_xlabel('Map pixel column'); ax.set_ylabel('Map pixel row'); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(out/'centerline_preview.png', dpi=150); plt.close(fig)
    print(json.dumps(report, indent=2))
    print('CSV columns: x_m,y_m,yaw_deg (no header, no speed). '+('Clearance check passed; vehicle validation still required.' if clearance_ok else 'Requested clearance NOT met. Do not drive this CSV.'))


if __name__ == '__main__':
    main()
