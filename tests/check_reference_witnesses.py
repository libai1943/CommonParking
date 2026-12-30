"""Check three sample-level limits with NumPy and SciPy. No solving or simulation.

Run from the repository root with python tests/check_reference_witnesses.py.
Optionally add --references PATH to compare with the receipts/references folder
re-exported from the same public trials. Indices in the output start at one.
These diagnostics do not change admission, contact flags or scores.
"""
import argparse
from hashlib import sha256
from io import BytesIO
from itertools import combinations
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.io import loadmat


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def read_mat(data):
    return loadmat(BytesIO(data), simplify_cells=True)


def records(root, references):
    evidence = root / 'results' / 'evidence'
    index = json.loads((evidence / 'portable_index.json').read_bytes())
    ledger = (root / 'results' / 'trials400.json').read_bytes()
    require(sha256(ledger).hexdigest() == index['trials_sha256'], 'Trial index mismatch')
    rows = {(r['planner'], r['case_id'], r['trial']): r for r in json.loads(ledger)}
    for planner, case in [('TDR_OBCA', 8), ('TDR_OBCA', 11), ('LIOM', 7)]:
        tag = f'{planner}_{case:02}_01'
        row = rows[planner, case, 1]
        with ZipFile(evidence / (planner + '.zip')) as z:
            data = z.read(tag + '.mat')
        digest = index['planners'][planner][tag]['mat_sha256']
        require(sha256(data).hexdigest() == digest, tag + ' portable MAT hash')
        result = read_mat(data)['result']
        require((result['planner'], result['case_id'], result['trial_seed']) ==
                (planner, case, row['seed']), tag + ' identity')
        require(row['open_pose_count'] == 400 and row['success'] and row['scored']
                and row['open_hit_count'] == row['closed_hit_count'] == 0, tag + ' ledger')
        # Both methods submit trajectory samples directly. Only the heading
        # branch may need unwrapping when these references are exported.
        q = result['trajectory']
        z = np.column_stack([q[k] for k in ('t', 'x', 'y', 'theta', 'v')])
        require(z.shape == (400, 5) and np.isfinite(z).all() and
                np.all(np.diff(z[:, 0]) > 0), tag + ' samples')
        z[:, 3] = np.unwrap(z[:, 3])
        if references:
            data = (references / (tag + '.mat')).read_bytes()
            f = read_mat(data)
            if 'reference' in f:
                require(sha256(data).hexdigest() == row['archive_sha256'], tag + ' archive hash')
                np.testing.assert_allclose(f['submitted'], z[:, 1:4], rtol=0, atol=1e-10)
                ref = f['reference']
            else:
                ref = f['q']
            z_ref = np.column_stack([ref[k] for k in ('t', 'x', 'y', 'theta', 'v')])
            np.testing.assert_allclose(z_ref, z, rtol=0, atol=1e-10)
        c = read_mat((root / 'cases' / f'Case{case:02}.mat').read_bytes())['caseData']
        yield tag, case, z, c


def footprint(poses, v):
    x, y, theta = poses.T
    front, rear, w = v['lw'] + v['lf'], -v['lr'], v['lb'] / 2
    dx, dy = np.array([rear, front, front, rear]), np.array([-w, -w, w, w])
    co, si = np.cos(theta)[:, None], np.sin(theta)[:, None]
    return np.stack((x[:, None] + co * dx - si * dy,
                     y[:, None] + si * dx + co * dy), axis=-1)


def faces(poly):
    # Unit normals of convex polygons, with interior n dot x <= b.
    edges = np.roll(poly, -1, axis=-2) - poly
    n = edges @ np.array([[0., -1.], [1., 0.]])
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    if np.mean(n * (poly.mean(axis=-2, keepdims=True) - poly)) > 0:
        n = -n
    return n, (n * poly).sum(axis=-1)


def all_separated(cars, obstacle):
    # A separating face of either convex polygon suffices.
    normals, offsets = faces(obstacle)
    outside = np.min(cars @ normals.T, axis=1) > offsets + 1e-12
    normals, offsets = faces(cars)
    opposite = np.min(normals @ obstacle.T, axis=2) > offsets + 1e-12
    return np.all(outside.any(axis=1) | opposite.any(axis=1))


def overlap_radius(car, obstacle):
    # Maximize r subject to n dot center + r <= b for both polygons.
    # At a vertex of this three-variable LP three independent faces bind.
    (u, a), (v, b) = faces(car), faces(obstacle)
    n, h = np.vstack((u, v)), np.r_[a, b]
    matrix = np.column_stack((n, np.ones(len(h))))
    best = -np.inf
    for triple in combinations(range(len(h)), 3):
        ids = list(triple)
        if abs(np.linalg.det(matrix[ids])) > 1e-12:
            center = np.linalg.solve(matrix[ids], h[ids])[:2]
            best = max(best, np.min(h - n @ center))
    return best


def body_bound(v, dt):
    # Conditional on exact endpoint poses at their assigned times. For
    # linear interpolation the error is bounded by max |second derivative|
    # times dt^2/8. A heading error d moves any body point by at most R |d|.
    speed, accel = v['vmax'] + .001, v['amax'] + .001
    phi, rate = v['phimax'] + .001, v['wmax'] + .001
    kappa = np.tan(phi) / v['lw']
    require(dt * speed * kappa < np.pi, 'Ambiguous turn')
    radius = np.hypot(max(v['lr'], v['lw'] + v['lf']), v['lb'] / 2)
    position = accel + speed**2 * kappa
    yaw = accel * kappa + speed * rate / (v['lw'] * np.cos(phi)**2)
    return (position + radius * yaw) * dt**2 / 8


def between_nodes(tag, case, z, c):
    node, obstacle, time = {8: (335, 5, 19.953733), 11: (43, 4, 2.460557)}[case]
    v = c['vehicle']
    cars = footprint(z[:, 1:4], v)
    polygons = []
    for ob in c['obstacle']['obs']:
        p = np.column_stack((ob['x'], ob['y']))
        if np.linalg.norm(p[-1] - p[0]) < 1e-12:
            p = p[:-1]
        require(all_separated(cars, p), tag + ' submitted overlap')
        polygons.append(p)
    left, right = z[node-1:node+1]
    require(left[0] < time < right[0], tag + ' interval')
    dt = right[0] - left[0]
    pose = left[1:4] + (right[1:4] - left[1:4]) * (time - left[0]) / dt
    radius = overlap_radius(footprint(pose[None, :], v)[0], polygons[obstacle-1])
    bound = body_bound(v, dt)
    require(radius > bound > 0, tag + ' overlap witness')
    print(f'{tag}  400 submitted poses clear, nodes {node}-{node+1}, {time:.6f} s, '
          f'obstacle {obstacle}, overlap inradius {1000*radius:.6f} mm, '
          f'conditional body displacement bound {1000*bound:.6f} mm')


def speed_envelope(tag, z, c):
    left, right = z[238:240]
    dt = right[0] - left[0]
    chord = np.linalg.norm(right[1:3] - left[1:3])
    # With exact endpoint speeds, integrate the upper envelope of |v|
    # bounded from both ends by the acceleration limit plus tolerance.
    a = c['vehicle']['amax'] + .001
    u, v = abs(left[4]), abs(right[4])
    split = (v - u + a*dt) / (2*a)
    require(0 <= split <= dt, tag + ' incompatible endpoint speeds')
    bound = u*split + v*(dt-split) + .5*a*(split**2 + (dt-split)**2)
    require(chord > bound + .002, tag + ' distance witness')
    print(f'{tag}  nodes 239-240, {dt:.9f} s, chord {chord:.9f} m, '
          f'speed-envelope integral {bound:.9f} m, excess {1000*(chord-bound):.6f} mm')


def check_exported_examples(root, references):
    """Check selected time-law witnesses only. No added admission criteria."""
    # Tuples give (one-based left index, fraction of next interval).
    overlap = {
        'AnytimePSRO_09_01': (251,.25), 'BOMP_01_01': (1029,0),
        'BOMP_02_01': (619,0), 'BOMP_06_01': (132,0), 'BiRRT_HC_02_08': (27838,0),
        'H_OBCA_01_01': (298,.5), 'H_OBCA_02_01': (274,.5), 'H_OBCA_08_01': (335,.5),
        'H_OBCA_09_01': (251,.5), 'H_OBCA_10_01': (154,.5), 'PointGap_09_01': (295,.5),
        'ReducedSeed_09_01': (250,.375), 'SuGlobal_09_01': (246,.25),
        'TDR_OBCA_02_01': (309,.5), 'TDR_OBCA_08_01': (335,.5),
        'TDR_OBCA_10_01': (39,.5), 'TDR_OBCA_11_01': (43,.5)}
    distance = {
        'GHATarget_03_01':317, 'GHATarget_06_01':20, 'GHATarget_11_01':333,
        'GearQP_01_01':202, 'GearQP_02_01':165, 'GearQP_08_01':249,
        'GearQP_09_01':122, 'GearQP_12_01':229, 'HuaTunnel_09_01':116,
        'LIOM_05_01':244, 'LIOM_06_01':363, 'LIOM_07_01':239, 'LIOM_09_01':256,
        'LIOM_10_01':214, 'LIOM_11_01':129, 'STC_09_01':125,
        'TDR_OBCA_09_01':346, 'TDR_OBCA_10_01':387}
    for tag in sorted(overlap.keys() | distance.keys()):
        data = read_mat((references / (tag+'.mat')).read_bytes())
        q = data['q'] if 'q' in data else data['reference']
        case = tag.rsplit('_', 2)[1]
        c = read_mat((root / 'cases' / f'Case{case}.mat').read_bytes())['caseData']
        v = c['vehicle']
        pos = np.column_stack((q['x'], q['y'], np.unwrap(q['theta'])))
        if tag in overlap:
            node, fraction = overlap[tag]
            pose = pos[node-1] + fraction*(pos[node] - pos[node-1])
            car = footprint(pose[None,:],v)[0]
            radii = []
            for ob in c['obstacle']['obs']:
                poly = np.column_stack((ob['x'], ob['y']))
                if np.linalg.norm(poly[0]-poly[-1]) < 1e-12:
                    poly = poly[:-1]
                radii.append(overlap_radius(car,poly))
            require(max(radii) > 0, tag+' reference overlap')
        if tag in distance:
            k = distance[tag]
            dt = q['t'][k]-q['t'][k-1]
            u,w = abs(q['v'][k-1:k+1])
            a = v['amax']+.001
            split = np.clip((w-u+a*dt)/(2*a),0,dt)
            bound = (u+.5*a*split)*split+(w+.5*a*(dt-split))*(dt-split)
            chord = np.linalg.norm(pos[k,:2]-pos[k-1,:2])
            require(chord-bound > .002, tag+' distance envelope')
    print(f'Checked {len(overlap)} reference overlaps and {len(distance)} distance examples. '
          f'{len(overlap.keys() & distance.keys())} appear in both sets.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('--references', type=Path)
    parser.add_argument('--examples',action='store_true',help='Also check both example lists using the full reference export')
    args = parser.parse_args()
    if args.examples and not args.references:
        parser.error('--examples requires --references')
    for tag, case, z, c in records(args.root, args.references):
        if case == 7:
            speed_envelope(tag, z, c)
        else:
            between_nodes(tag, case, z, c)
    print('All three ledger entries have zero tracked contact frames and a score.')
    if args.examples:
        check_exported_examples(args.root, args.references)


if __name__ == '__main__':
    main()
