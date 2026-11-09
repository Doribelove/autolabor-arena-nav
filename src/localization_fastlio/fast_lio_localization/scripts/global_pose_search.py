#!/usr/bin/env python3
"""Global geometric initialization: XY/yaw correlation followed by 3-D ICP.

No ROS dependency; input source is a cloud expressed in the current body frame.
The result maps that body-frame cloud into the prior map. This is an initializer,
not an alternative continuous localizer or vehicle controller.
"""
import math
import time
import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter
from scipy.signal import fftconvolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def voxel(points, leaf):
    points = np.asarray(points, dtype=np.float64)
    points = points[np.isfinite(points).all(axis=1)]
    _, indices = np.unique(np.floor(points/leaf).astype(np.int64), axis=0, return_index=True)
    return points[indices]


def normals(points):
    if len(points) < 30:
        raise ValueError('insufficient geometric points')
    distance, indices = cKDTree(points).query(points, k=16)
    neighbors = points[indices]
    centered = neighbors-neighbors.mean(axis=1)[:, None, :]
    values, vectors = np.linalg.eigh(np.einsum('nki,nkj->nij', centered, centered))
    planar = (values[:, 0] < .2*values[:, 1]) & (distance[:, -1] < 2.)
    return vectors[:, :, 0], planar


def structure(points):
    normal, planar = normals(points)
    vertical = planar & (np.abs(normal[:, 2]) < .35)
    if vertical.sum() < 50:
        raise ValueError('insufficient vertical structure for global XY/yaw search')
    return points[vertical]


def angle(x):
    return math.atan2(math.sin(x), math.cos(x))


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def fit(source, target):
    a, b = source.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((source-a).T@(target-b))
    r = vt.T@u.T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = vt.T@u.T
    return r, b-r@a


def icp(source, target, tree, transform, stages=((1.5, 20), (.7, 25), (.4, 15)), target_normals=None):
    t = transform.copy()
    for maximum, count in stages:
        for _ in range(count):
            aligned = source@t[:3, :3].T+t[:3, 3]
            distance, indices = tree.query(aligned, distance_upper_bound=maximum)
            keep = np.isfinite(distance)
            if keep.sum() < 50:
                break
            # Trim the worst correspondences without letting rejected points
            # disappear from the final full-source overlap evaluation.
            limit = min(maximum, np.percentile(distance[keep], 85))
            keep &= distance <= limit
            r, shift = fit(aligned[keep], target[indices[keep]])
            t[:3, 3] = r@t[:3, 3]+shift
            t[:3, :3] = r@t[:3, :3]
            if np.linalg.norm(shift) < 1e-4 and np.linalg.norm(r-np.eye(3)) < 1e-4:
                break
    # Point-to-plane refinement reduces the grid-sampling bias of point-to-point
    # ICP on planar walls. Damped least squares leaves unobservable axes alone.
    if target_normals is not None:
        for _ in range(12):
            aligned = source@t[:3, :3].T+t[:3, 3]
            distance, indices = tree.query(aligned)
            n = target_normals[indices]
            keep = (distance < .5) & (np.linalg.norm(n, axis=1) > .5)
            if keep.sum() < 50: break
            a, b, n = aligned[keep], target[indices[keep]], n[keep]
            center = a.mean(axis=0)
            residual = np.sum((a-b)*n, axis=1)
            weight = np.sqrt(np.minimum(1., .1/np.maximum(np.abs(residual), 1e-9)))
            j = np.column_stack((np.cross(a-center, n), n))*weight[:, None]
            delta = np.linalg.lstsq(j, -residual*weight, rcond=1e-3)[0]
            if np.linalg.norm(delta[:3]) > .15 or np.linalg.norm(delta[3:]) > .5: break
            r = Rotation.from_rotvec(delta[:3]).as_matrix()
            shift = center-r@center+delta[3:]
            t[:3, 3] = r@t[:3, 3]+shift
            t[:3, :3] = r@t[:3, :3]
            if np.linalg.norm(delta) < 1e-5: break
    aligned = source@t[:3, :3].T+t[:3, 3]
    distance, _ = tree.query(aligned)
    inside = distance < .5
    overlap = float(inside.mean())
    rmse = float(np.sqrt(np.mean(distance[inside]**2))) if inside.any() else 1e9
    score = float(np.exp(-.5*(distance/.3)**2).mean())
    return dict(transform=t, overlap=overlap, rmse=rmse, score=score,
                inliers=int(inside.sum()), source_points=len(source))


class GlobalPoseSearch:
    def __init__(self, prior, resolution=.3, angular_step_deg=5., candidates=24):
        self.prior = voxel(prior, .3)
        self.vertical = structure(self.prior)
        self.tree = cKDTree(self.prior)
        n, planar = normals(self.prior)
        self.normals = n*planar[:, None]
        self.resolution = resolution
        self.step = math.radians(angular_step_deg)
        self.candidates = candidates
        self.origin = np.floor(self.vertical[:, :2].min(axis=0)/resolution)*resolution-2.
        shape = np.ceil((self.vertical[:, :2].max(axis=0)-self.origin+2.)/resolution).astype(int)+1
        if int(np.prod(shape)) > 4000000:
            raise ValueError('prior too large for configured correlation grid')
        occupied = np.zeros(shape[::-1], dtype=bool)
        cells = np.rint((self.vertical[:, :2]-self.origin)/resolution).astype(int)
        occupied[cells[:, 1], cells[:, 0]] = True
        distance = distance_transform_edt(~occupied)*resolution
        self.field = np.exp(-.5*(distance/.45)**2).astype(np.float32)

    def search(self, cloud, progress=None):
        started = time.monotonic()
        source = voxel(cloud, .2)
        source = source[(np.linalg.norm(source[:, :2], axis=1) < 30.) &
                        (np.linalg.norm(source, axis=1) > .6)]
        vertical = structure(source)
        # Each structural XY cell gets one vote, preventing tall walls from
        # dominating just because they contain more height samples.
        r = self.resolution
        half = int(np.ceil(np.linalg.norm(vertical[:, :2], axis=1).max()/r))+2
        peaks = []
        for yaw in np.arange(-math.pi, math.pi, self.step):
            xy = vertical@rotation(yaw).T
            cells = np.rint(xy[:, :2]/r).astype(int)+half
            kernel = np.zeros((2*half+1, 2*half+1), np.float32)
            kernel[cells[:, 1], cells[:, 0]] = 1.
            score = fftconvolve(self.field, kernel[::-1, ::-1], mode='same')/kernel.sum()
            maxima = score == maximum_filter(score, size=7)
            ys, xs = np.where(maxima)
            best = np.argsort(score[ys, xs])[-8:]
            for i in best:
                peaks.append((float(score[ys[i], xs[i]]), self.origin[0]+xs[i]*r,
                              self.origin[1]+ys[i]*r, float(yaw)))
        candidates = []
        for p in sorted(peaks, reverse=True):
            if all(math.hypot(p[1]-q[1], p[2]-q[2]) > 2. or
                   abs(angle(p[3]-q[3])) > math.radians(20) for q in candidates):
                candidates.append(p)
            if len(candidates) >= self.candidates:
                break
        if progress: progress('REFINING', dict(candidates=candidates, elapsed_s=time.monotonic()-started))
        refined = []
        for rank, p in enumerate(candidates):
            best = None
            for z in (-3., -1.5, 0., 1.5, 3.):
                t = np.eye(4); t[:3, :3] = rotation(p[3]); t[:3, 3] = [p[1], p[2], z]
                result = icp(source, self.prior, self.tree, t, target_normals=self.normals)
                if best is None or result['score'] > best['score']:
                    best = result
            best['coarse_score'] = p[0]
            refined.append(best)
            if progress: progress('CANDIDATE', dict(rank=rank, overlap=best['overlap'],
                rmse=best['rmse'], score=best['score'], xyz=best['transform'][:3, 3].tolist()))
        refined.sort(key=lambda v: -v['score'])
        distinct = []
        for item in refined:
            t = item['transform']; yaw = math.atan2(t[1, 0], t[0, 0])
            if all(np.linalg.norm(t[:2, 3]-q['transform'][:2, 3]) > 1. or
                   abs(angle(yaw-math.atan2(q['transform'][1, 0], q['transform'][0, 0]))) > .2 for q in distinct):
                distinct.append(item)
        best = distinct[0]
        second = distinct[1]['score'] if len(distinct) > 1 else 0.
        best['margin'] = best['score']-second
        best['accepted'] = bool(best['overlap'] >= .65 and best['rmse'] <= .28 and
                                best['score'] >= .5 and best['margin'] >= .05)
        return dict(best=best, candidates=distinct, elapsed_s=time.monotonic()-started,
                    input_points=len(source), vertical_points=len(vertical))
