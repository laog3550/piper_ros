"""放盒释放后的工具退出距离；只计算基座系几何，不识别桌面或盒体。"""
import numpy as np

from pi05_pregrasp_motion import flange_transform, TOOL_OFFSET_MM


def tool_segment(joints):
    matrix = flange_transform(joints)
    flange = matrix[:3, 3]
    return np.array([flange, flange + TOOL_OFFSET_MM * matrix[:3, 2]])


def segment_distance(first, second):
    """两条有限线段的最短距离，含平行、交叉和退化情形。"""
    first, second = np.asarray(first, float), np.asarray(second, float)
    if first.shape != (2, 3) or second.shape != (2, 3) or not all(
            np.isfinite(v).all() for v in (first, second)):
        raise ValueError('退出距离需要两条有限的三维工具线段')
    u, v, w = first[1] - first[0], second[1] - second[0], first[0] - second[0]
    aa, bb, cc, dd, ee = np.dot(u, u), np.dot(u, v), np.dot(v, v), np.dot(u, w), np.dot(v, w)
    candidates = []
    for point in first:
        fraction = np.clip(np.dot(point - second[0], v) / cc, 0., 1.) if cc > 1e-12 else 0.
        candidates.append(np.linalg.norm(point - second[0] - fraction * v))
    for point in second:
        fraction = np.clip(np.dot(point - first[0], u) / aa, 0., 1.) if aa > 1e-12 else 0.
        candidates.append(np.linalg.norm(point - first[0] - fraction * u))
    determinant = aa * cc - bb * bb
    if determinant > 1e-12 * max(1., aa * cc):
        s, t = (bb * ee - cc * dd) / determinant, (aa * ee - bb * dd) / determinant
        if 0. <= s <= 1. and 0. <= t <= 1.:
            candidates.append(np.linalg.norm(w + s * u - t * v))
    return float(min(candidates))


def retreat_distance(anchor, current):
    # 实测与已发指令均须退出；避免仅指令走远而实际工具仍留在原接触位置。
    return min(segment_distance(a, b) for a in anchor for b in current)
