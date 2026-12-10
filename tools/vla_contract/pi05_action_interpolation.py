"""固定 10 Hz 动作点的关节保形插值；夹爪及力矩维度保持线性。"""
import math

import numpy as np

from pi05_chunk_guard import JOINTS, numeric_chunk

INTERPOLATION_METHODS = ('linear', 'monotone_cubic')
ACTION_PERIOD_SECONDS = .1
ACTION_HORIZON_SECONDS = 1.6


class ActionInterpolator:
    """预计算分段三次系数，关节速度在节点连续且段内不越过两端值。"""
    def __init__(self, actions, state, method='linear'):
        if method not in INTERPOLATION_METHODS:
            raise ValueError('未知关节插值方式')
        actions, state = numeric_chunk(actions, state)
        self.method = method
        self.points = np.vstack((state, actions))
        self.delta = np.diff(self.points, axis=0)
        # 系数以段内归一化时间 u 表示；非关节维度的高阶项保持为零。
        self.c1 = self.delta.copy()
        self.c2 = np.zeros_like(self.delta)
        self.c3 = np.zeros_like(self.delta)
        if method == 'monotone_cubic':
            delta = self.delta[:, JOINTS]
            slopes = np.zeros((17, len(JOINTS)))
            before, after = delta[:-1], delta[1:]
            same_direction = ((before > 0) & (after > 0)) | ((before < 0) & (after < 0))
            # 等间隔 PCHIP 内点使用调和平均；平台或反向节点的导数取零。
            np.divide(2*before*after, before+after, out=slopes[1:-1], where=same_direction)
            for index, adjacent, neighbor in ((0, delta[0], delta[1]), (-1, delta[-1], delta[-2])):
                endpoint = (3*adjacent-neighbor)/2
                endpoint = np.where(endpoint*adjacent <= 0, 0., endpoint)
                slopes[index] = np.sign(adjacent)*np.minimum(abs(endpoint), 3*abs(adjacent))
            self.c1[:, JOINTS] = slopes[:-1]
            self.c2[:, JOINTS] = 3*delta-2*slopes[:-1]-slopes[1:]
            self.c3[:, JOINTS] = slopes[:-1]+slopes[1:]-2*delta

    def _segment(self, elapsed):
        if not math.isfinite(elapsed) or not 0 <= elapsed < ACTION_HORIZON_SECONDS:
            raise ValueError('动作块尚未开始或已经过期')
        scaled = elapsed/ACTION_PERIOD_SECONDS
        index = min(15, int(scaled))
        return index, scaled-index

    def position(self, elapsed):
        index, u = self._segment(elapsed)
        return self.points[index]+u*(self.c1[index]+u*(self.c2[index]+u*self.c3[index]))

    def velocity(self, elapsed):
        index, u = self._segment(elapsed)
        return (self.c1[index]+u*(2*self.c2[index]+3*u*self.c3[index]))/ACTION_PERIOD_SECONDS
