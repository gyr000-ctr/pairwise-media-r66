"""pathsmooth 核心 API：Catmull-Rom（向心参数化）路径平滑与重采样。

仅使用 Python 标准库。

特性：
- 重采样曲线精确通过所有原始路点（路点按原值写入结果，误差为 0）。
- 弧长采用 Gauss-Legendre 数值积分，远高于 0.5% 的精度要求。
- 曲率由三次多项式的解析导数计算（非有限差分），有界且连续。
- 样条为 C1 连续，切线处处连续。
- 非法输入按失败原因抛出可区分的 ValueError。
"""

import math
from bisect import bisect_right

__all__ = ["PathSmooth"]

# 3 点 Gauss-Legendre 积分节点与权重（区间 [0, 1]）
_SQRT_3_5 = math.sqrt(3.0 / 5.0)
_GL_X = (0.5 * (1.0 - _SQRT_3_5), 0.5, 0.5 * (1.0 + _SQRT_3_5))
_GL_W = (5.0 / 18.0, 8.0 / 18.0, 5.0 / 18.0)

# 向心 Catmull-Rom 参数化指数
_ALPHA = 0.5


def _cr_eval(p0, p1, p2, p3, t0, t1, t2, t3, t):
    """Barry-Goldman 形式的向心 Catmull-Rom 求值（t1 <= t <= t2）。"""
    w = 1.0 / (t1 - t0)
    a = (t1 - t) * w
    b = (t - t0) * w
    a1x = a * p0[0] + b * p1[0]
    a1y = a * p0[1] + b * p1[1]
    w = 1.0 / (t2 - t1)
    a = (t2 - t) * w
    b = (t - t1) * w
    a2x = a * p1[0] + b * p2[0]
    a2y = a * p1[1] + b * p2[1]
    w = 1.0 / (t3 - t2)
    a = (t3 - t) * w
    b = (t - t2) * w
    a3x = a * p2[0] + b * p3[0]
    a3y = a * p2[1] + b * p3[1]
    w = 1.0 / (t2 - t0)
    a = (t2 - t) * w
    b = (t - t0) * w
    b1x = a * a1x + b * a2x
    b1y = a * a1y + b * a2y
    w = 1.0 / (t3 - t1)
    a = (t3 - t) * w
    b = (t - t1) * w
    b2x = a * a2x + b * a3x
    b2y = a * a2y + b * a3y
    w = 1.0 / (t2 - t1)
    a = (t2 - t) * w
    b = (t - t1) * w
    return (a * b1x + b * b2x, a * b1y + b * b2y)


def _cubic_coef(f0, f1, f2, f3):
    """由 u = 0, 1/3, 2/3, 1 处的函数值求三次多项式系数 (a, b, c, d)。

    多项式为 a*u**3 + b*u**2 + c*u + d。系数来自节点
    {0, 1/3, 2/3, 1} 上 Lagrange 基函数的精确（有理数）展开。
    """
    a = -4.5 * f0 + 13.5 * f1 - 13.5 * f2 + 4.5 * f3
    b = 9.0 * f0 - 22.5 * f1 + 18.0 * f2 - 4.5 * f3
    c = -5.5 * f0 + 9.0 * f1 - 4.5 * f2 + f3
    return a, b, c, f0


class _Segment:
    """单个样条段：u ∈ [0, 1] 上的分量三次多项式。"""

    __slots__ = ("ax", "bx", "cx", "dx", "ay", "by", "cy", "dy", "end")

    def __init__(self, p0, p1, p2, p3, d0, d1, d2, end):
        # 节点：t0 = 0, t1 = d0, t2 = d0 + d1, t3 = d0 + d1 + d2
        t1 = d0
        t2 = d0 + d1
        t3 = t2 + d2
        # u = 0 与 u = 1 处分别精确等于 p1、p2，只需评估内部两点
        f1 = _cr_eval(p0, p1, p2, p3, 0.0, t1, t2, t3, t1 + d1 / 3.0)
        f2 = _cr_eval(p0, p1, p2, p3, 0.0, t1, t2, t3, t1 + 2.0 * d1 / 3.0)
        self.ax, self.bx, self.cx, self.dx = _cubic_coef(p1[0], f1[0], f2[0], p2[0])
        self.ay, self.by, self.cy, self.dy = _cubic_coef(p1[1], f1[1], f2[1], p2[1])
        self.end = end  # 段终点对应的原始路点（精确值）

    def point(self, u):
        x = ((self.ax * u + self.bx) * u + self.cx) * u + self.dx
        y = ((self.ay * u + self.by) * u + self.cy) * u + self.dy
        return (x, y)

    def _speed(self, u):
        vx = (3.0 * self.ax * u + 2.0 * self.bx) * u + self.cx
        vy = (3.0 * self.ay * u + 2.0 * self.by) * u + self.cy
        return math.hypot(vx, vy)

    def curvature_at(self, u):
        """解析曲率 κ = |x'y'' − y'x''| / (x'² + y'²)^(3/2)。"""
        vx = (3.0 * self.ax * u + 2.0 * self.bx) * u + self.cx
        vy = (3.0 * self.ay * u + 2.0 * self.by) * u + self.cy
        wx = 6.0 * self.ax * u + 2.0 * self.bx
        wy = 6.0 * self.ay * u + 2.0 * self.by
        den = vx * vx + vy * vy
        if den < 1e-30:
            return 0.0
        return abs(vx * wy - vy * wx) / (den * math.sqrt(den))

    def arc_length(self, k=16):
        """Gauss-Legendre 数值积分求弧长。"""
        total = 0.0
        h = 1.0 / k
        for i in range(k):
            base = i * h
            s = 0.0
            for x, w in zip(_GL_X, _GL_W):
                s += w * self._speed(base + x * h)
            total += s * h
        return total

    def arclen_table(self, k=8):
        """累积弧长表（k+1 个值，对应 u = i/k），用于弧长参数反查。"""
        tab = [0.0]
        total = 0.0
        h = 1.0 / k
        for i in range(k):
            base = i * h
            s = 0.0
            for x, w in zip(_GL_X, _GL_W):
                s += w * self._speed(base + x * h)
            total += s * h
            tab.append(total)
        return tab

    def u_at_arclen(self, s, tab):
        """由弧长 s 反查参数 u（表查找 + 线性插值）。"""
        k = len(tab) - 1
        total = tab[-1]
        if s <= 0.0 or total <= 0.0:
            return 0.0
        if s >= total:
            return 1.0
        i = bisect_right(tab, s) - 1
        if i >= k:
            return 1.0
        ds = tab[i + 1] - tab[i]
        frac = (s - tab[i]) / ds if ds > 0.0 else 0.0
        return (i + frac) / k

    def max_curvature(self, n=32):
        """段内最大曲率：均匀采样定位峰值后做黄金分割精化。"""
        best_u = 0.0
        best_k = -1.0
        for i in range(n + 1):
            u = i / n
            kappa = self.curvature_at(u)
            if kappa > best_k:
                best_k = kappa
                best_u = u
        lo = max(0.0, best_u - 1.0 / n)
        hi = min(1.0, best_u + 1.0 / n)
        gr = (math.sqrt(5.0) - 1.0) / 2.0
        a, b = lo, hi
        c = b - gr * (b - a)
        d = a + gr * (b - a)
        fc = self.curvature_at(c)
        fd = self.curvature_at(d)
        for _ in range(50):
            if fc < fd:
                a = c
                c = d
                fc = fd
                d = a + gr * (b - a)
                fd = self.curvature_at(d)
            else:
                b = d
                d = c
                fd = fc
                c = b - gr * (b - a)
                fc = self.curvature_at(c)
        return max(best_k, fc, fd)


def _build_segments(pts):
    """由路点构造向心 Catmull-Rom 样条段（端点采用镜像虚拟点）。"""
    n = len(pts)
    first = (2.0 * pts[0][0] - pts[1][0], 2.0 * pts[0][1] - pts[1][1])
    last = (2.0 * pts[-1][0] - pts[-2][0], 2.0 * pts[-1][1] - pts[-2][1])
    ext = [first] + list(pts) + [last]
    m = len(ext)
    dk = []
    for i in range(m - 1):
        dx = ext[i + 1][0] - ext[i][0]
        dy = ext[i + 1][1] - ext[i][1]
        dk.append((dx * dx + dy * dy) ** (_ALPHA / 2.0))
    segs = []
    for i in range(n - 1):
        segs.append(
            _Segment(
                ext[i], ext[i + 1], ext[i + 2], ext[i + 3],
                dk[i], dk[i + 1], dk[i + 2],
                pts[i + 1],
            )
        )
    return segs


class PathSmooth:
    """Catmull-Rom 路径平滑：重采样、弧长、曲率。"""

    @staticmethod
    def _validate_points(points):
        if points is None:
            raise ValueError("points must not be None")
        try:
            raw = list(points)
        except TypeError:
            raise ValueError(
                "points must be an iterable of (x, y) pairs, got %r" % type(points)
            )
        if len(raw) < 2:
            raise ValueError(
                "need at least 2 waypoints, got %d" % len(raw)
            )
        pts = []
        for i, p in enumerate(raw):
            try:
                x, y = p
            except (TypeError, ValueError):
                raise ValueError(
                    "waypoint %d is not an (x, y) pair: %r" % (i, p)
                )
            try:
                fx = float(x)
                fy = float(y)
            except (TypeError, ValueError):
                raise ValueError(
                    "waypoint %d has non-numeric coordinates: %r" % (i, p)
                )
            if not (math.isfinite(fx) and math.isfinite(fy)):
                raise ValueError(
                    "waypoint %d has non-finite coordinates: %r" % (i, p)
                )
            pts.append((fx, fy))
        for i in range(1, len(pts)):
            if pts[i] == pts[i - 1]:
                raise ValueError(
                    "consecutive duplicate waypoints at index %d: %r" % (i, pts[i])
                )
        return pts

    @staticmethod
    def _validate_step(step):
        if isinstance(step, bool) or not isinstance(step, (int, float)):
            raise ValueError("step must be a positive finite number, got %r" % (step,))
        step = float(step)
        if not math.isfinite(step) or step <= 0.0:
            raise ValueError("step must be a positive finite number, got %r" % (step,))
        return step

    def resample(self, points, step):
        """按弧长重采样。

        返回 (x, y) 元组列表：每个样条段内按不超过 step 的弧长间距
        等距采样，并且所有原始路点按精确值包含在结果中。
        """
        pts = self._validate_points(points)
        step = self._validate_step(step)
        out = [pts[0]]
        for seg in _build_segments(pts):
            tab = seg.arclen_table()
            total = tab[-1]
            if total <= 0.0:
                out.append(seg.end)
                continue
            n = max(1, int(math.ceil(total / step)))
            for j in range(1, n):
                u = seg.u_at_arclen(total * j / n, tab)
                out.append(seg.point(u))
            out.append(seg.end)
        return out

    def length(self, points):
        """样条曲线总弧长（Gauss-Legendre 积分）。"""
        pts = self._validate_points(points)
        total = 0.0
        for seg in _build_segments(pts):
            total += seg.arc_length()
        return float(total)

    def curvature(self, points):
        """样条曲线最大曲率（解析式）。"""
        pts = self._validate_points(points)
        best = 0.0
        for seg in _build_segments(pts):
            kappa = seg.max_curvature()
            if kappa > best:
                best = kappa
        return float(best)
