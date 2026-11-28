"""wavepacing 核心 API（仅使用 Python 标准库）。

压力曲线 ``p(w)`` 由控制点 ``(wave, pressure)`` 分段线性定义，波次坐标严格
递增、压力值单调不减；求值时对分段线性（含端点线性外推）结果钳制到
``[0.0, 1.0]``。

波次间隔是压力的仿射解析式::

    gap(w) = min_gap * (2 - p(w))

因此间隔随压力单调不增，且恒有 ``min_gap <= gap(w) <= 2 * min_gap``，不会
产生零间隔。

``total(n)`` 返回前 ``n`` 波间隔之和（刷怪时间预算），按每个线性区间上的
等差数列闭式求和，避免逐波累加的浮点漂移，满足 1e-12 的预算一致性。
"""

import bisect
import math

__all__ = [
    "WavePacing",
    "WavePacingError",
    "InvalidCurveError",
    "InvalidGapError",
    "InvalidWaveError",
]


class WavePacingError(ValueError):
    """波次节奏相关错误基类（仍是 ``ValueError``）。"""


class InvalidCurveError(WavePacingError):
    """压力曲线非法（点数不足、坐标非严格递增、压力非单调不减等）。"""


class InvalidGapError(WavePacingError):
    """最小间隔非法（非有限正数）。"""


class InvalidWaveError(WavePacingError):
    """波次参数非法（非有限实数、小于 1 等）。"""


def _is_finite_real(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


class WavePacing:
    def __init__(self, curve, min_gap):
        """根据压力曲线与最小间隔构造波次节奏。

        参数:
            curve: 至少两个 ``(wave, pressure)`` 控制点，wave 必须严格递增，
                pressure 必须单调不减；越界压力在求值时钳制到 [0, 1]。
            min_gap: 间隔下限，必须为有限正数，保证不出现零间隔。

        抛出:
            InvalidCurveError: 曲线形状/单调性非法。
            InvalidGapError: ``min_gap`` 非法。
        """
        if not isinstance(curve, (list, tuple)) or len(curve) < 2:
            raise InvalidCurveError(
                "curve must be a sequence of at least 2 (wave, pressure) points"
            )

        xs = []
        ys = []
        for point in curve:
            if not isinstance(point, (list, tuple)) or len(point) != 2:
                raise InvalidCurveError(
                    "each curve point must be a (wave, pressure) pair"
                )
            x, y = point
            if not _is_finite_real(x) or not _is_finite_real(y):
                raise InvalidCurveError(
                    "curve coordinates must be finite real numbers"
                )
            xs.append(float(x))
            ys.append(float(y))

        for i in range(1, len(xs)):
            if xs[i] <= xs[i - 1]:
                raise InvalidCurveError(
                    "curve wave coordinates must be strictly increasing"
                )
        for i in range(1, len(ys)):
            if ys[i] < ys[i - 1]:
                raise InvalidCurveError(
                    "curve pressure values must be non-decreasing"
                )

        if not _is_finite_real(min_gap) or float(min_gap) <= 0.0:
            raise InvalidGapError("min_gap must be a finite positive number")

        self._xs = xs
        self._ys = ys
        self._min_gap = float(min_gap)
        self._slopes = [
            (ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i])
            for i in range(len(xs) - 1)
        ]
        # 完整的分段断点：控制点 + 压力穿越 0/1 的钳制分界点（含外推段）。
        self._breaks = self._build_breaks()

    # ------------------------------------------------------------------ #
    # 构造辅助
    # ------------------------------------------------------------------ #
    def _build_breaks(self):
        xs, ys, slopes = self._xs, self._ys, self._slopes
        last = len(xs) - 2
        breaks = list(xs)
        for i, slope in enumerate(slopes):
            if slope == 0.0:
                continue
            # 第 i 段直线的有效定义域：首段向左无限外推，末段向右无限外推。
            left = -math.inf if i == 0 else xs[i]
            right = math.inf if i == last else xs[i + 1]
            for target in (0.0, 1.0):
                cross = xs[i] + (target - ys[i]) / slope
                if left < cross < right:
                    breaks.append(cross)
        breaks.sort()
        # 合并与控制点重合的钳制分界点。
        deduped = [breaks[0]]
        for b in breaks[1:]:
            if b != deduped[-1]:
                deduped.append(b)
        return deduped

    def _segment_index(self, w):
        """返回 w 所在（或外推所用）的线段下标。"""
        i = bisect.bisect_right(self._xs, w) - 1
        if i < 0:
            return 0
        if i >= len(self._xs) - 1:
            return len(self._xs) - 2
        return i

    def _raw_pressure(self, w):
        """分段线性压力（含外推），不做钳制。"""
        i = self._segment_index(w)
        return self._ys[i] + self._slopes[i] * (w - self._xs[i])

    def _gap_coeffs(self, seg):
        """未钳制线段上 gap(w) = A + B * w 的精确系数。"""
        s = self._slopes[seg]
        mg = self._min_gap
        return mg * (2.0 - self._ys[seg] + s * self._xs[seg]), -mg * s

    # ------------------------------------------------------------------ #
    # 参数校验
    # ------------------------------------------------------------------ #
    def _check_wave(self, wave):
        if not _is_finite_real(wave):
            raise InvalidWaveError("wave must be a finite real number")
        w = float(wave)
        if w < 1.0:
            raise InvalidWaveError("wave must be >= 1")
        return w

    # ------------------------------------------------------------------ #
    # 公开 API
    # ------------------------------------------------------------------ #
    def pressure(self, wave):
        """返回第 ``wave`` 波的压力值，钳制到 [0.0, 1.0] 的 float。"""
        w = self._check_wave(wave)
        p = self._raw_pressure(w)
        if p <= 0.0:
            return 0.0
        if p >= 1.0:
            return 1.0
        return float(p)

    def gap(self, wave):
        """返回第 ``wave`` 波的刷新间隔（float），不小于 ``min_gap``。"""
        w = self._check_wave(wave)
        p = self._raw_pressure(w)
        if p <= 0.0:
            p = 0.0
        elif p >= 1.0:
            p = 1.0
        return self._min_gap * (2.0 - p)

    def total(self, waves):
        """前 ``waves`` 波间隔之和（刷怪时间预算，float）。

        每个线性区间内的间隔构成等差数列，按
        ``m * (首项 + 末项) / 2`` 闭式累加；钳制区为常数区间。
        """
        if isinstance(waves, bool) or not isinstance(waves, (int, float)):
            raise InvalidWaveError("waves must be a positive integer")
        if not math.isfinite(waves):
            raise InvalidWaveError("waves must be a positive integer")
        if isinstance(waves, float) and not waves.is_integer():
            raise InvalidWaveError("waves must be a positive integer")
        n = int(waves)
        if n < 1:
            raise InvalidWaveError("waves must be >= 1")

        breaks = self._breaks
        mg = self._min_gap
        terms = []
        w = 1
        while w <= n:
            fw = float(w)
            j = bisect.bisect_right(breaks, fw)
            next_b = breaks[j] if j < len(breaks) else math.inf
            if math.isinf(next_b):
                end = n
            else:
                end = min(n, math.ceil(next_b) - 1)

            last_w = float(end)
            count = end - w + 1
            mid = fw if end == w else (fw + last_w) * 0.5
            raw_p = self._raw_pressure(mid)
            if raw_p <= 0.0:
                # 压力钳制为 0 的常数平台：gap 恒为 2 * min_gap。
                terms.append(2.0 * mg * count)
            elif raw_p >= 1.0:
                # 压力钳制为 1 的常数平台：gap 恒为 min_gap。
                terms.append(mg * count)
            else:
                # 线性区内间隔为等差数列，整数下标求和避免逐项舍入。
                a, b = self._gap_coeffs(self._segment_index(mid))
                idx_sum = (w + end) * count // 2
                terms.append(a * count + b * idx_sum)
            w = end + 1
        return float(math.fsum(terms))
