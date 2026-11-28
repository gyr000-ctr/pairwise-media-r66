"""cooldownmap 核心 API（仅使用 Python 标准库）。

设计要点
========
- 时间轴：每次 tick 以 ``now += dt * scale`` 累积"缩放后时间"，每个恢复层
  记录绝对就绪时刻 ``ready_at``，剩余时间即 ``ready_at - now``。相比逐次
  递减，绝对时间戳不会累积浮点漂移，与解析式
  ``cd - Σ(dt_i * scale_i)`` 为同序浮点运算，误差远小于 1e-9。
- 多充能：每个技能维护一个按就绪时刻升序的 deque，各层独立恢复；可用层数
  恒为 ``最大层数 - 恢复中层数``，结构上不可能溢出上限。
- 性能：全局最小堆汇总所有待就绪事件，无层就绪时单次 tick 仅 O(1) 堆顶
  比较，10 万次 tick 远低于 300 ms。
- 冷却缩减乘算：``effective = base_cd * (1 - cdr)``，cdr 必须 < 1，并对
  极端浮点情况设置非零下界，有效冷却绝不允许为 0。
- 非法参数抛出可区分的异常类型（均为 ValueError 子类）。
"""

import heapq
import math
import sys
from collections import deque

__all__ = [
    "CooldownMap",
    "CooldownError",
    "InvalidChargesError",
    "InvalidCooldownError",
    "InvalidReductionError",
    "InvalidTickError",
]


class CooldownError(ValueError):
    """冷却模块参数错误的公共基类（本身仍是 ValueError）。"""


class InvalidChargesError(CooldownError):
    """非法充能层数：必须为正整数。"""


class InvalidCooldownError(CooldownError):
    """非法基础冷却：必须为有限正数。"""


class InvalidReductionError(CooldownError):
    """非法冷却缩减：必须为有限值且严格小于 1.0。"""


class InvalidTickError(CooldownError):
    """非法 tick 参数：dt 与 scale 必须为有限非负数。"""


def _is_finite_number(value):
    """有限的 int/float（排除 bool 与 nan/inf）。"""
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


class CooldownMap:
    """多充能、带时间缩放与乘算冷却缩减的技能冷却表。"""

    def __init__(self, charges, base_cd, cdr):
        # ---- 参数校验：非法层数 / 冷却 / 缩减分别抛出可区分异常 ----
        if isinstance(charges, bool) or not isinstance(charges, int) or charges <= 0:
            raise InvalidChargesError(
                f"charges 必须为正整数，收到 {charges!r}"
            )
        if not _is_finite_number(base_cd) or base_cd <= 0:
            raise InvalidCooldownError(
                f"base_cd 必须为有限正数，收到 {base_cd!r}"
            )
        if not _is_finite_number(cdr) or cdr >= 1.0:
            raise InvalidReductionError(
                f"cdr 必须为有限值且严格小于 1.0，收到 {cdr!r}"
            )

        # ---- 乘算冷却缩减 + 非零下界 ----
        effective = float(base_cd) * (1.0 - float(cdr))
        if not effective > 0.0:
            # 仅在极端浮点舍入到 0 时触发，保证有效冷却永不为 0
            effective = sys.float_info.min

        self._max_charges = charges
        self._cd = effective
        self._now = 0.0
        self._seq = 0
        self._pending = {}   # name -> deque[ready_at, ...]（升序）
        self._heap = []      # (ready_at, seq, name)，全局最早就绪事件

    # ------------------------------------------------------------------
    def use(self, name):
        """消耗一层充能。

        成功返回 True；所有层均在恢复中（无可用充能）时返回 False，且
        不改变任何状态。
        """
        queue = self._pending.get(name)
        if queue is None:
            queue = deque()
            self._pending[name] = queue
        if len(queue) >= self._max_charges:
            return False

        ready_at = self._now + self._cd
        queue.append(ready_at)
        self._seq += 1
        heapq.heappush(self._heap, (ready_at, self._seq, name))
        return True

    # ------------------------------------------------------------------
    def tick(self, dt, scale=1.0):
        """按固定步长推进冷却。

        dt 为真实时间步长，scale 为时间缩放系数；内部累积缩放后时间
        ``now += dt * scale``，与原时间轴的积分完全一致。返回 self 以
        支持链式调用。
        """
        if not _is_finite_number(dt) or dt < 0.0:
            raise InvalidTickError(f"dt 必须为有限非负数，收到 {dt!r}")
        if not _is_finite_number(scale) or scale < 0.0:
            raise InvalidTickError(
                f"scale 必须为有限非负数，收到 {scale!r}"
            )

        self._now += float(dt) * float(scale)
        now = self._now

        # 弹出所有已就绪的恢复层；堆顶未就绪则本次 tick 为 O(1)
        heap = self._heap
        while heap and heap[0][0] <= now:
            _, _, name = heapq.heappop(heap)
            self._pending[name].popleft()
        return self

    # ------------------------------------------------------------------
    def remaining(self, name):
        """返回最早一个恢复层距就绪的剩余缩放时间（float），已满为 0.0。"""
        queue = self._pending.get(name)
        if not queue:
            return 0.0
        remaining = queue[0] - self._now
        return remaining if remaining > 0.0 else 0.0

    # ------------------------------------------------------------------
    def charges(self, name=None):
        """查询充能层数（int）。

        不传 name 时返回该表的最大充能层数；传入 name 时返回该技能
        当前可用层数（恢复中的层不计入，且永远不会超过上限）。
        """
        if name is None:
            return self._max_charges
        queue = self._pending.get(name)
        in_progress = len(queue) if queue is not None else 0
        return self._max_charges - in_progress
