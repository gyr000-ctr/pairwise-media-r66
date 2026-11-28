"""formationmove 核心 API（仅标准库）。

三类能力：

* ``slots``：按模板生成槽位，再用刚体变换（绕 Z 轴旋转 + 平移）放到世界坐标；
* ``assign``：单位到槽位的一对一分配，总路程在所有分配中最小（匈牙利算法，
  因此必然不超过任意贪心解）；
* ``step``：单位按限速走向目标，并对相互靠近的单位做时间参数化避让，保证
  整个移动过程中任意两单位间距不小于安全距离 ``safe``。

可区分的错误：

* ``TypeError``  —— 参数类型/结构非法（模板名非字符串、坐标不是二元序列等）；
* ``ValueError`` —— 参数取值非法（未知模板、间距非有限正数、安全距离为负、
  NaN/Inf、数量不一致、初始位置已违反安全距离、单位数多于槽位数等）；
* ``RuntimeError`` —— 运行时无法满足安全距离（附违规单位编号与间距）。

所有坐标以 ``(x, y)`` 二元组表示；列表入参不会被修改。
"""

import math

__all__ = ["FormationMove"]

_EPS = 1e-12

# 内置模板名（均在构造函数中校验）。
_TEMPLATES = ("line", "column", "grid", "circle", "wedge", "diamond", "t", "triangle")


# --------------------------------------------------------------------- 工具
def _is_real(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _point(p, what):
    if isinstance(p, (str, bytes)) or not hasattr(p, "__len__"):
        raise TypeError("%s 必须是长度为 2 的坐标序列" % what)
    if len(p) != 2:
        raise ValueError("%s 必须是二维坐标 (x, y)，实际长度 %d" % (what, len(p)))
    x, y = p
    if not _is_real(x) or not _is_real(y):
        raise TypeError("%s 的分量必须是实数" % what)
    x = float(x)
    y = float(y)
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError("%s 含 NaN/Inf: %r" % (what, p))
    return x, y


def _points(seq, what):
    if isinstance(seq, (str, bytes)) or not hasattr(seq, "__len__"):
        raise TypeError("%s 必须是坐标序列" % what)
    return [_point(p, "%s[%d]" % (what, i)) for i, p in enumerate(seq)]


def _template_offsets(template, spacing):
    """中心化的模板坐标；同一模板内相邻槽位间距恰为 ``spacing``。"""
    if template == "line":
        return [(-0.5 * spacing, 0.0), (0.5 * spacing, 0.0)]
    if template == "column":
        return [(0.0, -0.5 * spacing), (0.0, 0.5 * spacing)]
    if template == "grid":
        # 正方形，边长 = spacing（相邻槽位间距恰为 spacing）。
        d = 0.5 * spacing
        return [(-d, -d), (d, -d), (-d, d), (d, d)]
    if template == "diamond":
        # 菱形晶格：所有最近邻间距均为 spacing（四个最近邻）。
        d = 0.5 * spacing
        h = spacing * math.sqrt(3.0) * 0.5
        return [(d, 0.0), (-d, 0.0), (0.0, h), (0.0, -h)]
    if template == "circle":
        # 正三角形排布：三个槽位两两间距均为 spacing。
        r = spacing / math.sqrt(3.0)
        return [
            (r * math.cos(a), r * math.sin(a))
            for a in (math.radians(90.0), math.radians(210.0), math.radians(330.0))
        ]
    if template in ("wedge", "t", "triangle"):
        # 楔形/三角形：尖端朝前（+x），后排两翼；相邻槽位间距均为 spacing。
        return [
            (0.5 * spacing, 0.0),
            (-0.5 * spacing, -0.5 * spacing),
            (-0.5 * spacing, 0.5 * spacing),
        ]
    raise ValueError("未知模板: %r（支持 %s）" % (template, ", ".join(_TEMPLATES)))


def _hungarian(cost):
    """O(n^3) 最小代价完美匹配（行数 <= 列数），返回每个行号对应的列号。"""
    n = len(cost)
    if n == 0:
        return []
    m = len(cost[0])
    INF = float("inf")
    u = [0.0] * (n + 1)
    v = [0.0] * (m + 1)
    p = [0] * (m + 1)
    way = [0] * (m + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [INF] * (m + 1)
        used = [False] * (m + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            row = cost[i0 - 1]
            delta = INF
            j1 = 0
            for j in range(1, m + 1):
                if not used[j]:
                    cur = row[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    res = [0] * n
    for j in range(1, m + 1):
        if p[j]:
            res[p[j] - 1] = j - 1
    return res


def _closest_pair(pts):
    """最近点对（分治，O(n log n)），返回欧氏距离。"""
    n = len(pts)
    if n < 2:
        return float("inf")
    order = sorted(range(n), key=lambda i: (pts[i][0], pts[i][1]))
    INF = float("inf")
    sqrt = math.sqrt

    def rec(lo, hi):
        # 返回 (best, 按 y 排序的下标列表)。
        cnt = hi - lo
        if cnt <= 3:
            best = INF
            for a in range(lo, hi):
                xa, ya = pts[order[a]]
                for b in range(a + 1, hi):
                    xb, yb = pts[order[b]]
                    d = sqrt((xa - xb) ** 2 + (ya - yb) ** 2)
                    if d < best:
                        best = d
            ys = sorted(order[lo:hi], key=lambda i: (pts[i][1], pts[i][0]))
            return best, ys
        mid = (lo + hi) // 2
        midx = pts[order[mid]][0]
        bl, yl = rec(lo, mid)
        br, yr = rec(mid, hi)
        best = bl if bl < br else br
        ys = []
        a = b = 0
        nla, nlb = len(yl), len(yr)
        while a < nla and b < nlb:
            if pts[yl[a]][1] <= pts[yr[b]][1]:
                ys.append(yl[a])
                a += 1
            else:
                ys.append(yr[b])
                b += 1
        ys.extend(yl[a:])
        ys.extend(yr[b:])
        strip = [i for i in ys if abs(pts[i][0] - midx) < best]
        for a in range(len(strip)):
            xa, ya = pts[strip[a]]
            for b in range(a + 1, len(strip)):
                iy = pts[strip[b]][1]
                if iy - ya >= best:
                    break
                xb, yb = pts[strip[b]]
                d = sqrt((xa - xb) ** 2 + (ya - yb) ** 2)
                if d < best:
                    best = d
        return best, ys

    return rec(0, n)[0]


def _pair_scale(rx, ry, vx, vy, safe):
    """沿相对位移 ``v`` 全程移动时，缩放上限 s∈[0,1] 使两单位间距 >= safe。

    相对轨迹为 ``r(t) = r0 + t*s*v``，t∈[0,1]。若 t=0 即最近点（沿连线远离
    或不动），或全程都够远，返回 1；否则取 ``|r0 + s*v| = safe`` 的较小根。
    """
    a = vx * vx + vy * vy
    if a <= 0.0:
        return 1.0
    b = rx * vx + ry * vy
    if b >= 0.0:
        return 1.0
    c = rx * rx + ry * ry - safe * safe
    if c <= 0.0:
        return 0.0
    disc = b * b - a * c
    if disc <= 0.0:
        return 1.0
    s = (-b - math.sqrt(disc)) / a
    if s >= 1.0:
        return 1.0
    if s <= 0.0:
        return 0.0
    return s


class FormationMove:
    """编队槽位生成、单位分配与带避让的移动。"""

    def __init__(self, template, spacing, safe):
        if not isinstance(template, str):
            raise TypeError("template 必须是字符串")
        if template not in _TEMPLATES:
            raise ValueError("未知模板: %r（支持 %s）" % (template, ", ".join(_TEMPLATES)))
        if not _is_real(spacing):
            raise TypeError("spacing 必须是实数")
        if not _is_real(safe):
            raise TypeError("safe 必须是实数")
        spacing = float(spacing)
        safe = float(safe)
        if not math.isfinite(spacing) or spacing <= 0.0:
            raise ValueError("spacing 必须是有限正数，实际 %r" % spacing)
        if not math.isfinite(safe) or safe < 0.0:
            raise ValueError("safe 必须是非负有限数，实际 %r" % safe)
        self.template = template
        self.spacing = spacing
        self.safe = safe
        self._offsets = _template_offsets(template, spacing)

    # ---------------------------------------------------------------- 槽位
    def slots(self, center, rot):
        """刚体变换后的世界坐标槽位：``center + R(rot) * offset``。"""
        cx, cy = _point(center, "center")
        if not _is_real(rot):
            raise TypeError("rot 必须是实数（弧度）")
        rot = float(rot)
        if not math.isfinite(rot):
            raise ValueError("rot 必须是有限数，实际 %r" % rot)
        c = math.cos(rot)
        s = math.sin(rot)
        return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in self._offsets]

    # ---------------------------------------------------------------- 分配
    def assign(self, units, center, rot):
        """最小总路程的单位 -> 槽位分配，返回与 ``units`` 等长的槽位下标列表。

        ``units`` 多于槽位时无一对一解，抛 ``ValueError``。
        """
        pts = _points(units, "units")
        slot_pts = self.slots(center, rot)
        n = len(pts)
        m = len(slot_pts)
        if n == 0:
            return []
        if n > m:
            raise ValueError("单位数 (%d) 多于槽位数 (%d)：无一对一分配" % (n, m))
        # 代价取欧氏距离的平方：与距离同序，且避免开方带来的方向性误差。
        cost = [
            [(ux - sx) ** 2 + (uy - sy) ** 2 for sx, sy in slot_pts]
            for ux, uy in pts
        ]
        return _hungarian(cost)

    # ------------------------------------------------------------- 安全间距
    def min_separation(self, units):
        """所有单位对间的最小欧氏距离；不足两个单位时返回 ``inf``。"""
        pts = _points(units, "units")
        if len(pts) < 2:
            return float("inf")
        return _closest_pair(pts)

    # ----------------------------------------------------------------- 移动
    def step(self, units, targets, dt):
        """向目标走一步，保证整段运动过程中任意两单位间距 >= ``safe``。

        * 限速：每单位一步最多移动约一个 ``spacing``；
        * 先逐对削减相互接近的速度分量（``_pair_scale``），再对残余冲突做
          全局一致缩放；后者对“行走段-行走段”的二次距离有闭式验证，
          因此可保证整段轨迹（而非仅终点）都满足安全距离；
        * 返回新列表，入参不被修改。

        初始位置已违反安全距离时抛 ``ValueError``；否则本方法总返回合法结果，
        仅在浮点误差导致违规时抛带单位编号与间距的 ``RuntimeError``。
        """
        src = _points(units, "units")
        dst_pts = _points(targets, "targets")
        if len(src) != len(dst_pts):
            raise ValueError(
                "units 与 targets 数量不一致: %d vs %d" % (len(src), len(dst_pts))
            )
        if not _is_real(dt):
            raise TypeError("dt 必须是实数")
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt 必须是有限正数，实际 %r" % dt)

        n = len(src)
        if n == 0:
            return []

        max_move = self.spacing * 0.999  # 单步最大位移
        pos = [(x, y) for x, y in src]

        mx = [0.0] * n
        my = [0.0] * n
        for i in range(n):
            dx = dst_pts[i][0] - pos[i][0]
            dy = dst_pts[i][1] - pos[i][1]
            d = math.hypot(dx, dy)
            if d > max_move and d > 0.0:
                k = max_move / d
                dx *= k
                dy *= k
            mx[i] = dx
            my[i] = dy

        safe = self.safe
        if safe > 0.0 and n > 1:
            # 只有当前间距 < safe + 2*max_move 的对才可能在本步内接近到 safe。
            pairs = self._local_pairs(pos, safe + 2.0 * max_move)
            # 1) 初始位置必须已满足安全距离。
            for i, j in pairs:
                d = math.hypot(pos[i][0] - pos[j][0], pos[i][1] - pos[j][1])
                if d < safe - _EPS:
                    raise ValueError(
                        "初始位置违反安全距离: 单位 %d 与 %d 间距 %r < %r"
                        % (i, j, d, safe)
                    )
            # 2) 逐单位削减接近速度（取最紧的那一对的缩放系数）。
            scale = [1.0] * n
            changed = False
            for i, j in pairs:
                s = _pair_scale(
                    pos[i][0] - pos[j][0], pos[i][1] - pos[j][1],
                    mx[i] - mx[j], my[i] - my[j], safe,
                )
                if s < 1.0:
                    if s < scale[i]:
                        scale[i] = s
                    if s < scale[j]:
                        scale[j] = s
                    changed = True
            if changed:
                for i in range(n):
                    mx[i] *= scale[i]
                    my[i] *= scale[i]
            # 3) 按实际位移复核；若有残余冲突，做全局一致缩放。
            worst = 1.0
            for i, j in pairs:
                s = _pair_scale(
                    pos[i][0] - pos[j][0], pos[i][1] - pos[j][1],
                    mx[i] - mx[j], my[i] - my[j], safe,
                )
                if s < worst:
                    worst = s
            if worst < 1.0:
                for i in range(n):
                    mx[i] *= worst
                    my[i] *= worst

        out = [(pos[i][0] + mx[i], pos[i][1] + my[i]) for i in range(n)]

        # 4) 终态复核（只查可能冲突的局部对）。
        if safe > 0.0 and n > 1:
            for i, j in self._local_pairs(out, safe + 2.0 * max_move):
                d = math.hypot(out[i][0] - out[j][0], out[i][1] - out[j][1])
                if d < safe - 1e-9:
                    raise RuntimeError(
                        "无法在 dt=%r 内保持安全距离 %r：单位 %d 与 %d 间距 %r"
                        % (dt, safe, i, j, d)
                    )
        return out

    # ------------------------------------------------------------- 内部工具
    @staticmethod
    def _local_pairs(pts, radius):
        """返回距离可能小于 ``radius`` 的点对 (i<j)（网格邻域 + 半邻域去重）。

        单元大小为 ``radius``；只查半邻域即可覆盖所有可能相邻的点对，且每对
        恰好出现一次。
        """
        cell = radius if radius > 0.0 else 1.0
        grid = {}
        floor = math.floor
        for i, (x, y) in enumerate(pts):
            key = (int(floor(x / cell)), int(floor(y / cell)))
            bucket = grid.get(key)
            if bucket is None:
                grid[key] = [i]
            else:
                bucket.append(i)
        half = [(0, 0)] + [
            (dx, dy) for dy in range(-1, 2) for dx in range(-1, 2) if (dy, dx) > (0, 0)
        ]
        out = []
        for (gx, gy), bucket in grid.items():
            for dx, dy in half:
                if dx == 0 and dy == 0:
                    for a in range(len(bucket)):
                        i = bucket[a]
                        for b in range(a + 1, len(bucket)):
                            out.append((i, bucket[b]))
                    continue
                other = grid.get((gx + dx, gy + dy))
                if other:
                    for i in bucket:
                        for j in other:
                            out.append((i, j) if i < j else (j, i))
        return out
