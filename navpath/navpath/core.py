"""navpath 核心 API：A* 搜索 + 视线（LOS）路径平滑，仅使用 Python 标准库。

坐标约定：grid 为矩形二维序列，grid[r][c] 真值表示阻挡；点为 (r, c)。
移动为 8 邻域，正交步代价 1.0，对角步代价 sqrt(2)；对角移动禁止穿墙角
（两个正交邻格均须可通行）。
"""

import heapq
import math

__all__ = [
    "NavPath",
    "InvalidCellError",
    "InvalidGridError",
    "InvalidHeuristicError",
]

_SQRT2 = math.sqrt(2.0)


class InvalidHeuristicError(ValueError):
    """启发式缩放系数非法（NaN/inf/越界）。"""


class InvalidGridError(ValueError):
    """栅格非法（空、空行或非矩形）。"""


class InvalidCellError(ValueError):
    """起终点非法（越界或落在阻挡格）。"""


def _validate_grid(grid):
    if not isinstance(grid, list) or len(grid) == 0:
        raise InvalidGridError("grid 必须为非空二维列表")
    cols = len(grid[0])
    if cols == 0:
        raise InvalidGridError("grid 行不能为空")
    rows = len(grid)
    for row in grid:
        if len(row) != cols:
            raise InvalidGridError("grid 必须为矩形（各行等长）")
    return rows, cols


def _validate_cell(cell, grid, rows, cols, what):
    if (not isinstance(cell, (tuple, list)) or len(cell) != 2
            or not all(isinstance(v, int) and not isinstance(v, bool)
                       for v in cell)):
        raise InvalidCellError("%s 必须为两个整数坐标 (r, c): %r" % (what, cell))
    r, c = cell
    if not (0 <= r < rows and 0 <= c < cols):
        raise InvalidCellError("%s 越界: %r" % (what, cell))
    if grid[r][c]:
        raise InvalidCellError("%s 位于阻挡格: %r" % (what, cell))
    return r, c


class NavPath:
    """A* 寻路 + 平滑。

    Parameters
    ----------
    scale: 启发式缩放系数，须满足 0 <= scale <= 1 的有限实数；
        h(p) = scale * 欧氏距离(p, goal)，scale <= 1 保证可采纳。
    """

    def __init__(self, scale=1.0):
        if not isinstance(scale, (int, float)) or isinstance(scale, bool):
            raise InvalidHeuristicError("scale 必须为数值: %r" % (scale,))
        fscale = float(scale)
        if math.isnan(fscale) or math.isinf(fscale):
            raise InvalidHeuristicError("scale 必须为有限数: %r" % (scale,))
        if fscale < 0.0 or fscale > 1.0:
            raise InvalidHeuristicError("scale 须满足 0 <= scale <= 1: %r"
                                        % (scale,))
        self.scale = fscale

    # ------------------------------------------------------------------
    # A* 搜索
    # ------------------------------------------------------------------
    def search(self, grid, start, goal):
        """A* 最短路径搜索。

        返回格点坐标列表（含起止点）；不可达返回 None；起点即终点返回
        仅含该点的列表。栅格/坐标非法时抛 InvalidGridError /
        InvalidCellError（均为 ValueError 子类，可区分捕获）。
        """
        rows, cols = _validate_grid(grid)
        sr, sc = _validate_cell(start, grid, rows, cols, "起点")
        gr, gc = _validate_cell(goal, grid, rows, cols, "终点")
        start_idx = sr * cols + sc
        goal_idx = gr * cols + gc
        if start_idx == goal_idx:
            return [(sr, sc)]

        n = rows * cols
        scale = self.scale
        inf = float("inf")

        # g 值扁平数组；came 记录父节点扁平索引；closed 标记已定稿节点。
        # 欧氏启发式满足一致性（h(u) <= w(u,v) + h(v)），首次弹出即最优。
        g = [inf] * n
        came = [-1] * n
        closed = [False] * n
        g[start_idx] = 0.0
        # 堆元素 (f, 节点索引)：同 f 时按索引定序，保证结果确定。
        h0 = scale * math.hypot(sr - gr, sc - gc)
        open_heap = [(h0, start_idx)]

        while open_heap:
            f, cur = heapq.heappop(open_heap)
            if closed[cur]:
                continue
            closed[cur] = True
            if cur == goal_idx:
                break
            r, c = divmod(cur, cols)
            cur_g = g[cur]
            row = grid[r]
            r_up = r > 0
            r_dn = r + 1 < rows
            c_lf = c > 0
            c_rt = c + 1 < cols
            up_free = r_up and not grid[r - 1][c]
            dn_free = r_dn and not grid[r + 1][c]
            lf_free = c_lf and not row[c - 1]
            rt_free = c_rt and not row[c + 1]

            # 正交四向
            if up_free:
                self._relax(open_heap, g, came, cur, cur - cols,
                            cur_g + 1.0, gr, gc, cols, scale)
            if dn_free:
                self._relax(open_heap, g, came, cur, cur + cols,
                            cur_g + 1.0, gr, gc, cols, scale)
            if lf_free:
                self._relax(open_heap, g, came, cur, cur - 1,
                            cur_g + 1.0, gr, gc, cols, scale)
            if rt_free:
                self._relax(open_heap, g, came, cur, cur + 1,
                            cur_g + 1.0, gr, gc, cols, scale)
            # 对角四向：目标格空且两个正交邻格均空（禁穿墙角）
            if r_up and c_lf and not grid[r - 1][c - 1] and up_free and lf_free:
                self._relax(open_heap, g, came, cur, cur - cols - 1,
                            cur_g + _SQRT2, gr, gc, cols, scale)
            if r_up and c_rt and not grid[r - 1][c + 1] and up_free and rt_free:
                self._relax(open_heap, g, came, cur, cur - cols + 1,
                            cur_g + _SQRT2, gr, gc, cols, scale)
            if r_dn and c_lf and not grid[r + 1][c - 1] and dn_free and lf_free:
                self._relax(open_heap, g, came, cur, cur + cols - 1,
                            cur_g + _SQRT2, gr, gc, cols, scale)
            if r_dn and c_rt and not grid[r + 1][c + 1] and dn_free and rt_free:
                self._relax(open_heap, g, came, cur, cur + cols + 1,
                            cur_g + _SQRT2, gr, gc, cols, scale)
        else:
            return None

        if g[goal_idx] == inf:
            return None

        # 回溯重建
        path = []
        node = goal_idx
        while node != -1:
            r, c = divmod(node, cols)
            path.append((r, c))
            if node == start_idx:
                break
            node = came[node]
        path.reverse()
        return path

    @staticmethod
    def _relax(heap, g, came, cur, nxt, ng, gr, gc, cols, scale):
        if ng < g[nxt]:
            g[nxt] = ng
            came[nxt] = cur
            nr, nc = divmod(nxt, cols)
            heapq.heappush(heap, (ng + scale * math.hypot(nr - gr, nc - gc),
                                  nxt))

    # ------------------------------------------------------------------
    # 视线判定（无阻挡）
    # ------------------------------------------------------------------
    @staticmethod
    def _line_clear(grid, p0, p1):
        """线段 p0->p1 是否无阻挡（静态方法，纯整数运算，无浮点误差）。

        与精确有理参考（Fraction 区间法）逐条等价：
        1. 线段内部严格穿过的每个格（相邻边界事件区间的中点取 floor 得到
           的几何格）必须可通行；
        2. 行/列边界事件共点（精确经过格角）且 before/after 为对角格时，
           两个正交邻格也必须可通行（A* 禁穿墙角）；t=0 的起点角豁免，
           t=1 的终点角不豁免（对角抵达终点同样查正交邻格）。
        事件时间统一放大 |dr|*|dc| 倍后均为整数，半整数采样点严格落在
        各事件区间内部，Python // 对负数同样为 floor，无任何浮点误差。
        """
        r0, c0 = p0
        r1, c1 = p1
        rows, cols = len(grid), len(grid[0])

        def bad(r, c):
            return not (0 <= r < rows and 0 <= c < cols) or grid[r][c]

        if bad(r0, c0) or bad(r1, c1):
            return False
        if p0 == p1:
            return True

        dr = r1 - r0
        dc = c1 - c0

        # 轴对齐：几何格即沿活动轴逐格经过的格
        if dr == 0:
            s = 1 if dc > 0 else -1
            c = c0
            while c != c1:
                if grid[r0][c]:
                    return False
                c += s
            return not grid[r0][c1]
        if dc == 0:
            s = 1 if dr > 0 else -1
            r = r0
            while r != r1:
                if grid[r][c0]:
                    return False
                r += s
            return not grid[r1][c0]

        adr = abs(dr)
        adc = abs(dc)
        T = adr * adc

        # 放大 T 倍后的整数边界事件时间。关键：负方向移动时，参考实现
        # 用"当前格索引"作边界，产生 t=0（tau=0）事件；正方向用"下一
        # 格索引"，产生 t=1（tau=T）。两者不对称，必须分别生成。
        row_events = set()
        step_r = adc
        if dr > 0:
            for k in range(1, adr + 1):
                row_events.add(k * step_r)        # tau ∈ (0, T]
        else:
            for k in range(adr):
                row_events.add(k * step_r)        # tau ∈ [0, T)
        col_events = set()
        step_c = adr
        if dc > 0:
            for k in range(1, adc + 1):
                col_events.add(k * step_c)
        else:
            for k in range(adc):
                col_events.add(k * step_c)

        events = sorted(row_events | col_events | {0, T})
        two_T = 2 * T

        def cell_at(tau_num):
            """t = tau_num/two_T 处的几何格（精确 floor，负数同样正确）。"""
            return (r0 + (dr * tau_num) // two_T,
                    c0 + (dc * tau_num) // two_T)

        # 1) 每个事件开区间的中点格即线段严格穿过的格，必须可通行
        intervals = list(zip(events, events[1:]))
        for a, b in intervals:
            r, c = cell_at(a + b)
            if bad(r, c):
                return False

        # 2) 共点事件（精确经过格角）：before/after 为对角格时两个正交
        #    邻格必须可通行（A* 禁穿墙角）；t=0 起点角豁免。
        #    命名与精确参考一致：(ra,ca)=before，(rb,cb)=after；
        #    正交邻格为 (rb,ca) 与 (ra,cb)。
        prev_mid = {tau: cell_at(a + b)
                    for (a, b), tau in zip(intervals, events[1:])}
        for tau in row_events & col_events:
            if tau == 0:
                continue
            ra, ca = prev_mid[tau]               # before：前区间中点 floor
            if tau < T:
                # 内部事件：后区间半整数采样点，floor 取格（t<1 几何位置
                # 严格落在格内，floor 与参考 int 截断等价）
                rb, cb = cell_at(2 * tau + 1)
            else:
                # 终点事件 t=1：参考对 t=1+ε 外推点逐轴做 int() 向零截断。
                # 正方向 int(x+ε)=x 停在终点索引；负方向 int(x-ε)=x-1
                # （x>0），x=0 时 int(-ε)=0 停住。与栅格尺寸无关。
                br = r1 if dr > 0 else (r1 - 1 if r1 > 0 else 0)
                bc = c1 if dc > 0 else (c1 - 1 if c1 > 0 else 0)
                rb, cb = br, bc
            if abs(ra - rb) == 1 and abs(ca - cb) == 1:
                if bad(rb, ca) or bad(ra, cb):
                    return False
        return True

    # ------------------------------------------------------------------
    # 路径平滑
    # ------------------------------------------------------------------
    def smooth(self, grid, path):
        """视线平滑：贪心拉绳，删除可直达的中间锚点。

        结果为原路径的子序列（端点原样保留，坐标完全一致），每段均通过
        ``_line_clear`` 无阻挡校验；由三角不等式，长度不增。
        每个锚点最多触发两次 LOS 判定，总调用 <= 2n，无 O(n^2) 退化。
        """
        _validate_grid(grid)
        n = len(path)
        if n <= 1:
            return list(path)

        result = [path[0]]
        anchor = 0
        nxt = 1
        while anchor < n - 1:
            if self._line_clear(grid, path[anchor], path[nxt]):
                if nxt == n - 1:
                    result.append(path[nxt])
                    break
                nxt += 1
            elif nxt - 1 == anchor:
                # 相邻点都不可视（仅当输入路径本身非法时出现，A* 路径
                # 不会如此）：强制接纳当前点为新锚点，保证严格推进终止。
                result.append(path[nxt])
                anchor = nxt
                nxt = anchor + 1
            else:
                # path[nxt-1] 必与 anchor 可视（相邻点或上一轮已验证）
                result.append(path[nxt - 1])
                anchor = nxt - 1
                # nxt 不变；anchor==nxt-1 时下一轮必可视，保证推进
        return result

    # ------------------------------------------------------------------
    # 路径长度
    # ------------------------------------------------------------------
    def length(self, path):
        """折线欧氏长度，返回 float（空/单点路径为 0.0）。"""
        total = 0.0
        for (r0, c0), (r1, c1) in zip(path, path[1:]):
            total += math.hypot(r1 - r0, c1 - c0)
        return float(total)
