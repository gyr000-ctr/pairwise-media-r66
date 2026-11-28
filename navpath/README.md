# navpath

## 题面（可直接粘贴）

导航路径（A* + 路径平滑）。约束：A* 代价与 Dijkstra 最优一致（≤1e-9）；启发式必须可采纳（缩放系数 ≤1）；平滑后的路径长度不增加且与原始路径端点一致（≤1e-12）；平滑后每段必须无阻挡（逐格采样校验）；1 万格不超过 600 ms；非法起点可区分报错。 工作目录为仓库内的 navpath/。 验收：cd navpath && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd navpath && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
