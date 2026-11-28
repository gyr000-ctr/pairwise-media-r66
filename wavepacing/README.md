# wavepacing

## 题面（可直接粘贴）

波次节奏与压力曲线。约束：波次间隔按压力曲线（分段线性）给出且与解析式 ≤1e-9；压力值必须单调不减且钳制到 [0,1]；间隔不小于下限（不产生零间隔）；刷怪总量与预算一致（≤1e-12）；1 万波不超过 400 ms；非法曲线可区分报错。 工作目录为仓库内的 wavepacing/。 验收：cd wavepacing && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd wavepacing && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
