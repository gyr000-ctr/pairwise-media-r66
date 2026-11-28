# cooldownmap

## 题面（可直接粘贴）

技能冷却表（多充能与时间缩放）。约束：冷却按固定步长推进且剩余时间与解析式 ≤1e-9；时间缩放后按缩放累积且与原时间轴一致（≤1e-9）；多充能按层间隔独立恢复且不溢出；冷却缩减按乘算并设下限（不得为 0）；10 万次 tick 不超过 300 ms；非法层数可区分报错。 工作目录为仓库内的 cooldownmap/。 验收：cd cooldownmap && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd cooldownmap && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
