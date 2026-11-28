# pathsmooth

## 题面（可直接粘贴）

路径平滑（Catmull-Rom 重采样）。约束：重采样后曲线通过所有原始路点（≤1e-9）；弧长与稠密折线积分 ≤0.5%；曲率有上界且与解析式 ≤1e-6；切线连续（相邻切线夹角 ≤5 度）；1 万点不超过 500 ms；非法路点可区分报错。 工作目录为仓库内的 pathsmooth/。 验收：cd pathsmooth && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd pathsmooth && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
