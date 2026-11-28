"""formationmove 核心 API（初始未实现，仅标准库）。"""


class FormationMove:
    def __init__(self, template, spacing, safe):
        """构造"""
        raise NotImplementedError

    def slots(self, center, rot):
        """槽位"""
        raise NotImplementedError

    def assign(self, units, center, rot):
        """分配"""
        raise NotImplementedError

    def step(self, units, targets, dt):
        """移动"""
        raise NotImplementedError
