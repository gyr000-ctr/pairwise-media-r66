"""cooldownmap 核心 API（初始未实现，仅标准库）。"""


class CooldownMap:
    def __init__(self, charges, base_cd, cdr):
        """构造"""
        raise NotImplementedError

    def use(self, name):
        """使用"""
        raise NotImplementedError

    def tick(self, dt, scale):
        """推进"""
        raise NotImplementedError

    def remaining(self, name):
        """剩余"""
        raise NotImplementedError
