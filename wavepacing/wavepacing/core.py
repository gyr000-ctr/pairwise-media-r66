"""wavepacing 核心 API（初始未实现，仅标准库）。"""


class WavePacing:
    def __init__(self, curve, min_gap):
        """构造"""
        raise NotImplementedError

    def pressure(self, wave):
        """压力值"""
        raise NotImplementedError

    def gap(self, wave):
        """间隔"""
        raise NotImplementedError

    def total(self, waves):
        """总量"""
        raise NotImplementedError
