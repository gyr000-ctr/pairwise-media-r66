"""pathsmooth 核心 API（初始未实现，仅标准库）。"""


class PathSmooth:
    def resample(self, points, step):
        """重采样"""
        raise NotImplementedError

    def length(self, points):
        """弧长"""
        raise NotImplementedError

    def curvature(self, points):
        """曲率"""
        raise NotImplementedError
