"""navpath 核心 API（初始未实现，仅标准库）。"""


class NavPath:
    def search(self, grid, start, goal):
        """A*"""
        raise NotImplementedError

    def smooth(self, grid, path):
        """平滑"""
        raise NotImplementedError

    def length(self, path):
        """路径长度"""
        raise NotImplementedError
