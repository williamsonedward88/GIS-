"""迪杰斯特拉基准，与 A* 共用栅格、计价和路线回溯。"""

from .astar import AStarSolver


class DijkstraSolver(AStarSolver):
    name = "dijkstra"
    # h=0 时，队列只按已经累计的成本 g 排序。
    use_heuristic = False
