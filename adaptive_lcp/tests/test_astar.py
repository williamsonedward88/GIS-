import numpy as np

from adaptive_lcp.core.analysis.algorithm_selector import select_solver
from adaptive_lcp.core.solver.astar import AStarSolver
from adaptive_lcp.core.solver.registry import get_solver
from adaptive_lcp.core.types import CostGrid, GeoTransform, PathProblem


def test_simple_grid_reachable(simple_grid):
    """起终点在同一行且墙不挡住，但这里故意放同一行验证能到。"""
    p = PathProblem(grid=simple_grid, entries=[(0.5, 0.5)], exits=[(9.5, 0.5)])
    r = AStarSolver().solve(p)
    assert r.ok
    assert r.total_cost > 0
    assert r.visited > 0


def test_go_around_wall(simple_grid):
    """起点左侧、终点右侧，必须绕过墙。"""
    p = PathProblem(grid=simple_grid, entries=[(1.5, 4.5)], exits=[(8.5, 4.5)])
    r = AStarSolver().solve(p)
    assert r.ok
    assert r.length > 7.0   # 直线 7，绕墙一定更长


def test_unreachable():
    cost = np.ones((5, 5), dtype=np.float32)
    cost[2, :] = np.inf
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 5.0, -1.0))
    p = PathProblem(grid=grid, entries=[(0.5, 0.5)], exits=[(0.5, 4.5)])
    r = AStarSolver().solve(p)
    assert not r.ok
    assert not get_solver("dijkstra").solve(p).ok


def test_dijkstra_matches_known_detour_cost():
    cost = np.ones((3, 3), dtype=np.float32)
    cost[1, 1] = np.inf
    grid = CostGrid(cost, GeoTransform(0.0, 1.0, 3.0, -1.0))
    problem = PathProblem(grid, [(0.5, 1.5)], [(2.5, 1.5)], preference="dijkstra")

    result = get_solver(select_solver(problem)).solve(problem)
    astar = AStarSolver().solve(problem)

    assert result.ok and astar.ok
    assert result.solver == "dijkstra"
    assert result.total_cost == astar.total_cost == 4.0
    assert result.path[0] == problem.entries[0]
    assert result.path[-1] == problem.exits[0]


def test_dijkstra_searches_by_accumulated_cost():
    grid = CostGrid(np.ones((9, 9), dtype=np.float32), GeoTransform(0.0, 1.0, 9.0, -1.0))
    problem = PathProblem(grid, [(2.5, 4.5)], [(6.5, 4.5)])

    result = get_solver("dijkstra").solve(problem)
    astar = AStarSolver().solve(problem)

    assert result.ok and astar.ok
    assert result.total_cost == astar.total_cost == 4.0
    assert result.visited > astar.visited
