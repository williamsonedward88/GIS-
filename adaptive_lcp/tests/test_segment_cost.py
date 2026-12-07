import numpy as np

from adaptive_lcp.core.cost.segment_cost import segment_cost, line_of_sight
from adaptive_lcp.core.solver.registry import get_solver
from adaptive_lcp.core.types import CostGrid, GeoTransform, PathProblem


def test_cost_along_axis():
    cost = np.full((5, 5), 2.0, dtype=np.float32)
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 5.0, -1.0))
    c = segment_cost((0.5, 0.5), (4.5, 0.5), grid)
    assert abs(c - 2.0 * 4.0) < 1e-6


def test_cost_blocked():
    cost = np.ones((5, 5), dtype=np.float32)
    cost[2, 2] = np.inf
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 5.0, -1.0))
    assert segment_cost((0.5, 0.5), (4.5, 4.5), grid) == np.inf


def test_line_of_sight_false_through_wall():
    cost = np.ones((5, 5), dtype=np.float32)
    cost[2, 2] = np.inf
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 5.0, -1.0))
    assert not line_of_sight((0.5, 0.5), (4.5, 4.5), grid)

def test_cost_long_segment():
    """20 像元长的直线，成本 3.0，结果必须精确等于 60.0"""
    cost = np.full((25, 25), 3.0, dtype=np.float32)
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 25.0, -1.0))
    c = segment_cost((0.5, 0.5), (20.5, 0.5), grid)
    assert abs(c - 60.0) < 1e-6


def test_corner_obstacle_blocks_both_directions():
    cost = np.ones((8, 4), dtype=np.float32)
    cost[3, 2] = np.inf
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 8.0, -1.0))
    start, end = (0.5, 7.5), (3.5, 0.5)

    for a, b in ((start, end), (end, start)):
        assert not line_of_sight(a, b, grid)
        result = get_solver("any_angle").solve(PathProblem(grid, [a], [b]))
        assert result.ok
        assert all(line_of_sight(p, q, grid) for p, q in zip(result.path, result.path[1:]))


def test_two_solvers_charge_same_cost_for_same_segment():
    grid = CostGrid(np.array([[1.0, 3.0]], dtype=np.float32), GeoTransform(0.0, 1.0, 1.0, -1.0))
    problem = PathProblem(grid, [(0.5, 0.5)], [(1.5, 0.5)])

    for name in ("astar", "any_angle"):
        result = get_solver(name).solve(problem)
        assert result.ok
        assert result.total_cost == 2.0
def test_threshold_makes_expensive_cells_impassable():
    """阈值 5.0：成本 10 的格子被禁行，路径必须绕开它。"""
    import numpy as np
    from adaptive_lcp.core.cost.cost_builder import apply_cost_threshold

    # 3x3 成本场，中间一格非常贵
    cost = np.full((3, 3), 1.0, dtype=np.float32)
    cost[1, 1] = 10.0
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 3.0, -1.0))

    apply_cost_threshold(grid, 5.0)
    assert np.isposinf(grid.cost[1, 1])

    result = get_solver("any_angle").solve(
        PathProblem(grid, [(0.5, 0.5)], [(2.5, 2.5)])
    )
    assert result.ok, result.message
    assert all(
        line_of_sight(start, end, grid)
        for start, end in zip(result.path, result.path[1:])
    )


def test_threshold_zero_blocks_everything():
    """阈值 0 → 全禁行 → 走不到。"""
    import numpy as np
    from adaptive_lcp.core.cost.cost_builder import apply_cost_threshold

    cost = np.ones((5, 5), dtype=np.float32)
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 5.0, -1.0))
    apply_cost_threshold(grid, 0.0)
    r = get_solver("astar").solve(
        PathProblem(grid, [(0.5, 0.5)], [(4.5, 4.5)])
    )
    assert not r.ok


def test_threshold_boundary_equal_value_still_passable():
    """cost == 阈值 时可通行（开区间语义）。"""
    import numpy as np
    from adaptive_lcp.core.cost.cost_builder import apply_cost_threshold

    cost = np.full((3, 3), 2.0, dtype=np.float32)
    grid = CostGrid(cost=cost, gt=GeoTransform(0.0, 1.0, 3.0, -1.0))
    apply_cost_threshold(grid, 2.0)
    # 全部 cost=2.0，阈值=2.0，没有格子超过 → 全部可通行
    assert np.isfinite(grid.cost).all()
