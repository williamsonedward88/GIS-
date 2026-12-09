"""在 QGIS Python 控制台对比已有成本栅格上的两种求解器。

    from adaptive_lcp.scripts.compare_algos import run
    run("D:/GIS/real/cost.tif", "D:/GIS/real/cases.json")

从项目目录加载插件时，直接调用 run() 即可使用附带的香山样例。
案例的起终点坐标必须使用成本栅格的坐标系。
"""
import json
import math
from pathlib import Path

from qgis.core import QgsProject, QgsRasterLayer

from adaptive_lcp.core.solver.registry import get_solver
from adaptive_lcp.core.types import PathProblem
from adaptive_lcp.io.output_writer import result_to_layer
from adaptive_lcp.io.raster_loader import load_cost_layer


SAMPLE_DIR = Path(__file__).resolve().parents[2] / "real"


def count_turns(path, angle_thresh_deg=5.0):
    """统计相邻非零长度线段之间超过阈值的转角。"""
    turns = 0
    previous_angle = None
    for i in range(1, len(path)):
        x0, y0 = path[i - 1]
        x1, y1 = path[i]
        dx, dy = x1 - x0, y1 - y0
        if dx == 0 and dy == 0:
            continue

        angle = math.atan2(dy, dx)
        if previous_angle is not None:
            delta = abs((angle - previous_angle + math.pi) % (2 * math.pi) - math.pi)
            if math.degrees(delta) > angle_thresh_deg:
                turns += 1
        previous_angle = angle
    return turns


def run(cost_path=None, cases_path=None):
    """读取成本栅格一次，在各组起终点上运行 A* 和 Theta*。"""
    cost_path = Path(cost_path) if cost_path is not None else SAMPLE_DIR / "cost.tif"
    cases_path = Path(cases_path) if cases_path is not None else SAMPLE_DIR / "cases.json"
    with cases_path.open(encoding="utf-8") as stream:
        pairs = json.load(stream)["pairs"]

    layer = QgsRasterLayer(str(cost_path.resolve()), cost_path.stem)
    if not layer.isValid():
        raise ValueError(f"QGIS 无法打开成本栅格：{cost_path}")
    grid = load_cost_layer(layer)
    QgsProject.instance().addMapLayer(layer)
    print(f"成本栅格 {layer.name()}，{layer.width()}x{layer.height()}，"
          f"有效像元 {grid.n_valid:,}")

    for pair in pairs:
        case_id = pair["id"]
        problem = PathProblem(
            grid=grid,
            entries=[tuple(pair["start_coordinates"])],
            exits=[tuple(pair["end_coordinates"])],
        )
        print(f"案例 {case_id}：{problem.entries[0]} → {problem.exits[0]}")
        results = {}
        for name in ("astar", "any_angle"):
            result = get_solver(name).solve(problem)
            if not result.ok:
                print(f"  {name}：{result.message}")
                continue
            results[name] = result
            result_to_layer(result, grid.crs_wkt, name=f"path_{case_id}_{name}")
            print(f"  {name}：成本 {result.total_cost:.3f}，"
                  f"长度 {result.length:.3f}，拐点 {count_turns(result.path)}，"
                  f"访问节点 {result.visited:,}，耗时 {result.runtime:.3f} s")
        if len(results) == 2:
            baseline, any_angle = results["astar"], results["any_angle"]
            print(f"  Theta* 相对 A*：成本变化 {any_angle.total_cost - baseline.total_cost:+.3f}，"
                  f"长度变化 {any_angle.length - baseline.length:+.3f}")
