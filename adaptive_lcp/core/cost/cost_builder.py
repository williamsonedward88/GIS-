"""对已有成本栅格应用可选的禁行阈值。"""
from __future__ import annotations

import numpy as np

from ..types import CostGrid


def apply_cost_threshold(grid: CostGrid, max_cost: float | None) -> CostGrid:
    """把成本 > max_cost 的像元标记为不可通行（inf）。

    - max_cost 为 None 或非有限值 → 原样返回（不过滤）
    - max_cost <= 0 → 全部视为不可通行（用于"什么都不允许"的边界测试）
    - 阈值是开区间语义：cost > max_cost 才禁行，等于阈值时仍可通行

    返回同一个 CostGrid 对象（原地修改），但为方便链式调用同时返回它。
    """
    if max_cost is None:
        return grid
    try:
        t = float(max_cost)
    except (TypeError, ValueError):
        return grid
    if not np.isfinite(t):
        return grid

    if t <= 0:
        grid.cost[:] = np.inf
    else:
        grid.cost[grid.cost > t] = np.inf

    return grid


def threshold_summary(grid: CostGrid, max_cost: float | None) -> str:
    """返回一句可读的阈值说明，用于日志。"""
    if max_cost is None or not np.isfinite(max_cost):
        valid = int(np.isfinite(grid.cost).sum())
        return f"未启用阈值，可通行像元 {valid:,}"
    blocked = int(np.isinf(grid.cost).sum())
    valid = int(np.isfinite(grid.cost).sum())
    return f"阈值 {max_cost:g}，可通行像元 {valid:,}，禁行像元 {blocked:,}"