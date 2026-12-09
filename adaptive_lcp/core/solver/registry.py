from .astar import AStarSolver
from .any_angle_astar import AnyAngleAStarSolver
from .dijkstra import DijkstraSolver

REGISTRY = {s.name: s for s in (AStarSolver(), AnyAngleAStarSolver(), DijkstraSolver())}


def get_solver(name: str):
    return REGISTRY[name]
