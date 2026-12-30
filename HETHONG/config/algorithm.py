"""Four configurations saved independently for simulation and hardware."""
import json
from pathlib import Path

DEFAULT_ALGORITHM = 'ca_pso'
ALGORITHMS = {
    'ca_pso': 'CA* + PSO cải tiến',
    'ca_pso_distance': 'CA* + PSO bỏ phần cải tiến',
    'ca_hungarian': 'CA* + Hungarian',
    'a_pso': 'A* + PSO cải tiến',
}
SETTINGS_PATH = Path(__file__).with_name('algorithm.json')


def load_algorithm(mode, path=None):
    try:
        data = json.loads(Path(path or SETTINGS_PATH).read_text(encoding='utf-8'))
        value = data.get(mode) if isinstance(data, dict) else None
        return value if isinstance(value, str) and value in ALGORITHMS else DEFAULT_ALGORITHM
    except (OSError, ValueError):
        return DEFAULT_ALGORITHM


def save_algorithm(mode, key, path=None):
    if key not in ALGORITHMS or mode not in ('simulation', 'real'):
        raise ValueError('Cấu hình thuật toán không hợp lệ')
    target = Path(path or SETTINGS_PATH)
    data = {name: load_algorithm(name, target) for name in ('simulation', 'real')}
    data[mode] = key
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(target)


def make_algorithm(key, grid_n, traffic):
    from algorithms.coop_astar import CooperativePlanner
    from algorithms.astar_planner import AStarPlanner
    from algorithms.pso_allocator import PSO_TaskAllocator
    from algorithms.comparison_allocators import DistancePSOAllocator, BatchHungarianAllocator
    allocators = {'ca_pso': PSO_TaskAllocator, 'a_pso': PSO_TaskAllocator,
                  'ca_pso_distance': DistancePSOAllocator, 'ca_hungarian': BatchHungarianAllocator}
    planner = AStarPlanner if key == 'a_pso' else CooperativePlanner
    return planner(grid_n, traffic), allocators[key]
