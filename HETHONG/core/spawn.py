"""Fixed simulation starts spread around the four sides of the map."""
from config import settings


def _side_fraction(index):
    """Visit the centre, then successive midpoints to spread a fixed prefix."""
    level = (index + 1).bit_length() - 1
    offset = index + 1 - (1 << level)
    return (2 * offset + 1) / (1 << (level + 1))


def fixed_spawn_pool(planner):
    pickups = list(settings.PICKUP_NODES)
    cells = [(x, y) for x in range(settings.GRID_N) for y in range(settings.GRID_N)
             if (x, y) not in settings.REMOVE_NODES
             and planner.traffic_mgr.get_valid_neighbors(x, y)
             and (not pickups or any(planner.get_heuristic((x, y, 'N'), p) < 9999 for p in pickups))]
    if not cells:
        return []

    min_x, max_x = min(x for x, _ in cells), max(x for x, _ in cells)
    min_y, max_y = min(y for _, y in cells), max(y for _, y in cells)
    # Cycle top, bottom, left, right. Each cell belongs to only one side;
    # use inner rows when that side's outer row has no remaining usable cells.
    groups = [[] for _ in range(4)]
    for x, y in cells:
        distances = (max_y - y, y - min_y, x - min_x, max_x - x)
        side = min(range(4), key=lambda i: distances[i])
        axis = x if side < 2 else y
        groups[side].append((distances[side], axis, x, y))

    inward = ('S', 'N', 'E', 'W')
    pool = []
    counts = [0] * 4
    while any(groups):
        for side, group in enumerate(groups):
            if not group:
                continue
            low, high = (min_x, max_x) if side < 2 else (min_y, max_y)
            target = low + (high - low) * _side_fraction(counts[side])
            candidate = min(group, key=lambda item: (item[0], abs(item[1] - target), item[1]))
            group.remove(candidate)
            _, _, x, y = candidate
            headings = [heading for _, heading in planner.traffic_mgr.get_valid_neighbors(x, y)]
            heading = inward[side] if inward[side] in headings else headings[0]
            pool.append([x, y, heading])
            counts[side] += 1
    return pool
