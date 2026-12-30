import math


def read_geometry(data):
    width = data.get('grid_width', data.get('grid_size', 11))
    height = data.get('grid_height', data.get('grid_size', 11))
    cell_cm = data.get('cell_cm', 15.0)
    locked = data.get('lock_vehicle_scale', True)
    for value in (width, height):
        if isinstance(value, bool) or not isinstance(value, int) or not 2 <= value <= 101:
            raise ValueError('Mỗi trục phải có từ 1 đến 100 ô.')
    if (isinstance(cell_cm, bool) or not isinstance(cell_cm, (int, float))
            or not math.isfinite(cell_cm) or not 1 <= cell_cm <= 1000):
        raise ValueError('Kích thước một ô phải từ 1 đến 1000 cm.')
    if not isinstance(locked, bool):
        raise ValueError('Khóa tỷ lệ phải là giá trị bật/tắt.')
    return width, height, float(cell_cm), locked


def fit_grid(width_px, height_px, nx, ny, margin):
    """Fit the whole rectangular map without changing the physical cell aspect ratio."""
    cell = max(1, int(min((width_px - 2 * margin) / (nx - 1),
                          (height_px - 2 * margin) / (ny - 1))))
    return cell, int((width_px - (nx - 1) * cell) / 2), int((height_px - (ny - 1) * cell) / 2)


def validate_coordinates(data, nx, ny):
    nodes = list(data.get('pickup_nodes', [])) + list(data.get('delivery_nodes', []))
    nodes += list(data.get('start_poses', {}).values())
    for edge in data.get('directed_edges', []):
        nodes.extend((edge['from'], edge['to']))
    for node in nodes:
        if (not isinstance(node, (list, tuple)) or len(node) < 2
                or any(isinstance(v, bool) or not isinstance(v, int) for v in node[:2])
                or not (0 <= node[0] < nx and 0 <= node[1] < ny)):
            raise ValueError('Bản đồ chứa tọa độ nằm ngoài số ô đã cấu hình.')
