"""Remember the last applied design without creating a user map file."""
import json
from pathlib import Path

STATE_FILE = Path(__file__).with_name('last_map.json')


def remember_map(design, path=None):
    target = Path(path or STATE_FILE)
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(design, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(target)


def restore_map(path=None):
    from config import settings
    try:
        design = json.loads(Path(path or STATE_FILE).read_text(encoding='utf-8'))
        if isinstance(design, dict) and settings.load_custom_map(map_data=design):
            return True
    except (OSError, ValueError, TypeError):
        pass
    settings.reset_to_default_map()
    return False
