import json
import math
import re
from pathlib import Path

CLASSES = ['ball', 'goal', 'field_marking']
TOPICS = {name: '/d435_' + name + '/color/image_raw' for name in ['horizontal', 'normal']}


def workspace():
    # Resolve source from rospkg: works both via rosrun relay and direct import.
    import rospkg
    return Path(rospkg.RosPack().get_path('soccer_vision')).parent.parent


def safe_name(value):
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_-]*', value):
        raise ValueError('名称只允许字母、数字、下划线和短横线')
    return value


def read_labels(path):
    result = []
    for line in Path(path).read_text().splitlines():
        if not line.strip():
            continue
        values = line.split()
        if len(values) != 5:
            raise ValueError('标注应为 class cx cy width height: ' + str(path))
        cls = int(values[0])
        cx, cy, w, h = map(float, values[1:])
        if cls not in range(len(CLASSES)) or not all(math.isfinite(v) for v in [cx, cy, w, h]):
            raise ValueError('类别或坐标非法: ' + str(path))
        if w <= 0 or h <= 0 or min(cx-w/2, cy-h/2) < -0.00001 or max(cx+w/2, cy+h/2) > 1.00001:
            raise ValueError('框超出图像: ' + str(path))
        result.append([cls, cx, cy, w, h])
    return result


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2))
