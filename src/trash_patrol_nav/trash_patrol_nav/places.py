import yaml

from .geometry import pose_from_xy_yaw, pose_is_finite


class Places:
    def __init__(self, path, logger):
        self._logger = logger
        self._places = {}
        self._load(path)

    def _load(self, path):
        if not path:
            self._logger.warning('places_file 未设置，L0/L1 不可用')
            return
        try:
            with open(path, 'r', encoding='utf-8') as stream:
                data = yaml.safe_load(stream) or {}
            self._places = dict(data.get('places', {}))
            self._logger.info(
                f'已加载 {len(self._places)} 个地点: {path}')
        except Exception as exc:
            self._logger.error(f'加载 places_file 失败: {exc}')

    def has(self, name):
        return name in self._places

    def pose_from_name(self, name, stamp):
        place = self._places.get(name)
        if not isinstance(place, dict):
            return None
        try:
            x = float(place['x'])
            y = float(place['y'])
            yaw = float(place.get('yaw', 0.0))
        except (KeyError, TypeError, ValueError):
            return None

        pose = pose_from_xy_yaw(x, y, yaw, stamp)
        return pose if pose_is_finite(pose) else None
