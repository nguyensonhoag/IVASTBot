"""Loads waypoints + aliases and resolves spoken phrases to waypoint keys.

Shared by session_node (intent gate) and guide_node (action dispatcher) so the
two never disagree on what counts as a known room.
"""

import os
from typing import Iterable, Optional

import yaml

from ament_index_python.packages import get_package_share_directory


def _expand_candidates(explicit: str, package: str, subdir: str, filename: str) -> Iterable[str]:
    if explicit:
        yield os.path.expanduser(explicit)
        return
    try:
        share = get_package_share_directory(package)
        yield os.path.join(share, subdir, filename)
    except Exception:
        pass
    yield os.path.expanduser(f'~/ivastbot_ws/src/{package}/{subdir}/{filename}')


def resolve_waypoints_path(explicit: str = '') -> str:
    for c in _expand_candidates(explicit, 'navigation', 'maps', 'my_map_waypoints.yaml'):
        if os.path.exists(c):
            return c
    raise FileNotFoundError(
        'No waypoints YAML found. Set the `waypoints_file` parameter explicitly.'
    )


def resolve_aliases_path(explicit: str = '') -> str:
    for c in _expand_candidates(explicit, 'conversation_pipeline', 'config', 'waypoint_aliases.yaml'):
        if os.path.exists(c):
            return c
    raise FileNotFoundError(
        'No aliases YAML found. Set the `aliases_file` parameter explicitly.'
    )


class WaypointMatcher:
    """Substring-based matcher: alias appearing inside the utterance wins.

    Longer aliases take precedence so "phòng nghiên cứu robot" beats "robot"
    when both appear in the configured alias list.
    """

    def __init__(self, waypoints: dict, aliases: dict):
        self.waypoints = waypoints or {}
        self.aliases = aliases or {}

    @classmethod
    def from_files(cls, waypoints_path: str, aliases_path: str) -> 'WaypointMatcher':
        with open(waypoints_path) as f:
            wp = (yaml.safe_load(f) or {}).get('waypoints', {})
        with open(aliases_path) as f:
            al = (yaml.safe_load(f) or {}).get('aliases', {})
        return cls(wp, al)

    def find(self, text: str) -> Optional[str]:
        if not text:
            return None
        txt = text.lower()
        best_key = None
        best_len = 0
        for key, aliases in self.aliases.items():
            if key not in self.waypoints:
                continue
            for alias in aliases:
                a = alias.lower()
                if a and a in txt and len(a) > best_len:
                    best_key = key
                    best_len = len(a)
        if best_key is not None:
            return best_key
        # Fallback: caller passed the raw waypoint key (e.g. 'phong_robot')
        key = text.strip().lower().replace(' ', '_')
        if key in self.waypoints:
            return key
        return None
