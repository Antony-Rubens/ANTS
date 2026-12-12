"""
One editable place for the values that wait on Team A.

`config/team_b_settings.json` holds every number or name that Team A must
confirm. Each block names its input ID from
`docs/TEAM_B_INPUTS_FROM_TEAM_A.md`. When an answer arrives, edit the JSON and
run the tests; a value that disagrees with the code makes the test fail with a
message that names the file to change.

The loader does not read the file at import time, so tests and tools can pass a
different path. Nothing in this module writes the file.
"""

from copy import deepcopy
import json
import os

SETTINGS_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "config",
    "team_b_settings.json",
)

REQUIRED_BLOCKS = ("map", "allocation", "replanning", "dashboard")

# Ranges that protect a typo from a long benchmark run.
RANGES = {
    ("map", "cell_pitch_m"): (0.1, 10.0),
    ("map", "grid_cols"): (1, 200),
    ("map", "grid_rows"): (1, 200),
    ("map", "tick_ms"): (1, 1000),
    ("map", "rover_speed_m_s"): (0.01, 5.0),
    ("map", "dwell_ticks"): (0, 100),
    ("allocation", "battery_percent_per_m"): (0.0, 20.0),
    ("allocation", "battery_reserve_percent"): (0.0, 100.0),
    ("allocation", "low_battery_percent"): (0.0, 100.0),
    ("allocation", "battery_penalty_ticks"): (0, 100000),
    ("allocation", "priority_discount_ticks"): (0, 100000),
    ("allocation", "max_priority_level"): (0, 100),
    ("allocation", "max_moves_per_task"): (0, 100),
    ("replanning", "pose_age_replan_s"): (0.0, 600.0),
    ("replanning", "blocked_ticks_replan"): (0, 100000),
    ("replanning", "min_replan_interval_ticks"): (0, 100000),
    ("replanning", "max_retries"): (0, 100),
    ("replanning", "cbs_node_limit"): (1, 10_000_000),
    ("replanning", "planner_time_limit_s"): (0.1, 600.0),
    ("dashboard", "live_feed_port"): (1, 65535),
    ("dashboard", "log_limit"): (1, 10_000_000),
}


class SettingsError(ValueError):
    """Raised when the settings file is missing or not usable."""


def default_settings():
    """Return a deep copy of the shipped settings file."""

    with open(SETTINGS_PATH, "r", encoding="utf-8") as handle:
        return json.load(handle)


def _check(settings):
    if not isinstance(settings, dict):
        raise SettingsError("settings must be a JSON object")
    for block in REQUIRED_BLOCKS:
        if not isinstance(settings.get(block), dict):
            raise SettingsError(f"missing block: {block}")

    map_block = settings["map"]
    if len(map_block.get("station_cells", [])) == 0:
        raise SettingsError("map.station_cells must not be empty")
    for cell in map_block["station_cells"]:
        if (not isinstance(cell, list) or len(cell) != 2
                or not all(isinstance(v, int) for v in cell)):
            raise SettingsError("each station cell must be [x, y] with whole numbers")

    for (block, key), (low, high) in RANGES.items():
        if key not in settings[block]:
            raise SettingsError(f"missing value: {block}.{key}")
        value = settings[block][key]
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            raise SettingsError(f"{block}.{key} must be a number")
        if not low <= value <= high:
            raise SettingsError(f"{block}.{key} out of range {low}..{high}")

    if settings["allocation"]["low_battery_percent"] <= settings["allocation"]["battery_reserve_percent"]:
        raise SettingsError("low_battery_percent must be above battery_reserve_percent")
    if map_block["grid_cols"] < 1 or map_block["grid_rows"] < 1:
        raise SettingsError("grid size must be positive")
    if not settings["allocation"]["charger_nodes"]:
        raise SettingsError("allocation.charger_nodes must not be empty")
    if not isinstance(settings["dashboard"]["token_env"], str):
        raise SettingsError("dashboard.token_env must be a string")
    return settings


def load_settings(path=None):
    """Read and validate the settings file.

    Raises SettingsError with a short message, never a bare JSON error.
    """

    path = path or SETTINGS_PATH
    try:
        with open(path, "r", encoding="utf-8") as handle:
            settings = json.load(handle)
    except FileNotFoundError:
        raise SettingsError(f"settings file not found: {path}")
    except json.JSONDecodeError as exc:
        raise SettingsError(f"settings file is not valid JSON: {exc.msg}")
    return _check(settings)


def update_settings(values, path=None):
    """Merge a nested update into the settings file and validate it.

    Used by tooling and tests only. The result is written back with the same
    layout, so a Team A answer is a two-line edit or one call.
    """

    path = path or SETTINGS_PATH
    settings = load_settings(path)
    merged = deepcopy(settings)
    for block, changes in values.items():
        if block not in merged or not isinstance(merged[block], dict):
            raise SettingsError(f"unknown block: {block}")
        if not isinstance(changes, dict):
            raise SettingsError(f"block {block} must be an object")
        merged[block].update(changes)
    _check(merged)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(merged, handle, indent=2)
        handle.write("\n")
    return merged


def block(name, path=None):
    """Return one block, e.g. ``block("replanning")``."""

    return load_settings(path)[name]
