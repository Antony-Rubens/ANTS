"""Section 5: the settings file that holds the Team A answers."""

import json

import pytest

from planning import allocation, maps
from planning.settings import SettingsError, load_settings, update_settings


def test_shipped_settings_load_and_have_every_block():
    settings = load_settings()
    assert set(settings) >= {"map", "allocation", "replanning", "dashboard"}
    for block in ("map", "allocation", "replanning", "dashboard"):
        assert settings[block]["answers"]


def test_map_block_matches_the_built_map():
    settings = load_settings()["map"]
    assert settings["map_version"] == maps.MAP_VERSION
    assert settings["cell_pitch_m"] == maps.CELL_PITCH_M
    assert settings["grid_cols"] == maps.GRID_COLS
    assert settings["grid_rows"] == maps.GRID_ROWS
    assert settings["tick_ms"] == maps.TICK_MS
    assert settings["rover_speed_m_s"] == maps.ROVER_SPEED_M_S
    assert settings["dwell_ticks"] == maps.DWELL_TICKS
    assert {tuple(cell) for cell in settings["station_cells"]} == set(maps.STATION_CELLS)


def test_allocation_block_matches_the_code_defaults():
    settings = load_settings()["allocation"]
    assert settings["battery_unit"] == allocation.BATTERY_UNIT
    assert settings["battery_percent_per_m"] == allocation.BATTERY_PERCENT_PER_M
    assert settings["battery_reserve_percent"] == allocation.BATTERY_RESERVE_PERCENT
    assert settings["low_battery_percent"] == allocation.LOW_BATTERY_PERCENT
    assert settings["battery_penalty_ticks"] == allocation.BATTERY_PENALTY_TICKS
    assert settings["priority_discount_ticks"] == allocation.PRIORITY_DISCOUNT_TICKS
    assert settings["max_priority_level"] == allocation.MAX_PRIORITY_LEVEL
    assert settings["max_moves_per_task"] == allocation.MAX_MOVES_PER_TASK
    assert tuple(settings["charger_nodes"]) == allocation.CHARGER_NODES


def test_replanning_and_dashboard_blocks_are_readable():
    settings = load_settings()
    for key in (
        "pose_age_replan_s",
        "blocked_ticks_replan",
        "min_replan_interval_ticks",
        "max_retries",
        "cbs_node_limit",
        "planner_time_limit_s",
    ):
        assert key in settings["replanning"]
    assert settings["dashboard"]["controls_wheels"] is False
    assert "token_env" in settings["dashboard"]


def test_missing_file_is_a_clear_error(tmp_path):
    with pytest.raises(SettingsError, match="not found"):
        load_settings(tmp_path / "absent.json")


def test_bad_json_is_a_clear_error(tmp_path):
    path = tmp_path / "bad.json"
    path.write_text("{not json", encoding="utf-8")
    with pytest.raises(SettingsError, match="not valid JSON"):
        load_settings(path)


def test_low_battery_below_reserve_is_rejected(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text(json.dumps(_copy_of_shipped()), encoding="utf-8")
    with pytest.raises(SettingsError, match="low_battery_percent"):
        update_settings(
            {"allocation": {"low_battery_percent": 5.0}},
            path=path,
        )


def test_update_settings_writes_and_reloads(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text(json.dumps(_copy_of_shipped()), encoding="utf-8")
    merged = update_settings(
        {"map": {"confirmed_by_team_a": True, "confirmed_by": "Team A"}},
        path=path,
    )
    assert merged["map"]["confirmed_by_team_a"] is True
    assert load_settings(path)["map"]["confirmed_by"] == "Team A"


def test_unknown_block_is_rejected(tmp_path):
    path = tmp_path / "settings.json"
    path.write_text(json.dumps(_copy_of_shipped()), encoding="utf-8")
    with pytest.raises(SettingsError, match="unknown block"):
        update_settings({"nonsense": {}}, path=path)


def _copy_of_shipped():
    return load_settings()
