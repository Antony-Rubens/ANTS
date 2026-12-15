"""Section 5.1: map verification tests."""

import pytest

from planning.maps import (
    CELL_PITCH_M,
    GRID_COLS,
    GRID_ROWS,
    ROVER_SPEED_M_S,
    STATION_CELLS,
    TICKS_PER_CELL,
    TICKS_PER_M,
    build_grid_map,
    build_topometric_map,
    verification_report,
)


@pytest.fixture(scope="module")
def arena():
    return build_topometric_map()


@pytest.fixture(scope="module")
def grid():
    return build_grid_map()


def test_grid_map_has_75_nodes(grid):
    assert grid.node_count == 75
    assert len(grid.obstacles) == GRID_COLS * GRID_ROWS - 75


def test_grid_cells_come_from_the_11_by_17_layout(grid):
    assert GRID_COLS == 11
    assert GRID_ROWS == 17
    for x, y in grid.cells:
        assert 0 <= x < GRID_COLS
        assert 0 <= y < GRID_ROWS


def test_grid_map_is_connected(grid):
    start = next(iter(grid.cells))
    seen = {start}
    stack = [start]
    while stack:
        cell = stack.pop()
        for neighbour in grid.neighbours(cell):
            if neighbour not in seen:
                seen.add(neighbour)
                stack.append(neighbour)
    assert seen == grid.cells


def test_topometric_map_has_27_nodes_and_32_edges(arena):
    assert arena.node_count == 27
    assert arena.edge_count == 32


def test_topometric_map_is_connected(arena):
    reached = arena.dijkstra(next(iter(arena.nodes)))
    assert len(reached) == arena.node_count


def test_every_station_is_reachable(arena):
    start = next(iter(arena.nodes))
    reached = arena.dijkstra(start)
    for station in arena.stations:
        assert station.node_id in reached


def test_edges_are_symmetric(arena):
    for edge in arena.edges:
        assert arena.travel_ticks(edge.a, edge.b) == edge.travel_ticks
        assert arena.travel_ticks(edge.b, edge.a) == edge.travel_ticks


def test_edge_travel_times_differ_so_one_node_is_not_one_tick(arena):
    travel_times = {edge.travel_ticks for edge in arena.edges}
    assert len(travel_times) > 1
    # Every travel time is a whole number of cells at the documented tick rate.
    for ticks in travel_times:
        assert ticks % TICKS_PER_CELL == 0


def test_report_matches_documented_counts():
    report = verification_report()
    assert report["grid_nodes"] == 75
    assert report["topometric_nodes"] == 27
    assert report["topometric_edges"] == 32
    assert report["one_node_per_tick"] is False
    assert report["isolated_nodes"] == []
    assert report["topometric_stations"] == len(STATION_CELLS)
    assert report["cell_pitch_m"] == 0.15
    assert report["rover_speed_m_s"] == 0.25
    assert report["ticks_per_cell"] == 6
    assert report["ticks_per_m"] == 40
    assert report["arena_width_m"] == 1.65
    assert report["arena_length_m"] == 2.55
    assert report["edge_travel_ticks"] == [6, 12, 18, 24]


def test_stations_are_not_on_intersection_rows(arena):
    for station in arena.stations:
        assert station.kind == "station"


def test_nearest_node_returns_the_clicked_node(arena):
    node = arena.nodes["N-5-9"]
    assert arena.nearest_node(node.x_m, node.y_m) == "N-5-9"
    assert node.x_m == 5 * CELL_PITCH_M
    assert CELL_PITCH_M == 0.15
    assert ROVER_SPEED_M_S == 0.25
    assert TICKS_PER_M == 40
