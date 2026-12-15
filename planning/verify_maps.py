"""
Section 5.1 map verification CLI.

Prints the map facts Team B must record: node and edge counts, station and
intersection counts, edge travel-time variety and tick semantics.

    python -m planning.verify_maps
"""

import argparse
import json

from .maps import build_grid_map, build_topometric_map, verification_report


def main(argv=None):
    parser = argparse.ArgumentParser(description="Verify the ANTS arena maps")
    parser.add_argument("--json", default="", help="also write the report to this path")
    args = parser.parse_args(argv)

    report = verification_report()
    arena = build_topometric_map()
    grid = build_grid_map()

    print("ANTS map verification")
    print("---------------------")
    print(f"map_version:              {report['map_version']}")
    print(f"grid nodes:               {report['grid_nodes']}")
    print(f"grid obstacles:           {report['grid_obstacles']} of {report['grid_cells_total']} cells")
    print(f"topometric nodes:         {report['topometric_nodes']}")
    print(f"topometric edges:         {report['topometric_edges']}")
    print(f"topometric stations:      {report['topometric_stations']}")
    print(f"topometric intersections: {report['topometric_intersections']}")
    print(f"edge travel ticks:        {report['edge_travel_ticks']}")
    print(f"one node per tick:        {report['one_node_per_tick']}")
    print(f"tick length:              {report['tick_ms']} ms")
    print(f"cell pitch:               {report['cell_pitch_m']} m")
    print(f"arena size:               {report['arena_width_m']} m x {report['arena_length_m']} m")
    print(f"rover speed:              {report['rover_speed_m_s']} m/s")
    print(f"ticks per cell:           {report['ticks_per_cell']}")
    print(f"ticks per metre:          {report['ticks_per_m']}")
    print(f"dwell ticks:              {report['dwell_ticks']}")

    deviations = []
    if report["grid_nodes"] != 75:
        deviations.append(f"grid node count is {report['grid_nodes']}, expected 75")
    if report["topometric_nodes"] != 27:
        deviations.append(
            f"topometric node count is {report['topometric_nodes']}, expected 27"
        )
    if report["topometric_edges"] != 32:
        deviations.append(
            f"topometric edge count is {report['topometric_edges']}, expected 32"
        )
    if report["isolated_nodes"]:
        deviations.append(f"isolated nodes: {report['isolated_nodes']}")

    print()
    if deviations:
        print("Deviations from the documented counts:")
        for deviation in deviations:
            print(f"- {deviation}")
        return 1

    print("All documented counts match this implementation.")

    if args.json:
        payload = {
            "report": report,
            "grid": grid.as_dict(),
            "topometric": arena.as_dict(),
        }
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
