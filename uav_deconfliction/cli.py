"""
Command-line interface.

Examples::

    python -m uav_deconfliction                         # every scenario in ./scenarios
    python -m uav_deconfliction scenarios/03_conflict_head_on.json
    python -m uav_deconfliction my_scenarios/ --no-animation --output-dir results
    python -m uav_deconfliction scenarios/05_conflict_busy_airspace.json --json

Exit codes:
    0  every scenario was checked (and matched its expected_status, if given)
    1  at least one scenario's status differed from its expected_status
    2  an input file could not be loaded

Author: Subhrajit Mahana
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional, Sequence

from .data_loader import Scenario, ScenarioFormatError, load_scenario, load_scenarios
from .engine import DeconflictionSystem, Status

DEFAULT_SCENARIO_DIR = Path("scenarios")
DEFAULT_OUTPUT_DIR = Path("outputs")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m uav_deconfliction",
        description="Check drone missions for conflicts in 3D space and time.",
    )
    parser.add_argument("inputs", nargs="*", type=Path,
                        help=f"scenario JSON files or folders (default: {DEFAULT_SCENARIO_DIR}/)")
    parser.add_argument("-o", "--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR,
                        help=f"folder for figures, animations and the report (default: {DEFAULT_OUTPUT_DIR}/)")
    parser.add_argument("--no-plots", action="store_true", help="skip the PNG figures")
    parser.add_argument("--no-animation", action="store_true", help="skip the 4D GIF animations")
    parser.add_argument("--frames", type=int, default=120,
                        help="base number of animation frames (default: 120)")
    parser.add_argument("--json", action="store_true",
                        help="print results as JSON instead of text")
    return parser


def _load(inputs: Sequence[Path]) -> List[Scenario]:
    scenarios: List[Scenario] = []
    for item in inputs or [DEFAULT_SCENARIO_DIR]:
        scenarios.extend(load_scenarios(item) if item.is_dir() else [load_scenario(item)])
    return scenarios


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = _build_parser().parse_args(argv)
    try:
        scenarios = _load(args.inputs)
    except ScenarioFormatError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    if not scenarios:
        print("error: no scenario files found", file=sys.stderr)
        return 2

    if not (args.no_plots and args.no_animation):
        # Imported lazily so text-only runs do not pay for matplotlib.
        from .visualization import render_animation, render_scenario_figure

    mismatches = 0
    report_lines: List[str] = []
    json_results = []

    for scenario in scenarios:
        try:
            system = DeconflictionSystem(scenario.safety_buffer)
        except ValueError as error:
            print(f"error: {scenario.name}: {error}", file=sys.stderr)
            return 2
        result = system.check_mission(scenario.primary, scenario.flights)

        expected = scenario.expected_status
        matches = expected is None or expected == result.status.value
        mismatches += not matches

        text = f"=== {scenario.name} ===\n{result.explain()}"
        if not matches:
            text += f"\n  !! expected status {expected!r}, got {result.status.value!r}"
        report_lines.append(text)

        outputs = []
        if result.status is not Status.INVALID:
            if not args.no_plots:
                outputs.append(render_scenario_figure(scenario, result, args.output_dir / f"{scenario.slug}.png"))
            if not args.no_animation:
                outputs.append(render_animation(scenario, result, args.output_dir / f"{scenario.slug}.gif",
                                                frames=args.frames))

        if args.json:
            entry = result.to_dict()
            entry.update(scenario=scenario.name, expected_status=expected,
                         outputs=[str(p) for p in outputs])
            json_results.append(entry)
        else:
            print(text)
            for output in outputs:
                print(f"  -> wrote {output}")
            print()

    if args.json:
        print(json.dumps(json_results, indent=2))

    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / "report.txt").write_text("\n\n".join(report_lines) + "\n", encoding="utf-8")
    if not args.json:
        print(f"Report written to {args.output_dir / 'report.txt'}")
    return 1 if mismatches else 0


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
