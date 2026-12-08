"""Tests for the command-line interface."""

import json
from pathlib import Path

from uav_deconfliction.cli import main

SCENARIO_DIR = Path(__file__).resolve().parent.parent / "scenarios"
HEAD_ON = str(SCENARIO_DIR / "03_conflict_head_on.json")


def test_text_run_writes_figure_and_report(tmp_path, capsys):
    code = main([HEAD_ON, "-o", str(tmp_path), "--no-animation"])
    assert code == 0
    assert (tmp_path / "03_conflict_head_on.png").exists()
    assert not (tmp_path / "03_conflict_head_on.gif").exists()
    assert "CONFLICT DETECTED" in (tmp_path / "report.txt").read_text(encoding="utf-8")
    assert "DRN-101" in capsys.readouterr().out


def test_json_output(tmp_path, capsys):
    code = main([str(SCENARIO_DIR), "-o", str(tmp_path), "--no-plots", "--no-animation", "--json"])
    assert code == 0
    results = json.loads(capsys.readouterr().out)
    assert len(results) >= 5
    assert all(r["status"] == r["expected_status"] for r in results)


def test_expected_status_mismatch_returns_1(tmp_path):
    scenario = json.loads(Path(HEAD_ON).read_text(encoding="utf-8"))
    scenario["expected_status"] = "clear"
    path = tmp_path / "wrong.json"
    path.write_text(json.dumps(scenario), encoding="utf-8")
    assert main([str(path), "-o", str(tmp_path), "--no-plots", "--no-animation"]) == 1


def test_missing_file_returns_2(tmp_path, capsys):
    assert main([str(tmp_path / "missing.json"), "-o", str(tmp_path)]) == 2
    assert "error" in capsys.readouterr().err


def test_empty_directory_returns_2(tmp_path):
    empty = tmp_path / "empty"
    empty.mkdir()
    assert main([str(empty), "-o", str(tmp_path), "--no-plots", "--no-animation"]) == 2


def test_bad_safety_buffer_returns_2(tmp_path):
    scenario = json.loads(Path(HEAD_ON).read_text(encoding="utf-8"))
    scenario["safety_buffer"] = -5
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(scenario), encoding="utf-8")
    assert main([str(path), "-o", str(tmp_path), "--no-plots", "--no-animation"]) == 2
