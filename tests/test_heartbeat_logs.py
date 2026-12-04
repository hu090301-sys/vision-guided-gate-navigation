"""test_heartbeat_logs.py —— 把 §8.1 的心跳 5/5 数字钉在入库 JSON 上。"""

from __future__ import annotations

import json
from pathlib import Path

SITL = Path(__file__).resolve().parents[1] / "docs" / "sitl"


def test_heartbeat_trials_are_five_out_of_five():
    data = json.loads((SITL / "trials_heartbeat.json").read_text(encoding="utf-8"))
    assert data["trials"] == 5
    assert data["successes"] == 5
    assert data["success_rate"] == 1.0
    assert all(r["final_state"] == "FINISH" and r["exit_code"] == 0
               for r in data["results"])


def test_heartbeat_trial_durations_match_documented_range():
    data = json.loads((SITL / "trials_heartbeat.json").read_text(encoding="utf-8"))
    durations = [r["duration_s"] for r in data["results"]]
    assert min(durations) == 42.11
    assert max(durations) == 43.12
    assert all(0 <= d <= 60 for d in durations)
