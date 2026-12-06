"""Optimization jobs: validation, progress, saved top-k results and cancelling."""

import json
import re

import pytest

from cutin.interfaces.web import inputs

SEARCH = {
    "aggressiveness": 3,
    "top_k": 2,
    "max_attempts": 8,
    "n_initial": 4,
    "optimizer_seed": 17,
}


def payload(defaults, **overrides):
    body = {
        "scenario": defaults["scenario"],
        "simulation": defaults["simulation"],
        "evaluation": defaults["evaluation"],
        "search": dict(SEARCH),
        "name": "Input 1",
    }
    body.update(overrides)
    return body


def test_defaults_describe_levels_and_optimizer_ranges(defaults):
    search = defaults["search"]
    assert [level["level"] for level in search["levels"]] == [1, 2, 3, 4, 5]
    assert search["aggressiveness"] == 5 and search["top_k"] == 5
    assert search["levels"][-1] == {"level": 5, "ttc_lower_s": 0.0, "lct_lower_s": 0.0}
    assert search["max_attempts"] == 100 and search["n_initial"] == 30
    if search["available"]:
        assert [p["name"] for p in search["parameters"]] == [
            "lane_change_duration_s",
            "target_gap_m",
            "initial_speed_mps",
            "initial_relative_distance_m",
        ]


def test_search_saves_top_k_in_requested_level(
    web, defaults, http, fake_search, wait_for_job
):
    status, content, _ = http(web, "POST", "/api/optimize", payload(defaults))
    assert status == 202
    job = wait_for_job(web, json.loads(content)["id"])
    assert job["state"] == "done" and job["completed"] == 8 and job["total"] == 8
    assert job["in_level"] == 4 and job["levels"] == {"2": 3, "3": 4, "5": 1}
    assert job["best_score_s"] == pytest.approx(0.5)
    # Only even attempts are measured Ag 3. Keep the two closest to zero.
    assert [(r["rank"], r["attempt"]) for r in job["results"]] == [(1, 8), (2, 6)]
    assert fake_search.requests[0].settings.aggressiveness == 3
    first = job["results"][0]["id"]
    assert re.fullmatch(r"\d{8}-\d{6}-Input 1-1", first)
    status, content, _ = http(web, "GET", "/api/runs/" + first.replace(" ", "%20"))
    saved = json.loads(content)
    assert status == 200 and set(saved) == {"record", "metrics"}
    search = saved["metrics"]["search"]
    assert search["rank"] == 1 and search["attempt"] == 8 and search["kept"] == 2
    assert search["parameters"]["cutin_offset_m"] == pytest.approx(8)
    assert saved["metrics"]["robustness"]["aggressiveness"] == 3
    assert saved["metrics"]["robustness"]["targets"] == {
        "ttc_lower_s": 3.0,
        "lct_lower_s": 3.1,
    }
    assert search["score_s"] == pytest.approx(0.5)
    assert saved["metrics"]["robustness"]["score_s"] == search["score_s"]


def test_search_with_too_few_matches_reports_note(web, defaults, http, wait_for_job):
    body = payload(defaults, search={**SEARCH, "top_k": 10})
    job = wait_for_job(
        web, json.loads(http(web, "POST", "/api/optimize", body)[1])["id"]
    )
    assert len(job["results"]) == 4
    assert job["note"] == "Found 4 scenarios in measured Ag 3. Requested 10."


def test_search_is_validated_before_starting(web, defaults, http, fake_search):
    bad = [
        payload(defaults, search={**SEARCH, "aggressiveness": 0}),
        payload(defaults, search={**SEARCH, "aggressiveness": 6}),
        payload(defaults, search={**SEARCH, "aggressiveness": 2.5}),
        payload(defaults, search={**SEARCH, "top_k": 0}),
        payload(defaults, search={**SEARCH, "top_k": inputs.MAX_TOP_K + 1}),
        payload(defaults, search={**SEARCH, "max_attempts": inputs.MAX_ATTEMPTS + 1}),
        payload(defaults, search={**SEARCH, "n_initial": 9}),
        payload(defaults, search={**SEARCH, "extra": 1}),
        payload(defaults, name="Default"),
        payload(defaults, name="a/b"),
        {**payload(defaults), "surprise": 1},
    ]
    for body in bad:
        status, content, _ = http(web, "POST", "/api/optimize", body)
        assert status == 400, body
        assert "error" in json.loads(content)
    body = payload(defaults)
    del body["search"]
    assert http(web, "POST", "/api/optimize", body)[0] == 400
    assert not fake_search.requests and not list(web.directory.iterdir())


def test_search_blocks_other_runs_and_can_be_cancelled(
    web, defaults, http, fake_search, gate, wait_for_job
):
    fake_search.gate = gate
    status, content, _ = http(web, "POST", "/api/optimize", payload(defaults))
    identifier = json.loads(content)["id"]
    assert status == 202
    assert http(web, "POST", "/api/optimize", payload(defaults))[0] == 409
    assert http(web, "POST", "/api/runs", defaults)[0] == 409
    running = wait_for_job(web, identifier, states=("running",))
    assert running["state"] == "running"
    status, content, _ = http(web, "POST", f"/api/optimize/{identifier}/cancel", {})
    assert status == 200
    job = wait_for_job(web, identifier, states=("cancelled",))
    assert job["state"] == "cancelled" and job["results"] == []
    assert not list(web.directory.iterdir())
    # The lock is free again afterwards.
    assert http(web, "POST", "/api/runs", {**defaults, "save": False})[0] == 200


def test_failed_search_reports_error_and_frees_the_lock(
    web, defaults, http, wait_for_job
):
    def boom(request, progress, cancelled):
        raise RuntimeError("optimizer exploded")

    web.searcher = boom
    identifier = json.loads(http(web, "POST", "/api/optimize", payload(defaults))[1])[
        "id"
    ]
    job = wait_for_job(web, identifier)
    assert job["state"] == "error" and "optimizer exploded" in job["error"]
    assert http(web, "POST", "/api/runs", {**defaults, "save": False})[0] == 200


def test_unknown_search_ids_are_not_found(web, http):
    assert http(web, "GET", "/api/optimize/" + "0" * 32)[0] == 404
    assert http(web, "POST", "/api/optimize/" + "0" * 32 + "/cancel", {})[0] == 404
    assert http(web, "POST", "/api/optimize/nope/cancel", {})[0] == 404


def test_search_requests_need_the_same_origin_headers(web, defaults, http):
    status, _, _ = http(
        web,
        "POST",
        "/api/optimize",
        payload(defaults),
        headers={"Origin": "http://evil"},
    )
    assert status == 403
    status, _, _ = http(
        web,
        "POST",
        "/api/optimize",
        payload(defaults),
        headers={"X-Cutin-Request": "0"},
    )
    assert status == 403


def test_search_space_rejects_a_road_that_is_too_short(defaults):
    pytest.importorskip("sklearn")
    scenario = inputs.parse_scenario(defaults["scenario"])
    inputs.check_search_space(scenario)
    from dataclasses import replace

    short = replace(scenario, road=replace(scenario.road, length_m=80))
    with pytest.raises(ValueError, match="road is too short"):
        inputs.check_search_space(short)


def test_real_optimizer_runs_end_to_end(tmp_path, defaults, http, wait_for_job):
    pytest.importorskip("sklearn")
    pytest.importorskip("highway_env")
    from threading import Thread

    from cutin.interfaces.web.server import WebServer

    server = WebServer(tmp_path, 0)  # Real searcher and real simulator.
    Thread(target=server.serve_forever, daemon=True).start()
    try:
        body = payload(
            defaults,
            search={**SEARCH, "aggressiveness": 5, "max_attempts": 6, "n_initial": 6},
        )
        status, content, _ = http(server, "POST", "/api/optimize", body)
        assert status == 202
        job = wait_for_job(server, json.loads(content)["id"])
        assert job["state"] == "done", job
        assert job["completed"] == 6
        assert sum(job["levels"].values()) == 6
        assert job["unscored"] <= 2
        assert job["best_score_s"] == min(
            (result["score_s"] for result in job["results"]), default=None
        )
        for result in job["results"]:  # Whatever was kept is replayable.
            run = result["id"].replace(" ", "%20")
            assert http(server, "GET", f"/api/runs/{run}")[0] == 200
    finally:
        server.shutdown()
        server.server_close()
