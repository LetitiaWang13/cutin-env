"""Optional Chromium smoke; run with uv's --with playwright dependency."""

import json
import os
import re
import time
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from urllib.parse import quote

from playwright.sync_api import expect, sync_playwright

from cutin.config import EvaluationConfig
from cutin.evaluation.evaluator import Evaluator
from cutin.generation.optim.optim_generator import SearchAttempt, SearchReport
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    measured_level,
)
from cutin.interfaces.web.search import Cancelled
from cutin.interfaces.web.server import WebServer
from cutin.simulation.adapters.highway_env.adapter import HighwayEnvAdapter

# (trigger gap m, initial speed difference m/s)
CANDIDATES = ((6.0, 4.0), (8.0, 5.0), (10.0, 5.0))


def smoke_search(request, progress, cancelled):
    """Use deterministic close cut-ins to exercise saving and replay."""
    settings, base = request.settings, request.base
    targets = AggressivenessTranslator().translate(settings.aggressiveness)
    evaluator = Evaluator(EvaluationConfig(robustness_targets=targets))
    adapter = HighwayEnvAdapter(request.simulation)
    attempts = []
    for number in range(1, settings.max_attempts + 1):
        if cancelled():
            raise Cancelled
        gap, closing_speed = CANDIDATES[(number - 1) % len(CANDIDATES)]
        offset = gap + 5 + base.cutin_controller.warmup_s * closing_speed - 1
        if settings.aggressiveness == 3:  # Exercise the no-results state.
            offset, closing_speed = 38, -5
        scenario = replace(
            base,
            cutin=replace(
                base.cutin,
                x_m=base.ego.x_m + offset,
                speed_mps=base.ego.speed_mps - closing_speed,
            ),
            cutin_controller=replace(
                base.cutin_controller, target_gap_m=gap, lane_change_duration_s=1.6
            ),
        )
        record = adapter.run(scenario)
        result = evaluator.evaluate(record)
        level = measured_level(result.pairs[1].min_ttc_s, result.lane_change_time_s)
        attempts.append(SearchAttempt(number, record, result, level))
        progress(attempts)
        time.sleep(0.15)
    return SearchReport(
        targets, tuple(attempts), settings.aggressiveness, settings.top_k
    )


with TemporaryDirectory() as directory:
    server = WebServer(Path(directory), 0, searcher=smoke_search)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with sync_playwright() as p:
            executable = os.environ.get("PLAYWRIGHT_CHROMIUM_EXECUTABLE")
            browser = p.chromium.launch(executable_path=executable)
            page = browser.new_page(viewport={"width": 1400, "height": 1050})
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto(f"http://127.0.0.1:{server.server_port}/?autorun=0")
            expect(page.locator("#status")).to_contain_text("Ready.")
            assert page.locator("#scenario-form input[type=range]").count() == 4
            invalid_front = page.get_by_label("Front x (m)", exact=True)
            invalid_front.fill("55.05")
            expect(page.locator("#position-errors")).to_be_visible()
            expect(page.locator("#position-errors")).to_contain_text("ego/front")
            expect(page.locator("#position-errors")).to_contain_text("5.100 m")
            expect(
                page.get_by_role("button", name="Optimize and save")
            ).to_be_disabled()
            expect(invalid_front).to_have_attribute("aria-invalid", "true")
            page.get_by_role("button", name="Reset to defaults").click()
            expect(page.locator("#position-errors")).to_be_hidden()
            expect(page.get_by_role("button", name="Optimize and save")).to_be_enabled()
            positions = [
                page.get_by_label(f"{role} x (m)", exact=True).bounding_box()
                for role in ("Ego", "Front")
            ]
            assert positions[0]["x"] < positions[1]["x"]
            assert len({box["y"] for box in positions}) == 1
            seed = page.get_by_label("Scenario seed", exact=True)
            first_seed = seed.input_value()
            assert first_seed != "17", "the seed is random on page load"
            assert page.get_by_label("Ego speed (m/s) slider", exact=True).count() == 0
            slider = page.get_by_label("Scenarios to keep slider", exact=True)
            number = page.get_by_label("Scenarios to keep", exact=True)
            slider.fill("4")
            expect(number).to_have_value("4")
            slider.press("ArrowRight")
            expect(number).to_have_value("5")
            number.fill("11")
            expect(number).to_have_value("11")
            expect(slider).to_have_value("10")
            expect(page.locator(".keep-field .precision-hint")).to_be_visible()
            page.get_by_label("Ego speed (m/s)", exact=True).fill("26.425")
            front = page.get_by_label("Front x (m)", exact=True)
            front.fill("1234.125")
            expect(front).to_have_value("1234.125")
            expect(page.locator("#offsets")).to_contain_text("+1184.13 m")
            assert page.get_by_label("Cut-in x (m)").count() == 0, "cut-in is optimized"
            assert page.get_by_label("Merge gap threshold (m)").count() == 0
            speeds = [
                page.get_by_label(f"{role} speed (m/s)", exact=True).bounding_box()
                for role in ("Ego", "Front")
            ]
            assert len({box["y"] for box in speeds}) == 1
            assert not page.locator(".advanced").evaluate("el => el.open")
            page.locator(".advanced summary").click()
            expect(page.get_by_label("Physics Hz", exact=True)).to_have_value("30")
            expect(page.get_by_label("Controller Hz", exact=True)).to_have_value("10")
            expect(page.get_by_label("Simulations (max)")).to_have_value("100")
            expect(page.get_by_label("Random starts")).to_have_value("30")
            # Leave Advanced open: later steps edit the search budget.
            assert page.locator("input[name=level]").count() == 5
            expect(page.locator('input[name=level][value="5"]')).to_be_checked()
            expect(page.locator("#level-hint")).to_contain_text("TTC > 0 s and < 2 s")
            page.locator('input[name=level][value="3"]').check()
            expect(page.locator("#level-hint")).to_contain_text("TTC > 3 s and < 4.9 s")
            expect(page.locator("#search-ranges")).to_contain_text(
                "start offset ahead of ego 0–40 m"
            )
            page.locator('input[name=level][value="5"]').check()
            page.get_by_label("Simulations (max)").fill("6")
            page.get_by_label("Random starts").fill("3")
            page.get_by_label("Scenarios to keep", exact=True).fill("2")
            # Number fields remain authoritative even when the quick slider
            # cannot represent the typed precision/range.
            expect(page.locator("#run-name")).to_have_value("Input 1")
            used_seed = seed.input_value()
            page.get_by_role("button", name="Optimize and save").click()
            expect(page.locator("#progress-box")).to_be_visible()
            expect(page.locator("#progress-text")).to_contain_text("of 6")
            expect(page.get_by_role("button", name="Optimizing…")).to_be_disabled()
            expect(page.locator("#status")).to_contain_text("Loaded", timeout=60000)
            expect(page.locator("#progress-box")).to_be_hidden()
            expect(page.locator("#run-feedback")).to_contain_text("Kept 2 of 2")
            expect(page.locator("#run-feedback")).to_contain_text("measured Ag 5")
            expect(page.locator("#saved option:checked")).to_have_text(
                "Input 1 · result 1"
            )
            assert page.locator("#saved option").count() == 2
            expect(page.locator("#result-detail")).to_contain_text(
                "Optimizer result 1 of 2 (target Ag 5)"
            )
            expect(page.locator("#run-name")).to_have_value("Input 2")
            page.get_by_role("button", name="Go to loaded replay").click()
            expect(page.locator("#play")).to_be_focused()
            (folder,) = Path(directory).glob("*-Input 1-1")
            assert re.fullmatch(r"\d{8}-\d{6}-Input 1-1", folder.name)
            assert (folder / "record.json").is_file()
            assert len(list(Path(directory).glob("*-Input 1-*"))) == 2
            saved = page.request.get(
                f"http://127.0.0.1:{server.server_port}/api/runs/{quote(folder.name)}"
            ).json()
            assert saved["record"]["scenario"]["seed"] == int(used_seed)
            assert seed.input_value() != used_seed, "a new input draws a new seed"
            assert saved["record"]["scenario"]["ego"]["speed_mps"] == 26.425
            assert saved["record"]["scenario"]["front"]["x_m"] == 1234.125
            metrics = saved["metrics"]
            score = metrics["robustness"]["score_s"]
            assert score is not None and score > 0
            (cutin_pair,) = [p for p in metrics["pairs"] if p["other_role"] == "cut_in"]
            expect(page.locator("#fig-ttc")).to_have_text(
                f"{cutin_pair['min_ttc_s']:.3f} s"
            )
            expect(page.locator("#fig-lct")).to_have_text(
                f"{metrics['lane_change_time_s']:.3f} s"
            )
            expect(page.locator("#fig-lct-label")).to_have_text("LCT (duration)")
            expect(page.locator("#fig-score")).to_have_text(f"{score:.3f} s")
            expect(page.locator("#fig-score-label")).to_have_text("Robustness score")
            expect(page.locator("#fig-ttc-note")).to_contain_text("limit at least 0 s")
            expect(page.locator("#fig-lct-note")).to_contain_text("limit at least 0 s")
            assert page.locator("#pairs, #metrics, #assessment").count() == 0
            page.get_by_role("button", name="Reset to defaults").click()
            expect(front).to_have_value("170")
            expect(page.locator("#position-errors")).to_be_hidden()
            expect(page.get_by_role("button", name="Optimize and save")).to_be_enabled()
            assert seed.input_value() != used_seed, "reset draws a new seed"
            # A level with no matching scenario keeps the replay and says so.
            before = page.locator("#status").inner_text()
            page.locator('input[name=level][value="3"]').check()
            page.get_by_label("Simulations (max)").fill("3")
            page.get_by_label("Random starts").fill("1")
            page.get_by_role("button", name="Optimize and save").click()
            expect(page.locator("#run-feedback")).to_contain_text(
                "No collision-free scenario qualified for Ag 3", timeout=60000
            )
            expect(page.locator("#run-feedback")).to_contain_text("unclassified: 3")
            assert page.locator("#saved option").count() == 2
            assert not list(Path(directory).glob("*-Input 2-*"))
            # Cancel stops the job and saves nothing.
            page.locator('input[name=level][value="5"]').check()
            page.get_by_label("Simulations (max)").fill("40")
            page.get_by_label("Random starts").fill("5")
            page.get_by_role("button", name="Optimize and save").click()
            expect(page.locator("#progress-text")).to_contain_text("Simulation")
            page.get_by_role("button", name="Cancel").click()
            expect(page.locator("#run-feedback")).to_contain_text("Cancelled after")
            expect(page.locator("#progress-box")).to_be_hidden()
            expect(page.get_by_role("button", name="Optimize and save")).to_be_enabled()
            assert not list(Path(directory).glob("*-Input 2-*"))
            page.get_by_label("Simulations (max)").fill("2")
            page.get_by_label("Random starts").fill("1")
            page.get_by_label("Scenarios to keep", exact=True).fill("1")
            page.get_by_role("button", name="Optimize and save").click()
            expect(page.locator("#run-feedback")).to_contain_text(
                "Kept 1 of 1", timeout=60000
            )
            expect(page.locator("#result-detail")).to_contain_text("ego collision: no")
            assert page.locator("#seek").get_attribute("max") == "360"
            for view in ("wide", "fit", "follow"):
                page.locator("#view").select_option(view)
            if os.environ.get("CUTIN_SMOKE_SCREENSHOT"):
                page.screenshot(
                    path=os.environ["CUTIN_SMOKE_SCREENSHOT"], full_page=True
                )
            # Only lane pixels: ignore vehicle bodies/labels so camera motion
            # cannot pass this regression merely by moving another vehicle.
            lane_pixels = """() => {
              const ctx = document.getElementById('road').getContext('2d');
              const pixels = ctx.getImageData(0, 118, 210, 1).data;
              return Array.from({length:210}, (_, x) => pixels[x * 4] > 140);
            }"""
            initial = page.evaluate(lane_pixels)
            page.locator("#seek").fill("1")
            page.locator("#seek").dispatch_event("input")
            moved = page.evaluate(lane_pixels)
            assert initial != moved, "lane markings must move in the ego camera"
            # At 25 m/s, 30 Hz and 6 px/m, the first-tick displacement is 5 px
            # left. Avoid the subpixel transition pixels at segment boundaries.
            assert initial[11] and not moved[11]
            assert moved[25] and not initial[25]
            page.locator("#seek").fill("0")
            page.locator("#seek").dispatch_event("input")
            assert page.evaluate(lane_pixels) == initial, "seek must restore phase"
            assert page.locator("#saved option").count() == 3
            page.locator("#saved").select_option(label="Input 1 · result 1")
            expect(page.locator("#status")).to_contain_text("-Input 1-1.")
            metrics["summary_version"] = "web-longitudinal-v2"
            metrics["lane_change_time_s"] = metrics.pop("lane_change_duration_s")
            legacy = metrics["robustness"]
            legacy["targets"] = {"ttc_upper_s": 2.0, "lct_upper_s": 2.8}
            legacy["ttc_margin_s"] = cutin_pair["min_ttc_s"] - 2.0
            legacy["lct_margin_s"] = metrics["lane_change_time_s"] - 2.8
            legacy["score_s"] = max(legacy["ttc_margin_s"], legacy["lct_margin_s"])
            (folder / "metrics.json").write_text(json.dumps(metrics), encoding="utf-8")
            page.get_by_role("button", name="Load saved run").click()
            expect(page.locator("#fig-lct-label")).to_have_text("LCT (legacy)")
            expect(page.locator("#fig-lct")).to_have_text(
                f"{metrics['lane_change_time_s']:.3f} s"
            )
            expect(page.locator("#fig-score-label")).to_have_text(
                "Legacy robustness score"
            )
            # A reload is a new session: earlier runs stay on disk but leave the list.
            page.reload()
            expect(page.locator("#status")).to_contain_text("Ready.")
            assert page.locator("#saved option").count() == 0
            expect(page.locator("#run-name")).to_have_value("Input 1")
            page.set_viewport_size({"width": 390, "height": 844})
            assert page.evaluate(
                "() => document.documentElement.scrollWidth <= innerWidth"
            )
            mobile = [
                page.get_by_label(f"{role} x (m)", exact=True).bounding_box()
                for role in ("Ego", "Front")
            ]
            assert len({box["y"] for box in mobile}) == 1
            # A plain page load runs the default scenario and shows its replay.
            auto = browser.new_page(viewport={"width": 1400, "height": 1050})
            auto.on("pageerror", lambda error: errors.append(str(error)))
            auto.goto(f"http://127.0.0.1:{server.server_port}/")
            expect(auto.locator("#status")).to_contain_text("Loaded")
            expect(auto.locator("#result-detail")).to_contain_text("ego collision: no")
            expect(auto.locator("#play")).to_be_enabled()
            expect(auto.locator("#saved option:checked")).to_have_text("default")
            assert auto.locator("#saved option").count() == 1, (
                "only this session's runs"
            )
            expect(auto.locator("#run-feedback")).to_be_hidden()
            assert not (Path(directory) / "default").exists(), "default is never saved"
            assert not errors, errors
            browser.close()
            print("Chromium smoke passed: forms, metrics, replay, persistence/reload")
    finally:
        server.shutdown()
        server.server_close()
        thread.join()
