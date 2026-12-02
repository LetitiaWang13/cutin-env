"""Optional Chromium smoke; run with uv's --with playwright dependency."""

import json
import os
import re
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from urllib.parse import quote

from playwright.sync_api import expect, sync_playwright

from cutin.interfaces.web.server import WebServer

with TemporaryDirectory() as directory:
    server = WebServer(Path(directory), 0)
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
            assert page.locator("#scenario-form input[type=range]").count() == 12
            invalid_front = page.get_by_label("Front x (m)", exact=True)
            invalid_front.fill("55.05")
            expect(page.locator("#position-errors")).to_be_visible()
            expect(page.locator("#position-errors")).to_contain_text("ego/front")
            expect(page.locator("#position-errors")).to_contain_text("5.100 m")
            expect(page.get_by_role("button", name="Run and save")).to_be_disabled()
            expect(invalid_front).to_have_attribute("aria-invalid", "true")
            page.get_by_role("button", name="Baseline", exact=True).click()
            expect(page.locator("#position-errors")).to_be_hidden()
            expect(page.get_by_role("button", name="Run and save")).to_be_enabled()
            positions = [
                page.get_by_label(f"{role} x (m)", exact=True).bounding_box()
                for role in ("Ego", "Front", "Cut-in")
            ]
            assert positions[0]["x"] < positions[1]["x"] < positions[2]["x"]
            assert len({box["y"] for box in positions}) == 1
            slider = page.get_by_label("Ego speed (m/s) slider", exact=True)
            number = page.get_by_label("Ego speed (m/s)", exact=True)
            slider.fill("26.4")
            expect(number).to_have_value("26.4")
            slider.press("ArrowRight")
            expect(number).to_have_value("26.5")
            number.fill("26.425")
            expect(number).to_have_value("26.425")
            expect(slider).to_have_value("26.4")
            front = page.get_by_label("Front x (m)", exact=True)
            front.fill("1234.125")
            expect(front).to_have_value("1234.125")
            expect(page.get_by_label("Front x (m) slider", exact=True)).to_have_value(
                "200"
            )
            expect(page.locator("#offsets")).to_contain_text("+1184.13 m")
            expect(page.locator(".front .precision-hint").first).to_be_visible()
            expect(page.locator(".ego .precision-hint").nth(1)).to_be_visible()
            speeds = [
                page.get_by_label(f"{role} speed (m/s)", exact=True).bounding_box()
                for role in ("Ego", "Front", "Cut-in")
            ]
            assert len({box["y"] for box in speeds}) == 1
            assert not page.locator(".advanced").evaluate("el => el.open")
            page.locator(".advanced summary").click()
            expect(page.get_by_label("Physics Hz", exact=True)).to_have_value("30")
            expect(page.get_by_label("Controller Hz", exact=True)).to_have_value("10")
            page.locator(".advanced summary").click()
            # Number fields remain authoritative even when the quick slider
            # cannot represent the typed precision/range.
            expect(page.locator("#run-name")).to_have_value("Input 1")
            page.get_by_role("button", name="Run and save").click()
            expect(page.locator("#status")).to_contain_text("Loaded")
            expect(page.locator("#run-feedback")).to_contain_text("already loaded")
            expect(page.locator("#saved option:checked")).to_have_text("Input 1")
            expect(page.locator("#run-name")).to_have_value("Input 2")
            expect(page.locator("#run-feedback")).to_contain_text("no refresh needed")
            page.get_by_role("button", name="Go to loaded replay").click()
            expect(page.locator("#play")).to_be_focused()
            (folder,) = Path(directory).glob("*-Input 1")
            assert re.fullmatch(r"\d{8}-\d{6}-Input 1", folder.name)
            assert (folder / "record.json").is_file()
            saved = page.request.get(
                f"http://127.0.0.1:{server.server_port}/api/runs/{quote(folder.name)}"
            ).json()
            assert saved["record"]["scenario"]["ego"]["speed_mps"] == 26.425
            assert saved["record"]["scenario"]["front"]["x_m"] == 1234.125
            metrics = saved["metrics"]
            score = metrics["robustness"]["score_s"]
            assert score is not None
            measured = metrics["robustness"]["measured_level"]
            measured_text = "n/a" if measured is None else str(measured)
            planned = metrics["planned_lane_change_duration_s"]
            started = metrics["cut_in"]["merge_start_time_s"]
            level = metrics["robustness"]["aggressiveness"]
            expect(page.locator("#robustness")).to_have_text(
                f"LCT: {metrics['lane_change_time_s']:.3f} s · "
                f"Planned reference: {planned:.3f} s · "
                f"Merge start: {started:.3f} s · "
                f"Measured level: {measured_text} · "
                f"Robustness score (Ag {level}): {score:.3f} s"
            )
            page.get_by_role("button", name="Unsafe regression").click()
            expect(front).to_have_value("170")
            expect(page.locator("#position-errors")).to_be_hidden()
            expect(page.get_by_role("button", name="Run and save")).to_be_enabled()
            expect(page.locator(".front .precision-hint").first).to_be_hidden()
            expect(page.get_by_label("Front x (m) slider", exact=True)).to_have_value(
                "170"
            )
            page.get_by_role("button", name="Run and save").click()
            expect(page.locator("#status")).to_contain_text("Loaded")
            assert "ego collision: true" in page.locator("#assessment").inner_text()
            expect(page.locator("#robustness")).to_contain_text("LCT: n/a")
            expect(page.locator("#robustness")).to_contain_text("Merge start: 0.400 s")
            expect(page.locator("#robustness")).to_contain_text(
                "Measured level: n/a · "
                "Robustness score (Ag 5): n/a — merge not completed"
            )
            # The collision ends the run, so the last recorded tick is the seek max.
            last_tick = page.locator("#seek").get_attribute("max")
            assert 0 < int(last_tick) < 200
            page.locator("#seek").fill(last_tick)
            page.locator("#seek").dispatch_event("input")
            assert f"tick {last_tick} " in page.locator("#clock").inner_text()
            if os.environ.get("CUTIN_SMOKE_SCREENSHOT"):
                page.screenshot(
                    path=os.environ["CUTIN_SMOKE_SCREENSHOT"], full_page=True
                )
            page.get_by_role("button", name="Play", exact=True).click()
            expect(page.locator("#play")).to_have_text("Play")
            assert f"tick {last_tick} " in page.locator("#clock").inner_text()
            page.get_by_role("button", name="Baseline", exact=True).click()
            page.get_by_role("button", name="Run and save").click()
            expect(page.locator("#assessment")).to_contain_text("ego collision: false")
            assert page.locator("#seek").get_attribute("max") == "360"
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
            page.locator("#saved").select_option(label="Input 1")
            expect(page.locator("#status")).to_contain_text("-Input 1.")
            metrics["summary_version"] = "web-longitudinal-v2"
            metrics["lane_change_time_s"] = metrics.pop("lane_change_duration_s")
            legacy_lct_margin = metrics["lane_change_time_s"] - 2.8
            metrics["robustness"]["targets"]["lct_upper_s"] = 2.8
            metrics["robustness"]["lct_margin_s"] = legacy_lct_margin
            metrics["robustness"]["score_s"] = max(
                metrics["robustness"]["ttc_margin_s"], legacy_lct_margin
            )
            (folder / "metrics.json").write_text(json.dumps(metrics), encoding="utf-8")
            page.get_by_role("button", name="Load saved run").click()
            expect(page.locator("#robustness")).to_contain_text(
                f"LCT (merge start): {metrics['cut_in']['merge_start_time_s']:.3f} s · "
                f"Merge duration: {metrics['lane_change_time_s']:.3f} s · "
                "Legacy duration-based robustness score (Ag 5)"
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
                for role in ("Ego", "Front", "Cut-in")
            ]
            assert len({box["y"] for box in mobile}) == 1
            # A plain page load runs the default scenario and shows its replay.
            auto = browser.new_page(viewport={"width": 1400, "height": 1050})
            auto.on("pageerror", lambda error: errors.append(str(error)))
            auto.goto(f"http://127.0.0.1:{server.server_port}/")
            expect(auto.locator("#status")).to_contain_text("Loaded")
            expect(auto.locator("#assessment")).to_contain_text("ego collision: false")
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
