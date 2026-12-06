"""Web test fixtures: a fast synthetic runner and a loopback server."""

import json
import time
from dataclasses import replace
from http.client import HTTPConnection
from threading import Event, Thread

import pytest

from cutin.config import EvaluationConfig
from cutin.core.record import Frame, ScenarioRecord, VehicleState
from cutin.evaluation.evaluator import Evaluator
from cutin.generation.optim.optim_generator import SearchAttempt, SearchReport
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    measured_level,
)
from cutin.interfaces.web.search import Cancelled
from cutin.interfaces.web.server import WebServer


def _vehicle(x, y=4.0, speed=25.0, collided=False, first=False):
    return VehicleState(
        x_m=x,
        y_m=y,
        heading_rad=0.0,
        speed_mps=speed,
        length_m=5.0,
        width_m=2.0,
        collided=collided,
        acceleration_mps2=None if first else 0.0,
        steering_rad=None if first else 0.0,
    )


def _record(scenario, simulation, *, collide=False) -> ScenarioRecord:
    """Three ticks of straight driving; optionally ending in an ego collision."""
    frames = []
    for tick in range(3):
        hit = collide and tick == 2
        frames.append(
            Frame(
                tick=tick,
                ego=_vehicle(50 + tick, collided=hit, first=tick == 0),
                front=_vehicle(110 + tick, first=tick == 0),
                cutin=_vehicle(70 + tick, y=0.0, collided=hit, first=tick == 0),
                cutin_phase="warmup",
            )
        )
    return ScenarioRecord(
        scenario=scenario,
        simulation=simulation,
        backend_version="test",
        controller_version="test",
        frames=frames,
        termination_reason="collision" if collide else "horizon",
        prepare_start_time_s=None,
        merge_start_time_s=None,
        merge_completion_time_s=None,
    )


class FakeSearch:
    """Stands in for the BO loop: instant attempts, optional pause for cancelling."""

    def __init__(self):
        self.requests = []
        self.gate = None  # Set an Event to hold the search after its first attempt.

    def __call__(self, request, progress, cancelled):
        self.requests.append(request)
        settings, base = request.settings, request.base
        level = settings.aggressiveness
        targets = AggressivenessTranslator().translate(level)
        evaluator = Evaluator(EvaluationConfig(robustness_targets=targets))
        attempts = []
        for number in range(1, settings.max_attempts + 1):
            if cancelled():
                raise Cancelled
            scenario = replace(
                base,
                cutin=replace(base.cutin, x_m=base.ego.x_m + number, speed_mps=20.0),
            )
            record = _record(scenario, request.simulation)
            ttc = 3.9 - number / 20 if number % 2 == 0 else 6.0
            if number == 1:
                ttc = 1.5  # Ag 5 is below Ag 3's TTC floor.
            last = record.frames[-1]
            last.cutin = _vehicle(last.ego.x_m + 5 + 5 * ttc, speed=20)
            record.merge_start_time_s = 0.0
            record.merge_completion_time_s = 4.8 if number % 2 == 0 else 4.2
            evaluation = evaluator.evaluate(record)
            measured = measured_level(
                evaluation.pairs[1].min_ttc_s, evaluation.lane_change_time_s
            )
            attempts.append(SearchAttempt(number, record, evaluation, measured))
            progress(attempts)
            if self.gate is not None and number == 1:
                deadline = time.monotonic() + 5
                while not self.gate.is_set() and not cancelled():
                    if time.monotonic() > deadline:
                        break
                    time.sleep(0.01)
        return SearchReport(targets, tuple(attempts), level, settings.top_k)


@pytest.fixture
def fake_search():
    return FakeSearch()


@pytest.fixture
def web(tmp_path, fake_search):
    server = WebServer(tmp_path, 0, runner=_record, searcher=fake_search)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield server
    server.shutdown()
    server.server_close()
    thread.join()


@pytest.fixture
def defaults(web):
    return json.loads(_request(web, "GET", "/api/defaults")[1])


def _request(server, method, path, data=None, headers=None):
    connection = HTTPConnection("127.0.0.1", server.server_port, timeout=10)
    body = json.dumps(data) if data is not None else None
    default = (
        {
            "Origin": f"http://127.0.0.1:{server.server_port}",
            "Content-Type": "application/json",
            "X-Cutin-Request": "1",
        }
        if method == "POST"
        else {}
    )
    default.update(headers or {})
    connection.request(method, path, body=body, headers=default)
    response = connection.getresponse()
    content = response.read()
    status, response_headers = response.status, dict(response.getheaders())
    connection.close()
    return status, content, response_headers


@pytest.fixture
def wait_for_job(http):
    def wait(server, identifier, states=("done", "error", "cancelled")):
        for _ in range(500):
            status, content, _ = http(server, "GET", f"/api/optimize/{identifier}")
            data = json.loads(content)
            if status == 200 and data["state"] in states:
                return data
            time.sleep(0.01)
        raise AssertionError("search did not finish")

    return wait


@pytest.fixture
def gate():
    return Event()


@pytest.fixture
def http():
    return _request


@pytest.fixture
def make_record():
    return _record


@pytest.fixture
def make_vehicle():
    return _vehicle
