"""Controller/execution settings and the remaining user-facing config sections."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from cutin.core.scenario import ScenarioConfig


@dataclass
class GenerationConfig:
    """Fixed scenario, aggressiveness, and settings for bounded BO search."""

    aggressiveness: int = 5
    base_scenario: ScenarioConfig | None = None
    max_attempts: int = 100
    # How many target-level scenarios to keep. Independent of max_attempts.
    top_k: int = 5
    n_initial: int = 30
    optimizer_seed: int | None = 17
    bounds: tuple[tuple[float, float], ...] | None = None


@dataclass
class SimulationConfig:
    """Fixed execution clock; physics_hz is an integer multiple of controller_hz."""

    # Backend identifier; the current concrete adapter executes highway-env.
    backend: str
    # Physics steps and recorded frames per simulated second.
    physics_hz: int
    # Driving decisions per simulated second; actions are held between decisions.
    controller_hz: int


@dataclass(frozen=True)
class IDMConfig:
    """Native IDM settings; defaults are illustrative, not safety-calibrated.

    acceleration_limit_mps2 bounds both acceleration and braking commands.
    minimum_gap_m is a bumper gap for the equal-length vehicles used here.
    """

    # Desired free-road speed in m/s; native IDM also respects the lane speed limit.
    desired_speed_mps: float = 25.0
    # Desired following time gap in seconds, not a perception/reaction delay.
    time_headway_s: float = 1.5
    # Base standstill bumper gap in metres; not a guaranteed minimum separation.
    minimum_gap_m: float = 5.0
    # Positive comfortable acceleration magnitude used by the IDM formula, in m/s².
    comfortable_acceleration_mps2: float = 3.0
    # Positive comfortable braking magnitude, mapped to native COMFORT_ACC_MIN < 0.
    comfortable_braking_mps2: float = 5.0
    # Symmetric command limit: acceleration is clipped to ±this value, in m/s².
    acceleration_limit_mps2: float = 6.0
    # Dimensionless exponent controlling the free-road speed/acceleration curve.
    speed_exponent: float = 4.0


@dataclass(frozen=True)
class CutInConfig:
    """Constant-speed preparation and a timed lateral reference on a straight road.

    target_gap_m is the upper threshold for the positive gap from ego's front
    bumper to the cut-in rear bumper. Initial position/speed belong to the vehicle.
    Actual completion is observed, not guaranteed by lane_change_duration_s.
    """

    # Upper threshold for the positive bumper gap at merge initiation.
    target_gap_m: float
    # Planned lateral-reference duration in seconds.
    lane_change_duration_s: float
    # Time from episode start before preparation can begin; keep lane/speed until then.
    warmup_s: float = 2.0
    # Allow the bumper gap to exceed the merge threshold by this many metres.
    trigger_tolerance_m: float = 0.1
    # Maximum lateral distance from the destination lane centre for completion, in m.
    completion_position_tolerance_m: float = 0.2
    # Maximum heading error relative to the destination lane for completion, in rad.
    completion_heading_tolerance_rad: float = 0.05
    # Native IDM settings for FOLLOW, including its independent desired cruise speed.
    # Its acceleration limit also bounds speed-control commands in earlier phases.
    follow: IDMConfig = field(default_factory=IDMConfig)


@dataclass(frozen=True)
class RobustnessTargets:
    """Upper limits for ego–cut-in TTC and observed lane-change duration.

    `lct_upper_s` bounds the actual LCT, completion minus merge start. It is not
    a limit on the time from episode start until the merge begins.
    """

    ttc_upper_s: float
    lct_upper_s: float

    def __post_init__(self) -> None:
        for name, value in (
            ("ttc_upper_s", self.ttc_upper_s),
            ("lct_upper_s", self.lct_upper_s),
        ):
            if isinstance(value, bool) or not isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")


@dataclass
class EvaluationConfig:
    """Optional targets for scoring the measured trajectory."""

    robustness_targets: RobustnessTargets | None = None


@dataclass
class InterfaceConfig:
    """CLI/Web, saving, and playback preferences."""


@dataclass
class UserConfig:
    # Generator selection, fixed scenario conditions, targets, and optimizer settings.
    generation: GenerationConfig
    # Simulation backend selection and backend-specific execution settings.
    simulation: SimulationConfig
    # Requested metrics and the parameters used to calculate them.
    evaluation: EvaluationConfig
    # User-facing CLI/Web, artifact saving, and playback preferences.
    interface: InterfaceConfig
