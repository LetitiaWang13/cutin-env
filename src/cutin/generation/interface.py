"""Common entry point for generator types."""

from dataclasses import dataclass

from cutin.config import UserConfig
from cutin.core.record import ScenarioRecord


@dataclass(frozen=True)
class GenerationResult:
    """Target-level scenarios kept after search.

    `records` never includes other levels to fill `top_k`. `note` explains a
    short list and is None when the requested count was found.
    """

    records: tuple[ScenarioRecord, ...]
    requested_level: int
    top_k: int
    note: str | None


class Generator:
    def __init__(self, config: UserConfig) -> None:
        self.config = config

    def run(self) -> GenerationResult:
        raise NotImplementedError
