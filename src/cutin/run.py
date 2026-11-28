"""Python entry point for optimization-based scenario generation."""

from cutin.config import UserConfig
from cutin.core.record import ScenarioRecord
from cutin.generation.optim.optim_generator import OptimGenerator


def run(config: UserConfig) -> list[ScenarioRecord]:
    """Return generated records ordered by observed TTC/LCT robustness."""
    generator = OptimGenerator(config)
    return generator.run()
