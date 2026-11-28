"""Python entry point for optimization-based scenario generation."""

from cutin.config import UserConfig
from cutin.core.record import ScenarioRecord
from cutin.generation.optim.optim_generator import OptimGenerator, SearchReport


def run(config: UserConfig) -> list[ScenarioRecord]:
    """Return generated records ordered by observed TTC/LCT robustness."""
    generator = OptimGenerator(config)
    return generator.run()


def run_search(config: UserConfig) -> SearchReport:
    """Return all attempts, their evaluations, and rankings for the search."""
    return OptimGenerator(config).search()
