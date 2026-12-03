"""Python entry point for optimization-based scenario generation."""

from cutin.config import UserConfig
from cutin.generation.interface import GenerationResult
from cutin.generation.optim.optim_generator import OptimGenerator, SearchReport


def run(config: UserConfig) -> GenerationResult:
    """Return up to top_k scenarios measured in the requested aggressiveness level."""
    generator = OptimGenerator(config)
    return generator.run()


def run_search(config: UserConfig) -> SearchReport:
    """Return all attempts, their evaluations, and rankings for the search."""
    return OptimGenerator(config).search()
