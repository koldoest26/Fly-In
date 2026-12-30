"""Custom exception hierarchy for the Fly-in application."""


class FlyInError(Exception):
    """Base exception for all Fly-in domain errors."""


class ParseError(FlyInError):
    """Raised when an input map file violates syntax or schema rules."""

    def __init__(self, message: str, line_number: int | None = None) -> None:
        """Initialize a ParseError with optional line context.

        Args:
            message: Human-readable description of the parsing error.
            line_number: 1-based line number where the error occurred.
        """
        self.line_number: int | None = line_number
        self.detail: str = message
        prefix = f"Line {line_number}: " if line_number is not None else ""
        super().__init__(f"{prefix}{message}")


class UnsolvableMapError(FlyInError):
    """Raised when a syntactically valid map has no path from start to end."""


class SimulationError(FlyInError):
    """Raised when a simulation rule or constraint is violated."""
