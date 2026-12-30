"""Color mapping utilities for ANSI terminal output and Tkinter GUI."""

import zlib

_RESET: str = "\033[0m"
_BOLD: str = "\033[1m"
_DIM: str = "\033[2m"

_NAMED_COLORS: dict[str, tuple[int, str]] = {
    "red": (196, "#e53935"),
    "darkred": (124, "#8e0000"),
    "crimson": (161, "#dc143c"),
    "green": (40, "#43a047"),
    "lime": (118, "#7cb342"),
    "darkgreen": (28, "#1b5e20"),
    "blue": (33, "#1e88e5"),
    "darkblue": (20, "#0d47a1"),
    "navy": (18, "#1a237e"),
    "cyan": (51, "#00acc1"),
    "teal": (30, "#00897b"),
    "yellow": (226, "#fdd835"),
    "gold": (220, "#ffb300"),
    "orange": (208, "#fb8c00"),
    "purple": (135, "#8e24aa"),
    "violet": (177, "#ab47bc"),
    "magenta": (201, "#d81b60"),
    "pink": (213, "#ec407a"),
    "brown": (130, "#6d4c41"),
    "maroon": (88, "#800000"),
    "gray": (246, "#757575"),
    "grey": (246, "#757575"),
    "silver": (250, "#bdbdbd"),
    "white": (255, "#eceff1"),
    "black": (240, "#37474f"),
    "rainbow": (207, "#ec407a"),
}

_FALLBACK_PALETTE: tuple[tuple[int, str], ...] = (
    (39, "#29b6f6"),
    (77, "#66bb6a"),
    (214, "#ffa726"),
    (176, "#ba68c8"),
    (203, "#ef5350"),
    (80, "#26c6da"),
    (221, "#ffca28"),
    (141, "#7e57c2"),
)


class ColorPalette:
    """Resolves arbitrary single-word color names to ANSI and hex values."""

    @staticmethod
    def resolve(color_name: str | None) -> tuple[int, str]:
        """Resolve a color label to an (ansi_256_code, hex_color) pair.

        Args:
            color_name: Optional color string from map metadata.

        Returns:
            Tuple containing an ANSI 256-color index and a hex RGB string.
        """
        if not color_name:
            return (250, "#90a4ae")
        normalized = color_name.strip().lower()
        if normalized in _NAMED_COLORS:
            return _NAMED_COLORS[normalized]
        digest = zlib.crc32(normalized.encode("utf-8"))
        return _FALLBACK_PALETTE[digest % len(_FALLBACK_PALETTE)]

    @classmethod
    def ansi_wrap(
        cls,
        text: str,
        color_name: str | None,
        bold: bool = False,
    ) -> str:
        """Wrap text in ANSI 256-color escape sequences.

        Args:
            text: Text to colorize.
            color_name: Optional zone color string.
            bold: Whether to apply bold emphasis.

        Returns:
            ANSI-formatted string.
        """
        ansi_code, _ = cls.resolve(color_name)
        prefix = f"{_BOLD}\033[38;5;{ansi_code}m" if bold else (
            f"\033[38;5;{ansi_code}m"
        )
        return f"{prefix}{text}{_RESET}"

    @classmethod
    def hex_color(cls, color_name: str | None) -> str:
        """Return a Tkinter-safe hex color string for any color label."""
        _, hex_val = cls.resolve(color_name)
        return hex_val

    @staticmethod
    def dim(text: str) -> str:
        """Wrap text with ANSI dim formatting."""
        return f"{_DIM}{text}{_RESET}"

    @staticmethod
    def bold(text: str) -> str:
        """Wrap text with ANSI bold formatting."""
        return f"{_BOLD}{text}{_RESET}"
