"""Strict parser for Fly-in map configuration files."""

from pathlib import Path

from src.exceptions import ParseError, UnsolvableMapError
from src.models import Connection, Graph, Zone, ZoneRole, ZoneType


class MapParser:
    """Parses and validates Fly-in map files into a Graph instance."""

    _ZONE_PREFIXES: dict[str, ZoneRole] = {
        "start_hub:": ZoneRole.START,
        "end_hub:": ZoneRole.END,
        "hub:": ZoneRole.HUB,
    }
    _VALID_ZONE_TYPES: dict[str, ZoneType] = {
        member.value: member for member in ZoneType
    }
    _ZONE_META_KEYS: frozenset[str] = frozenset(
        {"zone", "color", "max_drones"}
    )
    _CONN_META_KEYS: frozenset[str] = frozenset({"max_link_capacity"})

    def parse_file(self, file_path: str | Path) -> Graph:
        """Read and parse a map file from disk.

        Args:
            file_path: Path to the map file.

        Returns:
            Validated Graph object ready for pathfinding.

        Raises:
            ParseError: If the file cannot be read or contains syntax errors.
            UnsolvableMapError: If start_hub cannot reach end_hub.
        """
        path = Path(file_path)
        try:
            with path.open("r", encoding="utf-8") as handle:
                lines = handle.readlines()
        except (OSError, UnicodeDecodeError) as exc:
            raise ParseError(f"Cannot read file '{path}': {exc}") from exc

        return self.parse_lines(lines)

    def parse_lines(self, lines: list[str]) -> Graph:
        """Parse an iterable of raw map lines into a validated Graph.

        Args:
            lines: Raw lines from a map definition.

        Returns:
            Validated Graph object.

        Raises:
            ParseError: If any line violates the map syntax or schema.
            UnsolvableMapError: If no path connects start_hub to end_hub.
        """
        graph: Graph | None = None

        for line_number, raw_line in enumerate(lines, start=1):
            line = raw_line.strip()
            if not line or line.startswith("#"):
                continue

            if graph is None:
                nb_drones = self._parse_nb_drones(line, line_number)
                graph = Graph(nb_drones)
                continue

            if line.startswith("nb_drones:"):
                raise ParseError(
                    "Duplicate 'nb_drones' declaration.", line_number
                )

            zone_role = self._match_zone_prefix(line)
            if zone_role is not None:
                zone = self._parse_zone(line, zone_role, line_number)
                try:
                    graph.add_zone(zone)
                except ValueError as exc:
                    raise ParseError(str(exc), line_number) from exc
                continue

            if line.startswith("connection:"):
                connection = self._parse_connection(line, line_number)
                try:
                    graph.add_connection(connection)
                except ValueError as exc:
                    raise ParseError(str(exc), line_number) from exc
                continue

            raise ParseError(
                f"Unrecognized directive or syntax: '{line}'.", line_number
            )

        if graph is None:
            raise ParseError("Map file is empty or missing 'nb_drones'.")
        if not graph.has_start_zone():
            raise ParseError("Missing required 'start_hub' definition.")
        if not graph.has_end_zone():
            raise ParseError("Missing required 'end_hub' definition.")
        if not graph.is_reachable():
            raise UnsolvableMapError(
                f"No valid path connects start '{graph.start_zone.name}' "
                f"to end '{graph.end_zone.name}'."
            )

        return graph

    def _parse_nb_drones(self, line: str, line_number: int) -> int:
        """Parse the mandatory first active line defining nb_drones."""
        if not line.startswith("nb_drones:"):
            raise ParseError(
                "First line must define 'nb_drones: <positive_integer>'.",
                line_number,
            )
        value_str = line[len("nb_drones:"):].strip()
        return self._parse_positive_int(value_str, "nb_drones", line_number)

    def _match_zone_prefix(self, line: str) -> ZoneRole | None:
        """Return the ZoneRole if line starts with a zone prefix."""
        for prefix, role in self._ZONE_PREFIXES.items():
            if line.startswith(prefix):
                return role
        return None

    def _split_metadata(
        self, body: str, line_number: int
    ) -> tuple[str, dict[str, str]]:
        """Separate main content from an optional trailing '[...]' block."""
        if "[" not in body and "]" not in body:
            return body.strip(), {}

        open_idx = body.find("[")
        close_idx = body.rfind("]")
        if (
            open_idx == -1
            or close_idx == -1
            or close_idx < open_idx
            or body.count("[") != 1
            or body.count("]") != 1
            or body[close_idx + 1:].strip() != ""
        ):
            raise ParseError(
                "Malformed metadata block; expected trailing '[key=value]'.",
                line_number,
            )

        main_part = body[:open_idx].strip()
        meta_content = body[open_idx + 1:close_idx].strip()
        metadata = self._parse_metadata_pairs(meta_content, line_number)
        return main_part, metadata

    def _parse_metadata_pairs(
        self, content: str, line_number: int
    ) -> dict[str, str]:
        """Parse space-separated 'key=value' pairs from metadata brackets."""
        if not content:
            return {}

        metadata: dict[str, str] = {}
        for token in content.split():
            key, sep, value = token.partition("=")
            if not sep or not key or not value or "=" in value:
                raise ParseError(
                    f"Invalid metadata entry '{token}'; expected 'key=value'.",
                    line_number,
                )
            if key in metadata:
                raise ParseError(
                    f"Duplicate metadata key '{key}'.", line_number
                )
            metadata[key] = value
        return metadata

    def _parse_zone(
        self, line: str, role: ZoneRole, line_number: int
    ) -> Zone:
        """Parse a start_hub, end_hub, or hub line into a Zone instance."""
        prefix = f"{role.value}:"
        body = line[len(prefix):].strip()
        main_part, metadata = self._split_metadata(body, line_number)

        tokens = main_part.split()
        if len(tokens) != 3:
            raise ParseError(
                f"Expected '<name> <x> <y>' after '{prefix}'.", line_number
            )

        name, x_str, y_str = tokens
        if "-" in name:
            raise ParseError(
                f"Invalid zone name '{name}': dashes are forbidden.",
                line_number,
            )

        x_coord = self._parse_int(x_str, "x coordinate", line_number)
        y_coord = self._parse_int(y_str, "y coordinate", line_number)

        unknown_keys = set(metadata) - self._ZONE_META_KEYS
        if unknown_keys:
            keys_str = ", ".join(sorted(unknown_keys))
            raise ParseError(
                f"Unknown zone metadata key(s): {keys_str}.", line_number
            )

        zone_type = ZoneType.NORMAL
        if "zone" in metadata:
            raw_type = metadata["zone"]
            if raw_type not in self._VALID_ZONE_TYPES:
                raise ParseError(
                    f"Invalid zone type '{raw_type}'.", line_number
                )
            zone_type = self._VALID_ZONE_TYPES[raw_type]

        color = metadata.get("color")

        max_drones = 1
        if "max_drones" in metadata:
            parsed_cap = self._parse_positive_int(
                metadata["max_drones"], "max_drones", line_number
            )
            if role not in (ZoneRole.START, ZoneRole.END):
                max_drones = parsed_cap

        return Zone(
            name=name,
            x=x_coord,
            y=y_coord,
            role=role,
            zone_type=zone_type,
            color=color,
            max_drones=max_drones,
        )

    def _parse_connection(self, line: str, line_number: int) -> Connection:
        """Parse a connection line into a Connection instance."""
        body = line[len("connection:"):].strip()
        main_part, metadata = self._split_metadata(body, line_number)

        tokens = main_part.split()
        if len(tokens) != 1 or tokens[0].count("-") != 1:
            raise ParseError(
                "Expected '<zone1>-<zone2>' after 'connection:'.",
                line_number,
            )

        zone_a, zone_b = tokens[0].split("-", maxsplit=1)
        if not zone_a or not zone_b:
            raise ParseError(
                "Connection endpoints cannot be empty.", line_number
            )

        unknown_keys = set(metadata) - self._CONN_META_KEYS
        if unknown_keys:
            keys_str = ", ".join(sorted(unknown_keys))
            raise ParseError(
                f"Unknown connection metadata key(s): {keys_str}.",
                line_number,
            )

        max_link_capacity = 1
        if "max_link_capacity" in metadata:
            max_link_capacity = self._parse_positive_int(
                metadata["max_link_capacity"],
                "max_link_capacity",
                line_number,
            )

        return Connection(
            zone_a=zone_a,
            zone_b=zone_b,
            max_link_capacity=max_link_capacity,
        )

    def _parse_int(self, raw: str, field_name: str, line_number: int) -> int:
        """Parse an integer value or raise a ParseError."""
        try:
            return int(raw)
        except ValueError as exc:
            raise ParseError(
                f"Invalid integer for {field_name}: '{raw}'.", line_number
            ) from exc

    def _parse_positive_int(
        self, raw: str, field_name: str, line_number: int
    ) -> int:
        """Parse a strictly positive integer or raise a ParseError."""
        value = self._parse_int(raw, field_name, line_number)
        if value <= 0:
            raise ParseError(
                f"{field_name} must be a positive integer, got {value}.",
                line_number,
            )
        return value
