"""Board configuration file <board>.pnr.toml, read next to the board (design 6.3).

Every key is optional and checked: an unknown key or a wrong type is a ConfigError named after its dotted key, for
example "routing.grid". Lists become tuples and tables become read-only mappings, so a PnrConfig never changes once
loaded.
"""
import math
import os
import tomllib
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any

from kicad_pnr.engines import ENGINE_NAMES


class ConfigError(ValueError):
    """A key, a type or a value of the board configuration file is wrong."""


@dataclass(frozen=True)
class RunSettings:
    engines: tuple[str, ...] = ("freerouting", "pathfinder")
    seed: int = 1
    attempts: int = 3
    time_budget_min: float = 60.0


@dataclass(frozen=True)
class RoutingSettings:
    grid_mm: float = 0.1
    via_diameter_mm: float | None = None
    via_drill_mm: float | None = None
    autoroute_width: Mapping[str, float] = field(default_factory=lambda: MappingProxyType({}))
    widen: bool = True
    # Cleanup smooths the jogs of locked copper too (pre-routes); unlocked copper is always smoothed.
    smooth_locked: bool = False
    keep_unlocked_copper: bool = False
    freerouting_jar: str = "~/.local/share/kicad-pnr/freerouting-2.6.0.jar"
    java: str = "/usr/lib/jvm/java-25-openjdk-amd64/bin/java"
    freerouting_passes: int = 100
    # Stop Freerouting 2.x after this many minutes (None: no limit) and skip its optimiser: it then hands back its
    # best board early and the repair stage finishes it (on a real board, its best result came in its 2nd strategy).
    freerouting_timeout_min: int | None = None
    freerouting_optimizer: bool = True
    # Net name pattern (fnmatch) -> the only copper layer its autorouted tracks may use ("F.Cu" or "B.Cu"), no vias:
    # fast nets kept over the solid ground plane under F.Cu.
    net_layers: Mapping[str, str] = field(default_factory=lambda: MappingProxyType({}))
    pathfinder_iterations: int = 60
    # "rust" (default): the pfcore extension, built with rust/build.sh; "python": the reference A*, same paths.
    pathfinder_backend: str = "rust"
    # Threads of the rust backend: above 1, the connections of one negotiation pass whose boxes do not overlap are
    # routed in parallel against the occupancy at the start of their batch.
    pathfinder_threads: int = 1
    # "connection": each negotiation pass re-routes only the connections whose own path uses a conflicting cell (or
    # passes near one) and keeps the other connections of their nets (CRoute, Vansteenkiste et al. 2016); "net":
    # every connection of a net in or near a conflict (default: on a repair window, "connection" took 48 passes
    # instead of 37, in 72 s instead of 79 s).
    pathfinder_reroute: str = "net"
    # Global routing before the detailed passes: tiles of this side (mm, 0: off) for windows of more than
    # pathfinder_global_min_mm x pathfinder_global_min_mm; the detailed A* of each connection stays in its corridor
    # (its tiles grown by one tile), or the whole window if its corridor has no path or it stays in conflict. Off by
    # default: on a repair window (28 x 30 mm) with tiles of 2 mm it took 60 passes instead of 37 with
    # pathfinder_reroute = "net", and 38 passes (68 s instead of 79 s) with "connection".
    pathfinder_global_tile_mm: float = 0.0
    pathfinder_global_min_mm: float = 20.0
    # Memory budget of one PathFinder window (MB): a window (or a whole board) whose estimated peak is above it is
    # not routed, with a note, instead of growing until the kernel stops it (engines/pf_memory.py).
    pathfinder_memory_mb: int = 4000
    # Strategies tried in turn on each repair window in place of "pathfinder" in run.engines: "pathfinder" (the
    # negotiated A*) and "exact" (0/1 multi-commodity flow solved by HiGHS, engines/exact.py), the latter only for
    # windows of at most repair_exact_max_connections missing connections, within repair_exact_time_limit_s.
    repair_strategy: tuple[str, ...] = ("pathfinder",)
    repair_exact_max_connections: int = 12
    repair_exact_time_limit_s: float = 60.0
    # Split-aware nets (fnmatch patterns): PathFinder adds split_cost to every cell where the reference plane of the
    # track's layer changes net or has a void (math.inf for "forbid": the cell is closed to them), except within
    # split_allow_mm of an allowed crossing: the points of split_crossings, or when it is None the stitching
    # capacitors found on the board. reference_layer: "F.Cu" / "B.Cu" -> its reference layer (default: the nearest
    # inner layer with copper zones). split_reroute: after the repair stage, the aware nets that cross a split away
    # from an allowed crossing are routed again one at a time (stages/split.py), each within split_reroute_net_s.
    split_aware_nets: tuple[str, ...] = ()
    split_crossings: tuple[tuple[float, float], ...] | None = None
    split_cost: float = 50.0
    split_allow_mm: float = 2.0
    reference_layer: Mapping[str, str] = field(default_factory=lambda: MappingProxyType({}))
    split_reroute: bool = False
    split_reroute_net_s: float = 180.0


@dataclass(frozen=True)
class CriticalSettings:
    complete_netclasses: tuple[str, ...] = ()
    complete_nets: tuple[str, ...] = ()
    backbone_netclasses: tuple[str, ...] = ()
    backbone_nets: tuple[str, ...] = ()
    isolation_mm: float | None = None
    isolation_exempt_footprints: tuple[str, ...] = ()


Rect = tuple[float, float, float, float]


@dataclass(frozen=True)
class PlacementSettings:
    """Automatic placement (milestone M3, `kicad-pnr place`, src/kicad_pnr/placement/)."""
    enabled: bool = False
    # "global": quadratic placement with a density term, legalization, orientation; "ring": a greedy ring placer
    method: str = "global"
    fixed: tuple[str, ...] = ()
    # nets left out of the wire length (planes); None: the nets of the board's copper zones
    plane_nets: tuple[str, ...] | None = None
    part_gap_mm: float = 0.5
    block_gap_mm: float = 1.2
    margin_mm: float = 0.4
    # region of a block without one in `regions`: the box of its fixed parts grown by this (None: no region)
    block_reach_mm: float | None = None
    corridors: tuple[Rect, ...] = ()
    blocks: Mapping[str, tuple[str, ...]] | None = None
    regions: Mapping[str, Rect] = field(default_factory=lambda: MappingProxyType({}))
    near: tuple[Mapping[str, Any], ...] = ()
    keepout_under: tuple[Mapping[str, Any], ...] = ()
    edge: tuple[Mapping[str, Any], ...] = ()
    crossing_weight: float = 1.0
    max_move_mm: float | None = None
    rotate: str = "all"
    escape_halo_mm: float | None = None
    fine_pitch_mm: float | None = None


@dataclass(frozen=True)
class EscapeSettings:
    """Escape routing of fine-pitch parts before the main router (engines/escape.py)."""
    enabled: bool = False
    parts: tuple[str, ...] = ()
    margin_mm: float = 1.0
    time_limit_s: float = 60.0


@dataclass(frozen=True)
class PnrConfig:
    run: RunSettings
    routing: RoutingSettings
    critical: CriticalSettings
    placement: PlacementSettings
    source: str | None
    escape: EscapeSettings = EscapeSettings()


Check = Callable[[str, Any], Any]


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _positive_number(key: str, value: Any) -> float:
    if not _is_number(value) or value <= 0:
        raise ConfigError(f"{key}: expected a positive number, got {value!r}")
    return float(value)


def _nonnegative_number(key: str, value: Any) -> float:
    if not _is_number(value) or value < 0:
        raise ConfigError(f"{key}: expected a number >= 0, got {value!r}")
    return float(value)


def _positive_int(key: str, value: Any) -> int:
    if not isinstance(value, int) or isinstance(value, bool) or value < 1:
        raise ConfigError(f"{key}: expected a positive integer, got {value!r}")
    return value


def _integer(key: str, value: Any) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise ConfigError(f"{key}: expected an integer, got {value!r}")
    return value


def _boolean(key: str, value: Any) -> bool:
    if not isinstance(value, bool):
        raise ConfigError(f"{key}: expected true or false, got {value!r}")
    return value


def _text(key: str, value: Any) -> str:
    if not isinstance(value, str) or not value:
        raise ConfigError(f"{key}: expected a non-empty string, got {value!r}")
    return value


def _texts(key: str, value: Any) -> tuple[str, ...]:
    if not isinstance(value, list) or not all(isinstance(v, str) and v for v in value):
        raise ConfigError(f"{key}: expected a list of non-empty strings, got {value!r}")
    return tuple(value)


def _widths(key: str, value: Any) -> Mapping[str, float]:
    if not isinstance(value, dict):
        raise ConfigError(f"{key}: expected a table of net class = width in mm, got {value!r}")
    return MappingProxyType({name: _positive_number(f"{key}.{name}", w) for name, w in value.items()})


def _rotate(key: str, value: Any) -> str:
    if value not in ("none", "passives", "all"):
        raise ConfigError(f'{key}: expected "none", "passives" or "all", got {value!r}')
    return value


def _net_layers(key: str, value: Any) -> Mapping[str, str]:
    if not isinstance(value, dict) or not all(isinstance(k, str) and k for k in value):
        raise ConfigError(f"{key}: expected a table of net pattern = \"F.Cu\" or \"B.Cu\", got {value!r}")
    for k, v in value.items():
        if v not in ("F.Cu", "B.Cu"):
            raise ConfigError(f'{key}.{k}: expected "F.Cu" or "B.Cu", got {v!r}')
    return MappingProxyType(dict(value))


def _backend(key: str, value: Any) -> str:
    if value not in ("python", "rust"):
        raise ConfigError(f'{key}: expected "python" or "rust", got {value!r}')
    return value


def _reroute(key: str, value: Any) -> str:
    if value not in ("net", "connection"):
        raise ConfigError(f'{key}: expected "net" or "connection", got {value!r}')
    return value


def _split_cost(key: str, value: Any) -> float:
    if value == "forbid":
        return math.inf
    if not _is_number(value) or value <= 0:
        raise ConfigError(f'{key}: expected a positive number or "forbid", got {value!r}')
    return float(value)


def _points(key: str, value: Any) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, list) or not all(isinstance(p, list) and len(p) == 2 and all(_is_number(v) for v in p)
                                              for p in value):
        raise ConfigError(f"{key}: expected a list of [x, y] in mm, got {value!r}")
    return tuple((float(p[0]), float(p[1])) for p in value)


def _reference_layers(key: str, value: Any) -> Mapping[str, str]:
    if not isinstance(value, dict):
        raise ConfigError(f'{key}: expected a table of "F.Cu" or "B.Cu" = layer name, got {value!r}')
    for k, v in value.items():
        if k not in ("F.Cu", "B.Cu"):
            raise ConfigError(f'{key}.{k}: expected "F.Cu" or "B.Cu" as the routed layer')
        _text(f"{key}.{k}", v)
    return MappingProxyType(dict(value))


def _engines(key: str, value: Any) -> tuple[str, ...]:
    names = _texts(key, value)
    for n in names:
        if n not in ENGINE_NAMES:
            raise ConfigError(f"{key}: unknown engine {n!r} (known: {', '.join(ENGINE_NAMES)})")
    if not names:
        raise ConfigError(f"{key}: expected at least one engine")
    return names


def _strategies(key: str, value: Any) -> tuple[str, ...]:
    names = _texts(key, value)
    for n in names:
        if n not in ("pathfinder", "exact"):
            raise ConfigError(f'{key}: unknown strategy {n!r} (known: "pathfinder", "exact")')
    if not names:
        raise ConfigError(f"{key}: expected at least one strategy")
    return names


def _rule_tables(key: str, value: Any, keys: dict[str, Check], required: tuple[str, ...],
                 defaults: dict[str, Any]) -> tuple[Mapping[str, Any], ...]:
    if not isinstance(value, list):
        raise ConfigError(f"{key}: expected an array of tables [[{key}]], got {value!r}")
    out = []
    for i, table in enumerate(value):
        if not isinstance(table, dict):
            raise ConfigError(f"{key}[{i}]: expected a table, got {table!r}")
        checked = _section(f"{key}[{i}]", table, keys)
        for name in required:
            if name not in checked:
                raise ConfigError(f"{key}[{i}].{name}: missing")
        out.append(MappingProxyType({**defaults, **checked}))
    return tuple(out)


def _pad_ref(key: str, value: Any) -> str:
    text = _text(key, value)
    ref, _, num = text.partition(".")
    if not ref or not num:
        raise ConfigError(f'{key}: expected "REF.PAD" (for example "U1.3"), got {value!r}')
    return text


def _side(key: str, value: Any) -> str:
    if value not in ("left", "right", "top", "bottom"):
        raise ConfigError(f'{key}: expected "left", "right", "top" or "bottom", got {value!r}')
    return value


def _near(key: str, value: Any) -> tuple[Mapping[str, Any], ...]:
    return _rule_tables(key, value, NEAR_KEYS, ("part", "pad", "max_mm"), {})


def _keepout_under(key: str, value: Any) -> tuple[Mapping[str, Any], ...]:
    return _rule_tables(key, value, KEEPOUT_UNDER_KEYS, ("part",), {"margin_mm": 0.0})


def _edge(key: str, value: Any) -> tuple[Mapping[str, Any], ...]:
    return _rule_tables(key, value, EDGE_KEYS, ("part", "side"), {"max_mm": 0.5})


def _rect(key: str, value: Any) -> Rect:
    if not isinstance(value, list) or len(value) != 4 or not all(_is_number(v) for v in value):
        raise ConfigError(f"{key}: expected [x0, y0, x1, y1] in mm, got {value!r}")
    x0, y0, x1, y1 = (float(v) for v in value)
    if x1 <= x0 or y1 <= y0:
        raise ConfigError(f"{key}: expected x0 < x1 and y0 < y1, got {value!r}")
    return x0, y0, x1, y1


def _rects(key: str, value: Any) -> tuple[Rect, ...]:
    if not isinstance(value, list):
        raise ConfigError(f"{key}: expected a list of [x0, y0, x1, y1], got {value!r}")
    return tuple(_rect(f"{key}[{i}]", v) for i, v in enumerate(value))


def _blocks(key: str, value: Any) -> Mapping[str, tuple[str, ...]]:
    if not isinstance(value, dict):
        raise ConfigError(f"{key}: expected a table of block name = [references], got {value!r}")
    return MappingProxyType({name: _texts(f"{key}.{name}", refs) for name, refs in value.items()})


def _regions(key: str, value: Any) -> Mapping[str, Rect]:
    if not isinstance(value, dict):
        raise ConfigError(f"{key}: expected a table of block name = [x0, y0, x1, y1], got {value!r}")
    return MappingProxyType({name: _rect(f"{key}.{name}", r) for name, r in value.items()})


def _method(key: str, value: Any) -> str:
    if value not in ("global", "ring"):
        raise ConfigError(f'{key}: expected "global" or "ring", got {value!r}')
    return value


RUN_KEYS: dict[str, Check] = {
    "engines": _engines, "seed": _integer, "attempts": _positive_int, "time_budget_min": _positive_number,
}
ROUTING_KEYS: dict[str, Check] = {
    "grid_mm": _positive_number, "via_diameter_mm": _positive_number, "via_drill_mm": _positive_number,
    "autoroute_width": _widths, "widen": _boolean, "smooth_locked": _boolean, "keep_unlocked_copper": _boolean,
    "freerouting_jar": _text,
    "java": _text, "freerouting_passes": _positive_int, "pathfinder_iterations": _positive_int,
    "freerouting_timeout_min": _positive_int, "freerouting_optimizer": _boolean, "net_layers": _net_layers,
    "pathfinder_backend": _backend, "pathfinder_threads": _positive_int,
    "pathfinder_reroute": _reroute, "pathfinder_global_tile_mm": _nonnegative_number,
    "pathfinder_global_min_mm": _nonnegative_number, "pathfinder_memory_mb": _positive_int,
    "repair_strategy": _strategies,
    "repair_exact_max_connections": _positive_int, "repair_exact_time_limit_s": _positive_number,
    "split_aware_nets": _texts, "split_crossings": _points, "split_cost": _split_cost,
    "split_allow_mm": _nonnegative_number, "reference_layer": _reference_layers, "split_reroute": _boolean,
    "split_reroute_net_s": _positive_number,
}
ESCAPE_KEYS: dict[str, Check] = {
    "enabled": _boolean, "parts": _texts, "margin_mm": _positive_number, "time_limit_s": _positive_number,
}
COMPLETE_KEYS: dict[str, Check] = {
    "netclasses": _texts, "nets": _texts, "isolation_mm": _positive_number, "isolation_exempt_footprints": _texts,
}
BACKBONE_KEYS: dict[str, Check] = {"netclasses": _texts, "nets": _texts}
NEAR_KEYS: dict[str, Check] = {"part": _text, "pad": _pad_ref, "max_mm": _positive_number}
KEEPOUT_UNDER_KEYS: dict[str, Check] = {"part": _text, "margin_mm": _nonnegative_number}
EDGE_KEYS: dict[str, Check] = {"part": _text, "side": _side, "max_mm": _nonnegative_number}
PLACEMENT_KEYS: dict[str, Check] = {
    "enabled": _boolean, "max_move_mm": _positive_number, "rotate": _rotate, "fixed": _texts,
    "escape_halo_mm": _positive_number, "fine_pitch_mm": _positive_number, "near": _near,
    "method": _method, "plane_nets": _texts, "part_gap_mm": _nonnegative_number,
    "block_gap_mm": _nonnegative_number, "margin_mm": _nonnegative_number, "block_reach_mm": _positive_number,
    "corridors": _rects, "blocks": _blocks, "regions": _regions, "keepout_under": _keepout_under, "edge": _edge,
    "crossing_weight": _nonnegative_number,
}


def _section(prefix: str, table: Any, keys: dict[str, Check]) -> dict[str, Any]:
    """Checks every key of one TOML table against its allowed keys and returns the converted values."""
    if not isinstance(table, dict):
        raise ConfigError(f"{prefix}: expected a table, got {table!r}")
    out: dict[str, Any] = {}
    for key, value in table.items():
        dotted = f"{prefix}.{key}"
        if key not in keys:
            raise ConfigError(f"{dotted}: unknown key (allowed: {', '.join(sorted(keys))})")
        out[key] = keys[key](dotted, value)
    return out


def config_path_for(board_path: str) -> str:
    """<board>.pnr.toml for <board>.kicad_pcb."""
    base = board_path[:-len(".kicad_pcb")] if board_path.endswith(".kicad_pcb") else board_path
    return base + ".pnr.toml"


def load_config(board_path: str, explicit_path: str | None = None) -> PnrConfig:
    """Reads the configuration of a board: explicit_path if given, else <board>.pnr.toml when it exists, else the
    defaults. Raises ConfigError for an unknown key, a wrong type, or placement enabled before milestone M3."""
    path = explicit_path or config_path_for(board_path)
    if not os.path.exists(path):
        if explicit_path is not None:
            raise ConfigError(f"{explicit_path}: configuration file not found")
        return PnrConfig(RunSettings(), RoutingSettings(), CriticalSettings(), PlacementSettings(), None)
    try:
        with open(path, "rb") as fh:
            data = tomllib.load(fh)
    except tomllib.TOMLDecodeError as e:
        raise ConfigError(f"{path}: not valid TOML: {e}") from e
    for name in data:
        if name not in ("run", "routing", "critical", "placement", "escape"):
            raise ConfigError(f"{name}: unknown section (allowed: critical, escape, placement, routing, run)")
    run = _section("run", data.get("run", {}), RUN_KEYS)
    routing = _section("routing", data.get("routing", {}), ROUTING_KEYS)
    critical_table = data.get("critical", {})
    if not isinstance(critical_table, dict):
        raise ConfigError(f"critical: expected a table, got {critical_table!r}")
    for name in critical_table:
        if name not in ("complete", "backbone"):
            raise ConfigError(f"critical.{name}: unknown table (allowed: backbone, complete)")
    complete = _section("critical.complete", critical_table.get("complete", {}), COMPLETE_KEYS)
    backbone = _section("critical.backbone", critical_table.get("backbone", {}), BACKBONE_KEYS)
    escape = _section("escape", data.get("escape", {}), ESCAPE_KEYS)
    placement = _section("placement", data.get("placement", {}), PLACEMENT_KEYS)
    if placement.pop("enabled", False):
        raise ConfigError("placement.enabled: placement inside `run` is not implemented yet (milestone M3: use "
                          "`kicad-pnr place`)")
    blocks = placement.get("blocks")
    if blocks is not None:
        for name in placement.get("regions", {}):
            if name not in blocks:
                raise ConfigError(f"placement.regions.{name}: unknown block (blocks: {', '.join(sorted(blocks))})")
    critical = CriticalSettings(
        complete_netclasses=complete.get("netclasses", ()), complete_nets=complete.get("nets", ()),
        backbone_netclasses=backbone.get("netclasses", ()), backbone_nets=backbone.get("nets", ()),
        isolation_mm=complete.get("isolation_mm"),
        isolation_exempt_footprints=complete.get("isolation_exempt_footprints", ()))
    return PnrConfig(RunSettings(**run), RoutingSettings(**routing), critical, PlacementSettings(**placement), path,
                     EscapeSettings(**escape))
