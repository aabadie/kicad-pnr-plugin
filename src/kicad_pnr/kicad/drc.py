"""The kicad-cli DRC, parsed into a DrcReport. kicad-cli is the DRC of record (design 3)."""
import json
import subprocess
from dataclasses import dataclass

from kicad_pnr.model import BoardModel


@dataclass(frozen=True)
class DrcItem:
    uuid: str
    description: str
    x: float
    y: float


@dataclass(frozen=True)
class DrcViolation:
    type: str
    severity: str
    description: str
    items: tuple[DrcItem, ...]


@dataclass(frozen=True)
class DrcReport:
    errors: tuple[DrcViolation, ...]
    warnings: tuple[DrcViolation, ...]
    unconnected: tuple[DrcViolation, ...]
    parity: int
    json_path: str


def _violation(v: dict[str, object]) -> DrcViolation:
    items = tuple(DrcItem(str(i.get("uuid", "")), str(i.get("description", "")), float(i["pos"]["x"]),
                          float(i["pos"]["y"])) for i in v.get("items", []))
    return DrcViolation(str(v.get("type", "")), str(v.get("severity", "")), str(v.get("description", "")), items)


def run_drc(path: str, out_json: str, parity: bool = False) -> DrcReport:
    """Runs kicad-cli pcb drc on a board file (zones as saved: fill them first) and parses its JSON report."""
    cmd = ["kicad-cli", "pcb", "drc", "--format", "json", "--units", "mm"]
    if parity:
        cmd.append("--schematic-parity")
    proc = subprocess.run(cmd + ["-o", out_json, path], capture_output=True, text=True, check=False)
    try:
        with open(out_json, encoding="utf-8") as fh:
            data = json.load(fh)
    except (OSError, json.JSONDecodeError) as e:
        raise RuntimeError(f"kicad-cli pcb drc gave no report for {path}: {proc.stderr.strip() or proc.stdout.strip()}") from e
    violations = [_violation(v) for v in data.get("violations", [])]
    return DrcReport(tuple(v for v in violations if v.severity == "error"),
                     tuple(v for v in violations if v.severity != "error"),
                     tuple(_violation(v) for v in data.get("unconnected_items", [])),
                     len(data.get("schematic_parity", [])), out_json)


def nets_of_unconnected(report: DrcReport, model: BoardModel) -> frozenset[str]:
    """The nets of the unconnected items, found through the uuids of the model's pads, tracks, vias and zones."""
    net_of = {p.uuid: p.net for p in model.pads}
    net_of.update({t.uuid: t.net for t in model.tracks})
    net_of.update({v.uuid: v.net for v in model.vias})
    net_of.update({z.uuid: z.net for z in model.zones})
    return frozenset(net_of[i.uuid] for u in report.unconnected for i in u.items if i.uuid in net_of)
