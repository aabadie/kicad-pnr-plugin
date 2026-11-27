"""Net classes and net class patterns from a .kicad_pro."""
import fnmatch
import json

from kicad_pnr.model import NetClass


def read_net_settings(pro_path: str) -> tuple[dict[str, NetClass], list[tuple[str, str]]]:
    """(net classes by name, [(pattern, class name)] in file order) of a project file."""
    with open(pro_path, encoding="utf-8") as fh:
        settings = json.load(fh).get("net_settings", {})
    classes = {c["name"]: NetClass(c["name"], float(c["track_width"]), float(c["clearance"]),
                                   float(c["via_diameter"]), float(c["via_drill"]))
               for c in settings.get("classes", [])}
    patterns = [(p["pattern"], p["netclass"]) for p in settings.get("netclass_patterns") or []]
    return classes, patterns


def class_of(net: str, patterns: list[tuple[str, str]]) -> str:
    """The class of the first pattern that matches the net name (fnmatch, case sensitive), else "Default"."""
    for pattern, name in patterns:
        if fnmatch.fnmatchcase(net, pattern):
            return name
    return "Default"
