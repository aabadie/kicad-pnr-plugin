"""Run report (design 6.11): report.json for scripts, report.md for people, and a PNG of each problem area."""
import json
import os
from typing import Any

from kicad_pnr.kicad.read import read_board
from kicad_pnr.model import Box


def render_box(board_path: str, box: Box, drc_json: str, out_png: str) -> None:
    """Draws a window of a board: F.Cu red, B.Cu blue, pads, vias, and the DRC problems as black crosses."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    model = read_board(board_path)
    width_in = 10.0
    fig, ax = plt.subplots(figsize=(width_in, max(2.0, width_in * box.height / max(box.width, 1e-6))))
    points_per_mm = width_in * 72.0 / max(box.width, 1e-6)
    colours = {"F.Cu": "#c0392b", "B.Cu": "#2e5fa1"}
    for p in model.pads:
        if box.grow(1.0).intersects(p.box):
            colour = "#8a8a8a" if len(p.layers) > 1 else colours.get(p.layers[0] if p.layers else "", "#8a8a8a")
            ax.add_patch(Rectangle((p.box.x0, p.box.y0), p.box.width, p.box.height, color=colour, alpha=0.6))
    for t in model.tracks:
        if box.grow(1.0).intersects(Box(min(t.x0, t.x1), min(t.y0, t.y1), max(t.x0, t.x1), max(t.y0, t.y1))):
            ax.plot([t.x0, t.x1], [t.y0, t.y1], color=colours.get(t.layer, "#555555"), alpha=0.8,
                    linewidth=max(0.5, t.width * points_per_mm), solid_capstyle="round")
    for v in model.vias:
        if box.grow(1.0).intersects(Box(v.x, v.y, v.x, v.y)):
            ax.add_patch(Circle((v.x, v.y), v.diameter / 2, color="#2d2d2d"))
    if os.path.exists(drc_json):
        with open(drc_json, encoding="utf-8") as fh:
            drc = json.load(fh)
        for v in drc.get("violations", []) + drc.get("unconnected_items", []):
            if v.get("severity", "error") != "error" and "unconnected" not in str(v.get("type", "")):
                continue
            for i in v.get("items", []):
                x, y = float(i["pos"]["x"]), float(i["pos"]["y"])
                if box.x0 <= x <= box.x1 and box.y0 <= y <= box.y1:
                    ax.plot([x], [y], marker="x", color="black", markersize=12, markeredgewidth=2)
    ax.set_xlim(box.x0, box.x1)
    ax.set_ylim(box.y1, box.y0)
    ax.set_aspect("equal")
    ax.set_title(f"{os.path.basename(board_path)}  ({box.x0:.1f}, {box.y0:.1f}) - ({box.x1:.1f}, {box.y1:.1f}) mm")
    fig.savefig(out_png, dpi=110, bbox_inches="tight")
    plt.close(fig)


def _plain(value: Any) -> Any:
    """JSON-friendly copy: dataclasses become dicts, sets sorted lists, mappings dicts."""
    if hasattr(value, "__dataclass_fields__"):
        return {k: _plain(getattr(value, k)) for k in value.__dataclass_fields__}
    if isinstance(value, (set, frozenset)):
        return sorted(_plain(v) for v in value)
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if hasattr(value, "items"):
        return {str(k): _plain(v) for k, v in value.items()}
    return value


def write_report(summary: Any) -> tuple[str, str]:
    """Writes report.json and report.md of a RunSummary into its run folder; returns their paths."""
    data = _plain(summary)
    os.makedirs(summary.run_dir, exist_ok=True)
    json_path = os.path.join(summary.run_dir, "report.json")
    with open(json_path, "w", encoding="ascii", errors="replace") as fh:
        json.dump(data, fh, indent=2, ensure_ascii=True)
    accept = data.get("accept") or {}
    status = {0: "complete", 1: "partial", 2: "stopped"}.get(summary.exit_code, "stopped")
    lines = [f"# kicad-pnr run: {status}", "",
             f"- board: {summary.board}",
             f"- output: {summary.output or 'none'}",
             f"- seed: {summary.seed}, engines: {', '.join(data.get('config', {}).get('run', {}).get('engines', []))}"]
    if summary.error:
        lines += ["", "## Error", "", summary.error]
    if data.get("check"):
        lines += ["", "## Check", ""]
        lines += [f"- blocking: {b}" for b in data["check"]["blocking"]] or ["- nothing blocking"]
        lines += [f"- warning: {w}" for w in data["check"]["warnings"]]
    lines += ["", "## Before and after", "", "| | unconnected | vias | track mm |", "|---|---|---|---|"]
    for name in ("before", "after"):
        m = data.get(name) or {}
        lines.append(f"| {name} | {m.get('unconnected', '')} | {m.get('vias', '')} | {m.get('track_mm', '')} |")
    lines += ["", "## Time per stage (s)", ""]
    lines += [f"- {k}: {v:.1f}" for k, v in (data.get("stage_seconds") or {}).items()]
    if accept:
        lines += ["", "## Problems", ""]
        lines += [f"- {p['kind']}: {p['message']}" for p in accept.get("problems", [])] or ["- none"]
        narrow = accept.get("narrow_mm_by_net") or {}
        if narrow:
            lines += ["", "## Length under the net class width (mm)", ""]
            lines += [f"- {net}: {mm:.1f}" for net, mm in sorted(narrow.items(), key=lambda kv: -kv[1])]
        added = accept.get("backbone_additions") or {}
        if added:
            lines += ["", "## Items added to backbone nets", ""]
            lines += [f"- {net}: {n}" for net, n in sorted(added.items())]
    if data.get("engine_notes"):
        lines += ["", "## Engine notes", ""] + [f"- {n}" for n in data["engine_notes"]]
    md_path = os.path.join(summary.run_dir, "report.md")
    with open(md_path, "w", encoding="ascii", errors="replace") as fh:
        fh.write("\n".join(lines) + "\n")
    return json_path, md_path
