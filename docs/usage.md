# Using kicad-pnr on a board

kicad-pnr routes what the designer has not routed: the designer places the parts, routes and locks the critical
nets, and the tool routes the rest, repairs what the bulk router leaves, cleans up, fills the zones and checks the
result with the KiCad DRC. It never moves a part and never removes a locked item.

## What the board must provide

- A KiCad 9 project: `BOARD.kicad_pcb` with its `BOARD.kicad_pro` next to it (a run stops with exit code 2
  without it). With `BOARD.kicad_sch` next to the board, the final DRC also checks schematic parity.
- Parts placed, with a courtyard on every footprint (the check stage warns otherwise; escape routing needs it).
- Net classes in the project: track width, clearance, via diameter and drill. The autorouters use the class
  width, or `routing.autoroute_width` for a class when the routed width must be narrower than the class width
  (the cleanup stage widens the tracks back where there is room).
- Critical nets, declared in `BOARD.pnr.toml` (see configuration.md):
  - complete nets (`[critical.complete]`): routed entirely by hand and locked, for example Ethernet pairs or an
    isolation domain. The tool adds nothing to them; the check stage blocks the run if one has unconnected items
    or unlocked copper.
  - backbone nets (`[critical.backbone]`): their wide paths (power) drawn by hand and locked, or a zone; the tool
    adds the remaining small connections. The check stage blocks the run if one has neither locked copper nor a
    zone.
- Zones for the planes (GND, power). Plane nets are joined by the zone fill; kicad-pnr fills with the pcbnew
  filler after writing the DRC report, so that the custom rules are honoured by the fill.
- An optional `BOARD.kicad_dru` with custom rules. Every rule is checked by the final DRC, so a route that breaks
  one is reported, but the routers themselves only honour:
  - the net class rules (width, clearance, via) and the board minimums;
  - `critical.complete.isolation_mm` (isolation between the complete netclasses and the rest, with the
    exempted footprints), in Freerouting (class clearance) and in PathFinder (hard mask);
  - keep-out rule areas (no tracks, no vias) in every engine;
  - a custom `track_width` rule is honoured by the cleanup widening (it narrows back a segment that breaks it).
  Other custom clearances (for example a smaller pad to pad clearance inside a fine-pitch part) are not seen by
  the routers: keep them in the net classes or route that area by hand.

## Install

- KiCad 9.0.8: the `pcbnew` Python module and `kicad-cli` (every KiCad step runs in a child process).
- Python 3.11 or later with numpy, scipy (HiGHS for the escape and exact solvers) and matplotlib.
- Freerouting engine: Java 25 and `freerouting-2.6.0.jar`, default path
  `~/.local/share/kicad-pnr/freerouting-2.6.0.jar` (`routing.freerouting_jar`, `routing.java`). Its usage
  statistics are always disabled.
- Rust PathFinder backend (default `routing.pathfinder_backend = "rust"`): build it once with `rust/build.sh`
  (cargo, `-j 4`; it copies the extension to `src/kicad_pnr/engines/pfcore.abi3.so`). Without it, choose
  `pathfinder_backend = "python"`; a run with the rust backend missing says so in its notes and PathFinder does
  not route.

## Command line

    PYTHONPATH=src python3 -m kicad_pnr check BOARD.kicad_pcb [--config FILE]
    PYTHONPATH=src python3 -m kicad_pnr run BOARD.kicad_pcb [--in-place] [--engines freerouting,pathfinder]
                                                             [--seed N] [--attempts N] [--config FILE]
    PYTHONPATH=src python3 -m kicad_pnr place BOARD.kicad_pcb [--config FILE] [--method global|ring]
    PYTHONPATH=src python3 -m kicad_pnr review BOARD.kicad_pcb [--nets PATTERNS] [--fill] [--config FILE]

- `check`: fills a copy, runs the DRC and lists what is fixed, which critical nets are ready, the warnings and
  what would block a run. The board is not changed.
- `run`: the whole pipeline (strategies.md). Writes `BOARD.pnr.kicad_pcb` (with its project files) next to the
  board. `--in-place` overwrites the board after a timestamped backup and refuses to run while KiCad has the
  board open (lock file). `--engines`, `--seed` and `--attempts` override `run.*` of the configuration.
- `place`: places the free parts (configuration `[placement]`) into `BOARD.place.kicad_pcb`, with a report
  `BOARD.place.md` and a picture `BOARD.place.png` (strategies.md, Placement). Exit code 1 when a rule is broken.
- `review`: lists the split crossings and voids of the split-aware nets (configuration.md). The board is not
  changed.

## Run folder and report

Each run writes `BOARD.pnr-runs/<timestamp>/`:

- `00-input.kicad_pcb` (filled copy) and `00-input-drc.json`; `00-escape.kicad_pcb` when escape routing ran;
- `01-route.kicad_pcb`, `02-repair.kicad_pcb`, `03-cleanup.kicad_pcb` and their DRC reports, `04-final-drc.json`;
- `work/`: engine files (DSN, SES, Freerouting logs, repair trials);
- `report.json` and `report.md`: versions (kicad-cli, Freerouting jar hash), seed, configuration, seconds per
  stage, metrics before and after (unconnected items, DRC errors, vias, track length), DRC errors by type,
  acceptance problems and the engine notes (one line per window and strategy, kept or reverted);
- `problem-N.png`: a picture of each remaining problem area.

## Exit codes

- 0: complete (no unconnected item, no DRC error, the acceptance checks pass).
- 1: partial: a board is written, the report lists what is left.
- 2: stopped: blocking check, missing project file, configuration error or an internal error (in the report).
