# Configuration: BOARD.pnr.toml

The file sits next to the board (or is given with `--config`). Every key is optional and checked when the file is
read: an unknown section or key, a wrong type or an unknown choice is a configuration error named after its dotted
key (for example `routing.grid`), and the run stops with exit code 2.

## [run]

| key | type | default | use |
| --- | --- | --- | --- |
| `engines` | list of "freerouting", "pathfinder", "exact" | ["freerouting", "pathfinder"] | First engine: bulk routing of the whole board. The others: repair engines run on windows around what is left. "pathfinder" in the repair list stands for `routing.repair_strategy`. |
| `seed` | integer | 1 | Seed of every engine (same seed, same board, same result). |
| `attempts` | positive integer | 3 | Attempts of the bulk router. |
| `time_budget_min` | positive number | 60 | Route and repair stop when it runs out; cleanup, DRC and report always run. |

## [routing]

| key | type | default | use |
| --- | --- | --- | --- |
| `grid_mm` | positive number | 0.1 | PathFinder grid step; the exact solver grid is a multiple of it. |
| `via_diameter_mm`, `via_drill_mm` | positive number | Default class via | Via used by the routers. |
| `autoroute_width` | table class = mm | {} | Routed width of a class when it must be narrower than the class width (power classes); cleanup widens back. |
| `widen` | bool | true | Cleanup widens autorouted segments back to the class width where there is room. |
| `smooth_locked` | bool | false | Cleanup also smooths the jogs of locked copper (pre-routes drawn on a grid); unlocked copper is always smoothed. The new segments stay locked. |
| `keep_unlocked_copper` | bool | false | Freerouting starts from the unlocked copper of the input instead of removing it first. |
| `freerouting_jar` | path | ~/.local/share/kicad-pnr/freerouting-2.6.0.jar | Freerouting 2.6 jar. |
| `java` | path | /usr/lib/jvm/java-25-openjdk-amd64/bin/java | Java 25 binary. |
| `freerouting_passes` | positive integer | 100 | Freerouting maximum passes. |
| `freerouting_timeout_min` | positive integer | none | Stop Freerouting after this many minutes and take its best board; use with the repair stage on dense boards. |
| `freerouting_optimizer` | bool | true | Run the Freerouting optimiser after routing; false for an early stop. |
| `net_layers` | table net pattern = "F.Cu" or "B.Cu" | {} | Keeps the autorouted tracks of matching nets (fnmatch) on one layer, without vias: fast nets over a solid plane. Honoured by Freerouting, PathFinder and the exact solver. |
| `pathfinder_iterations` | positive integer | 60 | Negotiation passes of PathFinder per window. |
| `pathfinder_backend` | "rust" or "python" | "rust" | rust: pfcore extension (rust/build.sh); python: reference A*, same paths. |
| `pathfinder_threads` | positive integer | 1 | Rust backend: connections with disjoint boxes routed in parallel. |
| `pathfinder_reroute` | "net" or "connection" | "net" | Which connections a negotiation pass re-routes: every connection of a net in conflict, or only the connections whose own path is in conflict. |
| `pathfinder_global_tile_mm` | number >= 0 | 0 (off) | Global routing on tiles of this side before the detailed passes. |
| `pathfinder_global_min_mm` | number >= 0 | 20 | Global routing only for windows larger than this on both sides. |
| `pathfinder_memory_mb` | positive integer | 4000 | Memory budget of one PathFinder window: a window (or whole board) whose estimated peak is above it is not routed, with a note `pathfinder not run: estimated peak ...` (see strategies, PathFinder memory). |
| `repair_strategy` | list of "pathfinder", "exact" | ["pathfinder"] | Strategies tried in turn on each repair window. |
| `repair_exact_max_connections` | positive integer | 12 | The exact solver leaves windows with more missing connections alone. |
| `repair_exact_time_limit_s` | positive number | 60 | HiGHS time limit per window (the best solution found is used). |
| `split_aware_nets` | list of net patterns (fnmatch) | [] | Nets whose return current must keep its reference plane: PathFinder adds `split_cost` to every cell of F.Cu or B.Cu over a change of net or a void of the layer's reference plane. |
| `split_cost` | positive number or "forbid" | 50 | Extra cost of such a cell (one grid step costs 1); "forbid" closes those cells to the split-aware nets. |
| `split_allow_mm` | number >= 0 | 2.0 | Crossings within this distance of an allowed crossing point cost nothing extra. |
| `split_crossings` | list of [x, y] (board mm) | none | Allowed crossing points; when absent, the stitching capacitors are found on the board (two pads on two plane nets of the reference layer, each over copper of its own net). |
| `reference_layer` | table "F.Cu" / "B.Cu" = layer name | nearest inner layer with copper zones | Reference plane of each routed layer (on a 4-layer board F.Cu over In1.Cu, B.Cu over In2.Cu). |
| `split_reroute` | bool | false | After the repair stage, the split-aware nets that cross a split away from every allowed crossing are routed again one at a time, most uncovered crossings first (see strategies, split-aware routing). For each net the unlocked copper of that net is removed, every other unlocked item is locked, and the repair strategies route its missing connections split-aware in windows around them (3 mm margin, then 8 mm in a second pass for the nets not kept). The net is kept only when the DRC finds no more errors and no more unconnected items than before, its uncovered crossings went down and the board's did not go up; otherwise the board goes back to its state before that net. Freerouting does not see the planes. |
| `split_reroute_net_s` | positive number | 180 | Routing time cap of one net in the split reroute, from its first window: no window starts after it, and no engine job gets a deadline past it (the run's deadline still applies). |

`kicad-pnr review BOARD [--nets PATTERNS] [--fill]` lists the split crossings and voids of the split-aware nets of a
routed board (each track sampled every 0.25 mm; a void shorter than 0.75 mm is an antipad), with the crossings near an
allowed point marked "covered"; exit code 1 when a crossing is not covered.

## [critical.complete] and [critical.backbone]

| key | type | default | use |
| --- | --- | --- | --- |
| `complete.netclasses`, `complete.nets` | list of names / fnmatch patterns | [] | Nets routed entirely by hand and locked. |
| `complete.isolation_mm` | positive number | none | Clearance between the complete netclasses and every other net, in the routers. |
| `complete.isolation_exempt_footprints` | list of references | [] | Footprints whose pads are exempt from the isolation (the isolating parts). |
| `backbone.netclasses`, `backbone.nets` | list | [] | Nets whose wide paths are drawn by hand; the tool adds the rest. |

## [escape]

| key | type | default | use |
| --- | --- | --- | --- |
| `enabled` | bool | false | Escape routing before the bulk router. |
| `parts` | list of references | [] | Fine-pitch parts (QFN, QFP, BGA) whose pins are escaped. |
| `margin_mm` | positive number | 1.0 | Escape region: the courtyard grown by this margin. |
| `time_limit_s` | positive number | 60 | HiGHS time limit per part. |

## [placement]

Automatic placement, `kicad-pnr place BOARD` (milestone M3, tasks 1 to 4). `enabled` must stay false: placement is
not part of `run` yet.

| key | type | default | use |
| --- | --- | --- | --- |
| `method` | "global" or "ring" | "global" | "global": quadratic placement with a density term, legalization, orientation; "ring": the F7 greedy ring placer, then orientation. |
| `fixed` | list of references | [] | Parts that stay where they are. Locked footprints and parts with locked copper ending on a pad are fixed too. |
| `plane_nets` | list of nets | nets of the copper zones | Nets left out of the wire length and the crossings (their pins reach a plane). |
| `part_gap_mm` | number >= 0 | 0.5 | Courtyard gap inside a block. |
| `block_gap_mm` | number >= 0 | 1.2 | Courtyard gap between blocks (routing channels). |
| `margin_mm` | number >= 0 | 0.4 | Courtyards stay this far inside the outline (box of Edge.Cuts), except parts with an `edge` rule. |
| `block_reach_mm` | positive number | none | Region of a block without one in `regions`: the box of its fixed parts (connectors, holes and test points left out) grown by this. |
| `corridors` | list of [x0, y0, x1, y1] | [] | Placement keep-outs (board mm); the router may still use them. |
| `blocks` | table name = [references] | schematic sheets | Groups of parts; a part in no listed block is a block of its own. |
| `regions` | table block = [x0, y0, x1, y1] | {} | Rectangle the courtyards of a block stay in (soft: a part with no room there, or pulled out by a near rule, is reported). |
| `crossing_weight` | number >= 0 | 1.0 | Cost of one ratsnest crossing, in mm of wire. |
| `rotate` | "none", "passives", "all" | "all" | Parts the orientation optimiser may turn. |
| `max_move_mm`, `escape_halo_mm`, `fine_pitch_mm` | positive number | none | Reserved, not used yet. |

Rule tables, each an array of tables:

- `[[placement.near]]` `part`, `pad` ("REF.PAD", for example "U1.3"), `max_mm`: a pad of `part` within `max_mm` of
  that pad (decoupling, series resistors at their source, crystal load capacitors, pull-downs at their pin). The
  placers place the part there first; its pad on the net of the target pad turns towards it.
- `[[placement.keepout_under]]` `part`, `margin_mm` (default 0): no other courtyard within the margin of that part
  (crystal, antenna).
- `[[placement.edge]]` `part`, `side` ("left", "right", "top", "bottom"), `max_mm` (default 0.5): the courtyard
  within `max_mm` of that side of the outline (connectors, antenna).

Obstacles read from the board: locked tracks and vias (a part on the top side meets F.Cu copper, on the bottom
B.Cu, a part with through-hole pads every layer) and rule areas that keep footprints out. Footprints without pads
(logos) are ignored. A reference, pad or block that the board lacks is a configuration error.

## Example: simple 2-layer board

    [run]
    engines = ["freerouting", "pathfinder"]
    time_budget_min = 20

    [routing]
    autoroute_width = { POWER = 0.3 }
    pathfinder_backend = "python"   # no rust build needed on a small board

    [critical.backbone]
    netclasses = ["POWER"]

## Example: dense 4-layer board (F7-like)

    [run]
    engines = ["freerouting", "pathfinder"]
    attempts = 1
    time_budget_min = 150

    [routing]
    autoroute_width = { POWER = 0.25, HICUR = 0.3, SWNODE = 0.3 }
    freerouting_timeout_min = 3          # early stop: its best board comes in its 2nd strategy
    freerouting_optimizer = false
    pathfinder_backend = "rust"
    pathfinder_threads = 4
    pathfinder_reroute = "connection"
    net_layers = { "/Ethernet/KSZ_RXD*" = "F.Cu", "/Ethernet/KSZ_TXD*" = "F.Cu" }
    repair_strategy = ["pathfinder", "exact"]

    [critical.complete]
    netclasses = ["POE"]
    nets = ["*/P?_TRD_??"]
    isolation_mm = 2.0
    isolation_exempt_footprints = ["J5", "U1"]

    [critical.backbone]
    netclasses = ["HICUR", "SWNODE"]

    [escape]
    enabled = true
    parts = ["U10"]
    margin_mm = 1.0
