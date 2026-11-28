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
| `repair_strategy` | list of "pathfinder", "exact" | ["pathfinder"] | Strategies tried in turn on each repair window. |
| `repair_exact_max_connections` | positive integer | 12 | The exact solver leaves windows with more missing connections alone. |
| `repair_exact_time_limit_s` | positive number | 60 | HiGHS time limit per window (the best solution found is used). |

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

Reserved for the placement refinement (milestone M3): `enabled` (must stay false), `max_move_mm`, `rotate`
("none", "passives", "all"), `fixed`, `escape_halo_mm`, `fine_pitch_mm`, `[[placement.near]]` (`part`, `pad`,
`max_mm`). The keys are validated but not used yet.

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
