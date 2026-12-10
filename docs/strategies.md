# Stages, engines and strategies

## Pipeline

1. **check**: filled copy of the input, DRC, board model. Blocks the run on a complete net with unconnected
   items or unlocked copper, a backbone net with neither locked copper nor a zone, a net both complete and
   backbone, an isolation without its netclass, an unknown engine. Warns on overlapping zones, keep-outs over
   pads, missing courtyards and custom rules (only the DRC checks them).
2. **escape** (optional, `[escape]`): escape routes of the fine-pitch parts, added as locked pre-routes.
3. **route**: the first engine of `run.engines` on the whole board.
4. **repair**: when the DRC still finds errors or unconnected items, the other engines run on windows the tool
   computes (the box of each problem grown by 3 mm, merged up to 40 x 40 mm; a second round with 8 mm). In a
   window, `pathfinder` stands for the ordered strategies of `routing.repair_strategy`. A window result is kept
   only if the DRC then finds no more errors and fewer errors plus unconnected items; otherwise it is reverted.
5. **cleanup**: duplicate vias merged, dangling copper removed, off-45 segments fixed, jogs smoothed, autorouted
   segments widened back to their class width where there is room (and narrowed back when a custom track_width
   rule breaks). A DRC-driven round that makes the board worse is undone. Locked items are not touched, with two
   exceptions: the overhang of a locked segment beyond a junction in its middle (a router joined it there) is
   trimmed back to the junction, on its free end only, never on the pad side; and with `routing.smooth_locked`
   locked chains are smoothed like unlocked ones (they stay locked). The acceptance check allows exactly these
   locked changes.
   - **Jog smoothing** (stages/smooth.py): grid routers leave chains of 0.1 to 0.3 mm segments that jog left
     and right. A chain is a run of segments of one net, layer, width and lock state between two junctions
     (pad, via, branch point, change of width or lock state, arc, or a point in the middle of another segment).
     It is replaced by one straight segment when its ends are on a 0/45/90-degree line, else by the two
     segments of one 45-degree bend (both bend orders tried), when the new path keeps the net class clearance
     (and the isolation distance of the complete nets) to the copper, pads, holes, keep-outs and board edge of
     the other nets and is not longer than the chain. Otherwise sub-chains are shortcut greedily, longest first.
     A DRC then checks the custom rules: a chain whose new copper the DRC flags is put back and the pass is
     redone without it; if the DRC still has more errors or unconnected items, every change is undone. Never on
     the complete critical nets nor on differential pairs (name ending in _P/_N, +/- or P/N with its partner
     net present); pad and via positions never move. The report gives the chains simplified and the segments
     before/after, per net class.
6. **fill, DRC, accept**: zone fill, final DRC (with schematic parity when the schematic is there) and the
   acceptance checks (locked items unchanged, complete nets untouched, backbone nets connected).
7. **report and output**.

## Engines and strategies

- **freerouting** (bulk): Freerouting 2.6 through a DSN export and SES import, in a separate Java process.
  Best on a whole board. `freerouting_timeout_min` stops it early and `freerouting_optimizer = false` skips its
  optimiser: on the F7 its best board comes in its second strategy, and the rest of its time brings little.
  Limits: it sees the class rules, the isolation and the keep-outs but not the other custom rules, and may leave
  a few connections that the repair stage then finishes.
- **pathfinder** (repair): negotiated-congestion A* (PathFinder) on a grid of `grid_mm`, two layers and vias, hard
  masks for clearances, isolation and keep-outs. Backends: rust (pfcore, default) or python (reference, same
  paths). Options: `pathfinder_reroute = "connection"` re-routes only the connections in conflict;
  `pathfinder_global_tile_mm` routes globally on tiles first and confines each detailed search to its corridor.
  Limits: it does not always converge in a crowded window; the repair stage then reverts that window.
- **split-aware routing** (`routing.split_aware_nets`, PathFinder): the reference plane of each routed layer (F.Cu:
  In1.Cu, B.Cu: the last inner layer, or `reference_layer`) is rasterised on the grid from its filled zones, net by net,
  with the via and pad antipads closed (holes up to a via plus 0.7 mm). Split cells: voids and cells where the net
  changes, grown by half the track width of the aware nets, minus the disks of `split_allow_mm` around the allowed
  crossings (stitching capacitors or `split_crossings`). The A* of an aware connection adds `split_cost` to each split
  cell it enters (same sum in the python and rust backends), or may not enter them with "forbid"; it then detours to
  a stitching capacitor or changes layer. The global tile step adds `split_cost` per tile step between two tiles of
  different dominant reference nets with no allowed cell in either. Freerouting does not see it: with
  `split_reroute` (after the repair stage), the aware nets routed across a split away from a capacitor are routed
  again net by net, most uncovered crossings first. Each net is a transaction on a copy: its unlocked copper is
  removed and every other unlocked item locked (PathFinder rips the unlocked copper of every net in its window, so
  this keeps the other nets in place); the DRC lists its missing connections, whose boxes (3 mm margin) become the
  windows; the repair strategies route them until one changes something, within `split_reroute_net_s`; a KiCad child
  that fails or times out skips that window. The copy replaces the board only when the DRC is not worse (errors,
  unconnected items), the net's uncovered crossings went down and the board's did not go up. A second pass with an
  8 mm margin retries the nets not kept while time remains. The report has one line per net and pass (crossings
  before and after, kept or reverted, seconds) and a total. The former all-at-once reroute (every such net ripped at
  once and repaired as a whole) is gone: on the F7 it took 21 min, left 16 unconnected items and was reverted.
  Limits: vias of the aware nets (layer changes of the return current) are not costed; with "forbid" a connection
  whose pads sit on two islands with no allowed crossing is left unrouted.
- **exact** (repair strategy or engine): 0/1 multi-commodity flow on a coarse grid (pitch at least the width plus
  the clearance of every net in the window, a multiple of `grid_mm`, at least 0.2 mm), one commodity per missing
  connection, 4-neighbour arcs on F.Cu and B.Cu, through vias, one net per cell, via clearance constraints;
  objective length plus via cost; solved by HiGHS (`scipy.optimize.milp`) within `repair_exact_time_limit_s`.
  Limits: only windows with at most `repair_exact_max_connections` missing connections; plane nets (with a zone)
  and complete nets are left alone; it adds copper in the free space but rips nothing up; tracks at 0 and 90
  degrees only; inner layers are not routed. The LP relaxation of a multi-commodity flow is weak, so the solver
  often stops at its time limit with a good but unproven solution.
- **escape** (pre-route): for each part of `[escape] parts`, a min-cost flow from each signal pin to the edge of
  its courtyard grown by `margin_mm`, on the pad layer or through a via to the other one, with plane-net pins ending
  in a via into their plane (inside an exposed pad when it is large enough). The grid pitch divides the pad pitch,
  so the channels between pads are counted at the class width and clearance. Pins that cannot escape pay a slack
  cost and are listed in the notes. Limits: same grid model as exact (0/90 degree tracks, two layers); pins
  already joined to copper and complete nets are skipped.

## Placement (`kicad-pnr place`)

Runs on a copy: `<board>.place.kicad_pcb`, a report `<board>.place.md` (cost terms as read and placed, rules met and
violated, every violation) and a picture `<board>.place.png` (outline, locked copper, corridors, regions, ratsnest,
free parts coloured by block). Exit code 0 when no rule is broken, 1 otherwise.

1. **read and constraints** (placement/io.py, constraints.py): parts with their courtyard and pads at rotation 0,
   locked copper as obstacles, the [placement] rules; fixed parts, blocks, regions.
2. **ring** (`method = "ring"`, ring.py): the F7 generator's greedy placer. Parts in order (near-rule parts after
   their target, decoupling capacitors spread over the rail pins of their block's ICs, then the rest towards the
   centre of their placed signal pads); for each, the free spots on rings around its target with the four
   rotations, scored by wire length; the spots that keep its region and near rule first.
3. **global** (`method = "global"`, global_place.py): quadratic placement (one sparse solve per axis, cliques of
   pin-to-pin springs, rule attachments as springs, fixed parts as anchors), then gradient descent with an
   electrostatic density term (bin grid of twice the median part size, potential by cosine transform, fixed charge
   for fixed parts, corridors, locked copper and the outside of the outline) and region penalties, until the
   overflow is under 8 %.
4. **legalization** (legalize.py): Tetris-like, nearest legal spot of each part (near-rule parts first, then by
   size), courtyard gaps, outline, corridors, copper, regions and near rules kept when there is room.
5. **orientation** (orient.py): local search over the four rotations of each free part, then exact enumeration of
   the 4^n rotations of clusters of up to 6 parts attached to the same IC side. Cost (cost.py): pin-level wire length
   (minimum spanning tree per signal net), ratsnest crossings times `crossing_weight`, and rule penalties: decoupling
   capacitor rail pad to its IC pin (and ground pad not nearer), near-rule pad to its target, series resistor end to
   its source (the IC pin on a point-to-point net), crystal pads to the oscillator pins.

Not yet: detailed placement by annealing, routability loop with the tile global router, tidy pass, enclosure
openings (fit.py), outline polygons (the outline is the box of Edge.Cuts).

## PathFinder memory

Every array that is not a single full grid is kept sparse or small, so the peak of a window grows with its cells,
not with its nets times its cells (engines/pf_memory.py):
- passable cells and via blocks: one pair of masks per (width, clearance) class, plus per net the few cells where
  only its own copper blocks the class; the per-net arrays are built on demand (`NetMasks`).
- occupancy: per net, the sorted cell indices of its tracks (per layer) and vias, never full-grid masks.
- end-of-pass clearance check: net by net, in the box of the net's cells grown by its largest clearance distance
  (same cells as on the whole grid).
- parallel batches (rust, threads > 1): searched in chunks of 2 x threads jobs against a copy of the use counts
  taken at the start of the batch, then placed: same paths as one batch at once.
- global-routing corridors: kept as tiles, expanded to cells only for the search that uses them.
- rust A*: dense per-thread state buffers up to 2^23 states (128 MB), a hash map of the visited states above (a
  whole-board search).
Before the masks are built, the child estimates the peak (cells, layers, nets, connections, classes, widths, plane
nets, threads, backend, split map) and refuses the window with `pathfinder not run: estimated peak ...` when it is
above `routing.pathfinder_memory_mb` (default 4000); the engine then returns no change. The estimate is meant to be
an upper bound; it is logged in the window log (`pathfinder: memory estimate`).

Measured (routing child peak RSS): F7 repair window (28 x 30 mm, 151 connections, rust) 746 MB before, 477 MB after
with 1 thread, 859 MB before, 580 MB after with 4 threads, same paths; estimate 685 MB. Whole F7 board in the
enclosure (151 x 147 mm, 1551 x 1516 cells, 295 nets, 434 connections, rust, 1 thread): 19.4 GB before (stopped by
the kernel), 1014 MB after for 60 passes in 54 min; estimate 1533 MB. Synthetic 1000 x 1000 grid with 160 nets:
1679 MB before, 101 MB after.

## Measured numbers (F7 board, 4 layers, 160 x 110 mm, KSZ9563 0.4 mm QFN-64)

- Full run (Freerouting with early stop, rust repair, cleanup, DRC): about 6 minutes.
- Rust backend against the python reference on three F7 repair windows (16 to 151 connections): 1.4 to 5.9 times
  faster per PathFinder run (16 to 103 s instead of 22 to 602 s); 4 threads saved another 0 to 26 %.
- `pathfinder_reroute` on an F7 window: "connection" converged in 48 passes / 72 s, "net" in 37 passes / 79 s.
- Global tiles of 2 mm on an F7 window (28 x 30 mm): 38 passes / 68 s with "connection", 60 passes with "net"
  (against 37 passes / 79 s without tiles); both stay off by default.
- Exact solver: two crossing connections needing a via on a 6 x 6 mm window: solution in 5 s (time limit);
  five tiny-board connections on a 22 x 19 mm window at 0.7 mm: optimal in 0.6 s.
- Escape on the F7 input (tests/data/f7_run8, not published, U10 KSZ9563, 0.4 mm QFN-64, margin 1 mm): 35 pins to escape (the
  others are complete Ethernet pairs, unconnected or already routed), 30 escaped on a 28 x 28 grid of 0.4 mm with
  2 vias, optimal in 79 s; not escaped: four +1V2 pins (plane on In2.Cu, no free via spot next to them) and one
  GND pin. The escape copper alone adds no DRC error.
- Placement of the F7 run 8 input (tests/data/f7_run8, not published, rules of the F7 generator in f7_place.pnr.toml): 124 free
  parts (202 fixed, 134 of them by locked copper). Ring + orientation in 10 s: no overlap, outline, copper or
  corridor clash, 43 of 43 near rules, 1 region left (D11, pulled to the latch of another block), wire 4241 mm
  and 660 crossings against 4256 mm and 672 for the current F7 placement. Global + legalization + orientation in
  12 s: 41 of 43 near rules, wire 4444 mm, 735 crossings.
