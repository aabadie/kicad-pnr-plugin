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
5. **cleanup**: duplicate vias merged, dangling copper removed, off-45 segments fixed, autorouted segments
   widened back to their class width where there is room (and narrowed back when a custom track_width rule
   breaks). Locked items are never touched; a DRC-driven round that makes the board worse is undone.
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

## Measured numbers (F7 board, 4 layers, 160 x 110 mm, KSZ9563 0.4 mm QFN-64)

- Full run (Freerouting with early stop, rust repair, cleanup, DRC): about 6 minutes.
- Rust backend against the python reference on three F7 repair windows (16 to 151 connections): 1.4 to 5.9 times
  faster per PathFinder run (16 to 103 s instead of 22 to 602 s); 4 threads saved another 0 to 26 %.
- `pathfinder_reroute` on an F7 window: "connection" converged in 48 passes / 72 s, "net" in 37 passes / 79 s.
- Global tiles of 2 mm on an F7 window (28 x 30 mm): 38 passes / 68 s with "connection", 60 passes with "net"
  (against 37 passes / 79 s without tiles); both stay off by default.
- Exact solver: two crossing connections needing a via on a 6 x 6 mm window: solution in 5 s (time limit);
  five tiny-board connections on a 22 x 19 mm window at 0.7 mm: optimal in 0.6 s.
- Escape on the F7 input (tests/data/f7_run8, U10 KSZ9563, 0.4 mm QFN-64, margin 1 mm): 35 pins to escape (the
  others are complete Ethernet pairs, unconnected or already routed), 30 escaped on a 28 x 28 grid of 0.4 mm with
  2 vias, optimal in 79 s; not escaped: four +1V2 pins (plane on In2.Cu, no free via spot next to them) and one
  GND pin. The escape copper alone adds no DRC error.
