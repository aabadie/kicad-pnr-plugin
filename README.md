# kicad-pnr

Place and route for KiCad boards. The designer places the parts roughly, locks the ones that must not move and
routes the critical nets by hand (locked); the tool routes everything else with selectable engines (Freerouting,
PathFinder), cleans up, fills the zones and checks the result with the KiCad DRC.

Design: /work/iot-lab/plans/kicad-pnr/design.md. Status: milestone M1 (command line) in progress.
