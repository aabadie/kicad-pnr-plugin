#!/bin/sh
# Builds the pfcore extension (the rust PathFinder backend) and copies it next to the Python engine module.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
cargo build --release -j "${JOBS:-4}" --manifest-path "$here/pfcore/Cargo.toml"
dst="$here/../src/kicad_pnr/engines/pfcore.abi3.so"
# Copy then rename: a process that has the old module loaded keeps its own file.
cp "$here/pfcore/target/release/libpfcore.so" "$dst.tmp"
mv -f "$dst.tmp" "$dst"
echo "pfcore built: $dst"
