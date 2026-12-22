# Geometry engine

Arranges bodies in a space and links them with paths, under limits on how close
things may come. Its first use is laying out circuit boards.

| Layer | Folder | Knows about |
| --- | --- | --- |
| Maths | `crates/maths` | shapes and gaps, graphs and paths, minimisation |
| Layout | `crates/layout` | bodies, terminals, groups, paths, limits |
| Circuit boards | `crates/pcb` | parts, nets, tracks, vias, copper rules |
| Tools | `adapters/<tool>` | one outside program each, such as KiCad |

Each layer uses only those above it. The Rust code has no knowledge of any
outside tool; adapters exchange JSON files with it (see `docs/INTERFACE.md`).
`crates/layout/tests/plumbing.rs` uses the same engine to run pipes through a
two-storey building.

## Use

    cargo build --release
    target/release/pcb-engine solve examples/filter_4layer.json -o out/filter.json
    python3 adapters/kicad/verify.py out/filter.json examples/filter_4layer.json out/filter

The last line writes `out/filter/filter.kicad_pcb` and the manufacturing files,
and needs KiCad (tested with 7.0.11) with its footprints, plus `pip install shapely`.

## Test

    cargo test
    python3 -m pytest tests        # needs KiCad, shapely and the release build

## State

This version finds a layout that works. It does not yet try to make it small,
cheap or electrically good. Known limits:

- Parts are placed on the front only, in quarter turns. (Parts can be fixed, or
  placed by an operation, on either side and at any angle.)
- Routing uses a 0.1 mm grid, so gaps finer than that are not exploited.
- Vias always go through the whole board.
- Labels printed on the board can overlap; KiCad reports them as warnings.
