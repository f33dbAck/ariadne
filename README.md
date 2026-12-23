# Ariadne

A geometry engine. It arranges bodies in a space and links them with paths,
under limits on how close things may come. Its first use is laying out circuit boards.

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
    target/release/ariadne solve examples/filter_4layer.json -o out/filter.json
    python3 adapters/kicad/verify.py out/filter.json examples/filter_4layer.json out/filter

The last line writes `out/filter/filter.kicad_pcb` and the manufacturing files,
and needs KiCad (tested with 7.0.11) with its footprints, plus `pip install shapely`.

To see what a layout does to a circuit's behaviour (needs ngspice):

    python3 adapters/ngspice/simulate.py weights examples/filter.cir examples/filter_2layer.json
    target/release/ariadne shrink examples/filter_2layer.json --harm-price 300 -o out/small.json
    python3 adapters/ngspice/simulate.py layout examples/filter.cir out/small.json

The first line only has to be run again when the circuit changes.

## Large designs

A circuit can name `blocks`: parts that are laid out on their own first and then
placed as one piece. Blocks can be made of blocks. The solver works from the
inside out, checks that every net that leaves a block can get out, and links the
blocks last. It keeps the tracks inside a block unless one is in the way.
Nets with a fill, such as ground, are linked at the end across the whole board.
`examples/uno` is a board of 51 parts done this way:

    target/release/ariadne solve examples/uno/uno.json --attempts 60 --block-attempts 16 -o out/uno.json
    target/release/ariadne solve examples/uno/uno.json --attempts 60 --block-attempts 0 -o out/whole.json

`docs/BLOCKS.md` compares the two. The second line ignores the blocks and lays everything out at once.

## Tidy tracks

Every board gets tidy tracks: once nothing conflicts, each net is routed again
with a price on corners, and a track only changes width where the new width holds
for at least 5 mm, or from end to end. The prices and the 5 mm are in
`crates/pcb/src/design.rs`; the general engine takes them as options
(`corner_cost` and the `run` of `widen`). `measures.corners` counts the bends.

## Rules for clocks, supply, power and heat

| What for | In the circuit | What the engine does |
| --- | --- | --- |
| Supply capacitors | `max_distance` between two pads | Places the parts no farther apart |
| Clocks | `max_length` of a net | Places its parts close together, routes it early when tidying |
| Power | `min_width` of a net | Keeps its tracks this wide; within `neck_length` (3 mm) of a pad they may be narrower |
| Heat | `heat`: a rectangle of copper at a pad | Keeps it free of other parts and tracks, fills it and, with `all_layers`, joins the layers by vias |

All are firm: a layout that breaks one is thrown away. In the general engine they
are ties between terminals, a longest length per group, necks, and terminals that
are on every sheet. `docs/RULES.md` lists what else complex boards need, and in
which order it might be added.

Nets with a fill, such as ground, are linked by the fill. Tracks and vias are only
added for pads that the fill can't reach, or holds by a single bridge.

## Matched pairs

`pairs` names two nets that run side by side and are equally long, such as the
two lines of a USB port. The tracks are first routed like any others and then
pulled together; the shorter one gets bumps until the two match. In the general
engine a pair is any two groups of paths: a test in `plumbing.rs` runs the flow
and return pipes of a radiator side by side.

## Test

    cargo test
    python3 -m pytest tests        # needs KiCad, ngspice, shapely and the release build

## State

`solve` finds a layout that works. `shrink` also looks for the smallest and
cheapest board, no larger than the circuit's outline. Its prices are in
`crates/pcb/src/design.rs`; they are stand-ins, not a manufacturer's price list.
`--for batch` (the default) counts area first, `--for prototype` keeps the board
at about 30 x 30 mm, where single boards are cheap, and improves what is on it.
`--harm-price` makes it also weigh how the layout disturbs the circuit.

Known limits:

- The solver places parts on the front only, in quarter turns. (Parts can be
  fixed, or placed by an operation, on either side and at any angle.)
- Routing uses a 0.1 mm grid, so gaps finer than that are not exploited.
- Vias always go through the whole board.
- Every net has the same smallest gap.
- `max_distance` is measured in a straight line between pads, not along the track.
- The shape and place of an area for `heat` are given, not worked out, and no
  temperature is calculated.
- Pairs keep a spacing and equal lengths, but nothing aims at a set impedance,
  and a pair's two vias are not kept together.
- Where a pad can only be joined to a fill by a single thin bridge, the layout is
  rejected (rule `thermal_bridges`). If no layout is found, try another `--seed`.
- Parts in a block can't also be fixed or held at a board edge.
- Only rectangular outlines without cut-outs can be shrunk.
- Labels are placed last and don't affect the board's size. Beside a part where
  there is room, or else behind it on the back. A part's own printed marks may
  still run off a board edge.
- Only stray capacitance between nets is modelled. Track resistance and
  inductance, component bodies and gaps in planes are left out.
