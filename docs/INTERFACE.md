# Interface

Everything enters and leaves as JSON. Lengths are millimetres, angles are
degrees counter-clockwise, and y points down. A tool is connected by writing an
adapter that produces a circuit or reads a design; the engine stays unchanged.

    tool -> adapter -> circuit -> engine -> design -> adapter -> tool

## Circuit

See `examples/*.json`. Fields: `name`, `layers` (top to bottom; `kind` is
`signal`, or `plane` with a `net`), `outline` (`points`, `cutouts`), `parts`
(`ref`, `footprint`, `value`, optional `fixed` position,
or an `edge` the part must sit at: `left`, `right`, `top` or `bottom`), `nets` (`name`,
`current` in amps, optional `width` that tracks get where there is room, optional
`min_width` and `max_length`, `pins` such as `"R1.2"`), `footprints` (pads, the room a
part needs, and the `marks` it prints), and optionally `rules`, `near` (pairs of pins to keep close) and
`fills`, and `couplings`: pairs of nets with `per_pf`, the harm that 1 pF between
them does, in any unit and with a sign. Adapters can fill these in;
`adapters/ngspice` uses the frequency shift in %. Unknown fields are
refused, so spelling mistakes don't pass silently.

`pairs` lists nets that run side by side and are equally long, for example
`{"nets": ["D-", "D+"], "gap": 0.3, "max_skew": 2.5, "max_loose": 15}`: the gap
between the two tracks, the largest difference in length, and how far either may
run without the other beside it, all in mm. The rules are `pair_skew` and
`pair_apart`, and `measures.pairs` gives the figures. Lengths are compared between
any two *stages*, a stage being a pin of each net, on the same part if there is
one and otherwise the nearest.

`max_distance` lists pads that must be close together, for example
`{"pins": ["C6.2", "ZU4.7"], "mm": 5}`, measured between their centres (rule
`distance`). `min_width` is the least width of a net's tracks, except within
`rules.neck_length` of one of its pads (rule `track_width`). `max_length` limits
all tracks of a net together (rule `net_length`). `heat` lists copper that spreads
a part's heat, for example `{"pin": "U1.4", "area": [-5, -10.5, 5, 1.5],
"all_layers": true}`: a rectangle in the footprint's own coordinates that touches
the pad. The design draws it with `fill_area` and `add_via`; if they are missing
the rule is `heat_copper`. A pad joined to a fill by too few bridges breaks
`thermal_bridges`; that check needs no setting.

`blocks` lists parts to lay out on their own first, for example
`{"name": "power", "parts": ["U1", "C1"], "blocks": [...]}`. A pad's `drill` is the
longer side of its hole; `slot` gives both sides if it isn't round.

## Design

`format` (`ariadne/1`), `violations`, `measures`, the `circuit`, and
`operations`: the list that rebuilds the board from nothing.

`ariadne stray DESIGN.json` lists the capacitance between nets:
`[{"nets":["INV","AMP"],"pf":0.065}]`.

## Operations

`ariadne ops CIRCUIT.json` reads one operation per line and answers each with
one line. Agents can use it to build or change a board step by step.

| Operation | Example |
| --- | --- |
| Set layers | `{"op":"set_layers","layers":[{"name":"F.Cu","kind":"signal"}]}` |
| Set outline | `{"op":"set_outline","outline":{"points":[[0,0],[20,0],[20,15],[0,15]]}}` |
| Place part | `{"op":"place_part","ref":"R1","x":10,"y":5,"rot":90,"side":"top"}` |
| Add track | `{"op":"add_track","net":"VCC","layer":"F.Cu","width":0.2,"path":[[1,1],[5,1]]}` |
| Add via | `{"op":"add_via","net":"GND","at":[3,4]}` |
| Fill area | `{"op":"fill_area","net":"GND","layer":"B.Cu"}` (optional `region`) |
| Block area | `{"op":"block_area","region":[[0,0],[5,0],[5,5]],"layers":["F.Cu"],"blocks":["copper","vias","parts"]}` |
| Place label | `{"op":"place_label","ref":"R1","x":10,"y":7,"rot":90,"side":"bottom"}` |
| Remove | `{"op":"remove","id":"7"}` or a part, `"id":"R1"` |
| Check | `{"op":"check"}` |
| Measure | `{"op":"measure"}` |

`{"op":"undo"}` reverses the last change. Every answer has `ok`, plus `id`,
`error`, `violations` or `measures` where they apply. A refused operation
changes nothing.
