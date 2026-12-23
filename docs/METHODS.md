# Methods and their sources

Most methods sit behind a trait, so each can be replaced on its own.

| Job | Trait | Method now | Source |
| --- | --- | --- | --- |
| Cheapest path in a graph | `maths::graph::ShortestPath` | A* with buckets for a queue | Hart, Nilsson, Raphael 1968; Dial 1969 |
| Checks on the above | same | A* with a sorted queue; Dijkstra | Dijkstra 1959 |
| Minimisation | `maths::minimise::Minimiser` | Simulated annealing | Kirkpatrick, Gelatt, Vecchi 1983 |
| Arranging bodies | `layout::arrange::Arranger` | Best of four runs of annealing on link length, overlaps, crossings and room for paths to get out | Crossings as a cost: Zhang et al., [Cypress](https://www.csl.cornell.edu/~zhiruz/pdfs/cypress-ispd2025.pdf), ISPD 2025 |
| Routing many groups | `layout::route::Router` | Negotiated congestion | McMurchie, Ebeling, PathFinder, 1995 |
| Tidy paths | `maths::graph::ShortestPath` | Each finished group is routed again on a grid whose nodes know their direction, so that corners have a price | Turn costs by expanding nodes: Caldwell 1961 |
| Filled groups | `layout::route::Router::pour` | The fill is worked out first; strict routing then joins what it leaves apart, and other groups make way if that fails | Our own arrangement of the methods above |
| Even widths | `layout::widen` (not a trait) | A path widens only where the wider level holds for a set length | Our own |
| Matched pairs | `layout::pair` (not a trait) | Routed like the rest, then again with a price on path that isn't beside the partner; the shorter one gets bumps | Our own arrangement of the methods above |
| Large layouts | `layout::nest::Nest` (not a trait) | Clusters solved from the inside out, each a body in the next | Our own arrangement of the methods above |
| Placing labels | `maths::minimise::Minimiser` | Annealing over a list of possible places per label | Christensen, Marks, Shieber 1995 |
| Smallest space | `layout::compact::Compactor` (not a trait yet) | Iterated local search over a pool of finished layouts | Lourenco, Martin, Stutzle 2003 |
| Stray capacitance | `maths::field` (not a trait yet) | Method of moments with image charges for the board material | Harrington 1968; Silvester 1968 |

The capacitance agrees with the Hammerstad-Jensen microstrip formula to about 2 %
when the tracks are cut finely, and 5 % as used.

## Newer methods considered

- **Shortest paths, Duan et al. 2025** ([paper](https://arxiv.org/abs/2504.17033)).
  Better than Dijkstra in theory. [Castro et al.](https://arxiv.org/abs/2511.03007v3)
  implemented it and found Dijkstra 3 to 4 times faster in every test, grids
  included, so it is not used.
- **Gradient-based placement, Cypress 2025.** Beats annealing clearly on its
  test boards of 41 to 476 parts, using a GPU. Our largest has 51 parts, where
  annealing takes about ten seconds. It is the first candidate when boards grow.

To add a method, implement the trait next to the current one and choose it where
the solver is put together (`design` in `crates/pcb/src/design.rs`).
