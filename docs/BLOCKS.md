# What laying out in blocks costs

Measured on 2026-12-22 with four processor cores. Averages; every layout counted
passed the engine's own check.

| Board | Runs each | In blocks | In one piece |
| --- | --- | --- | --- |
| Uno, 0.15 mm gaps, 0.6 mm vias: track | 5 and 4 | 1,627 mm, 86 vias | 1,493 mm, 81 vias |
| Uno, 0.2 mm gaps, 1.1 mm vias: track | 4 | 1,898 mm, 104 vias | 1,643 mm, 87 vias |
| The same: time | 4 | 81 s | 40 s |
| Two-layer filter, shrunk: area | 3 | 165.5 mm2 | 157.7 mm2 |

So at 51 parts, blocks cost 9 to 16 % more track and save no time yet: the time
goes into making each block small, and into blocks that don't fit together. They
should pay off when a block is used more than once, is already known to work, or
when the whole is too large to solve at once. None of that has been tested.

For comparison, Arduino's own board has 2,000 mm of track and 82 vias. It isn't
quite like for like: its gaps are wider (0.254 mm), it has some 55 test points,
and it fills areas with +5 V as well as ground.

## With the USB lines as matched pairs

Measured on 2026-12-23, 4 runs each, same rules (0.2 mm gaps, 1.1 mm vias). All
eight boards pass KiCad 7 without errors.

| | In blocks | In one piece |
| --- | --- | --- |
| Track | 1,830 mm, 99 vias | 1,628 mm, 76 vias |
| Time | 138 s | 208 s |
| D+/D-: difference in length | 0.9 to 2.4 mm | 0.0 to 0.8 mm |
| D+/D-: longest stretch apart | 4.7 to 13.7 mm | 6.5 to 12.0 mm |

The eight boards behind the table above this one all break the pair limits (2.5 mm
and 15 mm), by up to 5.2 and 11.8 mm. Pairs cost no extra track, but finding a
board takes longer, because a layout that can't bring its pairs together is thrown
away. Four runs are too few to say that blocks are now the faster way.

## With tidy tracks

The same eight runs on 2026-12-23, once corners had a price and widths were evened
out. All eight boards pass KiCad 7 without errors, and the pairs stay in their limits.

| Average of 8 Uno boards | Before | After |
| --- | --- | --- |
| Corners, without the pairs | 1,203 | 289 |
| Changes of width along a track | 431 | 56 |
| Track | 1,729 mm | 1,699 mm |
| Vias | 87 | 85 |

On the shrunk two-layer filter (3 runs each) corners fell from 60 to 13. Its area
averaged 158.1 instead of 161.4 mm2, vias rose from 2.7 to 4.3, and the search
took 50 instead of 34 s.

## With rules for clocks, supply, power and heat

Measured on 2026-12-23, 4 runs each. All eight boards pass KiCad 7 without errors
and keep every new rule. Ground is now linked by its fill instead of by tracks,
and only the best of four placements is routed.

| | In blocks | In one piece |
| --- | --- | --- |
| Track | 1,509 mm, 84 vias | 1,559 mm, 92 vias |
| Time | 60 to 165 s, 103 s on average | 42 to 349 s, 200 s on average |

In these few runs blocks needed slightly less track than one piece and about half the time:
parts that must sit close together are already together when the board is laid out.

| Uno | Arduino's own | Before, 8 boards | Now, 8 boards |
| --- | --- | --- | --- |
| Main supply capacitor to the processor's pin | 2.9 mm | 9.9 to 14.7 mm | 1.8 to 3.5 mm |
| Each processor clock net | 4.9 mm | 4.9 to 44.3 mm | 1.3 to 5.7 mm |
| Each USB chip clock net | 7.9 and 8.0 mm | 6.1 to 15.2 mm | 4.2 to 11.7 mm |
| Power track narrower than its rule | 12 % | 42 to 63 % | 14 to 24 %, all within 3 mm of a pad |
| Copper for the regulator's heat | about 170 mm2 on both sides | none | 120 mm2 on both sides |

The shrunk two-layer filter (3 runs each) has a third less track than before, 41
instead of 62 mm, but its area averages 166.2 instead of 158.1 mm2.
