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
