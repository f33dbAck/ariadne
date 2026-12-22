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
