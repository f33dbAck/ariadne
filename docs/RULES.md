# Rules that complex boards need

Collected on 2026-12-23 from the rule lists of [Altium
Designer](https://www.altium.com/documentation/altium-designer/pcb-design-rule-types?version=18.0),
Altium's [ten constraints for high-speed boards](https://resources.altium.com/p/high-speed-signal-routing-10-important-pcb-design-constraints),
Analog Devices' [layout advice for switching supplies](https://www.analog.com/en/resources/app-notes/an-136.html)
and Microchip's advice on [crystals](https://onlinedocs.microchip.com/oxy/GUID-ACE76F82-8072-410B-AFA7-16B2BF7B4CBA-en-US-8/GUID-548F39B6-59E1-4990-ABD7-13F327976776.html)
and [supply pins](https://onlinedocs.microchip.com/oxy/GUID-F626284A-58F0-4C25-A6F3-0EA5054F3E2B-en-US-6/GUID-CC81E0B7-6F43-47A3-B90A-1D521C9E3EE4.html).
The order and the effort are our own judgement.

## There now

Smallest gaps, widths by current, matched pairs, longest distance between pads,
longest net, least width with necks, copper for heat, blocked areas, fixed parts,
parts at an edge.

## Missing, most useful first

| Rule | Which boards need it | In the general engine | Effort |
| --- | --- | --- | --- |
| A gap per net, or between two sets of nets | Mains and motor drives; keeping clocks and switching nodes away from sensitive tracks | A gap for each pair of groups instead of one for all | Medium |
| Unbroken ground under fast tracks, and a ground via beside every via of theirs | USB, Ethernet, memory, radio | A path must have a fill of a given group on the next sheet all along | Medium |
| Equal length for a set of nets | Memory, cameras, displays | Pairs become sets of any size; lengths are matched but tracks needn't run side by side | Medium |
| Layers and number of vias per net | Most boards of four layers or more | Allowed sheets and a largest number of joints per group | Small |
| Several vias where the current is high | Motor drives, power supplies | Joints in groups, by a figure per group | Small |
| A set impedance | USB, Ethernet, memory, radio | None: the board layer works out width and gap from the layers | Small, given unbroken ground |
| Small current loops | Switching supplies | A price on the area that a ring of links encloses | Medium |
| Parts on both sides | Dense boards | The arranger may flip bodies | Medium |
| Smaller vias, and vias between some layers only | Chips with balls underneath | Several kinds of joint, each with its sheets | Large |
| Order of the pins along a net | Memory, long buses | A group is linked as a chain in a given order | Medium |
| Height limits and test points | Boards in tight cases; volume production | Regions that only take some bodies; extra terminals | Small |

A larger board will show which of these matter first.
