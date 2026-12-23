# Test board based on the Arduino Uno R3

`uno.json` states the circuit, footprints, board shape and connector positions of
the Uno R3 for the engine. It says nothing about where Arduino put the other
parts or the tracks; that is what the engine works out.

**Source.** `UNO-TH_Rev3e.brd` by Arduino, from "CAD files" on
https://docs.arduino.cc/hardware/uno-rev3/, downloaded 2026-12-22.

**Licence.** The original is licensed under the Creative Commons
Attribution-ShareAlike 4.0 International License
(https://creativecommons.org/licenses/by-sa/4.0/), so `uno.json` and every board
made from it are under that licence too. Pass on this notice with them.

**Changes.** Test points, alignment marks and the drawing frame are left out. The
ground jumper moved from the back to the front. All other parts except the
connectors and the reset button are free to move. Octagonal pads became round, and rows of
overlapping holes became slots. Tracks may be 0.2 mm
wide where there is no room for the original's 0.254 mm, and gaps 0.2 mm instead of 0.254 mm.

**Name.** Arduino is a trademark, which the licence doesn't cover. This board is
not an Arduino product, and its name and logo must not be printed on it.

To make `uno.json` again from the original:

    python3 -I adapters/eagle/import_board.py UNO-TH_Rev3e.brd examples/uno/settings.json examples/uno/uno.json

`settings.json` holds what the board file doesn't say: which parts are fixed, the
assumed currents, the sizes the maker must keep to, which pins should be close together, the blocks, the two USB pairs,
and the rules below.

**USB.** D+ and D- run as a pair from the connector past the protection parts to
the series resistors, and again from there to the chip. Their lengths may differ
by 2.5 mm on each stretch, the figure in Renesas' [full-speed USB
guidelines](https://renesas.com/en/document/apn/full-speed-usb-guidelines-full-speed-usb20-board-design-rev100).
How far they may run apart (15 and 5 mm) is our own choice; most of it is the way
in and out of the connector and the two separate protection parts. The 90 ohm
those guidelines also ask for is not aimed at.

**Clocks, supply, power and heat.** Supply and reference capacitors sit within
5 mm of the pin they serve. Microchip only says ["as close as
possible"](https://onlinedocs.microchip.com/oxy/GUID-F626284A-58F0-4C25-A6F3-0EA5054F3E2B-en-US-6/GUID-CC81E0B7-6F43-47A3-B90A-1D521C9E3EE4.html),
so the figure is our own. The same goes for the clock tracks: at most 10 mm of track
per net at the processor and 14 mm at the USB chip, which has two more parts on
each net. Power tracks are at least 0.6 mm wide before the 5 V regulator and
0.4 mm after it. The regulator gets 10 x 12 mm of copper on both sides. Texas
Instruments' figures for [a similar regulator](https://www.ti.com/document-viewer/LM1117/datasheet/GUID-25E393EA-E9CF-4285-AF55-DE72DB6E2B71)
in the same package put that at about 90 degrees C per watt, against 136 without.
