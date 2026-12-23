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
assumed currents, the sizes the maker must keep to, which pins should be close together, the blocks, and the two USB pairs.

**USB.** D+ and D- run as a pair from the connector past the protection parts to
the series resistors, and again from there to the chip. Their lengths may differ
by 2.5 mm on each stretch, the figure in Renesas' [full-speed USB
guidelines](https://renesas.com/en/document/apn/full-speed-usb-guidelines-full-speed-usb20-board-design-rev100).
How far they may run apart (15 and 5 mm) is our own choice; most of it is the way
in and out of the connector and the two separate protection parts. The 90 ohm
those guidelines also ask for is not aimed at.
