# g474-buck-60w-mini

The same circuit as [the larger board on the `main` branch](https://github.com/Stavyansh/g474-buck-60w/tree/main) on a board 45 % smaller: **62 x 46 mm instead of 90 x 58 mm**.
**Not built or measured.** Everything below is simulated or calculated.

Same schematic, same 104 parts, same test points, headers and buttons, same firmware. Only the layout is new.

| | g474-buck-60w | mini |
|---|---|---|
| Size | 90 x 58 mm | 62 x 46 mm |
| Parts | all on top | power parts on top, controller and supplies on the back |
| Current, no cooling | about 7.5 A | about 5 A |
| Current, 25 x 25 mm heatsink | 10 A | about 8 A |
| Efficiency, 24 V to 5 V at 10 A | 89.7 % | about 89.5 % |
| Current, heatsink and fan | 10 A | 10 A |

Currents are from a heat model at 28 V in, 5 V out and a 30 C room, up to the point where the firmware's 95 C trip acts. They have no margin and no measurement behind them. The 60 W limit still applies: at 12 V out that is 5 A.

![Top in 3D](hardware/board-3d.png)
![Back in 3D](hardware/board-3d-back.png)

[Top view](hardware/board.png) · [Back view](hardware/board-back.png) · [Schematic](hardware/schematic.pdf)

*KiCad renders. The MOSFETs, driver, inductors, shunt and terminals use the closest bodies in KiCad's library, scaled to size, so the real parts look a little different.*

## What was kept

| | g474-buck-60w | mini |
|---|---|---|
| Ground layer under the parts | unbroken, no tracks | unbroken, no tracks |
| Switching loop, board copper | 0.57 nH | 0.57 nH |
| Snubber path | 1.2-1.7 nH | 1.2-1.7 nH |
| Current-sense pair | 4.7 mm each | 2.5 mm each |

Inductances are hand formulas from the layout.

## Checks

- Design rules, electrical rules and schematic match: 0 errors, 0 warnings, 0 unrouted
- Connections rebuilt from exported Gerber and drill files: 391 pins, no shorts, no opens
- Simulations: 25 of 25 pass. Firmware: 117 of 117 PC tests pass. Both are the originals, because the circuit and the loop inductance did not change. Outputs are in `sim/results` and `firmware/test/results.txt`; the compiled program is in `firmware/release`

## Layout simulations

`sim/layout/run_all.sh` analyses the board file itself. Results are in `sim/layout/results`. They are models, not measurements.

| | This board |
|---|---|
| Noise on the input cable, 28 V to 5 V at 10 A | 85 dBuV at 250 kHz |
| Cable current at 30 MHz, same load | 1.4 uA |
| Copper loss, 24 V to 5 V at 10 A | 0.21 W |
| Current before the 95 C trip, 28 V to 5 V, 30 C room: no cooling / 25 mm heatsink / fan | 5.2 / 8.1 / 10 A |

The noise on the input cable is about 34 dB above the CISPR 32 class B average limit, which applies to mains ports. The small, damped input filter causes it. For quiet supplies, add a filter in the input cable.
Not modelled: stray field of the inductors, the 8 V supply, USB and debug cables.

Against the larger board, the noise on the cables is the same or slightly lower.

## Before building it

- Both sides carry parts, so it needs two stencils and two reflow passes. Solder the back first: its parts are light
- Fit the heatsink on the marked square on the back with an **insulating** pad. The holes there carry up to 28 V under the solder mask
- Use standoffs taller than the heatsink and the parts on the back
- Capacitors and terminals sit within 1 mm of the edge: order single boards or routed tabs, not V-cut panels
- Six small parts on the back have no printed name (C33, C34, C35, C44, C45, C46): see `hardware/assembly-bottom.pdf`
- Order files are in `hardware/fab/rev1`. `hardware/fab/make.sh` makes them again after a layout change

If the circuit of g474-buck-60w changes, this board needs the same change.

## Credits and licence

MIT (`LICENSE`). Third-party firmware files in `firmware/drivers` keep their own licences, included there.
