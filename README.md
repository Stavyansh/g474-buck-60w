# g474-buck-60w

Adjustable 60 W buck converter on a 4-layer PCB, controlled by an STM32G474.
**Rev 1 is ready to order. It has not been built or measured.** Every result below is simulated or calculated. The firmware builds and passes its tests on a PC, but has never run on the board.

| Item | Target |
|---|---|
| Input | 18-28 V (24 V nominal) |
| Output | 3.3-12 V, set in firmware |
| Current | up to 10 A, capped at 60 W |
| Switching | 250 kHz, one phase, synchronous |

## Schematic

KiCad 10 project: `hardware/g474-buck-60w.kicad_pro`. Four pages, 104 parts: overview, power stage, supplies and USB, controller. The electrical rules check is clean. [All pages as PDF](hardware/schematic.pdf)

![Power stage schematic](hardware/power-stage.png)

## Board

![Board render](hardware/board.png)

*KiCad render. The MOSFETs, driver, inductors, shunt and terminals appear as bare pads because they have no 3D model attached.*

90 x 58 mm, 4 layers, 1 oz copper, all parts on top. The design rules check is clean and nothing is unrouted. The connections were also rebuilt from the finished Gerber and drill files and match the schematic.

| Layer | Used for |
|---|---|
| Top | parts, power copper, switching loop, current-sense pair |
| Inner 1 | unbroken ground, no tracks |
| Inner 2 | 3.3 V, input and output power copper |
| Bottom | ground, slow signals |

The ground layer is 0.12 mm under the switching loop, so the loop's board copper adds only about 0.6 nH (hand formula).

**Why 4 layers:** heat. In a thermal model, the high-side MOSFET's pad runs 105 °C above the air on this board and 151 °C above it without the inner layers (10 A, still air, 2.2 W in the MOSFET). 10 A needs a heatsink or a fan.

**Heatsink:** it goes on the back, on the marked square under the MOSFETs. Two ways to fit one, neither of which needs a change to the board:

| Cooling | Q1 above the air at 10 A (heat model, not measured) |
|---|---|
| none | 105 °C |
| stick-on, 23 x 23 x 18 mm with thermal tape (ABL BGA-STD-045), taken 30 % worse than its rating | 78 °C |
| aluminium plate the size of the board on the four M3 holes, with a soft thermal pad on the square | 80 °C |
| the same with a plate of about 120 x 100 mm | 62 °C |

### Made for debugging

- 14 labelled test points, four of them ground
- Header J5: serial console, a timing pin, and two analog outputs that show output voltage, current, error, duty or reference live
- Header J4: programming and trace. USB, or the serial port on J5, can also program the chip
- On USB power alone the chip runs and the gate signals can be checked, with no power in the MOSFETs
- Wiring notes printed on the back

## Simulated results

![Stage 2 results](sim/results/stage2.png)

| Check | Limit | Worst result | Source |
|---|---|---|---|
| Output ripple | 1 % p-p | 0.33 % | ngspice, switching |
| Load step, half to full | 5 % | 3.9 % | switching model with the integer controller |
| Input step, 18 to 28 V | 3 % | 1.9 % | same |
| Phase / gain margin, 1944 tolerance cases | 45 deg / 10 dB | 52.7 deg / 10.3 dB | Python, averaged; nominal case matches ngspice |
| MOSFET voltage, 28 V in, 10 A | 48 V (80 % of rating) | 47.2 V | ngspice, approximate MOSFET model |
| Current into a shorted output | 25 A | 22.2 A | ngspice |
| Bridge voltage when plugging in 28 V | 48 V | 42.7 V | ngspice, five cable types |

Limits are in `sim/design.py` (`SPEC`). They were set before the first run, except the input-filter and plug-in bridge limits, which were added with the parts they check.

**Known weak points:** the MOSFET model is built from datasheet numbers, not supplied by the maker, and wiring inductances are hand calculations from the layout. The heat model has no measurement behind it. Gain margin and overcurrent trip (14.4 A normal peak, 14.9 A lowest trip) pass with little to spare.

**Output accuracy (calculated):** about 0.8 % likely at 3.3 V with one calibration per board, 1.6 % if every part is at its datasheet limit.

## Firmware

C, no operating system, in `firmware/`. The control loop runs every 8 us in an interrupt. Everything that makes decisions (`control.c`, `supply.c`, `console.c`) also builds on a PC; only `hw.c` touches the chip.

- Soft start, also into an already charged output; slow ramp down, so energy pushed back cannot raise the input too far
- Hardware trips for overcurrent and overvoltage that do not need the processor
- Software trips for input range, temperature, overload, bad sensors, wrong reference and a broken feedback path
- Serial console at 115200 baud (`help` lists the commands), bench mode with low limits, two-point calibration, and a record of the last 2 ms before a fault

```
cd firmware
make          # needs arm-none-eabi-gcc
make test     # 117 checks of the same code against a simulated power stage, under a minute
```

The tests were checked too: 28 bugs were put into the firmware on purpose, one at a time, and the tests caught every one. `hw.c` does not run on the PC, so it has only been reviewed.

## Order files

`hardware/fab/make.sh` writes everything into `hardware/fab/rev1/`: Gerbers, drill files, placement, order list and notes for the board maker.

## Run the simulations

```
python3 sim/run_sims.py       # all simulations and checks, about 10 s
python3 sim/power_budget.py   # loss estimate, hand formulas
python3 sim/accuracy.py       # output-voltage and current-trip error, from datasheet limits
```

Needs ngspice, Python 3, numpy, scipy and matplotlib.

## Not proven yet

Nothing has been measured. The first board has to show the real heat at 10 A, the spike at the switch node, control-loop stability, output accuracy and the timing inside the chip.

## Credits and licence

My own work here is under the MIT licence (`LICENSE`).

- The controller model, simulation method and parts of the firmware are adapted from my earlier project g474-digital-buck.
- `firmware/drivers`: ST's low-layer drivers and start-up code from STM32CubeG4 (BSD-3-Clause) and Arm CMSIS headers (Apache-2.0). Licence files are included.
