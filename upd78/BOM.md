# upd78 bill of materials

| Qty | Part | Notes |
|---:|---|---|
| 1 | Raspberry Pi Pico 2 H (headers fitted) | |
| 1 | 63-column breadboard | standard 830-point |
| 1 | `SN74HCT14N` hex Schmitt inverter | **HCT**, not HC (3.3 V -> 5 V level shift for X1, X2, /RESET) |
| 5 | 10 kΩ resistor, 1/4 W | 2x MODE0/MODE1 pull-ups to switched +5 V; 3x 3V3 bias on HCT14 inputs |
| 2 | 100 nF ceramic capacitor | decoupling across HCT14 and NEC VDD/VSS |
| 25+ | Mini test-hook probes + female-to-male jumpers | for the QUIP-64 legs |
| 16+ | Male-to-male breadboard jumper wires | |
