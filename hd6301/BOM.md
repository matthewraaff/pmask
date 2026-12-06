# hd6301 bill of materials

| Ref | Qty | Part | Package | Notes |
|---|---:|---|---|---|
| J1 | 1 | Raspberry Pi Pico 2 H | 40-pin module | headers fitted |
| J1 socket | 2 | 1x20 female header, 2.54 mm | PinSocket 1x20 | |
| U1 | 1 | SDIP-64 socket, 1.778 mm pitch, 19.05 mm rows | SDIP-64 | legs <= 0.7 mm |
| U2 | 1 | `SN74HCT14N` hex Schmitt inverter | DIP-14 | **HCT**, not HC |
| U2 socket | 1 | DIP-14 IC socket | DIP-14 | 7.62 mm |
| Q1 | 1 | `BC557` PNP | TO-92 | |
| R1-R8 | 8 | 470 Ω, 1/4 W | axial | 330 Ω also fine |
| R9 | 1 | 1 kΩ, 1/4 W | axial | |
| R10 | 1 | 1 kΩ, 1/4 W | axial | rev-1 mod (silkscreen says 10k) |
| MOD1, MOD2 | 2 | 10 kΩ, 1/4 W | axial | rev-1 mod (GP18/GP19 pull-ups) |
| C1-C3 | 3 | 100 nF ceramic | 2.5 mm pitch | |
| J2 | 1 | 2x13 male pin header, 2.54 mm | PinHeader 2x13 | optional (logic analyser breakout) |
| H1-H4 | 4 | M3 nylon standoffs | | optional |

Notes:
- **Q1:** silkscreen is for `BC557` (C-B-E, flat face up). An `S8550` (E-B-C) goes in flat face down.
- **U1:** align notch with the pin-1 mark.
- **PCB:** 2-layer, 104 x 74 mm, 1.6 mm FR-4, HASL.
