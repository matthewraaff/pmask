# upd78 breadboard wiring (`upd78/firmware/pins78.h`)

![wiring](wiring.svg)

Columns numbered as printed on the board: 63 at the left, 1 at the right; row a next to the top rails, row j next to the bottom ones.
Pico 2 straddles the channel at columns 61-42, USB hanging off the left end (pins 1-20 in row h, 40-21 in row c; free holes a/b top, i/j bottom).
74HCT14 straddles at columns 25-19, notch left (pin 1 in f25, pin 14 in e25; pin 7 f19). Rails: top − outer / + inner, bottom − inner / + outer.

## uPD78C1x legs (25 female-to-male jumpers)

| Leg | Signal | Hole | Connects to |
|---:|---|---|---|
| 24 | PC7 | j8 | MODE0 / PC7 node |
| 25 | NMI | bottom + rail, col 14 | bottom + rail |
| 26 | INT1 | bottom − rail, col 14 | bottom − rail |
| 27 | MODE1 | i9 | MODE1 node |
| 28 | /RESET | j20 | HCT14 pin 6 (3Y) |
| 29 | MODE0 | i8 | MODE0 node |
| 30 | X2 | j22 | HCT14 pin 4 (2Y) |
| 31 | X1 | j24 | HCT14 pin 2 (1Y) |
| 32 | VSS | bottom − rail, col 11 | bottom − rail |
| 33 | AVSS | bottom − rail, col 12 | bottom − rail |
| 42 | VAREF | bottom − rail, col 13 | bottom − rail |
| 43 | AVDD | bottom + rail, col 12 | bottom + rail |
| 44 | /RD | a42 | Pico pin 21 (GP16) |
| 45 | /WR | a50 | Pico pin 29 (GP22) |
| 46 | ALE | j42 | Pico pin 20 (GP15) |
| 55 | AD0 | j61 | Pico pin 1 (GP0) |
| 56 | AD1 | j60 | Pico pin 2 (GP1) |
| 57 | AD2 | j58 | Pico pin 4 (GP2) |
| 58 | AD3 | j57 | Pico pin 5 (GP3) |
| 59 | AD4 | j56 | Pico pin 6 (GP4) |
| 60 | AD5 | j55 | Pico pin 7 (GP5) |
| 61 | AD6 | j53 | Pico pin 9 (GP6) |
| 62 | AD7 | j52 | Pico pin 10 (GP7) |
| 63 | /STOP | bottom + rail, col 13 | bottom + rail |
| 64 | VDD | bottom + rail, col 11 | bottom + rail |

## Board links (16 male-to-male)

| Link | From | To |
|---|---|---|
| Pico VBUS to top + rail | a61 | top + rail, col 61 |
| Pico GND to top - rail | a59 | top − rail, col 59 |
| Pico GND to bottom - rail | j59 | bottom − rail, col 59 |
| Pico extra GND to bottom - rail | j44 | bottom − rail, col 44 |
| HCT14 VCC pin14 to permanent +5V | a25 | top + rail, col 25 |
| HCT14 GND pin7 to ground | j19 | bottom − rail, col 19 |
| HCT14 unused input 6A to GND | a24 | top − rail, col 24 |
| HCT14 unused input 5A to GND | a22 | top − rail, col 22 |
| HCT14 unused input 4A to GND | a20 | top − rail, col 20 |
| GP18 to HCT14 1A | a45 | j25 |
| GP19 to HCT14 2A | a46 | j23 |
| GP26 to HCT14 3A | a52 | j21 |
| GP20 to MODE1 | a47 | h9 |
| GP21 to MODE0 | a48 | h8 |
| Pico 3V3 to bias node | a57 | j30 |
| REMOVABLE POWER LINK top + to switched bottom + | top + rail, col 18 | bottom + rail, col 18 |

## Capacitors (100 nF ceramic)

| Cap | From | To |
|---|---|---|
| C1 100 nF HCT14 supply | top + rail, col 26 | top - rail, col 26 |
| C2 100 nF uPD78C1x supply | bottom + rail, col 16 | bottom - rail, col 16 |

## Resistors (5x 10k: MODE1/MODE0 to switched 5 V, HCT14 inputs to 3V3)

| Resistor | From | To |
|---|---|---|
| R1 10k MODE1 pull-up to switched +5V | g9 | bottom + rail, col 9 |
| R2 10k MODE0 pull-up to switched +5V | g8 | bottom + rail, col 8 |
| R3 10k HCT 1A bias | g30 | i25 |
| R4 10k HCT 2A bias | h30 | i23 |
| R5 10k HCT 3A bias | i30 | i21 |

`/WR` (leg 45 -> GP22) is required. Legs 1-23 (including TxD 17 and PC6 23), 34-41, and 47-54 (`A8-A15`) stay unconnected.
