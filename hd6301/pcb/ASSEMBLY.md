# hd6301 carrier assembly

## Soldering order
1. `R1-R10` (`R1-R8` = 470 Ω, `R9` = 1k, **`R10` = 1k** instead of silkscreen 10k)
2. `C1-C3` (100 nF)
3. `Q1` (`BC557`, flat face toward "flat face up"; `S8550` goes the other way)
4. `U2` DIP-14 socket
5. `J1` two 1x20 female headers
6. `U1` SDIP-64 socket
7. `J2` 2x13 header (optional)

## Rev-1 mods
1. **Cut `GP26` (`E`):** snip pin 31 on the `J1` header (`GP26` isn't 5 V tolerant; `E` stays on `J2.19`).
2. **`GP18`/`GP19` pull-ups:** bodge 10k from Pico pin 36 (`3V3`) to pin 24 (`GP18`) and pin 25 (`GP19`) on the underside so `EXTAL` and `/RES` stay 0 V in `BOOTSEL`.
3. **`R10 = 1k`:** keeps `Q1` off against the RP2350 boot pull-down on `GP22`.

## J2 breakout (2x13, odd pins left)
`D0-D7`, `A0-A7`, `/RD`, `/WR`, `E`, `EXTAL`, `/RES`, `MP0`, `MP1`, `VCC_SW`, `GND`, `GND`.

## Gerbers
Upload `gerbers/pico6301_carrier_gerbers.zip` (2-layer, 1.6 mm FR-4, HASL).
