# hd6301

Dumps the internal 16 KB mask ROM from a Hitachi `HD6301Y0` / `HD63B01Y0` / `HD6301X0` using a Pico 2 and a `74HCT14`. Core 0 runs the clock/reset glitch, core 1 serves a 256-byte external ROM stub, and PIO captures every `/WR` cycle.

- `firmware/` - `main.c`, `wrcap.pio`, `pins.h`, `stub.h`, `dumplogic.h`
- `pcb/` - `pico6301_carrier_routed.kicad_pcb`, Gerbers (`gerbers/pico6301_carrier_gerbers.zip`), `ASSEMBLY.md`
- `BOM.md` - bill of materials

## Rev-1 PCB notes

If you order `pcb/gerbers/pico6301_carrier_gerbers.zip` as-is:
- Cut the `GP26` (`E`) trace / snip Pico pin 31 (`GP26` isn't 5 V tolerant).
- Add 10k pull-ups on `GP18` and `GP19` to `3V3` so the `74HCT14` doesn't drive `EXTAL`/`/RES` high during `BOOTSEL`.
- Fit `R10 = 1k` (silkscreen says `10k`).

Don't enter `BOOTSEL`, flash a UF2, or unplug USB while the chip is powered/seated.
