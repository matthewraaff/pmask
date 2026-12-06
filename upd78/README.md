# upd78

Reads the internal mask ROM from a NEC `uPD78C1x` / `uPD7811` (`uPD78C10`, `78C11`, `78C12`, `78C14`) on a 25-wire breadboard using a Pico 2 and a `74HCT14`. PIO + DMA serves a 256-byte mirrored ROM on `AD0-AD7` (`A8-A15` unconnected), while a stack-free stub pulls `PC7 -> MODE0` low and writes every internal ROM byte out to the bus for PIO to capture.

- `firmware/` - `reader78.c`, `romserve.pio`, `pins78.h`
- `wiring/` - `WIRING.md`, `wiring.svg`
- `tools/` - `ic3_rom_upload.py` (`ROM256` USB serial uploader)
- `BOM.md` - bill of materials

Keep the three 10k pull-ups on the `74HCT14` inputs (`X1`, `X2`, `/RESET`) to `3V3`, put the `POWER` link in last / pull it out first, and don't enter `BOOTSEL` or flash a UF2 with the chip wired in.

Make sure to check your own chip packaging and do not blindly trust my wiring diagram.
