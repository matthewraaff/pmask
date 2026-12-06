<p align="center">
  <img src="pmask.png" alt="pMask" width="520">
</p>

# pMask

RP2350 (Raspberry Pi Pico 2) tools for dumping mask-ROM microcontrollers. Built to pull the `HD63B01Y0` (IC1) and `uPD78C14` (IC3) ROMs from a 1989 Nissan Skyline R32 GT-R ATTESA E-TS / ABS unit ([attesa-firmware](https://github.com/matthewraaff/attesa-firmware)). Might expand with more pico-based firmware dumpers eventually. Read my write-up: [raaff.dev/posts/attesa](https://raaff.dev/posts/attesa).

## hd6301 glitcher

Hitachi `HD6301Y0` / `HD6301X0` clock-glitch dumper (`dumper6301.uf2`) + KiCad 8 carrier PCB, based on [Sean Riddle's method](https://www.seanriddle.com/hd6301y0/hd6301y0.txt). See [hd6301/README.md](hd6301/README.md).

## upd78 reader

NEC `uPD78C1x` / `uPD7811` 25-wire breadboard reader (`reader78.uf2`) + `ROM256` USB uploader, inspired by Devin Acker's [upd7811-reader](https://github.com/devinacker/upd7811-reader). See [upd78/README.md](upd78/README.md).

## Build

```sh
cmake -B build -DPICO_BOARD=pico2
cmake --build build -j
```

Produces `build/dumper6301.uf2` and `build/reader78.uf2`.

[Matthew Raaff](https://raaff.dev), 2026
