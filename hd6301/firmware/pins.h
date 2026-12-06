#pragma once
#define PIN_D0      0     // gp0-7 = d0-7 via 470r
#define PIN_A0      8     // gp8-15 = a0-7
#define PIN_NRD     16
#define PIN_NWR     17
#define PIN_EXTAL   18    // via 74hct14
#define PIN_RESET   19    // active high here, inverted by 74hct14
#define PIN_MP1     20
#define PIN_MP0     21
#define PIN_PWR     22    // bc557 base via 1k, low = on, hi-z = off
#define PIN_E       26    // optional monitor, cut on rev1 pcb
#define DMASK       (0xFFu << PIN_D0)
#define AMASK       (0xFFu << PIN_A0)
