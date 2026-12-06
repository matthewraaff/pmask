#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "wrcap.pio.h"
#include "pins.h"
#include "stub.h"
#include "dumplogic.h"

static volatile int drive_mode = 0;  // 0: d while /wr high, 1: while /rd low, 2: never
static int clk_khz    = 250;
static int t_pre_ms   = 1000;        // 100ms left 6301 stuck in reset
static int t_a_us     = 65;
static int t_stop_us  = 2;
static int t_rst_us   = 1;
static int t_b_us     = 65;
static int retries    = 20;
static int wait_ms    = 4000;
static bool sample_fall = false;

static PIO pio = pio0; static uint sm = 0; static uint pio_off = 0; static bool pio_loaded = false;
#define RDLOG_N 1024
static uint sm_rd = 1; static uint rd_off = 0;
static volatile uint16_t rdlog[RDLOG_N];
static volatile uint32_t rdlog_n = 0, rd_total = 0;
static bool clk_on = false; static uint pwm_slice;
static volatile bool power_on = false;
static bool reset_asserted = true; static int cur_mode = 0;

// must stay in ram: xip cache miss on usb irq stalls the bus fetch
static uint8_t stub_ram[256];
static void __not_in_flash_func(core1_rom)(void) {
    uint32_t last = 0xFFFFFFFF;
    for (;;) {
        uint32_t g = gpio_get_all();
        int mode = drive_mode;
        bool drive = power_on && ((mode == 0) ? ((g >> PIN_NWR) & 1) : (mode == 1) ? !((g >> PIN_NRD) & 1) : false);
        if (drive) {
            uint32_t v = (uint32_t)stub_ram[(g >> PIN_A0) & 0xFF] << PIN_D0;
            if (v != last) { gpio_put_masked(DMASK, v); last = v; }
            gpio_set_dir_out_masked(DMASK);
        } else if (!power_on) {
            // hold 0v when vcc off so we dont float into esd diodes
            if (last != 0) { gpio_put_masked(DMASK, 0); last = 0; }
            gpio_set_dir_out_masked(DMASK);
        } else {
            gpio_set_dir_in_masked(DMASK);
            last = 0xFFFFFFFF;
        }
    }
}

static void __isr __not_in_flash_func(pio_irq)(void) {
    while (!pio_sm_is_rx_fifo_empty(pio, sm))
        rb_push(pio_sm_get(pio, sm) & 0xFFFF);
    while (!pio_sm_is_rx_fifo_empty(pio, sm_rd)) {
        uint16_t w = pio_sm_get(pio, sm_rd) & 0xFFFF;
        rd_total++;
        if (rdlog_n < RDLOG_N) rdlog[rdlog_n++] = w;
    }
}

static void capture_start(void) {
    static const pio_program_t *loaded_prog = NULL;
    if (pio_loaded) { pio_sm_set_enabled(pio, sm, false); pio_remove_program(pio, loaded_prog, pio_off); }
    const pio_program_t *prog = sample_fall ? &wrcap_fall_program : &wrcap_rise_program;
    loaded_prog = prog;
    pio_off = pio_add_program(pio, prog); pio_loaded = true;
    pio_sm_config c = sample_fall ? wrcap_fall_program_get_default_config(pio_off) : wrcap_rise_program_get_default_config(pio_off);
    sm_config_set_in_pins(&c, PIN_D0);
    sm_config_set_in_shift(&c, false, true, 16);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    pio_sm_init(pio, sm, pio_off, &c);
    static bool rd_loaded = false;
    if (!rd_loaded) {
        rd_off = pio_add_program(pio, &rdcap_program); rd_loaded = true;
        pio_sm_config cr = rdcap_program_get_default_config(rd_off);
        sm_config_set_in_pins(&cr, PIN_D0);
        sm_config_set_in_shift(&cr, false, true, 16);
        sm_config_set_fifo_join(&cr, PIO_FIFO_JOIN_RX);
        pio_sm_init(pio, sm_rd, rd_off, &cr);
        pio_set_irq0_source_enabled(pio, pis_sm1_rx_fifo_not_empty, true);
        pio_sm_clear_fifos(pio, sm_rd);
        pio_sm_set_enabled(pio, sm_rd, true);
    }
    pio_set_irq0_source_enabled(pio, pis_sm0_rx_fifo_not_empty, true);
    irq_set_exclusive_handler(PIO0_IRQ_0, pio_irq);
    irq_set_enabled(PIO0_IRQ_0, true);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_set_enabled(pio, sm, true);
}

static void set_reset(bool asserted) {
    reset_asserted = asserted;
    if (!asserted) { rdlog_n = 0; rd_total = 0; }
    gpio_put(PIN_RESET, asserted);
}
static void set_mode(int m) { cur_mode = m & 3; gpio_put(PIN_MP0, cur_mode & 1); gpio_put(PIN_MP1, (cur_mode >> 1) & 1); }
static void clk_halt(bool gp18);

static void strobe_pulls(bool on) {
    if (on) { gpio_pull_up(PIN_NRD); gpio_pull_up(PIN_NWR); }
    else { gpio_disable_pulls(PIN_NRD); gpio_disable_pulls(PIN_NWR); }
}
// drive bus to 0v when powered off to prevent esd diode back-powering (~2.2v)
static void park_bus(bool park) {
    uint32_t m = AMASK | (1u << PIN_NRD) | (1u << PIN_NWR);
    if (park) { gpio_put_masked(m, 0); gpio_set_dir_out_masked(m); }
    else gpio_set_dir_in_masked(m);
}
static void vcc_raw(bool on) {
    if (on) { gpio_put(PIN_PWR, 0); gpio_set_dir(PIN_PWR, GPIO_OUT); park_bus(false); strobe_pulls(true); power_on = true; }
    else { power_on = false; strobe_pulls(false); gpio_set_dir(PIN_PWR, GPIO_IN); sleep_us(50); park_bus(true); }
}
static void set_power(bool on) {
    if (!on) {
        clk_halt(1);  // inverter makes extal low
        set_reset(true); set_mode(0);
    }
    vcc_raw(on);
}

static void clk_set(int khz) {
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t wrap = sys / (khz * 1000u);
    pwm_set_enabled(pwm_slice, false);
    pwm_set_wrap(pwm_slice, wrap - 1);
    pwm_set_chan_level(pwm_slice, pwm_gpio_to_channel(PIN_EXTAL), wrap / 2);
    pwm_set_counter(pwm_slice, 0);
}
static void clk_start(void) { clk_on = true; gpio_set_function(PIN_EXTAL, GPIO_FUNC_PWM); pwm_set_enabled(pwm_slice, true); }
// latch level before switching to sio so extal doesnt glitch
static void clk_halt(bool gp18) { clk_on = false; pwm_set_enabled(pwm_slice, false); gpio_put(PIN_EXTAL, gp18); gpio_set_function(PIN_EXTAL, GPIO_FUNC_SIO); }
static void clk_stop(void) { clk_halt(0); }

static uint32_t measure_e_hz(void) {
    uint32_t n = 0; bool last = gpio_get(PIN_E);
    absolute_time_t end = make_timeout_time_ms(10);
    while (!time_reached(end)) { bool v = gpio_get(PIN_E); if (v != last) { n++; last = v; } }
    return n * 50;
}

static void capture_reset(void) {
    irq_set_enabled(PIO0_IRQ_0, false); logic_reset(); irq_set_enabled(PIO0_IRQ_0, true);
}

static int start_mode = 0;
static void glitch_method1(void) {
    set_reset(true); set_power(true); set_mode(start_mode);
    clk_set(clk_khz); clk_start();
    sleep_ms(t_pre_ms);
    capture_reset();
    uint32_t irq = save_and_disable_interrupts();
    set_reset(false); set_mode(2);
    busy_wait_us(t_a_us);
    clk_stop();
    busy_wait_us(t_stop_us);
    set_reset(true);
    busy_wait_us(t_rst_us);
    set_reset(false);
    busy_wait_us(t_b_us);
    clk_start();
    restore_interrupts(irq);
}

static void glitch_method2(void) {
    set_mode(0); set_reset(true); set_power(true);
    clk_set(clk_khz); clk_start();
    sleep_ms(1000);
    set_reset(false); set_mode(2);
    clk_stop(); sleep_us(2);
    set_reset(true); sleep_ms(200); set_reset(false);
    clk_start();
    vcc_raw(false); sleep_ms(500); vcc_raw(true); sleep_ms(500);
    capture_reset();
    set_mode(3); sleep_ms(500); set_mode(0); sleep_ms(500); set_mode(1); sleep_ms(1000);
    set_power(true);
}

static bool confirm(const char *what) {
    printf("%s\nType YES and Enter to continue, anything else cancels: ", what);
    char buf[8]; int n = 0;
    absolute_time_t end = make_timeout_time_ms(30000);
    while (!time_reached(end)) {
        int ch = getchar_timeout_us(100000);
        if (ch < 0) continue;
        if (ch == '\r' || ch == '\n') break;
        if (n < (int)sizeof buf - 1) buf[n++] = (char)ch;
        putchar(ch);
    }
    buf[n] = 0;
    bool ok = strcmp(buf, "YES") == 0;
    printf("\n%s\n", ok ? "confirmed" : "cancelled");
    return ok;
}

static void status(void) {
    printf("\npower %s, /RES %s, mode %d, clock %s %d kHz, E measured %lu Hz, drive_mode %d, sample %s\n",
           power_on ? "on" : "off", reset_asserted ? "asserted" : "released", cur_mode, clk_on ? "on" : "off", clk_khz,
           (unsigned long)measure_e_hz(), drive_mode, sample_fall ? "fall" : "rise");
    printf("method 1 start mode %d\n", start_mode);
    printf("timing: pre %d ms, a %d us, stop %d us, rst %d us, b %d us; retries %d, wait %d ms\n", t_pre_ms, t_a_us, t_stop_us, t_rst_us, t_b_us, retries, wait_ms);
    printf("captured writes %lu, markers %lu, passes %lu, matches %lu, ring lost %lu, current pass %d bytes%s\n",
           (unsigned long)writes_seen, (unsigned long)markers_seen, (unsigned long)passes, (unsigned long)matches,
           (unsigned long)rb_lost, cur_n, have_good ? ", ROM VERIFIED" : "");
    uint32_t g = gpio_get_all();
    printf("bus now: A=%02X D=%02X /RD=%d /WR=%d; reads since /RES release %lu (%lu logged, 'L' to print)\n",
           (g >> PIN_A0) & 0xFF, (g >> PIN_D0) & 0xFF, (g >> PIN_NRD) & 1, (g >> PIN_NWR) & 1,
           (unsigned long)rd_total, (unsigned long)rdlog_n);
}

static void print_rdlog(void) {
    uint32_t n = rdlog_n;
    printf("read log: %lu reads since /RES release, first %lu:\n", (unsigned long)rd_total, (unsigned long)n);
    for (uint32_t i = 0; i < n; i++) {
        uint16_t w = rdlog[i];
        printf("%02X:%02X%s", w >> 8, w & 0xFF, ((i & 7) == 7) ? "\n" : "  ");
    }
    if (n & 7) printf("\n");
}

static void banner(void) {
    static const char *art[] = {
        "         `7MMM.     ,MMF'                `7MM      ",
        "           MMMb    dPMM                    MM      ",
        "`7MMpdMAo. M YM   ,M MM   ,6\"Yb.  ,pP\"Ybd  MM  ,MP'",
        "  MM   `Wb M  Mb  M' MM  8)   MM  8I   `\"  MM ;Y   ",
        "  MM    M8 M  YM.P'  MM   ,pm9MM  `YMMMa.  MM;Mm   ",
        "  MM   ,AP M  `YM'   MM  8M   MM  L.   I8  MM `Mb. ",
        "  MMbmmd'.JML. `'  .JMML.`Moo9^Yo.M9mmmP'.JMML. YA.",
        "  MM                                               ",
        ".JMML.                                             ",
    };
    for (int i = 0; i < 9; i++)
        printf("\x1b[38;2;255;%d;0m%s\x1b[0m\n", 165 * (8 - i) / 8, art[i]);
    printf("dump6301 v0.1 https://github.com/matthewraaff/pMask\n"
           "Riddle's HD6301Y0/X0 clock glitch on RP2350\n");
}

static void help(void) {
    banner();
    printf("\n"
           " 1  run method 1 (HD6301Y0), with auto-retry      2  method 2 (X0 fallback; back-powers 6301, asks YES)\n"
           " g  auto: mode-1 chain check, then clock x t_a sweep with a hit map\n"
           " s  status            x  print verified ROM        r  toggle raw write-cycle view\n"
           " L  print read log (first 1024 bus reads after the last /RES release)\n"
           " p  toggle power      R  toggle /RES               m  cycle mode 0-3 (MP1:MP0)\n"
           " k  toggle clock      c  cycle clock 250/500/1000/2000/4000 kHz\n"
           " d  cycle drive_mode  f  toggle /WR sample edge    z  zero capture counters\n"
           " j/J reset pulse width -/+ 1 us                 M  method 1 start mode 0/1\n"
           " a/A  stop-us -/+     b/B  b-us -/+ 5              e/E  a-us -/+ 5    w/W pre-ms -/+ 50\n"
           " t  self-test (socket empty; asks YES)            ?  this help\n");
}

static void selftest(void) {
    printf("self-test: outputs toggled for 5 s, probe EXTAL/RESET/MP1/PWR with the meter or analyser.\n");
    clk_set(250); clk_start();
    for (int i = 0; i < 5; i++) {
        set_reset(i & 1); set_mode(i & 3); vcc_raw(i & 1);
        printf("  step %d: RESET=%d MP1=%d MP0=%d PWR=%s E=%lu Hz\n", i, i & 1, (i >> 1) & 1, i & 1, (i & 1) ? "on" : "off", (unsigned long)measure_e_hz());
        sleep_ms(1000);
    }
    clk_stop(); set_power(false); set_reset(true); set_mode(0);
    printf("self-test done. If a loopback wire joins EXTAL to E, the E figure above should read ~250000.\n");
}

static void run(int method) {
    have_good = false;
    for (int attempt = 0; attempt <= retries; attempt++) {
        printf("method %d attempt %d/%d\n", method, attempt + 1, retries + 1);
        if (method == 1) glitch_method1(); else glitch_method2();
        absolute_time_t end = make_timeout_time_ms(wait_ms);
        uint32_t m0 = markers_seen;
        while (!time_reached(end)) {
            process_captures();
            if (markers_seen != m0 || have_good) break;
            int ch = getchar_timeout_us(0);
            if (ch == 'q' || ch == 'Q') { printf("stopped\n"); return; }
        }
        if (markers_seen != m0 || have_good) {
            printf("stub is running, collecting passes (q to stop)...\n");
            while (true) {
                process_captures();
                int ch = getchar_timeout_us(1000);
                if (ch == 'q' || ch == 'Q') return;
                if (ch == 's') status();
            }
        }
        printf("no data; writes seen %lu\n", (unsigned long)writes_seen);
    }
    printf("gave up after %d attempts. Try 'a'/'A', 'e'/'E', 'b'/'B' to adjust timing, or method 2.\n", retries + 1);
}

// phase a: mode-1 stub check, phase b: sweep clock x t_a
static int wait_marker(int timeout_ms, uint32_t *m0) {
    absolute_time_t end = make_timeout_time_ms(timeout_ms);
    while (!time_reached(end)) {
        process_captures();
        if (markers_seen != *m0) { *m0 = markers_seen; return 1; }
        int ch = getchar_timeout_us(0);
        if (ch == 'q' || ch == 'Q') return -1;
    }
    return 0;
}

static bool pass_is_mirror(const uint8_t *p) {
    for (int i = 0; i < ROM_SIZE; i++) if (p[i] != stub_ram[i & 0xFF]) return false;
    return true;
}

static char try_once(void) {
    set_reset(true); set_power(true); set_mode(start_mode);
    clk_set(clk_khz); clk_start();
    sleep_ms(30);
    capture_reset();
    uint32_t irq = save_and_disable_interrupts();
    set_reset(false); set_mode(2);
    busy_wait_us(t_a_us);
    clk_stop(); busy_wait_us(t_stop_us);
    set_reset(true); busy_wait_us(t_rst_us); set_reset(false);
    busy_wait_us(t_b_us); clk_start();
    restore_interrupts(irq);
    uint32_t m0 = markers_seen;
    int r = wait_marker(700, &m0);
    if (r < 0) return 'q';
    if (r == 0) return '.';
    r = wait_marker(7000, &m0);
    if (r < 0) return 'q';
    if (r == 0) return 'p';
    if (prev_ok && pass_is_mirror(prev)) return '1';
    if (prev_ok) {
        r = wait_marker(8000, &m0);
        if (r < 0) return 'q';
        return have_good ? 'V' : 'x';
    }
    return 'p';
}

static int autodump(void) {
    have_good = false;
    printf("auto: phase A - mode-1 chain check (no glitch)\n");
    capture_reset();
    set_reset(true); set_power(true); sleep_ms(300);
    set_mode(1);
    clk_khz = 250; clk_set(clk_khz); clk_start();
    sleep_ms(t_pre_ms);
    set_reset(false);
    uint32_t m0 = markers_seen;
    if (wait_marker(3000, &m0) <= 0) {
        printf("auto: no marker in mode 1 - bus/power/stub chain broken. Debug here first ('L' shows what it fetched).\n");
        set_power(false); return -1;
    }
    if (wait_marker(7000, &m0) <= 0 || !prev_ok) {
        printf("auto: marker but no complete pass - capture path broken. Debug here first.\n");
        set_power(false); return -1;
    }
    if (!pass_is_mirror(prev)) {
        printf("auto: mode-1 pass != stub mirror - corrupt bus chain. Debug here first.\n");
        set_power(false); return -1;
    }
    printf("auto: chain OK. Phase B - sweep (q aborts)\n");
    static const int sweep_clk[] = {250, 500, 1000};
    for (int k = 0; k < 3 && !have_good; k++) {
        clk_khz = sweep_clk[k];
        printf("%4d kHz: ", clk_khz);
        for (int ta = 15; ta <= 120 && !have_good; ta += 5) {
            t_a_us = ta;
            char c = try_once();
            if (c == 'q') { printf("\nauto: aborted\n"); set_power(false); return -1; }
            putchar(c);
        }
        putchar('\n');
    }
    printf(have_good ? "auto: VERIFIED - hex above is the ROM\n"
                     : "auto: sweep exhausted. Try 'M', 'j'/'J', 'a'/'A', or method 2\n");
    set_power(false);
    return have_good ? 0 : -1;
}

int main(void) {
    stdio_init_all();
    for (int p = PIN_D0; p < PIN_D0 + 8; p++) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_disable_pulls(p); }
    for (int p = PIN_A0; p < PIN_A0 + 8; p++) { gpio_init(p); gpio_set_dir(p, GPIO_IN); gpio_disable_pulls(p); }
    gpio_init(PIN_NRD); gpio_disable_pulls(PIN_NRD);
    gpio_init(PIN_NWR); gpio_disable_pulls(PIN_NWR);
    gpio_init(PIN_E);   gpio_disable_pulls(PIN_E);
    gpio_init(PIN_RESET); gpio_put(PIN_RESET, 1); gpio_set_dir(PIN_RESET, GPIO_OUT);  // /res low
    gpio_init(PIN_MP0); gpio_set_dir(PIN_MP0, GPIO_OUT);
    gpio_init(PIN_MP1); gpio_set_dir(PIN_MP1, GPIO_OUT);
    gpio_init(PIN_PWR); gpio_disable_pulls(PIN_PWR);
    gpio_init(PIN_EXTAL); gpio_put(PIN_EXTAL, 1); gpio_set_dir(PIN_EXTAL, GPIO_OUT);  // extal low
    pwm_slice = pwm_gpio_to_slice_num(PIN_EXTAL);
    set_power(false); set_reset(true); set_mode(0);
    capture_start();
    memcpy(stub_ram, STUB_ROM, sizeof stub_ram);
    multicore_launch_core1(core1_rom);

    while (!stdio_usb_connected()) sleep_ms(50);
    sleep_ms(300);
    help(); status();
    static const int clks[] = {250, 500, 1000, 2000, 4000}; int ci = 0;
    for (;;) {
        process_captures();
        int ch = getchar_timeout_us(2000);
        if (ch < 0) continue;
        switch (ch) {
            case '1': run(1); break;
            case 'g': autodump(); break;
            case '2': if (confirm("Method 2 switches Vcc off with the clock and /RES still driven: 5 V into 6301 while\n"
                                  "it is unpowered, as in Riddle's original. Fallback only, after method 1 has failed.")) run(2);
                      break;
            case 's': status(); break;
            case 'x': if (have_good) print_rom(good); else printf("no verified ROM yet\n"); break;
            case 'L': print_rdlog(); break;
            case 'r': raw_mode = !raw_mode; printf("raw %s\n", raw_mode ? "on" : "off"); break;
            case 'p': set_power(!power_on); printf("power %s\n", power_on ? "on" : "off"); break;
            case 'R': if (!power_on) { printf("power is off: /RES stays asserted\n"); break; }
                      set_reset(!reset_asserted); printf("/RES %s\n", reset_asserted ? "asserted" : "released"); break;
            case 'm': if (!power_on) { printf("power is off: mode stays 0\n"); break; }
                      set_mode(cur_mode + 1); printf("mode %d\n", cur_mode); break;
            case 'k': if (!clk_on && !power_on) { printf("power is off: clock stays stopped\n"); break; }
                      if (clk_on) clk_stop(); else { clk_set(clk_khz); clk_start(); } printf("clock %s\n", clk_on ? "on" : "off"); break;
            case 'c': ci = (ci + 1) % 5; clk_khz = clks[ci]; if (clk_on) { clk_set(clk_khz); clk_start(); } printf("clock %d kHz\n", clk_khz); break;
            case 'd': drive_mode = (drive_mode + 1) % 3; printf("drive_mode %d\n", drive_mode); break;
            case 'f': sample_fall = !sample_fall; capture_start(); printf("sample on /WR %s\n", sample_fall ? "fall" : "rise"); break;
            case 'z': capture_reset(); have_good = false; printf("counters zeroed\n"); break;
            case 'a': if (t_stop_us > 1) t_stop_us--; printf("stop %d us\n", t_stop_us); break;
            case 'A': t_stop_us++; printf("stop %d us\n", t_stop_us); break;
            case 'M': start_mode ^= 1; printf("method 1 starts in mode %d\n", start_mode); break;
            case 'j': if (t_rst_us > 1) t_rst_us--; printf("rst %d us\n", t_rst_us); break;
            case 'J': t_rst_us++; printf("rst %d us\n", t_rst_us); break;
            case 'b': if (t_b_us > 5) t_b_us -= 5; printf("b %d us\n", t_b_us); break;
            case 'B': t_b_us += 5; printf("b %d us\n", t_b_us); break;
            case 'e': if (t_a_us > 5) t_a_us -= 5; printf("a %d us\n", t_a_us); break;
            case 'E': t_a_us += 5; printf("a %d us\n", t_a_us); break;
            case 'w': if (t_pre_ms > 50) t_pre_ms -= 50; printf("pre %d ms\n", t_pre_ms); break;
            case 'W': t_pre_ms += 50; printf("pre %d ms\n", t_pre_ms); break;
            case 't': if (confirm("Self-test toggles Vcc with the clock running. The socket MUST be empty.")) selftest();
                      break;
            case '?': help(); break;
            default: break;
        }
    }
}
