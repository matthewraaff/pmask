#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/structs/sio.h"
#include "hardware/regs/dma.h"
#include "pins78.h"
#include "romserve.pio.h"

#define ROM_N 16384u
#define CAP_N 16384u
#define CAP_RING_N 8192u  // 32kb dma ring (rp2350 max)
#define LA_SAMPLE_N 8192u
_Static_assert((CAP_RING_N & (CAP_RING_N-1u)) == 0u, "capture ring must be power-of-two");
#define TRANSFERS 0x0fffffffu
static inline uint32_t dma_encode_endless_transfer_count(void) { return 0xffffffffu; }
static inline uint32_t dma_encode_transfer_count(uint32_t c) { return c; }
#define dma_channel_set_transfer_count(ch,c,trig) dma_channel_set_trans_count(ch,c,trig)
#define ARRAY_SIZE(x) (sizeof(x)/sizeof((x)[0]))
static uint8_t __attribute__((aligned(256))) rom256[256];
// separate staging buffer so usb never touches live rom256
static uint8_t live_rom256[256];
static uint8_t upload_staging[256];
static bool live_rom_valid=false;
static uint32_t live_rom_crc=0;
static uint32_t custom_goal=16;
static bool capture_expect_sequence=true;
static uint8_t captured[ROM_N];
static uint32_t __attribute__((aligned(32768))) cap_ring[CAP_RING_N];
static uint32_t __attribute__((aligned(256))) trace_ring[64];
static uint8_t full_ale_trace[64];
static uint32_t la_buf[LA_SAMPLE_N];
static PIO p = pio0, wp = pio1, lp = pio2;
static uint sm_addr, sm_data, sm_trace, sm_cap, sm_la;
static int dma_ptr, dma_byte, dma_trace, dma_cap, dma_la;
static uint off_addr, off_data, off_cap, off_la;
static dma_channel_config la_dma_config;
static uint32_t read_delay=3, capture_delay=4, clkdiv=36;
static uint32_t consumed=0, mismatches=0, first_bad=0xffffffffu, first_seen=0;
static uint32_t la_samples_captured=0;
static bool la_active=false, la_sample0_ready=false;
static bool active=false, good=false;
static uint32_t last_crc=0; static bool have_last=false;
typedef struct {
    bool valid, is_dump, is_custom, timeout, aborted, overflow, mode0_low, mode0_started_high;
    uint32_t writes, expected, mismatches, unexpected, trace_cycles, elapsed_ms;
    uint32_t dma_ctrl[4], pio0_debug, pio1_debug;
    uint32_t pio0_flevel, pio1_flevel;
    uint32_t first_trace, last_trace, crc;
    uint32_t first_bad_index, first_bad_address;
    bool test_bytes_ok, candidate;
} diag_snapshot_t;
static diag_snapshot_t last_diag;
static uint32_t max_ring_lag=0;
static uint16_t first_write_records[64];
static uint8_t last_ale_trace[16];
static uint32_t run_begin_ms=0;
static bool detail_report=false;
static bool suite_quiet=false;

static uint32_t crc32(const uint8_t *buf, uint32_t n) {
    uint32_t crc=~0u;
    for(uint32_t i=0;i<n;i++) { crc ^= buf[i]; for(int k=0;k<8;k++) crc=(crc>>1)^(0xedb88320u & (0u-(crc&1u))); }
    return ~crc;
}
static void reset_hold(bool yes) {gpio_put(PIN_RESET,yes);}
static void clock_off(void) {
    pwm_set_enabled(pwm_gpio_to_slice_num(PIN_X1),false);
    gpio_set_function(PIN_X1,GPIO_FUNC_SIO);gpio_put(PIN_X1,1);gpio_set_dir(PIN_X1,GPIO_OUT);
    gpio_set_function(PIN_X2,GPIO_FUNC_SIO);gpio_put(PIN_X2,1);gpio_set_dir(PIN_X2,GPIO_OUT);
}
static void clock_on(void) {
    uint s=pwm_gpio_to_slice_num(PIN_X1);
    pwm_set_enabled(s,false);pwm_set_clkdiv_int_frac(s,1,0);
    pwm_set_wrap(s,clkdiv-1);pwm_set_both_levels(s,clkdiv/2,clkdiv/2);
    pwm_set_output_polarity(s,false,true);
    gpio_set_function(PIN_X1,GPIO_FUNC_PWM);gpio_set_function(PIN_X2,GPIO_FUNC_PWM);
    pwm_set_enabled(s,true);
}
static void quiet_pulls(void) {
    for(int gpio=PIN_AD0;gpio<=PIN_NRD;gpio++) gpio_disable_pulls(gpio);
    gpio_disable_pulls(PIN_NWR);gpio_disable_pulls(PIN_MODE0);gpio_disable_pulls(PIN_MODE1);
}
static void configure_pio(void) {
    off_addr=pio_add_program(p,&romaddr_program);
    off_data=pio_add_program(p,&romdata_program);
    off_cap=pio_add_program(wp,&writecap_program);
    if(!pio_can_add_program(lp,&busla_program))panic("PIO2 instruction memory full");
    off_la=pio_add_program(lp,&busla_program);
    sm_addr=pio_claim_unused_sm(p,true);sm_data=pio_claim_unused_sm(p,true);
    sm_trace=pio_claim_unused_sm(p,true);sm_cap=pio_claim_unused_sm(wp,true);
    sm_la=pio_claim_unused_sm(lp,true);
    pio_sm_config ca=romaddr_program_get_default_config(off_addr);
    sm_config_set_in_pins(&ca,PIN_AD0);
    sm_config_set_in_shift(&ca,false,true,32);
    sm_config_set_jmp_pin(&ca,PIN_ALE);
    // preload before join_rx
    pio_sm_init(p,sm_addr,off_addr,&ca);
    pio_sm_put(p,sm_addr,(uint32_t)(uintptr_t)rom256>>8);
    pio_sm_exec(p,sm_addr,pio_encode_pull(false,true));
    pio_sm_exec(p,sm_addr,pio_encode_mov(pio_y,pio_osr));
    sm_config_set_fifo_join(&ca,PIO_FIFO_JOIN_RX);
    p->sm[sm_addr].shiftctrl=ca.shiftctrl;
    pio_sm_init(p,sm_trace,off_addr,&ca);
    pio_sm_exec(p,sm_trace,pio_encode_set(pio_y,0));
    p->sm[sm_trace].shiftctrl=ca.shiftctrl;

    pio_sm_config cd=romdata_program_get_default_config(off_data);
    sm_config_set_out_pins(&cd,PIN_AD0,8);
    sm_config_set_out_shift(&cd,true,false,32);
    sm_config_set_jmp_pin(&cd,PIN_NRD);
    sm_config_set_in_pins(&cd,PIN_ALE);
    sm_config_set_in_shift(&cd,false,false,32);
    for(uint gp=0;gp<8;gp++)pio_gpio_init(p,gp);
    pio_sm_init(p,sm_data,off_data,&cd);
    pio_sm_set_consecutive_pindirs(p,sm_data,PIN_AD0,8,false);

    pio_sm_config cw=writecap_program_get_default_config(off_cap);
    sm_config_set_in_pins(&cw,PIN_AD0);
    sm_config_set_in_shift(&cw,false,false,32);
    sm_config_set_out_shift(&cw,true,false,32);
    sm_config_set_jmp_pin(&cw,PIN_NWR);
    pio_sm_init(wp,sm_cap,off_cap,&cw);

    pio_sm_config cla=busla_program_get_default_config(off_la);
    sm_config_set_in_pins(&cla,PIN_AD0);
    sm_config_set_in_shift(&cla,false,true,32);
    sm_config_set_clkdiv(&cla,6.0f);
    pio_sm_init(lp,sm_la,off_la,&cla);

    dma_ptr=dma_claim_unused_channel(true);dma_byte=dma_claim_unused_channel(true);
    dma_trace=dma_claim_unused_channel(true);dma_cap=dma_claim_unused_channel(true);
    dma_la=dma_claim_unused_channel(true);
    dma_channel_config bc=dma_channel_get_default_config(dma_byte);
    channel_config_set_transfer_data_size(&bc,DMA_SIZE_8);
    channel_config_set_dreq(&bc,pio_get_dreq(p,sm_data,true));
    dma_channel_configure(dma_byte,&bc,&p->txf[sm_data],rom256,1,false);
    dma_channel_config ac=dma_channel_get_default_config(dma_ptr);
    channel_config_set_transfer_data_size(&ac,DMA_SIZE_32);
    channel_config_set_dreq(&ac,pio_get_dreq(p,sm_addr,false));
    channel_config_set_read_increment(&ac,false);
    dma_channel_configure(dma_ptr,&ac,&dma_hw->ch[dma_byte].al3_read_addr_trig,&p->rxf[sm_addr],dma_encode_endless_transfer_count(),false);
    dma_channel_config tc=dma_channel_get_default_config(dma_trace);
    channel_config_set_transfer_data_size(&tc,DMA_SIZE_32);
    channel_config_set_write_increment(&tc,true);
    channel_config_set_read_increment(&tc,false);
    channel_config_set_ring(&tc,true,8);
    channel_config_set_dreq(&tc,pio_get_dreq(p,sm_trace,false));
    dma_channel_configure(dma_trace,&tc,trace_ring,&p->rxf[sm_trace],TRANSFERS,false);
    dma_channel_config wc=dma_channel_get_default_config(dma_cap);
    channel_config_set_transfer_data_size(&wc,DMA_SIZE_32);
    channel_config_set_write_increment(&wc,true);
    channel_config_set_read_increment(&wc,false);
    channel_config_set_ring(&wc,true,15);
    channel_config_set_dreq(&wc,pio_get_dreq(wp,sm_cap,false));
    dma_channel_configure(dma_cap,&wc,cap_ring,&wp->rxf[sm_cap],TRANSFERS,false);
    la_dma_config=dma_channel_get_default_config(dma_la);
    channel_config_set_transfer_data_size(&la_dma_config,DMA_SIZE_32);
    channel_config_set_write_increment(&la_dma_config,true);
    channel_config_set_read_increment(&la_dma_config,false);
    channel_config_set_dreq(&la_dma_config,pio_get_dreq(lp,sm_la,false));
    dma_channel_configure(dma_la,&la_dma_config,la_buf,&lp->rxf[sm_la],LA_SAMPLE_N,false);
}
static void arm_logic_analyser(void) {
    pio_sm_set_enabled(lp,sm_la,false);
    pio_sm_clear_fifos(lp,sm_la);
    pio_sm_restart(lp,sm_la);
    pio_sm_exec(lp,sm_la,pio_encode_jmp(off_la));
    dma_channel_set_read_addr(dma_la,&lp->rxf[sm_la],false);
    dma_channel_set_write_addr(dma_la,la_buf,false);
    dma_channel_set_transfer_count(dma_la,LA_SAMPLE_N,false);
    channel_config_set_enable(&la_dma_config,true);
    dma_channel_set_config(dma_la,&la_dma_config,false);
    la_samples_captured=0;
    la_sample0_ready=false;
    la_active=true;
    dma_channel_start(dma_la);
    pio_sm_set_enabled(lp,sm_la,true);
    uint32_t wait_start=time_us_32();
    while(dma_hw->ch[dma_la].transfer_count==LA_SAMPLE_N &&
          (uint32_t)(time_us_32()-wait_start)<1000u) tight_loop_contents();
    la_sample0_ready=dma_hw->ch[dma_la].transfer_count<LA_SAMPLE_N;
}
static void stop_logic_analyser(void) {
    if(!la_active)return;
    pio_sm_set_enabled(lp,sm_la,false);
    uint32_t remaining=dma_hw->ch[dma_la].transfer_count;
    if(remaining) {
        dma_channel_config stopped=la_dma_config;
        channel_config_set_enable(&stopped,false);
        dma_channel_set_config(dma_la,&stopped,false);
        dma_channel_abort(dma_la);
        remaining=dma_hw->ch[dma_la].transfer_count;
    }
    if(remaining>LA_SAMPLE_N)remaining=LA_SAMPLE_N;
    la_samples_captured=LA_SAMPLE_N-remaining;
    la_active=false;
}
static void stop_bus(void) {
    reset_hold(true);
    stop_logic_analyser();
    pio_sm_set_enabled(p,sm_data,false);pio_sm_set_enabled(p,sm_addr,false);
    pio_sm_set_enabled(p,sm_trace,false);pio_sm_set_enabled(wp,sm_cap,false);
    dma_channel_abort(dma_ptr);dma_channel_abort(dma_byte);
    dma_channel_abort(dma_trace);dma_channel_abort(dma_cap);
    pio_sm_set_consecutive_pindirs(p,sm_data,PIN_AD0,8,false);
    clock_off();quiet_pulls();gpio_pull_up(PIN_NWR);active=false; // /wr is hi-z in reset
}
static void rd_activity_probe(void) {
    if(active){puts("RD PROBE REFUSED: bus active");return;}
    stop_bus();
    for(uint gp=0;gp<8;gp++) {
        uint pin=PIN_AD0+gp;
        gpio_set_function(pin,GPIO_FUNC_SIO);
        gpio_set_dir(pin,GPIO_IN);
        gpio_disable_pulls(pin);
    }
    gpio_pull_up(PIN_ALE);
    gpio_pull_up(PIN_NRD);
    gpio_pull_up(PIN_NWR);

    reset_hold(true);
    clock_on();
    sleep_ms(10);
    reset_hold(false);
    sleep_ms(2);

    const uint32_t sample_limit=2000000u;
    const uint32_t ale_mask=1u<<PIN_ALE;
    const uint32_t rd_mask=1u<<PIN_NRD;
    const uint32_t wr_mask=1u<<PIN_NWR;
    const uint32_t hist_width=8u;
    uint32_t samples=0,rd_low_samples=0,ale_high_samples=0,wr_low_samples=0;
    uint32_t ale_rises=0,ale_falls=0,rd_falls=0,rd_rises=0,wr_falls=0;
    uint32_t rd_falls_ale_high=0,rd_falls_before_ale=0;
    uint32_t delay_count=0,delay_min=UINT32_MAX,delay_max=0;
    uint64_t delay_sum=0;
    uint32_t delay_hist[16]={0};
    uint32_t pulse_count=0,pulse_min=UINT32_MAX,pulse_max=0;
    uint64_t pulse_sum=0;
    uint32_t rd_low_run=0;
    uint32_t last_ale_fall_sample=0;
    uint32_t previous_pins=0;
    bool have_previous=false,have_ale_fall=false,rd_pulse_active=false;
    bool rd_snapshot_valid=false,ale_snapshot_pending=false,ale_snapshot_valid=false;
    uint8_t rd_snapshot=0,ale_snapshot=0;
    uint32_t rd_snapshot_sample=0,ale_snapshot_sample=0,ale_fall_time=0;

    uint32_t irq_state=save_and_disable_interrupts();
    uint32_t sample_start_us=time_us_32();
    for(uint32_t i=0;i<sample_limit;i++) {
        uint32_t pins=sio_hw->gpio_in;
        bool ale_high=(pins&ale_mask)!=0;
        bool rd_high=(pins&rd_mask)!=0;
        bool wr_high=(pins&wr_mask)!=0;
        samples++;
        if(!rd_high)rd_low_samples++;
        if(ale_high)ale_high_samples++;
        if(!wr_high)wr_low_samples++;
        if(!rd_snapshot_valid&&!rd_high) {
            rd_snapshot=(uint8_t)(pins&0xffu);
            rd_snapshot_sample=i;
            rd_snapshot_valid=true;
        }

        if(have_previous) {
            bool previous_ale_high=(previous_pins&ale_mask)!=0;
            bool previous_rd_high=(previous_pins&rd_mask)!=0;
            bool previous_wr_high=(previous_pins&wr_mask)!=0;
            if(!previous_ale_high&&ale_high) {
                ale_rises++;
            } else if(previous_ale_high&&!ale_high) {
                ale_falls++;
                last_ale_fall_sample=i;
                have_ale_fall=true;
                if(!ale_snapshot_pending&&!ale_snapshot_valid) {
                    ale_fall_time=time_us_32();
                    ale_snapshot_pending=true;
                }
            }
            if(previous_rd_high&&!rd_high) {
                rd_falls++;
                if(ale_high)rd_falls_ale_high++;
                if(have_ale_fall) {
                    uint32_t delay=i-last_ale_fall_sample;
                    if(delay<delay_min)delay_min=delay;
                    if(delay>delay_max)delay_max=delay;
                    delay_sum+=delay;
                    delay_count++;
                    uint32_t bucket=delay/hist_width;
                    if(bucket>15u)bucket=15u;
                    delay_hist[bucket]++;
                } else {
                    rd_falls_before_ale++;
                }
                rd_pulse_active=true;
                rd_low_run=1;
            } else if(!previous_rd_high&&!rd_high&&rd_pulse_active) {
                rd_low_run++;
            } else if(!previous_rd_high&&rd_high) {
                rd_rises++;
                if(rd_pulse_active) {
                    if(rd_low_run<pulse_min)pulse_min=rd_low_run;
                    if(rd_low_run>pulse_max)pulse_max=rd_low_run;
                    pulse_sum+=rd_low_run;
                    pulse_count++;
                    rd_pulse_active=false;
                    rd_low_run=0;
                }
            }
            if(previous_wr_high&&!wr_high)wr_falls++;
        }

        if(ale_snapshot_pending&&(uint32_t)(time_us_32()-ale_fall_time)>=1u) {
            ale_snapshot=(uint8_t)(pins&0xffu);
            ale_snapshot_sample=i;
            ale_snapshot_valid=true;
            ale_snapshot_pending=false;
        }
        previous_pins=pins;
        have_previous=true;
    }
    uint32_t sample_end_us=time_us_32();
    restore_interrupts(irq_state);

    reset_hold(true);
    clock_off();
    for(uint gp=0;gp<8;gp++)pio_gpio_init(p,PIN_AD0+gp);
    stop_bus();

    uint32_t elapsed_us=sample_end_us-sample_start_us;
    uint64_t ns_per_sample_milli=elapsed_us
        ? ((uint64_t)elapsed_us*1000000u+samples/2u)/samples : 0u;
    uint64_t bucket_ns=((uint64_t)hist_width*ns_per_sample_milli+500u)/1000u;
    uint64_t hist_coverage_ns=((uint64_t)16u*hist_width*ns_per_sample_milli+500u)/1000u;
    printf("RD probe calibration: %lu samples in %lu us; %lu.%03lu ns/sample\n",
           (unsigned long)samples,(unsigned long)elapsed_us,
           (unsigned long)(ns_per_sample_milli/1000u),
           (unsigned long)(ns_per_sample_milli%1000u));
    printf("samples: /RD-low=%lu, ALE-high=%lu, /WR-low=%lu\n",
           (unsigned long)rd_low_samples,(unsigned long)ale_high_samples,
           (unsigned long)wr_low_samples);
    printf("edges: ALE rise=%lu fall=%lu; /RD fall=%lu rise=%lu; /WR fall=%lu; /RD falls while ALE high=%lu; before first ALE fall=%lu\n",
           (unsigned long)ale_rises,(unsigned long)ale_falls,
           (unsigned long)rd_falls,(unsigned long)rd_rises,
           (unsigned long)wr_falls,(unsigned long)rd_falls_ale_high,
           (unsigned long)rd_falls_before_ale);
    if(delay_count) {
        uint64_t delay_min_ns=((uint64_t)delay_min*ns_per_sample_milli+500u)/1000u;
        uint64_t delay_max_ns=((uint64_t)delay_max*ns_per_sample_milli+500u)/1000u;
        uint64_t delay_mean_ns=(delay_sum*ns_per_sample_milli+
                                (uint64_t)delay_count*500u)/
                               ((uint64_t)delay_count*1000u);
        uint64_t delay_total_ns=(delay_sum*ns_per_sample_milli+500u)/1000u;
        printf("fall-after-ALE: n=%lu min=%llu ns max=%llu ns mean=%llu ns sum=%llu ns\n",
               (unsigned long)delay_count,(unsigned long long)delay_min_ns,
               (unsigned long long)delay_max_ns,(unsigned long long)delay_mean_ns,
               (unsigned long long)delay_total_ns);
    } else {
        puts("fall-after-ALE: no measurable /RD fall after an ALE fall");
    }
    printf("fall-after-ALE histogram: 16 buckets x %lu samples = ~%llu ns/bucket, ~%llu ns span; last bucket is overflow\n",
           (unsigned long)hist_width,(unsigned long long)bucket_ns,
           (unsigned long long)hist_coverage_ns);
    for(uint32_t bucket=0;bucket<16;bucket++) {
        uint64_t low_ns=((uint64_t)bucket*hist_width*ns_per_sample_milli+500u)/1000u;
        if(bucket<15) {
            uint64_t high_ns=((uint64_t)(bucket+1u)*hist_width*
                              ns_per_sample_milli+500u)/1000u;
            printf("  [%llu,%llu) ns: %lu\n",(unsigned long long)low_ns,
                   (unsigned long long)high_ns,(unsigned long)delay_hist[bucket]);
        } else {
            printf("  >=%llu ns: %lu\n",(unsigned long long)low_ns,
                   (unsigned long)delay_hist[bucket]);
        }
    }
    if(pulse_count) {
        uint64_t pulse_min_ns=((uint64_t)pulse_min*ns_per_sample_milli+500u)/1000u;
        uint64_t pulse_max_ns=((uint64_t)pulse_max*ns_per_sample_milli+500u)/1000u;
        uint64_t pulse_mean_ns=(pulse_sum*ns_per_sample_milli+
                                (uint64_t)pulse_count*500u)/
                               ((uint64_t)pulse_count*1000u);
        printf("/RD low pulse width: n=%lu min=%lu samples (%llu ns) max=%lu samples (%llu ns) mean=%llu ns\n",
               (unsigned long)pulse_count,(unsigned long)pulse_min,
               (unsigned long long)pulse_min_ns,(unsigned long)pulse_max,
               (unsigned long long)pulse_max_ns,(unsigned long long)pulse_mean_ns);
    } else {
        puts("/RD low pulse width: no complete pulses");
    }
    if(rd_pulse_active)printf("/RD low pulse at end of window: %lu samples so far (incomplete)\n",
                              (unsigned long)rd_low_run);
    if(rd_snapshot_valid) {
        printf("AD0-7 at first /RD-low sample %lu: %02X\n",
               (unsigned long)rd_snapshot_sample,rd_snapshot);
    } else {
        puts("AD0-7 at first /RD-low sample: not captured");
    }
    if(ale_snapshot_valid) {
        printf("AD0-7 at sample ~1 us after first ALE fall %lu: %02X\n",
               (unsigned long)ale_snapshot_sample,ale_snapshot);
    } else {
        puts("AD0-7 at sample ~1 us after first ALE fall: not captured");
    }

    uint32_t clkdiv_reg=p->sm[sm_data].clkdiv;
    uint32_t clkdiv_int=(clkdiv_reg>>16)&0xffffu;
    uint32_t clkdiv_frac=(clkdiv_reg>>8)&0xffu;
    uint64_t clkdiv_q8=(uint64_t)(clkdiv_int?clkdiv_int:65536u)*256u+
                       clkdiv_frac;
    uint32_t clkdiv_milli=(uint32_t)((clkdiv_q8*1000u+128u)/256u);
    uint64_t pio_cycles=((uint64_t)read_delay+1u)*8u+3u;
    uint64_t sample_point_den=(uint64_t)clock_get_hz(clk_sys)*256u;
    uint64_t sample_point_ns=(pio_cycles*clkdiv_q8*1000000000u+
                              sample_point_den/2u)/sample_point_den;
    printf("romdata sample point: read_delay=%lu, (read_delay+1)*8 + ~3 = %llu PIO cycles, clkdiv=%lu.%03lu, clk_sys=%lu Hz -> %llu ns\n",
           (unsigned long)read_delay,(unsigned long long)pio_cycles,
           (unsigned long)(clkdiv_milli/1000u),
           (unsigned long)(clkdiv_milli%1000u),
           (unsigned long)clock_get_hz(clk_sys),
           (unsigned long long)sample_point_ns);
    if(!rd_falls) {
        puts("RD NEVER LOW -> /RD wire open or stuck high");
    } else if(delay_count) {
        uint64_t delay_mean_ns=(delay_sum*ns_per_sample_milli+
                                (uint64_t)delay_count*500u)/
                               ((uint64_t)delay_count*1000u);
        uint64_t delay_min_ns=((uint64_t)delay_min*ns_per_sample_milli+500u)/1000u;
        uint64_t delay_max_ns=((uint64_t)delay_max*ns_per_sample_milli+500u)/1000u;
        printf("RD ACTIVE: fall-after-ALE mean %llu ns (min %llu, max %llu); romdata sample point %llu ns\n",
               (unsigned long long)delay_mean_ns,
               (unsigned long long)delay_min_ns,
               (unsigned long long)delay_max_ns,
               (unsigned long long)sample_point_ns);
    } else {
        printf("RD ACTIVE: /RD fell but no fall-after-ALE delay was measurable; romdata sample point %llu ns\n",
               (unsigned long long)sample_point_ns);
    }
}
static void start_bus(void) {
    reset_hold(true);
    for(int gp=0;gp<=PIN_NRD;gp++) gpio_set_pulls(gp,true,false);
    gpio_pull_up(PIN_NWR); // /wr is hi-z in reset
    gpio_set_dir(PIN_MODE0,GPIO_IN);gpio_set_dir(PIN_MODE1,GPIO_IN);
    gpio_set_pulls(PIN_MODE0,true,false);gpio_set_pulls(PIN_MODE1,true,false);
    pio_sm_clear_fifos(p,sm_addr);pio_sm_clear_fifos(p,sm_data);pio_sm_clear_fifos(p,sm_trace);
    pio_sm_restart(p,sm_addr);pio_sm_restart(p,sm_data);pio_sm_restart(p,sm_trace);
    pio_sm_exec(p,sm_addr,pio_encode_jmp(off_addr));
    pio_sm_exec(p,sm_trace,pio_encode_jmp(off_addr));
    pio_sm_exec(p,sm_data,pio_encode_jmp(off_data));
    pio_sm_exec(p,sm_data,pio_encode_set(pio_y,read_delay));
    pio_sm_clear_fifos(wp,sm_cap);pio_sm_restart(wp,sm_cap);
    pio_sm_exec(wp,sm_cap,pio_encode_jmp(off_cap));
    pio_sm_exec(wp,sm_cap,pio_encode_set(pio_y,capture_delay));
    dma_channel_set_read_addr(dma_ptr,&p->rxf[sm_addr],false);
    dma_channel_set_write_addr(dma_ptr,&dma_hw->ch[dma_byte].al3_read_addr_trig,false);
    dma_channel_set_transfer_count(dma_ptr,dma_encode_endless_transfer_count(),false);
    dma_channel_set_read_addr(dma_byte,rom256,false);
    dma_channel_set_write_addr(dma_byte,&p->txf[sm_data],false);
    dma_channel_set_transfer_count(dma_byte,dma_encode_transfer_count(1),false);
    dma_channel_set_read_addr(dma_trace,&p->rxf[sm_trace],false);
    dma_channel_set_write_addr(dma_trace,trace_ring,false);
    dma_channel_set_transfer_count(dma_trace,dma_encode_transfer_count(TRANSFERS),true);
    dma_channel_set_read_addr(dma_cap,&wp->rxf[sm_cap],false);
    dma_channel_set_write_addr(dma_cap,cap_ring,false);
    dma_channel_set_transfer_count(dma_cap,dma_encode_transfer_count(TRANSFERS),true);
    p->fdebug=0xffffffffu;wp->fdebug=0xffffffffu;
    dma_channel_start(dma_ptr);
    pio_sm_set_enabled(p,sm_addr,true);pio_sm_set_enabled(p,sm_trace,true);
    pio_sm_set_enabled(p,sm_data,true);pio_sm_set_enabled(wp,sm_cap,true);
    clock_on();sleep_ms(100);active=true;
    arm_logic_analyser();
    reset_hold(false);
}
// jmp 5454 at 0000, stub at 0x54
static const uint8_t test_program[]={
  0x24,0x00,0xB0,
  0x69,0x55,0x3C,
  0x69,0xAA,0x3C,
  0x69,0x33,0x3C,
  0x69,0xCC,0x3C,
  0x54,0x63,0x54
};
static uint8_t mc_value=0x00;
// stack-free 78c06 dump stub at 5454: pc7->mode0 low, ldax h+ -> stax d+ (0000..3fff -> b000..efff)
#define DUMP_ENTRY 0x5454u
#define DUMP_LOOP_OFF 16u
#define DUMP_DONE_OFF 27u
static const uint8_t dump_program[]={
  0xBA,0x00,
  0x69,0x00,0x4D,0xD4,
  0x69,0x00,0x4D,0xC2,
  0x34,0x00,0x00,
  0x24,0x00,0xB0,
  0x2D,
  0x3C,
  0x0E,
  0x67,0x40,
  0x54,0x00,0x00,
  0x54,0x00,0x00,
  0x54,0x00,0x00
};
_Static_assert(sizeof(dump_program)==30u,"dump stub layout changed");
_Static_assert(0x54u+sizeof(dump_program)<=256u,"dump crosses mirror boundary");
static void prepare_image(bool dump) {
    memset(rom256,0x54,sizeof rom256);
    if (!dump) {memcpy(rom256+0x54,test_program,sizeof test_program);return;}
    uint8_t code[sizeof(dump_program)];memcpy(code,dump_program,sizeof code);
    uint16_t loop=(uint16_t)(DUMP_ENTRY+DUMP_LOOP_OFF);
    uint16_t done=(uint16_t)(DUMP_ENTRY+DUMP_DONE_OFF);
    code[3]=mc_value;
    code[22]=(uint8_t)done; code[23]=(uint8_t)(done>>8);
    code[25]=(uint8_t)loop; code[26]=(uint8_t)(loop>>8);
    code[28]=(uint8_t)done; code[29]=(uint8_t)(done>>8);
    memcpy(rom256+0x54,code,sizeof code);
}
static uint32_t trace_total(void) {return TRANSFERS-(dma_hw->ch[dma_trace].transfer_count&TRANSFERS);}
static uint32_t cap_total(void) {return TRANSFERS-(dma_hw->ch[dma_cap].transfer_count&TRANSFERS);}
static bool capture_drain(void) {
    uint32_t total=cap_total();
    if(total>=consumed && total-consumed>max_ring_lag)max_ring_lag=total-consumed;
    if(total<consumed || total-consumed>CAP_RING_N) {
        printf("CAPTURE OVERFLOW/COUNTER ERROR: total=%lu drained=%lu ring=%u\n",
               (unsigned long)total,(unsigned long)consumed,CAP_RING_N);
        return false;
    }
    while(consumed<total && consumed<ROM_N) {
        uint32_t record=cap_ring[consumed & (CAP_RING_N-1u)];
        if(consumed<64)first_write_records[consumed]=(uint16_t)record;
        uint8_t addr=(record>>8)&0xff, data=record&0xff;
        if(capture_expect_sequence && addr != (uint8_t)consumed) {
            if(first_bad==0xffffffffu) {first_bad=consumed;first_seen=addr;}
            mismatches++;
        }
        captured[consumed]=data;consumed++;
    }
    return true;
}
static void hex_dump(void) {
    for(uint32_t addr=0;addr<ROM_N;addr+=16) {
        unsigned checksum=16+((addr>>8)&255)+(addr&255);
        printf(":10%04lX00",(unsigned long)addr);
        for(int i=0;i<16;i++) {uint8_t v=captured[addr+i];checksum+=v;printf("%02X",v);}
        printf("%02X\n",(0x100-(checksum&255))&255);
    }
    puts(":00000001FF");
}
// dont read pio rx fifos here or we steal bus cycles
static uint32_t dma_errors(uint32_t ctrl) {
    return ctrl & (DMA_CH0_CTRL_TRIG_READ_ERROR_BITS |
                   DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS |
                   DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS);
}
static uint32_t trace_retained_count(uint32_t trace_cycles) {
    return trace_cycles<64u?trace_cycles:64u;
}
static uint32_t trace_oldest_cycle(uint32_t trace_cycles) {
    return trace_cycles>64u?trace_cycles-64u:0u;
}
static void print_ale_trace_full(const diag_snapshot_t *d) {
    uint32_t count=trace_retained_count(d->trace_cycles);
    uint32_t oldest=trace_oldest_cycle(d->trace_cycles);
    printf("ALE low-address trace (oldest retained first; %lu entries, trace-cycle indices):\n",
           (unsigned long)count);
    for(uint32_t start=0;start<count;start+=16u) {
        uint32_t end=start+16u<count?start+16u:count;
        printf("  TRACE[%lu]:",(unsigned long)(oldest+start));
        for(uint32_t i=start;i<end;i++)printf(" %02X",full_ale_trace[i]);
        puts("");
    }
}
static void save_hw_snapshot(bool dump, bool custom, bool timeout, bool abort,
                             bool overflow, bool mode0_low, bool mode0_started_high, uint32_t goal) {
    diag_snapshot_t *d=&last_diag;
    d->valid=true; d->is_dump=dump;d->is_custom=custom;d->timeout=timeout;d->aborted=abort;
    d->overflow=overflow;d->mode0_low=mode0_low;d->mode0_started_high=mode0_started_high;
    d->writes=consumed;d->expected=goal;d->mismatches=mismatches;
    d->first_bad_index=first_bad;d->first_bad_address=first_seen;
    uint32_t total=cap_total();
    d->unexpected=consumed>goal ? consumed-goal : (total>consumed ? total-consumed : 0);
    d->trace_cycles=trace_total();
    d->elapsed_ms=to_ms_since_boot(get_absolute_time())-run_begin_ms;
    d->dma_ctrl[0]=dma_channel_hw_addr(dma_ptr)->ctrl_trig;
    d->dma_ctrl[1]=dma_channel_hw_addr(dma_byte)->ctrl_trig;
    d->dma_ctrl[2]=dma_channel_hw_addr(dma_trace)->ctrl_trig;
    d->dma_ctrl[3]=dma_channel_hw_addr(dma_cap)->ctrl_trig;
    d->pio0_debug=p->fdebug;d->pio1_debug=wp->fdebug;
    d->pio0_flevel=p->flevel;d->pio1_flevel=wp->flevel;
    uint32_t trace_count=trace_retained_count(d->trace_cycles);
    uint32_t trace_oldest=trace_oldest_cycle(d->trace_cycles);
    for(uint32_t i=0;i<trace_count;i++)
        full_ale_trace[i]=(uint8_t)(trace_ring[(trace_oldest+i)&63u]&255u);
    for(unsigned i=0;i<16;i++){
        uint32_t tail_index=trace_count>16u?trace_count-16u+i:i;
        last_ale_trace[i]=tail_index<trace_count?full_ale_trace[tail_index]:0;
    }
    d->first_trace=d->trace_cycles<=64?trace_ring[0]&255u:0xffffffffu;
    d->last_trace=d->trace_cycles?trace_ring[(d->trace_cycles-1u)&63u]&255u:0;
}
static uint64_t la_samples_to_ns(uint32_t samples) {
    uint32_t reg=lp->sm[sm_la].clkdiv;
    uint32_t div_int=(reg>>16)&0xffffu;
    uint32_t div_frac=(reg>>8)&0xffu;
    uint64_t div_q8=(uint64_t)(div_int?div_int:65536u)*256u+div_frac;
    uint64_t denominator=(uint64_t)clock_get_hz(clk_sys)*256u;
    return ((uint64_t)samples*div_q8*1000000000ull+denominator/2u)/denominator;
}
static int64_t la_signed_samples_to_ns(int64_t samples) {
    bool negative=samples<0;
    uint64_t magnitude=(uint64_t)(negative?-samples:samples);
    int64_t ns=(int64_t)la_samples_to_ns((uint32_t)magnitude);
    return negative?-ns:ns;
}
typedef struct {
    bool found, incomplete;
    uint32_t fall, rise, d0, data, width_samples;
} la_strobe_t;
static la_strobe_t la_find_strobe(uint32_t start, uint32_t end, uint32_t mask) {
    la_strobe_t result={0};
    uint32_t low_start=UINT32_MAX;
    for(uint32_t i=start;i<end;i++) {
        if(!(la_buf[i]&mask)){low_start=i;break;}
    }
    if(low_start==UINT32_MAX)return result;
    while(low_start>0 && !(la_buf[low_start-1u]&mask))low_start--;
    result.found=true;result.fall=low_start;result.d0=la_buf[low_start]&0xffu;
    uint32_t limit=end<la_samples_captured?end+1u:end;
    for(uint32_t i=low_start+1u;i<limit;i++) {
        if(la_buf[i]&mask) {
            result.rise=i;result.data=la_buf[i-1u]&0xffu;
            result.width_samples=i-low_start;return result;
        }
    }
    result.incomplete=true;
    result.data=la_buf[end-1u]&0xffu;
    result.width_samples=end-low_start;
    return result;
}
static void bus_cycle_decode(void) {
    if(active){puts("B REFUSED: bus active");return;}
    uint32_t count=la_samples_captured;
    uint32_t ale_mask=1u<<PIN_ALE;
    uint32_t rd_mask=1u<<PIN_NRD;
    uint32_t wr_mask=1u<<PIN_NWR;
    uint32_t reset_mask=1u<<PIN_RESET;
    uint32_t cycles=0,reset_release=UINT32_MAX;
    for(uint32_t i=1;i<count;i++) {
        uint32_t previous=la_buf[i-1u],current=la_buf[i];
        if(reset_release==UINT32_MAX &&
           (previous&reset_mask) && !(current&reset_mask))reset_release=i;
        if((previous&ale_mask) && !(current&ale_mask))cycles++;
    }
    bool sample0_in_reset=count && (la_buf[0]&reset_mask);
    printf("B: sample_ns=%llu samples=%lu cycles=%lu sample0_in_reset=%s GP26_reset_release_sample=",
           (unsigned long long)la_samples_to_ns(1),(unsigned long)count,
           (unsigned long)cycles,(la_sample0_ready && sample0_in_reset)?"yes":"no");
    if(reset_release==UINT32_MAX)puts("none");
    else printf("%lu\n",(unsigned long)reset_release);
    if(!count)return;
    uint32_t printed=0,cycle_index=0;
    for(uint32_t start=1;start<count && printed<128u;start++) {
        if(!((la_buf[start-1u]&ale_mask) && !(la_buf[start]&ale_mask)))continue;
        cycle_index++;
        uint32_t end=count;
        for(uint32_t i=start+1u;i<count;i++) {
            if(!(la_buf[i-1u]&ale_mask) && (la_buf[i]&ale_mask)){end=i;break;}
        }
        la_strobe_t rd=la_find_strobe(start,end,rd_mask);
        la_strobe_t wr=la_find_strobe(start,end,wr_mask);
        const la_strobe_t *st=NULL;
        const char *kind="-";
        if(rd.found && wr.found) {
            kind="RW";st=rd.fall<=wr.fall?&rd:&wr;
        } else if(rd.found) {
            kind="R";st=&rd;
        } else if(wr.found) {
            kind="W";st=&wr;
        }
        uint64_t timestamp=la_samples_to_ns(start);
        unsigned address=(unsigned)(la_buf[start-1u]&0xffu);
        unsigned mode0=(unsigned)((la_buf[start]>>PIN_MODE0)&1u);
        if(!st) {
            printf("C%03lu t=%lluns A=%02X %s dly=-- w=-- D=-- D0=-- M0=%u\n",
                   (unsigned long)cycle_index,(unsigned long long)timestamp,address,
                   kind,mode0);
        } else if(st->incomplete) {
            printf("C%03lu t=%lluns A=%02X %s dly=%lld w>=%llu D=%02X D0=%02X M0=%u INCOMPLETE\n",
                   (unsigned long)cycle_index,(unsigned long long)timestamp,address,
                   kind,(long long)la_signed_samples_to_ns((int64_t)st->fall-(int64_t)start),
                   (unsigned long long)la_samples_to_ns(st->width_samples),st->data,st->d0,mode0);
        } else {
            printf("C%03lu t=%lluns A=%02X %s dly=%lld w=%llu D=%02X D0=%02X M0=%u\n",
                   (unsigned long)cycle_index,(unsigned long long)timestamp,address,
                   kind,(long long)la_signed_samples_to_ns((int64_t)st->fall-(int64_t)start),
                   (unsigned long long)la_samples_to_ns(st->width_samples),st->data,st->d0,mode0);
        }
        printed++;
    }
    if(cycles>printed)printf("B: cycle output capped at 128 lines (%lu cycles found)\n",(unsigned long)cycles);
}
static void bus_raw_transitions(void) {
    if(active){puts("Z REFUSED: bus active");return;}
    const uint32_t mask=~((1u<<PIN_X1)|(1u<<PIN_X2));
    uint32_t count=la_samples_captured,lines=0;
    printf("Z: samples=%lu mask=%08lX (GP18/GP19 excluded), max transitions=1500\n",
           (unsigned long)count,(unsigned long)mask);
    if(!count){puts("Z: no samples captured");return;}
    uint32_t previous=la_buf[0]&mask;
    for(uint32_t i=1;i<count;i++) {
        uint32_t current=la_buf[i]&mask;
        if(current!=previous) {
            if(lines==1500u)return;
            printf("%lu %08lX\n",(unsigned long)i,(unsigned long)la_buf[i]);
            lines++;
        }
        previous=current;
    }
    if(!lines)puts("Z: no transitions");
}
static void explain_last(void) {
    const diag_snapshot_t *d=&last_diag;
    if(!d->valid){puts("DIAG: no active CPU test has been run in this boot");return;}
    puts("========== IC3 FORENSICS (last live run) ==========");
    printf("kind=%s result=%s  writes=%lu/%lu  elapsed=%lums  crc32=%08lX\n",
           d->is_dump?"16KiB dump":(d->is_custom?"custom uploaded ROM":"4-byte signature"),d->candidate?"CANDIDATE/PASS":"NOT VERIFIED",
           (unsigned long)d->writes,(unsigned long)d->expected,
           (unsigned long)d->elapsed_ms,(unsigned long)d->crc);
    printf("low-address mismatches=%lu first-bad-index=%lu saw=%02lX  unconsumed-extra=%lu peak-lag=%lu/%u\n",
           (unsigned long)d->mismatches,(unsigned long)d->first_bad_index,
           (unsigned long)d->first_bad_address,(unsigned long)d->unexpected,
           (unsigned long)max_ring_lag,CAP_RING_N);
    printf("ALE trace: cycles=%lu first-low=%s last-low=%02lX; MODE0 high before run=%u low later=%s; timeout=%u abort=%u overflow=%u\n",
           (unsigned long)d->trace_cycles,d->trace_cycles<=64?"all retained":"oldest entries overwritten (64-cycle ring)",(unsigned long)d->last_trace,
           d->mode0_started_high,d->mode0_low?"observed":"NOT observed",d->timeout,d->aborted,d->overflow);
    printf("PIO sticky debug PIO0=%08lX PIO1=%08lX; FIFO levels PIO0=%08lX PIO1=%08lX\n",
           (unsigned long)d->pio0_debug,(unsigned long)d->pio1_debug,
           (unsigned long)d->pio0_flevel,(unsigned long)d->pio1_flevel);
    const char *names[]={"addr->byte","ROM byte TX","ALE trace","/WR capture"};
    bool any_dma_err=false;
    for(int i=0;i<4;i++){
        uint32_t err=dma_errors(d->dma_ctrl[i]);any_dma_err |= err!=0;
        printf("DMA %-12s CTRL=%08lX AHB/READ/WRITE errors=%08lX\n",
               names[i],(unsigned long)d->dma_ctrl[i],(unsigned long)err);
    }
    uint32_t write_count=d->writes<64u?d->writes:64u;
    printf("captured writes (low-address:data; first %lu of %lu, capped at 64):\n",
           (unsigned long)write_count,(unsigned long)d->writes);
    for(uint32_t i=0;i<write_count;i++) {
        if((i&15u)==0)printf("  WRITE[%02lu]:",(unsigned long)i);
        printf(" %02X:%02X",first_write_records[i]>>8,first_write_records[i]&255);
        if((i&15u)==15u || i+1u==write_count)puts("");
    }
    print_ale_trace_full(d);
    printf("ALE low address trace (last <=16):");
    for(unsigned i=0;i<d->trace_cycles && i<16;i++)printf(" %02X",last_ale_trace[i]);
    puts("");
    puts("--- DIAGNOSIS ---");
    if(d->overflow)puts("FAIL: capture ring overrun; data lost. Lower NEC clock or reduce stalls.");
    if(any_dma_err)puts("FAIL: DMA bus error. Inspect DMA config before trusting ANY data.");
    if(d->is_custom)puts("CUSTOM PROGRAM: no expected output signature; these are observations, NOT a pass or proof of safe timing.");
    if(d->trace_cycles==0)puts("NO ALE TRACE: NEC may not have started / ALE wire or clock/reset/power faulty; trace DMA may also have failed.");
    else if(d->writes==0)puts("ALE present, ZERO writes: program execution/read timing or /WR capture timing/wiring. Does NOT prove which.");
    if(d->mismatches)puts("FAIL: write low-address order wrong; possible missed/duplicate writes, restart, mislatched ALE, timing error.");
    if(d->unexpected)puts("FAIL/INVESTIGATE: extra writes captured after target count; inspect for wrap/restarts.");
    if(d->timeout && !d->is_custom)puts("TIMEOUT: expected output not completed; inspect cycle counts and delay settings.");
    if(d->timeout && d->is_custom)puts("CUSTOM: capture window expired; a test program may simply have finished writing.");
    if(d->is_dump && !d->mode0_started_high)puts("FAIL: MODE0 was already LOW before running; mode transition not demonstrated.");
    if(d->is_dump && !d->mode0_low)puts("MODE SWITCH NOT OBSERVED: inspect MODE0/PC7/MC setting; cannot call this internal ROM.");
    if(!d->is_dump && !d->is_custom && d->writes==4 && !d->test_bytes_ok)puts("WRONG TEST BYTES: Pico ROM serving, CPU instruction decode, AD bus or write sampling.");
    if(d->candidate)puts("CAPTURE CONDITIONS PASSED. This does NOT certify ROM origin or electrically safe bus turnaround.");
    puts("Important: PIO FIFO debug flags are sticky and may include transient stalls. No Pico firmware can measure bus contention currents.");
}
static bool offline_selftest(void) {
    bool crc_ok=crc32((const uint8_t*)"123456789",9)==0xcbf43926u;
    bool pointer_ok=(((uintptr_t)rom256 & 255u)==0u);
    bool ring_ok=(((uintptr_t)cap_ring & 32767u)==0u);
    bool trace_ok=(((uintptr_t)trace_ring & 255u)==0u);
    bool stub_ok=(sizeof(dump_program)==30u && DUMP_LOOP_OFF==16u && DUMP_DONE_OFF==27u);
    bool map_ok=true;
    for(unsigned i=0;i<256;i++)if(((0x5400u+i)&255u)!=i){map_ok=false;break;}
    printf("SELFTEST crc32=%s SRAM-256-align=%s DMA-ring-32K-align=%s trace-align=%s stub-map=%s\n",
           crc_ok?"PASS":"FAIL",pointer_ok?"PASS":"FAIL",ring_ok?"PASS":"FAIL",
           trace_ok?"PASS":"FAIL",stub_ok&&map_ok?"PASS":"FAIL");
    puts("SELFTEST exercises Pico RAM and software invariants ONLY. It does not test NEC, cables, or GPIO output contention.");
    return crc_ok&&pointer_ok&&ring_ok&&trace_ok&&stub_ok&&map_ok;
}
static void passive_preflight(void) {
    if(active){puts("DIAG: passive preflight refused while bus active");return;}
    stop_bus();
    const uint gp[]={PIN_ALE,PIN_NRD,PIN_NWR,PIN_MODE0,PIN_MODE1};
    const char *names[]={"ALE","/RD","/WR","MODE0","MODE1"};
    puts("========== PASSIVE PREFLIGHT (NO CPU CLOCK) ==========");
    for(unsigned i=0;i<ARRAY_SIZE(gp);i++){
        unsigned high=0,low=0;
        for(unsigned k=0;k<64;k++) {if(gpio_get(gp[i]))high++;else low++;sleep_us(100);}
        printf("%-5s GP%u high=%u low=%u %s\n",names[i],gp[i],high,low,
               high&&low?"UNSTABLE":"stable sample");
    }
    uint32_t ad=0;for(unsigned b=0;b<8;b++)if(gpio_get(PIN_AD0+b))ad|=1u<<b;
    printf("AD7..0 instantaneous input sample=%02lX (not a continuity test)\n",(unsigned long)ad);
    puts("LIMIT: floating pins and pulled-up disconnected /WR can look healthy. Cannot sense chip supply or current with this hardware.");
    puts("LIMIT: no clock pulses generated. Active diagnostic T still requires separately verified electrical safety.");
}
static void wiring_reference(void){
    puts("IC3 CHIP-LEG REFERENCE - NOT physical breadboard hole positions");
    puts("AD0..AD7 NEC legs 55..62 => Pico GP0..GP7");
    puts("ALE leg46 => GP15; /RD leg44 => GP16; /WR leg45 => GP22");
    puts("X1 leg31 <= 74HCT14 <= GP18; X2 leg30 <= 74HCT14 <= GP19");
    puts("/RESET leg28 <= 74HCT14 <= GP26");
    puts("MODE1 leg27 => GP20; MODE0 leg29 & PC7 leg24 => GP21");
    puts("No NEC A8..A14, TxD or PC6 wires required in this image.");
    puts("HCT14 physical columns 25..19, notch left. Pico straddles c/h gap cols61..42.");
}
static void diagnostics_menu(void){
    puts("========== IC3 DIAGNOSTIC CONSOLE ==========");
    puts("D = run offline self-test + passive no-clock pin sampling");
    puts("v = offline self-test only; p = passive pin sampling only");
    puts("T = instrumented four-byte *ACTIVE* test (requires safe, powered hardware)");
    puts("t = ordinary 4-byte test; g = 16KiB dump; L = explain last run");
    puts("s = live GPIO status; W = chip-leg pin reference; h = help; q = abort active run");
    puts("u = safe live ROM upload; i = ROM info; b = clear staged ROM; n = custom capture limit; x = RUN custom image (ACTIVE)");
    puts("A = ALL passive: selftest, RAM 16KiB ring, 65536-address mirror, GPIO samples");
    puts("F = last-run flight recorder; J = last-run machine-readable JSON");
    puts("R = 100-run ACTIVE stress (requires typing YES; only after scope check)");
    puts("This console CANNOT certify /RD contention-free output or measure brownouts.");
}
// usb cdc loader: u -> READY ROM256 -> ROM256 <512 hex> <8 crc32>\n
#define UPLOAD_MAX_LINE 544u
#define UPLOAD_TIMEOUT_MS 10000u
static int hex_nibble(char c) {
    if(c>='0'&&c<='9')return c-'0';
    if(c>='A'&&c<='F')return c-'A'+10;
    return -1;
}
static bool parse_upload_line(const char *line, size_t len, uint8_t *out, uint32_t *expected_crc) {
    if(len!=528u || memcmp(line,"ROM256 ",7)!=0 || line[519]!=' ')return false;
    for(size_t i=0;i<256;i++) {
        int hi=hex_nibble(line[7+i*2]);
        int lo=hex_nibble(line[8+i*2]);
        if(hi<0 || lo<0)return false;
        out[i]=(uint8_t)((hi<<4)|lo);
    }
    uint32_t c=0;
    for(size_t i=520;i<528;i++) {
        int n=hex_nibble(line[i]);
        if(n<0)return false;
        c=(c<<4)|(uint32_t)n;
    }
    *expected_crc=c;
    return true;
}
static void live_rom_info(void) {
    printf("LIVE ROM: %s",live_rom_valid?"STAGED":"NONE");
    if(live_rom_valid) {
        printf(" size=256 crc32=%08lX reset-vector=%s\n",(unsigned long)live_rom_crc,
               live_rom256[0]==0x54 && live_rom256[1]==0x54 && live_rom256[2]==0x54
               ? "JMP 5454" : "CUSTOM (check reset vector!)");
        printf("FIRST16:");for(unsigned i=0;i<16;i++)printf(" %02X",live_rom256[i]);puts("");
    } else puts(" (built-in t/g programs still available)");
    printf("custom capture limit=%lu (cycle with 'n': 4/16/256/16384); 'x' executes staged image\n",
           (unsigned long)custom_goal);
}
static void discard_live_rom(void) {
    if(active){puts("LIVE ERROR: bus active; cannot discard image");return;}
    stop_bus();
    live_rom_valid=false;
    live_rom_crc=0;
    prepare_image(false);
    puts("LIVE CLEARED: built-in four-byte image restored; NEC held in reset, clock stopped");
}
static void upload_live_rom(void) {
    if(active){puts("UPLOAD ERROR ACTIVE: bus is running");return;}
    // park bus and hold reset before reading upload
    stop_bus();
    static char line[UPLOAD_MAX_LINE];
    size_t n=0;bool too_long=false;bool complete=false;
    puts("READY ROM256 ASCII512 CRC32 - reset asserted; send ROM256 <512HEX> <8CRC> newline");
    stdio_flush();
    absolute_time_t deadline=make_timeout_time_ms(UPLOAD_TIMEOUT_MS);
    while(!time_reached(deadline)) {
        int c=getchar_timeout_us(10000);
        if(c==PICO_ERROR_TIMEOUT)continue;
        if(c=='\n'){complete=true;break;}
        if(c=='\r')continue;
        if(n<UPLOAD_MAX_LINE-1)line[n++]=(char)c;
        else too_long=true;
    }
    if(!complete){puts("UPLOAD ERROR TIMEOUT: no complete newline-terminated packet; prior ROM preserved");return;}
    if(too_long){puts("UPLOAD ERROR LENGTH: packet too long; prior ROM preserved");return;}
    line[n]='\0';
    uint32_t received_crc=0;
    if(!parse_upload_line(line,n,upload_staging,&received_crc)){
        puts("UPLOAD ERROR FORMAT: exactly ROM256, 512 uppercase hex characters and 8 CRC hex characters required");
        return;
    }
    uint32_t measured=crc32(upload_staging,256);
    if(measured!=received_crc){
        printf("UPLOAD ERROR CRC: received=%08lX calculated=%08lX; prior ROM preserved\n",
               (unsigned long)received_crc,(unsigned long)measured);
        return;
    }
    memcpy(live_rom256,upload_staging,256);
    live_rom_crc=measured;
    live_rom_valid=true;
    printf("UPLOAD OK size=256 crc32=%08lX; IC3 stays in reset. 'i' for info, 'x' for active run.\n",
           (unsigned long)live_rom_crc);
}
static void custom_capture_limit_next(void) {
    if(active){puts("ERROR bus active");return;}
    custom_goal=custom_goal==4?16:custom_goal==16?256:custom_goal==256?16384:4;
    printf("CUSTOM CAPTURE LIMIT %lu; arbitrary programs may generate fewer writes\n",
           (unsigned long)custom_goal);
}

static void run(bool dump, bool custom) {
    if(active) {puts("ERROR bus active");return;}
    if(custom && !live_rom_valid){puts("CUSTOM ERROR: no uploaded ROM. Use host tool or command u first.");return;}
    if(!gpio_get(PIN_NWR)){puts("ERROR /WR is low under reset; check leg45 /WR and shorts");return;}
    memset(captured,0xff,sizeof captured);memset(cap_ring,0,sizeof cap_ring);memset(trace_ring,0,sizeof trace_ring);memset(first_write_records,0,sizeof first_write_records);
    memset(&last_diag,0,sizeof(last_diag));max_ring_lag=0;run_begin_ms=to_ms_since_boot(get_absolute_time());
    consumed=mismatches=0;first_bad=0xffffffffu;first_seen=0;
    if(custom)memcpy(rom256,live_rom256,256);
    else prepare_image(dump);
    capture_expect_sequence=!custom;
    bool mode0_started_high=gpio_get(PIN_MODE0)!=0;
    if(!suite_quiet)printf("%s: reset & PIO arm, clock /%lu. /RD-based OE NOT oscilloscope-validated\n",
           dump?"DUMP":(custom?"CUSTOM":"TEST"),(unsigned long)clkdiv);
    start_bus();
    uint32_t goal=dump?ROM_N:(custom?custom_goal:4u);
    absolute_time_t deadline=make_timeout_time_ms(dump?6000:1500);
    bool ok=true; bool aborted=false; bool mode0_low_seen=false;
    while(consumed<goal && !time_reached(deadline)) {
        if(dump && !gpio_get(PIN_MODE0)) mode0_low_seen=true;
        if(!capture_drain()){ok=false;break;}
        if(getchar_timeout_us(0)=='q'){aborted=true;break;}
    }
    if(ok && !aborted && consumed>=goal) {
        absolute_time_t quiet_end=make_timeout_time_ms(1);
        while(!time_reached(quiet_end)) {
            if(!capture_drain()){ok=false;break;}
            if(consumed>goal || cap_total()>goal)break;
        }
    }
    if(dump && !gpio_get(PIN_MODE0)) mode0_low_seen=true;
    // hold reset and release bus before usb print
    reset_hold(true);
    pio_sm_set_enabled(wp,sm_cap,false);
    if(ok && !capture_drain())ok=false;
    save_hw_snapshot(dump,custom,consumed<goal&&!aborted,aborted,!ok,mode0_low_seen,mode0_started_high,goal);
    stop_bus();
    uint32_t crc=crc32(captured,custom?consumed:goal);
    last_diag.crc=crc;
    if(!suite_quiet)printf("--- %s: %lu/%lu writes, low-address mismatches %lu, timeout=%d abort=%d\n",
          dump?"DUMP":(custom?"CUSTOM":"TEST"),(unsigned long)consumed,(unsigned long)goal,(unsigned long)mismatches,
          consumed<goal&&!aborted,aborted);
    if(!suite_quiet && mismatches)printf("--- first mismatch index %lu, saw low address %02lX expected %02lX\n",
                      (unsigned long)first_bad,(unsigned long)first_seen,(unsigned long)(first_bad&255u));
    if(!suite_quiet){printf("--- first bytes: ");for(uint32_t i=0;i<consumed && i<32;i++) printf("%02X ",captured[i]);puts("");}
    if(!dump && !custom && consumed==4 && !mismatches) {
        last_diag.test_bytes_ok=memcmp(captured,"\x55\xAA\x33\xCC",4)==0;
        if(!suite_quiet)printf("--- TEST BYTE PATTERN = %s (full capture integrity shown separately)\n",last_diag.test_bytes_ok?"PASS":"FAIL");
    }
    uint32_t mirror_matches=0;
    if(dump && consumed==ROM_N) {
        for(uint32_t i=0;i<ROM_N;i++)
            if(captured[i]==rom256[i&255u]) mirror_matches++;
        printf("--- MODE0 low seen while CPU ran: %s; bytes equal served 256B mirror: %lu/%u\n",
               mode0_low_seen?"YES":"NO",(unsigned long)mirror_matches,ROM_N);
        if(!mode0_low_seen) puts("--- INVALID: no evidence the CPU switched to internal-ROM mode");
        if(mirror_matches==ROM_N) puts("--- INVALID: output is exactly the mirrored external ROM image");
    }
    bool dma_clean=true;
    for(unsigned i=0;i<4;i++)if(dma_errors(last_diag.dma_ctrl[i]))dma_clean=false;
    if(dump && ok && !aborted && dma_clean && consumed==ROM_N && !mismatches &&
       !last_diag.unexpected && mode0_started_high && mode0_low_seen && mirror_matches!=ROM_N) {
        printf("--- COMPLETE CANDIDATE ROM CRC32 %08lX  %s\n",(unsigned long)crc,
               have_last?(last_crc==crc?"MATCH prior run":"MISMATCH prior run"):"first run");
        last_crc=crc;have_last=true;
        good=true;
    } else good=false;
    last_diag.candidate = dump ? good : custom ? false : (dma_clean && !last_diag.unexpected && !mismatches &&
                          consumed==4 && last_diag.test_bytes_ok && ok && !aborted);
    if(!suite_quiet && (detail_report || dump || custom || !last_diag.candidate)) {
        explain_last();
        if(!dump && !custom)bus_cycle_decode();
    }
    if(custom){
        printf("CUSTOM RAW WRITE BYTES (first %lu of %lu):",
               (unsigned long)(consumed<256?consumed:256),(unsigned long)consumed);
        for(uint32_t i=0;i<consumed && i<256;i++){
            if((i&15u)==0)puts("");
            printf("%02X ",captured[i]);
        }
        puts("\n--- END CUSTOM RUN ---");
        if(consumed>256 && !suite_quiet) {
            puts("--- BEGIN CUSTOM HEX");
            for(uint32_t i=0;i<consumed;i++) {
                if((i&15u)==0) {
                    if(i)puts("");
                    printf("%04lX:",(unsigned long)i);
                }
                printf(" %02X",captured[i]);
            }
            puts("\n--- END CUSTOM HEX");
        }
        if(!suite_quiet)printf("--- CUSTOM CRC32 %08lX over %lu bytes\n",
                               (unsigned long)crc,(unsigned long)consumed);
        puts("CUSTOM RUN IS NOT A ROM DUMP OR ELECTRICAL SAFETY TEST.");
    }
    if(dump && good && !suite_quiet) {puts("--- BEGIN INTEL HEX");hex_dump();puts("--- END INTEL HEX");}
    detail_report=false;
}
static bool address_dma_ram_model(void) {
    if(active) {puts("SUITE: refused RAM model while bus active");return false;}
    uint8_t preserved[256];memcpy(preserved,rom256,256);
    for(unsigned i=0;i<256;i++)rom256[i]=(uint8_t)((i*53u)^(i>>2)^0xf3u);
    bool ok=true;
    for(unsigned hi=0;hi<256 && ok;hi++)for(unsigned lo=0;lo<256;lo++) {
        uintptr_t simulated_dma_ptr=((uintptr_t)rom256 & ~(uintptr_t)255u) | lo;
        if(simulated_dma_ptr != (uintptr_t)&rom256[lo] ||
           rom256[simulated_dma_ptr & 255u] != rom256[((hi<<8)|lo)&255u]) {ok=false;break;}
    }
    memcpy(rom256,preserved,256);
    printf("SUITE 65536-address pointer RAM MODEL: %s (no PIO or live DMA exercised)\n",ok?"PASS":"FAIL");
    return ok;
}
static bool capture_ring_ram_model(void) {
    if(active) {puts("SUITE: refused RAM model while bus active");return false;}
    uint32_t produced=0,drained=0;bool ok=true;uint32_t peak=0;
    for(uint32_t i=0;i<ROM_N && ok;i++) {
        uint32_t rec=((i & 255u)<<8) | ((i*37u ^ (i>>4) ^ 0xa5u) & 255u);
        cap_ring[produced & (CAP_RING_N-1u)] = rec;produced++;
        if(produced % 97u == 0u || produced==ROM_N) {
            uint32_t lag=produced-drained;
            if(lag>peak)peak=lag;
            if(lag>CAP_RING_N){ok=false;break;}
            while(drained<produced) {
                uint32_t seen=cap_ring[drained & (CAP_RING_N-1u)];
                uint32_t expected=((drained & 255u)<<8) | ((drained*37u ^ (drained>>4) ^ 0xa5u) & 255u);
                if(seen!=expected){ok=false;break;}
                drained++;
            }
        }
    }
    printf("SUITE 16KiB wraparound SRAM MODEL: %s read=%lu peak-lag=%lu (physical DMA NOT exercised)\n",
           ok && drained==ROM_N?"PASS":"FAIL",(unsigned long)drained,(unsigned long)peak);
    return ok&&drained==ROM_N;
}
static void suite_passive(void) {
    if(active){puts("SUITE PASSIVE: refused while live bus active");return;}
    puts("========== IC3 DIAGNOSTICS SUITE: PASSIVE / NO NEC CLOCK ==========");
    stop_bus();
    bool core=offline_selftest();
    bool addr=address_dma_ram_model();
    bool ring=capture_ring_ram_model();
    passive_preflight();
    printf("SUITE PASSIVE SUMMARY: %s; GPIO pins sampled ONLY; timing safety BLOCKED until physical validation.\n",
           core&&addr&&ring?"SOFTWARE PASS":"SOFTWARE FAIL");
    puts("RUN THE HOST PIO TIMING SWEEP BEFORE ANY ACTIVE TEST. A GREEN RAM TEST DOES NOT CERTIFY NO BUS CONTENTION.");
}
static void suite_flight_recorder(void) {
    if(!last_diag.valid){puts("FLIGHT RECORDER: no live run in this boot");return;}
    const diag_snapshot_t *d=&last_diag;
    puts("========== IC3 FLIGHT RECORDER (observed, not fabricated timestamps) ==========");
    puts("NOTE: no cycle-accurate /RD-OUTPUT-ENABLE edge recording exists in this 25-wire firmware.");
    uint32_t write_count=d->writes<64u?d->writes:64u;
    printf("Captured low-address/data pairs (first %lu of %lu, capped at 64; no individual timestamps):\n",
           (unsigned long)write_count,(unsigned long)d->writes);
    for(uint32_t i=0;i<write_count;i++)
        printf("  WRITE seq=%02u addr_lo=%02X data=%02X\n",i,first_write_records[i]>>8,first_write_records[i]&255u);
    print_ale_trace_full(d);
    puts("ALE low-byte trace entries (last <=16; 64-entry circular history):");
    unsigned n=d->trace_cycles<16?d->trace_cycles:16;
    for(unsigned i=0;i<n;i++)printf("  TRACE tail-%02u ad_lo=%02X\n",n-1u-i,last_ale_trace[i]);
    printf("DMA errors: %08lX %08lX %08lX %08lX; PIO0 debug=%08lX PIO1 debug=%08lX\n",
          (unsigned long)dma_errors(d->dma_ctrl[0]),(unsigned long)dma_errors(d->dma_ctrl[1]),
          (unsigned long)dma_errors(d->dma_ctrl[2]),(unsigned long)dma_errors(d->dma_ctrl[3]),
          (unsigned long)d->pio0_debug,(unsigned long)d->pio1_debug);
    puts("Flight recorder cannot directly measure short circuits, supply current, voltage dips or bus-drive edges.");
}
static void suite_json(void) {
    const diag_snapshot_t *d=&last_diag;
    if(!d->valid){puts("IC3_DIAG_JSON {\"valid\":false}");return;}
    printf("IC3_DIAG_JSON {\"schema\":1,\"valid\":true,\"dump\":%s,\"custom\":%s,\"candidate\":%s,",
           d->is_dump?"true":"false",d->is_custom?"true":"false",d->candidate?"true":"false");
    printf("\"writes\":%lu,\"expected\":%lu,\"mismatches\":%lu,\"unexpected\":%lu,\"trace_cycles\":%lu,",
           (unsigned long)d->writes,(unsigned long)d->expected,(unsigned long)d->mismatches,
           (unsigned long)d->unexpected,(unsigned long)d->trace_cycles);
    printf("\"mode0_initial_high\":%s,\"mode0_low_seen\":%s,\"timeout\":%s,\"aborted\":%s,\"overflow\":%s,",
           d->mode0_started_high?"true":"false",d->mode0_low?"true":"false",
           d->timeout?"true":"false",d->aborted?"true":"false",d->overflow?"true":"false");
    printf("\"crc32\":\"%08lX\",\"pio_debug\":[%lu,%lu],\"dma_errors\":[%lu,%lu,%lu,%lu],\"first_writes\":[",
           (unsigned long)d->crc,(unsigned long)d->pio0_debug,(unsigned long)d->pio1_debug,
           (unsigned long)dma_errors(d->dma_ctrl[0]),(unsigned long)dma_errors(d->dma_ctrl[1]),
           (unsigned long)dma_errors(d->dma_ctrl[2]),(unsigned long)dma_errors(d->dma_ctrl[3]));
    uint32_t write_count=d->writes<64u?d->writes:64u;
    for(uint32_t i=0;i<write_count;i++)printf("%s[%u,%u]",i?",":"",first_write_records[i]>>8,first_write_records[i]&255u);
    printf("],\"ale_trace_tail\":[");
    unsigned n=d->trace_cycles<16?d->trace_cycles:16;
    for(unsigned i=0;i<n;i++)printf("%s%u",i?",":"",last_ale_trace[i]);
    printf("],\"ale_trace_full\":[");
    uint32_t trace_count=trace_retained_count(d->trace_cycles);
    for(uint32_t i=0;i<trace_count;i++)printf("%s%u",i?",":"",full_ale_trace[i]);
    puts("],\"electrical_safety_validated\":false}");
}
static bool suite_confirm_active(void){
    puts("ACTIVE 100-RUN TEST: ONLY AFTER OSCILLOSCOPE-VERIFIED /RD OE TIMING.");
    puts("This will clock the NEC repeatedly. Type exactly YES then Enter within 10 seconds:");
    char buf[5]={0};unsigned n=0;
    absolute_time_t deadline=make_timeout_time_ms(10000);
    while(!time_reached(deadline)){
        int c=getchar_timeout_us(10000);
        if(c==PICO_ERROR_TIMEOUT)continue;
        if(c=='\r')continue;
        if(c=='\n')break;
        if(n>=3){puts("STRESS CANCELLED: invalid confirmation");return false;}
        buf[n++]=(char)c;
    }
    if(n==3 && memcmp(buf,"YES",3)==0)return true;
    puts("STRESS CANCELLED: no valid confirmation");return false;
}
static void suite_repeat_100(void) {
    if(active){puts("STRESS REFUSED: bus active");return;}
    if(!suite_confirm_active())return;
    unsigned passes=0,failures=0,first_fail=0;uint32_t dma_fail=0,write_fail=0,timeout=0;
    puts("100-RUN FOUR-BYTE RELIABILITY: /RD SAFETY IS THE OPERATOR'S BENCH PREREQUISITE");
    suite_quiet=true;
    for(unsigned i=0;i<100;i++){
        last_diag.valid=false;
        run(false,false);
        bool pass=last_diag.valid && last_diag.candidate;
        if(pass)passes++; else {
            failures++;
            if(!first_fail)first_fail=i+1;
            write_fail+=last_diag.valid ? (last_diag.mismatches || !last_diag.test_bytes_ok) : 1u;
            timeout+=last_diag.valid && last_diag.timeout;
            if(last_diag.valid)for(unsigned j=0;j<4;j++)dma_fail+=dma_errors(last_diag.dma_ctrl[j])!=0;
        }
        printf("RUN %03u %s writes=%lu mismatches=%lu dma-errors=%lu\n",i+1,pass?"PASS":"FAIL",
               (unsigned long)last_diag.writes,(unsigned long)last_diag.mismatches,(unsigned long)dma_fail);
        if(last_diag.aborted || !gpio_get(PIN_NWR)){
            puts("STRESS STOPPED: operator abort or /WR unexpected LOW");break;
        }
    }
    suite_quiet=false;
    printf("STRESS SUMMARY: PASS=%u FAIL=%u first-failure=%u dma-failure-flags=%lu write-failures=%lu timeouts=%lu\n",
           passes,failures,first_fail,(unsigned long)dma_fail,(unsigned long)write_fail,(unsigned long)timeout);
    puts("Press J for last-run JSON and F for flight recorder. 100 passes are not proof of electrical safety.");
}
static void status(void) {
    printf("mode: 25 wires, /WR=%d /RD=%d ALE=%d MODE1=%d MODE0=%d clock=%.3f MHz read-delay=%lu capture-delay=%lu\n",
           gpio_get(PIN_NWR),gpio_get(PIN_NRD),gpio_get(PIN_ALE),gpio_get(PIN_MODE1),gpio_get(PIN_MODE0),
           (double)clock_get_hz(clk_sys)/(double)clkdiv/1e6,(unsigned long)read_delay,(unsigned long)capture_delay);
    printf("dump MC=0x%02X; /WR pull=UP because /WR tri-states under reset (cannot detect a disconnected /WR wire)\n",mc_value);
    printf("USB live ROM=%s custom write-limit=%lu; USB transfers DO NOT require removing the IC3 POWER link\n",
           live_rom_valid?"STAGED":"NONE",(unsigned long)custom_goal);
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
    printf("reader78 v0.1 https://github.com/matthewraaff/pMask\n"
           "NEC uPD78C1x/uPD7811 external-ROM reader on RP2350\n");
}
static void help(void) {
    banner();
    puts("uPD78C1x 25-wire MIRROR-256 reader\n"
         "s=status  t=4-byte TEST  g=16KiB ROM candidate  q=abort during run\n"
         "d=advance read delay  w=advance capture delay  c=cycle clock\n"
         "m=toggle MC (0x00 datasheet default / 0x80 prior bench claim)  h=help\n"
         "D=DIAGNOSTIC CONSOLE + SAFE no-clock checks; p=passive pins; v=offline selftest\n"
         "T=ACTIVE four-byte test + hardware forensics; L=last-run forensics; W=pin map\n"
         "A=ALL PASSIVE suite; F=flight recorder; J=last run JSON; R=100-run ACTIVE stress (typed YES)\n"
         "B=bus-cycle decode of last run; Z=raw GPIO transitions of last run\n"
         "r=/RD + ALE + /WR bus-activity probe (clocked, Pico never drives AD)\n"
         "u=upload 256B ROM via USB host tool; i=ROM info; b=discard upload; n=write limit; x=RUN upload (ACTIVE)\n"
         "For USB serial ROM uploads POWER link may stay IN. Remove link for BOOTSEL/UF2/reflashing.");
}
int main(void) {
    stdio_init_all();
    gpio_init(PIN_RESET);gpio_put(PIN_RESET,1);gpio_set_dir(PIN_RESET,GPIO_OUT);
    gpio_init(PIN_X1);gpio_init(PIN_X2);clock_off();
    for(uint gp=0;gp<=PIN_NRD;gp++){gpio_init(gp);gpio_set_dir(gp,GPIO_IN);gpio_disable_pulls(gp);}
    gpio_init(PIN_NWR);gpio_set_dir(PIN_NWR,GPIO_IN);gpio_pull_up(PIN_NWR);
    gpio_init(PIN_MODE0);gpio_set_dir(PIN_MODE0,GPIO_IN);gpio_disable_pulls(PIN_MODE0);
    gpio_init(PIN_MODE1);gpio_set_dir(PIN_MODE1,GPIO_IN);gpio_disable_pulls(PIN_MODE1);
    configure_pio();
    prepare_image(false);
    while(!stdio_usb_connected())sleep_ms(25);
    help();status();
    for(;;) {
        int c=getchar_timeout_us(100000);
        if(c==PICO_ERROR_TIMEOUT)continue;
        switch(c) {
        case 's':status();break;
        case 'D':diagnostics_menu();suite_passive();break;
        case 'A':suite_passive();break;
        case 'F':suite_flight_recorder();break;
        case 'J':suite_json();break;
        case 'R':suite_repeat_100();break;
        case 'B':bus_cycle_decode();break;
        case 'Z':bus_raw_transitions();break;
        case 'v':offline_selftest();break;
        case 'p':passive_preflight();break;
        case 'L':explain_last();break;
        case 'W':wiring_reference();break;
        case 'T':detail_report=true;run(false,false);break;
        case 'r':rd_activity_probe();break;
        case 't':run(false,false);break;
        case 'g':run(true,false);break;
        case 'd':read_delay=read_delay%10u+1u;printf("read delay %lu PIO loops\n",(unsigned long)read_delay);break;
        case 'w':capture_delay=capture_delay%10u+1u;printf("capture delay %lu PIO loops\n",(unsigned long)capture_delay);break;
        case 'c':clkdiv=clkdiv==36?30:36;printf("clock divider %lu\n",(unsigned long)clkdiv);break;
        case 'm':mc_value=mc_value==0x80?0x00:0x80;printf("dump stub MC=0x%02X (next g)\n",mc_value);break;
        case 'u':upload_live_rom();break;
        case 'i':live_rom_info();break;
        case 'b':discard_live_rom();break;
        case 'n':custom_capture_limit_next();break;
        case 'x':run(false,true);break;
        case 'h':case '?':help();break;
        default:break;
        }
    }
}
