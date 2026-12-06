#pragma once
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

#define ROM_SIZE 16384
#define RB_SIZE  4096

static volatile uint16_t rb[RB_SIZE];
static volatile uint32_t rb_head = 0, rb_tail = 0, rb_lost = 0;
static uint8_t cur[ROM_SIZE], prev[ROM_SIZE], good[ROM_SIZE];
static int cur_n = 0; static bool prev_ok = false, have_good = false, overflow = false;
static uint32_t passes = 0, matches = 0, writes_seen = 0, markers_seen = 0;
static bool raw_mode = false;
static uint32_t lost_at_marker = 0;

static inline void rb_push(uint16_t w) {
    uint32_t next = (rb_head + 1) & (RB_SIZE - 1);
    if (next == rb_tail) { rb_lost++; return; }
    rb[rb_head] = w; rb_head = next;
}

static void logic_reset(void) {
    rb_head = rb_tail = 0; rb_lost = 0;
    cur_n = 0; prev_ok = false; overflow = false; passes = 0; matches = 0; writes_seen = 0; markers_seen = 0; lost_at_marker = 0;
}

static uint32_t crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFF;
    for (size_t i = 0; i < n; i++) { c ^= p[i]; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320 & -(c & 1)); }
    return ~c;
}

static void print_rom(const uint8_t *r) {
    printf("\n--- HD6301 internal ROM $C000-$FFFF (%d bytes) ---\n", ROM_SIZE);
    for (int i = 0; i < ROM_SIZE; i += 16) {
        printf("%04X:", 0xC000 + i);
        for (int j = 0; j < 16; j++) printf(" %02X", r[i + j]);
        printf("\n");
    }
    printf("--- end. CRC32 %08lX, reset vector $%02X%02X, NMI $%02X%02X ---\n", (unsigned long)crc32(r, ROM_SIZE),
           r[0x3FFE], r[0x3FFF], r[0x3FFC], r[0x3FFD]);
}

// a0=1 is pass marker, a0=0 is data byte
static void process_captures(void) {
    while (rb_tail != rb_head) {
        uint16_t w = rb[rb_tail]; rb_tail = (rb_tail + 1) & (RB_SIZE - 1);
        uint8_t a = w >> 8, d = w & 0xFF;
        writes_seen++;
        if (raw_mode) { printf("WR A=%02X D=%02X\n", a, d); continue; }
        if (a & 1) {
            markers_seen++;
            bool clean = (rb_lost == lost_at_marker); lost_at_marker = rb_lost;
            if (cur_n == ROM_SIZE && !overflow && clean) {
                passes++;
                if (prev_ok && memcmp(cur, prev, ROM_SIZE) == 0) {
                    matches++;
                    if (!have_good) { memcpy(good, cur, ROM_SIZE); have_good = true; print_rom(good); printf("VERIFIED: two consecutive passes identical. Press 'x' to print again.\n"); }
                    else printf("pass %lu matches again (CRC %08lX)\n", (unsigned long)passes, (unsigned long)crc32(cur, ROM_SIZE));
                } else { memcpy(prev, cur, ROM_SIZE); prev_ok = true; printf("pass %lu complete, CRC %08lX, waiting for a matching repeat\n", (unsigned long)passes, (unsigned long)crc32(cur, ROM_SIZE)); }
            } else if (cur_n || !clean) {
                printf("partial pass discarded (%d bytes%s%s)\n", cur_n, overflow ? ", overflow" : "", clean ? "" : ", ring loss");
                prev_ok = false;
            }
            cur_n = 0; overflow = false;
        } else {
            if (cur_n < ROM_SIZE) cur[cur_n++] = d; else overflow = true;
        }
    }
}

