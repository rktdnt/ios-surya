#!/usr/bin/env python3
"""Run the surya touch driver (the *-surya-novatek-touch patch) against a simulated NT36672C.

  tools/test-surya-touch.py [--cc "zig cc"] [--fw novatek_ts_huaxing_fw.bin]

Extracts bsd/dev/surya_touch.c from the patch, compiles it for the host with
stub kernel headers and drives it through a register-level model of the GENI
SPI engine, TLMM and the touch IC. It proves the driver's logic against the
vendor protocol as we read it, not the hardware.
"""
import argparse, glob, os, shlex, struct, subprocess, sys, tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

STUB = r'''
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#undef EAGAIN
#undef ETIMEDOUT
#undef EIO
#undef EBUSY
#define EIO 5
#define EBUSY 16
#define EAGAIN 35
#define ETIMEDOUT 60
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define NSEC_PER_MSEC 1000000u
#define NSEC_PER_SEC 1000000000u
#define THREAD_UNINT 0
#define THREAD_CONTINUE_NULL NULL
#define KERN_SUCCESS 0
#define kSuccess 1
typedef uintptr_t vm_offset_t; typedef size_t vm_size_t;
typedef int kern_return_t, wait_result_t; typedef void *thread_t; typedef void *DTEntry;
typedef void (*thread_continue_t)(void *, wait_result_t);
void delay(int us);
void clock_interval_to_deadline(uint32_t n, uint32_t scale, uint64_t *out);
void clock_get_uptime(uint64_t *out);
int assert_wait_deadline(void *e, int how, uint64_t d);
int thread_block(thread_continue_t c);
kern_return_t kernel_thread_start(thread_continue_t c, void *arg, thread_t *t);
void thread_deallocate(thread_t t);
thread_t current_thread(void);
bool PE_parse_boot_argn(const char *name, void *out, int size);
int SecureDTLookupEntry(const DTEntry s, const char *p, DTEntry *e);
int SecureDTGetProperty(const DTEntry e, const char *n, void const **v, unsigned int *size);
'''

SIM = r'''
#include <assert.h>
#include <stdlib.h>
#include "sys/param.h"
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)
bool surya_touch_init(void);
enum { GCC = 0x100000, NORTH = 0x3900000, WEST = 0x3500000, SE = 0x880000 };
static uint32_t gcc[0x60000 / 4], north[0x10000 / 4], west[0x38000 / 4], se[0x4000 / 4];
static uint8_t mem[0x800080], fw[1 << 20], frame[8192];
static unsigned fw_len, page, total, txn, rxw, rxr, irq, op, max_rx, frames, downloads;
static unsigned long long now_us;
#define now_ms (now_us / 1000)
static int have_node = 1, have_fw = 1, enabled = 1, trim0 = 0x0c, corrupt, stuck;
/* As measured on the phone: the first read after a page switch returns stale bytes (here the
 * info block), later ones the current frame; now and then an empty frame turns up in between. */
static uint8_t ev[128];
static const uint8_t info[20] = {0xc3, 0x3c, 0x12, 0x24, 0x04, 0x38, 0x09, 0x60, 0x0e, 0x0a,
	0x00, 0x01, 0x01, 0x01, 0x00, 0x10, 0x00, 0x07, 0xff, 0xff};
static int booted, stale, after_page, blank;
static unsigned ereads;
static int eng_low, threads, hid_events, down[10], hx[10], hy[10];
static thread_continue_t entry;
static void (*scenario)(void);
static void kept(void);
static int only = -1;

static uint32_t le(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint32_t le24(uint32_t a) { return le(mem + a) & 0xffffff; }

static void boot_fw(void)
{
	/* Everything the image lists must be in SRAM, and the CRC bank must match it. */
	unsigned info = (le(fw) - 0x30) / 16, ovly = fw[0x28] & 0x10 ? fw[0x28] & 15 : 0;
	downloads++;
	for (unsigned i = 0; i < 2 + info + ovly; i++) {
		uint32_t bin, sram, size;
		if (i < 2) { bin = le(fw + 12 * i); sram = le(fw + 12 * i + 4); size = le(fw + 12 * i + 8); }
		else {
			const uint8_t *p = i < 2 + info ? fw + 0x30 + 16 * (i - 2) : fw + le(fw + 12) + 16 * (i - 2 - info);
			sram = le(p); size = le(p + 4); bin = le(p + 8);
		}
		if (size) CHECK(!memcmp(mem + sram, fw + bin, size + 1));
	}
	CHECK(le24(0x3f128) == le(fw + 4) && le24(0x3f118) == le(fw + 8) && le(mem + 0x3f100) == le(fw + 0x18));
	CHECK(le24(0x3f12c) == le(fw + 16) && le24(0x3f130) == le(fw + 20) && le(mem + 0x3f104) == le(fw + 0x1c));
	CHECK(mem[0x3f30e] & 0x80);
	CHECK(mem[0x22d50] == 0xae && mem[0x22d60] == 0);
	if (corrupt) return;
	booted = 1;
	memset(ev, 0, sizeof(ev));
	ev[0x60] = 0xa2;
}

static void ic_write(uint32_t a, uint8_t v)
{
	CHECK(a < sizeof(mem));
	mem[a] = v;
	if (a == 0x3f0fe && v == 0x69) booted = 0;
	if (a == 0x3f10d && v == 1) boot_fw();
	if (a == 0x7fff80 && v == 0x5a) eng_low = !(north[8 * 0x400 + 1] & 2) && (north[8 * 0x400] & 0x200);
}

static void frame_done(void)
{
	frames++;
	if (op == 1) {
		if (frame[0] == 0xff) { CHECK(total == 3); page = frame[1] << 15 | frame[2] << 7; after_page = 1; }
		else {
			CHECK(frame[0] & 0x80);
			for (unsigned i = 1; i < total; i++) ic_write(page + (frame[0] & 0x7f) + i - 1, frame[i]);
		}
	}
	irq |= 1;
}

uint32_t nvt_rd(vm_offset_t b, uint32_t o)
{
	if (b == GCC) return gcc[o / 4] | (o >= 0x17004 && o <= 0x17030 && !(gcc[0x5200c / 4] & (0x1f << 6)) ? 1u << 31 : 0);
	if (b == NORTH) return north[o / 4];
	if (b == WEST) return west[o / 4];
	CHECK(b == SE);
	switch (o) {
	case 0x40: return total && txn < total;
	case 0x610: return irq;
	case 0x800: return 0;
	case 0x804: return op == 3 ? rxw - rxr : 0;
	case 0x780: {
		uint32_t w = 0;
		CHECK(rxr < rxw);
		for (unsigned j = 0; j < 4; j++) {
			unsigned i = rxr * 4 + j;
			unsigned at = (frame[0] & 0x7f) + i - 2;
			uint8_t v = i < 2 ? 0xee : !booted || page != 0x22d00 ? mem[page + at] :
			    at >= 0x50 && at < 0x78 ? ev[at] : stale || at >= 0x78 ? info[(i - 2) % 20] :
			    blank ? (at ? 0xff : 0) : ev[at];
			if (i < total) w |= (uint32_t)v << 8 * j;
		}
		rxr++;
		return w;
	}
	default: return se[o / 4];
	}
}

void nvt_wr(vm_offset_t b, uint32_t o, uint32_t v)
{
	if (b == GCC) { gcc[o / 4] = o == 0x17034 ? v & ~1u : v; return; }
	if (b == NORTH) { CHECK(o / 0x1000 == 8 || o / 0x1000 == 9); north[o / 4] = v; return; }
	if (b == WEST) { CHECK(o / 0x1000 >= 49 && o / 0x1000 <= 52); west[o / 4] = v; return; }
	CHECK(b == SE);
	se[o / 4] = v;
	if (o == 0x618) irq &= ~v;
	if (o == 0x604 && (v & 2)) { irq |= 1 << 5; total = txn = rxw = rxr = 0; }
	if (o == 0x600) {
		if (v >> 27 == 3 && booted && page == 0x22d00) blank = ++ereads % 4 == 0 && ev[0] != 0xfd;
		op = v >> 27; if (op == 3) { stale = after_page; after_page = 0; }
		total = se[0x26c / 4]; txn = rxw = rxr = 0;
		CHECK((op == 1 || op == 3) && total && total <= sizeof(frame));
		if (op == 3) CHECK(se[0x270 / 4] == total);
		CHECK(se[0x260 / 4] == 0x7f8fe && se[0x264 / 4] == 0xffefe && se[0x268 / 4] == 4);
		CHECK((west[52 * 0x400] & 0x3ff) == (2 << 2 | 2 << 6));
	}
	if (o == 0x700) {
		CHECK(txn < total);
		for (unsigned j = 0; j < 4 && txn < total; j++) frame[txn++] = v >> 8 * j;
		if (op == 3) { rxw++; if (rxw - rxr > max_rx) max_rx = rxw - rxr; CHECK(rxw - rxr <= 16); }
		if (txn >= total && !stuck) frame_done();
	}
}

void delay(int us) { now_us += (unsigned)us; }
void clock_get_uptime(uint64_t *out) { *out = now_us; }
void clock_interval_to_deadline(uint32_t n, uint32_t s, uint64_t *d) { *d = now_us + (uint64_t)n * (s / 1000); }
int assert_wait_deadline(void *e, int h, uint64_t d) { (void)e; (void)h; now_us = d; return 0; }
int thread_block(thread_continue_t c) { (void)c; if (scenario) scenario(); return 0; }
kern_return_t kernel_thread_start(thread_continue_t c, void *a, thread_t *t) { (void)a; entry = c; threads++; *t = &threads; return 0; }
void thread_deallocate(thread_t t) { (void)t; }
kern_return_t thread_terminate(thread_t t) { (void)t; return 0; }
thread_t current_thread(void) { return &threads; }
vm_offset_t ml_io_map(vm_offset_t a, vm_size_t s) { (void)s; return a; }
bool PE_parse_boot_argn(const char *n, void *o, int s) { (void)s; if (!strcmp(n, "suryatouch")) *(int *)o = enabled;
	if (!strcmp(n, "suryatouchhow") && scenario == kept) *(int *)o = 0;
	if (!strcmp(n, "suryatouchmode") && only >= 0) *(int *)o = only;
	return true; }
int SecureDTLookupEntry(const DTEntry s, const char *p, DTEntry *e) { (void)s; *e = mem; return !strcmp(p, "/surya-touch") && have_node; }
int SecureDTGetProperty(const DTEntry e, const char *n, void const **v, unsigned int *z) { (void)e; *v = fw; *z = fw_len; return !strcmp(n, "firmware") && have_fw; }
void sweet_hid_touch(int f, int d, int x, int y) { CHECK(f >= 0 && f < 10); hid_events++; down[f] = d; hx[f] = x; hy[f] = y; }

static void finger(int slot, int id, int state, int x, int y)
{
	uint8_t *p = ev + slot * 6;
	p[0] = id << 3 | state; p[1] = x >> 4; p[2] = y >> 4; p[3] = (x & 15) << 4 | (y & 15);
	p[4] = 6; p[5] = 1;
}
static void clear(int v) { memset(ev, v, sizeof(ev)); if (v == 0xff) ev[0x60] = 0xa2; }

static unsigned step, crash, swipe;
static void live(void)
{
	static unsigned long long t0;
	/* The crash pattern stays until the reload; a swipe is a new frame every tick,
	 * of which one in four is lost to an empty read. */
	if (crash && downloads == 1) clear(0xfd);
	if (swipe >= 100 && booted && ++swipe == 106) { swipe = 0; finger(0, 10, 2, 1080, 2400); }
	if (swipe && swipe < 100 && booted) {
		clear(0xff); finger(0, 5, 2, 500, 100 + 50 * (int)swipe);
		swipe = swipe == 20 ? 0 : swipe + 1;
	}
	if (!booted) return;
	if (!t0) t0 = now_ms + 1000;
	if (now_ms < t0 + step * 200 + 200) return;
	switch (step++) {
	case 0: CHECK(!hid_events); clear(0xff); finger(0, 1, 1, 540, 2399); break;
	case 1: CHECK(down[0] && hx[0] == 540 && hy[0] == 2399 && hid_events == 1);  /* held: no new frame */
		clear(0xff); finger(0, 1, 2, 541, 1200); finger(1, 10, 1, 1080, 2400); break;
	case 2: CHECK(down[0] && hx[0] == 541 && hy[0] == 1200 && down[9] && hx[9] == 1079 && hy[9] == 2399);
		clear(0xff); finger(0, 10, 2, 1080, 2400); break;          /* finger 1 lifted */
	case 3: CHECK(!down[0] && down[9]); clear(0xff); swipe = 100; break;     /* a few reads of ff: no lift */
	case 4: CHECK(down[9] && hid_events == 4); clear(0xff); ev[0] = 0; break;              /* release frame */
	case 5: CHECK(!down[9] && hid_events == 5);
		clear(0xff); finger(0, 0, 0, 0, 0); finger(1, 2, 1, 4000, 5); finger(2, 31, 1, 5, 5); break;
	case 6: CHECK(hid_events == 5);
		clear(0xff); ev[0] = 0; memset(ev + 6, 0x09, 4); break;     /* a read that met a write */
	case 7: CHECK(hid_events == 5); swipe = 1; break;
	case 8: CHECK(swipe == 0 && down[4] && hid_events >= 5 + 14); clear(0xff); ev[0] = 0; break;
	case 9: CHECK(!down[4]); crash = 1; break;                          /* firmware crash */
	case 16: CHECK(downloads == 2); clear(0xff); finger(0, 3, 1, 7, 9); break;
	case 17: CHECK(down[2] && hx[2] == 7 && hy[2] == 9); stuck = 1; break; /* bus dies */
	default: break;
	}
}

/* The IC still runs firmware from the previous boot: use it, download nothing. */
static void kept(void)
{
	static unsigned n;
	if (++n == 300) { clear(0xff); finger(0, 1, 1, 10, 20); }
	if (n == 600) CHECK(down[0] && hx[0] == 10 && hy[0] == 20 && !downloads);
	if (n == 5000) { CHECK(down[0]); clear(0xff); ev[0] = 0; }
	if (n == 5100) { CHECK(!down[0]); stuck = 1; }
	if (n > 700 && n < 5000) CHECK(hid_events == 1);     /* held still: neither lifted nor repeated */
}

/* Every way to read must deliver a tap. */
static void tap(void)
{
	static unsigned long long t0;
	static int stage;
	if (!booted) return;
	if (!t0) t0 = now_ms + 1500;
	if (stage == 0 && now_ms > t0) { clear(0xff); finger(0, 1, 1, 100, 200); stage = 1; }
	if (stage == 1 && now_ms > t0 + 400) { CHECK(down[0] && hx[0] == 100 && hy[0] == 200); clear(0xff); ev[0] = 0; stage = 2; }
	if (stage == 2 && now_ms > t0 + 900) { CHECK(!down[0] && hid_events == 2); stuck = 1; }
}

int main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	const char *mode = argv[1];
	FILE *f = fopen(argv[2], "rb");
	CHECK(argc == 3 && f);
	fw_len = (unsigned)fread(fw, 1, sizeof(fw), f);
	fclose(f);
	se[0x68 / 4] = 1 << 8;
	se[0xe24 / 4] = se[0xe28 / 4] = 32u << 24 | 16u << 16;
	const uint8_t id[6] = {0, 1, 2, 0x72, 0x66, 3};
	if (!strcmp(mode, "nonode")) { have_node = 0; CHECK(!surya_touch_init() && !threads); return 0; }
	if (!strcmp(mode, "nofw")) { have_fw = 0; CHECK(surya_touch_init() && !threads); return 0; }
	if (!strcmp(mode, "off")) { enabled = 0; CHECK(surya_touch_init() && !threads); return 0; }
	if (!strcmp(mode, "badfw")) { CHECK(surya_touch_init() && !threads); return 0; }
	if (!strcmp(mode, "otheric")) trim0 = 0x0a;
	if (!strcmp(mode, "badcrc")) corrupt = 1;
	if (!strcmp(mode, "noproto")) se[0x68 / 4] = 3 << 8;
	if (!strncmp(mode, "mode", 4)) { only = atoi(mode + 4); scenario = tap; }
	if (!strcmp(mode, "live")) scenario = live;
	if (!strcmp(mode, "kept")) { scenario = kept; booted = 1; }
	memcpy(mem + 0x1f64e, id, 6);
	mem[0x1f64e] = trim0;
	CHECK(surya_touch_init() && threads == 1 && surya_touch_init() && threads == 1);
	entry(NULL, 0);
	if (scenario == kept) CHECK(!downloads && hid_events == 2);
	if (scenario == live) CHECK(step >= 18 && !down[2] && eng_low && max_rx <= 16);
	if (trim0 != 0x0c) CHECK(!downloads && frames);
	if (corrupt) CHECK(downloads == 3 && !hid_events);
	if (!strcmp(mode, "noproto")) CHECK(!frames);
	return 0;
}
'''


def image():
    """A synthetic image in Novatek's layout: ILM, DLM, 3 info, 2 overlays."""
    size = 0x20000
    b = bytearray((i * 7 + (i >> 8) * 13) & 0xff for i in range(size))
    header = 0x30 + 3 * 16
    ilm, dlm = 0x1000, 0xc000
    struct.pack_into('<3I3I2I', b, 0, header, 0, 0x9fff, dlm, 0x20000, 0x1fff, 0x11223344, 0x55667788)
    # The ILM's file offset doubles as the header size, so it starts right behind it.
    b[0x20:0x30] = bytes(16)
    b[0x28] = 0x12
    struct.pack_into('<4I', b, 0x30, 0x24000, 0x7ff, 0xe000, 1)
    struct.pack_into('<4I', b, 0x40, 0x25000, 0, 0, 0)          # reserved
    struct.pack_into('<4I', b, 0x50, 0x26001, 0x100, 0xf003, 2)  # unaligned
    struct.pack_into('<4I', b, dlm, 0x30000, 0xfff, 0x10000, 3)
    struct.pack_into('<4I', b, dlm + 16, 0x32000, 0xfff, 0x11000, 4)
    end = 0x1f000
    b[end - 4096], b[end - 4095] = 0x21, 0xde
    b[end - 3:end] = b'NVT'
    b[size - 3:size] = b'\0\0\0'
    return bytes(b)


def driver_source():
    patch = glob.glob(os.path.join(ROOT, 'xnu/patches/0082-*.patch'))[0]
    lines = open(patch, encoding='utf-8').read().splitlines()
    start = lines.index('+++ b/bsd/dev/surya_touch.c') + 2
    out = []
    for line in lines[start:]:
        if not line.startswith('+'):
            break
        out.append(line[1:])
    return '\n'.join(out) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cc', default=os.environ.get('CC', 'cc'))
    ap.add_argument('--fw', help='real firmware instead of the synthetic image')
    a = ap.parse_args()
    cc = shlex.split(a.cc)
    good = open(a.fw, 'rb').read() if a.fw else image()
    bad = bytearray(good)
    struct.pack_into('<I', bad, 8, 0xffffffff)      # ILM size overflows
    with tempfile.TemporaryDirectory() as d:
        for h in ('sys/param.h', 'sys/systm.h', 'sys/errno.h', 'kern/clock.h', 'kern/thread.h',
                  'kern/sched_prim.h', 'machine/machine_routines.h', 'pexpert/pexpert.h',
                  'pexpert/device_tree.h'):
            p = os.path.join(d, h)
            os.makedirs(os.path.dirname(p), exist_ok=True)
            open(p, 'w').write(STUB if h == 'sys/param.h' else '#include "sys/param.h"\n')
        for name, data in (('drv.c', driver_source()), ('sim.c', SIM)):
            open(os.path.join(d, name), 'w').write(data)
        open(os.path.join(d, 'good.bin'), 'wb').write(good)
        open(os.path.join(d, 'bad.bin'), 'wb').write(bad)
        open(os.path.join(d, 'junk.bin'), 'wb').write(b'\xff' * 8192)
        exe = os.path.join(d, 'sim.exe')
        flags = ['-std=gnu11', '-g', '-O1', '-Wall', '-Wextra', '-I', d, '-DARM64_BOARD_CONFIG_SWEET',
                 '-DSURYA_TOUCH_HOST_TEST', '-fsanitize=undefined', '-fno-sanitize-recover=all']
        subprocess.run(cc + flags + ['-Werror', '-Wmissing-prototypes', '-c', os.path.join(d, 'drv.c'),
                                     '-o', os.path.join(d, 'drv.o')], check=True)
        subprocess.run(cc + flags + [os.path.join(d, 'sim.c'), os.path.join(d, 'drv.o'), '-o', exe], check=True)
        failed = 0
        for mode, fw in (('live', 'good'), ('kept', 'good'), ('nonode', 'good'), ('nofw', 'good'), ('off', 'good'),
                         ('badfw', 'bad'), ('badfw', 'junk'), ('otheric', 'good'), ('badcrc', 'good'),
                         ('noproto', 'good')) + tuple((f'mode{i}', 'good') for i in range(8)):
            r = subprocess.run([exe, mode, os.path.join(d, fw + '.bin')], capture_output=True, text=True, timeout=30)
            print(f"{'ok  ' if r.returncode == 0 else 'FAIL'} {mode} ({fw})")
            if r.returncode:
                print(r.stdout[-4000:] + r.stderr[-2000:])
            elif mode == 'live':
                print('\n'.join('     ' + l for l in r.stdout.splitlines()[:24]))
            failed += r.returncode != 0
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
