#!/usr/bin/env python3
"""Build the shim boot image for the POCO X3 NFC (surya) on any host.

  tools/build-surya-boot.py --boot-img backup/boot.img [--payload shim/out/payload.bin]
                            [--zig zig] [-o shim/out/shim-boot-surya.img]

Same result as shim/build.sh, but needs only Python and Zig (its bundled
clang/lld), so it also runs on Windows. The DTB and the OS version field come
from the phone's own boot.img. Without --payload the image runs the shim's
diagnostics (screen, GIC, SMP, UFS) and resets; nothing on the phone changes.
"""
import argparse, gzip, hashlib, os, struct, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHIM = os.path.join(ROOT, 'shim')
OUT = os.path.join(SHIM, 'out')
CFLAGS = ('-target aarch64-freestanding-none -mcpu=cortex_a55 -O2 -ffreestanding -nostdlib -fno-pic '
          '-mgeneral-regs-only -mstrict-align -fno-stack-protector -fno-sanitize=all '
          '-fno-jump-tables -Wall -Wextra').split()
SOURCES = ['start.S', 'shim.c', 'console.c', 'mmu.c', 'fdt.c', 'loader.c', 'ufs.c']
PAGE = 4096


def sections(elf):
    shoff, = struct.unpack_from('<Q', elf, 0x28)
    entsize, num, stridx = struct.unpack_from('<3H', elf, 0x3a)
    secs = [struct.unpack_from('<2I4Q2I2Q', elf, shoff + i * entsize) for i in range(num)]
    names = secs[stridx][4]
    return [(elf[names + s[0]:elf.index(b'\0', names + s[0])].decode(), s) for s in secs]


def check_relocs(path):
    """The image runs wherever ABL puts it, with no relocation pass."""
    elf = open(path, 'rb').read()
    for name, s in sections(elf):
        if s[1] != 4 or name.startswith('.rela.debug') or name == '.rela.eh_frame':
            continue
        for off in range(s[4], s[4] + s[5], 24):
            kind = struct.unpack_from('<Q', elf, off + 8)[0] & 0xffffffff
            if kind in (257, 258):      # R_AARCH64_ABS64 / ABS32
                sys.exit(f'error: absolute relocation in {path} ({name})')


def flatten(path):
    """PT_LOAD contents up to _end, .bss and stacks included as zeroes."""
    elf = open(path, 'rb').read()
    phoff, = struct.unpack_from('<Q', elf, 0x20)
    entsize, num = struct.unpack_from('<2H', elf, 0x36)
    image = bytearray()
    for i in range(num):
        kind, _, off, va, _, filesz, memsz, _ = struct.unpack_from('<2I6Q', elf, phoff + i * entsize)
        if kind != 1:
            continue
        image.extend(bytes(max(0, va + memsz - len(image))))
        image[va:va + filesz] = elf[off:off + filesz]
    syms = dict((n, s) for n, s in sections(elf))
    strtab, symtab = syms['.strtab'], syms['.symtab']
    for off in range(symtab[4], symtab[4] + symtab[5], 24):
        n, _, _, _, value, _ = struct.unpack_from('<IBBHQQ', elf, off)
        p = strtab[4] + n
        if elf[p:p + 5] == b'_end\0':
            image.extend(bytes(value - len(image)))
            return bytes(image)
    sys.exit('error: no _end symbol')


def compile_shim(zig):
    os.makedirs(OUT, exist_ok=True)
    objs = []
    for src in SOURCES:
        obj = os.path.join(OUT, src.rsplit('.', 1)[0] + '.o')
        subprocess.run([zig, 'cc', *CFLAGS, '-c', os.path.join(SHIM, src), '-o', obj], check=True)
        if src != 'start.S':            # its one ABS64 is the header's image size
            check_relocs(obj)
        objs.append(obj)
    elf = os.path.join(OUT, 'shim.elf')
    subprocess.run([zig, 'ld.lld', '-static', '-N', '--build-id=none', '-T', os.path.join(SHIM, 'shim.ld'),
                    *objs, '-o', elf], check=True)
    image = flatten(elf)
    if image[0x38:0x3c] != b'ARM\x64' or struct.unpack_from('<Q', image, 16)[0] != len(image):
        sys.exit('error: bad arm64 Image header')
    return image


def stock_header(path):
    b = open(path, 'rb').read()
    if b[:8] != b'ANDROID!':
        sys.exit(f'error: {path} is not an Android boot image')
    ks, _, rs, _, ss, _, _, ps, ver, osv = struct.unpack_from('<10I', b, 8)
    if ver != 2:
        sys.exit(f'error: {path} has header v{ver}; surya uses v2')
    pad = lambda n: (n + ps - 1) // ps * ps
    dtbo, = struct.unpack_from('<I', b, 1632)
    size, = struct.unpack_from('<I', b, 1648)
    off = ps + pad(ks) + pad(rs) + pad(ss) + pad(dtbo)
    dtb = b[off:off + size]
    if dtb[:4] != b'\xd0\x0d\xfe\xed':
        sys.exit(f'error: no device tree in {path}')
    return dtb, osv


def empty_cpio():
    def entry(name, mode, nlink):
        name = name.encode() + b'\0'
        fields = [0, mode, 0, 0, nlink, 0, 0, 0, 0, 0, 0, len(name), 0]
        rec = b'070701' + b''.join(b'%08x' % f for f in fields) + name
        return rec + bytes(-len(rec) % 4)
    return gzip.compress(entry('.', 0o040755, 2) + entry('TRAILER!!!', 0, 1), mtime=0)


def pack(kernel, ramdisk, dtb, osv):
    digest = hashlib.sha1()
    for blob in (kernel, ramdisk, b'', b'', dtb):   # second, recovery_dtbo empty
        digest.update(blob + struct.pack('<I', len(blob)))
    hdr = struct.pack('<8s10I16s512s32s1024sIQIIQ', b'ANDROID!', len(kernel), 0x8000,
                      len(ramdisk), 0x1000000, 0, 0, 0x100, PAGE, 2, osv, b'', b'console=null',
                      digest.digest(), b'', 0, 0, 1660, len(dtb), 0x1f00000)
    return b''.join(p + bytes(-len(p) % PAGE) for p in (hdr, kernel, ramdisk, dtb))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--boot-img', required=True, help="the phone's own boot partition")
    ap.add_argument('--payload', help='tools/mkpayload.py output (default: diagnostics only)')
    ap.add_argument('--zig', default='zig')
    ap.add_argument('-o', '--out', default=os.path.join(OUT, 'shim-boot-surya.img'))
    a = ap.parse_args()
    dtb, osv = stock_header(a.boot_img)
    kernel = compile_shim(a.zig)
    ramdisk = open(a.payload, 'rb').read() if a.payload else empty_cpio()
    if a.payload and ramdisk[:8] != b'SWEETXNU':
        sys.exit(f'error: {a.payload} is not an xnu payload')
    img = pack(kernel, ramdisk, dtb, osv)
    open(a.out, 'wb').write(img)
    print(f'{a.out}: {len(img)} bytes (shim {len(kernel)}, ramdisk {len(ramdisk)}, dtb {len(dtb)})')
