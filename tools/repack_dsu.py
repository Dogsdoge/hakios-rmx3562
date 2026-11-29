#!/usr/bin/env python3
"""
repack_dsu.py: put a newly built XNU kernel into an existing DSU boot image.

The boot image is the one chainboot_v4.py builds: an Android boot header v4 whose
"kernel" field is the gzip of

    [ mtkloader (0x40000 bytes) ][ Android Image ][ XNUP payload ]

The mtkloader program and the Android part are left byte for byte as they are. Only the
payload's "kernel" entry is replaced; every other entry (ramdisk, cmdline, physbase,
kernel.ver, ...) is kept, and the loader's own size fields are updated.

usage:
  repack_dsu.py --image boot-chain.img --kernel hakios-kernel --out boot-new.img
  repack_dsu.py --image boot-chain.img --list        # just show the payload
"""

import argparse
import gzip
import hashlib
import struct
import sys

XNUP_MAGIC = 0x50554E58          # "XNUP"
CHAIN_OFFSET = 0x40000
PAGE = 4096


def round_up(n, m):
    return (n + m - 1) // m * m


def boot_parts(d):
    magic, ksize, rsize, os_ver, hdr_size, _, _, _, _, hver, cmdline, sig_size = struct.unpack_from('<8sIIII4II1536sI', d, 0)
    if magic != b'ANDROID!':
        raise SystemExit('not an Android boot image: %r' % magic)
    if hver != 4:
        raise SystemExit('expected a boot header v4, got v%d' % hver)
    kernel_off = PAGE
    kernel = d[kernel_off:kernel_off + ksize]
    ramdisk_off = kernel_off + round_up(ksize, PAGE)
    ramdisk = d[ramdisk_off:ramdisk_off + rsize]
    signature_off = ramdisk_off + round_up(rsize, PAGE)
    signature = d[signature_off:signature_off + sig_size]
    header = d[:PAGE]
    return header, kernel, ramdisk, signature


def parse_payload(blob, off):
    magic, size = struct.unpack_from('<II', blob, off)
    if magic != XNUP_MAGIC:
        raise SystemExit('no XNUP payload at %#x (found %#x)' % (off, magic))
    # the boot image's total may cut the last bytes of the terminator; the entries
    # themselves are complete, so the declared end is clamped to what is there.
    end = min(off + 8 + size, len(blob))
    q = off + 8
    entries = []
    while q + 24 <= end:
        name, size_e, reserved = struct.unpack_from('<16sII', blob, q)
        name = name.split(b'\0')[0].decode('ascii', 'replace')
        if not name:
            break
        data = blob[q + 24:q + 24 + size_e]
        if len(data) != size_e:
            raise SystemExit('payload entry %s is cut short (%d of %d bytes)' % (name, len(data), size_e))
        entries.append((name, data, reserved))
        q += 24 + round_up(size_e, 16)
    return entries


def build_payload(entries):
    body = b''
    for name, data, reserved in entries:
        body += struct.pack('<16sII', name.encode(), len(data), reserved)
        body += data + b'\0' * (-len(data) % 16)
    body += b'\0' * 24              # the empty-name terminator
    return struct.pack('<II', XNUP_MAGIC, len(body)) + body


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--image', required=True, help='the existing DSU boot image')
    ap.add_argument('--kernel', help='the newly built hakios-kernel (Mach-O)')
    ap.add_argument('--out', help='the boot image to write')
    ap.add_argument('--list', action='store_true', help='only list the payload entries')
    args = ap.parse_args()

    d = open(args.image, 'rb').read()
    header, kernel_field, ramdisk, signature = boot_parts(d)
    if kernel_field[:2] != b'\x1f\x8b':
        raise SystemExit('the kernel field is not gzip')
    blob = gzip.decompress(kernel_field)
    payload_off = struct.unpack_from('<Q', blob, 0x30)[0]
    image_size = struct.unpack_from('<Q', blob, 0x28)[0]
    entries = parse_payload(blob, payload_off)

    print('image      %s (%d bytes)' % (args.image, len(d)))
    print('blob       %d bytes, payload at %#x, Android Image %d bytes' % (len(blob), payload_off, image_size))
    for name, data, _ in entries:
        print('  entry %-12s %9d bytes' % (name, len(data)))
    if args.list:
        return
    if not args.kernel or not args.out:
        raise SystemExit('--kernel and --out are needed unless --list')

    new_kernel = open(args.kernel, 'rb').read()
    if new_kernel[:4] not in (b'\xcf\xfa\xed\xfe', b'\xce\xfa\xed\xfe'):
        raise SystemExit('%s does not start with a Mach-O magic' % args.kernel)

    replaced = False
    out_entries = []
    for name, data, reserved in entries:
        if name == 'kernel':
            out_entries.append((name, new_kernel, reserved))
            replaced = True
        else:
            out_entries.append((name, data, reserved))
    if not replaced:
        raise SystemExit('the payload has no "kernel" entry')

    payload = build_payload(out_entries)
    new_blob = bytearray(blob[:payload_off]) + payload
    total = max(CHAIN_OFFSET + image_size, payload_off + len(payload))
    struct.pack_into('<Q', new_blob, 0x10, round_up(total, 0x100000))
    new_kernel_field = gzip.compress(bytes(new_blob), 9, mtime=0)

    new_header = bytearray(header)
    struct.pack_into('<I', new_header, 8, len(new_kernel_field))
    out = bytes(new_header) + new_kernel_field + b'\0' * (-len(new_kernel_field) % PAGE)
    out += ramdisk + b'\0' * (-len(ramdisk) % PAGE)
    out += signature + b'\0' * (-len(signature) % PAGE)
    open(args.out, 'wb').write(out)

    # read the result back: the same entries, the new kernel, the same Android part
    _h, _k, _r, _s = boot_parts(out)
    blob2 = gzip.decompress(_k)
    entries2 = parse_payload(blob2, struct.unpack_from('<Q', blob2, 0x30)[0])
    got = {n: len(dat) for n, dat, _ in entries2}
    assert got.get('kernel') == len(new_kernel), (got, len(new_kernel))
    assert bytes(blob2[payload_off:])[:4] == b'XNUP'
    assert out[PAGE + round_up(len(new_kernel_field), PAGE):
               PAGE + round_up(len(new_kernel_field), PAGE) + len(ramdisk)] == ramdisk

    print('wrote      %s (%d bytes)' % (args.out, len(out)))
    print('md5        %s' % hashlib.md5(out).hexdigest())
    print('sha256     %s' % hashlib.sha256(out).hexdigest())
    print('payload    %d -> %d bytes (kernel %d -> %d)' % (
        len(blob) - payload_off, len(payload),
        next(len(x[1]) for x in entries if x[0] == 'kernel'), len(new_kernel)))


if __name__ == '__main__':
    main()
