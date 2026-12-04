#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Experimental AX50 v1 EU stock-Web wrapper. Does not flash or sign firmware."""
import argparse
import hashlib
from pathlib import Path
import struct
import zlib

STOCK_SHA256 = 'cf887d15c65108ed6bfcd9bd26d5dcde93dc2a6544cf6795260ff57d60f07119'
TOTAL_OFFSET = 0x1251
SALT = bytes.fromhex('7a2b15ed9b98596de504ab44ac2a9f4e')


def verify_uimage(data, offset):
    header = bytearray(data[offset:offset + 64])
    if len(header) != 64 or header[:4] != bytes.fromhex('27051956'):
        raise ValueError('Missing uImage header')
    hcrc = struct.unpack_from('>I', header, 4)[0]
    header[4:8] = bytes(4)
    if zlib.crc32(header) != hcrc:
        raise ValueError('Bad header CRC')
    size = struct.unpack_from('>I', header, 12)[0]
    payload = data[offset + 64:offset + 64 + size]
    if len(payload) != size or zlib.crc32(payload) != struct.unpack_from('>I', header, 24)[0]:
        raise ValueError('Bad payload size/CRC')
    return bytes(header), payload


def pack(stock, fullimage):
    if hashlib.sha256(stock).hexdigest() != STOCK_SHA256:
        raise ValueError('Only the exact official AX50 EU 1.1.2 template is supported')
    header, payload = verify_uimage(fullimage, 0)
    if header[30] != 4 or len(fullimage) != 64 + len(payload):
        raise ValueError('Expected a complete multi-image container')
    if len(payload) < 8 or struct.unpack_from('>II', payload) != (len(payload) - 8, 0):
        raise ValueError('Unsupported fullimage layout')
    pos = 72
    types = []
    while pos < len(fullimage):
        subheader, subpayload = verify_uimage(fullimage, pos)
        types.append(subheader[30])
        if subheader[30] not in (2, 7):
            raise ValueError('Bootloader, firmware and other payload types are forbidden')
        end = pos + 64 + len(subpayload)
        aligned = pos + ((64 + len(subpayload) + 15) & ~15)
        if any(fullimage[end:aligned]):
            raise ValueError('Unexpected alignment padding')
        pos = aligned
    if sorted(types) != [2, 7] or pos != len(fullimage):
        raise ValueError('Expected exactly one kernel and one filesystem')
    total = bytearray(stock[TOTAL_OFFSET:TOTAL_OFFSET + 64])
    struct.pack_into('>I', total, 12, len(payload))
    struct.pack_into('>I', total, 24, zlib.crc32(payload))
    total[4:8] = bytes(4)
    struct.pack_into('>I', total, 4, zlib.crc32(total))
    image = bytearray(stock[:TOTAL_OFFSET]) + total + payload
    old = b'soft_ver:1.1.2 Build 20251022 rel.69668'
    new = b'soft_ver:1.1.9 Build 20261204 rel.90004'
    if image.count(old) != 1 or len(old) != len(new):
        raise ValueError('Unexpected software-version metadata')
    image = image.replace(old, new)
    image[28:33] = b'Test1'
    struct.pack_into('>I', image, 0, len(image))
    image[4:20] = SALT
    image[4:20] = hashlib.md5(image[4:]).digest()
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stock', type=Path)
    parser.add_argument('fullimage', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if not args.output.name.endswith('.test-only.bin'):
        parser.error('Output must end in .test-only.bin; stock boot is unverified')
    image = pack(args.stock.read_bytes(), args.fullimage.read_bytes())
    with args.output.open('xb') as stream:
        stream.write(image)
    print(hashlib.sha256(image).hexdigest(), args.output)
    print('OFFLINE CANDIDATE ONLY: validation acceptance is not boot validation.')


if __name__ == '__main__':
    main()
