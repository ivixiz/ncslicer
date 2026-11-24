#!/usr/bin/env python3
"""Extract Qt resource v3 trees from the supplied Workshop 4.1.8 mainwindow.dll.

Addresses come from qRegisterResourceData call sites 0x180070b90/bd0/c10.
Reads PE sections directly; never loads or executes the DLL. Keep extracted
vendor resources outside this repository (analysis input, not shipped assets).
"""
import argparse
import hashlib
from pathlib import Path, PurePosixPath
import struct
import zlib


def extract(binary, output):
    data = binary.read_bytes()
    if hashlib.sha256(data).hexdigest() != 'aed84aa775768265b94019a09687174cc13c3308709600aeda74e198803c5d34':
        raise ValueError('unsupported mainwindow.dll build: resource addresses are verified only for the supplied Workshop 4.1.8 DLL')
    pe = struct.unpack_from('<I', data, 0x3c)[0]
    if data[pe:pe+4] != b'PE\0\0':
        raise ValueError('not a PE image')
    count, optional_size = struct.unpack_from('<H', data, pe+6)[0], struct.unpack_from('<H', data, pe+20)[0]
    image_base = struct.unpack_from('<Q', data, pe+24+24)[0]
    sections = []
    for i in range(count):
        p = pe+24+optional_size+i*40
        virtual_size, rva, raw_size, raw = struct.unpack_from('<IIII', data, p+8)
        sections.append((rva, raw_size, raw))

    def offset(address):
        rva = address-image_base
        for start, size, raw in sections:
            if start <= rva < start+size:
                return raw+rva-start
        raise ValueError(f'unmapped address {address:x}')

    roots = [(0x1810ba240,0x1810b7c60,0x1804fe4d0),
             (0x182b0e1c0,0x182b077d0,0x1810bb5a0),
             (0x182b13950,0x182b13900,0x182b138c0)]
    files = 0
    for tree_va, names_va, payload_va in roots:
        tree, names, payload = map(offset, (tree_va, names_va, payload_va))
        seen = set()
        def walk(index, parent):
            nonlocal files
            if index in seen or index > 100000:
                raise ValueError('invalid/cyclic resource tree')
            seen.add(index)
            node = tree+index*22
            name_offset, flags = struct.unpack_from('>IH', data, node)
            name_length = struct.unpack_from('>H', data, names+name_offset)[0]
            name = data[names+name_offset+6:names+name_offset+6+name_length*2].decode('utf-16-be')
            path = parent if index == 0 else parent / name
            if path.is_absolute() or '..' in path.parts:
                raise ValueError('unsafe resource path')
            if flags & 2:
                child_count, child_start = struct.unpack_from('>II', data, node+6)
                for child in range(child_start, child_start+child_count):
                    walk(child, path)
            else:
                p = payload+struct.unpack_from('>I', data, node+10)[0]
                length = struct.unpack_from('>I', data, p)[0]
                block = data[p+4:p+4+length]
                if flags & 4:
                    raise ValueError(f'zstd resource unsupported: {path}')
                if flags & 1:
                    expected = struct.unpack_from('>I', block)[0]
                    block = zlib.decompress(block[4:])
                    if len(block) != expected:
                        raise ValueError('bad decompressed size')
                # Only textual inputs needed for UI/config reverse engineering.
                if path.suffix.lower() not in ('.qml','.js','.json','.ini','.qm','.xml'):
                    return
                target = output / str(path)
                target.parent.mkdir(parents=True, exist_ok=True)
                if target.exists() and target.read_bytes() != block:
                    raise ValueError(f'refusing to overwrite differing resource: {path}')
                target.write_bytes(block)
                files += 1
        walk(0, PurePosixPath())
    print(f'Extracted {files} text/translation resources to {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dll', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    extract(args.dll, args.output)
