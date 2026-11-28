#!/usr/bin/env python
"""Print local runtime facts only. Compatible with AddOn Python 2.7 and 3."""
import ctypes
import glob
import hashlib
import json
import os
import platform
import struct
import sys


def version_definitions(path):
    """Read ELF version definitions, rather than guessing from embedded strings."""
    with open(path, 'rb') as stream:
        data = stream.read()
    if data[:4] != b'\x7fELF':
        raise ValueError('not an ELF file')
    ident = bytearray(data[:16])
    endian = '<' if ident[5] == 1 else '>'
    header_format = '16sHHIQQQIHHHHHH' if ident[4] == 2 else '16sHHIIIIIHHHHHH'
    section_format = 'IIQQQQIIQQ' if ident[4] == 2 else 'IIIIIIIIII'
    header = struct.unpack_from(endian + header_format, data)
    sections = [struct.unpack_from(endian + section_format, data,
                                  header[6] + index * header[11])
                for index in range(header[12])]
    result = []
    for section in sections:
        if section[1] != 0x6ffffffd:  # SHT_GNU_verdef
            continue
        strings = sections[section[6]]
        offset = section[4]
        while True:
            entry = struct.unpack_from(endian + 'HHHHIII', data, offset)
            name, _ = struct.unpack_from(endian + 'II', data, offset + entry[5])
            start = strings[4] + name
            result.append(data[start:data.index(b'\0', start)].decode('ascii'))
            if entry[6] == 0:
                break
            offset += entry[6]
    return sorted(set(result)), hashlib.sha256(data).hexdigest()


def collect():
    libc = ctypes.CDLL(None)
    libc.gnu_get_libc_version.restype = ctypes.c_char_p
    result = {
        'probe': 'JakaMassageEnvironment/1',
        'sdk_loaded': False,
        'network_used': False,
        'machine': platform.machine(),
        'kernel': platform.release(),
        'python': sys.version,
        'python_executable': os.path.realpath(sys.executable),
        'LD_LIBRARY_PATH': os.environ.get('LD_LIBRARY_PATH', ''),
        'LD_PRELOAD': os.environ.get('LD_PRELOAD', ''),
        'glibc': libc.gnu_get_libc_version().decode('ascii'),
        'libraries': {},
    }
    for path in ('/etc/os-release', '/etc/debian_version'):
        if os.path.isfile(path):
            with open(path) as stream:
                result[path] = stream.read().strip()
    candidates = ['/lib/x86_64-linux-gnu/libc.so.6',
                  '/lib/x86_64-linux-gnu/libm.so.6',
                  '/lib64/ld-linux-x86-64.so.2']
    candidates += glob.glob('/usr/lib/x86_64-linux-gnu/libstdc++.so.6')
    candidates += glob.glob('/lib/x86_64-linux-gnu/libgcc_s.so.1')
    for path in candidates:
        if os.path.isfile(path):
            try:
                definitions, digest = version_definitions(path)
                result['libraries'][path] = {
                    'realpath': os.path.realpath(path),
                    'sha256': digest,
                    'version_definitions': definitions,
                }
            except (ValueError, struct.error, IOError) as error:
                result['libraries'][path] = {'error': str(error)}
    return result


if __name__ == '__main__':
    print(json.dumps(collect(), sort_keys=True))
