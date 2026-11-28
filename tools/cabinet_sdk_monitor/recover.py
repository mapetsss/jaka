#!/usr/bin/env python
"""After producer termination ONLY: recover immutable committed records from mapping."""
from __future__ import print_function
import struct
import sys
import analyze

raw = open(sys.argv[1], 'rb').read()
h = analyze.parse_header(raw[:64])
if len(raw) != 64 + h[2] * 256:
    raise ValueError('invalid mapping')
with analyze.exclusive(sys.argv[2], binary=True) as output:
    output.write(raw[:64])
    for index in range(min(h[3], h[2])):
        offset = 64 + index * 256
        if struct.unpack('<Q', raw[offset:offset + 8])[0] == index + 1:
            output.write(raw[offset:offset + 256])
print('recovered; original mapping retained; producer termination is an operator precondition')
