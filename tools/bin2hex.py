#!/usr/bin/env python3
"""Turn a flat binary into the one-word-per-line hex $readmemh wants."""

import sys

with open(sys.argv[1], 'rb') as f:
    data = f.read()

data += b'\0' * (-len(data) % 4)

with open(sys.argv[2], 'w', newline='\n') as f:
    for i in range(0, len(data), 4):
        f.write('%08x\n' % int.from_bytes(data[i:i + 4], 'little'))
