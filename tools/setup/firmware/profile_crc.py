#!/usr/bin/env python3
"""Print the profile CRC32C the board reports, from a built firmware ELF.

mobile_board.c reports actuator_crc32c over commissioned_mobile_profile; the
host whitelists (firmware, CRC) pairs in unified_commissioning.PICK_BOARDS /
PICK_BOARD_ALTERNATES. Usage: profile_crc.py build/stm32_g474_single_arm.elf
"""
import subprocess
import sys


def crc32c(data):
    c = 0xffffffff
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = (c >> 1) ^ (0x82F63B78 if c & 1 else 0)
    return c ^ 0xffffffff


def profile_bytes(elf):
    symbols = subprocess.run(['arm-none-eabi-nm', '-S', elf], capture_output=True, text=True, check=True).stdout
    addr, size = next((int(p[0], 16), int(p[1], 16)) for p in (l.split() for l in symbols.splitlines())
                      if len(p) == 4 and p[3] == 'commissioned_mobile_profile')
    sections = subprocess.run(['arm-none-eabi-objdump', '-h', elf], capture_output=True, text=True, check=True).stdout
    raw = open(elf, 'rb').read()
    for p in (l.split() for l in sections.splitlines()):
        if len(p) >= 6 and p[0].isdigit():
            vma, offset, length = int(p[3], 16), int(p[5], 16), int(p[2], 16)
            if vma <= addr < vma + length:
                return raw[offset + addr - vma:offset + addr - vma + size]
    raise SystemExit('profile symbol not in a loaded section')


if __name__ == '__main__':
    data = profile_bytes(sys.argv[1])
    print(len(data), crc32c(data))
