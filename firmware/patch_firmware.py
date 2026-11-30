#!/usr/bin/env python3
"""
Build the C telemetry hook at 0xC800 and patch the stock L010F8 firmware image safely.
"""
import hashlib
import os
import shutil
import struct
import subprocess

FW_DIR = os.path.dirname(os.path.abspath(__file__))
SDK = os.path.join(FW_DIR, "sdk")
HOOK_DIR = os.path.join(FW_DIR, "hook")
STOCK_BIN = os.path.join(FW_DIR, "images", "L010F8_flash_dump.bin")
PATCHED_BIN = os.path.join(FW_DIR, "images", "L010F8_patched_uart_tele.bin")


def find_arm_tool(name: str) -> str:
    tc_root = os.path.join(FW_DIR, "toolchain")
    if os.path.isdir(tc_root):
        for root, _, files in os.walk(tc_root):
            if name in files:
                return os.path.join(root, name)
    for cand in (name, name.removesuffix(".exe")):
        found = shutil.which(cand)
        if found:
            return found
    raise FileNotFoundError(f"Could not locate {name}; install arm-none-eabi-gcc or put it in PATH")


def encode_thumb_bl(src_addr: int, dst_addr: int) -> bytes:
    """Encode ARMv6-M 32-bit BL instruction from src_addr to dst_addr."""
    offset = dst_addr - (src_addr + 4)
    assert -(1 << 24) <= offset < (1 << 24) and (offset & 1) == 0
    s = (offset >> 24) & 1
    i1 = (offset >> 23) & 1
    i2 = (offset >> 22) & 1
    j1 = (~i1 ^ s) & 1
    j2 = (~i2 ^ s) & 1
    imm10 = (offset >> 12) & 0x3FF
    imm11 = (offset >> 1) & 0x7FF
    hw1 = 0xF000 | (s << 10) | imm10
    hw2 = 0xD000 | (j1 << 13) | (j2 << 11) | imm11
    return struct.pack("<HH", hw1, hw2)


def main():
    gcc = find_arm_tool("arm-none-eabi-gcc.exe")
    objcopy = find_arm_tool("arm-none-eabi-objcopy.exe")
    hook_c = os.path.join(HOOK_DIR, "uart_tele_hook.c")
    hook_ld = os.path.join(HOOK_DIR, "CW32L010_HOOK.ld")
    hook_elf = os.path.join(HOOK_DIR, "hook.elf")
    hook_bin = os.path.join(HOOK_DIR, "hook.bin")

    cmd = [
        gcc, "-mcpu=cortex-m0plus", "-mthumb", "-Os", "-Wall", "-Wextra",
        "-nostdlib", "-ffreestanding",
        f"-I{SDK}", f"-I{SDK}/.cmsis/include", f"-I{SDK}/lib/inc",
        f"-T{hook_ld}", "-Wl,--no-warn-rwx-segments",
        hook_c, "-lgcc", "-o", hook_elf,
    ]
    subprocess.check_call(cmd)
    subprocess.check_call([objcopy, "-O", "binary", hook_elf, hook_bin])

    hook_bytes = open(hook_bin, "rb").read()
    print(f"Compiled hook size: {len(hook_bytes)} bytes")
    assert 0 < len(hook_bytes) <= 0x3600

    stock = bytearray(open(STOCK_BIN, "rb").read())
    assert len(stock) == 65536
    # Verify exact stock instructions before patching!
    exp_bf68 = encode_thumb_bl(0xA638, 0xBF68)
    exp_8898 = encode_thumb_bl(0xA64E, 0x8898)
    assert stock[0xA638:0xA63C] == exp_bf68, f"Unexpected bytes at 0xA638: {stock[0xA638:0xA63C].hex()}"
    assert stock[0xA64E:0xA652] == exp_8898, f"Unexpected bytes at 0xA64E: {stock[0xA64E:0xA652].hex()}"
    assert all(x == 0xFF for x in stock[0xC800:0xC800 + len(hook_bytes)]), "Target hook area not blank!"

    # Apply surgical patches:
    # 1) At 0xA638: call 0x6EF8 (Battery float update only) instead of 0xBF68 (Wi-Fi pin shutoff)
    stock[0xA638:0xA63C] = encode_thumb_bl(0xA638, 0x6EF8)
    # 2) At 0xA64E: call 0xC800 (our hook -> runs 0x8898 + UART1 init + 50Hz full telemetry)
    stock[0xA64E:0xA652] = encode_thumb_bl(0xA64E, 0xC800)
    # 3) Embed compiled telemetry hook at 0xC800
    stock[0xC800:0xC800 + len(hook_bytes)] = hook_bytes

    with open(PATCHED_BIN, "wb") as f:
        f.write(stock)
    h = hashlib.sha256(stock).hexdigest()
    print(f"Wrote patched firmware -> {PATCHED_BIN} (SHA256={h})")


if __name__ == "__main__":
    main()
