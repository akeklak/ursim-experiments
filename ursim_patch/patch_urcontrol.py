#!/usr/bin/env python3
"""Hash-locked, reversible URSim 5.25.2 URControl patch experiments.

This tool deliberately supports one URSim build and writes a new output file.
It never edits the source in place. The current-limit probe redirects the
simulator's target-current snapshot to its six current-limit values; it exists
only to prove which native observer consumes the simulated current pair.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import struct
from pathlib import Path


EXPECTED_SHA256 = "ff8a793ae5e73113a5f16dd281686107e75568dec2e1c042a85fdde3484cf5a5"
EXPECTED_SIZE = 45_000_000  # Coarse second guard; exact identity is the SHA-256.

# VA 0x08689733 copies RealRobotDeviceSim +0x4f0 to +0x520 in three
# 16-byte moves. Redirect only the three source displacements to +0x550,
# +0x560, and +0x570. Instruction lengths and all control flow stay intact.
CURRENT_LIMIT_PROBE_PATCHES = (
    (0x00642737, bytes.fromhex("f0 04 00 00"), bytes.fromhex("50 05 00 00")),
    (0x00642755, bytes.fromhex("00 05 00 00"), bytes.fromhex("60 05 00 00")),
    (0x00642764, bytes.fromhex("10 05 00 00"), bytes.fromhex("70 05 00 00")),
)

EXEC_SEGMENT_FILESZ_OFFSET = 0x104
EXEC_SEGMENT_MEMSZ_OFFSET = 0x108
EXEC_SEGMENT_OLD_SIZE = 0x02183604
EXEC_SEGMENT_EXTENDED_SIZE = 0x02184000
CLOCK_CALL_FILE_OFFSET = 0x00642772
CLOCK_CALL_VA = 0x08689772
CLOCK_GETTIME_PLT_VA = 0x08055510
CODE_CAVE_FILE_OFFSET = 0x02191610
CODE_CAVE_VA = 0x0A1D8610


def relative_call(source_va: int, target_va: int) -> bytes:
    return b"\xe8" + struct.pack("<i", target_va - (source_va + 5))


def current_residual_cave(residual: float = 0.20) -> bytes:
    """Preserve clock_gettime(), then add a small residual to measured J6 current."""
    code = bytearray()
    code += bytes.fromhex("ff 74 24 08")  # push original timespec pointer
    code += bytes.fromhex("ff 74 24 08")  # push original clock id
    code += relative_call(CODE_CAVE_VA + len(code), CLOCK_GETTIME_PLT_VA)
    code += bytes.fromhex("83 c4 08")  # discard duplicate call arguments
    code += bytes.fromhex("dd 83 48 05 00 00")  # fld qword [ebx + 0x548]
    constant_va = CODE_CAVE_VA + 40
    code += bytes.fromhex("dc 05") + struct.pack("<I", constant_va)  # fadd qword [constant]
    code += bytes.fromhex("dd 9b 48 05 00 00")  # fstp qword [ebx + 0x548]
    code += b"\xc3"
    code += b"\x90" * (40 - len(code))
    code += struct.pack("<d", residual)
    return bytes(code)


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--mode",
        choices=("current-limit-probe", "current-residual-probe"),
        default="current-residual-probe",
    )
    args = parser.parse_args()

    source = args.source.resolve()
    output = args.output.resolve()
    if source == output:
        parser.error("source and output must differ; in-place patching is forbidden")

    data = bytearray(source.read_bytes())
    digest = sha256(data)
    if digest != EXPECTED_SHA256 or len(data) < EXPECTED_SIZE:
        parser.error(
            "refusing unknown binary: expected URSim 5.25.2 "
            f"{EXPECTED_SHA256}, got {digest} ({len(data)} bytes)"
        )

    patches: list[tuple[int, bytes, bytes]]
    if args.mode == "current-limit-probe":
        patches = list(CURRENT_LIMIT_PROBE_PATCHES)
    else:
        cave = current_residual_cave()
        patches = [
            (
                EXEC_SEGMENT_FILESZ_OFFSET,
                struct.pack("<I", EXEC_SEGMENT_OLD_SIZE),
                struct.pack("<I", EXEC_SEGMENT_EXTENDED_SIZE),
            ),
            (
                EXEC_SEGMENT_MEMSZ_OFFSET,
                struct.pack("<I", EXEC_SEGMENT_OLD_SIZE),
                struct.pack("<I", EXEC_SEGMENT_EXTENDED_SIZE),
            ),
            (
                CLOCK_CALL_FILE_OFFSET,
                relative_call(CLOCK_CALL_VA, CLOCK_GETTIME_PLT_VA),
                relative_call(CLOCK_CALL_VA, CODE_CAVE_VA),
            ),
            (CODE_CAVE_FILE_OFFSET, b"\x00" * len(cave), cave),
        ]

    for offset, expected, replacement in patches:
        actual = bytes(data[offset : offset + len(expected)])
        if actual != expected:
            parser.error(
                f"patch preimage mismatch at file offset {offset:#x}: "
                f"expected {expected.hex()}, got {actual.hex()}"
            )
        data[offset : offset + len(expected)] = replacement

    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(data)
    os.chmod(output, source.stat().st_mode & 0o777)
    print(f"source_sha256={digest}")
    print(f"patched_sha256={sha256(data)}")
    print(f"output={output}")
    print("scope=URSim 5.25.2 -r only; never deploy to a physical controller")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
