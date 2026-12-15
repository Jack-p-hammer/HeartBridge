"""Turn a firmware .elf into a raw .bin, like `arm-none-eabi-objcopy -O binary`. Usage:

    python elf_to_bin.py -O binary firmware.elf firmware.bin

Takes the same arguments as objcopy, so PlatformIO can call it in objcopy's place (see use_elf_to_bin.py). Each
loadable segment's file bytes go at its load address, measured from the lowest one, with any gaps filled with 0xFF
(erased flash). Only 32-bit little-endian ELF files, which is what arm-none-eabi-gcc builds.
"""
import struct
import sys

PT_LOAD = 1
GAP_FILL = 0xFF


def elf_to_bin(elf_path: str, bin_path: str) -> None:
    with open(elf_path, "rb") as elf_file:
        elf = elf_file.read()
    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        raise ValueError(f"{elf_path} isn't a 32-bit little-endian ELF file")

    program_header_offset: int = struct.unpack_from("<I", elf, 0x1C)[0]
    program_header_size, program_header_count = struct.unpack_from("<HH", elf, 0x2A)

    # (load address, bytes) of each loadable segment with bytes in the file
    segments: list[tuple[int, bytes]] = []
    for index in range(program_header_count):
        header = program_header_offset + index * program_header_size
        p_type, p_offset, _, p_paddr, p_filesz = struct.unpack_from("<IIIII", elf, header)
        if p_type == PT_LOAD and p_filesz > 0:
            segments.append((p_paddr, elf[p_offset:p_offset + p_filesz]))
    if not segments:
        raise ValueError(f"{elf_path} has no loadable segments")

    start: int = min(address for address, _ in segments)
    end: int = max(address + len(data) for address, data in segments)
    image = bytearray([GAP_FILL]) * (end - start)
    for address, data in segments:
        image[address - start:address - start + len(data)] = data

    with open(bin_path, "wb") as bin_file:
        bin_file.write(image)


if __name__ == "__main__":
    if len(sys.argv) != 5 or sys.argv[1:3] != ["-O", "binary"]:
        sys.exit("Usage: python elf_to_bin.py -O binary firmware.elf firmware.bin")
    elf_to_bin(sys.argv[3], sys.argv[4])
