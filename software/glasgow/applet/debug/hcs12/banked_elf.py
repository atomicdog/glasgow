"""Build a banked m68hc12 ELF from an S12P flash dump, so GDB debugs it in banked mode.

GDB's m68hc12 support only enables memory banking (32-bit addresses, PC = PPAGE:PC) when the
executable's ELF header carries E_M68HC12_BANKS. In that mode the 0x8000..0xBFFF window at page P
is the address 0x1000000 + (P << 14) + (pc - 0x8000), i.e. 0x1000000 + the 18-bit global address,
which is the address space the ``debug-hcs12`` GDB server understands. A dump on its own has no
ELF header, so this wraps it in one: the unpaged flash windows at their local addresses and every
page at its banked address, plus an optional symbol table.

Usage: ``python -m glasgow.applet.debug.hcs12.banked_elf DUMP.S19 OUT.elf [--symbols FILE]``,
then ``file OUT.elf`` in m68hc11-elf-gdb before ``target remote``. Needs a GDB with two
m68hc11-tdep.c fixes for banked mode (``use_page_register()`` returning the page-register flag,
and ``M68HC12_NUM_PSEUDO_REGS`` counting the banked PC).
"""

import argparse
import struct
import sys

EM_68HC12        = 53
E_M68HC12_BANKS  = 0x04
EF_M68HCS12_MACH = 0x20

SHT_PROGBITS, SHT_SYMTAB, SHT_STRTAB = 1, 2, 3
SHF_ALLOC, SHF_EXECINSTR = 0x2, 0x4
PT_LOAD, PF_X, PF_R = 1, 1, 4
STB_GLOBAL, STT_FUNC, STT_NOTYPE = 1, 2, 0

BANKED_BASE = 0x1000000 # GDB_BANKED_BASE in the applet


def load_srec(path):
    memory = {}
    for line in open(path):
        line = line.strip()
        if not line.startswith("S") or line[1] not in "123":
            continue
        count = int(line[2:4], 16)
        record = bytes.fromhex(line[4:4 + 2 * count])
        width = {"1": 2, "2": 3, "3": 4}[line[1]]
        address = int.from_bytes(record[:width], "big")
        for offset, byte in enumerate(record[width:-1]):
            memory[address + offset] = byte
    return memory


def regions(memory, first_page, last_page):
    """(name, GDB address, bytes) for every window GDB can see."""
    def span(start, length):
        return bytes(memory.get(start + i, 0xFF) for i in range(length))
    out = [
        # Unpaged windows, at their local addresses (MC9S12P128RMV1 Table 1-3).
        ("flash_1400", 0x1400, span(0x31400, 0x1400)),
        ("flash_4000", 0x4000, span(0x34000, 0x4000)),
        ("flash_c000", 0xC000, span(0x3C000, 0x4000)),
    ]
    for page in range(first_page, last_page + 1):
        out.append((f"ppage_{page:02x}", BANKED_BASE + (page << 14), span(page << 14, 0x4000)))
    return out


def load_symbols(path):
    symbols = []
    for line in open(path):
        line = line.split("#", 1)[0].split()
        if len(line) >= 2:
            symbols.append((line[0], int(line[1], 0)))
    return symbols


def build_elf(sections, symbols, entry):
    """Return an ELF32 big-endian m68hc12 executable flagged for banked addressing.

    ``sections`` are ``(name, address, data)`` in GDB addresses, each becoming a read-only code
    section with its own PT_LOAD segment; ``symbols`` are ``(name, address)`` pairs.
    """
    shstr = bytearray(b"\0")

    def shname(name):
        offset = len(shstr)
        shstr.extend(name.encode() + b"\0")
        return offset

    def append(blob):
        offset = data_offset + len(blobs)
        blobs.extend(blob)
        return offset

    ehsize, phentsize, shentsize = 52, 32, 40
    phnum = len(sections)
    data_offset = ehsize + phnum * phentsize
    blobs, headers, phdrs = bytearray(), [], []
    for name, address, data in sections:
        offset = append(data)
        headers.append((shname("." + name), SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR,
                        address, offset, len(data), 0, 0, 1, 0))
        phdrs.append((PT_LOAD, offset, address, address, len(data), len(data), PF_R | PF_X, 1))

    def section_of(address):
        for index, (_, start, data) in enumerate(sections):
            if start <= address < start + len(data):
                return index + 1
        return 0xFFF1 # SHN_ABS

    strtab = bytearray(b"\0")
    symtab = bytearray(bytes(16))
    for name, address in symbols:
        offset = len(strtab)
        strtab.extend(name.encode() + b"\0")
        shndx = section_of(address)
        kind = STT_FUNC if shndx != 0xFFF1 else STT_NOTYPE
        symtab.extend(struct.pack(">IIIBBH", offset, address, 0, (STB_GLOBAL << 4) | kind, 0,
                                  shndx))
    symtab_index = len(sections) + 1
    offset = append(symtab)
    headers.append((shname(".symtab"), SHT_SYMTAB, 0, 0, offset, len(symtab),
                    symtab_index + 1, 1, 4, 16))
    offset = append(strtab)
    headers.append((shname(".strtab"), SHT_STRTAB, 0, 0, offset, len(strtab), 0, 0, 1, 0))
    shstrndx = len(headers) + 1
    shname_off = shname(".shstrtab")
    offset = append(shstr)
    headers.append((shname_off, SHT_STRTAB, 0, 0, offset, len(shstr), 0, 0, 1, 0))
    while (data_offset + len(blobs)) % 4:
        blobs.append(0)
    shoff = data_offset + len(blobs)

    elf = bytearray(b"\x7fELF" + bytes([1, 2, 1, 0]) + bytes(8)) # ELF32, big-endian, v1
    elf += struct.pack(">HHIIIIIHHHHHH", 2, EM_68HC12, 1, entry, ehsize, shoff,
                       E_M68HC12_BANKS | EF_M68HCS12_MACH, ehsize, phentsize, phnum,
                       shentsize, len(headers) + 1, shstrndx)
    for phdr in phdrs:
        elf += struct.pack(">IIIIIIII", *phdr)
    elf += blobs
    elf += bytes(shentsize)
    for header in headers:
        elf += struct.pack(">IIIIIIIIII", *header)
    return bytes(elf)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("dump", help="P-flash dump, Motorola S-records with global addresses")
    parser.add_argument("output", help="ELF file to write")
    parser.add_argument("--symbols", help="file of `NAME ADDRESS` lines (GDB addresses)")
    parser.add_argument("--first-page", type=lambda v: int(v, 0), default=0x08,
                        help="lowest implemented PPAGE (default: 0x08, MC9S12P128)")
    args = parser.parse_args()

    memory = load_srec(args.dump)
    sections = regions(memory, args.first_page, 0x0F)
    entry = (memory.get(0x3FFFE, 0xFF) << 8) | memory.get(0x3FFFF, 0xFF)
    symbols = [("_reset", entry)]
    if args.symbols:
        symbols += load_symbols(args.symbols)
    with open(args.output, "wb") as file:
        file.write(build_elf(sections, symbols, entry))
    print(f"wrote {args.output}: {len(sections)} sections, {len(symbols)} symbols, "
          f"entry {entry:#06x}", file=sys.stderr)


if __name__ == "__main__":
    main()
