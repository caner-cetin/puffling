#!/usr/bin/env python3
"""Disassemble a Quake III VM file (.qvm) exactly as ioq3 decodes it.

The opcode table and operand widths come from ioq3's vm_local.h (opcode_t)
and vm_interpreted.c (VM_PrepareInterpreter).  Instructions are addressed
two ways, and the difference matters:

  * instruction index: what OP_JUMP, the branch opcodes and OP_CALL carry.
    The interpreter converts it through vm->instructionPointers[].
  * int_pc: the index into the expanded word image the interpreter runs.
    int_pc(instruction) = instruction index + all earlier operand words.

This tool prints both.  OP_CONST carries a raw word, so it is shown as an
int, as a float, and (for addresses past dataLength) as the literal string
it points at.  A CONST of a 4-byte float bit pattern is an immediate float,
which is how lcc pushes most float literals.

Usage:
    qvm_disasm.py FILE --verify
    qvm_disasm.py FILE --func 1234           # one function, by instruction index
    qvm_disasm.py FILE --at 1234 -n 80       # window
    qvm_disasm.py FILE --list-functions      # every ENTER reachable from a call
    qvm_disasm.py FILE --find-float 18.0     # CONST immediates and data slots
    qvm_disasm.py FILE --strings [SUBSTR]    # literal segment strings
    qvm_disasm.py FILE --callers 1234        # direct call sites of a function
"""

import argparse
import struct
import sys

VM_MAGIC = 0x12721444
VM_MAGIC_VER2 = 0x12721445

OPCODES = """
UNDEF IGNORE BREAK ENTER LEAVE CALL PUSH POP CONST LOCAL JUMP
EQ NE LTI LEI GTI GEI LTU LEU GTU GEU EQF NEF LTF LEF GTF GEF
LOAD1 LOAD2 LOAD4 STORE1 STORE2 STORE4 ARG BLOCK_COPY
SEX8 SEX16 NEGI ADD SUB DIVI DIVU MODI MODU MULI MULU
BAND BOR BXOR BCOM LSH RSHI RSHU NEGF ADDF SUBF DIVF MULF CVIF CVFI
""".split()

OP4 = set(
    "ENTER CONST LOCAL LEAVE EQ NE LTI LEI GTI GEI LTU LEU GTU GEU "
    "EQF NEF LTF LEF GTF GEF BLOCK_COPY".split()
)
BRANCHES = set(
    "EQ NE LTI LEI GTI GEI LTU LEU GTU GEU EQF NEF LTF LEF GTF GEF".split()
)
# Opcodes whose word on the operand stack is a function address pushed by
# the CONST right before the CALL.
FLOATS = struct.Struct("<f")


class Qvm:
    def __init__(self, path):
        raw = open(path, "rb").read()
        if len(raw) < 32:
            raise SystemExit("file too short")
        (magic, self.instruction_count, self.code_offset, self.code_length,
         self.data_offset, self.data_length, self.lit_length,
         self.bss_length) = struct.unpack("<8i", raw[:32])
        if magic not in (VM_MAGIC, VM_MAGIC_VER2):
            raise SystemExit("bad magic 0x%08x" % (magic & 0xFFFFFFFF))
        self.magic = magic
        self.raw = raw
        self.data = raw[self.data_offset:self.data_offset + self.data_length]
        lit_off = self.data_offset + self.data_length
        self.lit = raw[lit_off:lit_off + self.lit_length]
        self.image = self.data + self.lit
        self.code = raw[self.code_offset:self.code_offset + self.code_length]
        if len(self.code) != self.code_length:
            raise SystemExit("truncated code segment")
        self.decode()

    def decode(self):
        code = self.code
        self.insns = []           # (index, byte, opcode name, operand)
        self.index_to_byte = []   # instruction index -> code byte offset
        self.index_to_word = []   # instruction index -> int_pc
        self.byte_to_index = {}
        self.word_to_index = None
        pc = 0
        word = 0
        idx = 0
        n = self.instruction_count
        while idx < n:
            if pc >= len(code):
                raise SystemExit("ran past codeLength at instruction %d" % idx)
            start = pc
            opcode = code[pc]
            pc += 1
            operand = None
            words = 1
            name = OPCODES[opcode]
            if name in OP4:
                if pc + 4 > len(code):
                    raise SystemExit("truncated operand at instruction %d" % idx)
                operand = struct.unpack("<i", code[pc:pc + 4])[0]
                pc += 4
                words = 2
            elif name == "ARG":
                operand = code[pc]
                pc += 1
                words = 2
            self.insns.append((idx, start, name, operand))
            self.index_to_byte.append(start)
            self.index_to_word.append(word)
            self.byte_to_index[start] = idx
            word += words
            idx += 1
        self.code_bytes_used = pc
        self.padding = len(code) - pc
        self.padding_zero = self.padding >= 0 and not any(code[pc:])
        self.total_words = word
        self.word_to_index = {w: i for i, w in enumerate(self.index_to_word)}

    # -- data helpers -----------------------------------------------------
    def data_int(self, addr):
        addr &= 0xFFFF
        if addr + 4 <= len(self.image):
            return struct.unpack("<i", self.image[addr:addr + 4])[0]
        return None

    def data_float(self, addr):
        v = self.data_int(addr)
        if v is None:
            return None
        return struct.unpack("<f", struct.pack("<i", v))[0]

    def lit_string(self, addr):
        """Return the NUL-terminated string at a data address, if printable."""
        if addr < self.data_length or addr >= len(self.image):
            return None
        end = self.image.find(b"\x00", addr)
        if end < 0:
            return None
        raw = self.image[addr:end]
        if not raw or len(raw) > 120:
            return None
        try:
            s = raw.decode("ascii")
        except UnicodeDecodeError:
            return None
        if any(ord(c) < 32 or ord(c) > 126 for c in s):
            return None
        return s

    def is_function(self, index):
        return 0 <= index < len(self.insns) and self.insns[index][2] == "ENTER"

    def call_target(self, index):
        """Direct call target of the instruction at index, if statically known."""
        if self.insns[index][2] != "CALL" or index == 0:
            return None
        prev = self.insns[index - 1]
        if prev[2] != "CONST":
            return None
        v = prev[3]
        if self.is_function(v):
            return v
        return None

    def functions(self):
        """Every instruction that is a call target, plus instruction 0."""
        found = {0}
        for i, insn in enumerate(self.insns):
            t = self.call_target(i)
            if t is not None:
                found.add(t)
        return sorted(found)

    # -- formatting -------------------------------------------------------
    def operand_text(self, name, operand, index):
        if operand is None:
            return ""
        if name == "CONST":
            f = FLOATS.unpack(struct.pack("<i", operand))[0]
            parts = ["0x%08x" % (operand & 0xFFFFFFFF), "%d" % operand]
            if f == f and abs(f) < 1e30 and f != 0.0:  # not NaN/inf
                parts.append("f:%g" % f)
            s = self.lit_string(operand)
            if s is not None:
                parts.append('"%s"' % s)
            return " ".join(parts)
        if name in BRANCHES:
            target = operand
            if 0 <= target < len(self.insns):
                return "%d (byte %d, word %d, op %s)" % (
                    target, self.index_to_byte[target],
                    self.index_to_word[target], self.insns[target][2])
            return "%d (out of range)" % target
        if name == "JUMP":
            return "%d" % operand
        return "%d" % operand

    def line(self, index, show_bytes=True):
        idx, start, name, operand = self.insns[index]
        text = "%6d b=%-6d w=%-6d %-6s %s" % (
            idx, start, self.index_to_word[idx], name,
            self.operand_text(name, operand, idx))
        if name == "CALL":
            t = self.call_target(idx)
            if t is not None:
                text += "  -> fn@%d" % t
            elif idx and self.insns[idx - 1][2] == "CONST" and \
                    self.insns[idx - 1][3] < 0:
                text += "  -> syscall %d" % (-1 - self.insns[idx - 1][3])
        return text.rstrip()

    def func_name_hint(self, index):
        if index == 0:
            return "vmMain"
        return "fn_%d" % index


def cmd_verify(q):
    print("magic            0x%08x" % q.magic)
    print("instructionCount %d" % q.instruction_count)
    print("codeOffset       %d" % q.code_offset)
    print("codeLength       %d" % q.code_length)
    print("dataOffset       %d" % q.data_offset)
    print("dataLength       %d" % q.data_length)
    print("litLength        %d" % q.lit_length)
    print("bssLength        %d" % q.bss_length)
    print("decoded          %d instructions, %d bytes (codeLength %d)"
          % (len(q.insns), q.code_bytes_used, q.code_length))
    if q.padding:
        print("trailing         %d byte(s), %s"
              % (q.padding, "zero padding" if q.padding_zero else "NOT padding"))
    print("word image       %d words (%d bytes)" % (q.total_words, q.total_words * 4))
    ok = (len(q.insns) == q.instruction_count
          and q.code_bytes_used + (q.padding if q.padding_zero else 0)
          == q.code_length)
    print("VERIFY           %s" % ("ok" if ok else "MISMATCH"))
    return 0 if ok else 1


def cmd_func(q, index, count):
    if not 0 <= index < len(q.insns):
        raise SystemExit("no instruction %d" % index)
    end = index + count if count else len(q.insns)
    for i in range(index, end):
        print(q.line(i))
        if count == 0 and q.insns[i][2] == "LEAVE":
            # A LEAVE whose frame matches the ENTER frame ends the function;
            # keep going only until the next instruction that is not a jump.
            frame = q.insns[index][3]
            if q.insns[i][3] == frame:
                nxt = q.insns[i + 1] if i + 1 < len(q.insns) else None
                if nxt is None or nxt[2] in ("ENTER", "CONST"):
                    break
    return 0


def cmd_list_functions(q):
    fns = q.functions()
    print("%d direct call targets (ENTER)" % sum(1 for f in fns if q.is_function(f)))
    for f in fns:
        if not q.is_function(f):
            print("%6d not-ENTER" % f)
            continue
        frame = q.insns[f][3]
        # count direct calls inside
        calls = []
        for i in range(f + 1, len(q.insns)):
            if q.insns[i][2] == "ENTER":
                break
            t = q.call_target(i)
            if t is not None:
                calls.append(t)
        floats = sorted({FLOATS.unpack(struct.pack("<i", ins[3]))[0]
                         for ins in q.insns[f + 1:f + 400]
                         if ins[2] == "CONST" and ins[3] >= 0})
        print("%6d frame=%-5d calls=%-3d %s" % (f, frame, len(calls),
                                               q.func_name_hint(f)))
    return 0


def cmd_find_float(q, value, limit):
    bits = struct.unpack("<I", struct.pack("<f", value))[0]
    packed = struct.pack("<I", bits)
    hits = []
    start = 0
    while True:
        i = q.image.find(packed, start)
        if i < 0:
            break
        hits.append(("data" if i < q.data_length else "lit", i))
        start = i + 1
    # code immediates: CONST operands
    code_hits = []
    for idx, byte, name, operand in q.insns:
        if name == "CONST" and operand is not None and \
                (operand & 0xFFFFFFFF) == bits:
            code_hits.append(idx)
    print("float %g bits 0x%08x" % (value, bits))
    for kind, off in hits:
        print("  %s slot at %d" % (kind, off))
    for idx in code_hits[:limit]:
        print("  CONST immediate at instruction %d (byte %d): %s"
              % (idx, q.index_to_byte[idx], q.line(idx)))
    print("  %d data/lit slots, %d code immediates"
          % (len(hits), len(code_hits)))
    return 0


def cmd_strings(q, needle):
    seen = {}
    i = 0
    lit = q.lit
    while i < len(lit):
        j = lit.find(b"\x00", i)
        if j < 0:
            break
        raw = lit[i:j]
        if raw and all(32 <= c <= 126 for c in raw):
            s = raw.decode("ascii")
            if needle is None or needle.lower() in s.lower():
                seen[i + q.data_length] = s
        i = j + 1
    for addr in sorted(seen):
        print("%6d  %s" % (addr, seen[addr]))
    return 0


def cmd_callers(q, target):
    for i, insn in enumerate(q.insns):
        if q.call_target(i) == target:
            print(q.line(i))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--verify", action="store_true")
    ap.add_argument("--func", type=int)
    ap.add_argument("--at", type=int)
    ap.add_argument("--count", "-n", type=int, default=0)
    ap.add_argument("--list-functions", action="store_true")
    ap.add_argument("--find-float", type=float)
    ap.add_argument("--strings", nargs="?", const="", default=None)
    ap.add_argument("--callers", type=int)
    ap.add_argument("--limit", type=int, default=20)
    args = ap.parse_args()

    q = Qvm(args.file)
    if args.verify:
        return cmd_verify(q)
    if args.find_float is not None:
        return cmd_find_float(q, args.find_float, args.limit)
    if args.strings is not None:
        return cmd_strings(q, args.strings or None)
    if args.list_functions:
        return cmd_list_functions(q)
    if args.callers is not None:
        return cmd_callers(q, args.callers)
    if args.func is not None:
        return cmd_func(q, args.func, args.count)
    if args.at is not None:
        n = args.count or 40
        for i in range(args.at, min(args.at + n, len(q.insns))):
            print(q.line(i))
        return 0
    print(__doc__)
    return 0


if __name__ == "__main__":
    sys.exit(main())
