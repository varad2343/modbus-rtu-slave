#!/usr/bin/env python3
"""Deliberately inject known bugs and confirm the test suite catches each one.

Each mutant is a copy of the sources under build/mutants/<name>/ with one
exact text replacement applied (the tracked sources are never modified).
A mutant counts as caught only if it compiles and the test binary then
reports at least one failing check.

    python tools/mutation_check.py
"""
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import run_tests  # noqa: E402

run_tests.VERBOSE = False

MUTANTS = [
    ("crc_byte_order",
     "src/mb_slave.c",
     "    resp[pdu_len + 1u] = (uint8_t)(crc & 0xFFu); /* CRC low byte first */\n"
     "    resp[pdu_len + 2u] = (uint8_t)(crc >> 8);",
     "    resp[pdu_len + 1u] = (uint8_t)(crc >> 8);\n"
     "    resp[pdu_len + 2u] = (uint8_t)(crc & 0xFFu);",
     "response CRC sent high byte first"),
    ("crc_table_entry",
     "src/mb_crc.c",
     "0x0000, 0xC0C1, 0xC181,",
     "0x0000, 0xC0C0, 0xC181,",
     "one wrong entry in the CRC lookup table"),
    ("fc16_bytecount_unchecked",
     "src/mb_slave.c",
     "byte_count != (uint16_t)(qty * 2u) ||",
     "",
     "FC16 byte-count field not compared with 2 x quantity"),
    ("range_off_by_one",
     "src/mb_slave.c",
     "(hi <= (uint32_t)base + (uint32_t)count)",
     "(hi <= (uint32_t)base + (uint32_t)count + 1u)",
     "register range check allows one register past the end"),
    ("t15_ignored",
     "src/mb_slave.c",
     "if (silence > s->t15_us || s->state == MB_STATE_CONTROL_WAIT) {",
     "if (s->state == MB_STATE_CONTROL_WAIT) {",
     "inter-character t1.5 gap not checked in the RX path"),
    ("broadcast_replies",
     "src/mb_slave.c",
     "    if (bcast) {\n        return 0; /* broadcast: action done (if valid), never reply */",
     "    if (0) {\n        return 0; /* broadcast: action done (if valid), never reply */",
     "slave answers broadcast requests"),
    ("exception_order",
     "src/mb_slave.c",
     "    if (qty < 1u || qty > MB_MAX_READ_QTY) {\n"
     "        *ex = MB_EX_ILLEGAL_DATA_VALUE;\n"
     "        return 0;\n"
     "    }\n"
     "    if (!range_ok(start, qty, base, count)) {\n"
     "        *ex = MB_EX_ILLEGAL_DATA_ADDRESS;\n"
     "        return 0;\n"
     "    }",
     "    if (!range_ok(start, qty, base, count)) {\n"
     "        *ex = MB_EX_ILLEGAL_DATA_ADDRESS;\n"
     "        return 0;\n"
     "    }\n"
     "    if (qty < 1u || qty > MB_MAX_READ_QTY) {\n"
     "        *ex = MB_EX_ILLEGAL_DATA_VALUE;\n"
     "        return 0;\n"
     "    }",
     "FC03/04 check address before quantity (02 instead of 03)"),
    ("timer_wrap_signed",
     "src/mb_slave.c",
     "    silence = now - s->last_rx_us;",
     "    silence = (now >= s->last_rx_us) ? (now - s->last_rx_us) : 0u;",
     "poll() silence computation breaks when the us timer wraps"),
]


def make_copy(dst):
    if dst.exists():
        shutil.rmtree(dst)
    for d in ("include", "src", "tests", "port"):
        shutil.copytree(ROOT / d, dst / d)


def main():
    base = ROOT / "build" / "mutants"
    results = []
    ok = True

    print("baseline (no mutation)")
    bdir = base / "_baseline"
    make_copy(bdir)
    exe = run_tests.build_host(bdir, bdir / "out")
    if exe is None or subprocess.run([str(exe)], capture_output=True).returncode != 0:
        print("ERROR: unmutated sources do not pass; aborting")
        return 1

    for name, rel, old, new, desc in MUTANTS:
        mdir = base / name
        make_copy(mdir)
        path = mdir / rel
        text = path.read_text()
        n = text.count(old)
        if n != 1:
            print(f"ERROR: mutant {name}: pattern found {n} times (need exactly 1)")
            ok = False
            results.append((name, desc, "PATTERN", ""))
            continue
        path.write_text(text.replace(old, new))
        exe = run_tests.build_host(mdir, mdir / "out")
        if exe is None:
            results.append((name, desc, "NO-BUILD", ""))
            ok = False
            continue
        proc = subprocess.run([str(exe)], capture_output=True, text=True)
        failed = sorted({ln.split()[1] for ln in proc.stdout.splitlines()
                         if ln.startswith("  FAIL")})
        caught = proc.returncode != 0 and len(failed) > 0
        results.append((name, desc, "CAUGHT" if caught else "SURVIVED", ", ".join(failed)))
        if not caught:
            ok = False

    print(f"\n{'mutant':26s} {'result':9s} caught by")
    print("-" * 78)
    for name, desc, res, by in results:
        print(f"{name:26s} {res:9s} {by}")
        print(f"{'':26s} ({desc})")
    n_caught = sum(1 for r in results if r[2] == "CAUGHT")
    print(f"\n{n_caught}/{len(results)} injected bugs caught")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
