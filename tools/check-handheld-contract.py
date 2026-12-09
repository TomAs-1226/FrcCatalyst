#!/usr/bin/env python3
"""Check that the library still publishes every NetworkTables name the Catalyst Linux handheld reads.

    python tools/check-handheld-contract.py

The names, and the file that publishes each, are the table in docs/advanced/catalyst-linux.md: the
page is the contract and this reads it, so the two cannot drift apart. A key passes when its file
still has its last segment as a string literal, quoted on its own or at the end of a path
("Connected", "Software/RobotCodeVersion"). That catches a rename or a removal of the name the
handheld matches on; it does not prove the value is published at run time, which the library's own
tests cover. Exit 1 lists each key that failed.
"""

import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAGE = os.path.join(ROOT, "docs", "advanced", "catalyst-linux.md")
SOURCES = os.path.join(ROOT, "src", "main", "java", "frc", "lib", "catalyst")

ROW = re.compile(r"^\|\s*`([^`]+)`\s*\|\s*`([^`]+\.java)`\s*\|")


def contract(page=PAGE):
    """(key, publisher file) for each row of the NetworkTables table."""
    with open(page, encoding="utf-8") as f:
        return [m.groups() for m in (ROW.match(line) for line in f) if m]


def check(rows, sources=SOURCES):
    """The rows that fail, each with why."""
    failures = []
    for key, rel in rows:
        path = os.path.join(sources, rel)
        try:
            with open(path, encoding="utf-8") as f:
                text = f.read()
        except OSError:
            failures.append((key, "%s does not exist" % rel))
            continue
        last = key.rstrip("/").split("/")[-1]
        if last.startswith("<"):
            failures.append((key, "a key must end in a fixed name"))
            continue
        if not re.search(r'["/]%s"' % re.escape(last), text):
            failures.append((key, '%s no longer has "%s"' % (rel, last)))
    return failures


def main():
    rows = contract()
    if len(rows) < 10:
        print("found only %d keys in %s: has the table's layout changed?" % (len(rows), PAGE))
        return 1
    failures = check(rows)
    for key, why in failures:
        print("MISSING  /Catalyst/%s  (%s)" % (key, why))
    print("%d of %d handheld keys still published" % (len(rows) - len(failures), len(rows)))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
