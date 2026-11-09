#!/usr/bin/env python3
import hashlib
import json
from pathlib import Path
root = Path(__file__).resolve().parents[1]
entries = json.loads((root / "SOURCE_MANIFEST.json").read_text(encoding="utf-8"))
for entry in entries:
    data = (root / entry["file"]).read_bytes()
    assert len(data) == entry["bytes"], entry["file"]
    assert hashlib.sha256(data).hexdigest() == entry["sha256"], entry["file"]
print("PASS: %d original project source files verified." % len(entries))
