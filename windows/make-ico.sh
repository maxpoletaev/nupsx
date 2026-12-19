#!/usr/bin/env bash
set -euo pipefail

src="${1:?usage: make-ico.sh <source.png> [output.ico]}"
out="${2:-nupsx.ico}"

tmpdir="$(mktemp -d)"
trap 'rm -rf "$tmpdir"' EXIT

sizes=(16 24 32 48 64 128 256)
for s in "${sizes[@]}"; do
    sips -z "$s" "$s" "$src" --out "$tmpdir/icon_${s}.png" >/dev/null
done

python3 - "$tmpdir" "$out" "${sizes[@]}" <<'EOF'
import os, struct, sys

tmpdir, out_path, *size_args = sys.argv[1:]
sizes = [int(s) for s in size_args]
images = []
for s in sizes:
    with open(os.path.join(tmpdir, f"icon_{s}.png"), "rb") as f:
        images.append((s, f.read()))

header = struct.pack("<HHH", 0, 1, len(images))
offset = 6 + 16 * len(images)
entries = bytearray()
body = bytearray()

for s, data in images:
    dim = 0 if s >= 256 else s
    entries += struct.pack("<BBBBHHII", dim, dim, 0, 0, 1, 32, len(data), offset)
    body += data
    offset += len(data)

with open(out_path, "wb") as f:
    f.write(header)
    f.write(entries)
    f.write(body)
EOF
