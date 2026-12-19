#!/bin/sh
# Requires Python 3 and a host libc with strlcpy (e.g. glibc 2.38+).
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 - "$tmp" <<'PY'
from pathlib import Path
import re, sys
out = Path(sys.argv[1])
src = Path('../../src/webservice.cpp').read_text()
fields = Path('../../include/config.h').read_text()
pairs = [('myCall', 'igate_mycall'), ('igateObject', 'igate_object'),
         ('myCall', 'digi_mycall'), ('Object', 'wx_object'),
         ('myCall', 'wx_mycall'), ('myCall', 'tlm0_mycall'),
         ('myCall', 'trk_mycall'), ('trackerObject', 'trk_item')]
blocks = re.findall(r'^\t{3}if \(request->argName\(i\) == "(?:myCall|igateObject|Object|trackerObject)"\)\n.*?^\t{3}\}', src, re.M | re.S)
assert len(blocks) == len(pairs)
for (_, field), block in zip(pairs, blocks):
    if f"strlcpy(config.{field}, name.c_str(), sizeof(config.{field}))" not in block:
        sys.exit(f"{field}: missing destination-sized copy")
code = []
for (arg, field), block in zip(pairs, blocks):
    assert f'"{arg}"' in block and f'config.{field}' in block
    decl = re.search(r'char\s+' + field + r'\[\d+\]', fields).group()
    code.append('{\nstruct { ' + decl + '; } config{};')
    code.append(f'check("{field}", config.{field}, "{arg}", [&](Request *request) {{')
    code.extend(['int i = 0;', block, '});', '}'])
(out / 'fields.inc').write_text('\n'.join(code))
PY
"${CXX:-c++}" -std=c++17 -Os -Wall -Wextra -Werror -I"$tmp" test.cpp -o "$tmp/check"
"$tmp/check"
