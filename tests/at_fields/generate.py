"""Extract the real AT string assignments without running I/O or setting the RTC."""
from pathlib import Path
import re
import sys

source = (Path(__file__).resolve().parents[2] / "src/handleATCommand.cpp").read_text()
pattern = re.compile(
    r'cmd\.startsWith\("([^"]+=)"\)\)\s*\{\s*'
    r'(cmd\.remove\(0, [^;]+;\s*cmd\.replace\([^;]+;)\s*'
    r'(?:char strTime\[20\];\s*)?'
    r'((?:memset\(config\.\w+, 0, sizeof\(config\.\w+\)\);\s*)?str[nl]cpy\(([^,]+), cmd.c_str\(\), sizeof\(\4\)\);)'
)
rows = pattern.findall(source)
assert len(rows) == 62 and len(set(row[3] for row in rows)) == 62
assert len(rows) == len(re.findall(r'\bstr[nl]cpy\(', source))
with Path(sys.argv[1]).open('w') as out:
    for prefix, parse, copy, dest in rows:
        print(f'check("{prefix}", {dest}, [](String cmd) {{', file=out)
        print(parse, copy, '});', sep='\n', file=out)
