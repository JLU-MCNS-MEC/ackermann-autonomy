"""Render local shortcuts without enabling services or modifying the desktop."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
if not re.fullmatch(r'[\w/.-]+',str(root)):
    raise SystemExit('Use a simple directory path without spaces or shell metacharacters.')
out = root/'desktop/generated'
out.mkdir(exist_ok=True)
for source in sorted((root/'desktop').glob('*.in')):
    target = out/source.stem
    target.write_text(source.read_text().replace('@WORKSPACE@',str(root)))
    if target.suffix=='.desktop':
        target.chmod(0o755)
print(out)
