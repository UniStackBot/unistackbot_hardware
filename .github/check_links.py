"""Validate relative Markdown destinations within this checkout."""
import re
from pathlib import Path
from urllib.parse import unquote, urlsplit

root = Path(__file__).resolve().parents[1]
broken = outside = checked = 0
pattern = re.compile(r'\]\(\s*(<[^>]+>|(?:[^()\s]|\([^()]*\))+)(?:\s+["\'][^)]*)?\)')
for doc in root.rglob("*.md"):
    if ".git" in doc.parts:
        continue
    for line, text in enumerate(doc.read_text(encoding="utf-8").splitlines(), 1):
        for link in pattern.findall(text):
            url = urlsplit(link.strip("<>"))
            if url.scheme or url.netloc or not url.path or url.path.startswith("/"):
                continue
            checked += 1
            target = (doc.parent / unquote(url.path)).resolve()
            if not target.is_relative_to(root):
                outside += 1
            elif not target.exists():
                broken += 1
            else:
                continue
            print(f"{doc.relative_to(root)}:{line} {link}")
print(f"{root.name} LOCAL={checked} BROKEN={broken} OUTSIDE={outside}")
raise SystemExit(bool(broken or outside))
