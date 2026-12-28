"""Build an offline reference from UE public headers. Run from any working directory."""
from html import escape
from pathlib import Path
import re
import sys

root = Path(__file__).resolve().parents[1]
plugin = next(root.glob("*.uplugin")).stem
out = Path(sys.argv[1]) if len(sys.argv) > 1 else root / "Docs/html"
out.mkdir(parents=True, exist_ok=True)
parts = ["<!doctype html><meta charset=utf-8><title>" + plugin + " API</title>",
         "<style>body{margin:auto;max-width:65rem;font:16px/1.5 system-ui;padding:3rem;color:#192430}a{color:#005892}pre{background:#eff4fa;border-left:4px solid #277f9a;padding:1rem;overflow:auto;font-size:14px}h2{margin-top:3rem}small{color:#47586d}</style>",
         "<h1>" + plugin + " / C++ API</h1>"]
index = []
for header in sorted((root/"Source"/plugin/"Public").rglob("*.h")):
    lines = header.read_text(encoding="utf-8-sig").splitlines()
    name = header.stem
    index.append('<a href="#' + name + '">' + name + '</a>')
    parts.append('<h2 id="' + name + '">' + name + '</h2><small>' +
                 escape(header.relative_to(root).as_posix()) + '</small>')
    visible = True
    snippet = []
    for line in lines:
        if re.match(r"^(private|protected):", line):
            visible = False
        if line.startswith(("public:", "};")):
            visible = True
        if visible and not line.startswith(("#include", "#pragma once")):
            snippet.append(line)
    parts.append("<pre>" + escape("\n".join(snippet).strip()) + "</pre>")
assert index
parts.insert(3, '<nav>' + ' &middot; '.join(index) + '</nav>')
(out / "index.html").write_text("\n".join(parts), encoding="utf-8")
print(plugin, len(index), "headers", out)
