"""Check every relative link and image in the repo's Markdown files.

Run:   python3 tools/check_links.py            (from the repo root)
Exit code 1 if any link points to a file or folder that does not exist,
or to a heading anchor that is not in the target file.
"""

import re
import sys
import unicodedata
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LINK = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
SKIP_DIRS = {"build", "install", "log", ".git", "node_modules"}


def slug(heading: str) -> str:
    """GitHub-style anchor of a heading."""
    h = heading.strip().lower()
    h = re.sub(r"[`*_~]", "", h)
    h = "".join(c for c in h if unicodedata.category(c)[0] in "LN" or c in " -")
    return h.replace(" ", "-")


def anchors(md: Path) -> set:
    out, fence = set(), False
    for line in md.read_text(encoding="utf-8").splitlines():
        if line.startswith("```"):
            fence = not fence
        elif not fence and line.startswith("#"):
            out.add(slug(line.lstrip("#")))
    return out


def main() -> int:
    bad = 0
    files = [p for p in ROOT.rglob("*.md") if not SKIP_DIRS & set(p.relative_to(ROOT).parts)]
    for md in sorted(files):
        fence = False
        for n, line in enumerate(md.read_text(encoding="utf-8").splitlines(), 1):
            if line.startswith("```"):
                fence = not fence
                continue
            if fence:
                continue
            for target in LINK.findall(line):
                if target.startswith(("http://", "https://", "mailto:")):
                    continue
                path, _, anchor = target.partition("#")
                dest = (md.parent / path).resolve() if path else md
                if not dest.exists():
                    print(f"{md.relative_to(ROOT)}:{n}: missing {target}")
                    bad += 1
                elif anchor and dest.suffix == ".md" and anchor not in anchors(dest):
                    print(f"{md.relative_to(ROOT)}:{n}: missing anchor #{anchor} in {path or md.name}")
                    bad += 1
    print(f"{len(files)} files checked, {bad} broken links")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
