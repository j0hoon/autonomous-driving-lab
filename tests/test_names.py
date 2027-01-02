"""Every document must spell out the abbreviations it uses, with the names listed in docs/js/names.js."""
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).parent.parent
SOURCE = (ROOT / "docs/js/names.js").read_text(encoding="utf-8")
NAMES = json.loads(SOURCE[SOURCE.index("{") : SOURCE.index("};") + 1])
# Words with several capitals that are not abbreviations of a method or a term.
OTHER = {"SciPy", "NumPy", "PyTorch", "JavaScript", "GitHub", "PC", "MIT", "CMU", "ROS", "PLAN", "STYLE", "PhysX", "HD"}  # HD: the map Town10HD.
ABBREVIATION = r"(?<![A-Za-z])[A-Z][A-Za-z]*[A-Z][A-Za-z]*\d?(?![A-Za-z])"


def prose(text):
    """The text a reader sees, without code, formulas, link targets and the reading list."""
    text = text.split("\n## 참고")[0].replace("\\*", "*")
    for pattern in (r"```.*?```", r"`[^`\n]*`", r"\$\$.*?\$\$", r"\$[^$\n]*\$", r"(?<=\])\([^)]*\)", r"\*\*먼저 읽기\*\*.*"):
        text = re.sub(pattern, " ", text, flags=re.S if "`" in pattern[:3] or "$$" in pattern.replace("\\", "") else 0)
    return re.sub(r"</?[a-z][^>]*>", " ", text)  # HTML tags, with the file names inside them


def used(text):
    """Abbreviations in order of appearance."""
    return [w for w in dict.fromkeys(re.findall(ABBREVIATION, text)) if w not in OTHER]


def main():
    bad = []
    for path in sorted(ROOT.glob("0[0-7]*/*/README.md")) + sorted(ROOT.glob("08_carla/**/README.md")) + [ROOT / "README.md"]:
        text = prose(path.read_text(encoding="utf-8"))
        for word in used(text):
            if word not in NAMES:
                bad.append(f"{path.relative_to(ROOT)}: add {word} to docs/js/names.js")
            elif NAMES[word].split(",")[0] not in text:
                bad.append(f"{path.relative_to(ROOT)}: {word} is never spelled out")
    print("\n".join(bad) or "every abbreviation is spelled out")
    return int(bool(bad))


if __name__ == "__main__":
    sys.exit(main())
