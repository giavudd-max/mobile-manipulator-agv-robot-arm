"""
Simple secret scanner before pushing to GitHub.

Run from the repository root:

    python scripts/check_secrets.py

This script is not a replacement for careful manual review.
"""

from pathlib import Path

KEYWORDS = [
    "WIFI_PASS",
    "PASSWORD",
    "PASS =",
    "TOKEN",
    "SECRET",
    "API_KEY",
    "wifilagi",
]

IGNORE_DIRS = {
    ".git",
    ".venv",
    "venv",
    "__pycache__",
    "charuco_images",
    "debug_detected",
}

TEXT_EXTENSIONS = {
    ".py",
    ".md",
    ".txt",
    ".json",
    ".yaml",
    ".yml",
    ".env",
    ".ini",
    ".cfg",
}

def should_skip(path: Path) -> bool:
    return any(part in IGNORE_DIRS for part in path.parts)

def main() -> None:
    root = Path(".")
    found = []

    for path in root.rglob("*"):
        if not path.is_file() or should_skip(path):
            continue
        if path.suffix.lower() not in TEXT_EXTENSIONS and path.name != ".gitignore":
            continue

        try:
            text = path.read_text(encoding="utf-8", errors="ignore")
        except Exception:
            continue

        for i, line in enumerate(text.splitlines(), start=1):
            upper_line = line.upper()
            for keyword in KEYWORDS:
                if keyword.upper() in upper_line:
                    if "example" in path.name.lower() and "your_" in line.lower():
                        continue
                    found.append((path, i, line.strip()))

    if not found:
        print("No obvious secret patterns found.")
        return

    print("Potential secrets found:")
    for path, line_no, line in found:
        print(f"{path}:{line_no}: {line}")

    print("\nReview these lines before pushing to GitHub.")

if __name__ == "__main__":
    main()
