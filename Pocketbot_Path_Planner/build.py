"""Embed the reusable planner into the self-contained conversation visualization."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent
source = (ROOT / "pocketbot-pushing.template.html").read_text(encoding="utf-8")
planner = (ROOT / "planner.js").read_text(encoding="utf-8")
assert source.count("/*__PLANNER__*/") == 1
output = ROOT / "pocketbot-pushing.html"
output.write_text(source.replace("/*__PLANNER__*/", planner), encoding="utf-8")
print(output)
