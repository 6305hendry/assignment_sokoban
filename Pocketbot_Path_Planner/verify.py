"""Run planner assertions in the installed browser, without extra dependencies."""
import html
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parent
BROWSER = Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe")
if not BROWSER.exists():
    BROWSER = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
command = [str(BROWSER), "--headless=new", "--disable-gpu", "--no-first-run",
           "--no-default-browser-check", "--disable-extensions", "--disable-background-networking",
           "--allow-file-access-from-files", f"--user-data-dir={ROOT / '.browser-check'}",
           "--virtual-time-budget=180000", "--dump-dom", (ROOT / "check.html").as_uri()]
completed = subprocess.run(command, capture_output=True, timeout=240,
                           creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
source = completed.stdout.decode("utf-8", errors="replace")
match = re.search(r'<pre id="result">(.*?)</pre>', source, flags=re.S)
if not match:
    raise SystemExit("Browser did not return assertions: " + completed.stderr.decode("utf-8", errors="replace")[-1500:])
result = html.unescape(match.group(1))
if result.startswith("FAIL") or result == "RUNNING":
    raise SystemExit(result)
data = json.loads(result)
(ROOT / "verification.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps({k:v for k,v in data.items() if k != "checks"}, ensure_ascii=False, indent=2))
