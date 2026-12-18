"""Wrap the simulator fragment (pocketbot-pushing.html) into a standalone page for sharing.

Run build.py first; this writes pocketbot-pushing.standalone.html.
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parent
fragment = (ROOT / "pocketbot-pushing.html").read_text(encoding="utf-8")

HEAD = """<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Pocketbot 推瓶蓋模擬</title>
<meta name="claude:search" content="Interactive simulator of a multi-robot Sokoban task: line-following cars push bottle caps on a 4 by 5 grid of intersections to goal nodes. It plans the shortest total-step plan with A* search, plays it back step by step, and lets you place goals, caps and cars by clicking. Interface in Traditional Chinese; looks like an engineering datasheet with a cobalt title strip.">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@400;600&family=Space+Grotesk:wght@600&display=swap">
<style>
:root{color-scheme:light dark;
  --bg:light-dark(#ffffff,#0a0d18);--zone:light-dark(#eef2ff,#141a2e);--ink:light-dark(#111111,#e8ebf5);--muted:light-dark(#4a5068,#a3aac2);
  --line:light-dark(#c9d1ea,#2b3456);--cobalt:#1240e0;--cobalt-ink:light-dark(#1240e0,#7d9bff);
  --font-size-base:16px;--foreground:var(--ink);--muted-foreground:var(--muted);--border:var(--line);--background:var(--bg);
  --viz-series-1:var(--cobalt-ink);--viz-series-2:light-dark(#e2620d,#ff9a52);--viz-series-3:light-dark(#0f8a4a,#4fd18b);--destructive:light-dark(#c4162a,#ff6b78)}
:root[data-theme=light]{color-scheme:light}:root[data-theme=dark]{color-scheme:dark}
*{box-sizing:border-box;min-width:0}
body{margin:0;background:var(--bg);color:var(--ink);font:16px/1.55 Inter,"Noto Sans TC","Microsoft JhengHei",system-ui,sans-serif;overflow-x:clip}
header{background:var(--cobalt);color:#fff;padding:20px 16px}
header div,main{max-width:820px;margin:0 auto}
header h1{font:600 clamp(26px,5vw,40px)/1.05 "Space Grotesk",Inter,sans-serif;margin:0 0 6px}
header p{margin:0;font-size:15px;opacity:.9}
main{padding:20px 16px 40px}
#pocket-push-sim h3{display:none}
#pocket-push-sim .sim-top{padding-right:0}
.text-small{font-size:14px}.text-muted{color:var(--muted)}.tabular-nums{font-variant-numeric:tabular-nums}
.viz-controls{display:flex;flex-wrap:wrap;gap:10px;align-items:flex-end}
.form-label{display:grid;gap:4px;font-size:14px;color:var(--muted)}
.form-select{font:inherit;font-size:16px;min-height:44px;padding:8px 10px;border:1px solid var(--line);border-radius:8px;background:var(--bg);color:var(--ink)}
.btn{font:inherit;font-size:15px;min-height:44px;padding:8px 16px;border:1px solid var(--line);border-radius:8px;background:var(--zone);color:var(--ink);cursor:pointer}
.btn-primary{background:var(--cobalt);border-color:var(--cobalt);color:#fff;font-weight:600}
.btn:disabled{opacity:.45;cursor:not-allowed}
.btn:focus-visible,.form-select:focus-visible,canvas:focus-visible,input:focus-visible{outline:3px solid var(--cobalt-ink);outline-offset:2px}
#pp-canvas{background:var(--zone);border-radius:10px}
#pp-status{font-weight:600;font-size:17px}
input[type=radio]{width:18px;height:18px;accent-color:var(--cobalt)}
details pre{background:var(--zone);padding:12px;border-radius:8px;font-size:13px}
footer{max-width:820px;margin:0 auto;padding:0 16px 32px;color:var(--muted);font-size:13px}
@media(prefers-reduced-motion:reduce){*{transition:none!important;animation:none!important}}
</style>
</head>
<body>
<header><div><h1>Pocketbot 推瓶蓋模擬</h1><p>集中式 A* 規劃 · 循線、只推不拉 · 可點選擺放題目</p></div></header>
<main>
"""

FOOT = """</main>
<footer>離散模擬：1 步＝沿線移到相鄰交叉點。實車的接觸、轉彎與推動位移尚待實測。</footer>
</body>
</html>
"""

out = ROOT / "pocketbot-pushing.standalone.html"
out.write_text(HEAD + fragment + FOOT, encoding="utf-8")
print(out)
