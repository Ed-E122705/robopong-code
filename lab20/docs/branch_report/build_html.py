import re, markdown, html, sys
from pathlib import Path
d = Path(sys.argv[1])
md = (d/'REPORT.md').read_text()
title_line, body_md = md.split('\n', 1)
body = markdown.markdown(body_md, extensions=['tables', 'fenced_code'])
body = body.replace('<table>', '<div class="scroll"><table>').replace('</table>', '</table></div>')
body = re.sub(r'<p><img alt="([^"]*)" src="([^"]*)" /></p>', r'<figure><img alt="\1" src="\2" loading="lazy"></figure>', body)
body = body.replace('<hr />', '')
# section anchors
nav = []
def h2(m):
    t = m.group(1); slug = re.sub(r'[^a-z0-9]+', '-', re.sub('<[^>]+>', '', t).lower()).strip('-')[:40]
    nav.append((slug, re.sub('<[^>]+>', '', t)))
    return f'<h2 id="{slug}">{t}</h2>'
body = re.sub(r'<h2>(.*?)</h2>', h2, body)
navhtml = ''.join(f'<a href="#{s}">{html.escape(re.sub(r" \(.*\)$", "", re.sub(r"^\d+\. ", "", t)))}</a>' for s, t in nav)
# split summary + timeline into first screen
first, rest = body.split('<h2 id="1-', 1)
first = re.sub(r'^\s*<p><strong>Branch:</strong>.*?</p>', '', first, flags=re.S)
rest = '<h2 id="1-' + rest
title = 'UR7e Throwbot Trajectory Report'
page = f'''<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title}</title>
<meta name="claude:search" content="A technical report on a UR7e robot arm ball-throwing project: commit history, the ROS 2 topics, services and actions used to move the arm and fire the gripper, and how a TossingBot-style throw trajectory was optimized under the robot's tool-speed limit and parameterized into a continuous 0.8 to 1.7 m range. Datasheet style with plots of joint velocities, ball flights and interpolation error.">
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@500;600&family=Inter:wght@400;600&family=JetBrains+Mono:wght@400&display=swap" rel="stylesheet">
<style>
/* VOICE work: an engineering write-up for a class presentation, dense and exact
   IDEA the robot's datasheet: a cobalt title strip, ruled tables, plots on plate cards
   PICTURE the evolution timeline and nine solver-generated plots, each beside its explanation
   COLOUR white ground, ink, cobalt #1240e0 strip and links, pale #eef2ff zones; night #0a0d18
   TYPE Space Grotesk 600 headings + Inter body, JetBrains Mono for code
   LAYOUT strip with title + finding; summary beside timeline; then one 1000px reading column */
:root{{color-scheme:light dark;--bg:light-dark(#ffffff,#0a0d18);--ink:light-dark(#14161a,#e6e8ef);--mute:light-dark(#555b66,#a4aab8);--rule:light-dark(#dde1ea,#262c3d);--zone:light-dark(#eef2ff,#121831);--cob:light-dark(#1240e0,#7f9bff);--strip:#1240e0;--code:light-dark(#f5f7fc,#10152a)}}
:root[data-theme=light]{{color-scheme:light}}:root[data-theme=dark]{{color-scheme:dark}}
*{{box-sizing:border-box;min-width:0}}
html{{scroll-padding-top:64px}}
body{{margin:0;background:var(--bg);color:var(--ink);font:16px/1.6 Inter,system-ui,sans-serif;overflow-x:clip}}
.strip{{background:var(--strip);color:#fff;padding:clamp(28px,4vw,52px) max(5vw,16px) 26px}}
.strip h1{{font:600 clamp(30px,4.4vw,48px)/1.05 "Space Grotesk",Inter,sans-serif;letter-spacing:-.02em;margin:0 0 12px;max-width:22ch;text-wrap:balance}}
.strip p{{margin:0;max-width:72ch;color:#dfe6ff;font-size:16px}}
.strip code{{background:rgba(255,255,255,.14);color:#fff}}
nav{{position:sticky;top:0;z-index:5;background:var(--bg);border-bottom:1px solid var(--rule);display:flex;gap:4px 18px;overflow-x:auto;padding:10px max(5vw,16px);white-space:nowrap}}
nav a{{flex:none;color:var(--cob);text-decoration:none;font:500 14px "Space Grotesk",Inter,sans-serif;padding:6px 0}}
nav a:hover{{text-decoration:underline}}
main{{padding:0 max(5vw,16px) 64px}}
.first{{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1.15fr);gap:36px;align-items:start;max-width:1240px;margin:0 auto;padding-top:32px}}
.col{{max-width:1000px;margin:0 auto}}
h2{{font:600 clamp(24px,2.6vw,32px)/1.15 "Space Grotesk",Inter,sans-serif;letter-spacing:-.01em;margin:56px 0 14px;padding-top:18px;border-top:2px solid var(--ink)}}
h3{{font:600 19px/1.3 "Space Grotesk",Inter,sans-serif;margin:34px 0 8px}}
.first h2{{margin-top:0}}
p,li{{max-width:75ch}}
a{{color:var(--cob)}}
code{{font:14px/1.5 "JetBrains Mono",ui-monospace,monospace;background:var(--code);padding:1px 5px;border-radius:4px;overflow-wrap:anywhere}}
pre{{position:relative;background:var(--code);border:1px solid var(--rule);border-radius:8px;padding:16px 18px;overflow-x:auto;margin:16px 0}}
pre code{{background:none;padding:0;font-size:13.5px;overflow-wrap:normal;white-space:pre}}
.copy{{position:absolute;top:8px;right:8px;font:500 13px Inter,sans-serif;background:var(--bg);color:var(--cob);border:1px solid var(--rule);border-radius:6px;padding:6px 10px;min-height:32px;cursor:pointer}}
.copy:focus-visible{{outline:2px solid var(--cob);outline-offset:2px}}
.scroll{{overflow-x:auto;margin:16px 0;border-top:1px solid var(--ink)}}
table{{border-collapse:collapse;width:100%;font-size:14.5px}}
th{{text-align:left;font-weight:600;padding:9px 10px;border-bottom:1px solid var(--ink);white-space:nowrap;background:var(--zone)}}
td{{padding:8px 10px;border-bottom:1px solid var(--rule);vertical-align:top}}
td[style*="right"],th[style*="right"]{{font-variant-numeric:tabular-nums;white-space:nowrap}}
figure{{margin:20px 0 28px;background:#fff;border:1px solid var(--rule);border-radius:10px;padding:10px}}
figure img{{display:block;width:100%;height:auto}}
.first figure{{margin-top:0}}
ul{{padding-left:22px}}li{{margin:6px 0}}
.first ul li{{margin:10px 0}}
blockquote{{margin:16px 0;padding:10px 16px;background:var(--zone);border-radius:8px}}
@media(max-width:900px){{.first{{grid-template-columns:minmax(0,1fr)}}}}
@media(max-width:600px){{table{{font-size:13px}}th,td{{padding:6px 5px}}h2{{margin-top:40px}}}}
</style></head><body>
<header class="strip"><h1>UR7e Throwbot: trajectory history &amp; the range-parameterized toss</h1>
<p>Branch <code>vedant-throwbot-gpt-v2</code>, Nov 11 – Dec 5, 2026. The trajectory went from three taught poses to a whip swing the robot can play under its 1.35 m/s flange cap, then to one config that throws any distance from 0.8 to 1.7 m. All plots are generated from the repo's own solver.</p></header>
<nav class="scroll" aria-label="Sections">{navhtml}</nav>
<main><section class="first">{first.replace('<h2', '<div><h2',1).replace('<figure>', '</div><div><figure>',1)}</div></section>
<div class="col">{rest}</div></main>
<script>{{
for (const p of document.querySelectorAll('pre')) {{
  const b = document.createElement('button'); b.className = 'copy'; b.type = 'button'; b.textContent = 'Copy';
  b.addEventListener('click', async () => {{ try {{ await navigator.clipboard.writeText(p.querySelector('code').textContent); b.textContent = 'Copied'; }} catch (e) {{ b.textContent = 'Select to copy'; }} setTimeout(() => b.textContent = 'Copy', 1600); }});
  p.appendChild(b);
}}
}}</script></body></html>'''
(d/'index.html').write_text(page)
print(len(page), [n for n in nav])
