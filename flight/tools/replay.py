"""Makes a page that replays one simulated mission from above.
python3 tools/replay.py <maze> <truth.jsonl> <flight.jsonl> <app.log> <out.html>"""
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from sim.world import World  # noqa: E402

maze, truth, flight, log, out = sys.argv[1:6]
rows = lambda f: [json.loads(q) for q in open(f) if q.endswith('}\n')]
w, T, F = World(maze), rows(truth), rows(flight)
t0 = F[0]['t']
T = [q for q in T if q['wall'] > t0 - 1][::4]
import math  # noqa: E402
yaw = lambda q: math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
P = [[round(q['wall'] - t0, 1), round(q['p'][0], 2), round(q['p'][1], 2), round(q['p'][2], 2), round(yaw(q['q']), 2), round(q['clear'] * 100), round(math.hypot(*q['v'][:2]), 2), round(q['soc'] * 100), q['contacts']] for q in T]
D = [[round(q['t'] - t0, 1), q.get('done', 0)] for q in F[::10]]
E = [[float(a), b.strip()] for a, b in re.findall(r'\[ *([\d.]+)\] (.*)', open(log).read())]
walls = [[round(float(x), 2) for x in (b[0], b[1], b[3], b[4])] for b, p, c in zip(w.B, w.person, w.clutter) if not p and not c]
box = [[round(float(x), 2) for x in (b[0], b[1], b[3], b[4])] for b, c in zip(w.B, w.clutter) if c]
S = [[round(q['x'], 2), round(q['y'], 2), q['pose'], q['cell']] for q in w.survivors]
data = json.dumps({'maze': maze, 'P': P, 'D': D, 'E': E, 'W': walls, 'X': box, 'S': S}, separators=(',', ':')).replace('<', '\\u003c')
page = r'''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Mission replay</title><style>
:root{--bg:#f4f5f2;--card:#fff;--ink:#1c2321;--soft:#66706c;--line:#d9ddd8;--blue:#1f6feb;--warn:#b7690b;--ok:#1b7f5c;--box:#a9b2ad}
@media(prefers-color-scheme:dark){:root{--bg:#141817;--card:#1d2321;--ink:#e8ecea;--soft:#9aa5a0;--line:#333b38;--blue:#6ea8ff;--warn:#e9a94b;--ok:#4cc79a;--box:#56605b}}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,sans-serif}main{display:grid;grid-template-columns:minmax(0,1fr) 300px;gap:14px;padding:14px;max-width:1150px;margin:auto}
.c{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}canvas{width:100%;display:block}h1{font-size:18px;margin:0 0 8px}aside{display:grid;gap:12px;align-content:start}
.r{display:flex;justify-content:space-between;padding:2px 0}.r b{font-variant-numeric:tabular-nums}button,select{font:inherit;font-weight:600;padding:9px 12px;border-radius:8px;border:1px solid var(--line);background:var(--card);color:var(--ink)}
input{width:100%;margin:12px 0 0}ul{list-style:none;margin:0;padding:0;font-size:14px;max-height:290px;overflow:auto}@media(max-width:800px){main{grid-template-columns:1fr}}</style>
<main><section class="c"><h1 id="h"></h1><canvas id="m" width="1000" height="1070" aria-label="Maze from above"></canvas></section><aside><div class="c"><button id="p">Pause</button> <select id="v" aria-label="Replay speed"><option value="1">Real speed</option><option value="4">4 times</option><option value="10" selected>10 times</option><option value="30">30 times</option></select><input id="s" type="range" min="0" step="0.2" value="0" aria-label="Time"></div><div class="c" id="i"></div><div class="c"><ul id="l"></ul></div></aside></main>
<script>const R=__DATA__,$=i=>document.getElementById(i),g=$('m').getContext('2d'),Z=60,X=x=>50+x*Z,Y=y=>50+(15-y)*Z,css=n=>getComputedStyle(document.documentElement).getPropertyValue(n).trim();
let t=0,run=true,last=performance.now();const end=R.P[R.P.length-1][0];$('s').max=end;$('h').textContent='Maze '+R.maze+', real ArduPilot firmware, simulated sensors';
$('p').onclick=()=>{run=!run;if(run&&t>=end)t=0;$('p').textContent=run?'Pause':'Play'};$('s').oninput=e=>{t=+e.target.value;draw()};
const at=(A,t)=>{let a=0,b=A.length-1;while(a<b){const m=(a+b+1)>>1;A[m][0]<=t?a=m:b=m-1}return a};
function draw(){const k=at(R.P,t),q=R.P[k];g.clearRect(0,0,1000,1070);g.font='20px system-ui';g.textAlign='center';g.fillStyle=css('--soft');for(let i=0;i<15;i++){g.fillText(String.fromCharCode(65+i),X(i+.5),34);g.fillText(i+1,24,Y(i+.5)+7)}
g.fillStyle=css('--box');R.X.forEach(b=>g.fillRect(X(b[0]),Y(b[3]),(b[2]-b[0])*Z,(b[3]-b[1])*Z));g.fillStyle=css('--ink');R.W.forEach(b=>g.fillRect(X(b[0]),Y(b[3]),Math.max(3,(b[2]-b[0])*Z),Math.max(3,(b[3]-b[1])*Z)));
g.strokeStyle=css('--soft');g.lineWidth=2;g.strokeRect(X(.5)-18,Y(-.5)-18,36,36);const names=R.E.filter(e=>e[0]<=t&&/confirmed in/.test(e[1])).map(e=>e[1].split(' in ')[1]);let n=0;
R.S.forEach(s=>{const c=String.fromCharCode(65+s[3][0])+(s[3][1]+1),f=names.includes(c);n+=f;g.beginPath();g.arc(X(s[0]),Y(s[1]),15,0,7);g.lineWidth=4;g.strokeStyle=g.fillStyle=css('--warn');f?g.fill():g.stroke()});
g.strokeStyle=css('--blue');g.lineWidth=2;g.globalAlpha=.55;g.beginPath();for(let i=0;i<=k;i++){const a=R.P[i];i?g.lineTo(X(a[1]),Y(a[2])):g.moveTo(X(a[1]),Y(a[2]))}g.stroke();g.globalAlpha=1;
g.save();g.translate(X(q[1]),Y(q[2]));g.rotate(-q[4]);g.strokeStyle=css('--blue');g.lineWidth=3;[[-1,-1],[-1,1],[1,-1],[1,1]].forEach(a=>{g.beginPath();g.arc(a[0]*.113*Z,a[1]*.113*Z,.099*Z,0,7);g.stroke()});g.fillStyle=css('--blue');g.beginPath();g.moveTo(19,0);g.lineTo(8,6);g.lineTo(8,-6);g.fill();g.restore();
const d=R.D[at(R.D,t)][1];$('i').replaceChildren(...[['Time',Math.floor(t/60)+':'+String(Math.floor(t%60)).padStart(2,'0')],['Survivors found',n+' of '+R.S.length],['Cells checked',d+' of 225'],['Height',q[3].toFixed(2)+' m'],['Speed',q[6].toFixed(2)+' m/s'],['Gap to wall',q[5]>=70?'–':q[5]+' cm'],['Battery',q[7]+' %'],['Wall touches',q[8]]].map(a=>{const e=document.createElement('div');e.className='r';const s=document.createElement('span'),b=document.createElement('b');s.textContent=a[0];b.textContent=a[1];e.append(s,b);return e}));
$('l').replaceChildren(...R.E.filter(e=>e[0]<=t).reverse().map(e=>{const l=document.createElement('li');l.textContent=e[0].toFixed(0)+' s  '+e[1];return l}));$('s').value=t}
function loop(n){const d=(n-last)/1000;last=n;if(run){t=Math.min(end,t+d*+$('v').value);if(t>=end){run=false;$('p').textContent='Play again'}draw()}requestAnimationFrame(loop)}draw();requestAnimationFrame(loop);</script></html>'''
Path(out).write_text(page.replace('__DATA__', data), encoding='utf-8')
print('Saved', out, len(P), 'positions')
