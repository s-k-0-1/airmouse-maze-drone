// The true building, drawn in outline and coloured in only where the drone's sensors have swept.
import * as T from 'three';
import { OX, OY, N, PAD, WALL_H } from '../core/arena.js';
const W = 400, H = 420, RES = 0.05;
const vs = `uniform float uCut; varying vec3 vP; varying vec3 vN; void main(){ vec3 p=position; p.z=min(p.z,uCut); vP=p; vN=normal; gl_Position=projectionMatrix*modelViewMatrix*vec4(p,1.); }`;
const fsWall = `uniform sampler2D uSeen; uniform float uAll; uniform vec3 uCol; varying vec3 vP; varying vec3 vN;
void main(){ vec4 s=texture2D(uSeen,vP.xy/vec2(${(W * RES).toFixed(1)},${(H * RES).toFixed(1)})); float k=vN.x<-.5?s.r:vN.x>.5?s.g:vN.y<-.5?s.b:vN.y>.5?s.a:max(max(s.r,s.g),max(s.b,s.a)); k=max(k,uAll);
 float l=vN.z>.5?1.:abs(vN.x)>.5?.86:.74; vec3 c=mix(vec3(.94,.95,.945),uCol,smoothstep(.15,.75,k)); if(uAll>.5) l*=.86+.14*smoothstep(0.,1.2,vP.z); gl_FragColor=vec4(c*l,1.);
#include <colorspace_fragment>
}`;
const fsFloor = `uniform sampler2D uSeen; uniform float uAll; varying vec3 vP;
void main(){ float k=max(uAll,texture2D(uSeen,vP.xy/vec2(${(W * RES).toFixed(1)},${(H * RES).toFixed(1)})).r); vec2 a=vP.xy-vec2(${OX}.,${OY}.); bool in_=a.x>0.&&a.y>0.&&a.x<${N}.&&a.y<${N}.; vec2 g=abs(fract(a+.5)-.5); float ln=in_?1.-smoothstep(.008,.02,min(g.x,g.y)):0.;
 vec3 c=mix(vec3(.86,.88,.87),vec3(.40,.62,.60),smoothstep(.1,.7,k)*(in_?1.:.35)); c=mix(c,c*.86,ln); vec2 p=abs(vP.xy-vec2(${OX + 0.5},${OY - 0.5})); float m=max(p.x,p.y); if(m<${(PAD / 2).toFixed(3)}) c=m>${(PAD / 2 - 0.03).toFixed(3)}?vec3(.02,.03,.04):vec3(.85,.42,.08); gl_FragColor=vec4(c,1.);
#include <colorspace_fragment>
}`;
export class Building {
  constructor(scene) {
    this.scene = scene; this.g = new T.Group(); scene.add(this.g); this.wd = new Uint8Array(W * H * 4); this.fd = new Uint8Array(W * H); this.lines = [];
    const tx = (d, f) => { const t = new T.DataTexture(d, W, H, f); t.magFilter = t.minFilter = T.LinearFilter; return t; }; this.wt = tx(this.wd, T.RGBAFormat); this.ft = tx(this.fd, T.RedFormat);
    this.cut = { value: 0.85 }; this.all = { value: 0 }; this.wm = new T.ShaderMaterial({ vertexShader: vs, fragmentShader: fsWall, uniforms: { uSeen: { value: this.wt }, uCut: this.cut, uAll: this.all, uCol: { value: new T.Color(0xe2a55c) } } }); this.fm = new T.ShaderMaterial({ vertexShader: vs, fragmentShader: fsFloor, uniforms: { uSeen: { value: this.ft }, uCut: { value: 9 }, uAll: this.all } });
    this.lm = new T.ShaderMaterial({ vertexShader: vs.replace('varying vec3 vN;', '').replace('vN=normal;', ''), fragmentShader: 'void main(){gl_FragColor=vec4(.17,.23,.26,1.);}', uniforms: { uCut: this.cut } });
  }
  load(m) {
    this.g.traverse((o) => o.geometry?.dispose()); this.g.clear(); this.wd.fill(0); this.fd.fill(0); this.wt.needsUpdate = this.ft.needsUpdate = true; const pos = [], nor = [], idx = [], ln = []; this.items = new Map(); this.lines = [];
    m.shapes.forEach((s, i) => {
      if (s.mat === 'floor') return; const [x0, y0, z0] = s.a, [x1, y1, z1] = s.b, V = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], E = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
      if (s.mat === 'wall') { for (const [f, n] of [[[0, 4, 7, 3], [-1, 0, 0]], [[1, 2, 6, 5], [1, 0, 0]], [[0, 1, 5, 4], [0, -1, 0]], [[3, 7, 6, 2], [0, 1, 0]], [[4, 5, 6, 7], [0, 0, 1]]]) { const b = pos.length / 3; for (const k of f) { pos.push(...V[k]); nor.push(...n); } idx.push(b, b + 1, b + 2, b, b + 2, b + 3); } for (const [a, b] of E) ln.push(...V[a], ...V[b]); return; }
      const c = s.person ? { cloth: 0xc62f3b, skin: 0xb98262, trousers: 0x34506b }[s.mat] : { rubble: 0x8d8a83, bag: 0x3f5f4a, carton: 0xb58a56 }[s.mat] ?? 0x888888, mt = new T.MeshLambertMaterial({ color: 0xf2f4f3 }), o = new T.Mesh(new T.BoxGeometry(x1 - x0, y1 - y0, z1 - z0), mt); o.position.set((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2); o.userData.c = c; this.g.add(o); this.items.set(i, o);
      const e = new T.LineSegments(new T.EdgesGeometry(o.geometry), new T.LineBasicMaterial({ color: 0x2b3a42 })); e.position.copy(o.position); this.g.add(e); this.lines.push(e);
    });
    const G = new T.BufferGeometry(); G.setAttribute('position', new T.Float32BufferAttribute(pos, 3)); G.setAttribute('normal', new T.Float32BufferAttribute(nor, 3)); G.setIndex(idx); const wm = new T.Mesh(G, this.wm); wm.frustumCulled = false; this.g.add(wm); this.wallMesh = wm;
    const L = new T.BufferGeometry(); L.setAttribute('position', new T.Float32BufferAttribute(ln, 3)); const ls = new T.LineSegments(L, this.lm); ls.frustumCulled = false; this.g.add(ls); this.lines.push(ls);
    const fl = new T.PlaneGeometry(W * RES, H * RES); fl.translate(W * RES / 2, H * RES / 2, 0); this.g.add(new T.Mesh(fl, this.fm));
  }
  paint(P, seen) {
    for (let k = 0; k < P.length; k += 3) { const i = Math.floor(P[k] / RES), j = Math.floor(P[k + 1] / RES), c = P[k + 2], r = c === 4 ? 2 : c < 2 ? [1, 3] : [3, 1], rx = r[0] ?? r, ry = r[1] ?? r;
      for (let b = -ry; b <= ry; b++) for (let a = -rx; a <= rx; a++) { const x = i + a, y = j + b; if (x < 0 || y < 0 || x >= W || y >= H) continue; const q = y * W + x; if (c === 4) this.fd[q] = Math.min(255, this.fd[q] + 90); else this.wd[q * 4 + c] = Math.min(255, this.wd[q * 4 + c] + 90); } }
    if (P.length) this.wt.needsUpdate = this.ft.needsUpdate = true; for (const i of seen) { const o = this.items.get(i); if (o) { o.userData.seen = true; o.material.color.set(o.userData.c); } }
  }
  feed(on) { if (on) { this.keep = this.cut.value; this.cut.value = WALL_H; this.all.value = 1; } else { this.cut.value = this.keep; this.all.value = 0; } for (const l of this.lines) l.visible = !on; for (const o of this.items?.values() ?? []) o.material.color.set(on || o.userData.seen ? o.userData.c : 0xf2f4f3); }
}
