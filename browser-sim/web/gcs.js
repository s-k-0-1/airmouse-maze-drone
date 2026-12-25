// Ground station drawing: everything here comes from the drone's own estimates.
import { N } from '../core/arena.js';
export function drawMap(cv, m, S) {
  const w = cv.clientWidth, r = Math.min(2, devicePixelRatio || 1); if (!w) return; if (cv.width !== Math.round(w * r)) { cv.width = cv.height = Math.round(w * r); }
  const c = cv.getContext('2d'), k = w / (N + 2.1), X = (x) => (x + 1) * k, Y = (y) => (N - y + 0.45) * k; c.setTransform(r, 0, 0, r, 0, 0); c.clearRect(0, 0, w, w); c.font = `${Math.max(9, k * 0.5)}px "Segoe UI",sans-serif`; c.textAlign = 'center'; c.textBaseline = 'middle';
  c.fillStyle = '#e2efe9'; if (S.done) for (let y = 0; y < N; y++) for (let x = 0; x < N; x++) if (S.done[y][x]) c.fillRect(X(x), Y(y + 1), k, k);
  c.fillStyle = '#5b6b73'; for (let i = 0; i < N; i++) { c.fillText(String.fromCharCode(65 + i), X(i + 0.5), Y(-1.25)); c.fillText(i + 1, X(-0.5), Y(i + 0.5)); }
  if (S.grid) { const { h, v } = S.grid, ln = (a, b, d, e, s) => { if (s === 1) { c.strokeStyle = '#1c2b33'; c.lineWidth = 2.4; c.setLineDash([]); } else if (s === 0) return; else { c.strokeStyle = '#a9b5b8'; c.lineWidth = 1; c.setLineDash([1, 3]); } c.beginPath(); c.moveTo(X(a), Y(b)); c.lineTo(X(d), Y(e)); c.stroke(); };
    for (const s of [-1, 1]) { for (let y = 0; y <= N; y++) for (let x = 0; x < N; x++) if (h[y][x] === s) ln(x, y, x + 1, y, s); for (let y = 0; y < N; y++) for (let x = 0; x <= N; x++) if (v[y][x] === s) ln(x, y, x, y + 1, s); } c.setLineDash([]); }
  c.fillStyle = '#c9822b'; for (const q of S.scan ?? []) c.fillRect(X(q[0]) - 0.8, Y(q[1]) - 0.8, 1.6, 1.6);
  if (m.path?.length) { c.strokeStyle = '#1769aa'; c.lineWidth = 1.6; c.beginPath(); m.path.forEach((p, i) => (i ? c.lineTo(X(p[0]), Y(p[1])) : c.moveTo(X(p[0]), Y(p[1])))); c.stroke(); }
  c.strokeStyle = '#c62f3b'; c.lineWidth = 1.5; for (const p of m.maybe) { c.beginPath(); c.arc(X(p[0]), Y(p[1]), k * 0.3, 0, 7); c.stroke(); }
  for (const t of m.tags) { c.fillStyle = '#c62f3b'; c.beginPath(); c.arc(X(t.x), Y(t.y), k * 0.36, 0, 7); c.fill(); c.fillStyle = '#fff'; c.fillText(t.n, X(t.x), Y(t.y) + 0.5); }
  const [x, y, , a] = m.est; c.save(); c.translate(X(x), Y(y)); c.rotate(-a); c.fillStyle = '#1769aa'; c.strokeStyle = '#fff'; c.lineWidth = 1.5; c.beginPath(); c.moveTo(k * 0.5, 0); c.lineTo(-k * 0.34, k * 0.34); c.lineTo(-k * 0.16, 0); c.lineTo(-k * 0.34, -k * 0.34); c.closePath(); c.fill(); c.stroke(); c.restore();
}
export function drawDepth(cv, d) { const c = cv.getContext('2d'), im = c.createImageData(64, 42); for (let i = 0; i < d.length; i++) { const z = d[i], t = z ? Math.max(0, Math.min(1, 1 - (z - 0.6) / 4)) : 0; im.data.set(z ? [40 + 200 * t, 70 + 110 * t, 110 - 60 * t, 255] : [20, 28, 33, 255], i * 4); } c.putImageData(im, 0, 0); }
export function drawBoxes(cv, boxes) { const w = cv.clientWidth, h = cv.clientHeight; if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; } const c = cv.getContext('2d'); c.clearRect(0, 0, w, h); c.lineWidth = 2; c.font = '12px "Segoe UI",sans-serif'; for (const b of boxes) { const x = b[0] * w, y = b[1] * h; c.strokeStyle = c.fillStyle = '#ff4d57'; c.strokeRect(x, y, (b[2] - b[0]) * w, (b[3] - b[1]) * h); c.fillText('person?', x + 2, y > 14 ? y - 4 : y + 13); } }
