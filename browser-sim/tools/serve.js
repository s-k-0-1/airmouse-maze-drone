// npm start : serves the viewer on this computer only.
import http from 'node:http';
import { readFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
const root = fileURLToPath(new URL('..', import.meta.url)), port = +(process.env.PORT || 5173), allow = ['web', 'core', 'results', path.join('node_modules', 'three')];
const type = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css', '.json': 'application/json' };
http.createServer(async (q, r) => {
  try {
    let p = decodeURIComponent(new URL(q.url, 'http://x').pathname); if (p === '/') { r.writeHead(302, { location: '/web/' }).end(); return; } if (p.endsWith('/')) p += 'index.html';
    const f = path.normalize(path.join(root, p)), rel = path.relative(root, f); if (!allow.some((a) => rel.startsWith(a + path.sep))) throw 0;
    const b = await readFile(f); r.writeHead(200, { 'content-type': type[path.extname(f)] || 'application/octet-stream', 'cache-control': 'no-store' }).end(b);
  } catch { r.writeHead(404).end('Not found'); }
}).listen(port, '127.0.0.1', () => console.log(`Open http://localhost:${port}`));
