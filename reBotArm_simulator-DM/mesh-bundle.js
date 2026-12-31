'use strict';

// Build only the browser's visual geometry. The original URDF and STL files
// remain available to ROS, CAD tools and older versions of the web client.
const fs = require('node:fs');
const path = require('node:path');
const { Worker, isMainThread, parentPort, workerData } = require('node:worker_threads');
const { gzipSync } = require('node:zlib');

function indexStl(stl) {
  const triangles = stl.readUInt32LE(80);
  if (!triangles || stl.length !== 84 + triangles * 50) throw new Error('Expected binary STL');
  const points = new Map();
  const positions = Buffer.allocUnsafe(triangles * 36);
  const indices = Buffer.allocUnsafe(triangles * 12);
  let previous = 0;
  for (let face = 0; face < triangles; face++) {
    for (let corner = 0; corner < 3; corner++) {
      const start = 84 + face * 50 + 12 + corner * 12;
      // Key by the original 12 bytes, without rounding the coordinates.
      const key = stl.toString('latin1', start, start + 12);
      let index = points.get(key);
      if (index === undefined) {
        index = points.size;
        points.set(key, index);
        stl.copy(positions, index * 12, start, start + 12);
      }
      indices.writeInt32LE(index - previous, (face * 3 + corner) * 4);
      previous = index;
    }
  }
  return [positions.subarray(0, points.size * 12), indices];
}

function pack(files) {
  const entries = [];
  const buffers = [];
  for (const file of files) {
    const [positions, indices] = indexStl(fs.readFileSync(file));
    entries.push([path.basename(file), positions.length / 12, indices.length / 4]);
    buffers.push(positions, indices);
  }
  // uint32 JSON length, UTF-8 directory padded to 4 bytes, then per part
  // float32 xyz and delta-coded int32 indices in source triangle order.
  const json = Buffer.from(JSON.stringify(entries));
  const header = Buffer.alloc(4 + Math.ceil(json.length / 4) * 4);
  header.writeUInt32LE(json.length);
  json.copy(header, 4);
  return Buffer.concat([header, ...buffers]);
}

if (!isMainThread) {
  const data = gzipSync(pack(workerData), { level: 6 });
  parentPort.postMessage(data, [data.buffer]);
}

function build(files) {
  return new Promise((resolve, reject) => {
    const worker = new Worker(__filename, { workerData: files });
    worker.once('message', resolve);
    worker.once('error', reject);
    worker.once('exit', code => { if (code) reject(new Error('Mesh worker exited ' + code)); });
  });
}

function createBundle(urdf, dir) {
  return bundleFrom(async () => {
    const xml = (await fs.promises.readFile(urdf, 'utf8')).replace(/<!--[\s\S]*?-->/g, '');
    const visuals = xml.match(/<visual\b[^>]*>[\s\S]*?<\/visual>/gi) || [];
    return [...new Set(visuals.flatMap(block =>
      [...block.matchAll(/<mesh\b[^>]*\bfilename\s*=\s*["']([^"']+\.stl)["']/gi)]
        .map(match => path.join(dir, path.basename(match[1])))
    ))];
  });
}

function bundleFrom(listFiles) {
  let cached;
  return async function getBundle() {
    const files = await listFiles();
    if (!files.length) throw new Error('No STL visuals');
    const stamps = await Promise.all(files.map(async file => {
      const stat = await fs.promises.stat(file);
      return [file, stat.size, stat.mtimeMs, stat.ctimeMs];
    }));
    const key = JSON.stringify(stamps);
    if (cached?.key !== key) {
      const pending = build(files).then(data => ({
        data,
        etag: '"' + require('node:crypto').createHash('sha256').update(data).digest('hex') + '"'
      }));
      cached = { key, pending };
      pending.catch(() => { if (cached?.pending === pending) cached = undefined; });
    }
    return cached.pending;
  };
}

module.exports = { createBundle, pack };
