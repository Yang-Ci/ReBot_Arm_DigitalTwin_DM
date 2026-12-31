'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const { gunzipSync } = require('node:zlib');
const { createBundle } = require('../mesh-bundle');

const root = path.resolve(__dirname, '../../reBotArm_ros2_DM/src/rebotarm_bringup/description');
const dir = path.join(root, 'meshes');
const urdf = path.join(root, 'urdf/ReBot_Arm_DM.urdf');
const source = fs.readFileSync(path.resolve(__dirname, '../public/js/rebot-sim.js'), 'utf8');
const unpack = vm.runInNewContext(
  '(' + source.slice(source.indexOf('function unpackVisuals('), source.indexOf('  async function loadRobot()')) + ')',
  { TextDecoder, THREE: require('../public/lib/three-r128.min.js') }
);

test('browser bundle preserves every visual triangle and shares the build across concurrent clients', async () => {
  const getBundle = createBundle(urdf, dir);
  const [first, second] = await Promise.all([getBundle(), getBundle()]);
  assert.equal(first, second);
  assert.equal(first, await getBundle());
  const decoded = gunzipSync(first.data);
  const payload = decoded.buffer.slice(decoded.byteOffset, decoded.byteOffset + decoded.byteLength);
  const parts = unpack(payload);
  const fallback = unpack(payload, false);
  const xml = fs.readFileSync(urdf, 'utf8').replace(/<!--[\s\S]*?-->/g, '');
  const files = new Set([...xml.replace(/<collision\b[\s\S]*?<\/collision>/g, '')
    .matchAll(/filename="[^"]*\/([^"/]+\.stl)"/ig)].map(match => match[1]));
  assert.deepEqual(new Set(parts.keys()), files);
  let total = 0;
  let indexedBytes = 0;
  let expandedBytes = 0;
  for (const file of files) {
    const stl = fs.readFileSync(path.join(dir, file));
    total += stl.length;
    const geo = parts.get(file);
    const points = geo.getAttribute('position');
    const normals = geo.getAttribute('normal');
    const count = stl.readUInt32LE(80);
    assert.equal(geo.index.count, count * 3);
    assert.equal(geo.index.array.BYTES_PER_ELEMENT, points.count <= 65535 ? 2 : 4);
    assert.equal(points.count, normals.count);
    indexedBytes += points.array.byteLength + normals.array.byteLength + geo.index.array.byteLength;
    const expanded = fallback.get(file);
    assert.equal(expanded.index, null);
    assert.equal(expanded.attributes.position.count, count * 3);
    expandedBytes += expanded.attributes.position.array.byteLength + expanded.attributes.normal.array.byteLength;
    const data = Buffer.from(geo.toNonIndexed().attributes.position.array.buffer);
    assert.ok(data.equals(Buffer.from(expanded.attributes.position.array.buffer)), file);
    for (let i = 0; i < count; i++) {
      const start = 84 + 50 * i + 12;
      if (data.compare(stl, start, start + 36, i * 36, i * 36 + 36) !== 0) {
        assert.fail(`${file}: triangle ${i} changed`);
      }
    }
  }
  assert.ok(first.data.length < total / 4);
  assert.ok(indexedBytes < expandedBytes / 2);
});
