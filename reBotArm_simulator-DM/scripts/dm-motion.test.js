'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function setup() {
  const window = {};
  const queue = new Map();
  let time = 100;
  let id = 0;
  vm.runInNewContext(fs.readFileSync(path.join(__dirname, '../public/js/ros/dm-motion.js'), 'utf8'), {
    window,
    performance: { now: () => time },
    requestAnimationFrame(fn) { queue.set(++id, fn); return id; },
    cancelAnimationFrame(key) { queue.delete(key); }
  });
  function frame(t) {
    time = t;
    const tasks = Array.from(queue.values());
    queue.clear();
    tasks.forEach(fn => fn(time));
  }
  return { ...window.DmMotion, frame };
}

test('display follows fast ROS feedback even when frames coincide with new samples', () => {
  const { frame, feedbackRenderer } = setup();
  let rendered;
  const filter = feedbackRenderer(angles => { rendered = angles; });
  filter.push({ joint2: 0 }, 100);
  filter.push({ joint2: 0.001 }, 110);
  frame(116);
  assert.equal(rendered.joint2, 0);
  for (let t = 120; t <= 240; t += 8) {
    filter.push({ joint2: -1 }, t);
    if (t % 16 === 0) frame(t);
  }
  assert.ok(rendered.joint2 < -0.8 && rendered.joint2 > -1);
  filter.push({ joint2: -0.5 }, 900);
  frame(916);
  assert.equal(rendered.joint2, -0.5);
});

test('damping preserves the final angle, gripper width and stop request', () => {
  const { frame, sliderStream } = setup();
  const sent = [];
  const stream = sliderStream((...command) => sent.push(command), () => 60);
  stream.push('joint2', -1, 'input', 0);
  frame(116);
  assert.ok(sent[0][1] < 0 && sent[0][1] > -1);
  stream.push('joint2', -1, 'commit', 0);
  for (let t = 132; t < 420; t += 16) frame(t);
  assert.deepEqual(sent.at(-1), ['joint2', -1, true]);
  stream.push('gripper', 0.064, 'commit', 0);
  assert.deepEqual(sent.at(-1), ['gripper', 0.064, true]);
  const count = sent.length;
  stream.push('joint2', 0, 'commit', -1);
  stream.clear();
  frame(440);
  assert.equal(sent.length, count);
});

test('web replay uses the controller speed limit and retains a dwell', () => {
  const { retime } = setup();
  const points = [[0, 0, 0], [0.6, 0, 1e8], [0.6, 1, 1e8]].map(([v, sec, nanosec]) =>
    ({ positions: [v], time_from_start: { sec, nanosec } }));
  assert.deepEqual(retime(points).map(p => p.time_from_start.sec), [0, 1, 2]);
  assert.equal(points[1].time_from_start.nanosec, 1e8);
});
