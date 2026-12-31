(function () {
  'use strict';

  const { Vector3, Quaternion, MathUtils: { clamp } } = THREE;
  const RAD = 180 / Math.PI;

  function element(parent, tag, attributes) {
    const node = document.createElementNS('http://www.w3.org/2000/svg', tag);
    for (const [key, value] of Object.entries(attributes || {})) node.setAttribute(key, value);
    parent.appendChild(node);
    return node;
  }

  // These are screen-space handles on a real world-space frame. A constant
  // pixel radius keeps both the shafts and rings usable at every zoom level.
  function createTcpGizmo(svg, frameSwitch, base, onFrameChange) {
    let frame = 'base';
    const axes = ['x', 'y', 'z'].map((name, i) => ({
      name, unit: new Vector3().setComponent(i, 1), world: new Vector3()
    }));
    const t = window.rebotI18n.t;
    for (const a of axes) {
      a.ring = element(svg, 'g', { class: 'tcp-ring axis-' + a.name, 'data-axis': a.name, 'data-action': 'rotate' });
      a.back = element(a.ring, 'ellipse', { class: 'tcp-back' });
      a.front = element(a.ring, 'path', { class: 'tcp-front' });
      a.ringHit = element(a.ring, 'ellipse', { class: 'tcp-hit' });
      a.guide = element(a.ring, 'line', { class: 'tcp-radius' });
      a.grip = element(a.ring, 'circle', { class: 'tcp-grip', r: 5 });
    }
    for (const a of axes) {
      a.arrow = element(svg, 'g', { class: 'tcp-arrow axis-' + a.name, 'data-axis': a.name, 'data-action': 'move' });
      a.shaft = element(a.arrow, 'path', { class: 'tcp-shaft' });
      a.head = element(a.arrow, 'path', { class: 'tcp-head', d: 'M0 0 -14 -5 -14 5Z' });
      a.label = element(a.arrow, 'text', { 'text-anchor': 'middle', dy: '.35em' });
      a.label.textContent = a.name.toUpperCase();
      a.arrowHit = element(a.arrow, 'path', { class: 'tcp-hit' });
    }
    const buttons = frameSwitch.querySelectorAll('[data-tcp-frame]');
    for (const button of buttons) button.addEventListener('click', () => {
      if (frame === button.dataset.tcpFrame || svg.querySelector('.selected')) return;
      frame = button.dataset.tcpFrame;
      for (const item of buttons) item.setAttribute('aria-pressed', String(item === button));
      onFrameChange();
    });

    const eye = new Vector3();
    const view = new Vector3();
    const direction = new Vector3();
    let pixelsPerMetre, depth, centreX, centreY;

    function radiusFor(size) {
      return Math.round(clamp(Math.min(size.x, size.y) * 0.12, size.y < 320 ? 36 : 47, 68));
    }

    function layout(camera, size, position, rotation, x, y) {
      centreX = x;
      centreY = y;
      eye.subVectors(camera.position, position).normalize();
      view.copy(position).applyMatrix4(camera.matrixWorldInverse);
      depth = -view.z;
      pixelsPerMetre = 0.5 * size.y * camera.projectionMatrix.elements[5] / depth;
      const radius = radiusFor(size);
      for (const a of axes) {
        a.world.copy(a.unit).applyQuaternion(frame === 'base' ? base : rotation);
        direction.copy(a.world).transformDirection(camera.matrixWorldInverse);
        // The differential of perspective projection at the tool, including
        // its offset from the optical centre. Positive screen Y is down.
        const dx = direction.x + direction.z * view.x / depth;
        const dy = -direction.y - direction.z * view.y / depth;
        a.projection = Math.hypot(dx, dy);
        a.depthRate = direction.z;
        const angle = a.projection < 0.02 ? -Math.PI / 2 : Math.atan2(dy, dx);
        a.cos = Math.cos(angle);
        a.sin = Math.sin(angle);
        const facing = a.world.dot(eye);
        a.sign = facing < 0 ? 1 : -1;
        // Keep a narrow ellipse when the ring would be viewed edge-on.
        a.rx = Math.max(0.28, Math.abs(facing)) * radius;
        a.ry = radius;
        const length = Math.round(radius * (1.12 + 0.32 * Math.min(1, a.projection)));
        a.length = length;
        const degrees = (angle * RAD).toFixed(2);
        const rx = a.rx.toFixed(2);
        const key = [degrees, rx, radius, a.sign, length].join();
        if (key === a.last) continue;
        a.last = key;
        a.ring.setAttribute('transform', 'rotate(' + degrees + ')');
        for (const ellipse of [a.back, a.ringHit]) {
          ellipse.setAttribute('rx', rx);
          ellipse.setAttribute('ry', radius);
        }
        a.front.setAttribute('d', 'M0 ' + -radius + 'A' + rx + ' ' + radius + ' 0 0 ' + Number(facing < 0) + ' 0 ' + radius);
        a.arrow.setAttribute('transform', 'rotate(' + degrees + ')');
        a.shaft.setAttribute('d', 'M14 0H' + (length - 10));
        a.head.setAttribute('transform', 'translate(' + length + ' 0)');
        a.label.setAttribute('transform', 'translate(' + (length + 11) + ' 0) rotate(' + -degrees + ')');
        a.arrowHit.setAttribute('d', 'M19 0H' + (length + 12));
      }
    }

    // The browser can redirect a touch to a neighbouring SVG stroke. Use
    // distance in the projected frame for both mouse hover and pointer-down.
    // Prefer the solid half of a ring where two projections almost coincide.
    function pick(x, y) {
      const dx = x - centreX, dy = y - centreY;
      if (Math.hypot(dx, dy) <= 13) return null;
      let best = Infinity, handle = null;
      for (const a of axes) {
        const u = dx * a.cos + dy * a.sin;
        const v = dy * a.cos - dx * a.sin;
        const shaft = Math.hypot(u - clamp(u, 16, a.length + 12), v);
        if (shaft < best) {
          best = shaft;
          handle = a.arrow;
        }
        const r = Math.hypot(u / a.rx, v / a.ry);
        const ring = Math.abs(r - 1) * r / Math.hypot(u / a.rx ** 2, v / a.ry ** 2) +
          (u * a.sign < 0 ? 4 : 0);
        if (ring < best) {
          best = ring;
          handle = a.ring;
        }
      }
      return handle;
    }

    let hovered;
    function hover(handle) {
      if (hovered === handle) return;
      hovered?.classList.remove('hovered');
      hovered = handle;
      hovered?.classList.add('hovered');
      svg.parentElement.title = handle ? t(handle.dataset.action === 'move' ? 'sim.slideAxis' : 'sim.turnAxis',
        { axis: handle.dataset.axis.toUpperCase() }) : '';
    }

    function start(handle, x, y, position, rotation) {
      const a = axes.find(item => item.name === handle.dataset.axis);
      hover(null);
      handle.classList.add('selected');
      // Freeze the picked axis and its projection for the entire gesture.
      // In tool mode the other two axes can still follow the rotation.
      const axis = a.world.clone();
      const { cos, sin, sign, rx, ry, depthRate } = a;
      const scale = pixelsPerMetre * Math.max(0.28, a.projection);
      const perspective = depthRate / depth;
      const cx = centreX, cy = centreY;
      const action = {
        kind: handle.dataset.action, name: a.name.toUpperCase(), start: position.clone(),
        position: position.clone(), orientation: rotation.clone(), amount: 0
      };
      if (action.kind === 'move') {
        action.move = (px, py) => {
          const distance = (px - x) * cos + (py - y) * sin;
          action.amount = distance / Math.max(scale * 0.25, scale + distance * perspective);
          action.position.copy(action.start).addScaledVector(axis, action.amount);
        };
      } else {
        const initial = rotation.clone();
        const spin = new Quaternion();
        const angle = (px, py) => Math.atan2(
          ((py - cy) * cos - (px - cx) * sin) / ry,
          ((px - cx) * cos + (py - cy) * sin) / rx
        );
        let previous = angle(x, y);
        const mark = phi => {
          const u = rx * Math.cos(phi), v = ry * Math.sin(phi);
          a.grip.setAttribute('cx', u);
          a.grip.setAttribute('cy', v);
          a.guide.setAttribute('x2', u);
          a.guide.setAttribute('y2', v);
        };
        mark(previous);
        action.move = (px, py) => {
          // The angle is undefined at the pivot. Re-anchor on the other
          // side instead of interpreting a straight crossing as a half turn.
          if (Math.hypot(px - cx, py - cy) < 9) {
            previous = null;
            return;
          }
          const next = angle(px, py);
          const diff = next - (previous ?? next);
          const step = Math.atan2(Math.sin(diff), Math.cos(diff));
          if (Math.abs(step) < Math.PI * 0.8) action.amount += sign * step;
          previous = next;
          mark(next);
          action.orientation.multiplyQuaternions(spin.setFromAxisAngle(axis, action.amount), initial).normalize();
        };
      }
      return action;
    }

    function release() {
      svg.querySelector('.selected')?.classList.remove('selected');
    }
    return { layout, pick, hover, start, release, extent: size => Math.ceil(1.44 * radiusFor(size)) + 20 };
  }

  window.createTcpGizmo = createTcpGizmo;
})();
