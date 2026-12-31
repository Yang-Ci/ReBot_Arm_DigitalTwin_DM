// Display filtering never feeds back into controller positions or teaching samples.
(function () {
  const clamp = (v, min, max) => Math.max(min, Math.min(max, v));
  const alpha = (dt, hz) => 1 - Math.exp(-2 * Math.PI * hz * dt);

  function feedbackRenderer(render) {
    const states = new Map();
    let frame = 0;
    function draw(now) {
      frame = 0;
      const angles = {};
      let moving = false;
      for (const [name, s] of states) {
        const fraction = clamp((now - s.at) / s.duration, 0, 1);
        angles[name] = s.start + (s.goal - s.start) * fraction;
        moving ||= fraction < 1 && s.start !== s.goal;
      }
      render(angles);
      if (moving) frame = requestAnimationFrame(draw);
    }
    return {
      push(angles, now) {
        for (const [name, raw] of Object.entries(angles)) {
          if (!Number.isFinite(raw)) continue;
          const s = states.get(name);
          if (!s || now - s.at > 500) {
            states.set(name, { raw, start: raw, goal: raw, at: now, duration: 1, speed: 0 });
            continue;
          }
          const dt = clamp((now - s.at) / 1000, 0.001, 0.2);
          const unit = name === 'gripper' ? 0.1 : 1;
          s.speed += alpha(dt, 1) * ((raw - s.raw) / (dt * unit) - s.speed);
          s.raw = raw;
          // Advance even when several ROS samples arrive between animation frames.
          const fraction = clamp((now - s.at) / s.duration, 0, 1);
          s.start += (s.goal - s.start) * fraction;
          if (Math.abs(raw - s.goal) > 0.0025 * unit) {
            s.goal += alpha(dt, 3 + 4 * Math.abs(s.speed)) * (raw - s.goal);
          }
          s.duration = clamp(dt * 1000, 32, 120);
          s.at = now;
        }
        if (!frame) frame = requestAnimationFrame(draw);
      },
      clear() {
        cancelAnimationFrame(frame);
        frame = 0;
        states.clear();
      }
    };
  }

  // Coalesce pointer samples. J7 is a width in metres and bypasses angular damping.
  function sliderStream(publish, getDamping) {
    const pending = new Map();
    let frame = 0;
    function tick(now) {
      frame = 0;
      const damping = clamp(getDamping(), 0, 300);
      for (const [name, s] of pending) {
        const dt = clamp(now - s.at, 1, 100);
        s.at = now;
        s.value += (s.target - s.value) * (damping ? 1 - Math.exp(-dt / damping) : 1);
        const done = name === 'gripper' || Math.abs(s.value - s.target) < 0.0005 ||
          (s.commit && now - s.commit >= Math.max(120, 4 * damping));
        if (done) pending.delete(name);
        publish(name, done ? s.target : s.value, done);
      }
      if (pending.size) frame = requestAnimationFrame(tick);
    }
    return {
      push(name, target, phase, initial) {
        if (!Number.isFinite(target) || !Number.isFinite(initial)) return;
        const now = performance.now();
        const s = pending.get(name) || { at: now - 16, value: initial };
        if (name === 'gripper' && phase === 'commit') {
          pending.delete(name);
          publish(name, target, true);
          return;
        }
        if (name !== 'gripper' && phase === 'input' && Math.abs(target - (s.target ?? initial)) < Math.PI / 180) return;
        s.target = target;
        s.commit = phase === 'commit' ? now : 0;
        pending.set(name, s);
        if (!frame) frame = requestAnimationFrame(tick);
      },
      clear() {
        cancelAnimationFrame(frame);
        frame = 0;
        pending.clear();
      }
    };
  }

  // Match ArmActions._validated_trajectory so gripper events share the arm clock.
  function retime(points) {
    let elapsed = 0;
    let previous = 0;
    return points.map((point, i) => {
      const stamp = point.time_from_start;
      const time = stamp.sec + stamp.nanosec / 1e9;
      const delta = i ? Math.max(...point.positions.map((v, j) =>
        Math.abs(v - points[i - 1].positions[j]))) : 0;
      elapsed += Math.max(time - previous, delta / 0.60);
      previous = time;
      const ns = Math.round(elapsed * 1e9);
      return { ...point, time_from_start: { sec: Math.floor(ns / 1e9), nanosec: ns % 1e9 } };
    });
  }

  window.DmMotion = { feedbackRenderer, sliderStream, retime };
})();
