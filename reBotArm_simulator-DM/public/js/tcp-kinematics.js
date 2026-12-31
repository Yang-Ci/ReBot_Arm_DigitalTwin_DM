(function () {
  'use strict';

  const { Matrix4, Quaternion, Vector3, MathUtils: { clamp } } = THREE;
  const REACHED = 0.0015;
  const MAX_JOINT_SPEED = 2.8;
  const POSE_POSITION_EPS = 0.0005;
  const POSE_ANGLE_EPS = Math.PI / 720;
  const POSE_GAIN = 16;
  const MAX_PIVOT_DRIFT = 0.001;

  // Compile the fixed URDF transforms once. Evaluating a trial pose then
  // touches only the arm chain, never the rendered meshes or control state.
  function createTcpKinematics(root, tcp, arm) {
    const path = [];
    for (let node = tcp; node !== root; node = node.parent) path.push(node);
    const joints = [];
    const fixed = new Matrix4();
    for (const node of path.reverse()) {
      const def = arm[joints.length];
      if (def && node.name === def.name) {
        const rest = new Matrix4().compose(node.position, node.origQuaternion || node.quaternion, node.scale);
        joints.push({ ...def, axis: node.axis.clone(), base: fixed.clone().multiply(rest), world: new Matrix4() });
        fixed.identity();
      } else {
        node.updateMatrix();
        fixed.multiply(node.matrix);
      }
    }
    if (joints.length !== arm.length) throw new Error('Incomplete DM arm chain');

    const transform = new Matrix4();
    const rotation = new Matrix4();
    function forward(angles, offset) {
      root.updateWorldMatrix(true, false);
      transform.copy(root.matrixWorld);
      for (const joint of joints) {
        const angle = clamp(angles[joint.name], joint.min, joint.max);
        joint.world.multiplyMatrices(transform, joint.base);
        rotation.makeRotationAxis(joint.axis, angle);
        transform.multiplyMatrices(joint.world, rotation);
      }
      transform.multiply(fixed);
      return offset ? offset.clone().applyMatrix4(transform) : new Vector3().setFromMatrixPosition(transform);
    }

    // For revolute joints, d(TCP)/dq = world axis x (TCP - joint origin).
    function jacobianAt(tip, angular) {
      const radius = new Vector3();
      return joints.map(({ axis, world }) => {
        radius.setFromMatrixPosition(world).sub(tip).negate();
        const direction = axis.clone().transformDirection(world);
        if (angular) angular.push(direction.clone());
        return direction.cross(radius);
      });
    }

    function orientation() {
      return new Quaternion().setFromRotationMatrix(transform).normalize();
    }

    // The centre handle retains the original position-only solver. An axis
    // or a ring supplies a target attitude as well, in the same world frame.
    function step(angles, target, dt, attitude, fixedPivot = false) {
      const count = Math.max(1, Math.ceil(dt / (attitude ? 0.008 : 0.016)));
      const interval = dt / count;
      const maxStep = MAX_JOINT_SPEED * interval;
      let pose = angles;
      let tip = forward(pose);
      let distance = tip.distanceTo(target);
      let turn = attitude && rotationError(attitude, orientation());
      let blocked = false;
      const reached = () => turn ? distance < POSE_POSITION_EPS && turn.length() < POSE_ANGLE_EPS : distance < REACHED;
      for (let i = 0; i < count && !reached() && interval > 0; i += 1) {
        const error = target.clone().sub(tip);
        let delta;
        if (turn) {
          const angular = [];
          const linear = jacobianAt(tip, angular);
          // Track a short arc even when the requested turn is large. Scale
          // all six increments together up to the first rate or joint limit,
          // so a clipped wrist does not pull the TCP off its pivot.
          const arc = turn.clone().clampLength(0, MAX_JOINT_SPEED / POSE_GAIN);
          delta = poseStep(joints, pose, linear, angular, error, arc);
          let gain = POSE_GAIN * interval;
          joints.forEach(({ name, min, max }, j) => {
            if (!delta[j]) return;
            const room = delta[j] > 0 ? max - pose[name] : pose[name] - min;
            gain = Math.min(gain, Math.min(maxStep, room) / Math.abs(delta[j]));
          });
          for (let j = 0; j < delta.length; j++) delta[j] *= gain;
        } else {
          delta = dampedStep(jacobianAt(tip), error.multiplyScalar(clamp(12 * interval, 0.08, 0.65)));
        }
        const next = {};
        joints.forEach(({ name, min, max }, index) => {
          const change = clamp(delta[index], -maxStep, maxStep);
          next[name] = clamp(pose[name] + change, min, max);
        });
        const nextTip = forward(next);
        const nextDistance = nextTip.distanceTo(target);
        // A rotation at a limit may be impossible. Reject trial poses that
        // leave the pivot tolerance before applying or publishing any angles.
        if (fixedPivot && nextDistance > MAX_PIVOT_DRIFT && nextDistance >= distance) {
          blocked = true;
          break;
        }
        pose = next;
        tip = nextTip;
        distance = nextDistance;
        if (attitude) turn = rotationError(attitude, orientation());
      }
      return {
        angles: pose === angles ? null : pose, error: distance,
        angleError: turn ? turn.length() : 0, reached: reached(), blocked
      };
    }

    return {
      forward, pose: angles => ({ position: forward(angles), orientation: orientation() }),
      jacobian: angles => jacobianAt(forward(angles)), step
    };
  }

  // Log of target * current^-1. q and -q describe the same rotation.
  function rotationError(target, current) {
    const q = target.clone().multiply(current.invert()).normalize();
    const v = new Vector3(q.x, q.y, q.z);
    const s = v.length();
    if (s < 1e-12) return v.set(0, 0, 0);
    return v.multiplyScalar(2 * Math.atan2(s, Math.abs(q.w)) * (q.w < 0 ? -1 : 1) / s);
  }

  // Weighted pose DLS. Give the TCP position priority at joint limits.
  // A blocked joint is removed and the remaining columns are solved again.
  function poseStep(joints, pose, linear, angular, error, turn) {
    const n = joints.length;
    const weight2 = 0.018 ** 2; // angular scale in metres per radian
    const damping2 = 0.002 ** 2;
    const active = joints.map((_, i) => i);
    const delta = new Float64Array(n);
    const lower = new Float64Array(n * n);
    while (active.length) {
      // Cholesky solve of (J^T W J + damping^2 I) dq = J^T W e.
      for (const i of active) {
        let rhs = linear[i].dot(error) + weight2 * angular[i].dot(turn);
        for (const j of active) {
          if (j > i) break;
          let v = linear[i].dot(linear[j]) + weight2 * angular[i].dot(angular[j]);
          for (const k of active) {
            if (k >= j) break;
            v -= lower[i * n + k] * lower[j * n + k];
          }
          if (i === j) {
            lower[i * n + i] = Math.sqrt(v + damping2);
            delta[i] = rhs / lower[i * n + i];
          } else {
            lower[i * n + j] = v / lower[j * n + j];
            rhs -= lower[i * n + j] * delta[j];
          }
        }
      }
      for (let a = active.length - 1; a >= 0; a--) {
        const i = active[a];
        for (let b = a + 1; b < active.length; b++) {
          const j = active[b];
          delta[i] -= lower[j * n + i] * delta[j];
        }
        delta[i] /= lower[i * n + i];
      }
      const blocked = active.findIndex(i => {
        const { name, min, max } = joints[i];
        return (pose[name] <= min + 1e-10 && delta[i] < 0) || (pose[name] >= max - 1e-10 && delta[i] > 0);
      });
      if (blocked < 0) break;
      delta[active[blocked]] = 0;
      active.splice(blocked, 1);
    }
    return delta;
  }

  function dampedStep(columns, error) {
    // Only six entries of the symmetric Gram matrix J J^T are distinct.
    let xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (const { x, y, z } of columns) {
      xx += x * x; xy += x * y; xz += x * z;
      yy += y * y; yz += y * z; zz += z * z;
    }
    const det = xx * (yy * zz - yz * yz) - xy * (xy * zz - yz * xz) + xz * (xy * yz - yy * xz);
    const scale = (xx + yy + zz) / 3;
    const normalized = Math.max(0, det) / Math.max(scale ** 3, 1e-12);
    const singularity = clamp(1 - normalized / 0.08, 0, 1);
    const lambda2 = (0.018 + (0.075 - 0.018) * singularity ** 2) ** 2;

    // Cholesky solve (J J^T + lambda^2 I) y = error. Positive damping
    // keeps this positive definite even when an axis loses leverage.
    const l11 = Math.sqrt(xx + lambda2);
    const l21 = xy / l11, l31 = xz / l11;
    const l22 = Math.sqrt(yy + lambda2 - l21 * l21);
    const l32 = (yz - l31 * l21) / l22;
    const l33 = Math.sqrt(zz + lambda2 - l31 * l31 - l32 * l32);
    const a = error.x / l11;
    const b = (error.y - l21 * a) / l22;
    const z = (error.z - l31 * a - l32 * b) / (l33 * l33);
    const y = (b - l32 * z) / l22;
    const x = (a - l21 * y - l31 * z) / l11;
    const solution = new Vector3(x, y, z);
    return columns.map(column => column.dot(solution));
  }

  window.createTcpKinematics = createTcpKinematics;
})();
