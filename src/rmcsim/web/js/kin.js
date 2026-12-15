// Generic Denavit-Hartenberg evaluator. It contains NO robot-specific maths:
// the DH table comes from the server (rmc.kinematics.arm_chain) and every
// derived quantity (FK report, IK, Jacobian, ...) is computed by Python.
// This only lets the 3D hierarchy follow the sliders at 60 Hz without a round trip.
// tests/test_rmcsim_web.py checks it against the Python implementation.

/** Standard DH link transform A = Rz(theta) Tz(d) Tx(a) Rx(alpha), row-major 4x4. */
export function dhTransform(theta, d, a, alpha) {
  const ct = Math.cos(theta), st = Math.sin(theta), ca = Math.cos(alpha), sa = Math.sin(alpha);
  return [
    ct, -st * ca, st * sa, a * ct,
    st, ct * ca, -ct * sa, a * st,
    0, sa, ca, d,
    0, 0, 0, 1,
  ];
}

/** Relative transform of joint i for joint value q. joint = {type, theta, d, a, alpha}. */
export function jointTransform(joint, q) {
  return joint.type === 'R'
    ? dhTransform(joint.theta + q, joint.d, joint.a, joint.alpha)
    : dhTransform(joint.theta, joint.d + q, joint.a, joint.alpha);
}

export function mul4(A, B) {
  const C = new Array(16).fill(0);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += A[i * 4 + k] * B[k * 4 + j];
      C[i * 4 + j] = s;
    }
  return C;
}

/** [T_B0, T_B1, ..., T_Bn] as row-major 16-arrays. */
export function chainFrames(model, q) {
  const frames = [model.base.slice()];
  model.joints.forEach((j, i) => frames.push(mul4(frames[i], jointTransform(j, q[i]))));
  return frames;
}

export const positionOf = (T) => [T[3], T[7], T[11]];
