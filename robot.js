/* robot.js: the UR10e arm and the Robotiq 2F-85 gripper as numbers.
   No drawing here, only "where is every joint" and "how do I get there".

   Joint positions and sizes come from Universal Robots' ur_description (ur10e),
   the gripper sizes from robotiq_2f_85.xacro, speeds from skills.py and joint_limits.yaml. */

const Robot = (() => {
  const PI = Math.PI, rad = d => d * PI / 180;

  // ---------- small matrix helpers (4 x 4, row by row) ----------
  const mul = (a, b) => {
    const r = new Array(16);
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++)
      r[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] + a[i * 4 + 2] * b[8 + j] + a[i * 4 + 3] * b[12 + j];
    return r;
  };
  // ROS style: turn by roll, pitch, yaw, then move by xyz
  const pose = ([x, y, z], [r, p, w] = [0, 0, 0]) => {
    const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(w), sy = Math.sin(w);
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
            -sp, cp * sr, cp * cr, z,
            0, 0, 0, 1];
  };
  const rotZ = a => [Math.cos(a), -Math.sin(a), 0, 0, Math.sin(a), Math.cos(a), 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  const invert = m => {                                   // for "turn + move" matrices only
    const [a, b, c, x, d, e, f, y, g, h, i, z] = m;
    return [a, d, g, -(a * x + d * y + g * z), b, e, h, -(b * x + e * y + h * z), c, f, i, -(c * x + f * y + i * z), 0, 0, 0, 1];
  };
  const fromQuat = ([x, y, z, w], [px, py, pz]) => [      // quaternion as in ROS: x, y, z, w
    1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), px,
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), py,
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), pz,
    0, 0, 0, 1];

  // ---------- the arm ----------
  // base_link stands 1 m above the floor, on the table
  const BASE = mul(pose([0, 0, 1.0]), pose([0, 0, 0], [0, 0, PI]));
  const JOINTS = [   // place of each joint on the part before it, and its top speed
    { name: "shoulder_pan_joint",  at: pose([0, 0, 0.1807]),                      speed: rad(120) },
    { name: "shoulder_lift_joint", at: pose([0, 0, 0], [PI / 2, 0, 0]),           speed: rad(120) },
    { name: "elbow_joint",         at: pose([-0.6127, 0, 0]),                     speed: rad(180) },
    { name: "wrist_1_joint",       at: pose([-0.57155, 0, 0.17415]),              speed: rad(180) },
    { name: "wrist_2_joint",       at: pose([0, -0.11985, 0], [PI / 2, 0, 0]),    speed: rad(180) },
    { name: "wrist_3_joint",       at: pose([0, 0.11655, 0], [PI / 2, PI, PI]),   speed: rad(180) },
  ];
  const ACCELERATION = 5.0;                               // rad/s2, joint_limits.yaml
  // wrist_3_link -> flange -> tool0
  const TOOL = mul(pose([0, 0, 0], [0, -PI / 2, -PI / 2]), pose([0, 0, 0], [PI / 2, 0, PI / 2]));

  // forward kinematics: joint angles in, place of every arm part (and tool0) out
  function links(q) {
    const out = []; let m = BASE;
    for (let i = 0; i < 6; i++) { m = mul(mul(m, JOINTS[i].at), rotZ(q[i])); out.push(m); }
    out.push(mul(m, TOOL));
    return out;
  }
  const tool = q => links(q)[6];

  // how far apart two poses are: 3 numbers for the position, 3 for the turn
  function difference(want, have) {
    const e = [want[3] - have[3], want[7] - have[7], want[11] - have[11]];
    const r = [];                                         // R = want * have^T
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
      r.push(want[i * 4] * have[j * 4] + want[i * 4 + 1] * have[j * 4 + 1] + want[i * 4 + 2] * have[j * 4 + 2]);
    const v = [r[7] - r[5], r[2] - r[6], r[3] - r[1]], s = Math.hypot(...v) / 2, c = (r[0] + r[4] + r[8] - 1) / 2;
    const k = s < 1e-9 ? 0.5 : Math.atan2(s, c) / (2 * s);
    return [...e, v[0] * k, v[1] * k, v[2] * k];
  }

  // inverse kinematics: small corrections from the angles we already have,
  // so the arm always keeps its natural "elbow up" shape
  function solve(want, start) {
    let q = start.slice();
    for (let round = 0; round < 40; round++) {
      const L = links(q), e = difference(want, L[6]);
      if (Math.hypot(e[0], e[1], e[2]) < 1e-7 && Math.hypot(e[3], e[4], e[5]) < 1e-7) return q;
      const p = [L[6][3], L[6][7], L[6][11]], A = [];
      for (let r = 0; r < 6; r++) A.push([0, 0, 0, 0, 0, 0, e[r]]);
      for (let i = 0; i < 6; i++) {                       // what a small turn of joint i does to the tool
        const z = [L[i][2], L[i][6], L[i][10]], d = [p[0] - L[i][3], p[1] - L[i][7], p[2] - L[i][11]];
        A[0][i] = z[1] * d[2] - z[2] * d[1]; A[1][i] = z[2] * d[0] - z[0] * d[2]; A[2][i] = z[0] * d[1] - z[1] * d[0];
        A[3][i] = z[0]; A[4][i] = z[1]; A[5][i] = z[2];
      }
      for (let c = 0; c < 6; c++) {                       // solve the 6 equations
        let b = c; for (let r = c + 1; r < 6; r++) if (Math.abs(A[r][c]) > Math.abs(A[b][c])) b = r;
        if (Math.abs(A[b][c]) < 1e-9) return null;
        [A[c], A[b]] = [A[b], A[c]];
        for (let r = 0; r < 6; r++) if (r !== c) { const f = A[r][c] / A[c][c]; for (let k = c; k < 7; k++) A[r][k] -= f * A[c][k]; }
      }
      const step = A.map((row, i) => row[6] / row[i]), big = Math.max(...step.map(Math.abs)), f = big > 0.3 ? 0.3 / big : 1;
      q = q.map((a, i) => a + f * step[i]);
    }
    return null;
  }

  // ---------- timed moves ----------
  // Speed up, cruise, slow down: fraction of the way (0 to 1) after t seconds
  function ramp(speed, accel) {
    const peak = Math.min(speed, Math.sqrt(accel)), up = peak / accel, total = 1 / peak + up;
    return { total, at(t) {
      if (t <= 0) return 0;
      if (t >= total) return 1;
      if (t < up) return accel * t * t / 2;
      if (t > total - up) return 1 - accel * (total - t) ** 2 / 2;
      return peak * (t - up / 2);
    } };
  }
  // A path is a list of joint angles. scale = 0.3 means 30 % of the robot's top speed.
  function timed(path, scale) {
    const n = path.length - 1; let speed = Infinity, accel = Infinity;
    for (let k = 0; k < n; k++) for (let i = 0; i < 6; i++) {
      const slope = Math.abs(path[k + 1][i] - path[k][i]) * n;
      if (slope > 1e-9) { speed = Math.min(speed, JOINTS[i].speed * scale / slope); accel = Math.min(accel, ACCELERATION * scale / slope); }
    }
    if (speed === Infinity) return { total: 0, at: () => path[n] };
    const r = ramp(speed, accel);
    return { total: r.total, at(t) {
      const s = r.at(t) * n, k = Math.min(n - 1, Math.floor(s)), f = s - k;
      return path[k].map((a, i) => a + f * (path[k + 1][i] - a));
    } };
  }
  // all joints turn together from one set of angles to another
  const jointMove = (from, to, scale) => timed([from, to], scale);

  // the tool slides along a straight line (and turns evenly on the way)
  function straightMove(from, xyz, quat, scale) {
    const a = tool(from), b = fromQuat(quat, xyz), d = difference(b, a);
    const angle = Math.hypot(d[3], d[4], d[5]), n = Math.max(2, Math.ceil(Math.max(Math.hypot(d[0], d[1], d[2]) / 0.004, angle / 0.03)));
    const axis = angle > 1e-9 ? [d[3] / angle, d[4] / angle, d[5] / angle] : [0, 0, 1], path = [from];
    for (let k = 1; k <= n; k++) {
      const f = k / n, h = angle * f / 2, s = Math.sin(h);
      const turn = fromQuat([axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(h)], [0, 0, 0]);
      const m = mul(turn, [a[0], a[1], a[2], 0, a[4], a[5], a[6], 0, a[8], a[9], a[10], 0, 0, 0, 0, 1]);
      m[3] = a[3] + d[0] * f; m[7] = a[7] + d[1] * f; m[11] = a[11] + d[2] * f;
      const q = solve(m, path[k - 1]);
      if (!q) return null;                                // cannot be reached
      path.push(q);
    }
    return timed(path, scale);
  }

  // ---------- the gripper ----------
  // One motor angle (0 = open, 0.8 = closed) moves all six finger joints.
  const FINGER = { base: 0.011, knuckle: [0.03060114, 0.05490452], inner: [0.0127, 0.06142],
                   finger: [0.03152616, -0.00376347], tip: [0.00563134, 0.04718515], pad: 0.0253 };
  const FINGER_SPEED = 0.5;                               // rad/s, robotiq_2f_85.xacro
  // distance between the two pads at finger angle a
  const gap = a => 2 * (FINGER.knuckle[0] + (FINGER.finger[0] + FINGER.tip[0]) * Math.cos(a)
                        - (FINGER.finger[1] + FINGER.tip[1]) * Math.sin(a) - FINGER.pad);
  // finger angle where the pads touch a part of this width
  function touchAngle(width) { let lo = 0, hi = 0.8; for (let i = 0; i < 40; i++) { const m = (lo + hi) / 2; gap(m) > width ? lo = m : hi = m; } return lo; }

  return { JOINTS, FINGER, FINGER_SPEED, BASE, mul, pose, invert, fromQuat, links, tool, solve, jointMove, straightMove, gap, touchAngle };
})();
if (typeof module !== "undefined") module.exports = Robot;
