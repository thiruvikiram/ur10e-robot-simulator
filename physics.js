/* physics.js: the same work cell for the physics engine MuJoCo.
   MuJoCo works out every contact, friction force and fall while you watch.
   Nothing is fixed to the gripper: a part stays in the hand only because the pads press on it.

   Sizes and positions: workcell.sdf and cell.js. Arm masses: Universal Robots' ur_description (ur10e). */

const Physics = (() => {
  const PI = Math.PI, STEP = 0.002;                        // one physics step is 2 milliseconds
  const PAD_FRICTION = 1.0, PART_FRICTION = 0.6;           // rubber pads, plastic parts
  const GRIP_LIMIT = 5;                                    // strongest squeeze of the gripper motor (Nm), about 45 N at the pads
  const MASS = { cube: 0.05, cylinder: 0.05, rectangle: 0.06 };
  const ARM = ["shoulder", "upper_arm", "forearm", "wrist_1", "wrist_2", "wrist_3"];
  // mass, centre of mass, turn of the inertia frame, inertia (xx xy xz yy yz zz)
  const LINKS = [
    { m: 7.369,  c: [0.021, -0.027, 0],     turn: PI / 2,  I: [0.03408, 0.00002, -0.00425, 0.03529, 0.00008, 0.02156] },
    { m: 13.051, c: [-0.2327, 0, 0.158],    turn: 0,       I: [0.02814, 0.00005, -0.01561, 0.77068, 0.00002, 0.76943] },
    { m: 3.989,  c: [-0.33155, 0, 0.068],   turn: 0,       I: [0.01014, 0.00008, 0.00916, 0.30928, 0, 0.30646] },
    { m: 2.1,    c: [0, -0.018, 0.007],     turn: PI / 2,  I: [0.00296, -0.00001, 0, 0.00222, -0.00024, 0.00258] },
    { m: 1.98,   c: [0, 0.018, -0.007],     turn: -PI / 2, I: [0.00296, -0.00001, 0, 0.00222, -0.00024, 0.00258] },
    { m: 0.615,  c: [0, 0, -0.026],         turn: 0,       I: [0.0004, 0, 0, 0.00041, 0, 0.00034] },
  ];
  // joint motors: stiffness, damping, strongest torque (Nm)
  const MOTORS = [[12000, 700, 330], [12000, 700, 330], [9000, 500, 150], [3000, 120, 54], [3000, 120, 54], [3000, 120, 54]];

  const n = (...a) => a.map(x => +x.toFixed(7)).join(" ");
  function inertia(l) {                                    // turned into the frame of the arm part: xx yy zz xy xz yz
    const c = Math.cos(l.turn), s = Math.sin(l.turn), Q = [[1, 0, 0], [0, c, -s], [0, s, c]], [xx, xy, xz, yy, yz, zz] = l.I;
    const I = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const A = Q.map(q => [0, 1, 2].map(j => dot(q, I.map(r => r[j])))), O = A.map(r => Q.map(q => dot(r, q)));
    return [O[0][0], O[1][1], O[2][2], O[0][1], O[0][2], O[1][2]];
  }
  function at(m) {                                         // 4 x 4 matrix -> pos and quat (w x y z)
    const d = [m[0] + m[5] + m[10], m[0] - m[5] - m[10], m[5] - m[0] - m[10], m[10] - m[0] - m[5]], k = d.indexOf(Math.max(...d));
    const s = Math.sqrt(d[k] + 1) * 2, a = m[9] - m[6], b = m[2] - m[8], c = m[4] - m[1], e = m[1] + m[4], f = m[2] + m[8], g = m[6] + m[9];
    const q = [[s * s / 4, a, b, c], [a, s * s / 4, e, f], [b, e, s * s / 4, g], [c, f, g, s * s / 4]][k].map(v => v / s);
    return `pos="${n(m[3], m[7], m[11])}" quat="${n(...q)}"`;
  }

  // ---------- the work cell as a MuJoCo model ----------
  function model(PARTS) {
    const box = (size, pos) => `<geom type="box" size="${n(...size.map(x => x / 2))}" pos="${n(...pos)}"/>`;
    let still = `<geom type="plane" size="5 5 0.1"/>` + box([1, 2.3, 1], [0.3, 0, 0.5]);
    for (const y of [-0.38, -0.78]) {                      // two trays on two scales
      still += box([0.4, 0.3, 0.04], [0.5, y, 1.02]) + box([0.4, 0.3, 0.01], [0.5, y, 1.046]);
      for (const s of [1, -1]) still += box([0.01, 0.3, 0.05], [0.5 + s * 0.195, y, 1.066]) + box([0.38, 0.01, 0.05], [0.5, y + s * 0.145, 1.066]);
    }
    still += `<geom type="cylinder" size="0.25 0.005" pos="0.5 0.55 1.005"/>` + box([0.03, 0.03, 0.5], [0.5, 0.87, 1.5]);   // bin floor, camera post
    for (let i = 0; i < 32; i++) {
      const a = i * PI / 16; still += `<geom type="box" size="0.005 0.0256 0.125" pos="${n(0.5 + 0.245 * Math.cos(a), 0.55 + 0.245 * Math.sin(a), 1.125)}" euler="0 0 ${n(a)}"/>`;
    }
    let parts = "", meshes = "";
    for (const [name, p] of Object.entries(PARTS)) {
      let shape = `type="box" size="${n(...p.size.map(x => x / 2))}"`;
      if (p.round) {                                       // 12 flat sides, 4 cm from side to side, as in Gazebo
        const r = p.size[0] / 2 / Math.cos(PI / 12), v = [];
        for (let i = 0; i < 12; i++) for (const s of [1, -1]) v.push(n(r * Math.cos(PI / 12 + i * PI / 6), r * Math.sin(PI / 12 + i * PI / 6), s * p.size[2] / 2));
        meshes += `<mesh name="twelve" vertex="${v.join("  ")}"/>`; shape = `type="mesh" mesh="twelve"`;
      }
      parts += `<body name="${name}" pos="${n(...p.at)}"><freejoint name="${name}"/><geom ${shape} mass="${MASS[name.split("_")[1]]}" class="part"/></body>`;
    }
    const F = Robot.FINGER, solid = (m, c, i) => `<inertial mass="${m}" pos="${n(...c)}" fullinertia="${i}"/>`;
    const side = (k, s) => {                               // one finger: knuckle and finger, fingertip with two pads, inner bar
      const range = r => s * r > 0 ? "0 0.82" : "-0.82 0";
      meshes += `<mesh name="${k}wedge" vertex="${[-0.0123, 0.0113].flatMap(y => [[-0.0235, 0.004], [0.0045, 0.004], [-0.0235, 0.0505], [-0.0192, 0.0505]].map(([x, z]) => n(s * x, y, z))).join("  ")}"/>`;
      return `<body name="${k}_knuckle" pos="${n(s * F.knuckle[0], 0, F.knuckle[1])}">${solid(0.05645, [s * 0.027, 0, 0.008], "1.6e-5 2.2e-5 1.2e-5 0 0 0")}
        <joint name="${k}_knuckle" axis="0 -1 0" range="${range(1)}" class="finger"/><geom type="box" size="0.012 0.0105 0.02" pos="${n(s * (F.finger[0] + 0.004), 0, F.finger[1] + 0.022)}" class="finger"/>
        <body name="${k}_tip" pos="${n(s * (F.finger[0] + F.tip[0]), 0, F.finger[1] + F.tip[1])}">${solid(0.0427, [-s * 0.0146, 0, 0.0165], "1.05e-5 1.2e-5 4.3e-6 0 0 0")}
          <joint name="${k}_tip" axis="0 -1 0" range="${range(-1)}" class="finger"/><geom type="mesh" mesh="${k}wedge" class="finger"/>
          ${[0.0165, 0.0395].map(z => `<geom class="pad" size="0.002 0.011 0.0115" pos="${n(-s * (F.pad - 0.002), 0, z)}"/>`).join("")}</body></body>
        <body name="${k}_inner" pos="${n(s * F.inner[0], 0, F.inner[1])}">${solid(0.0297, [s * 0.019, 0, 0.0225], "9.6e-6 8.7e-6 8.2e-6 0 0 0")}<joint name="${k}_inner" axis="0 -1 0" range="${range(1)}" class="finger"/></body>`;
    };
    const zero = Robot.links([0, 0, 0, 0, 0, 0]);
    let arm = `<body name="hand" ${at(Robot.mul(Robot.invert(zero[5]), zero[6]))} gravcomp="1">${solid(0.7, [0, 0, 0.04], "6e-4 6e-4 4.5e-4 0 0 0")}<geom type="cylinder" size="0.037 0.03" pos="0 0 0.035" class="finger"/>
      <body name="palm" pos="0 0 ${F.base}">${solid(0.05, [0, 0, 0.05], "2e-5 2e-5 2e-5 0 0 0")}${side("l", 1)}${side("r", -1)}</body></body>`;
    for (let i = 5; i >= 0; i--) arm = `<body name="${ARM[i]}" ${at(Robot.JOINTS[i].at)} gravcomp="1">${solid(LINKS[i].m, LINKS[i].c, n(...inertia(LINKS[i])))}<joint name="q${i}" axis="0 0 1" class="arm"/>${arm}</body>`;
    // one motor moves all six finger joints
    const follow = [["r_knuckle", -1], ["l_inner", 1], ["r_inner", -1], ["l_tip", -1], ["r_tip", 1]];
    return `<mujoco model="UR10e cell"><compiler angle="radian" eulerseq="XYZ" autolimits="true"/>
      <option timestep="${STEP}" integrator="implicitfast" cone="elliptic" impratio="10" gravity="0 0 -9.81"/><size memory="24M"/>
      <default><geom friction="${PART_FRICTION} 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <default class="part"><geom condim="4" friction="${PART_FRICTION} 0.003 0.0001"/></default>
        <default class="pad"><geom type="box" condim="4" friction="${PAD_FRICTION} 0.005 0.0001" priority="1" mass="0"/></default>
        <default class="finger"><geom contype="2" conaffinity="1" mass="0"/><joint armature="0.002" damping="0.02"/></default>
        <default class="arm"><joint armature="0.1" damping="2"/></default></default>
      <asset>${"\u0000"}</asset>
      <worldbody>${still}${parts}<body name="base" ${at(Robot.BASE)}>${arm}</body></worldbody>
      <contact>${["l", "r"].map(k => `<exclude body1="palm" body2="${k}_knuckle"/><exclude body1="hand" body2="${k}_knuckle"/>`).join("")}</contact>
      <tendon><fixed name="grip"><joint joint="l_knuckle" coef="0.5"/><joint joint="r_knuckle" coef="-0.5"/></fixed></tendon>
      <equality>${follow.map(([j, c]) => `<joint joint1="${j}" joint2="l_knuckle" polycoef="0 ${c} 0 0 0" solref="0.004 1" solimp="0.95 0.99 0.001"/>`).join("")}</equality>
      <actuator>${MOTORS.map(([kp, kv, max], i) => `<general joint="q${i}" gainprm="${kp}" biastype="affine" biasprm="0 -${kp} -${kv}" forcerange="-${max} ${max}"/>`).join("")}
        <general tendon="grip" gainprm="60" biastype="affine" biasprm="0 -60 -4" forcerange="-${GRIP_LIMIT} ${GRIP_LIMIT}"/></actuator></mujoco>`.replace("\u0000", meshes);
  }

  // ---------- start the engine ----------
  async function create(PARTS, home) {
    const engine = await (await import("./lib/mujoco/mujoco.js")).default();
    const m = engine.MjModel.from_xml_string(model(PARTS)), d = new engine.MjData(m), first = v => typeof v === "number" ? v : Number(v[0]);
    const spot = name => first(m.jnt(name).qposadr), Q = [0, 1, 2, 3, 4, 5].map(i => spot("q" + i)), L = spot("l_knuckle"), R = spot("r_knuckle");
    const P = Object.fromEntries(Object.keys(PARTS).map(name => [name, spot(name)])), lag = MOTORS.map(([kp, kv]) => kv / kp);
    let before = home.slice();
    function reset() {
      engine.mj_resetData(m, d); const q = d.qpos; home.forEach((a, i) => { q[Q[i]] = a; }); before = home.slice(); engine.mj_forward(m, d);
    }
    // one step of 2 ms: tell the motors where to go, then let the engine work out all forces
    function step(arm, finger) {
      const c = d.ctrl; for (let i = 0; i < 6; i++) c[i] = arm[i] + lag[i] * (arm[i] - before[i]) / STEP;
      before = arm; c[6] = finger; engine.mj_step(m, d);
    }
    const arm = () => { const q = d.qpos; return Q.map(i => q[i]); };            // where the arm really is
    const fingers = () => { const q = d.qpos; return [q[L], -q[R]]; };           // left and right finger angle
    const part = name => Array.from(d.qpos.subarray(P[name], P[name] + 7));      // x y z and quaternion w x y z
    function put(name, pose) { d.qpos.set(pose, P[name]); engine.mj_forward(m, d); }
    reset();
    return { STEP, reset, step, arm, fingers, part, put };
  }
  return { create };
})();
