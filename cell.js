/* cell.js: the 3D work cell, drawn with three.js.
   Sizes, positions and colours are the ones from workcell.sdf, workcell.xacro and wrist_camera.xacro.
   x points away from the robot, y to its left, z up, all in metres, just like in Gazebo. */

const Cell = (() => {
  const PI = Math.PI;
  THREE.Object3D.DefaultUp.set(0, 0, 1);

  // the nine parts: where they lie in tray A, their size and their Gazebo colour
  const PARTS = {
    red_cube:       { at: [0.410, -0.470, 1.074], size: [0.04, 0.04, 0.04], color: [0.85, 0.10, 0.10] },
    green_cube:     { at: [0.500, -0.470, 1.074], size: [0.04, 0.04, 0.04], color: [0.10, 0.70, 0.20] },
    yellow_cube:    { at: [0.590, -0.470, 1.074], size: [0.04, 0.04, 0.04], color: [0.95, 0.80, 0.00] },
    white_cube:     { at: [0.410, -0.380, 1.074], size: [0.04, 0.04, 0.04], color: [0.95, 0.95, 0.95] },
    orange_cube:    { at: [0.500, -0.380, 1.074], size: [0.04, 0.04, 0.04], color: [1.00, 0.45, 0.00] },
    purple_cube:    { at: [0.590, -0.380, 1.074], size: [0.04, 0.04, 0.04], color: [0.55, 0.20, 0.75] },
    brown_cylinder: { at: [0.500, -0.290, 1.079], size: [0.04, 0.04, 0.05], color: [0.50, 0.30, 0.12], round: true },
    pink_rectangle: { at: [0.390, -0.290, 1.069], size: [0.08, 0.04, 0.03], color: [1.00, 0.40, 0.70] },
    cyan_rectangle: { at: [0.610, -0.290, 1.069], size: [0.08, 0.04, 0.03], color: [0.00, 0.75, 0.80] },
  };
  const BIN_FLOOR = 1.01;                                  // top of the bin's bottom plate

  function create(canvas) {
    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    renderer.outputEncoding = THREE.sRGBEncoding;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    const scene = new THREE.Scene();
    const sky = 0xd9d9d9;
    scene.background = new THREE.Color(sky);
    scene.fog = new THREE.Fog(sky, 4, 16);                 // the floor fades into the background

    // ---------- light: one sun from the same direction as in Gazebo, plus soft light from everywhere ----------
    const sun = new THREE.DirectionalLight(0xffffff, 0.56);
    sun.position.set(0.4 + 0.5 * 4, -0.1 * 4, 1 + 0.9 * 4);
    sun.target.position.set(0.4, 0, 1);
    sun.castShadow = true;
    Object.assign(sun.shadow.camera, { left: -1.9, right: 1.9, top: 1.9, bottom: -1.9, near: 0.5, far: 8 });
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.004; sun.shadow.radius = 2.2;
    scene.add(sun, sun.target, new THREE.HemisphereLight(0xffffff, 0xc4c4c4, 0.24));

    // ---------- helpers ----------
    const paint = (rgb, extra) => new THREE.MeshStandardMaterial({ color: new THREE.Color().setRGB(...rgb), roughness: 0.75, metalness: 0, ...extra });
    const M = {
      floor: paint([0.80, 0.80, 0.80], { roughness: 1 }), table: paint([0.92, 0.92, 0.92], { roughness: 0.95 }),
      anthracite: paint([0.22, 0.24, 0.27]), scale: paint([0.40, 0.40, 0.43]), aluminium: paint([0.80, 0.81, 0.83], { roughness: 0.5 }),
      dark: paint([0.08, 0.08, 0.09]), camera: paint([0.93, 0.93, 0.94], { roughness: 0.4, emissive: new THREE.Color().setRGB(0.3, 0.3, 0.3) }), lens: paint([0.02, 0.02, 0.025], { roughness: 0.2 }),
      display: paint([0.1, 0.3, 0.9], { emissive: new THREE.Color().setRGB(0.1, 0.3, 0.9) }),
    };
    const shadows = (o, cast = true) => { o.castShadow = cast; o.receiveShadow = true; return o; };
    const box = (parent, material, size, at, rpy = [0, 0, 0]) => {
      const m = shadows(new THREE.Mesh(new THREE.BoxGeometry(...size), material));
      m.position.set(...at); m.rotation.set(...rpy, "ZYX"); parent.add(m); return m;
    };
    const group = (parent, at = [0, 0, 0], rpy = [0, 0, 0]) => {
      const g = new THREE.Group(); g.position.set(...at); g.rotation.set(...rpy, "ZYX"); parent.add(g); return g;
    };

    // ---------- floor and table ----------
    const floor = shadows(new THREE.Mesh(new THREE.PlaneGeometry(60, 60), M.floor), false);
    const grid = new THREE.GridHelper(40, 40, 0x4c4c4c, 0x4c4c4c);
    grid.rotation.x = PI / 2; grid.position.z = 0.003; grid.material.transparent = true; grid.material.opacity = 0.6;
    scene.add(floor, grid);
    box(scene, M.table, [1, 2.3, 1], [0.3, 0, 0.5]);

    // ---------- two trays on two scales ----------
    for (const y of [-0.38, -0.78]) {
      box(scene, M.scale, [0.4, 0.3, 0.04], [0.5, y, 1.02]);
      box(scene, M.display, [0.01, 0.12, 0.03], [0.705, y, 1.02]).castShadow = false;
      const tray = group(scene, [0.5, y, 1.041]);
      box(tray, M.anthracite, [0.4, 0.3, 0.01], [0, 0, 0.005]);
      for (const s of [1, -1]) {
        box(tray, M.anthracite, [0.01, 0.3, 0.05], [s * 0.195, 0, 0.025]);
        box(tray, M.anthracite, [0.38, 0.01, 0.05], [0, s * 0.145, 0.025]);
      }
    }

    // ---------- round bin: a bottom plate and 32 wall pieces ----------
    const bin = group(scene, [0.5, 0.55, 1.0]);
    const plate = shadows(new THREE.Mesh(new THREE.CylinderGeometry(0.245, 0.245, 0.01, 64), M.anthracite));
    plate.rotation.x = PI / 2; plate.position.z = 0.005; bin.add(plate);
    const wall = shadows(new THREE.InstancedMesh(new THREE.BoxGeometry(0.01, 0.0496, 0.25), M.anthracite, 32)), spot = new THREE.Object3D();
    for (let i = 0; i < 32; i++) {
      const a = i * PI / 16; spot.position.set(0.245 * Math.cos(a), 0.245 * Math.sin(a), 0.125); spot.rotation.set(0, 0, a); spot.updateMatrix(); wall.setMatrixAt(i, spot.matrix);
    }
    bin.add(wall);

    // ---------- the camera housings, cameras.js takes the pictures ----------
    const mounts = {};
    const housing = (name, parent) => {                            // 90 x 25 x 25 mm with round ends, looks along +x
      mounts[name] = parent;
      const s = new THREE.Shape(), r = 0.0105, w = 0.0325;
      s.absarc(w, 0, r, -PI / 2, PI / 2); s.absarc(-w, 0, r, PI / 2, PI * 1.5);
      const body = shadows(new THREE.Mesh(new THREE.ExtrudeGeometry(s, { depth: 0.021, bevelSize: 0.002, bevelThickness: 0.002, bevelSegments: 2, curveSegments: 14 }), M.camera));
      const turn = group(parent, [0, 0, 0], [PI / 2, 0, PI / 2]); body.position.z = -0.0105; turn.add(body);
      for (const [x, d] of [[-0.03, 0.0045], [-0.012, 0.0035], [0.012, 0.0045], [0.03, 0.0045]]) {
        const l = new THREE.Mesh(new THREE.CylinderGeometry(d, d, 0.0006, 20), M.lens); l.rotation.x = PI / 2; l.position.set(x, 0, 0.0127); turn.add(l);
      }
    };
    const stand = group(scene, [0.5, 0.80, 1.25]);         // bin camera on its post
    box(stand, M.aluminium, [0.05, 0.10, 0.05], [0, 0.05, -0.035]);
    box(stand, M.aluminium, [0.03, 0.03, 0.50], [0, 0.07, 0.25]);
    box(stand, M.aluminium, [0.03, 0.06, 0.02], [0, 0.045, 0.515]);
    box(stand, M.dark, [0.06, 0.05, 0.008], [0, 0.012, 0.521]);
    housing("bin", group(stand, [0, 0, 0.50], [0, 1.1519, -1.5708]));
    const portal = group(scene, [0.4, 0, 0]);              // overview camera on its portal
    for (const s of [1, -1]) {
      box(portal, M.dark, [0.20, 0.20, 0.012], [0, s * 1.4, 0.006]);
      box(portal, M.aluminium, [0.045, 0.045, 2.843], [0, s * 1.4, 1.4335]);
      box(portal, M.aluminium, [0.03, 0.12, 0.12], [0, s * 1.34, 2.80], [s * 0.7854, 0, 0]);
    }
    box(portal, M.aluminium, [0.045, 2.845, 0.045], [0, 0, 2.8775]);
    box(portal, M.dark, [0.14, 0.10, 0.008], [0, 0, 2.851]);
    box(portal, M.dark, [0.03, 0.03, 0.035], [0, 0, 2.83]);
    housing("overview", group(portal, [0, 0, 2.80], [0, 1.5708, 3.1416]));

    // ---------- the parts ----------
    const parts = {};
    for (const [name, p] of Object.entries(PARTS)) {
      let g = new THREE.BoxGeometry(...p.size);
      if (p.round) {                                       // 12 flat sides, 4 cm from side to side
        g = new THREE.CylinderGeometry(p.size[0] / 2 / Math.cos(PI / 12), p.size[0] / 2 / Math.cos(PI / 12), p.size[2], 12);
        g.rotateX(PI / 2); g.rotateZ(PI / 12);
      }
      const mesh = shadows(new THREE.Mesh(g, paint(p.color, { flatShading: true })));
      scene.add(mesh); parts[name] = { ...p, name, mesh, place: "tray" };
      mesh.position.set(...p.at);
    }

    // ---------- robot arm and gripper ----------
    const arm = [], rig = new THREE.Group(), fingers = {}; scene.add(rig);
    for (let i = 0; i < 7; i++) { const g = new THREE.Group(); g.matrixAutoUpdate = false; rig.add(g); arm.push(g); }
    const place = (g, m) => { g.matrix.set(...m); g.matrixWorldNeedsUpdate = true; };
    const hand = arm[6];                                   // moves with tool0
    box(hand, paint([0.75, 0.76, 0.78], { roughness: 0.5 }), [0.05, 0.05, 0.005], [0, -0.062, 0.0025]);   // camera bracket
    housing("wrist", group(hand, [0, -0.072, 0.0175], [-PI / 2, -PI / 2, 0]));

    function addRobot(models) {
      const bytes = (text, Type) => new Type(Uint8Array.from(atob(text), c => c.charCodeAt(0)).buffer);
      const cache = {};
      const model = (parent, name, at, rpy) => {
        const g = group(parent, at, rpy);
        for (const m of models[name]) {
          const pos = bytes(m.pos, Uint16Array), xyz = new Float32Array(pos.length);
          for (let i = 0; i < pos.length; i++) xyz[i] = m.lo[i % 3] + pos[i] / 65535 * (m.hi[i % 3] - m.lo[i % 3]);
          const b = new THREE.BufferGeometry();
          b.setAttribute("position", new THREE.BufferAttribute(xyz, 3));
          b.setAttribute("normal", new THREE.BufferAttribute(bytes(m.nrm, Int8Array), 3, true));
          b.setIndex(new THREE.BufferAttribute(bytes(m.idx, Uint16Array), 1));
          g.add(shadows(new THREE.Mesh(b, cache[m.color] ??= paint(m.color, { roughness: 0.5 }))));
        }
        return g;
      };
      const foot = new THREE.Group(); foot.matrixAutoUpdate = false; place(foot, Robot.BASE); rig.add(foot);
      model(foot, "base", [0, 0, 0], [0, 0, PI]);
      model(arm[0], "shoulder", [0, 0, 0], [0, 0, PI]);
      model(arm[1], "upperarm", [0, 0, 0.1762], [PI / 2, 0, -PI / 2]);
      model(arm[2], "forearm", [0, 0, 0.0393], [PI / 2, 0, -PI / 2]);
      model(arm[3], "wrist1", [0, 0, -0.135], [PI / 2, 0, 0]);
      model(arm[4], "wrist2", [0, 0, -0.12], [0, 0, 0]);
      model(arm[5], "wrist3", [0, -0.0005, -0.1168], [PI / 2, 0, 0]);
      const F = Robot.FINGER, palm = group(hand, [0, 0, F.base]);
      model(hand, "rq_adapter"); model(palm, "rq_base");
      for (const [side, s] of [["l", 1], ["r", -1]]) {
        const knuckle = model(palm, `rq_${side}knuckle`, [s * F.knuckle[0], 0, F.knuckle[1]]);
        const finger = model(knuckle, `rq_${side}finger`, [s * F.finger[0], 0, F.finger[1]]);
        const tip = model(finger, `rq_${side}tip`, [s * F.tip[0], 0, F.tip[1]]);
        const inner = model(palm, `rq_${side}inner`, [s * F.inner[0], 0, F.inner[1]]);
        fingers[side] = a => { knuckle.rotation.y = inner.rotation.y = -s * a; tip.rotation.y = s * a; };   // pads stay parallel
      }
    }

    // ---------- moving things ----------
    function setArm(q) { Robot.links(q).forEach((m, i) => place(arm[i], m)); }
    const setFingers = (left, right) => { fingers.l?.(left); fingers.r?.(right); };
    // pose from the physics engine: x y z, then the quaternion w x y z
    function setPart(name, [x, y, z, qw, qx, qy, qz]) { const m = parts[name].mesh; m.position.set(x, y, z); m.quaternion.set(qx, qy, qz, qw); }

    return { THREE, renderer, scene, grid, mounts, parts, addRobot, setArm, setFingers, setPart };
  }

  return { PARTS, BIN_FLOOR, create };
})();
