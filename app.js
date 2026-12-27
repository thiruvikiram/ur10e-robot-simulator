/* app.js: what the robot can do and how you tell it.
   pick() and place() follow the same steps, poses and speeds as pick() and place() in skills.py. */
{
  // ---------- settings, copied from skills.py ----------
  const HOME       = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0];
  const ABOVE_TRAY = [-0.9309, -1.5979, 2.1031, -2.0760, -1.5708, -2.5017];
  const ABOVE_BIN  = [0.5965, -1.4754, 1.7849, -1.8803, -1.5708, -0.9743];
  const DOWN   = [1.0, 0.0, 0.0, 0.0];                     // gripper points down
  const TURNED = [0.7071068, 0.7071068, 0.0, 0.0];         // points down, turned by 90 degrees
  const GRIPPER_LENGTH = 0.15, APPROACH = 0.10;
  const ARM_SPEED = 0.3, LIFT_SPEED = 0.1;                 // 30 % and 10 % of the robot's top speed
  const BIN = [0.5, 0.55, 1.35], BIN_SPACING = 0.08, BIN_COLUMNS = 3;
  const SPECIAL_GRASP = {
    pink_rectangle: { turn: true, open_to: 0.3, raise: 0.005, close_to: 0.55, missed_at: 0.53 },
    cyan_rectangle: { turn: true, open_to: 0.3, raise: 0.005, close_to: 0.55, missed_at: 0.53 },
  };
  const CLOSED = 0.65, MISSED_AT = 0.60;                   // empty fingers close to 0.60 or more
  const BALANCE_LIMIT = 0.10, SLIP_LIMIT = 0.02, PICK_TRIES = 2;
  const NAMES = Object.keys(Cell.PARTS), nice = name => name.replace("_", " ");
  const $ = id => document.getElementById(id);

  // ---------- log ----------
  function log(text, kind = "") {
    const list = $("log"), atEnd = list.scrollHeight - list.scrollTop - list.clientHeight < 40;
    const li = document.createElement("li"); li.textContent = text; li.className = kind; list.append(li);
    while (list.children.length > 200) list.firstChild.remove();
    if (atEnd || kind === "you") list.scrollTop = list.scrollHeight;
  }

  // ---------- the robot's state ----------
  let cell, world, arm = HOME.slice(), finger = 0, dropsInBin = 0, ready = false;   // arm, finger: where the motors are told to go

  // ---------- basic skills ----------
  // Each skill is a generator: "yield" means "wait for the next physics step and tell me how much time passed".
  function* follow(move) { for (let t = 0; t < move.total;) { t += yield; arm = move.at(t); } }
  function* wait(seconds) { for (let t = 0; t < seconds;) t += yield; }
  function* moveFinger(to) {                               // stops when it arrives, or when the fingers stand still for 0.3 s
    let still = 0, last = world.fingers()[0];
    while (Math.abs(to - finger) > 1e-6 && still < 0.3) {
      const dt = yield, step = Robot.FINGER_SPEED * dt, now = world.fingers()[0];
      finger += Math.max(-step, Math.min(step, to - finger));
      still = Math.abs(now - last) < 0.2 * dt ? still + dt : 0; last = now;
    }
    finger = to; yield* wait(0.1);                         // keep pressing
  }
  function* goToJoints(joints, label) { log(`go to ${label}`); yield* follow(Robot.jointMove(arm, joints, ARM_SPEED)); }
  function* moveTo(xyz, turn, speed = ARM_SPEED) { yield* follow(Robot.straightMove(arm, xyz, turn, speed)); }
  function* openGripper(to = 0) { log(to ? `open_gripper part way (to ${to})` : "open_gripper"); yield* moveFinger(to); }
  function* closeGripper(to = CLOSED) { log(to === CLOSED ? "close_gripper" : `close_gripper softly (to ${to})`); yield* moveFinger(to); }
  function* goHome() { log("go_home"); yield* follow(Robot.jointMove(arm, HOME, ARM_SPEED)); }
  function holdingSomething(missedAt) {                    // "missed" only when both fingers closed too far
    const [left, right] = world.fingers();
    log(`grasp check: left ${left.toFixed(3)}, right ${right.toFixed(3)}`);
    return left < missedAt || right < missedAt;
  }

  // ---------- big skills ----------
  function* pick(name) {                                   // true: the part is in the hand
    log(`pick ${name}`);
    const [x, y, z] = cell.parts[name].at, special = SPECIAL_GRASP[name] ?? {}, missedAt = special.missed_at ?? MISSED_AT;
    const turn = special.turn ? TURNED : DOWN, graspZ = z + GRIPPER_LENGTH + (special.raise ?? 0);
    const above = [x, y, graspZ + APPROACH], down = [x, y, graspZ]; let gotIt = false;
    yield* openGripper(special.open_to);
    yield* goToJoints(ABOVE_TRAY, "above tray");
    for (let t = 1; t <= PICK_TRIES && !gotIt; t++) {
      const attempt = `(try ${t} of ${PICK_TRIES})`;
      yield* moveTo(above, turn);                          // slide above the part
      yield* moveTo(down, turn);                           // straight down
      log(`height check: gripper at z = ${Robot.tool(world.arm())[11].toFixed(3)} (wanted ${graspZ.toFixed(3)})`);
      yield* closeGripper(special.close_to);
      if (!holdingSomething(missedAt)) {
        log(`missed ${name} ${attempt}`); yield* openGripper(special.open_to); yield* moveTo(above, turn); continue;
      }
      const [left, right] = world.fingers();
      if (Math.abs(left - right) > BALANCE_LIMIT) {
        log(`uneven grip on ${name} ${attempt}`); yield* openGripper(special.open_to); yield* moveTo(above, turn); continue;
      }
      yield* moveTo(above, turn, LIFT_SPEED);              // slow lift
      yield* wait(0.5);                                    // let a slipping part show itself
      if (!holdingSomething(missedAt)) { log(`dropped ${name} while lifting ${attempt}`); yield* openGripper(special.open_to); continue; }
      const moved = world.fingers()[0] - left;
      if (moved > SLIP_LIMIT) {
        log(`${name} is slipping, grab again ${attempt}`); yield* moveTo(down, turn); yield* openGripper(special.open_to); yield* moveTo(above, turn); continue;
      }
      log(`got ${name}, still holding after lifting`); gotIt = true;
    }
    yield* goToJoints(ABOVE_TRAY, "above tray");
    if (!gotIt) log(`gave up on ${name}`, "end");
    return gotIt;
  }
  function* placeInBin(name) {
    log("place bin");
    yield* goToJoints(ABOVE_BIN, "above bin");
    const n = dropsInBin % 9, row = Math.floor(n / BIN_COLUMNS), col = n % BIN_COLUMNS;   // 3 x 3 drop spots
    log(`drop spot ${n + 1} of 9`);
    yield* moveTo([BIN[0] + (row - 1) * BIN_SPACING, BIN[1] + (col - 1) * BIN_SPACING, BIN[2] + GRIPPER_LENGTH], DOWN);
    dropsInBin++;
    yield* openGripper();
    yield* wait(0.5);
    if (whereIs(name) !== "bin") log(`${name} did not land in the bin`, "end");
  }

  // ---------- where the parts really are ----------
  function whereIs(name) {
    const [x, y, z] = world.part(name), T = Robot.tool(world.arm()), at = [3, 7, 11].map((k, i) => T[k] + T[k - 1] * GRIPPER_LENGTH - [x, y, z][i]);
    if (z < 1.15 && z > 1.04 && Math.abs(x - 0.5) < 0.19 && Math.abs(y + 0.38) < 0.14) return "tray";
    if (Math.hypot(x - BIN[0], y - BIN[1]) < 0.24 && z > 1) return z < 1.25 ? "bin" : finger > 0.3 && Math.hypot(...at) < 0.05 ? "hand" : "falling";
    return finger > 0.3 && Math.hypot(...at) < 0.05 ? "hand" : "out";
  }
  function look() {                                        // copy the result of the physics into the picture
    cell.setArm(world.arm()); cell.setFingers(...world.fingers()); let changed = false;
    for (const name of NAMES) { cell.setPart(name, world.part(name)); const w = whereIs(name); if (w !== cell.parts[name].place) { cell.parts[name].place = w; changed = true; } }
    if (changed) show();
  }

  // ---------- the list of jobs ----------
  let queue = [], job = null, now = null, paused = false, speed = 1;
  function* work() {                                       // runs until the list is empty, then goes home
    while (queue.length) {
      now = queue.shift(); show();
      if (now === "home") yield* goHome();
      else { const name = now; if (yield* pick(name)) yield* placeInBin(name); if (!queue.length) { now = "home"; show(); yield* goHome(); } }
    }
    now = null; show();
    look(); const left = NAMES.filter(n => cell.parts[n].place !== "bin").length;
    log(left ? "done, ready for the next command" : "all done, every part is in the bin", "end");
  }
  const inTray = name => cell.parts[name].place === "tray" && name !== now && !queue.includes(name);
  function add(names) {
    queue = queue.filter(n => n !== "home").concat(names);
    if (paused) pause(false);
    if (!job) { awake = 2; job = work(); if (job.next().done) job = null; }
    show();
  }
  function pause(on) { if (on && !job) return log("the robot is already standing still", "end"); paused = on; log(on ? "paused" : "go on", "end"); show(); }
  function reset() {
    job = null; queue = []; now = null; paused = false; dropsInBin = 0;
    world.reset(); arm = HOME.slice(); finger = 0; awake = 1; look(); dirty = true; log("reset: all parts are back in the tray", "end"); show();
  }
  function pickAll(names = NAMES) {
    const left = names.filter(inTray);
    for (let i = left.length - 1; i > 0; i--) { const j = Math.floor(Math.random() * (i + 1)); [left[i], left[j]] = [left[j], left[i]]; }   // random order, like demo.py
    left.length ? add(left) : log("nothing left to pick, press Reset to put the parts back", "end");
  }

  // ---------- typed commands: find the words we know, small typing mistakes are fine ----------
  const COLOURS = Object.fromEntries(NAMES.map(n => [n.split("_")[0], n]));
  const SHAPES = ["cube", "cylinder", "rectangle"], OTHER_COLOURS = ["blue", "black", "grey", "gray", "gold", "silver"];
  const WORDS = ["pick", "place", "all", "every", "everything", "except", "without", "home", "reset", "stop", "pause", "continue", "resume",
                 ...Object.keys(COLOURS), ...SHAPES, ...SHAPES.map(s => s + "s"), ...OTHER_COLOURS, "violet", "turquoise", "block", "box", "tube",
                 "the", "and", "then", "please", "put", "take", "grab", "into", "bin", "from", "tray", "robot", "with", "this", "that", "one", "part", "parts", "back", "now", "but", "not", "for", "can", "you", "move", "drop"];
  const SAME = { violet: "purple", turquoise: "cyan", gray: "grey", block: "cube", box: "cube", tube: "cylinder", every: "all", everything: "all", without: "except", but: "except", resume: "continue", cubes: "cube", cylinders: "cylinder", rectangles: "rectangle" };
  function distance(a, b) {                                // how many typing mistakes lie between two words
    const d = [...Array(a.length + 1)].map((_, i) => [i, ...Array(b.length).fill(0)]); for (let j = 1; j <= b.length; j++) d[0][j] = j;
    for (let i = 1; i <= a.length; i++) for (let j = 1; j <= b.length; j++) {
      d[i][j] = Math.min(d[i - 1][j] + 1, d[i][j - 1] + 1, d[i - 1][j - 1] + (a[i - 1] !== b[j - 1]));
      if (i > 1 && j > 1 && a[i - 1] === b[j - 2] && a[i - 2] === b[j - 1]) d[i][j] = Math.min(d[i][j], d[i - 2][j - 2] + 1);
    }
    return d[a.length][b.length];
  }
  function word(w) {
    if (WORDS.includes(w)) return w;
    let best = null, cost = w.length < 3 ? 0 : w.length < 6 ? 1 : 2;
    for (const k of WORDS) if (k.length > 2) {
      const c = distance(w, k), sorted = s => [...s].sort().join("");
      if (k.length === 3 && sorted(k) !== sorted(w)) continue;       // short words: only swapped letters
      if (c <= cost && (!best || c < best[1])) best = [k, c];
    }
    return best ? best[0] : w;
  }
  function understand(text) {
    const raw = text.toLowerCase().replace(/[_-]/g, " ").match(/[a-z]+/g) ?? [], plural = raw.some(w => /^(cubes|rectangles)$/.test(word(w)));
    const words = raw.map(word).map(w => SAME[w] ?? w), has = w => words.includes(w);
    if (has("back") && words.some(w => COLOURS[w])) return { say: "I can only put all parts back together, type reset" };
    if (has("reset") || has("back")) return { reset: true };
    if (has("stop") || has("pause")) return { pause: true };
    if (has("continue")) return { go: true };
    const wanted = [], not = []; let list = wanted, wrong = null;
    words.forEach((w, i) => {
      if (w === "except" || (w === "not" && i)) list = not;
      if (OTHER_COLOURS.includes(w)) wrong = `there is no ${w} part`;
      if (list === not && SHAPES.includes(w) && !COLOURS[words[i - 1]]) not.push(...NAMES.filter(n => n.endsWith(w)));   // "all but the cylinder"
      const name = COLOURS[w]; if (!name) return;
      const shape = words.slice(i + 1).find(v => SHAPES.includes(v) || COLOURS[v]);
      if (SHAPES.includes(shape) && !name.endsWith(shape) && !(shape === "cube" && plural)) wrong = `there is no ${w} ${shape}, the ${w} part is a ${name.split("_")[1]}`;
      if (!list.includes(name)) list.push(name);
    });
    if (wrong) return { say: wrong };
    const stop = words.findIndex(w => w === "except" || w === "not"), first = stop < 0 ? words : words.slice(0, stop);
    const shape = SHAPES.find(s => first.includes(s)), group = NAMES.filter(n => !shape || n.endsWith(shape));
    if (has("all") || not.length || (!wanted.length && shape && (plural || shape === "cylinder"))) return { all: group.filter(n => !not.includes(n)) };
    if (wanted.length) return { pick: wanted };
    if (has("home")) return { home: true };
    if (shape) return { say: `which ${shape}? ${group.map(n => n.split("_")[0]).join(", ")}` };
    return { say: `I don't know "${text.trim()}". Try "pick red cube", "pick all" or "reset"` };
  }
  function command(text) {
    if (!text.trim()) return;
    log(text.trim(), "you");
    const c = understand(text);
    if (c.reset) return reset();
    if (c.pause) return pause(true);
    if (c.go) return paused ? pause(false) : log("the robot is not paused", "end");
    if (c.home) return add(["home"]);
    if (c.all) return pickAll(c.all);
    if (c.say) return log(c.say, "end");
    const free = c.pick.filter(inTray);
    for (const n of c.pick) if (!free.includes(n)) log(`${nice(n)} is ${cell.parts[n].place === "tray" ? "already on the list" : cell.parts[n].place === "hand" ? "in the gripper" : cell.parts[n].place === "bin" ? "already in the bin" : "not in the tray, press Reset"}`, "end");
    if (free.length) add(free);
  }

  // ---------- buttons ----------
  function show() {
    for (const b of document.querySelectorAll("[data-part]")) {
      const name = b.dataset.part, at = queue.indexOf(name), place = cell?.parts[name].place ?? "tray", label = b.firstElementChild.textContent;
      const state = place === "bin" || place === "falling" ? "gone" : name === now ? "now" : at >= 0 ? "next" : place === "out" ? "out" : "";
      const text = { gone: "In bin", now: "Picking", next: `Next: ${queue.filter(n => n !== "home").indexOf(name) + 1}`, out: "Fell out" }[state] ?? "In tray";
      b.className = state; b.disabled = !ready; b.setAttribute("aria-disabled", state === "now" || state === "gone" || state === "out");
      b.lastElementChild.textContent = text;
      b.setAttribute("aria-label", state === "" ? `Pick ${label}` : state === "next" ? `${label}, ${text}, press to take it off the list` : `${label}, ${text}`);
    }
    $("all").disabled = $("run").disabled = $("reset").disabled = !ready;
    $("cams").classList.toggle("paused", paused);
    $("pause").disabled = !ready || !job; $("pause").textContent = paused ? "Go on" : "Pause";
    for (const b of document.querySelectorAll("[data-speed]")) b.setAttribute("aria-pressed", +b.dataset.speed === speed);
  }
  $("tray").addEventListener("click", e => {
    const b = e.target.closest("[data-part]"); if (!b || b.disabled || b.getAttribute("aria-disabled") === "true") return;
    const name = b.dataset.part;
    if (queue.includes(name)) { queue = queue.filter(n => n !== name); log(`${nice(name)} is off the list`, "end"); show(); } else add([name]);
  });
  $("all").addEventListener("click", () => pickAll());
  $("reset").addEventListener("click", reset);
  $("pause").addEventListener("click", () => pause(!paused));
  $("speeds").addEventListener("click", e => { const b = e.target.closest("[data-speed]"); if (b) { speed = +b.dataset.speed; show(); } });
  $("say").addEventListener("submit", e => { e.preventDefault(); if (!ready) return; command($("cmd").value); $("cmd").value = ""; });

  $("licences").addEventListener("click", async e => {
    e.preventDefault();
    try { $("texts").textContent = await (await fetch("LICENSES.txt")).text(); $("texts").hidden = false; } catch { location.href = "LICENSES.txt"; }
  });

  // ---------- picture ----------
  const canvas = $("view"), panel = $("left"); let camera, controls, moved = false, dirty = true;
  const TARGET = [0.33, -0.02, 1.28], FROM = [2.05, 0.36, 1.36];        // the camera looks at TARGET from this direction
  const BOX = [[-0.2, 0.8], [-0.95, 0.9], [0.98, 1.98]], SMALL = [[-0.15, 0.75], [-0.56, 0.82], [1.0, 1.95]];   // what has to fit in the picture
  let cameras, boxes = {}, shot = 0, pending = 0, before = "", zoomTime = 0;   // boxes: where the camera pictures go
  function measure() {                                     // look up the place and size of every visible camera box
    const me = canvas.getBoundingClientRect(), old = before; boxes = {};
    for (const e of document.querySelectorAll("[data-cam]")) { const b = e.getBoundingClientRect(); if (b.width) boxes[e.dataset.cam] = [b.left - me.left, b.top - me.top, b.width, b.height]; }
    before = JSON.stringify(boxes); if (before !== old) { dirty = true; return true; }
  }
  function bigView(figure) {                               // one camera big, or null for the three small boxes
    for (const f of document.querySelectorAll("#cams figure")) {
      const on = f === figure; f.classList.toggle("big", on); f.querySelector("button").setAttribute("aria-pressed", on);
      cameras.sharp(f.querySelector("[data-cam]").dataset.cam, on);
    }
    zoomTime = performance.now() + 500; fit();
  }
  function fit() {
    const w = canvas.clientWidth, h = canvas.clientHeight; if (!w || !h) return;
    cell.renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2)); cell.renderer.setSize(w, h, false);
    const over = getComputedStyle(panel).position === "absolute", left = over ? panel.offsetLeft + panel.offsetWidth : 0;
    const me = canvas.getBoundingClientRect(), big = document.querySelector("#cams .big"), c = $("cams").getBoundingClientRect(), row = c.width > w * 0.6;   // on a phone the pictures lie in a row at the bottom
    const right = row ? 0 : w - ((big ?? $("cams")).getBoundingClientRect().left - me.left),   // the robot stays visible beside a big camera
          low = row ? h - (c.top - me.top) : 0;
    measure();
    const freeW = w - left - right - 24, freeH = h - low - 40, dx = (left - right) / 2, dy = low / 2;
    camera.aspect = w / h; camera.clearViewOffset(); camera.updateProjectionMatrix();
    if (!moved) {                                          // find the distance where everything just fits
      const [X, Y, Z] = freeW < 520 ? SMALL : BOX, v = new THREE.Vector3(), dir = new THREE.Vector3(...FROM).normalize(); let near = 0.8, far = 14;
      for (let i = 0; i < 26; i++) {
        const mid = (near + far) / 2; let ok = true;
        camera.position.set(...TARGET).addScaledVector(dir, mid); camera.lookAt(...TARGET); camera.updateMatrixWorld();
        for (const x of X) for (const y of Y) for (const z of Z) { v.set(x, y, z).project(camera); if (Math.abs(v.x) * w > freeW || Math.abs(v.y) * h > freeH) ok = false; }
        ok ? far = mid : near = mid;
      }
      controls.target.set(...TARGET); controls.update();
    }
    camera.setViewOffset(w, h, -dx, dy, w, h); dirty = true;
  }

  function draw(all = true) {                                        // only what lies far behind the robot fades out
    const far = camera.position.distanceTo(controls.target); cell.scene.fog.near = far + 1.5; cell.scene.fog.far = far + 13;
    cell.renderer.render(cell.scene, camera);
    const seen = Object.keys(boxes);
    for (const name of all ? seen : [seen[shot++ % seen.length]]) cameras.shoot(name);   // one new camera picture per screen picture
    cameras.show(boxes);
  }

  // ---------- time ----------
  // advance everything by dt seconds of robot time, in physics steps of 2 ms
  let awake = 1, rest = 0;                                 // awake: how long the physics goes on after the last job
  function step(dt, until = Infinity) {
    if (paused || !world || (!job && awake <= 0)) return false;
    for (rest += dt; rest >= world.STEP; rest -= world.STEP) {
      if (job) { awake = 2; if (job.next(world.STEP).done) { job = null; show(); } } else awake -= world.STEP;
      world.step(arm, finger);
      if (performance.now() > until) { rest = 0; break; }  // slow computer: run slower instead of freezing
    }
    look(); return true;
  }
  let last = 0;
  function frame(t) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.05, (t - last) / 1000 || 0) * speed; last = t;
    if (step(dt, performance.now() + 30)) dirty = true;
    if (measure() && t < zoomTime) fit();                  // the boxes grow when the mouse is on them
    if (dirty) { dirty = false; pending = 3; }
    if (pending > 0) { pending--; draw(false); }           // three more pictures, so every camera shows the last moment
  }

  // ---------- start ----------
  function start(saved) {
    try { cell = Cell.create(canvas); } catch (e) { $("note").textContent = "This page needs WebGL to draw the robot, and this browser has it turned off."; return; }
    cameras = Cameras.create(cell);
    camera = new THREE.PerspectiveCamera(32, 1, 0.05, 60);
    controls = new THREE.OrbitControls(camera, canvas);
    Object.assign(controls, { minDistance: 0.4, maxDistance: 9, maxPolarAngle: 1.62, zoomSpeed: 0.8 });
    controls.addEventListener("start", () => { moved = true; }); controls.addEventListener("change", () => { dirty = true; });
    dropsInBin = saved.drops ?? 0; speed = saved.speed ?? 1; $("cmd").value = saved.typed ?? "";
    $("cams").addEventListener("click", e => { const f = e.target.closest("figure"); if (f) bigView(f.classList.contains("big") ? null : f); });
    document.addEventListener("keydown", e => { if (e.key === "Escape") bigView(null); });
    cell.setArm(arm); fit(); new ResizeObserver(fit).observe(canvas); requestAnimationFrame(frame); show();
    const s = document.createElement("script"); s.src = "models.js";
    const engine = Physics.create(Cell.PARTS, HOME).catch(e => { console.error(e); return null; });
    s.onload = async () => {
      cell.addRobot(MODELS); cell.setArm(arm); cell.setFingers(0, 0); dirty = true;
      $("note").textContent = "Loading the physics"; world = await engine;
      if (!world) { $("note").textContent = "The physics engine did not load. Please reload the page."; return; }
      for (const [name, ...p] of saved.bin ?? []) if (cell.parts[name])        // 3 numbers come from an older version of this page
        world.put(name, p.length === 7 ? p : [p[0], p[1], Cell.BIN_FLOOR + cell.parts[name].size[2] / 2 + 0.001, Math.cos(p[2] / 2), 0, 0, Math.sin(p[2] / 2)]);
      ready = true; look(); $("note").textContent = "Drag to turn the view, scroll to zoom"; show(); log("ready, tell me what to pick", "end");
    };
    s.onerror = () => { $("note").textContent = "The robot model did not load. Please reload the page."; };
    document.body.append(s);
  }
  const hot = window.claude?.hot;                          // keeps the state when the page is updated while open
  hot?.snapshot?.(() => ({ typed: $("cmd").value, speed, drops: dropsInBin, bin: ready ? NAMES.filter(n => cell.parts[n].place === "bin").map(n => [n, ...world.part(n)]) : [] }));
  hot?.ready ? hot.ready(d => start(d ?? {})) : start(hot?.data ?? {});

  window.cellTest = { step, understand, state: () => ({ arm, finger, now, queue: [...queue], busy: !!job, ready, places: Object.fromEntries(NAMES.map(n => [n, cell.parts[n].place])) }),
    get cell() { return cell; }, get world() { return world; }, get camera() { return camera; }, get controls() { return controls; }, draw, measure, command, add, pickAll, reset };
}
