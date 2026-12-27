/* cameras.js: live pictures from the three RealSense D435 cameras of the work cell.
   Every picture is taken inside the running 3D scene, from the place, direction and lens of the camera in Gazebo:
   640 x 480 pixels, 1.2 rad wide (workcell.sdf and wrist_camera.xacro). A small filter adds what a real sensor adds:
   lens bend, darker corners and pixel noise. */

const Cameras = (() => {
  const WIDTH = 640, HEIGHT = 480, FOV = 2 * Math.atan(Math.tan(0.6) * HEIGHT / WIDTH) * 180 / Math.PI;   // three.js wants the height angle
  const NEAR_FAR = { overview: [0.05, 5], bin: [0.05, 3], wrist: [0.02, 3] };

  function create(cell) {
    const { renderer, scene, mounts, grid } = cell, eyes = {};
    for (const [name, [near, far]] of Object.entries(NEAR_FAR)) {
      const eye = new THREE.PerspectiveCamera(FOV, WIDTH / HEIGHT, near, far);
      eye.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(-1, 0, 0)));   // looks along +x of its mount
      mounts[name].add(eye);
      eyes[name] = { eye, film: new THREE.WebGLRenderTarget(WIDTH, HEIGHT, { type: THREE.HalfFloatType, samples: 4 }) };
    }
    const filter = new THREE.ShaderMaterial({
      uniforms: { film: { value: null }, seed: { value: 0 } }, depthTest: false, depthWrite: false,
      vertexShader: "varying vec2 at; void main() { at = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }",
      fragmentShader: `uniform sampler2D film; uniform float seed; varying vec2 at;
        float hash(vec2 p) { vec3 q = fract(vec3(p.xyx) * 0.1031 + seed); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
        void main() {
          vec2 p = at - 0.5; float r = dot(p, p);
          vec3 c = texture2D(film, 0.5 + p * (0.96 + 0.08 * r)).rgb;                 // lens bend
          c = clamp(c * 1.06 * (1.0 - 0.5 * r), 0.0, 1.0);                          // exposure, darker corners
          c = mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
          c = mix(c, c * c * (3.0 - 2.0 * c), 0.35);                                // contrast of a real sensor
          vec2 dot640 = floor(at * vec2(${WIDTH}.0, ${HEIGHT}.0));
          vec3 noise = vec3(hash(dot640), hash(dot640 + 91.7), hash(dot640 + 213.1)) + hash(dot640 + 57.3) - 1.0;
          gl_FragColor = vec4(c + noise * 0.028, 1.0);
        }` });
    const sheet = new THREE.Scene(), flat = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);
    sheet.add(Object.assign(new THREE.Mesh(new THREE.PlaneGeometry(2, 2), filter), { frustumCulled: false }));

    function shoot(name) {                                 // take one new picture
      const { eye, film } = eyes[name], { near, far } = scene.fog;
      grid.visible = false; scene.fog.near = 6; scene.fog.far = 20; renderer.shadowMap.autoUpdate = false;   // the grid lines are not real
      renderer.setRenderTarget(film); renderer.render(scene, eye); renderer.setRenderTarget(null);
      grid.visible = true; scene.fog.near = near; scene.fog.far = far; renderer.shadowMap.autoUpdate = true;
    }
    function show(places) {                                // draw the last pictures into their boxes: { name: [x, y, width, height] }
      const h = renderer.domElement.clientHeight, w = renderer.domElement.clientWidth;
      renderer.autoClear = false; renderer.setScissorTest(true); filter.uniforms.seed.value = Math.random();
      for (const [name, [x, y, bw, bh]] of Object.entries(places)) {
        renderer.setViewport(x, h - y - bh, bw, bh); renderer.setScissor(x, h - y - bh, bw, bh);
        filter.uniforms.film.value = eyes[name].film.texture; renderer.render(sheet, flat);
      }
      renderer.setScissorTest(false); renderer.setViewport(0, 0, w, h); renderer.autoClear = true;
    }
    const sharp = (name, on) => eyes[name].film.setSize(WIDTH * (on ? 2 : 1), HEIGHT * (on ? 2 : 1));   // more pixels for the big view
    return { shoot, show, sharp };
  }
  return { create };
})();
