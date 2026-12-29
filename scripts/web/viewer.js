const el = (id) => document.getElementById(id);
const canvas = el("cloud");
const gl = canvas.getContext("webgl", { antialias: false });
let mode = "saved";
let maps = [];
let cloud = null; // map points: { key, count, zLow, zHigh, zTop, boxLow, boxHigh, center, span }
let scan = null; // live scan: { count, stats }
let changes = {}; // live: differences from the saved map, removed and added: { version, count }
let path = null; // { key, count }
let robot = null; // live [x, y, z]
let axes = null; // live: robot body x, y, z directions in the map frame
let plan = 0; // live: number of points in the path Nav2 is following
let live = { mapVersion: 0, scanVersion: 0, framed: false, fitMap: false, timer: null, busy: false };
let camera = { yaw: -2.2, pitch: 0.75, distance: 20, target: [0, 0, 0] };
let drag = null;
let pending = null;
let aim = null; // live: a clicked goal waiting for "보내기", [x, y, z]
let shuttle = false; // live: a shuttle is running, so its ends A and B are drawn
let posing = false; // live: "내 위치 지정" is on
let poseDrag = null; // the drag that is choosing a pose: { id, x, y, at: [x, y, z] }
let pose = null; // live: a chosen pose waiting for "이 위치로 지정", { x, y, yaw }
let floorZ = null; // live: floor height of the saved map, from the server
let navCmdTimer = null; // live: marks the shown Nav2 command as unknown when polls stop
let queued = false;

const program = (() => {
  const vertex = `
    attribute vec3 position;
    uniform mat4 mvp; uniform float size, zLow, zHigh, zClip;
    uniform bool solid, clipped, crop; uniform vec3 boxLow, boxHigh, solidColor;
    varying vec3 tint;
    void main() {
      bool outside = crop && (any(lessThan(position, boxLow)) || any(greaterThan(position, boxHigh)));
      if (clipped && (position.z > zClip || outside)) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); return; }
      gl_Position = mvp * vec4(position, 1.0);
      gl_PointSize = size;
      float t = clamp((position.z - zLow) / max(zHigh - zLow, 0.01), 0.0, 1.0);
      // Same ramp as the jetson_slam depth legend: low = navy, high = yellow.
      vec3 ramp = t < 0.5 ? mix(vec3(0.145, 0.2, 0.447), vec3(0.153, 0.522, 0.757), t * 2.0)
        : t < 0.75 ? mix(vec3(0.153, 0.522, 0.757), vec3(0.357, 0.902, 0.757), (t - 0.5) * 4.0)
        : mix(vec3(0.357, 0.902, 0.757), vec3(0.996, 0.843, 0.486), (t - 0.75) * 4.0);
      tint = solid ? solidColor : ramp;
    }`;
  const fragment = "precision mediump float; varying vec3 tint; void main() { gl_FragColor = vec4(tint, 1.0); }";
  const shader = gl.createProgram();
  for (const [kind, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]]) {
    const part = gl.createShader(kind);
    gl.shaderSource(part, source);
    gl.compileShader(part);
    if (!gl.getShaderParameter(part, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(part));
    gl.attachShader(shader, part);
  }
  gl.linkProgram(shader);
  gl.useProgram(shader);
  return shader;
})();
const uniform = (name) => gl.getUniformLocation(program, name);
const position = gl.getAttribLocation(program, "position");
gl.enableVertexAttribArray(position);
const buffers = { cloud: gl.createBuffer(), scan: gl.createBuffer(), removed: gl.createBuffer(), added: gl.createBuffer(), path: gl.createBuffer(), robot: gl.createBuffer(), axes: gl.createBuffer(), plan: gl.createBuffer(), aim: gl.createBuffer(), shuttleA: gl.createBuffer(), shuttleB: gl.createBuffer(), pose: gl.createBuffer() };
const COLORS = { path: [1, 0.42, 0.42], scan: [0.93, 0.95, 0.97], removed: [1, 0.12, 0.12], added: [0.1, 0.85, 0.2], robot: [0.96, 0.69, 0.49], plan: [0.35, 0.9, 0.5], aim: [1, 0.85, 0.3], shuttleA: [0.3, 0.85, 1], shuttleB: [0.72, 0.5, 1], pose: [1, 0.36, 0.78] };

function multiply(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    for (let k = 0; k < 4; k++) out[c * 4 + r] += a[k * 4 + r] * b[c * 4 + k];
  }
  return out;
}

const LIDAR_HEIGHT = 0.45; // m: the robot pose is the LiDAR, about this far above the floor when standing
const FOV_TAN = Math.tan(0.45); // half the vertical field of view

function cameraBasis() {
  const { yaw, pitch, distance, target } = camera;
  const back = [Math.cos(pitch) * Math.cos(yaw), Math.cos(pitch) * Math.sin(yaw), Math.sin(pitch)];
  const eye = target.map((t, i) => t + back[i] * distance);
  const right = [-Math.sin(yaw), Math.cos(yaw), 0];
  const up = [-back[2] * right[1], back[2] * right[0], back[0] * right[1] - back[1] * right[0]];
  return { back, eye, right, up };
}

function viewProjection(aspect) {
  const { distance } = camera;
  const { back, eye, right, up } = cameraBasis();
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const view = new Float32Array([
    right[0], up[0], back[0], 0, right[1], up[1], back[1], 0, right[2], up[2], back[2], 0,
    -dot(right, eye), -dot(up, eye), -dot(back, eye), 1,
  ]);
  const near = Math.max(0.05, distance / 500);
  const far = distance * 20 + 200;
  const f = 1 / FOV_TAN;
  const projection = new Float32Array([
    f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) / (near - far), -1, 0, 0, (2 * far * near) / (near - far), 0,
  ]);
  return multiply(projection, view);
}

// The colour ramp, clip slider and outlier box follow the map, or the current scan before the first submap.
const reference = () => cloud || scan?.stats;

function clipHeight() {
  const clip = Number(el("clip").value);
  const ref = reference();
  return !ref || clip >= 1000 ? null : ref.zLow + (ref.zTop - ref.zLow) * clip / 1000;
}

function drawBuffer(name, primitive, count, { color = null, size = null, clipped = true } = {}) {
  gl.uniform1i(uniform("solid"), Boolean(color));
  if (color) gl.uniform3fv(uniform("solidColor"), color);
  gl.uniform1i(uniform("clipped"), clipped);
  if (size) gl.uniform1f(uniform("size"), size);
  gl.bindBuffer(gl.ARRAY_BUFFER, buffers[name]);
  gl.vertexAttribPointer(position, 3, gl.FLOAT, false, 0, 0);
  gl.drawArrays(primitive, 0, count);
}

// Robot body frame (base_link, REP-103): x forward red, y left green, z up blue. Thin quads facing the camera.
const AXIS_COLORS = [[1, 0.2, 0.2], [0.2, 0.9, 0.3], [0.3, 0.55, 1]];

function drawAxes(ratio, height) {
  const e = cameraBasis().eye.map((v, i) => v - robot[i]);
  const px = 2 * FOV_TAN * Math.hypot(...e) * ratio / height; // metres per CSS pixel at the robot
  const length = Math.max(0.9, 40 * px);
  gl.disable(gl.DEPTH_TEST); // keep the map points from hiding them
  axes.forEach((a, n) => {
    const side = [a[1] * e[2] - a[2] * e[1], a[2] * e[0] - a[0] * e[2], a[0] * e[1] - a[1] * e[0]];
    const half = 1.5 * px / (Math.hypot(...side) || 1);
    const at = (along, s) => robot.map((v, i) => v + a[i] * along + side[i] * half * s);
    gl.bindBuffer(gl.ARRAY_BUFFER, buffers.axes);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([at(0, 1), at(0, -1), at(length, 1), at(length, -1)].flat()), gl.DYNAMIC_DRAW);
    drawBuffer("axes", gl.TRIANGLE_STRIP, 4, { color: AXIS_COLORS[n], clipped: false });
  });
  gl.enable(gl.DEPTH_TEST);
}

function draw() {
  queued = false;
  const ratio = window.devicePixelRatio || 1;
  const width = Math.round(canvas.clientWidth * ratio);
  const height = Math.round(canvas.clientHeight * ratio);
  if (!width || !height) return;
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  gl.viewport(0, 0, width, height);
  gl.clearColor(0.047, 0.078, 0.125, 1);
  gl.enable(gl.DEPTH_TEST);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  const ref = reference();
  if (!ref) return;
  const pointSize = Number(el("point-size").value) * ratio;
  gl.uniformMatrix4fv(uniform("mvp"), false, viewProjection(width / height));
  gl.uniform1f(uniform("size"), pointSize);
  const clip = clipHeight() ?? 1e9;
  gl.uniform1f(uniform("zLow"), ref.zLow);
  gl.uniform1f(uniform("zHigh"), Math.min(ref.zHigh, clip)); // spend the whole ramp on what the clip leaves visible (same in updateLabels)
  gl.uniform1f(uniform("zClip"), clip);
  gl.uniform1i(uniform("crop"), el("hide-outliers").checked);
  gl.uniform3fv(uniform("boxLow"), ref.boxLow);
  gl.uniform3fv(uniform("boxHigh"), ref.boxHigh);
  if (cloud) drawBuffer("cloud", gl.POINTS, cloud.count);
  if (mode === "live" && scan && el("show-scan").checked) {
    drawBuffer("scan", gl.POINTS, scan.count, { color: COLORS.scan, size: pointSize });
  }
  if (mode === "live" && el("show-changes").checked) {
    // Deliberately half of the 0.2 m voxel at the view centre, so the map shows between markers.
    const size = Math.max(3 * ratio, 0.1 * height / (2 * FOV_TAN * camera.distance));
    gl.disable(gl.DEPTH_TEST); // removed voxels lie inside the map points of the old object: keep those from hiding them
    for (const [name, { count }] of Object.entries(changes)) if (count) drawBuffer(name, gl.POINTS, count, { color: COLORS[name], size });
    gl.enable(gl.DEPTH_TEST);
  }
  if (path?.count > 1 && el("show-path").checked) {
    drawBuffer("path", gl.LINE_STRIP, path.count, { color: COLORS.path, clipped: false });
  }
  if (mode === "live" && plan > 1) {
    drawBuffer("plan", gl.LINE_STRIP, plan, { color: COLORS.plan, clipped: false });
    gl.uniform1f(uniform("size"), 12 * ratio);
    gl.drawArrays(gl.POINTS, plan - 1, 1); // the goal: same buffer and colour, robot-sized dot
  }
  if (mode === "live" && shuttle) {
    for (const name of ["shuttleA", "shuttleB"]) drawBuffer(name, gl.POINTS, 1, { color: COLORS[name], size: 16 * ratio, clipped: false });
  }
  if (mode === "live" && aim) drawBuffer("aim", gl.POINTS, 1, { color: COLORS.aim, size: 12 * ratio, clipped: false });
  if (mode === "live" && robot && axes) drawAxes(ratio, height);
  if (mode === "live" && robot) drawBuffer("robot", gl.POINTS, 1, { color: COLORS.robot, size: 12 * ratio, clipped: false });
  if (mode === "live" && pose) {
    gl.disable(gl.DEPTH_TEST); // the arrow lies on the floor: keep the map points from hiding it
    drawBuffer("pose", gl.TRIANGLES, 9, { color: COLORS.pose, clipped: false });
  }
}

function redraw() {
  if (!queued) requestAnimationFrame(draw);
  queued = true;
}

function updateLabels() {
  const z = clipHeight();
  el("clip-label").textContent = z == null ? "끄기" : `${z.toFixed(2)} m`;
  el("size-label").textContent = el("point-size").value;
  el("toggle-changes").setAttribute("aria-pressed", el("show-changes").checked);
  const ref = reference();
  el("z-low").textContent = ref ? `${ref.zLow.toFixed(1)} m` : "—";
  el("z-high").textContent = ref ? `${Math.min(ref.zHigh, z ?? 1e9).toFixed(1)} m` : "—";
  redraw();
}

function fit(top = false) {
  const ref = reference();
  if (!ref) return;
  camera = {
    yaw: top ? -Math.PI / 2 : -2.2,
    pitch: top ? 1.5697 : 0.75,
    distance: Math.max(3, ref.span * (top ? 1.15 : 1.1)),
    target: [...ref.center],
  };
  redraw();
}

function percentile(sorted, p) {
  return sorted[Math.min(sorted.length - 1, Math.floor(p * sorted.length))];
}

// GLIM keeps reflections far beyond the walls, so frame the view and the outlier box on percentiles.
function describe(xyz) {
  const count = xyz.length / 3;
  const step = Math.max(1, Math.floor(count / 20000));
  const axes = [[], [], []];
  for (let i = 0; i < count; i += step) for (let a = 0; a < 3; a++) axes[a].push(xyz[i * 3 + a]);
  axes.forEach((values) => values.sort((a, b) => a - b));
  const low = axes.map((values) => percentile(values, 0.01));
  const high = axes.map((values) => percentile(values, 0.99));
  return {
    count, zLow: low[2], zHigh: high[2], zTop: percentile(axes[2], 0.995),
    boxLow: axes.map((values) => percentile(values, 0.005) - 1),
    boxHigh: axes.map((values) => percentile(values, 0.995) + 1),
    center: low.map((value, a) => (value + high[a]) / 2),
    span: Math.max(high[0] - low[0], high[1] - low[1], 1),
  };
}

// Upload map points; on a new map, start with the ceiling cut away and the whole map in view.
function setCloud(key, data) {
  const xyz = new Float32Array(data);
  const fresh = cloud?.key !== key;
  if (!xyz.length) {
    cloud = null;
    return;
  }
  gl.bindBuffer(gl.ARRAY_BUFFER, buffers.cloud);
  gl.bufferData(gl.ARRAY_BUFFER, xyz, gl.STATIC_DRAW);
  cloud = { key, ...describe(xyz) };
  if (fresh) {
    el("clip").value = Math.round(1000 * 0.8 * (cloud.zHigh - cloud.zLow) / Math.max(cloud.zTop - cloud.zLow, 0.01));
  }
  return fresh;
}

function setPath(key, points) {
  gl.bindBuffer(gl.ARRAY_BUFFER, buffers.path);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(points.flat()), gl.STATIC_DRAW);
  path = { key, count: points.length };
}

function message(text) {
  el("empty").hidden = !text;
  el("empty").textContent = text || "";
}

// ---- saved maps ----

async function loadSaved() {
  const name = el("map-select").value;
  const info = maps.find((item) => item.name === name);
  if (mode !== "saved" || !info || info.error) return;
  pending?.abort();
  pending = new AbortController();
  const { signal } = pending;
  message("점군을 내려받는 중…");
  fetch(`/api/trajectory/${encodeURIComponent(name)}`, { signal })
    .then((reply) => (reply.ok ? reply.json() : null))
    .then((points) => { if (points && mode === "saved") { setPath(name, points); redraw(); } })
    .catch(() => {}); // the map is still useful without its trajectory
  try {
    const query = new URLSearchParams({ max: el("max-points").value });
    const reply = await fetch(`/api/cloud/${encodeURIComponent(name)}?${query}`, { signal });
    if (!reply.ok) throw Error(reply.status);
    const data = await reply.arrayBuffer();
    el("count").textContent = `${(data.byteLength / 12).toLocaleString()} / ${info.points.toLocaleString()}`;
    if (setCloud(name, data)) fit();
    message(cloud ? "" : "지도에 점이 없습니다");
    updateLabels();
  } catch (error) {
    if (error.name !== "AbortError") message("점군을 불러오지 못했습니다");
  }
}

function showInfo() {
  const info = maps.find((item) => item.name === el("map-select").value);
  if (!info) return;
  const metres = (value) => (value == null ? "—" : `${value.toFixed(2)} m`);
  el("map-title").textContent = info.name;
  el("created").textContent = info.created ? new Date(info.created).toLocaleString("ko-KR") : "—";
  el("count").textContent = info.points?.toLocaleString() ?? "—";
  el("submaps").textContent = info.submaps ?? "—";
  el("duration").textContent = info.duration_s == null ? "—" : `${info.duration_s.toFixed(0)} s`;
  el("path-length").textContent = metres(info.path_m);
  const offset = info.end_offset_m;
  el("end-offset").textContent = offset ? `수평 ${Math.hypot(offset[0], offset[1]).toFixed(2)} · z ${offset[2] >= 0 ? "+" : ""}${offset[2].toFixed(2)} m` : "—";
  if (info.error) {
    cloud = null;
    message(`map.ply를 읽을 수 없습니다: ${info.error}`);
    redraw();
  }
}

async function loadList() {
  try {
    const reply = await fetch("/api/maps");
    if (!reply.ok) throw Error(reply.status);
    // Newest first.
    maps = (await reply.json()).sort((a, b) => String(b.created).localeCompare(String(a.created)));
  } catch {
    maps = [];
  }
  const select = el("map-select");
  const current = select.value;
  select.replaceChildren(...maps.map(({ name }) => new Option(name, name)));
  const requested = new URLSearchParams(location.search).get("map");
  for (const name of [current, requested]) if (maps.some((item) => item.name === name)) select.value = name;
}

// ---- live SLAM ----

async function pollLive() {
  if (mode !== "live" || live.busy) return;
  live.busy = true;
  try {
    const reply = await fetch("/api/live", { signal: AbortSignal.timeout(2500) });
    if (!reply.ok) throw Error(reply.status);
    const state = await reply.json();
    if (mode !== "live") return;
    showLive(state);
    if (!state.available) return;
    const query = new URLSearchParams({ max: el("max-points").value });
    if (state.map && state.map.version !== live.mapVersion) {
      const data = await (await fetch(`/api/live/map?${query}`)).arrayBuffer();
      live.mapVersion = state.map.version;
      setCloud("live", data);
    } else if (!state.map && cloud) {
      cloud = null; // new SLAM session: its first submap has not been published yet
      live.mapVersion = 0;
      live.fitMap = false;
    }
    if (el("show-scan").checked && state.scan && state.scan.version !== live.scanVersion) {
      const xyz = new Float32Array(await (await fetch("/api/live/scan")).arrayBuffer());
      live.scanVersion = state.scan.version;
      gl.bindBuffer(gl.ARRAY_BUFFER, buffers.scan);
      gl.bufferData(gl.ARRAY_BUFFER, xyz, gl.DYNAMIC_DRAW);
      scan = xyz.length ? { count: xyz.length / 3, stats: scan?.stats || describe(xyz) } : null;
    }
    for (const name of ["removed", "added"]) {
      if (!state[name]) delete changes[name]; // map_change_node is not running
      else if (el("show-changes").checked && state[name].version !== changes[name]?.version) {
        const xyz = new Float32Array(await (await fetch(`/api/live/${name}`)).arrayBuffer());
        gl.bindBuffer(gl.ARRAY_BUFFER, buffers[name]);
        gl.bufferData(gl.ARRAY_BUFFER, xyz, gl.DYNAMIC_DRAW);
        changes[name] = { version: state[name].version, count: xyz.length / 3 };
      }
    }
    setPath("live", state.path);
    gl.bindBuffer(gl.ARRAY_BUFFER, buffers.plan);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(state.plan.flat()), gl.DYNAMIC_DRAW);
    plan = state.plan.length;
    robot = state.pose?.xyz || null;
    axes = state.pose?.axes;
    if (robot) {
      gl.bindBuffer(gl.ARRAY_BUFFER, buffers.robot);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(robot), gl.DYNAMIC_DRAW);
    }
    if (!live.framed && reference()) {
      live.framed = true;
      fit();
    }
    if (cloud?.key === "live" && !live.fitMap) {
      live.fitMap = true; // reframe once on the first submap, which is larger than a single scan
      fit();
    }
    if (el("follow").checked && robot) camera.target = [...robot];
    message(reference() ? "" : state.pose ? "첫 스캔을 기다리는 중…" : "SLAM 출력을 기다리는 중…");
    updateLabels();
  } catch {
    if (mode === "live") {
      el("connection").dataset.state = "lost";
      el("connection").textContent = "연결 끊김";
    }
  } finally {
    live.busy = false;
  }
}

// cmd: { x, y, yaw }, null when Nav2 is not commanding, undefined when that is unknown.
// allowed: false while the safety gate stops Nav2, null when no gate runs.
function showNavCmd(cmd, allowed) {
  clearTimeout(navCmdTimer);
  // An old command must not look current after the connection drops or while a large map downloads.
  if (cmd !== undefined) {
    navCmdTimer = setTimeout(() => {
      showNavCmd();
      el("shuttle").textContent = "왕복 상태 확인 불가"; // seen only if a shuttle was shown
    }, 2000);
  }
  el("nav-cmd").classList.toggle("idle", !cmd && allowed !== false);
  el("gate-stop").hidden = allowed !== false;
  el("nav-cmd-label").textContent = cmd ? "Nav2 명령" : cmd === null ? "Nav2 명령 없음" : "Nav2 명령 확인 불가";
  el("nav-cmd-values").hidden = !cmd;
  // Already rounded by the server, so a negative value never prints as -0.00.
  if (cmd) for (const [key, v] of Object.entries(cmd)) el(`nav-cmd-${key}`).textContent = `${v < 0 ? "" : "+"}${v.toFixed(2)}`;
}

// run: the server's last shuttle, null or undefined when there was none. z: height to draw A and B at.
function showShuttle(run, z = 0) {
  shuttle = run?.state === "driving" || run?.state === "waiting";
  document.querySelectorAll("[data-shuttle]").forEach((node) => { node.hidden = !shuttle; });
  el("shuttle").hidden = !run;
  if (!run) return;
  const doing = run.state === "driving" ? `${run.to}로 가는 중` : run.lap === 1 && run.to === "B" ? "곧 출발" : "도착, 잠시 대기";
  el("shuttle").textContent = shuttle ? `왕복 ${run.lap}/${run.laps} · ${doing}`
    : run.state === "finished" ? "왕복 끝" : `왕복 중단: ${run.reason}`;
  for (const [name, at] of [["shuttleA", run.a], ["shuttleB", run.b]]) {
    gl.bindBuffer(gl.ARRAY_BUFFER, buffers[name]);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([...at, z]), gl.DYNAMIC_DRAW);
  }
}

function showLive(state) {
  const signal = (node, status, label) => { node.dataset.state = status; node.textContent = label; };
  signal(el("connection"), "ok", "Jetson 연결됨");
  showNavCmd(state.nav_cmd, state.gate_allowed);
  showShuttle(state.shuttle, state.pose ? state.pose.xyz[2] - LIDAR_HEIGHT : 0);
  const note = el("live-note");
  el("clear-path").hidden = !state.available;
  el("pose-mode").hidden = !state.set_pose; // only with --set-pose, and only while the localizer runs
  floorZ = state.floor_z ?? null;
  if (posing && !state.set_pose) setPosing(false);
  if (!state.available) {
    signal(el("live-status"), "lost", "사용 불가");
    note.hidden = false;
    note.textContent = state.reason;
    message("실시간 보기를 사용할 수 없습니다");
    return;
  }
  const pose = state.pose;
  const running = pose && pose.age < 2;
  signal(el("live-status"), running ? "ok" : pose ? "lost" : "wait", running ? "실행 중" : pose ? "출력 중단" : "대기");
  note.hidden = Boolean(state.map) || !running;
  note.textContent = "전역 지도는 로봇이 움직여 첫 서브맵이 완성된 뒤 나타납니다. 그 전에는 현재 스캔만 보입니다.";
  el("map-title").textContent = state.map ? `${state.topics.map} (실시간)` : "실시간 SLAM";
  el("live-domain").textContent = state.domain;
  el("live-pose").textContent = pose ? pose.xyz.map((v) => v.toFixed(2)).join(", ") : "—";
  el("live-rate").textContent = running ? `${state.rate_hz.toFixed(1)} Hz` : "—";
  el("live-points").textContent = state.map ? state.map.points.toLocaleString() : "—";
  el("live-map-age").textContent = state.map ? `${state.map.age.toFixed(0)} s 전` : "—";
  el("live-path").textContent = `${state.path_m.toFixed(2)} m`;
  const cells = (layer) => `${(layer?.points ?? 0).toLocaleString()}칸`;
  el("live-changes").textContent = state.removed || state.added
    ? `없어짐 ${cells(state.removed)} · 새로 생김 ${cells(state.added)}` : "감지 꺼짐";
  el("live-localization").textContent = state.localization || "—";
  document.querySelectorAll("[data-goal]").forEach((node) => { node.hidden = !state.goals; });
  el("live-plan").textContent = state.plan.length > 1 ? `목표까지 ${state.plan_m.toFixed(2)} m` : "목표 없음";
}

// ---- modes ----

function select(next) {
  mode = next;
  pending?.abort();
  cloud = scan = path = robot = null;
  changes = {};
  plan = 0;
  live = { mapVersion: 0, scanVersion: 0, framed: false, fitMap: false, timer: live.timer, busy: false };
  for (const key of ["saved", "live"]) {
    const button = el(`show-${key}`);
    if (key === next) button.setAttribute("aria-current", "page");
    else button.removeAttribute("aria-current");
  }
  document.querySelectorAll("[data-mode]").forEach((node) => { node.hidden = node.dataset.mode !== next; });
  document.querySelectorAll("[data-goal]").forEach((node) => { node.hidden = true; }); // shown again by showLive
  el("goal-mode").checked = false;
  setAim(null);
  showShuttle(null);
  el("pose-mode").hidden = true;
  setPosing(false);
  clearInterval(live.timer);
  if (next === "live") {
    history.replaceState(null, "", "?live"); // saved mode sets ?map= once its list has loaded
    message("SLAM 출력을 기다리는 중…");
    live.timer = setInterval(pollLive, 500);
    pollLive();
  } else {
    startSaved();
  }
  updateLabels();
}

async function startSaved() {
  await loadList();
  if (mode !== "saved") return;
  el("connection").dataset.state = maps.length ? "ok" : "wait";
  el("connection").textContent = `지도 ${maps.length}개`;
  if (!maps.length) {
    message("maps/3d/ 아래에 map.ply가 없습니다 (scripts/save_map.sh)");
    return;
  }
  history.replaceState(null, "", `?map=${encodeURIComponent(el("map-select").value)}`);
  showInfo();
  loadSaved();
}

el("show-saved").addEventListener("click", () => select("saved"));
el("show-live").addEventListener("click", () => select("live"));
el("map-select").addEventListener("change", () => {
  history.replaceState(null, "", `?map=${encodeURIComponent(el("map-select").value)}`);
  showInfo();
  loadSaved();
});
el("max-points").addEventListener("change", () => {
  if (mode === "saved") loadSaved();
  else live.mapVersion = 0; // refetch the live map at the new size on the next poll
});
for (const id of ["clip", "point-size", "show-path", "hide-outliers", "show-scan", "show-changes", "follow"]) {
  el(id).addEventListener("input", updateLabels);
}
el("toggle-changes").addEventListener("click", () => el("show-changes").click()); // click() also fires the checkbox's input event
el("fit").addEventListener("click", () => fit());
el("top-view").addEventListener("click", () => fit(true));
canvas.addEventListener("contextmenu", (event) => event.preventDefault());
canvas.addEventListener("wheel", (event) => {
  event.preventDefault();
  camera.distance = Math.min(500, Math.max(0.3, camera.distance * (event.deltaY < 0 ? 1 / 1.15 : 1.15)));
  redraw();
}, { passive: false });
canvas.addEventListener("pointerdown", (event) => {
  if (posing && event.button === 0 && !event.shiftKey) {
    startPose(event); // leaves drag null, so the camera stays still. Right or Shift drag still pans
    return;
  }
  canvas.setPointerCapture(event.pointerId);
  drag = { x: event.clientX, y: event.clientY, pan: event.button === 2 || event.shiftKey,
           startX: event.clientX, startY: event.clientY };
});

// ---- goals (the controls appear only when the server runs with --goals) ----

const post = (url, body = {}) => fetch(url, {
  method: "POST", headers: { "Content-Type": "application/json", "X-Map-Viewer": "1" }, body: JSON.stringify(body),
});

// Where the clicked pixel meets the horizontal plane at this height.
function floorPoint(event, z) {
  const box = canvas.getBoundingClientRect();
  const { back, eye, right, up } = cameraBasis();
  const sx = (2 * (event.clientX - box.left) / box.width - 1) * FOV_TAN * box.width / box.height;
  const sy = (1 - 2 * (event.clientY - box.top) / box.height) * FOV_TAN;
  const ray = [0, 1, 2].map((i) => -back[i] + right[i] * sx + up[i] * sy);
  const t = (z - eye[2]) / ray[2];
  return ray[2] < 0 && t > 0 ? [eye[0] + ray[0] * t, eye[1] + ray[1] * t, z] : null;
}

// A clicked goal waits in the bar over the map until "보내기". No browser dialog: a cross-origin iframe (the dashboard) blocks them.
function setAim(point, text = "") {
  aim = point;
  el("goal-bar").hidden = !point;
  el("goal-text").textContent = text;
  el("goal-send").disabled = el("shuttle-send").disabled = false;
  if (point) {
    gl.bindBuffer(gl.ARRAY_BUFFER, buffers.aim);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(point), gl.DYNAMIC_DRAW);
  }
  redraw();
}

canvas.addEventListener("pointerup", (event) => {
  // A goal is a left click that did not drag, so rotating the view never sends one.
  const still = drag && !drag.pan && Math.hypot(event.clientX - drag.startX, event.clientY - drag.startY) < 5;
  if (!still || event.button !== 0 || mode !== "live" || !el("goal-mode").checked || !robot) return;
  const goal = floorPoint(event, robot[2] - LIDAR_HEIGHT);
  if (!goal) return;
  const away = Math.hypot(goal[0] - robot[0], goal[1] - robot[1]).toFixed(1);
  const where = `지도 좌표 (${goal[0].toFixed(2)}, ${goal[1].toFixed(2)}), 현재 위치에서 ${away} m`;
  setAim(goal, `로봇이 이 지점으로 걸어갑니다. ${where}`);
});
async function sendAim(url, options = {}) {
  const sent = aim;
  if (!sent) return;
  el("goal-send").disabled = el("shuttle-send").disabled = true;
  const reply = await post(url, { x: sent[0], y: sent[1], ...options }).catch(() => null);
  const reason = !reply ? "연결 끊김" : reply.ok ? "" : (await reply.json().catch(() => ({}))).error || `${reply.status}, 위치 추정과 Nav2가 켜져 있는지 확인하세요`;
  if (aim !== sent) return; // replaced or dropped while sending
  if (reason) setAim(sent, `목표를 보내지 못했습니다 (${reason}).`);
  else setAim(null);
}
el("goal-send").addEventListener("click", () => sendAim("/api/goal"));
el("shuttle-send").addEventListener("click", () => {
  if (el("laps").reportValidity()) sendAim("/api/shuttle", { laps: Number(el("laps").value) });
});
el("goal-drop").addEventListener("click", () => setAim(null));
el("goal-mode").addEventListener("change", () => {
  if (el("goal-mode").checked) setPosing(false);
  else setAim(null);
});
el("goal-cancel").addEventListener("click", () => { setAim(null); post("/api/cancel"); });

// ---- robot pose by hand (the control appears only with --set-pose, while saved-map localization runs) ----

const POSE_HINT = "로봇이 있는 곳을 누른 채, 로봇이 바라보는 방향으로 드래그하세요.";
const MIN_POSE_DRAG = 20; // px: a shorter drag gives no reliable heading

function setPose(next, text) {
  pose = next;
  el("pose-text").textContent = text;
  el("pose-send").hidden = !next;
  el("pose-send").disabled = false;
  el("pose-drop").textContent = next ? "취소" : "닫기";
  redraw();
}

function setPosing(on) {
  posing = on;
  poseDrag = null;
  el("pose-mode").setAttribute("aria-pressed", on);
  el("viewport").classList.toggle("posing", on);
  el("pose-bar").hidden = !on;
  if (on) { // a goal and a pose must never be chosen by the same press
    el("goal-mode").checked = false;
    setAim(null);
  }
  setPose(null, POSE_HINT);
}

function startPose(event) {
  if (poseDrag) return; // a second finger
  const at = floorZ == null ? null : floorPoint(event, floorZ);
  setPose(null, floorZ == null ? "저장 지도를 아직 받지 못했습니다. 잠시 뒤 다시 하세요." : POSE_HINT);
  if (!at) return;
  canvas.setPointerCapture(event.pointerId);
  poseDrag = { id: event.pointerId, x: event.clientX, y: event.clientY, at };
}

// Flat arrow on the floor from the press point to the pointer: shaft (two triangles) and head.
function movePose(event) {
  const [x, y, z] = poseDrag.at;
  const tip = floorPoint(event, z);
  if (!tip || Math.hypot(event.clientX - poseDrag.x, event.clientY - poseDrag.y) < MIN_POSE_DRAG) {
    setPose(null, POSE_HINT);
    return;
  }
  const [dx, dy] = [tip[0] - x, tip[1] - y];
  const at = (along, side) => [x + dx * along - dy * side, y + dy * along + dx * side, z];
  const [a, b, c, d] = [at(0, 0.05), at(0, -0.05), at(0.7, 0.05), at(0.7, -0.05)];
  gl.bindBuffer(gl.ARRAY_BUFFER, buffers.pose);
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([a, b, c, c, b, d, at(0.7, 0.16), at(0.7, -0.16), at(1, 0)].flat()), gl.DYNAMIC_DRAW);
  const yaw = Math.atan2(dy, dx);
  setPose({ x, y, yaw }, `로봇 위치를 (${x.toFixed(2)}, ${y.toFixed(2)}), 방향 ${(yaw * 180 / Math.PI).toFixed(0)}°로 바꿉니다. 진행 중인 목표는 취소됩니다. 다시 드래그하면 새로 고릅니다.`);
}

el("pose-mode").addEventListener("click", () => setPosing(!posing));
el("pose-drop").addEventListener("click", () => (pose ? setPose(null, POSE_HINT) : setPosing(false)));
canvas.addEventListener("pointermove", (event) => { if (event.pointerId === poseDrag?.id) movePose(event); });
canvas.addEventListener("pointerup", (event) => {
  if (event.pointerId !== poseDrag?.id) return;
  movePose(event);
  poseDrag = null;
  if (!pose) setPose(null, `드래그가 짧아 방향을 알 수 없습니다. ${POSE_HINT}`);
});
canvas.addEventListener("lostpointercapture", (event) => {
  if (event.pointerId !== poseDrag?.id) return; // after a normal pointerup poseDrag is already null
  poseDrag = null; // the browser took the pointer away: the drag was not finished
  setPose(null, POSE_HINT);
});
el("pose-send").addEventListener("click", async () => {
  const sent = pose;
  if (!sent || poseDrag) return;
  el("pose-send").disabled = true;
  const reply = await post("/api/initialpose", sent).catch(() => null);
  const reason = !reply ? "연결 끊김" : reply.ok ? "" : (await reply.json().catch(() => ({}))).error || reply.status;
  if (pose !== sent) return; // replaced or dropped while sending
  if (reason) setPose(sent, `위치를 지정하지 못했습니다 (${reason}).`);
  else setPose(null, "위치를 보냈습니다. 흰색 스캔이 지도의 벽과 겹치는지 확인하세요. 어긋나면 다시 드래그하세요.");
});

// Works without --goals: it only clears the trail the server keeps. The next poll redraws from the new path.
el("clear-path").addEventListener("click", async () => {
  const reply = await post("/api/clear_path").catch(() => null);
  if (!reply?.ok || mode !== "live") return;
  setPath("live", []);
  el("live-path").textContent = "0.00 m";
  redraw();
});
canvas.addEventListener("pointermove", (event) => {
  if (!drag) return;
  const dx = event.clientX - drag.x;
  const dy = event.clientY - drag.y;
  drag.x = event.clientX;
  drag.y = event.clientY;
  if (drag.pan) {
    el("follow").checked = false; // panning away means the user no longer wants to follow the robot
    const k = camera.distance * 0.0016;
    const { yaw } = camera;
    camera.target[0] += (Math.sin(yaw) * dx - Math.cos(yaw) * dy) * k;
    camera.target[1] += (-Math.cos(yaw) * dx - Math.sin(yaw) * dy) * k;
  } else {
    camera.yaw -= dx * 0.006;
    camera.pitch = Math.min(1.5697, Math.max(-0.2, camera.pitch + dy * 0.006));
  }
  redraw();
});
canvas.addEventListener("lostpointercapture", () => { drag = null; });
new ResizeObserver(redraw).observe(el("viewport"));
select(new URLSearchParams(location.search).has("live") ? "live" : "saved");
