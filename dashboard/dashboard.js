"use strict";

const get = id => document.getElementById(id);
const canvas = get("cloud");
const ctx = canvas.getContext("2d");
const target = get("target");
const orbit = get("orbit");
const topView = get("top");
const navigationButtons = [orbit, topView, get("zoom-in"), get("zoom-out"), get("reset-view")];
const number = new Intl.NumberFormat("zh-CN", { maximumFractionDigits: 1 });
const mode = get("mode");
const connection = get("connection");
const command = get("command");
const execution = get("execution");
const stop = get("stop");
const folderInput = get("photo-folder");
const chooseFolder = get("pick-photos");
const reconstruct = get("reconstruct");
const reconstructionStatus = get("reconstruction-status");
const reconstructionResult = get("reconstruction-result");
const gsOption = get("train-gs");
const autoTargets = get("auto-targets");
const markerSize = get("marker-size");
const carWidth = get("car-width");
const carLength = get("car-length");
const carShape = get("car-shape");
const tableSupportMode = get("table-support-mode");
const cupAction = get("cup-action");
const activateScene = get("activate-scene");
const activationStatus = get("activation-status");
const gsButton = get("gaussians");
const gsContainer = get("gs-viewer");
const gsStatus = get("gs-status");
const gsOverlay = get("gs-overlay");
const gsTargets = get("gs-targets");
const gsTargetOutlines = get("gs-target-outlines");
const svgNamespace = "http://www.w3.org/2000/svg";
const depart = get("depart");
const startConfirmed = get("start-confirmed");
const targetSearch = get("target-search");
const targetKeyword = get("target-keyword");
const targetSearchStatus = get("target-search-status");
const targetList = get("target-list");
const stages = {
  uploading: "正在接收照片",
  starting: "正在启动重建",
  features: "正在提取特征",
  matching: "正在匹配照片",
  mapping: "正在恢复相机位姿和三维点",
  export: "正在导出点云",
  gaussians: "正在训练实景 GS",
  semantics: "正在识别目标、标定小车并检查路线",
};

const colors = { car: "#44d9ed", cup: "#83b7ff", route: "#71efdb" };
const stateLabels = {
  idle: "等待指令", running: "处理中", stopping: "正在停车",
  stopped: "已停车", completed: "动作指令执行结束", previewed: "预演完成", error: "执行失败",
};
const commandLabels = { 22: "前进", 23: "后退", 24: "停车" };
const connectionLabels = {
  online: "小车已连接", offline: "小车未连接", connecting: "正在连接小车", not_polled: "未启用小车轮询",
  disconnected: "等待连接小车",
  usb: "小车已通过 USB 连接",
};

let scene;
let model;
let selected = false;
let lastCommand;
let waitingForStop = false;
let yaw = 0;
let elevation = 0;
let zoom = 1;
let view = "orbit";
let drag;
let sceneRequest = 0;
let photos = [];
let folderName = "";
let submitting = false;
let currentJob;
let latestResult;
let gsAvailable = false;
let gsViewer;
let gsRequest = 0;
let gsTimeout;
let gatewayStatus;
let departing = false;
let activeTarget;
let activeRoute;
let gsMarkers = [];
let sceneCloud;
let viewingResult = false;
let activating = false;
let refreshingScene = false;
let startupSceneResolved = false;
let activatedResult;

const subtract = (a, b) => a.map((value, axis) => value - b[axis]);
const dot = (a, b) => a.reduce((sum, value, axis) => sum + value * b[axis], 0);
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const unit = vector => {
  const length = Math.hypot(...vector);
  if (length === 0) throw new Error("场景坐标轴无效");
  return vector.map(value => value / length);
};
const limit = (value, low, high) => Math.min(high, Math.max(low, value));
const isPoint = point => Array.isArray(point) && point.length === 3 && point.every(Number.isFinite);
const hasPose = geometry => ["start", "front", "up"].every(key => isPoint(geometry?.[key]));
const hasRouteGeometry = geometry => hasPose(geometry) && isPoint(geometry.stop) && isPoint(geometry.target);

function sceneCarPose(currentScene) {
  const display = currentScene?.car_display_pose;
  if (display?.state === "ready" && hasPose(display.geometry)) {
    return { start: [...display.geometry.start], front: [...display.geometry.front] };
  }
  if (!currentScene || currentScene.calibration && currentScene.calibration.state !== "ready") return null;
  const pose = currentScene.calibration?.geometry || currentScene.geometry;
  if (!hasPose(pose)) return null;
  // Display the code on top of the scanned car, with the same horizontal axle
  // position; do not pretend that this static reconstruction is live tracking.
  const anchor = isPoint(currentScene.calibration?.marker?.center) ? currentScene.calibration.marker.center : pose.start;
  return { start: [...anchor], front: anchor.map((value, i) => value + pose.front[i] - pose.start[i]) };
}
const sceneMatchesStatus = () => !scene?.scene_id || scene.scene_id === (gatewayStatus?.scene_id ?? gatewayStatus?.navigation?.scene_id);
const hasCandidate = item => !item.unavailable_reason && (item.status === "reachable" || item.web_ready || Array.isArray(item.waypoints))
  && hasRouteGeometry(item.geometry);

function candidateLabel(item) {
  if (item.status === "unlocalized") return "未核实 · 无三维坐标";
  if (item.status === "reachable" && !item.unavailable_reason) return "可预览路线";
  if (!item.unavailable_reason && item.web_ready) return "可预览路线";
  if (!isPoint(item.geometry?.target)) return "证据不足";
  if (scene?.calibration?.state !== "ready" && scene?.calibration) return "已定位 · 待场景标定";
  if (["blocked", "unreachable"].includes(item.status)) return "路线受阻";
  return item.unavailable_reason || "证据不足";
}

function parseCloud(buffer, semantic) {
  const decoder = new TextDecoder();
  const header = decoder.decode(new Uint8Array(buffer, 0, Math.min(4096, buffer.byteLength)));
  const end = /^end_header\r?\n/m.exec(header);
  const vertex = /^element vertex (\d+)\r?$/m.exec(header);
  const count = Number(vertex?.[1]);
  if (!header.startsWith("ply") || !end || !count) throw new Error("PLY 点云为空或格式无效");
  const offset = end.index + end[0].length;
  const binary = /^format binary_little_endian 1\.0\r?$/m.test(header);
  const ascii = /^format ascii 1\.0\r?$/m.test(header);
  if (!binary && !ascii) throw new Error("请使用带 XYZ RGB 的 COLMAP PLY");
  const data = new DataView(buffer, offset);
  const lines = ascii ? decoder.decode(data).trim().split(/\r?\n/) : [];
  if (binary ? data.byteLength < 15 * count : lines.length < count) throw new Error("PLY 点云不完整");

  // Limit browser drawing work while keeping the original PLY available for download.
  const stride = Math.max(1, Math.ceil(count / 25000));
  const points = [];
  for (let index = 0; index < count; index += stride) {
    const row = index * 15;
    const values = binary ? [
      data.getFloat32(row, true), data.getFloat32(row + 4, true), data.getFloat32(row + 8, true),
      data.getUint8(row + 12), data.getUint8(row + 13), data.getUint8(row + 14),
    ] : lines[index].trim().split(/\s+/).map(Number);
    if (values.length !== 6 || !values.every(Number.isFinite)) throw new Error("PLY 点坐标或颜色无效");
    const [x, y, z, r, g, b] = values;
    let label = null;
    if (semantic && r === 255 && g === 115 && b === 20) label = "cup";
    if (semantic && r === 0 && g === 210 && b === 245) label = "car";
    points.push({ xyz: [x, y, z], label, color: label ? colors[label] : "rgb(" + [r, g, b].join(",") + ")" });
  }
  return { points, count };
}

function buildModel(points, currentScene) {
  const geometry = hasPose(currentScene.geometry) ? currentScene.geometry : null;
  const origin = geometry?.start || [0, 0, 0];
  const up = unit(geometry?.up || currentScene.view_up || [0, 0, 1]);
  const right = geometry ? subtract(geometry.front, origin) : currentScene.view_right || [1, 0, 0];
  const side = unit(cross(up, right));
  const forward = cross(side, up);
  const local = xyz => {
    const relative = subtract(xyz, origin);
    return [dot(relative, forward), dot(relative, side), dot(relative, up)];
  };

  const markers = hasRouteGeometry(geometry) ? Object.fromEntries(
    ["start", "front", "stop", "target"].map(key => [key, local(geometry[key])])
  ) : null;
  const position = points.map(point => ({ ...point, xyz: local(point.xyz) }));
  // Frame the navigation area. Distant background points are still visible when zooming out.
  const focus = markers
    ? [...Object.values(markers), ...position.filter(point => point.label).map(point => point.xyz)]
    : position.map(point => point.xyz);
  const min = [...(focus[0] || [0, 0, 0])];
  const max = [...min];
  for (const xyz of focus) {
    for (let axis = 0; axis < 3; axis++) {
      min[axis] = Math.min(min[axis], xyz[axis]);
      max[axis] = Math.max(max[axis], xyz[axis]);
    }
  }
  return {
    points: position, markers, min, max,
    car: sceneCarPose(currentScene) && Object.fromEntries(Object.entries(sceneCarPose(currentScene)).map(([key, p]) => [key, local(p)])),
    waypoints: (geometry?.waypoints || []).filter(isPoint).map(local),
    targets: (currentScene.targets || []).filter(item => isPoint(item.geometry?.target))
      .map(item => ({ id: item.id, xyz: local(item.geometry.target) })),
    center: min.map((value, axis) => (value + max[axis]) / 2),
    span: Math.max(.01, Math.hypot(...subtract(max, min))),
  };
}

function line(a, b, color, width = 1, dash = []) {
  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash);
  ctx.moveTo(a[0], a[1]);
  ctx.lineTo(b[0], b[1]);
  ctx.stroke();
  ctx.setLineDash([]);
}

function circle([x, y], radius, color, outline = false) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  if (outline) {
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = color;
    ctx.stroke();
  } else {
    ctx.fillStyle = color;
    ctx.fill();
  }
}

function label([x, y], text, color, width, height) {
  ctx.font = "12px system-ui, Microsoft YaHei, sans-serif";
  const badge = ctx.measureText(text).width + 16;
  const left = limit(x - badge / 2, 5, width - badge - 5);
  const baseline = limit(y, 27, height - 11);
  ctx.fillStyle = "#0a1725ed";
  ctx.fillRect(left, baseline - 16, badge, 23);
  ctx.fillStyle = color;
  ctx.fillText(text, left + 8, baseline);
}

function draw() {
  if (!model) return;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (width < 1 || height < 1) return;
  const ratio = Math.min(devicePixelRatio || 1, 2);
  const pixelWidth = Math.round(width * ratio);
  const pixelHeight = Math.round(height * ratio);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, width, height);

  const { center, markers, min, max, points, span } = model;
  const scale = Math.min(width * .86, height * 1.32) / span * zoom;
  const sin = Math.sin(yaw);
  const cos = Math.cos(yaw);
  const rise = Math.sin(elevation);
  const depth = Math.cos(elevation);
  const project = xyz => {
    const [x, y, z] = subtract(xyz, center);
    const side = x * sin + y * cos;
    return [
      width / 2 + (x * cos - y * sin) * scale,
      height / 2 - (z * depth + side * rise) * scale,
      side * depth - z * rise,
    ];
  };

  const floor = min[2] - span * .04;
  const inset = span * .08;
  for (let i = 0; i <= 12; i++) {
    const x = min[0] - inset + (max[0] - min[0] + 2 * inset) * i / 12;
    const y = min[1] - inset + (max[1] - min[1] + 2 * inset) * i / 12;
    line(project([x, min[1] - inset, floor]), project([x, max[1] + inset, floor]), "#274259a8");
    line(project([min[0] - inset, y, floor]), project([max[0] + inset, y, floor]), "#274259a8");
  }

  const projected = points.map(point => ({ ...point, screen: project(point.xyz) }));
  projected.sort((a, b) => b.screen[2] - a.screen[2]);
  projected.forEach(({ screen, color, label: semantic }) => {
    ctx.globalAlpha = semantic === "cup" && !selected ? .63 : semantic ? .94 : .9;
    circle(screen, semantic === "cup" && selected ? 3.3 : semantic ? 2.5 : 2, color);
  });
  ctx.globalAlpha = 1;
  for (const item of model.targets) {
    circle(project(item.xyz), item.id === activeTarget?.id ? 12 : 7, colors.cup, true);
  }
  if (markers && selected) {
    const start = project(markers.start);
    const end = project(markers.stop);
    const cup = project(markers.target);
    const path = model.waypoints.length > 1 ? model.waypoints.map(project) : [start, end];
    for (let index = 1; index < path.length; index++) line(path[index - 1], path[index], colors.route, 2.5, [7, 5]);
    circle(end, 6, colors.route, true);
    circle(cup, 12, colors.cup, true);
    label([end[0], end[1] + 24], activeTarget?.task === "contact" ? "接触终点" : "计划停车点", colors.route, width, height);
  }
  if (!model.car) return;
  const start = project(model.car.start);
  const front = project(model.car.front);
  const angle = Math.atan2(front[1] - start[1], front[0] - start[0]);
  line(start, front, colors.car, 2.1);
  for (const offset of [-.57, .57]) {
    line(front, [front[0] - 9 * Math.cos(angle + offset), front[1] - 9 * Math.sin(angle + offset)], colors.car, 2.1);
  }
  circle(start, 4.5, colors.car);
  label([start[0], start[1] - 13], "小车位置（拍摄时）", colors.car, width, height);
}

function selectView(next) {
  gsRequest += 1;
  clearTimeout(gsTimeout);
  gsViewer?.destroy();
  gsViewer = undefined;
  gsContainer.hidden = true;
  gsOverlay.hidden = true;
  gsStatus.hidden = true;
  canvas.hidden = false;
  get("cloud-zoom").hidden = false;
  get("recon-legend").textContent = scene?.calibration?.state === "ready" ? "原色点云 · 已标定" : "原色点云 · 尺度未标定";
  gsButton.setAttribute("aria-pressed", "false");
  view = next;
  const orientation = model?.markers ? Math.PI : 0;
  yaw = next === "top" ? orientation : orientation - .28;
  elevation = next === "top" ? Math.PI / 2 : .72;
  zoom = .95;
  orbit.setAttribute("aria-pressed", String(next === "orbit"));
  topView.setAttribute("aria-pressed", String(next === "top"));
  draw();
}

function convexSilhouette(points) {
  if (points.length < 3) return [];
  const sorted = points.sort((a, b) => a.x - b.x || a.y - b.y);
  const side = (a, b, c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
  const edge = order => {
    const chain = [];
    for (const point of order) {
      while (chain.length > 1 && side(chain[chain.length - 2], chain[chain.length - 1], point) <= 0) chain.pop();
      chain.push(point);
    }
    return chain.slice(0, -1);
  };
  return [...edge(sorted), ...edge(sorted.reverse())];
}

function renderGsMarkers(items) {
  gsTargets.replaceChildren();
  gsTargetOutlines.replaceChildren();
  gsMarkers = items.filter(item => isPoint(item.gs_navigation?.geometry?.target)).map(item => {
    const group = document.createElement("div");
    const hit = document.createElement("button");
    const outline = document.createElementNS(svgNamespace, "polygon");
    const choose = () => {
      targetSearchStatus.hidden = true;
      selectTarget(item, true);
    };
    group.className = "gs-target";
    group.dataset.targetId = item.id;
    group.hidden = true;
    hit.type = "button";
    hit.className = "gs-target-hit";
    hit.setAttribute("aria-label", item.name);
    outline.setAttribute("class", "gs-target-outline");
    outline.setAttribute("hidden", "");
    hit.addEventListener("click", choose);
    hit.addEventListener("pointerenter", () => outline.classList.add("highlighted"));
    hit.addEventListener("pointerleave", () => outline.classList.remove("highlighted"));
    hit.addEventListener("focus", () => outline.classList.add("highlighted"));
    hit.addEventListener("blur", () => outline.classList.remove("highlighted"));
    group.append(hit);
    gsTargets.append(group);
    gsTargetOutlines.append(outline);
    return { item, group, hit, outline };
  });
}

function drawGsMarker(marker, project, width, height) {
  const { item, group, hit, outline: shape } = marker;
  const navigation = item.gs_navigation;
  const position = project(navigation.geometry.target);
  group.style.zIndex = item.id === activeTarget?.id ? "2" : "1";
  hit.setAttribute("aria-pressed", String(item.id === activeTarget?.id));
  shape.classList.toggle("selected", item.id === activeTarget?.id);
  const vertices = navigation.cup_outline || navigation.cup_points;
  hit.classList.toggle("location-only", !vertices);
  if (!vertices) {
    const visible = position && position.x >= 0 && position.x <= width && position.y >= 0 && position.y <= height;
    group.hidden = !visible;
    shape.toggleAttribute("hidden", true);
    if (visible) {
      Object.assign(hit.style, { left: position.x - 10 + "px", top: position.y - 10 + "px",
        width: "20px", height: "20px", clipPath: "circle(50%)" });
    }
    return;
  }
  const points = vertices.map(project).filter(Boolean);
  const outline = convexSilhouette(points);
  const x = outline.map(point => point.x);
  const y = outline.map(point => point.y);
  const left = Math.min(...x);
  const right = Math.max(...x);
  const top = Math.min(...y);
  const bottom = Math.max(...y);
  const w = right - left;
  const h = bottom - top;
  const visible = outline.length >= 3 && w > 1 && h > 1 && right >= 0 && left <= width && bottom >= 0 && top <= height;
  group.hidden = !visible;
  shape.toggleAttribute("hidden", !visible);
  if (!visible) return;
  shape.setAttribute("points", outline.map(point => point.x.toFixed(1) + "," + point.y.toFixed(1)).join(" "));
  const clip = outline.map(point => ((point.x - left) / w * 100).toFixed(2) + "% "
    + ((point.y - top) / h * 100).toFixed(2) + "%").join(", ");
  Object.assign(hit.style, { left: left + "px", top: top + "px", width: w + "px", height: h + "px",
    clipPath: "polygon(" + clip + ")" });
}

function redrawGsNavigation() {
  const camera = gsViewer?.app.root.findByName("camera")?.camera;
  if (!camera || !gsViewer.state.loaded) return;
  const car = sceneCarPose(scene);
  gsOverlay.hidden = gsMarkers.length === 0 && !car;
  const width = gsOverlay.clientWidth;
  const height = gsOverlay.clientHeight;
  if (!width || !height) return;
  const origin = camera.entity.getPosition();
  const forward = camera.entity.forward;
  const project = ([x, y, z]) => {
    const depth = (x - origin.x) * forward.x + (y - origin.y) * forward.y + (z - origin.z) * forward.z;
    if (depth <= camera.nearClip) return null;
    const point = camera.worldToScreen({ x, y, z }, undefined, width, height);
    return Number.isFinite(point.x) && Number.isFinite(point.y) ? point : null;
  };
  for (const marker of gsMarkers) drawGsMarker(marker, project, width, height);
  const carOverlay = get("gs-car-overlay");
  const carStart = car && project([-car.start[0], -car.start[1], car.start[2]]);
  const carFront = car && project([-car.front[0], -car.front[1], car.front[2]]);
  // Legacy manifests already carry a GS alignment unrelated to their old world
  // frame. Use its shared-camera transform rather than the automatic Rz(180).
  const legacy = !scene.calibration && scene.gs_navigation?.geometry;
  const anchor = legacy && hasPose({ ...legacy, up: [0, 0, 1] }) ? project(legacy.start) : carStart;
  const heading = legacy && hasPose({ ...legacy, up: [0, 0, 1] }) ? project(legacy.front) : carFront;
  const carVisible = anchor && heading && anchor.x >= 0 && anchor.x <= width && anchor.y >= 0 && anchor.y <= height;
  carOverlay.toggleAttribute("hidden", !carVisible);
  if (carVisible) {
    get("gs-car-position").setAttribute("transform", `translate(${anchor.x},${anchor.y})`);
    const dx = heading.x - anchor.x, dy = heading.y - anchor.y;
    const norm = Math.hypot(dx, dy);
    const extension = norm > 0.1 ? Math.max(1, 28 / norm) : 0;
    const arrow = get("gs-car-direction");
    for (const [key, value] of Object.entries({x1:anchor.x, y1:anchor.y,
      x2:anchor.x + dx * extension, y2:anchor.y + dy * extension})) arrow.setAttribute(key, value);
    const text = get("gs-car-label");
    text.setAttribute("x", limit(anchor.x + 15, 4, Math.max(4, width - 155)));
    text.setAttribute("y", limit(anchor.y - 15, 18, height - 6));
  }
  const route = get("gs-route-overlay");
  const geometry = activeRoute?.gs_geometry || activeTarget?.gs_navigation?.geometry;
  if (!selected || !hasRouteGeometry(geometry)) {
    route.toggleAttribute("hidden", true);
    return;
  }
  const start = project(geometry.start);
  const end = project(geometry.stop);
  const front = project(geometry.front);
  const path = (geometry.waypoints?.length > 1 ? geometry.waypoints : [geometry.start, geometry.stop]).map(project);
  const routeVisible = start && end && front && path.every(Boolean);
  route.toggleAttribute("hidden", !routeVisible);
  if (!routeVisible) return;
  const set = (id, attributes) => {
    for (const [key, value] of Object.entries(attributes)) get(id).setAttribute(key, value);
  };
  set("gs-heading", { x1: start.x, y1: start.y, x2: front.x, y2: front.y });
  set("gs-path", { points: path.map(point => point.x + "," + point.y).join(" ") });
  set("gs-start", { cx: start.x, cy: start.y });
  set("gs-end", { cx: end.x, cy: end.y });
  set("gs-end-label", { x: end.x + 9, y: end.y + 19 });
}

async function showGaussians() {
  if (!scene?.gs_url || view === "gaussians") return;
  const current = ++gsRequest;
  const { gs_url, gs_camera } = scene;
  view = "gaussians";
  canvas.hidden = true;
  get("cloud-zoom").hidden = true;
  get("scene-error").hidden = true;
  gsContainer.hidden = false;
  get("recon-legend").textContent = gsMarkers.length ? "实景 GS · 搜索或点击目标" : "实景 GS · 尺度未标定";
  gsStatus.hidden = false;
  gsStatus.textContent = "正在加载实景 GS…";
  orbit.setAttribute("aria-pressed", "false");
  topView.setAttribute("aria-pressed", "false");
  gsButton.setAttribute("aria-pressed", "true");
  try {
    const { createViewer } = await import("/vendor/supersplat/index.js");
    if (current !== gsRequest) return;
    const viewer = await createViewer({
      container: gsContainer,
      contentUrl: gs_url,
      settings: {
        version: 2,
        tonemapping: "none",
        highPrecisionRendering: false,
        background: { color: [0.03, 0.07, 0.11] },
        animTracks: [],
        cameras: [{ initial: gsMarkers.length ? { ...gs_camera, fov: Math.max(75, gs_camera?.fov || 60) } : gs_camera }],
        annotations: [],
        startMode: "default",
      },
      renderer: "webgl",
      nofx: true,
      noanim: true,
    });
    if (current !== gsRequest) {
      viewer.destroy();
      return;
    }
    gsViewer = viewer;
    const showLoaded = () => {
      if (current !== gsRequest) return;
      clearTimeout(gsTimeout);
      gsStatus.hidden = true;
      if (gsMarkers.length || sceneCarPose(scene)) {
        viewer.app.on("postrender", redrawGsNavigation);
        redrawGsNavigation();
      }
    };
    if (viewer.state.loaded) {
      showLoaded();
    } else {
      viewer.events.once("loaded:changed", showLoaded);
      gsTimeout = setTimeout(() => {
        gsStatus.textContent = "实景加载超时。可切回三维点云后重试。";
      }, 45000);
    }
  } catch {
    if (current === gsRequest) gsStatus.textContent = "无法打开实景 GS，请确认浏览器已启用 WebGL。";
  }
}

gsButton.addEventListener("click", showGaussians);

function changeZoom(factor) {
  zoom = limit(zoom * factor, .20, 5);
  draw();
}

function rotate(dx, dy) {
  if (view !== "orbit") return;
  yaw += dx * .009;
  elevation = limit(elevation + dy * .008, .08, 1.55);
  draw();
}

orbit.addEventListener("click", () => selectView("orbit"));
topView.addEventListener("click", () => selectView("top"));
get("reset-view").addEventListener("click", () => selectView(view));
get("zoom-in").addEventListener("click", () => changeZoom(1.22));
get("zoom-out").addEventListener("click", () => changeZoom(1 / 1.22));
canvas.addEventListener("wheel", event => {
  if (!model) return;
  event.preventDefault();
  changeZoom(event.deltaY < 0 ? 1.12 : 1 / 1.12);
}, { passive: false });
canvas.addEventListener("pointerdown", event => {
  if (!model || !event.isPrimary || event.button !== 0 || view !== "orbit") return;
  canvas.setPointerCapture(event.pointerId);
  drag = { id: event.pointerId, x: event.clientX, y: event.clientY };
});
canvas.addEventListener("pointermove", event => {
  if (drag?.id !== event.pointerId) return;
  rotate(event.clientX - drag.x, event.clientY - drag.y);
  drag.x = event.clientX;
  drag.y = event.clientY;
});
canvas.addEventListener("lostpointercapture", () => { drag = null; });
canvas.addEventListener("keydown", event => {
  if (!model) return;
  const keys = { ArrowUp: [0, -12], ArrowDown: [0, 12], ArrowLeft: [-12, 0], ArrowRight: [12, 0] };
  if (event.key === "+" || event.key === "=") changeZoom(1.22);
  else if (event.key === "-") changeZoom(1 / 1.22);
  else if (keys[event.key]) rotate(...keys[event.key]);
  else return;
  event.preventDefault();
});
new ResizeObserver(draw).observe(canvas);

function showRoute() {
  if (!activeRoute) return;
  selected = true;
  target.setAttribute("aria-pressed", "true");
  updateDeparture();
  get("target-action").textContent = "路线已展开";
  get("route-empty").hidden = true;
  get("route").hidden = false;
  draw();
  redrawGsNavigation();
}

function selectTarget(item, preview) {
  if (item && partitionTargets([item]).unconfirmed.length) item = undefined;
  activeTarget = item;
  get("gs-end-label").textContent = item?.task === "contact" ? "接触终点" : "计划停车点";
  const navigation = !viewingResult && scene.web_navigation_configured && sceneMatchesStatus() ? gatewayStatus?.navigation : null;
  activeRoute = item && !item.unavailable_reason && (item.web_ready || hasCandidate(item))
    ? (navigation ? navigation.routes?.[item.id] : item)
    : null;
  selected = false;
  startConfirmed.checked = false;
  get("depart-status").hidden = true;
  get("route").hidden = true;
  get("route-empty").hidden = false;
  get("route-note").textContent = scene.semantics?.support_assumption
    ? "候选路线包含按平整连续桌面推断的遮挡区域，请核对实物通路。小车没有实时定位。"
    : "路线从拍摄时的起点出发。小车没有实时定位。";
  if (item?.task === "contact") get("route-note").textContent += " 本次终点为车头接触杯子。";
  target.hidden = !item || targetList.childElementCount > 0;
  for (const button of targetList.children) {
    button.setAttribute("aria-pressed", String(button.dataset.targetId === item?.id));
  }
  target.setAttribute("aria-pressed", "false");
  get("route-steps").replaceChildren();
  get("target-action").textContent = "查看路线 ›";
  get("departure").hidden = !activeRoute;
  get("route-empty").textContent = scene.geometry ? "选择目标查看转向、距离和计划停车点。" : "目标可查看，标定成功后才能生成路线。";
  if (sceneCloud) {
    // Keep the scene's coordinate basis and replace only the target and route markers.
    const { points } = sceneCloud;
    let modelPoints = points;
    if (item?.id !== "blue_cup") {
      modelPoints = points.map(point => point.label === "cup" ? { ...point, label: null, color: "#68788b" } : point);
    }
    const geometry = { ...scene.geometry, ...item?.geometry, ...activeRoute?.geometry,
      waypoints: activeRoute?.waypoints || activeRoute?.geometry?.waypoints || item?.geometry?.waypoints };
    model = buildModel(modelPoints, { ...scene, geometry });
  }
  if (item) {
    get("route-empty").textContent = item.unavailable_reason || (activeRoute
      ? "选择目标查看转向、距离和计划停车点。" : candidateLabel(item));
    get("target-name").textContent = item.name;
  }
  if (activeRoute) {
    if (activeRoute.waypoints?.length > 2) addStep("途经", (activeRoute.waypoints.length - 2) + " 个路径点");
    if (activeRoute.turn_deg) addStep(activeRoute.turn_deg > 0 ? "左转" : "右转", number.format(Math.abs(activeRoute.turn_deg)) + "°");
    if (activeRoute.distance_cm) addStep("前进", number.format(activeRoute.distance_cm) + " cm");
    if (item.task === "contact") addStep("终点", "接触" + item.name);
    else if (item.push_cm != null) addStep("终点", "接触后再推进 " + number.format(item.push_cm) + " cm");
    else addStep("停车", item.name + "旁" + (item.stand_off_cm ? " · 留 " + item.stand_off_cm + " cm" : ""));
  }
  if (item && !item.unavailable_reason && !activeRoute && navigation) {
    get("route-empty").textContent = navigation.source === "unknown"
      ? "当前位置未确认。请把小车摆回拍摄时的起点，再点「重置起点」。"
      : "小车已在此目标的计划停车点，请选择下一站。";
  }
  if (preview && activeRoute) showRoute();
  else {
    updateDeparture();
    draw();
    redrawGsNavigation();
  }
}

const normalized = value => value.normalize("NFKC").trim().toLowerCase().replace(/[\s_]+/g, "");
function partitionTargets(items) {
  const located = [], unconfirmed = [];
  for (const item of items) {
    (item.status !== "unlocalized" && isPoint(item.geometry?.target) ? located : unconfirmed).push(item);
  }
  return { located, unconfirmed };
}

function renderTargetButtons(items) {
  targetList.replaceChildren();
  const { located, unconfirmed } = partitionTargets(items);
  const summary = get("target-summary");
  const ready = located.filter(hasCandidate).length;
  summary.hidden = !items.length;
  summary.textContent = "已定位 " + located.length + " 项 · 可预览路线 " + ready
    + " · 未核实候选 " + unconfirmed.length;
  const candidateList = get("candidate-list");
  candidateList.replaceChildren();
  get("unconfirmed-targets").hidden = !unconfirmed.length;
  get("unconfirmed-summary").textContent = "未核实检测候选（" + unconfirmed.length + "）";
  for (const item of unconfirmed) {
    const row = document.createElement("div");
    row.className = "target-choice candidate-choice";
    row.textContent = "疑似" + item.name;
    const detail = document.createElement("small");
    detail.textContent = "未核实 · 无三维坐标";
    row.append(detail);
    candidateList.append(row);
  }
  for (const item of located) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "secondary-button target-choice";
    button.dataset.targetId = item.id;
    button.textContent = item.name;
    button.setAttribute("aria-pressed", "false");
    if (item.unavailable_reason || item.status) {
      const detail = document.createElement("small");
      detail.textContent = candidateLabel(item);
      if (item.unavailable_reason) button.title = item.unavailable_reason;
      button.append(detail);
    }
    button.addEventListener("click", () => {
      targetSearchStatus.hidden = true;
      selectTarget(item, true);
    });
    targetList.append(button);
  }
}
targetSearch.addEventListener("submit", event => {
  event.preventDefault();
  if (!scene?.targets?.length) return;
  const located = partitionTargets(scene.targets).located;
  const query = normalized(targetKeyword.value);
  targetSearchStatus.hidden = !query;
  if (!query) { selectTarget(located[0], false); return; }
  const item = located.find(entry => [entry.name, entry.id, ...(entry.keywords || [])].filter(Boolean).some(word => normalized(word) === query));
  targetSearchStatus.textContent = item ? "已找到 " + item.name : "已定位目标中没有此项；未核实候选不可选作导航目标。";
  selectTarget(item, true);
});

target.addEventListener("click", showRoute);

function addStep(action, value) {
  const item = document.createElement("li");
  const label = document.createElement("span");
  const amount = document.createElement("strong");
  label.textContent = action;
  amount.textContent = value;
  item.append(label, amount);
  get("route-steps").append(item);
}

async function request(url, options = {}, timeout = 2500) {
  const response = await fetch(url, { ...options, cache: "no-store", signal: AbortSignal.timeout(timeout) });
  if (!response.ok) {
    const payload = await response.json().catch(() => ({}));
    throw new Error(payload.error || "HTTP " + response.status);
  }
  return response;
}

async function loadScene(result) {
  const revision = ++sceneRequest;
  const message = get("scene-error");
  message.hidden = true;
  try {
    const nextScene = result ? { ...result, ...(result.semantic_scene || {}),
      point_cloud_url: result.cloud_url, gs_url: result.gs_url, gs_camera: result.gs_camera,
      // A reconstruction stays a preview until the explicit activation succeeds.
      web_navigation_configured: false, voice_navigation_configured: false,
      targets: result.semantic_scene?.targets || [], geometry: result.semantic_scene?.geometry,
    } : await (await request("/scene")).json();
    const response = await request(nextScene.point_cloud_url || nextScene.cloud_url, {}, 15000);
    const { points, count } = parseCloud(await response.arrayBuffer(), !result && !nextScene.calibration && Boolean(nextScene.geometry));
    const nextModel = buildModel(points, nextScene);
    if (revision !== sceneRequest) return;
    scene = nextScene;
    viewingResult = Boolean(result);
    sceneCloud = { points };
    model = nextModel;
    selected = false;
    startConfirmed.checked = false;
    get("depart-status").hidden = true;
    get("scene-name").textContent = scene.name;
    get("scene-info").textContent = result ? result.registered + " / " + result.photos + " 张照片已注册 · " + count + " 个重建点" : count + " 个重建点";
    get("route-steps").replaceChildren();
    get("route").hidden = true;
    const emptyRoute = get("route-empty");
    emptyRoute.hidden = false;
    emptyRoute.textContent = result ? "选择自动识别的目标查看路线；设为导航场景后才可出发。" : "选择目标查看转向、距离和计划停车点。";
    target.setAttribute("aria-pressed", "false");
    get("target-action").textContent = "查看路线 ›";
    target.hidden = Boolean(result);
    target.disabled = !scene.targets?.length;
    get("no-scene-target").hidden = Boolean(partitionTargets(scene.targets || []).located.length);
    get("no-scene-target").textContent = result?.semantics_error || scene.semantics?.reason || "当前场景尚无已识别目标。";
    get("view-navigation").hidden = !result;
    get("recon-legend").hidden = !result && !scene.gs_url;
    gsButton.hidden = !scene.gs_url;
    targetSearch.hidden = !partitionTargets(scene.targets || []).located.length;
    renderTargetButtons(scene.targets || []);
    renderGsMarkers(scene.targets || []);
    targetSearchStatus.hidden = true;
    targetKeyword.value = "";
    document.querySelectorAll("[data-route-legend]").forEach(item => { item.hidden = Boolean(result); });
    get("car-legend").hidden = !sceneCarPose(scene);
    const located=partitionTargets(scene.targets || []).located;
    selectTarget(located.find(hasCandidate) || located[0], false);
    for (const button of navigationButtons) button.disabled = false;
    selectView("orbit");
    if (scene.gs_url) showGaussians();
    if (scene.voice_navigation_configured && lastCommand?.blueCup) showRoute();
    updateNavigationPosition();
    updateActivation();
  } catch (error) {
    if (revision !== sceneRequest) return;
    if (!model) get("scene-info").textContent = "加载失败";
    message.textContent = "无法加载场景 · " + error.message;
    message.hidden = false;
  }
}

function renderStatus(status) {
  const previousRevision = gatewayStatus?.navigation?.revision;
  gatewayStatus = status;
  renderSetup(status);
  if (!startupSceneResolved && status.scene_id) {
    startupSceneResolved=true;
    if (viewingResult && currentJob?.id===status.reconstruction_id) {
      activatedResult={id:currentJob.id,sceneId:status.scene_id};
      loadScene();
    }
  }
  const staleScene = scene?.web_navigation_configured && !sceneMatchesStatus();
  if (staleScene && !refreshingScene) {
    startConfirmed.checked = false;
    refreshingScene = true;
    loadScene().finally(() => { refreshingScene = false; });
  }
  if (!staleScene && scene?.web_navigation_configured && status.navigation?.revision !== previousRevision && activeTarget) {
    selectTarget(activeTarget, selected);
  }
  connection.textContent = connectionLabels[status.car_connection] || "后端已连接";
  connection.dataset.state = status.car_connection || "unknown";
  mode.hidden = false;
  mode.dataset.mode = status.mode;
  mode.textContent = status.mode === "live" ? "实车" : "预演";
  const blueCup = status.blue_cup_id != null && status.last_command_id === status.blue_cup_id;
  const newVoiceCup = blueCup && !lastCommand?.blueCup;
  lastCommand = { blueCup };
  if (newVoiceCup && model && scene.voice_navigation_configured) selectTarget(scene.targets[0], true);
  const id = status.last_command_id;
  const title = blueCup ? "去蓝杯" : commandLabels[id];
  const destination = scene?.targets?.find(item => item.id === status.last_target)?.name;
  command.textContent = id == null ? (destination ? "网页 · 去" + destination : "—")
    : title ? title + " · " + id : "ID " + id;
  get("voice-config").textContent = scene?.cloud_url
    ? "重建结果可查看。语音导航使用后端配置的路线。"
    : scene?.voice_navigation_configured
    ? "说「去蓝杯」触发导航 · ID " + status.blue_cup_id
    : status.blue_cup_id == null ? "待配置「去蓝杯」指令 ID。" : "当前语音指令使用另一份路线文件。";
  execution.textContent = stateLabels[status.state] || status.state;
  if (status.state === "stopped" && status.mode === "preview") execution.textContent = "预演已停止";
  const error = get("gateway-error");
  error.textContent = status.error || "";
  error.hidden = !status.error;
  updateDeparture();
  updateNavigationPosition();
  updateActivation();

  if (waitingForStop && id === 24 && (status.state === "stopped" || status.state === "error")) {
    waitingForStop = false;
    const feedback = get("stop-feedback");
    feedback.textContent = status.state === "error" ? "后端报告停车失败。" :
      status.mode === "live" ? "后端已完成停车请求。" : "预演停车已确认。";
  }
}

async function pollStatus() {
  try {
    renderStatus(await (await request("/status")).json());
  } catch {
    gatewayStatus = null;
    updateDeparture();
    updateActivation();
    connection.textContent = "后端未连接";
    connection.dataset.state = "offline";
    mode.hidden = true;
    execution.textContent = "状态不可用";
  } finally {
    setTimeout(pollStatus, 750);
  }
}

function departureReason({inactive,stale,disconnected,unavailable,unconfirmed}) {
  return inactive ? "请先将此重建结果设为导航场景。"
    : stale ? "导航场景已变更，正在刷新；请重新选择目标。"
    : disconnected ? "后端尚未连通小车。请保持电脑连接小车热点，等待连接检测成功。"
    : unavailable ? "此路线尚未加载实测运动速度，完成速度标定后才能出发。"
    : unconfirmed ? "请先勾选确认小车起点、车头方向及沿途空间。" : "";
}

function updateDeparture() {
  const live = gatewayStatus?.mode === "live";
  const unavailable = live && activeTarget?.web_ready && !activeRoute?.live_ready;
  const inactive = viewingResult || !scene?.web_navigation_configured;
  const stale = !sceneMatchesStatus();
  const disconnected=live && ["offline","connecting","disconnected"].includes(gatewayStatus?.car_connection);
  get("confirm-start").hidden = !live || unavailable || inactive || stale;
  const explanation = get("departure-availability");
  explanation.textContent=departureReason({inactive,stale,disconnected,unavailable,
    unconfirmed:live && !startConfirmed.checked && !!activeRoute});
  explanation.hidden=!explanation.textContent;
  depart.textContent = live ? "出发" : "预演出发";
  depart.disabled = inactive || stale || !gatewayStatus || !activeRoute || !activeTarget?.web_ready || unavailable || departing || ["running", "stopping"].includes(gatewayStatus.state)
    || (live && (!startConfirmed.checked || ["offline", "connecting", "disconnected"].includes(gatewayStatus.car_connection)));
}

function updateNavigationPosition() {
  const position = get("navigation-position");
  const navigation = !viewingResult && scene?.web_navigation_configured && sceneMatchesStatus() ? gatewayStatus?.navigation : null;
  position.hidden = !navigation;
  if (!navigation) return;
  const { source } = navigation;
  const name = scene.targets.find(item => item.id === source)?.name;
  get("navigation-source").textContent = name ? "预计当前位置 · " + name + "的计划停车点"
    : source === "start" ? "当前位置 · 拍摄时起点" : "当前位置 · 待确认";
  get("route-note").textContent = (name ? "这段路线从上一站的预计停车位置出发。"
    : "路线从拍摄时的起点出发。小车没有实时定位。")
    + (scene.semantics?.support_assumption ? " 路线含按连续平整桌面推断的遮挡区，请核对实物通路。" : "");
  if (navigation.needs_scene_refresh) get("route-note").textContent="目标已被接触，位置可能改变。请更新场景后再继续导航。";
  get("confirm-start-text").textContent = name ? "已核对小车位置、朝向和沿途空间"
    : "小车已摆回拍摄时的起点并对准车头";
  get("navigation-reset").disabled = ["running", "stopping"].includes(gatewayStatus.state);
}

get("navigation-reset").addEventListener("click", async () => {
  if (gatewayStatus?.mode === "live" && !window.confirm("确认小车已摆回拍摄时的起点，并对准原车头方向？")) return;
  const feedback = get("navigation-message");
  try {
    await request("/navigation/reset", { method: "POST", headers: { "X-Car-Navigate": "reset", "X-Car-Scene": scene?.scene_id || "" } });
    renderStatus(await (await request("/status")).json());
    feedback.hidden = true;
    get("setup-feedback").textContent="起点已重置。现在可选择杯子，确认路线后出发。";
  } catch (error) {
    feedback.textContent = error.message;
    feedback.hidden = false;
    get("setup-feedback").textContent=error.message;
  }
});

startConfirmed.addEventListener("change", updateDeparture);
async function departForTarget() {
  if (!selected || !activeTarget?.web_ready || depart.disabled) return;
  const targetId = activeTarget.id;
  const revision = gatewayStatus.navigation?.revision;
  departing = true;
  startConfirmed.checked = false;
  updateDeparture();
  const feedback = get("depart-status");
  feedback.hidden = false;
  feedback.textContent = "正在提交路线…";
  try {
    await request("/navigate/" + targetId.replaceAll("_", "-"), {
      method: "POST", headers: { "X-Car-Navigate": targetId, "X-Car-Route-Revision": String(revision ?? ""), "X-Car-Scene": scene.scene_id || "" },
    });
    feedback.textContent = gatewayStatus?.mode === "live" ? "路线已提交，查看执行状态。" : "预演已提交。";
  } catch (error) {
    feedback.textContent = error.message;
  } finally {
    departing = false;
    updateDeparture();
  }
}

depart.addEventListener("click", departForTarget);

stop.addEventListener("click", async () => {
  stop.disabled = true;
  const feedback = get("stop-feedback");
  feedback.textContent = "正在发送停车请求…";
  feedback.hidden = false;
  try {
    await request("/stop", { method: "POST" });
    waitingForStop = true;
    feedback.textContent = "后端已接收停车请求，等待执行结果。";
  } catch {
    waitingForStop = false;
    feedback.textContent = "停车请求发送失败，请检查后端连接。";
  } finally {
    stop.disabled = false;
  }
});

function updateReconstructionControls() {
  const busy = submitting || ["uploading", "running"].includes(currentJob?.state);
  reconstruct.disabled = busy || photos.length < 2;
  chooseFolder.disabled = busy;
  gsOption.disabled = !gsAvailable || busy;
  autoTargets.disabled = busy;
  markerSize.disabled = busy;
  carWidth.disabled = busy;
  carLength.disabled = busy;
  carShape.disabled = busy;
  tableSupportMode.disabled = busy;
  cupAction.disabled = busy;
  updateActivation();
}

function updateActivation() {
  const result = latestResult;
  const semantic = result?.semantic_scene;
  activateScene.hidden = !result;
  const valid = semantic?.calibration?.state === "ready" && semantic.targets?.some(hasCandidate);
  const busy = !gatewayStatus || ["running", "stopping"].includes(gatewayStatus.state);
  activateScene.disabled = !valid || busy || activating;
  if (!result || activating) return;
  const active = scene?.scene_id && scene.scene_id === (gatewayStatus?.scene_id ?? gatewayStatus?.navigation?.scene_id)
    && (activatedResult?.id === result.id && activatedResult.sceneId === scene.scene_id
      || scene.scene_id === result.id || scene.reconstruction_id === result.id);
  activateScene.textContent = active ? "当前导航场景" : "设为导航场景";
  if (active) activateScene.disabled = true;
  if (activationStatus.dataset.feedback === result.id) return;
  activationStatus.hidden = false;
  activationStatus.textContent = !semantic ? "此结果仅供查看；未生成自动场景目标。"
    : semantic.calibration?.state !== "ready" ? (semantic.calibration?.reason || "标定未完成，可查看目标；请核对标定码后重新拍摄。")
    : !valid ? "未生成可用路线候选，请补拍目标和沿途地面。"
    : busy ? "等待小车空闲后可设为导航场景。"
    : "仅切换导航场景，不会让小车运动。路线候选仍需现场核对障碍与空间。";
}

activateScene.addEventListener("click", async () => {
  if (activateScene.disabled || !latestResult) return;
  const result = latestResult;
  activating = true;
  activationStatus.hidden = false;
  activationStatus.textContent = "正在切换导航场景…";
  updateActivation();
  try {
    const payload = await (await request("/reconstruction/" + encodeURIComponent(result.id) + "/activate", {
      method: "POST", headers: { "X-Car-Scene": result.id },
    }, 15000)).json();
    activatedResult = { id: result.id, sceneId: payload.scene.scene_id };
    renderStatus(payload.status);
    await loadScene();
    activationStatus.textContent = "已设为导航场景。选择目标预览路线，核对后再手动出发。";
  } catch (error) {
    activationStatus.textContent = error.message;
  } finally {
    activating = false;
    activationStatus.dataset.feedback = result.id;
    updateActivation();
  }
});

function displayReconstructionStatus(message, error = false) {
  reconstructionStatus.hidden = !message;
  reconstructionStatus.classList.toggle("error", error);
  reconstructionStatus.textContent = message;
}

function renderJob(job) {
  const prior = currentJob;
  currentJob = job;
  if (job.gs_available !== undefined) {
    if (job.gs_available && !gsAvailable) gsOption.checked = true;
    gsAvailable = job.gs_available;
    get("gs-option-note").hidden = gsAvailable;
  }
  if (job.state === "completed") {
    const device = job.sift_backend === "cpu" ? "CPU" : "GPU";
    const summary = "重建完成 · " + device + " SIFT · " + job.registered + " / " + job.photos + " 张照片已注册";
    const semanticGroups = job.semantic_scene?.targets && partitionTargets(job.semantic_scene.targets);
    const markerViews = job.semantic_scene?.diagnostics?.marker_views;
    const warnings = [job.gs_error, job.semantics_error].filter(Boolean);
    displayReconstructionStatus(summary + (job.gs_url ? " · GS 已生成" : "")
      + (semanticGroups ? " · " + semanticGroups.located.length + " 个已定位目标"
        + (semanticGroups.unconfirmed.length ? " · " + semanticGroups.unconfirmed.length + " 个未核实候选" : "") : "")
      + (markerViews != null ? " · 定位码 " + markerViews + "/" + job.registered + " 个视角" : "")
      + (warnings.length ? " · " + warnings.join(" · ") : ""), warnings.length > 0);
    if (latestResult?.id !== job.id) {
      latestResult = job;
      get("download-reconstruction").href = job.cloud_url;
      const downloadGs = get("download-gs");
      downloadGs.hidden = !job.gs_url;
      if (job.gs_url) downloadGs.href = job.gs_url;
      reconstructionResult.hidden = false;
      if (gatewayStatus?.reconstruction_id === job.id) {
        activatedResult={id:job.id,sceneId:gatewayStatus.scene_id};
        loadScene();
      } else loadScene(job);
    }
  } else if (job.state === "failed") {
    displayReconstructionStatus(job.error, true);
  } else if (job.state !== "idle" && !submitting) {
    const device = job.stage !== "gaussians" && job.sift_backend
      ? (job.sift_backend === "cpu" ? " · CPU SIFT" : " · GPU SIFT") : "";
    displayReconstructionStatus((stages[job.stage || job.state] || "正在处理场景") + device + "…");
  } else if (job.state === "idle" && prior && prior.state !== "idle") {
    displayReconstructionStatus("");
  }
  updateReconstructionControls();
}

async function pollReconstruction() {
  try {
    const job = await (await request("/reconstruction")).json();
    if (!submitting) renderJob(job);
  } catch {
    if (currentJob?.state === "running" || currentJob?.state === "uploading") {
      displayReconstructionStatus("暂时无法读取进度，正在重试。", true);
    }
  } finally {
    setTimeout(pollReconstruction, 900);
  }
}

chooseFolder.addEventListener("click", () => folderInput.click());
folderInput.addEventListener("change", () => {
  photos = Array.from(folderInput.files).filter(file => /\.(jpe?g|png)$/i.test(file.name));
  folderName = photos[0]?.webkitRelativePath.split("/")[0] || "本地照片";
  const bytes = photos.reduce((total, file) => total + file.size, 0);
  const selection = get("photo-selection");
  const inappropriate = photos.some(file => file.size > 20 * 1024 * 1024);
  if (photos.length < 2 || photos.length > 40 || bytes > 160 * 1024 * 1024 || inappropriate) {
    selection.textContent = "请选择 2–40 张 JPG 或 PNG。每张最多 20 MB，合计最多 160 MB。";
    photos = [];
  } else {
    selection.textContent = folderName + " · " + photos.length + " 张照片";
  }
  updateReconstructionControls();
});

reconstruct.addEventListener("click", async () => {
  const trainGs = gsOption.checked && gsAvailable;
  if (!markerSize.checkValidity() || !carWidth.checkValidity() || !carLength.checkValidity()) {
    markerSize.reportValidity();
    carWidth.reportValidity();
    carLength.reportValidity();
    return;
  }
  submitting = true;
  updateReconstructionControls();
  displayReconstructionStatus("正在发送照片…");
  const manifest = new TextEncoder().encode(JSON.stringify({
    name: folderName,
    train_gs: trainGs,
    auto_targets: autoTargets.checked,
    marker_size_cm: Number(markerSize.value),
    car_width_cm: Number(carWidth.value),
    car_length_cm: Number(carLength.value),
    car_shape: carShape.value,
    table_support_mode: tableSupportMode.value,
    cup_action: cupAction.value,
    photos: photos.map(file => ({ name: file.webkitRelativePath || file.name, size: file.size })),
  }));
  try {
    const response = await request("/reconstruction", {
      method: "POST",
      headers: { "Content-Type": "application/octet-stream", "X-Photo-Manifest-Bytes": String(manifest.byteLength) },
      body: new Blob([manifest, ...photos]),
    }, 120000);
    submitting = false;
    renderJob(await response.json());
  } catch (error) {
    displayReconstructionStatus(error.message, true);
  } finally {
    submitting = false;
    updateReconstructionControls();
  }
});

get("view-reconstruction").addEventListener("click", () => {
  if (latestResult) loadScene(latestResult);
});
get("view-navigation").addEventListener("click", () => loadScene());

let setupInitialized=false;
let setupBusy=false;
let setupPulsePending=null;
function renderSetup(status) {
  const calibration=status.calibration || {};
  if (!setupInitialized) {
    get("setup-level").value=calibration.wheel_level || 20;
    const measured=calibration.measurements || {};
    get("setup-distance").value=measured.forward ?? "";
    get("setup-left-angle").value=measured.left ?? "";
    get("setup-right-angle").value=measured.right ?? "";
    get("setup-calibration").open=!calibration.forward_cm_per_sec;
    setupInitialized=true;
  }
  get("setup-connection").textContent=(connectionLabels[status.car_connection] || "正在检测小车")+" · 192.168.4.1";
  const rate=(value,unit)=>value ? number.format(value)+unit : "未标定";
  get("setup-rates").textContent="导航档位 "+(calibration.wheel_level || 20)+" · 前进 "+rate(calibration.forward_cm_per_sec," cm/s")
    +" · 左转 "+rate(calibration.left_deg_per_sec," °/s")+" · 右转 "+rate(calibration.right_deg_per_sec," °/s");
  const busy=setupBusy || ["running","stopping"].includes(status.state);
  const connected=["online","usb"].includes(status.car_connection);
  for (const action of ["forward","backward","left","right"]) get("setup-"+action).disabled=busy || !connected || status.mode!=="live";
  for (const id of ["setup-check","setup-save","setup-level"]) get(id).disabled=busy;
  get("setup-reset").disabled=busy || !scene?.web_navigation_configured;
  if (setupPulsePending && !["running","stopping"].includes(status.state)) {
    get("setup-feedback").textContent=status.state==="error" ? (status.error || "短动执行失败")
      : "短动结束。量出实际距离/角度后填入并保存；导航前将车摆回拍摄起点。";
    setupPulsePending=null;
  }
}
async function setupPost(path,body) {
  setupBusy=true;if(gatewayStatus)renderSetup(gatewayStatus);
  try {
    const response=await request(path,{method:"POST",headers:{"X-Car-Setup":"1","Content-Type":"application/json"},
      ...(body ? {body:JSON.stringify(body)} : {})});
    const payload=await response.json();
    if(payload.status)renderStatus(payload.status);
    return payload;
  } finally { setupBusy=false;if(gatewayStatus)renderSetup(gatewayStatus); }
}
get("setup-check").addEventListener("click",async()=>{
  const feedback=get("setup-feedback");feedback.textContent="正在检查小车连接…";
  try {
    const payload=await setupPost("/setup/check");
    feedback.textContent=payload.online ? "小车已连通。若尚未保存速度，先测量一次前进 1 秒的距离。"
      : "暂未连通。请保持电脑连接 BearPi-Car 热点，暂停影响局域网的 TUN 模式后重试。";
  } catch(error){feedback.textContent=error.message;}
});
for(const action of ["forward","backward","left","right"]) get("setup-"+action).addEventListener("click",async()=>{
  if(!get("setup-level").reportValidity())return;
  try {
    const payload=await setupPost("/setup/pulse",{action,wheel_level:Number(get("setup-level").value)});
    setupPulsePending=action;get("setup-feedback").textContent="已提交实车短动 "+payload.seconds+" 秒。结束后量出位移。";
    if(payload.status)renderSetup(payload.status);
  } catch(error){get("setup-feedback").textContent=error.message;}
});
get("setup-save").addEventListener("click",async()=>{
  if(!["setup-level","setup-distance","setup-left-angle","setup-right-angle"].every(id=>get(id).reportValidity()))return;
  const amount=id=>get(id).value.trim() ? Number(get(id).value) : null;
  try {
    const payload=await setupPost("/setup/calibration",{wheel_level:Number(get("setup-level").value),
      forward:amount("setup-distance"),left:amount("setup-left-angle"),right:amount("setup-right-angle")});
    setupInitialized=false;renderStatus(payload.status);
    get("setup-feedback").textContent="速度已保存到本机，重启仍保留。把车摆回拍摄起点后点击重置定位，再选择杯子出发。";
  } catch(error){get("setup-feedback").textContent=error.message;}
});
get("setup-reset").addEventListener("click",()=>get("navigation-reset").click());

loadScene();
pollStatus();
pollReconstruction();
