"use strict";
const $ = (id) => document.getElementById(id);
let token = sessionStorage.getItem("stereo-ui-token") || "";
let snapshot = null;
let polling = false;
let lastPair = "";
let lastDepth = "";
const urls = {};
const labels = {
  WAITING: "수신 대기",
  PREVIEW: "영상 모니터",
  INITIALIZING: "초기화 중",
  VISUAL_INITIALIZING: "IMU 초기화 중",
  TRACKING: "추적 중",
  LOST: "추적 상실",
  PAUSED: "중지됨",
  STALE: "데이터 지연",
  ERROR: "오류",
  DEMO: "시뮬레이션",
};
const checks = {
  stereo: "스테레오 카메라",
  imu_extrinsics: "카메라–IMU 장착 변환",
  timing: "센서 시간 보정",
  imu_noise: "IMU 잡음 보정",
  native_bridge: "ORB-SLAM3 실행 파일",
  vocabulary: "ORB vocabulary",
};
async function api(path, options = {}) {
  const response = await fetch(path, {
    ...options,
    headers: { "X-Slam-Token": token, ...options.headers },
    cache: "no-store",
  });
  if (response.status === 401) {
    if (!$("auth").open) $("auth").showModal();
    throw new Error("UI token을 확인해 주세요.");
  }
  if (!response.ok) {
    let message = `HTTP ${response.status}`;
    try {
      message = (await response.json()).error || message;
    } catch (_) {}
    throw new Error(message);
  }
  return response;
}
function number(value, digits = 2) {
  return Number.isFinite(value) ? value.toFixed(digits) : "—";
}
function vector(value, digits = 3) {
  return Array.isArray(value)
    ? value.map((v) => number(v, digits)).join("   ")
    : "—";
}
function metric(id, value, unit) {
  $(id).replaceChildren(document.createTextNode(number(value, 1)));
  const em = document.createElement("em");
  em.textContent = unit;
  $(id).append(em);
}
function imageState(role, stale, available) {
  const box = $(role + "-image").parentElement;
  box.classList.toggle("live", available && !stale);
  box.classList.toggle("stale", available && stale);
  box.querySelector(".image-status").textContent = stale
    ? "STALE · 마지막 수신 화면"
    : available
      ? ""
      : "프레임 대기";
}
function renderState(state) {
  snapshot = state;
  const result = state.result || {};
  const demo = state.mode === "simulation";
  const fresh = state.receive_age_ms !== null && state.receive_age_ms < 1000;
  $("mode").textContent = demo ? "SIMULATION" : "STEREO + IMU";
  $("tracking").textContent = labels[state.state] || state.state;
  $("tracking-detail").textContent = demo
    ? "합성 궤적 · 합성 센서"
    : result.imu_initialized
      ? "시각·관성 추정 활성"
      : "영상과 IMU 초기화 상태";
  $("point-count").textContent = (result.points || []).length.toLocaleString();
  $("keyframe-count").textContent = (result.keyframes || []).length;
  metric("skew", state.stereo_skew_ms, "ms");
  metric("imu-rate", state.imu_rate_hz, "Hz");
  metric("processing", result.processing_ms, "ms");
  $("clock-label").textContent =
    state.timestamp_kind === "host_read_midpoint"
      ? "USB 호스트 시각 · 노출 동기화 확인 필요"
      : state.timestamp_kind || "취득 시각 대기";
  $("queue-label").textContent =
    `처리 ${state.stats.processed} · 프레임 생략 ${state.stats.skipped}`;
  $("position").textContent = vector(result.position) + " m";
  $("quaternion").textContent = vector(result.quaternion_xyzw, 2);
  $("accel").textContent = vector(state.imu?.accel);
  $("gyro").textContent = vector(state.imu?.gyro);
  $("imu-init").textContent = demo
    ? "합성 상태"
    : result.imu_initialized
      ? "완료"
      : "대기";
  $("source-age").textContent = number(state.receive_age_ms, 0) + " ms";
  $("pose-age").textContent = number(state.pose_age_ms, 0) + " ms";
  $("map-id").textContent = `MAP ${result.map_id ?? "—"}`;
  $("map-updates").textContent = state.stats.map_updates;
  $("session").textContent =
    `SOURCE ${(state.source_session || "—").slice(0, 12)} · FRAME ${state.seq}`;
  $("last-poll").textContent = new Date().toLocaleTimeString();
  $("link-dot").classList.toggle("live", fresh);
  $("link-label").textContent = fresh ? "센서 수신 중" : "센서 수신 대기";
  const ready = Object.values(state.calibration).every(Boolean);
  $("ready-badge").textContent = demo
    ? "DEMO"
    : ready
      ? "보정 준비 완료"
      : "확인 필요";
  $("checks").replaceChildren();
  for (const [key, label] of Object.entries(checks)) {
    const row = document.createElement("div");
    row.className = "check";
    const name = document.createElement("span");
    name.textContent = label;
    const status = document.createElement("span");
    status.textContent = state.calibration[key] ? "✓ 확인됨" : "○ 대기";
    status.className = state.calibration[key] ? "ok" : "";
    row.append(name, status);
    $("checks").append(row);
  }
  $("start").disabled = state.tracking_requested || (!demo && !ready);
  $("pause").disabled = !state.tracking_requested;
  $("reset").disabled = !demo && !ready;
  $("record").disabled = !fresh && !state.recording;
  $("record").textContent = state.recording ? "■ 녹화 중지" : "● 녹화 시작";
  $("record-badge").textContent = state.recording ? "● REC" : "IDLE";
  $("record-badge").classList.toggle("active", state.recording);
  $("record-path").textContent =
    state.recording_path || state.run_directory || "저장 폴더 대기";
  $("export-path").disabled = !(result.keyframes || []).length;
  $("export-map").disabled = !(result.points || []).length;
  const notice = $("notice");
  notice.className = "notice" + (state.error ? " error" : demo ? " demo" : "");
  notice.textContent =
    state.error ||
    (demo
      ? "SIMULATION · 합성 스테레오 영상과 합성 지도입니다. 실제 추적은 보정된 센서와 ORB-SLAM3를 연결해 시작해 주세요."
      : !fresh
        ? "Pi 센서 송신기를 연결해 주세요. 좌우 영상과 IMU를 같은 취득 시계로 전송합니다."
        : state.experimental_timestamps
          ? "USB 호스트 수신 시각을 사용하는 실험 입력입니다. 카메라 노출 시각과 카메라–IMU 시간차를 검증해 주세요."
          : ready
            ? "보정 파일이 준비됐습니다. 추적 시작으로 스테레오·관성 SLAM을 실행할 수 있어요."
            : "원본 영상을 수신 중입니다. 녹화한 데이터로 센서 보정을 완료해 주세요.");
  for (const role of ["left", "right"]) imageState(role, !fresh, !!urls[role]);
  imageState(
    "depth",
    state.pose_age_ms === null || state.pose_age_ms > 1000,
    !!urls.depth,
  );
  drawMap();
}
async function frame(role) {
  const response = await api(`/frames/${role}.jpg`);
  return {
    role,
    seq: response.headers.get("X-Slam-Frame-Seq"),
    session: response.headers.get("X-Slam-Source"),
    blob: await response.blob(),
  };
}
function showFrame(item) {
  const url = URL.createObjectURL(item.blob);
  const previous = urls[item.role];
  urls[item.role] = url;
  const image = $(item.role + "-image");
  image.src = url;
  image.classList.add("loaded");
  if (previous) URL.revokeObjectURL(previous);
  $(item.role + "-seq").textContent = `FRAME ${item.seq}`;
}
async function previews(state) {
  const pair = `${state.source_session}/${state.seq}`;
  if (state.seq && pair !== lastPair) {
    const [left, right] = await Promise.all([frame("left"), frame("right")]);
    if (left.seq === right.seq && left.session === right.session) {
      showFrame(left);
      showFrame(right);
      lastPair = `${left.session}/${left.seq}`;
    }
  }
  const depth = `${state.source_session}/${state.depth_seq}`;
  if (state.depth_seq && depth !== lastDepth) {
    const item = await frame("depth");
    showFrame(item);
    lastDepth = `${item.session}/${item.seq}`;
  }
}
async function poll() {
  if (polling) return;
  polling = true;
  try {
    const state = await (await api("/api/state")).json();
    if ($("auth").open) $("auth").close();
    renderState(state);
    await previews(state);
  } catch (error) {
    $("link-label").textContent = error.message;
    $("link-dot").classList.remove("live");
    for (const role of ["left", "right", "depth"])
      imageState(role, true, !!urls[role]);
    if ($("auth").open) $("auth-error").textContent = error.message;
  } finally {
    polling = false;
  }
}
async function control(action) {
  try {
    renderState(
      await (
        await api("/api/control", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ action }),
        })
      ).json(),
    );
  } catch (error) {
    $("notice").textContent = error.message;
    $("notice").className = "notice error";
  }
}
$("auth-form").addEventListener("submit", (event) => {
  event.preventDefault();
  token = $("token").value.trim();
  sessionStorage.setItem("stereo-ui-token", token);
  poll();
});
$("start").onclick = () => control("start");
$("pause").onclick = () => control("pause");
$("reset").onclick = () => control("reset");
$("record").onclick = () =>
  control(snapshot?.recording ? "record_stop" : "record_start");
for (const [id, name] of [
  ["export-path", "trajectory.csv"],
  ["export-map", "map.ply"],
])
  $(id).onclick = async () => {
    try {
      const response = await api(`/export/${name}`);
      const url = URL.createObjectURL(await response.blob());
      const a = document.createElement("a");
      a.href = url;
      a.download = name;
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    } catch (error) {
      $("notice").textContent = error.message;
    }
  };

// Dependency-free orbit view. Repaint only on data updates or user interaction.
const canvas = $("map");
const ctx = canvas.getContext("2d");
let yaw = 0.65,
  pitch = 0.7,
  distance = 13,
  drag = null;
function drawMap() {
  const rect = canvas.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const width = Math.round(rect.width * dpr),
    height = Math.round(rect.height * dpr);
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, rect.width, rect.height);
  const data = snapshot?.result || {};
  const center =
    $("follow").checked && data.position ? data.position : [0, 3, 0];
  function project(point) {
    const [x, y, z] = point.map((v, i) => v - center[i]);
    const u = Math.cos(yaw) * x - Math.sin(yaw) * y;
    const along = Math.sin(yaw) * x + Math.cos(yaw) * y;
    const vertical = Math.cos(pitch) * z - Math.sin(pitch) * along;
    const depth = distance + Math.cos(pitch) * along + Math.sin(pitch) * z;
    if (depth < 0.2) return null;
    const scale = (rect.height * 0.9) / depth;
    return [
      rect.width / 2 + u * scale,
      rect.height / 2 - vertical * scale,
      depth,
    ];
  }
  function line(a, b, color, lineWidth = 1) {
    a = project(a);
    b = project(b);
    if (!a || !b) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = lineWidth;
    ctx.beginPath();
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(b[0], b[1]);
    ctx.stroke();
  }
  for (let n = -8; n <= 10; n++) {
    line([n, -8, 0], [n, 12, 0], "#29445280");
    line([-8, n, 0], [10, n, 0], "#29445280");
  }
  for (const [end, color, label] of [
    [[1, 0, 0], "#ec8e84", "X"],
    [[0, 1, 0], "#74d9b6", "Y"],
    [[0, 0, 1], "#82b4ff", "Z"],
  ]) {
    line([0, 0, 0], end, color, 2);
    const p = project(end);
    if (p) {
      ctx.fillStyle = color;
      ctx.font = "11px monospace";
      ctx.fillText(label, p[0] + 5, p[1] - 4);
    }
  }
  const stale =
    !snapshot ||
    snapshot.pose_age_ms === null ||
    snapshot.pose_age_ms > 1000 ||
    !snapshot.tracking_requested;
  ctx.globalAlpha = stale ? 0.3 : 1;
  const points = (data.points || [])
    .map(project)
    .filter(Boolean)
    .sort((a, b) => b[2] - a[2]);
  for (const p of points) {
    ctx.fillStyle = "#54e0bc";
    ctx.fillRect(p[0], p[1], 2, 2);
  }
  const keyframes = data.keyframes || [];
  for (let i = 1; i < keyframes.length; i++)
    line(keyframes[i - 1].p, keyframes[i].p, "#6cafff", 2);
  if (data.position) {
    const p = project(data.position);
    if (p) {
      ctx.fillStyle = "#f5c677";
      ctx.beginPath();
      ctx.arc(p[0], p[1], 5, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  ctx.globalAlpha = 1;
  if (stale) {
    ctx.fillStyle = "#91a5b8";
    ctx.font = "12px Segoe UI";
    ctx.fillText(
      snapshot?.mode === "simulation" ? "SIMULATION" : "추적 데이터 대기",
      18,
      rect.height - 43,
    );
  }
}
canvas.addEventListener("pointerdown", (e) => {
  drag = [e.clientX, e.clientY];
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener("pointermove", (e) => {
  if (!drag) return;
  yaw += (e.clientX - drag[0]) * 0.007;
  pitch = Math.max(0.08, Math.min(1.5, pitch + (e.clientY - drag[1]) * 0.006));
  drag = [e.clientX, e.clientY];
  drawMap();
});
canvas.addEventListener("pointerup", () => {
  drag = null;
});
canvas.addEventListener("pointercancel", () => {
  drag = null;
});
canvas.addEventListener(
  "wheel",
  (e) => {
    e.preventDefault();
    distance = Math.max(1, Math.min(70, distance * Math.exp(e.deltaY * 0.001)));
    drawMap();
  },
  { passive: false },
);
$("home-view").onclick = () => {
  yaw = 0.65;
  pitch = 0.7;
  distance = 13;
  drawMap();
};
$("follow").onchange = drawMap;
new ResizeObserver(drawMap).observe(canvas.parentElement);
window.addEventListener("pagehide", () =>
  Object.values(urls).forEach((url) => URL.revokeObjectURL(url)),
);
poll();
setInterval(poll, 350);
