import "./style.css";
import { WorldScene } from "./scene/WorldScene";
import type { AgentMeta, CameraConfig, TrackPayload, VehicleStateFrame } from "./types";
import { DualViewportRenderer } from "./viewports/DualViewportRenderer";

const connStatus = document.getElementById("connStatus")!;
const valBadge = document.getElementById("valBadge")!;
const agentSelect = document.getElementById("agentSelect") as HTMLSelectElement;
const baySelect = document.getElementById("baySelect") as HTMLSelectElement;
const spawnSelect = document.getElementById("spawnSelect") as HTMLSelectElement;
const playBtn = document.getElementById("playBtn") as HTMLButtonElement;
const resetBtn = document.getElementById("resetBtn") as HTMLButtonElement;
const viewModeBtn = document.getElementById("viewModeBtn") as HTMLButtonElement;
const camResetBtn = document.getElementById("camResetBtn") as HTMLButtonElement;

const fogToggle = document.getElementById("fogToggle") as HTMLInputElement;
const routeToggle = document.getElementById("routeToggle") as HTMLInputElement;
const zoneToggle = document.getElementById("zoneToggle") as HTMLInputElement;
const centerToggle = document.getElementById("centerToggle") as HTMLInputElement;
const gridToggle = document.getElementById("gridToggle") as HTMLInputElement;
const manualHint = document.getElementById("manualHint")!;

const dwellHud = document.getElementById("dwellHud")!;
const dwellValue = document.getElementById("dwellValue")!;
const dwellBar = document.getElementById("dwellBar")!;

const sCamH = document.getElementById("sCamH") as HTMLInputElement;
const sFov = document.getElementById("sFov") as HTMLInputElement;
const sPitch = document.getElementById("sPitch") as HTMLInputElement;

let ws: WebSocket | null = null;
let latestFrame: VehicleStateFrame | null = null;
let world: WorldScene | null = null;
let renderer: DualViewportRenderer | null = null;
let isTopView = false;

const pressed = new Set<string>();

function sendCmd(payload: Record<string, unknown>): void {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(payload));
  }
}

function syncKeys(): void {
  if (agentSelect.value !== "manual_keyboard") return;
  let throttle = 0;
  let steer = 0;
  if (pressed.has("KeyW") || pressed.has("ArrowUp")) throttle += 1;
  if (pressed.has("KeyS") || pressed.has("ArrowDown")) throttle -= 0.7;
  if (pressed.has("KeyA") || pressed.has("ArrowLeft")) steer += 1;
  if (pressed.has("KeyD") || pressed.has("ArrowRight")) steer -= 1;
  sendCmd({ cmd: "manual_input", throttle, steer });
}

function syncCameraSliders(): void {
  const cfg: CameraConfig = {
    camHeightM: Number(sCamH.value),
    fovDeg: Number(sFov.value),
    pitchDeg: Number(sPitch.value),
  };
  document.getElementById("vCamH")!.textContent = cfg.camHeightM.toFixed(3);
  document.getElementById("vFov")!.textContent = String(cfg.fovDeg);
  document.getElementById("vPitch")!.textContent = String(cfg.pitchDeg);
  document.getElementById("camReadout")!.textContent =
    `h=${cfg.camHeightM.toFixed(3)}m · FOV=${cfg.fovDeg}° · pitch=${cfg.pitchDeg}°`;
  renderer?.setCameraConfig(cfg);
}

function updateHud(frame: VehicleStateFrame): void {
  document.getElementById("zoneBadge")!.textContent = frame.current_zone;
  document.getElementById("kStage")!.textContent = `${frame.demo_stage} (${frame.demo_progress_pct.toFixed(0)}%)`;
  document.getElementById("kPos")!.textContent = `${frame.x_m.toFixed(2)}, ${frame.y_m.toFixed(2)} m`;
  document.getElementById("kVel")!.textContent =
    `${((frame.yaw_rad * 180) / Math.PI).toFixed(0)}° · ${frame.v_mps.toFixed(2)} m/s · ${frame.steer_deg.toFixed(0)}°`;
  document.getElementById("kFog")!.textContent = frame.fog_alpha.toFixed(2);

  const kDwell = document.getElementById("kDwell")!;
  if (frame.dwell_status === "counting") {
    kDwell.textContent = `倒计时 ${frame.dwell_remaining_s.toFixed(1)} s`;
    dwellHud.style.display = "block";
    dwellValue.textContent = `${frame.dwell_remaining_s.toFixed(1)} s`;
    dwellValue.classList.remove("done");
    dwellBar.classList.remove("done");
  } else if (frame.dwell_status === "completed") {
    kDwell.textContent = "停靠完成";
    dwellHud.style.display = "block";
    dwellValue.textContent = "停靠完成";
    dwellValue.classList.add("done");
    dwellBar.classList.add("done");
  } else {
    kDwell.textContent = "未入位";
    dwellHud.style.display = "none";
  }

  const kb = document.getElementById("kBounds")!;
  kb.textContent = frame.in_bounds ? "在界内" : "越界!";
  kb.style.color = frame.in_bounds ? "#6ee7b7" : "#f87171";

  playBtn.textContent = frame.running ? "暂停" : frame.dwell_status === "completed" ? "再演一遍" : "开始演示";
  manualHint.style.display = frame.agent_id === "manual_keyboard" ? "inline" : "none";
  baySelect.disabled = frame.agent_id !== "demo_autopilot";
}

function connectWs(): void {
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${window.location.host}/ws/sim`);
  ws.onopen = () => {
    connStatus.textContent = "已连接后端";
    connStatus.classList.remove("offline");
  };
  ws.onclose = () => {
    connStatus.textContent = "断开 · 重连中...";
    connStatus.classList.add("offline");
    setTimeout(connectWs, 1200);
  };
  ws.onmessage = (evt) => {
    latestFrame = JSON.parse(evt.data) as VehicleStateFrame;
    world?.updateFromFrame(latestFrame);
    updateHud(latestFrame);
  };
}

async function refreshDemoRoute(): Promise<void> {
  const res = await fetch("/api/track");
  const payload = (await res.json()) as TrackPayload;
  if (payload.demo_route) {
    world?.setDemoRoute(payload.demo_route);
  }
}

async function bootstrap(): Promise<void> {
  const [trackRes, agentsRes] = await Promise.all([fetch("/api/track"), fetch("/api/agents")]);
  const payload = (await trackRes.json()) as TrackPayload;
  const agentsPayload = (await agentsRes.json()) as {
    agents: AgentMeta[];
    active_agent_id: string;
    target_bay: string;
  };

  valBadge.textContent = payload.validation.valid
    ? `几何校验通过 · 路宽 ${payload.validation.min_road_width_m}m · ${payload.validation.bay_count} 车位`
    : `校验失败: ${payload.validation.errors.join("; ")}`;

  agentSelect.innerHTML = "";
  for (const ag of agentsPayload.agents) {
    const opt = document.createElement("option");
    opt.value = ag.agent_id;
    opt.textContent = ag.display_name;
    opt.title = ag.description;
    agentSelect.appendChild(opt);
  }
  agentSelect.value = agentsPayload.active_agent_id;
  baySelect.value = agentsPayload.target_bay;

  spawnSelect.innerHTML = "";
  for (const sp of payload.track.spawn_points) {
    const opt = document.createElement("option");
    opt.value = sp.id;
    opt.textContent = sp.label;
    spawnSelect.appendChild(opt);
  }

  const globalCanvas = document.getElementById("globalCanvas") as HTMLCanvasElement;
  const fpvCanvas = document.getElementById("fpvCanvas") as HTMLCanvasElement;
  const fogOverlay = document.getElementById("fogOverlay");
  world = new WorldScene(payload);
  renderer = new DualViewportRenderer(
    world,
    globalCanvas,
    fpvCanvas,
    fogOverlay,
    payload.track.arena.inner_width_m,
    payload.track.arena.inner_height_m
  );

  const syncOverlays = () =>
    world?.setOverlays({
      showZoneHints: zoneToggle.checked,
      showCenterlines: centerToggle.checked,
      showGrid: gridToggle.checked,
      showDemoRoute: routeToggle.checked,
    });
  zoneToggle.addEventListener("change", syncOverlays);
  centerToggle.addEventListener("change", syncOverlays);
  gridToggle.addEventListener("change", syncOverlays);
  routeToggle.addEventListener("change", syncOverlays);
  syncOverlays();

  sCamH.addEventListener("input", syncCameraSliders);
  sFov.addEventListener("input", syncCameraSliders);
  sPitch.addEventListener("input", syncCameraSliders);
  syncCameraSliders();

  window.addEventListener("resize", () => renderer?.resizeGlobal());
  playBtn.addEventListener("click", () => {
    sendCmd({ cmd: latestFrame?.running ? "pause" : "play" });
  });
  resetBtn.addEventListener("click", () => {
    sendCmd({ cmd: "reset" });
  });
  agentSelect.addEventListener("change", () => {
    sendCmd({ cmd: "select_agent", agent_id: agentSelect.value });
  });
  baySelect.addEventListener("change", async () => {
    sendCmd({ cmd: "set_target_bay", target_bay: baySelect.value });
    setTimeout(() => void refreshDemoRoute(), 120);
  });
  fogToggle.addEventListener("change", () => {
    sendCmd({ cmd: "set_fog_enabled", fog_enabled: fogToggle.checked });
  });
  spawnSelect.addEventListener("change", () => {
    if (agentSelect.value !== "manual_keyboard") {
      agentSelect.value = "manual_keyboard";
      sendCmd({ cmd: "select_agent", agent_id: "manual_keyboard" });
    }
    setTimeout(() => sendCmd({ cmd: "teleport", spawn_id: spawnSelect.value }), 60);
  });
  viewModeBtn.addEventListener("click", () => {
    isTopView = !isTopView;
    renderer?.setTopViewMode(isTopView);
    viewModeBtn.textContent = isTopView ? "切回 3D 自由视角" : "切换正交俯视";
  });
  camResetBtn.addEventListener("click", () => renderer?.resetGlobalCamera());

  window.addEventListener("keydown", (e) => {
    if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"].includes(e.code)) {
      e.preventDefault();
    }
    pressed.add(e.code);
    syncKeys();
  });
  window.addEventListener("keyup", (e) => {
    pressed.delete(e.code);
    syncKeys();
  });

  connectWs();

  const animate = () => {
    renderer?.render(latestFrame);
    requestAnimationFrame(animate);
  };
  requestAnimationFrame(animate);
}

bootstrap().catch((err) => {
  connStatus.textContent = `初始化失败: ${String(err)}`;
  connStatus.classList.add("offline");
});
