import "./style.css";
import { WorldScene } from "./scene/WorldScene";
import type { AgentMeta, TrackPayload, VehicleStateFrame } from "./types";
import { DualViewportRenderer } from "./viewports/DualViewportRenderer";

const connStatus = document.getElementById("connStatus")!;
const agentSelect = document.getElementById("agentSelect") as HTMLSelectElement;
const baySelect = document.getElementById("baySelect") as HTMLSelectElement;
const playBtn = document.getElementById("playBtn") as HTMLButtonElement;
const resetBtn = document.getElementById("resetBtn") as HTMLButtonElement;
const viewModeBtn = document.getElementById("viewModeBtn") as HTMLButtonElement;
const fogToggle = document.getElementById("fogToggle") as HTMLInputElement;
const manualHint = document.getElementById("manualHint")!;

const dwellHud = document.getElementById("dwellHud")!;
const dwellValue = document.getElementById("dwellValue")!;
const dwellBar = document.getElementById("dwellBar")!;

let ws: WebSocket | null = null;
let fpvWs: WebSocket | null = null;
let fpvPushTimer: number | null = null;
let fpvOffscreen: HTMLCanvasElement | null = null;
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

function stopFpvUpload(): void {
  if (fpvPushTimer !== null) {
    window.clearInterval(fpvPushTimer);
    fpvPushTimer = null;
  }
  if (fpvWs) {
    fpvWs.close();
    fpvWs = null;
  }
}

function startFpvUpload(): void {
  if (fpvWs && (fpvWs.readyState === WebSocket.OPEN || fpvWs.readyState === WebSocket.CONNECTING)) {
    return;
  }
  const fpvCanvas = document.getElementById("fpvCanvas") as HTMLCanvasElement | null;
  const fogOverlay = document.getElementById("fogOverlay");
  if (!fpvCanvas) return;
  if (!fpvOffscreen) {
    fpvOffscreen = document.createElement("canvas");
    fpvOffscreen.width = fpvCanvas.width || 720;
    fpvOffscreen.height = fpvCanvas.height || 540;
  }
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  fpvWs = new WebSocket(`${proto}://${window.location.host}/ws/fpv_in`);
  fpvWs.binaryType = "arraybuffer";
  let encoding = false;
  fpvPushTimer = window.setInterval(() => {
    if (!fpvWs || fpvWs.readyState !== WebSocket.OPEN || encoding || !fpvOffscreen) return;
    const ctx = fpvOffscreen.getContext("2d");
    if (!ctx) return;
    ctx.drawImage(fpvCanvas, 0, 0, fpvOffscreen.width, fpvOffscreen.height);
    if (fogOverlay) {
      const op = parseFloat(window.getComputedStyle(fogOverlay).opacity || "0");
      if (op > 0.005) {
        ctx.fillStyle = `rgba(241, 246, 250, ${op})`;
        ctx.fillRect(0, 0, fpvOffscreen.width, fpvOffscreen.height);
      }
    }
    encoding = true;
    fpvOffscreen.toBlob(
      (blob) => {
        encoding = false;
        if (!blob || !fpvWs || fpvWs.readyState !== WebSocket.OPEN) return;
        void blob.arrayBuffer().then((buf) => {
          if (fpvWs && fpvWs.readyState === WebSocket.OPEN) {
            fpvWs.send(buf);
          }
        });
      },
      "image/jpeg",
      0.72
    );
  }, 50); // ~20 Hz FPV JPEG push
}

function updateHud(frame: VehicleStateFrame): void {
  document.getElementById("kStage")!.textContent = frame.demo_stage;
  document.getElementById("kProg")!.textContent = `${frame.demo_progress_pct.toFixed(0)}%`;
  document.getElementById("kPos")!.textContent = `(${frame.x_m.toFixed(2)}, ${frame.y_m.toFixed(2)}) m`;
  document.getElementById("kSpeed")!.textContent = `${frame.v_mps.toFixed(2)} m/s`;
  const tofStr = frame.tof_min_range_m < 1.15 ? `${frame.tof_min_range_m.toFixed(2)}m` : "--";
  document.getElementById("kFog")!.textContent = `雾 ${frame.fog_alpha.toFixed(2)} · ToF ${tofStr}`;
  const kp = document.getElementById("kPhys");
  if (kp) {
    const mu = (frame.surface_mu ?? 0.85).toFixed(2);
    const grip = Math.round(frame.friction_usage_pct ?? 0);
    const curAvg = 0.5 * (Math.abs(frame.motor_current_l_a ?? 0) + Math.abs(frame.motor_current_r_a ?? 0));
    kp.textContent = `μ${mu} · 抓地${grip}% · ${curAvg.toFixed(1)}A`;
  }

  const kb = document.getElementById("kBounds")!;
  if (frame.pedestrian_hit) {
    kb.textContent = "撞人!";
    kb.style.color = "#f87171";
  } else if (frame.obstacle_hit) {
    kb.textContent = "撞障!";
    kb.style.color = "#f87171";
  } else if (!frame.in_bounds) {
    kb.textContent = "越界!";
    kb.style.color = "#f87171";
  } else if (frame.demo_stage.includes("礼让行人")) {
    kb.textContent = "礼让行人";
    kb.style.color = "#38bdf8";
  } else if (frame.traction_limited) {
    kb.textContent = "打滑!";
    kb.style.color = "#fbbf24";
  } else if (frame.on_low_mound) {
    kb.textContent = "过矮丘";
    kb.style.color = "#fbbf24";
  } else if (frame.on_bumpy_road) {
    kb.textContent = "颠簸";
    kb.style.color = "#fbbf24";
  } else {
    kb.textContent = "界内";
    kb.style.color = "#6ee7b7";
  }

  if (frame.dwell_status === "counting") {
    dwellHud.style.display = "block";
    dwellValue.textContent = `${frame.dwell_remaining_s.toFixed(1)} s`;
    dwellValue.classList.remove("done");
    dwellBar.classList.remove("done");
  } else if (frame.dwell_status === "completed") {
    dwellHud.style.display = "block";
    dwellValue.textContent = "停靠完成";
    dwellValue.classList.add("done");
    dwellBar.classList.add("done");
  } else {
    dwellHud.style.display = "none";
  }

  if (agentSelect.value !== frame.agent_id) agentSelect.value = frame.agent_id;
  if (baySelect.value !== frame.target_bay) baySelect.value = frame.target_bay;
  fogToggle.checked = frame.fog_enabled;
  playBtn.textContent = frame.running ? "暂停" : frame.dwell_status === "completed" ? "重播" : "开始";
  manualHint.style.display = frame.agent_id === "manual_keyboard" ? "inline-block" : "none";
  baySelect.disabled = frame.agent_id !== "demo_autopilot" && frame.agent_id !== "algo_v1_vision";
  if (
    frame.agent_id === "external_hil" ||
    frame.agent_id === "algo_v1_vision" ||
    frame.agent_id === "algo_v2_vision" ||
    frame.agent_id === "algo_v3_vision"
  ) {
    startFpvUpload();
  } else {
    stopFpvUpload();
  }
}

function connectWs(): void {
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${window.location.host}/ws/sim`);
  ws.onopen = () => {
    connStatus.classList.add("online");
    connStatus.classList.remove("offline");
    connStatus.title = "已连接后端";
  };
  ws.onclose = () => {
    connStatus.classList.remove("online");
    connStatus.classList.add("offline");
    connStatus.title = "连接断开 · 重连中...";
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

  agentSelect.innerHTML = "";
  for (const ag of agentsPayload.agents) {
    const opt = document.createElement("option");
    opt.value = ag.agent_id;
    opt.textContent =
      ag.agent_id === "demo_autopilot"
        ? "自动驾驶"
        : ag.agent_id === "algo_v1_vision"
          ? "视觉算法 v1"
          : ag.agent_id === "algo_v2_vision"
            ? "视觉算法 v2"
            : ag.agent_id === "algo_v3_vision"
              ? "视觉算法 v3"
              : ag.agent_id === "external_hil"
                ? "外部联调"
                : "手动键盘";
    opt.title = ag.description;
    agentSelect.appendChild(opt);
  }
  agentSelect.value = agentsPayload.active_agent_id;
  baySelect.value = agentsPayload.target_bay;

  const globalCanvas = document.getElementById("globalCanvas") as HTMLCanvasElement;
  const fpvCanvas = document.getElementById("fpvCanvas") as HTMLCanvasElement;
  const fogOverlay = document.getElementById("fogOverlay");
  world = new WorldScene(payload);
  world.setOverlays({
    showZoneHints: false,
    showCenterlines: false,
    showGrid: false,
    showDemoRoute: true,
  });

  renderer = new DualViewportRenderer(
    world,
    globalCanvas,
    fpvCanvas,
    fogOverlay,
    payload.track.arena.inner_width_m,
    payload.track.arena.inner_height_m
  );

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
  baySelect.addEventListener("change", () => {
    sendCmd({ cmd: "set_target_bay", target_bay: baySelect.value });
    setTimeout(() => void refreshDemoRoute(), 120);
  });
  fogToggle.addEventListener("change", () => {
    sendCmd({ cmd: "set_fog_enabled", fog_enabled: fogToggle.checked });
  });
  viewModeBtn.addEventListener("click", () => {
    isTopView = !isTopView;
    renderer?.setTopViewMode(isTopView);
    viewModeBtn.textContent = isTopView ? "3D 视角" : "正交俯视";
  });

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
  connStatus.classList.add("offline");
  connStatus.title = `初始化失败: ${String(err)}`;
  document.getElementById("kStage")!.textContent = `初始化失败: ${String(err)}`;
});
