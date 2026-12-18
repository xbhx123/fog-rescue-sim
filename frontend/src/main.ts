import "./style.css";
import { WorldScene } from "./scene/WorldScene";
import type { AgentMeta, FrameState, ScenePayload } from "./types";
import { DualViewportRenderer } from "./viewports/DualViewportRenderer";

const connStatus = document.getElementById("connStatus")!;
const agentSelect = document.getElementById("agentSelect") as HTMLSelectElement;
const playBtn = document.getElementById("playBtn") as HTMLButtonElement;
const stepBtn = document.getElementById("stepBtn") as HTMLButtonElement;
const resetBtn = document.getElementById("resetBtn") as HTMLButtonElement;
const camResetBtn = document.getElementById("camResetBtn") as HTMLButtonElement;
const layoutBtn = document.getElementById("layoutBtn") as HTMLButtonElement;
const delaySlider = document.getElementById("delaySlider") as HTMLInputElement;
const delayVal = document.getElementById("delayVal")!;
const fogToggle = document.getElementById("fogToggle") as HTMLInputElement;
const degradeToggle = document.getElementById("degradeToggle") as HTMLInputElement;
const phoneShell = document.getElementById("phoneShell")!;
const layoutLabel = document.getElementById("layoutLabel")!;
const manualHint = document.getElementById("manualHint")!;

let ws: WebSocket | null = null;
let latestFrame: FrameState | null = null;
let world: WorldScene | null = null;
let renderer: DualViewportRenderer | null = null;

const pressedKeys = new Set<string>();

function sendCmd(payload: Record<string, unknown>): void {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(payload));
  }
}

function syncManualKeys(): void {
  if (agentSelect.value !== "manual_keyboard") return;
  let throttle = 0;
  let steer = 0;
  if (pressedKeys.has("KeyW") || pressedKeys.has("ArrowUp")) throttle += 1;
  if (pressedKeys.has("KeyS") || pressedKeys.has("ArrowDown")) throttle -= 0.7;
  if (pressedKeys.has("KeyA") || pressedKeys.has("ArrowLeft")) steer += 1;
  if (pressedKeys.has("KeyD") || pressedKeys.has("ArrowRight")) steer -= 1;
  sendCmd({ cmd: "manual_input", throttle, steer });
}

function updateHud(frame: FrameState): void {
  document.getElementById("ctrlStateBadge")!.textContent = frame.ctrl_state;
  document.getElementById("kRefT")!.textContent = `${frame.referee_time_s.toFixed(2)} s`;
  document.getElementById("kDispT")!.textContent = `${frame.display_time_s.toFixed(2)} s`;
  document.getElementById("kVis")!.textContent = frame.display_visual_confidence.toFixed(2);
  document.getElementById("kTof")!.textContent = `${frame.min_front_tof_m.toFixed(2)} m`;
  document.getElementById("kClr")!.textContent = `${frame.min_cylinder_clearance_m.toFixed(3)} m`;
  document.getElementById("kVib")!.textContent = `${frame.imu_vibration_g.toFixed(2)} g`;
  document.getElementById("kScore")!.textContent =
    frame.official_score === null ? "null (未发布)" : String(frame.official_score);

  playBtn.textContent = frame.running ? "暂停" : "播放";
  manualHint.style.display = frame.agent_id === "manual_keyboard" ? "inline" : "none";

  const listEl = document.getElementById("eventsList")!;
  document.getElementById("eventCount")!.textContent = `${frame.events.length} 条事件`;
  listEl.innerHTML = frame.events
    .slice()
    .reverse()
    .map((ev) => {
      const warn = ev.event_type.includes("collision") || ev.event_type.includes("boundary");
      return `<div class="ev-row ${warn ? "warn" : ""}">
        <span>ref=${ev.referee_time_s.toFixed(2)}s</span>
        <span>disp=${ev.display_time_s.toFixed(2)}s</span>
        <span>${ev.event_type}</span>
        <span>${JSON.stringify(ev.detail)}</span>
      </div>`;
    })
    .join("");
}

function connectWs(): void {
  const proto = window.location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${window.location.host}/ws/sim`);
  ws.onopen = () => {
    connStatus.textContent = "已连接后端 (50Hz 内核)";
    connStatus.classList.remove("offline");
  };
  ws.onclose = () => {
    connStatus.textContent = "已断开 · 重连中...";
    connStatus.classList.add("offline");
    setTimeout(connectWs, 1200);
  };
  ws.onmessage = (evt) => {
    latestFrame = JSON.parse(evt.data) as FrameState;
    world?.updateFromFrame(latestFrame);
    updateHud(latestFrame);
  };
}

async function bootstrap(): Promise<void> {
  const [sceneRes, agentsRes] = await Promise.all([
    fetch("/api/scene"),
    fetch("/api/agents"),
  ]);
  const scenePayload = (await sceneRes.json()) as ScenePayload;
  const agentsPayload = (await agentsRes.json()) as {
    agents: AgentMeta[];
    active_agent_id: string;
  };

  agentSelect.innerHTML = "";
  for (const ag of agentsPayload.agents) {
    const opt = document.createElement("option");
    opt.value = ag.agent_id;
    opt.textContent = ag.display_name;
    opt.title = ag.description;
    agentSelect.appendChild(opt);
  }
  agentSelect.value = agentsPayload.active_agent_id;

  const refCanvas = document.getElementById("refCanvas") as HTMLCanvasElement;
  const topCanvas = document.getElementById("topCanvas") as HTMLCanvasElement;
  const fpvCanvas = document.getElementById("fpvCanvas") as HTMLCanvasElement;

  world = new WorldScene(scenePayload);
  renderer = new DualViewportRenderer(
    world,
    refCanvas,
    topCanvas,
    fpvCanvas,
    scenePayload.scene.arena.inner_width_m,
    scenePayload.scene.arena.inner_height_m
  );

  window.addEventListener("resize", () => renderer?.resizeReferee());
  playBtn.addEventListener("click", () => {
    sendCmd({ cmd: latestFrame?.running ? "pause" : "play" });
  });
  stepBtn.addEventListener("click", () => sendCmd({ cmd: "step" }));
  resetBtn.addEventListener("click", () => sendCmd({ cmd: "reset" }));
  camResetBtn.addEventListener("click", () => renderer?.resetRefereeCamera());

  agentSelect.addEventListener("change", () => {
    sendCmd({ cmd: "select_agent", agent_id: agentSelect.value });
  });

  delaySlider.addEventListener("input", () => {
    delayVal.textContent = delaySlider.value;
    sendCmd({ cmd: "set_config", display_delay_ms: Number(delaySlider.value) });
  });
  fogToggle.addEventListener("change", () => {
    sendCmd({ cmd: "set_config", fog_enabled: fogToggle.checked });
  });
  degradeToggle.addEventListener("change", () => {
    sendCmd({ cmd: "set_config", screen_degradation: degradeToggle.checked });
  });
  layoutBtn.addEventListener("click", () => {
    const isPortrait = phoneShell.classList.contains("portrait");
    const next = isPortrait ? "landscape" : "portrait";
    phoneShell.classList.toggle("portrait", !isPortrait);
    phoneShell.classList.toggle("landscape", isPortrait);
    layoutLabel.textContent = next === "portrait" ? "竖屏上下" : "横屏左右";
    sendCmd({ cmd: "set_config", layout_mode: next });
  });

  window.addEventListener("keydown", (e) => {
    pressedKeys.add(e.code);
    syncManualKeys();
  });
  window.addEventListener("keyup", (e) => {
    pressedKeys.delete(e.code);
    syncManualKeys();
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
