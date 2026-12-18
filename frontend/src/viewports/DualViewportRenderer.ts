import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import type { FrameState } from "../types";
import {
  LAYER_PHONE_TOP_CAR,
  LAYER_REFEREE_ONLY,
  LAYER_SHARED_AR,
  WorldScene,
} from "../scene/WorldScene";

export class DualViewportRenderer {
  private readonly refRenderer: THREE.WebGLRenderer;
  private readonly phoneRenderer: THREE.WebGLRenderer;
  private readonly camReferee: THREE.PerspectiveCamera;
  private readonly camTop: THREE.PerspectiveCamera;
  private readonly camFpv: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly topCtx: CanvasRenderingContext2D;
  private readonly fpvCtx: CanvasRenderingContext2D;
  private readonly refCanvas: HTMLCanvasElement;
  private readonly world: WorldScene;
  private readonly arenaW: number;
  private readonly arenaH: number;

  constructor(
    world: WorldScene,
    refCanvas: HTMLCanvasElement,
    topCanvas: HTMLCanvasElement,
    fpvCanvas: HTMLCanvasElement,
    arenaW = 3.2,
    arenaH = 2.4
  ) {
    this.world = world;
    this.refCanvas = refCanvas;
    this.arenaW = arenaW;
    this.arenaH = arenaH;

    this.refRenderer = new THREE.WebGLRenderer({ canvas: refCanvas, antialias: true });
    this.refRenderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));

    // Dedicated offscreen 720x540 renderer for the phone's two logical viewports
    this.phoneRenderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.phoneRenderer.setSize(720, 540, false);

    this.topCtx = topCanvas.getContext("2d")!;
    this.fpvCtx = fpvCanvas.getContext("2d")!;

    // Referee camera sees Shared AR (0) + Physical Referee Layer (1)
    this.camReferee = new THREE.PerspectiveCamera(48, 1.4, 0.05, 30);
    this.camReferee.layers.enable(LAYER_SHARED_AR);
    this.camReferee.layers.enable(LAYER_REFEREE_ONLY);
    this.controls = new OrbitControls(this.camReferee, refCanvas);
    this.controls.enableDamping = true;
    this.resetRefereeCamera();

    // Phone Top View (720x540): sees Shared AR (0) + Delayed Car Avatar (2), NEVER Physical Cylinders (1)
    this.camTop = new THREE.PerspectiveCamera(44, 720 / 540, 0.05, 10);
    this.camTop.layers.set(LAYER_SHARED_AR);
    this.camTop.layers.enable(LAYER_PHONE_TOP_CAR);

    // Phone First-Person View (720x540, FOV 78 deg, h=0.11 m): sees ONLY Shared AR (0)
    this.camFpv = new THREE.PerspectiveCamera(78, 720 / 540, 0.03, 10);
    this.camFpv.layers.set(LAYER_SHARED_AR);

    this.resizeReferee();
  }

  public resetRefereeCamera(): void {
    this.camReferee.position.set(this.arenaW * 0.5, 2.75, this.arenaH * 1.48);
    this.controls.target.set(this.arenaW * 0.5, 0.0, this.arenaH * 0.5);
    this.controls.update();
  }

  public resizeReferee(): void {
    const parent = this.refCanvas.parentElement;
    if (!parent) return;
    const w = Math.max(300, parent.clientWidth);
    const h = Math.max(300, parent.clientHeight);
    this.refRenderer.setSize(w, h, false);
    this.camReferee.aspect = w / h;
    this.camReferee.updateProjectionMatrix();
  }

  private applyPhoneOverlay(
    ctx: CanvasRenderingContext2D,
    fogAlpha: number,
    degrade: boolean,
    label: string
  ): void {
    if (fogAlpha > 0.01) {
      ctx.fillStyle = `rgba(248, 250, 252, ${Math.min(0.99, fogAlpha)})`;
      ctx.fillRect(0, 0, 720, 540);
    }
    if (degrade) {
      // Simulate black margins, slight optical vignette & capture color shift
      ctx.fillStyle = "rgba(0, 0, 0, 0.92)";
      ctx.fillRect(0, 0, 720, 14);
      ctx.fillRect(0, 526, 720, 14);
      ctx.fillRect(0, 0, 18, 540);
      ctx.fillRect(702, 0, 18, 540);
      ctx.fillStyle = "rgba(255, 255, 255, 0.05)";
      for (let y = 16; y < 524; y += 6) {
        ctx.fillRect(18, y, 684, 1);
      }
    }
    ctx.fillStyle = "rgba(15, 23, 42, 0.65)";
    ctx.fillRect(10, 504, 240, 26);
    ctx.fillStyle = "#e2e8f0";
    ctx.font = "13px monospace";
    ctx.fillText(label, 18, 521);
  }

  public render(frame: FrameState | null): void {
    this.controls.update();
    this.refRenderer.render(this.world.scene, this.camReferee);

    if (!frame) return;

    const dx = frame.display_x_3d;
    const dz = frame.display_z_3d;
    const dyaw = frame.display_yaw_rad;
    const fx = Math.cos(dyaw);
    const fz = -Math.sin(dyaw);

    // 1. Phone Top View (720x540)
    this.camTop.position.set(dx, 1.55, dz);
    this.camTop.up.set(fx, 0, fz);
    this.camTop.lookAt(dx, 0.0, dz);
    this.phoneRenderer.render(this.world.scene, this.camTop);
    this.topCtx.clearRect(0, 0, 720, 540);
    this.topCtx.drawImage(this.phoneRenderer.domElement, 0, 0);
    this.applyPhoneOverlay(
      this.topCtx,
      frame.display_fog_alpha * 0.92,
      frame.config.screen_degradation,
      `TOP 720x540 | t=${frame.display_time_s.toFixed(2)}s`
    );

    // 2. Phone First-Person View (720x540)
    this.camFpv.position.set(dx + 0.14 * fx, 0.11, dz + 0.14 * fz);
    this.camFpv.up.set(0, 1, 0);
    this.camFpv.lookAt(dx + 1.2 * fx, 0.04, dz + 1.2 * fz);
    this.phoneRenderer.render(this.world.scene, this.camFpv);
    this.fpvCtx.clearRect(0, 0, 720, 540);
    this.fpvCtx.drawImage(this.phoneRenderer.domElement, 0, 0);
    this.applyPhoneOverlay(
      this.fpvCtx,
      frame.display_fog_alpha,
      frame.config.screen_degradation,
      `FPV 720x540 | vis=${frame.display_visual_confidence.toFixed(2)}`
    );
  }
}
