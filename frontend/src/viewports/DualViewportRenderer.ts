import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import type { CameraConfig, VehicleStateFrame } from "../types";
import { LAYER_GLOBAL_ONLY, LAYER_WORLD, WorldScene } from "../scene/WorldScene";

export class DualViewportRenderer {
  private readonly globalRenderer: THREE.WebGLRenderer;
  private readonly fpvRenderer: THREE.WebGLRenderer;
  private readonly perspCam: THREE.PerspectiveCamera;
  private readonly orthoCam: THREE.OrthographicCamera;
  private readonly fpvCam: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly globalCanvas: HTMLCanvasElement;
  private readonly fogOverlayEl: HTMLElement | null;
  private readonly world: WorldScene;
  private readonly arenaW: number;
  private readonly arenaH: number;
  private topViewMode = false;
  private camCfg: CameraConfig = { camHeightM: 0.105, fovDeg: 68, pitchDeg: -1 };

  constructor(
    world: WorldScene,
    globalCanvas: HTMLCanvasElement,
    fpvCanvas: HTMLCanvasElement,
    fogOverlayEl: HTMLElement | null,
    arenaW = 3.2,
    arenaH = 2.4
  ) {
    this.world = world;
    this.globalCanvas = globalCanvas;
    this.fogOverlayEl = fogOverlayEl;
    this.arenaW = arenaW;
    this.arenaH = arenaH;

    this.globalRenderer = new THREE.WebGLRenderer({ canvas: globalCanvas, antialias: true });
    this.globalRenderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.globalRenderer.shadowMap.enabled = true;
    this.globalRenderer.shadowMap.type = THREE.PCFSoftShadowMap;

    this.fpvRenderer = new THREE.WebGLRenderer({
      canvas: fpvCanvas,
      antialias: true,
      preserveDrawingBuffer: true,
    });
    this.fpvRenderer.setSize(720, 540, false);
    this.fpvRenderer.shadowMap.enabled = true;
    this.fpvRenderer.shadowMap.type = THREE.PCFSoftShadowMap;

    this.perspCam = new THREE.PerspectiveCamera(46, 1.4, 0.05, 30);
    this.perspCam.layers.enable(LAYER_WORLD);
    this.perspCam.layers.enable(LAYER_GLOBAL_ONLY);

    this.orthoCam = new THREE.OrthographicCamera(-1.8, 1.8, 1.35, -1.35, 0.1, 20);
    this.orthoCam.layers.enable(LAYER_WORLD);
    this.orthoCam.layers.enable(LAYER_GLOBAL_ONLY);
    this.orthoCam.position.set(arenaW / 2, 6.0, arenaH / 2);
    this.orthoCam.up.set(0, 0, -1);
    this.orthoCam.lookAt(arenaW / 2, 0.0, arenaH / 2);

    this.controls = new OrbitControls(this.perspCam, globalCanvas);
    this.controls.enableDamping = true;
    this.resetGlobalCamera();

    this.fpvCam = new THREE.PerspectiveCamera(this.camCfg.fovDeg, 720 / 540, 0.03, 15);
    this.fpvCam.layers.set(LAYER_WORLD);

    this.resizeGlobal();
  }

  public setTopViewMode(isTop: boolean): void {
    this.topViewMode = isTop;
    this.controls.enabled = !isTop;
    this.resizeGlobal();
  }

  public setCameraConfig(cfg: CameraConfig): void {
    this.camCfg = cfg;
    if (Math.abs(this.fpvCam.fov - cfg.fovDeg) > 0.01) {
      this.fpvCam.fov = cfg.fovDeg;
      this.fpvCam.updateProjectionMatrix();
    }
  }

  public resetGlobalCamera(): void {
    this.perspCam.position.set(this.arenaW * 0.5, 2.75, this.arenaH * 1.48);
    this.controls.target.set(this.arenaW * 0.5, 0.0, this.arenaH * 0.5);
    this.controls.update();
  }

  public resizeGlobal(): void {
    const parent = this.globalCanvas.parentElement;
    if (!parent) return;
    const w = Math.max(300, parent.clientWidth);
    const h = Math.max(300, parent.clientHeight);
    this.globalRenderer.setSize(w, h, false);

    const aspect = w / h;
    this.perspCam.aspect = aspect;
    this.perspCam.updateProjectionMatrix();

    const halfH = Math.max(1.38, 1.80 / aspect);
    const halfW = halfH * aspect;
    this.orthoCam.left = -halfW;
    this.orthoCam.right = halfW;
    this.orthoCam.top = halfH;
    this.orthoCam.bottom = -halfH;
    this.orthoCam.updateProjectionMatrix();
  }

  public render(frame: VehicleStateFrame | null): void {
    // Global view always renders clear (no fog occlusion)
    this.world.scene.fog = null;
    if (this.topViewMode) {
      this.globalRenderer.render(this.world.scene, this.orthoCam);
    } else {
      this.controls.update();
      this.globalRenderer.render(this.world.scene, this.perspCam);
    }

    if (!frame) return;

    const fx = Math.cos(frame.yaw_rad);
    const fz = -Math.sin(frame.yaw_rad);
    const camX = frame.x_3d + 0.145 * fx;
    const camZ = frame.z_3d + 0.145 * fz;
    const camY = this.camCfg.camHeightM + frame.bump_heave_m;

    const pitchRad = THREE.MathUtils.degToRad(this.camCfg.pitchDeg + frame.bump_pitch_deg);
    const rollRad = THREE.MathUtils.degToRad(frame.bump_roll_deg);
    const lookDist = 1.4;
    const lookY = camY + lookDist * Math.tan(pitchRad);

    // Roll camera up vector around forward axis (fx, 0, fz) -> right vector = (-fz, 0, fx)
    const upX = -fz * Math.sin(rollRad);
    const upY = Math.cos(rollRad);
    const upZ = fx * Math.sin(rollRad);

    this.fpvCam.position.set(camX, camY, camZ);
    this.fpvCam.up.set(upX, upY, upZ);
    this.fpvCam.lookAt(camX + lookDist * fx, lookY, camZ + lookDist * fz);

    // Apply Three.js FogExp2 + billboard QR/red signs toward FPV camera ONLY during FPV render
    this.world.faceCameraForFpv(this.fpvCam.position);
    if (frame.fog_enabled && frame.fog_alpha > 0.02) {
      const density = 0.35 + frame.fog_alpha * 2.7;
      this.world.scene.fog = new THREE.FogExp2(0xeef4f8, density);
    } else {
      this.world.scene.fog = null;
    }
    this.fpvRenderer.render(this.world.scene, this.fpvCam);
    this.world.scene.fog = null;
    this.world.restoreGlobalSignYaw();

    if (this.fogOverlayEl) {
      const whiteOp = frame.fog_enabled ? Math.min(0.58, frame.fog_alpha * 0.60) : 0.0;
      this.fogOverlayEl.style.opacity = String(whiteOp);
    }
  }
}
