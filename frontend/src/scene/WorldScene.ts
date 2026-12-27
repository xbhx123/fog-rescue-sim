import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { arena2dToYup } from "../coords";
import type { DemoRoutePt, RoadDef, TrackPayload, VehicleStateFrame } from "../types";

export const LAYER_WORLD = 0;
export const LAYER_GLOBAL_ONLY = 1;

function setLayerRecursive(obj: THREE.Object3D, layer: number): void {
  obj.layers.set(layer);
  obj.traverse((child) => {
    child.layers.set(layer);
  });
}

function makeFogWallTexture(): THREE.CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = 256;
  canvas.height = 128;
  const ctx = canvas.getContext("2d")!;
  const hGrad = ctx.createLinearGradient(0, 0, 256, 0);
  hGrad.addColorStop(0.0, "rgba(244, 248, 252, 0.0)");
  hGrad.addColorStop(0.10, "rgba(244, 248, 252, 0.90)");
  hGrad.addColorStop(0.90, "rgba(244, 248, 252, 0.90)");
  hGrad.addColorStop(1.0, "rgba(244, 248, 252, 0.0)");
  ctx.fillStyle = hGrad;
  ctx.fillRect(0, 0, 256, 128);

  ctx.globalCompositeOperation = "destination-in";
  const vGrad = ctx.createLinearGradient(0, 0, 0, 128);
  vGrad.addColorStop(0.0, "rgba(255, 255, 255, 0.0)");
  vGrad.addColorStop(0.28, "rgba(255, 255, 255, 0.85)");
  vGrad.addColorStop(0.85, "rgba(255, 255, 255, 0.95)");
  vGrad.addColorStop(1.0, "rgba(255, 255, 255, 0.55)");
  ctx.fillStyle = vGrad;
  ctx.fillRect(0, 0, 256, 128);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeBumpyMatTexture(): THREE.CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = 256;
  canvas.height = 128;
  const ctx = canvas.getContext("2d")!;
  ctx.fillStyle = "#cbd5e1";
  ctx.fillRect(0, 0, 256, 128);
  ctx.fillStyle = "#f8fafc";
  const cell = 16;
  for (let x = 0; x <= 256; x += cell) {
    ctx.fillRect(x, 0, 5, 128);
  }
  for (let y = 0; y <= 128; y += cell) {
    ctx.fillRect(0, y, 256, 5);
  }
  ctx.strokeStyle = "#94a3b8";
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, 254, 126);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeSignTexture(text: string, mode: "bay" | "qr" | "red" | "ab"): THREE.CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = 128;
  canvas.height = 128;
  const ctx = canvas.getContext("2d")!;

  if (mode === "red") {
    ctx.fillStyle = "#e11d48";
    ctx.fillRect(0, 0, 128, 128);
  } else {
    ctx.fillStyle = "#ffffff";
    ctx.fillRect(0, 0, 128, 128);
    // Official frameless sign with rounded red bottom stripe
    ctx.fillStyle = "#dc2626";
    ctx.beginPath();
    ctx.roundRect(14, 102, 100, 11, 5);
    ctx.fill();

    if (mode === "bay") {
      ctx.fillStyle = "#0f172a";
      ctx.font = "bold 76px sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(text, 64, 52);
    } else if (mode === "ab") {
      ctx.fillStyle = "#0f172a";
      ctx.font = "bold 54px sans-serif";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(text, 64, 52);
    } else {
      ctx.fillStyle = "#0f172a";
      const cell = 10;
      for (let r = 0; r < 8; r++) {
        for (let c = 0; c < 8; c++) {
          const isFinder = (r < 3 && c < 3) || (r < 3 && c > 4) || (r > 4 && c < 3);
          const bit = isFinder || ((r * 7 + c * 13 + r * c) % 3 === 0);
          if (bit) {
            ctx.fillRect(24 + c * cell, 14 + r * cell, cell - 1, cell - 1);
          }
        }
      }
    }
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeTrafficSignTexture(kind: string): THREE.CanvasTexture {
  const canvas = document.createElement("canvas");
  canvas.width = 128;
  canvas.height = 128;
  const ctx = canvas.getContext("2d")!;
  ctx.fillStyle = "#ffffff";
  ctx.fillRect(0, 0, 128, 128);

  // Yellow warning triangle with bold black border
  ctx.beginPath();
  ctx.moveTo(64, 14);
  ctx.lineTo(116, 108);
  ctx.lineTo(12, 108);
  ctx.closePath();
  ctx.fillStyle = "#facc15";
  ctx.fill();
  ctx.lineWidth = 7;
  ctx.lineJoin = "round";
  ctx.strokeStyle = "#0f172a";
  ctx.stroke();

  ctx.fillStyle = "#0f172a";
  ctx.strokeStyle = "#0f172a";
  if (kind === "warning_pedestrian") {
    // Stylized pedestrian icon
    ctx.beginPath();
    ctx.arc(64, 48, 7, 0, Math.PI * 2);
    ctx.fill();
    ctx.lineWidth = 6;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(64, 57);
    ctx.lineTo(62, 78);
    ctx.moveTo(62, 78);
    ctx.lineTo(50, 96);
    ctx.moveTo(62, 78);
    ctx.lineTo(76, 96);
    ctx.moveTo(50, 68);
    ctx.lineTo(78, 66);
    ctx.stroke();
  } else {
    // Double bump silhouette
    ctx.beginPath();
    ctx.moveTo(30, 94);
    ctx.lineTo(98, 94);
    ctx.lineTo(98, 88);
    ctx.quadraticCurveTo(80, 62, 64, 88);
    ctx.quadraticCurveTo(48, 62, 30, 88);
    ctx.closePath();
    ctx.fill();
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export class WorldScene {
  public readonly scene = new THREE.Scene();
  private readonly arenaH: number;
  private readonly carGroup = new THREE.Group();
  private readonly c1Parts: Record<string, THREE.Object3D> = {};
  private readonly c1UnitX = new THREE.Vector3(1, 0, 0);
  private readonly zoneHintsGroup = new THREE.Group();
  private readonly centerlinesGroup = new THREE.Group();
  private readonly gridGroup = new THREE.Group();
  private readonly fogCloudGroup = new THREE.Group();
  private readonly pedestrianGroup = new THREE.Group();
  private readonly pedLegL = new THREE.Group();
  private readonly pedLegR = new THREE.Group();
  private readonly tofGroup = new THREE.Group();
  private readonly tofLines: THREE.Line[] = [];
  private readonly tofAngles: number[] = [];
  private readonly trailPoints: THREE.Vector3[] = [];
  private readonly trailLine: THREE.Line;
  private readonly demoRouteLine: THREE.Line;
  private readonly billboardSigns: Array<{ grp: THREE.Group; defaultYaw: number }> = [];

  constructor(payload: TrackPayload) {
    const arena = payload.track.arena;
    this.arenaH = arena.inner_height_m;
    this.scene.background = new THREE.Color(arena.sky_color);

    const hemi = new THREE.HemisphereLight(0xffffff, 0x475569, 1.25);
    this.scene.add(hemi);
    const dir = new THREE.DirectionalLight(0xffffff, 0.8);
    dir.position.set(1.8, 3.8, 1.4);
    dir.target.position.set(1.6, 0.0, 1.2);
    dir.castShadow = true;
    dir.shadow.mapSize.set(1024, 1024);
    dir.shadow.camera.left = -2.2;
    dir.shadow.camera.right = 2.2;
    dir.shadow.camera.top = 2.0;
    dir.shadow.camera.bottom = -2.0;
    dir.shadow.camera.near = 0.5;
    dir.shadow.camera.far = 10.0;
    dir.shadow.bias = -0.0004;
    this.scene.add(dir, dir.target);
    const fill = new THREE.DirectionalLight(0xffffff, 0.45);
    fill.position.set(1.0, 3.0, -1.5);
    this.scene.add(fill);

    this.buildArena(payload);
    this.buildTwoLayerRoadNetwork(payload);
    this.buildMarkingsAndPlaceholders(payload);
    this.buildA04Elements(payload);
    this.buildVolumetricFogClouds(payload);
    this.buildReferenceOverlays(payload);
    this.buildCar();

    // Live green vehicle trail (Layer 1)
    this.trailLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x10b981 })
    );
    this.trailLine.layers.set(LAYER_GLOBAL_ONLY);
    this.scene.add(this.trailLine);

    // Planned demo route preview (Layer 1)
    this.demoRouteLine = new THREE.Line(
      new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.55 })
    );
    this.demoRouteLine.layers.set(LAYER_GLOBAL_ONLY);
    this.demoRouteLine.visible = true;
    this.scene.add(this.demoRouteLine);
    if (payload.demo_route) {
      this.setDemoRoute(payload.demo_route);
    }
  }

  public setDemoRoute(pts: DemoRoutePt[]): void {
    const vecs = pts.map((p) => arena2dToYup(p.x, p.y, 0.0065, this.arenaH));
    this.demoRouteLine.geometry.dispose();
    this.demoRouteLine.geometry = new THREE.BufferGeometry().setFromPoints(vecs);
  }

  private buildArena(payload: TrackPayload): void {
    const { arena } = payload.track;
    const w = arena.inner_width_m;
    const h = arena.inner_height_m;

    const yellowMesh = new THREE.Mesh(
      new THREE.BoxGeometry(arena.outer_width_m, 0.004, arena.outer_height_m),
      new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.75 })
    );
    yellowMesh.position.set(w / 2, -0.0025, h / 2);
    yellowMesh.receiveShadow = true;
    setLayerRecursive(yellowMesh, LAYER_WORLD);
    this.scene.add(yellowMesh);

    const blueGeo = new THREE.PlaneGeometry(w, h);
    blueGeo.rotateX(-Math.PI / 2);
    const blueMesh = new THREE.Mesh(
      blueGeo,
      new THREE.MeshStandardMaterial({ color: arena.surface_color, roughness: 0.85 })
    );
    blueMesh.position.set(w / 2, 0.0, h / 2);
    blueMesh.receiveShadow = true;
    setLayerRecursive(blueMesh, LAYER_WORLD);
    this.scene.add(blueMesh);
  }

  private buildRoadStrip(
    road: RoadDef,
    extraHalfWidth: number,
    yHeight: number,
    colorHex: number
  ): THREE.Mesh {
    const pts = road.points;
    const positions: number[] = [];
    for (let i = 0; i < pts.length - 1; i++) {
      const a = pts[i];
      const b = pts[i + 1];
      const nax = -Math.sin(a.heading);
      const nay = Math.cos(a.heading);
      const nbx = -Math.sin(b.heading);
      const nby = Math.cos(b.heading);

      const aL = arena2dToYup(a.lx + extraHalfWidth * nax, a.ly + extraHalfWidth * nay, yHeight, this.arenaH);
      const aR = arena2dToYup(a.rx - extraHalfWidth * nax, a.ry - extraHalfWidth * nay, yHeight, this.arenaH);
      const bL = arena2dToYup(b.lx + extraHalfWidth * nbx, b.ly + extraHalfWidth * nby, yHeight, this.arenaH);
      const bR = arena2dToYup(b.rx - extraHalfWidth * nbx, b.ry - extraHalfWidth * nby, yHeight, this.arenaH);

      positions.push(
        aL.x, aL.y, aL.z,
        aR.x, aR.y, aR.z,
        bR.x, bR.y, bR.z,
        aL.x, aL.y, aL.z,
        bR.x, bR.y, bR.z,
        bL.x, bL.y, bL.z
      );
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geo.computeVertexNormals();
    const isWhite = colorHex === 0xffffff;
    const mat = isWhite
      ? new THREE.MeshStandardMaterial({
          color: 0xffffff,
          emissive: 0xffffff,
          emissiveIntensity: 0.22,
          roughness: 0.92,
          side: THREE.DoubleSide,
        })
      : new THREE.MeshBasicMaterial({ color: colorHex, side: THREE.DoubleSide });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.receiveShadow = isWhite;
    return mesh;
  }

  private buildTwoLayerRoadNetwork(payload: TrackPayload): void {
    for (const road of payload.track.roads) {
      const blackMesh = this.buildRoadStrip(road, road.border_width_m, 0.0015, 0x0f172a);
      const whiteMesh = this.buildRoadStrip(road, 0.0, 0.003, 0xffffff);
      setLayerRecursive(blackMesh, LAYER_WORLD);
      setLayerRecursive(whiteMesh, LAYER_WORLD);
      this.scene.add(blackMesh, whiteMesh);
    }

    const bays = payload.track.parking_bays;
    if (bays.length > 0) {
      const bw = payload.track.parking_meta.border_width_m;
      const divW = payload.track.parking_meta.divider_width_m;
      const xMin = Math.min(...bays.map((b) => b.x0_m));
      const xMax = Math.max(...bays.map((b) => b.x1_m));
      const yMin = Math.min(...bays.map((b) => b.y0_m));
      const yMax = Math.max(...bays.map((b) => b.y1_m));

      const blackBlock = new THREE.Mesh(
        new THREE.PlaneGeometry((xMax - xMin) + 2 * bw, (yMax - yMin) + bw),
        new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
      );
      blackBlock.rotation.x = -Math.PI / 2;
      blackBlock.position.copy(
        arena2dToYup(0.5 * (xMin + xMax), 0.5 * (yMin - bw + yMax), 0.0015, this.arenaH)
      );
      setLayerRecursive(blackBlock, LAYER_WORLD);
      this.scene.add(blackBlock);

      const whiteRoadMat = new THREE.MeshStandardMaterial({
        color: 0xffffff,
        emissive: 0xffffff,
        emissiveIntensity: 0.22,
        roughness: 0.92,
        side: THREE.DoubleSide,
      });

      const whiteBlock = new THREE.Mesh(
        new THREE.PlaneGeometry(xMax - xMin, (yMax - yMin) + 0.018),
        whiteRoadMat
      );
      whiteBlock.rotation.x = -Math.PI / 2;
      whiteBlock.receiveShadow = true;
      whiteBlock.position.copy(
        arena2dToYup(0.5 * (xMin + xMax), 0.5 * (yMin + yMax + 0.018), 0.003, this.arenaH)
      );
      setLayerRecursive(whiteBlock, LAYER_WORLD);
      this.scene.add(whiteBlock);

      // Subtle corner wedges smoothing T-junction entries from inner branch to outer left straight
      const addJunctionWedge = (cx: number, cy: number, radius: number, startAng: number) => {
        const s = new THREE.Shape();
        s.moveTo(0, 0);
        s.lineTo(Math.cos(startAng) * radius, Math.sin(startAng) * radius);
        s.absarc(0, 0, radius, startAng, startAng + Math.PI * 0.5, false);
        s.closePath();
        const wGeo = new THREE.ShapeGeometry(s, 10);
        wGeo.rotateX(-Math.PI / 2);
        const wMesh = new THREE.Mesh(wGeo, whiteRoadMat);
        wMesh.receiveShadow = true;
        wMesh.position.copy(arena2dToYup(cx, cy, 0.0029, this.arenaH));
        setLayerRecursive(wMesh, LAYER_WORLD);
        this.scene.add(wMesh);
      };
      addJunctionWedge(0.35, 0.80, 0.045, Math.PI);
      addJunctionWedge(0.35, 1.57, 0.045, Math.PI * 0.5);

      for (let i = 0; i < bays.length; i++) {
        const b = bays[i];
        if (i > 0) {
          const div = new THREE.Mesh(
            new THREE.PlaneGeometry(divW, b.depth_m),
            new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
          );
          div.rotation.x = -Math.PI / 2;
          div.position.copy(arena2dToYup(b.x0_m, 0.5 * (b.y0_m + b.y1_m), 0.004, this.arenaH));
          setLayerRecursive(div, LAYER_WORLD);
          this.scene.add(div);
        }

        // Subtle bay-entry tick mark
        const tick = new THREE.Mesh(
          new THREE.PlaneGeometry(0.04, 0.006),
          new THREE.MeshBasicMaterial({ color: 0x94a3b8, side: THREE.DoubleSide })
        );
        tick.rotation.x = -Math.PI / 2;
        tick.position.copy(arena2dToYup(b.center_x_m, b.y1_m - 0.008, 0.0038, this.arenaH));
        setLayerRecursive(tick, LAYER_WORLD);
        this.scene.add(tick);

        const signGrp = new THREE.Group();
        const post = new THREE.Mesh(
          new THREE.BoxGeometry(0.016, 0.075, 0.016),
          new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.7 })
        );
        post.position.y = 0.0375;
        post.castShadow = true;
        const whiteBack = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.7 });
        const bayFront = new THREE.MeshStandardMaterial({
          map: makeSignTexture(b.label, "bay"),
          roughness: 0.55,
        });
        // +x (index 0) faces east toward westbound corridor traffic; other 5 faces pure white
        const board = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.115, 0.135), [
          bayFront,
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
        ]);
        board.position.y = 0.1325;
        board.castShadow = true;
        signGrp.add(post, board);
        const sy = b.sign_y_m ?? payload.track.parking_meta.sign_y_m ?? (b.y0_m - 0.05);
        signGrp.position.copy(arena2dToYup(b.center_x_m, sy, 0.0, this.arenaH));
        setLayerRecursive(signGrp, LAYER_WORLD);
        this.scene.add(signGrp);
      }
    }

    const sbays = payload.track.side_bays ?? [];
    if (sbays.length > 0) {
      const sbw = payload.track.side_bays_meta?.border_width_m ?? 0.015;
      const divW = payload.track.side_bays_meta?.divider_width_m ?? 0.006;
      const xMin = Math.min(...sbays.map((s) => s.x0_m));
      const xMax = Math.max(...sbays.map((s) => s.x1_m));
      const yMin = Math.min(...sbays.map((s) => s.y0_m));
      const yMax = Math.max(...sbays.map((s) => s.y1_m));

      const blackSide = new THREE.Mesh(
        new THREE.PlaneGeometry((xMax - xMin) + sbw, (yMax - yMin) + 2 * sbw),
        new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
      );
      blackSide.rotation.x = -Math.PI / 2;
      blackSide.position.copy(
        arena2dToYup(0.5 * (xMin + xMax + sbw), 0.5 * (yMin + yMax), 0.0015, this.arenaH)
      );
      setLayerRecursive(blackSide, LAYER_WORLD);
      this.scene.add(blackSide);

      const whiteSideMat = new THREE.MeshStandardMaterial({
        color: 0xffffff,
        emissive: 0xffffff,
        emissiveIntensity: 0.22,
        roughness: 0.92,
        side: THREE.DoubleSide,
      });
      const whiteSide = new THREE.Mesh(
        new THREE.PlaneGeometry((xMax - xMin) + 0.018, yMax - yMin),
        whiteSideMat
      );
      whiteSide.rotation.x = -Math.PI / 2;
      whiteSide.receiveShadow = true;
      whiteSide.position.copy(
        arena2dToYup(0.5 * (xMin - 0.018 + xMax), 0.5 * (yMin + yMax), 0.003, this.arenaH)
      );
      setLayerRecursive(whiteSide, LAYER_WORLD);
      this.scene.add(whiteSide);

      for (let i = 1; i < sbays.length; i++) {
        const sb = sbays[i];
        const div = new THREE.Mesh(
          new THREE.PlaneGeometry(sb.depth_m, divW),
          new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
        );
        div.rotation.x = -Math.PI / 2;
        div.position.copy(arena2dToYup(0.5 * (sb.x0_m + sb.x1_m), sb.y0_m, 0.004, this.arenaH));
        setLayerRecursive(div, LAYER_WORLD);
        this.scene.add(div);
      }

      const signPos = payload.track.side_bays_meta?.sign_pos_m ?? [xMax + 0.05, 0.5 * (yMin + yMax)];
      const abGrp = new THREE.Group();
      const post = new THREE.Mesh(
        new THREE.BoxGeometry(0.016, 0.075, 0.016),
        new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.7 })
      );
      post.position.y = 0.0375;
      post.castShadow = true;
      const whiteBack = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.7 });
      const abFront = new THREE.MeshStandardMaterial({
        map: makeSignTexture("A B", "ab"),
        roughness: 0.55,
      });
      // -z (index 5) faces 2D north (+y) toward southbound right-straight traffic; other 5 faces pure white
      const board = new THREE.Mesh(new THREE.BoxGeometry(0.135, 0.110, 0.012), [
        whiteBack,
        whiteBack,
        whiteBack,
        whiteBack,
        whiteBack,
        abFront,
      ]);
      board.position.y = 0.130;
      board.castShadow = true;
      abGrp.add(post, board);
      abGrp.position.copy(arena2dToYup(signPos[0], signPos[1], 0.0, this.arenaH));
      setLayerRecursive(abGrp, LAYER_WORLD);
      this.scene.add(abGrp);
    }
  }

  private buildMarkingsAndPlaceholders(payload: TrackPayload): void {
    const { markings } = payload.track;

    // Slimmer official-style road arrows (total length 0.092 m)
    const arrowShape = new THREE.Shape();
    arrowShape.moveTo(-0.042, -0.0045);
    arrowShape.lineTo(0.014, -0.0045);
    arrowShape.lineTo(0.014, -0.017);
    arrowShape.lineTo(0.050, 0.0);
    arrowShape.lineTo(0.014, 0.017);
    arrowShape.lineTo(0.014, 0.0045);
    arrowShape.lineTo(-0.042, 0.0045);
    arrowShape.closePath();
    const arrowGeo = new THREE.ShapeGeometry(arrowShape);
    arrowGeo.rotateX(-Math.PI / 2);
    const arrowMat = new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide });

    for (const arr of markings.arrows) {
      const m = new THREE.Mesh(arrowGeo, arrowMat);
      m.position.copy(arena2dToYup(arr.x_m, arr.y_m, 0.0042, this.arenaH));
      m.rotation.y = arr.yaw_rad;
      setLayerRecursive(m, LAYER_WORLD);
      this.scene.add(m);
    }

    for (const fg of markings.fog_gates ?? []) {
      const grp = new THREE.Group();
      const bar = new THREE.Mesh(
        new THREE.PlaneGeometry(0.020, fg.width_m),
        new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
      );
      bar.rotation.x = -Math.PI / 2;
      bar.position.y = 0.0042;
      grp.add(bar);

      const pilGeo = new THREE.BoxGeometry(0.032, 0.13, 0.032);
      const pilMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.7 });
      const pL = new THREE.Mesh(pilGeo, pilMat);
      pL.position.set(0, 0.065, -fg.width_m * 0.5 - 0.028);
      pL.castShadow = true;
      const pR = new THREE.Mesh(pilGeo, pilMat);
      pR.position.set(0, 0.065, fg.width_m * 0.5 + 0.028);
      pR.castShadow = true;
      grp.add(pL, pR);

      grp.position.copy(arena2dToYup(fg.x_m, fg.y_m, 0.0, this.arenaH));
      grp.rotation.y = fg.yaw_rad;
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    if (markings.start_finish) {
      const sf = markings.start_finish;
      const grp = new THREE.Group();
      const rows = 2;
      const cols = 10;
      const cellL = sf.length_m / rows;
      const cellW = sf.width_m / cols;
      for (let r = 0; r < rows; r++) {
        for (let c = 0; c < cols; c++) {
          if ((r + c) % 2 === 0) {
            const sq = new THREE.Mesh(
              new THREE.PlaneGeometry(cellL, cellW),
              new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
            );
            sq.rotation.x = -Math.PI / 2;
            sq.position.set(
              (r + 0.5) * cellL - sf.length_m * 0.5,
              0.0042,
              (c + 0.5) * cellW - sf.width_m * 0.5
            );
            grp.add(sq);
          }
        }
      }
      grp.position.copy(arena2dToYup(sf.x_m, sf.y_m, 0.0, this.arenaH));
      grp.rotation.y = sf.yaw_rad;
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    if (markings.start_zone) {
      const sz = markings.start_zone;
      const hw = sz.length_m * 0.5;
      const hd = sz.width_m * 0.5;
      const pts = [
        new THREE.Vector3(-hw, 0.0041, -hd),
        new THREE.Vector3(hw, 0.0041, -hd),
        new THREE.Vector3(hw, 0.0041, hd),
        new THREE.Vector3(-hw, 0.0041, hd),
        new THREE.Vector3(-hw, 0.0041, -hd),
      ];
      const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
      const borderMat = new THREE.LineDashedMaterial({
        color: 0xeab308,
        dashSize: 0.04,
        gapSize: 0.025,
      });
      const borderLine = new THREE.Line(lineGeo, borderMat);
      borderLine.computeLineDistances();
      const fill = new THREE.Mesh(
        new THREE.PlaneGeometry(sz.length_m, sz.width_m),
        new THREE.MeshBasicMaterial({ color: 0xfef08a, transparent: true, opacity: 0.16, side: THREE.DoubleSide })
      );
      fill.rotation.x = -Math.PI / 2;
      fill.position.y = 0.0036;
      const grp = new THREE.Group();
      grp.add(fill, borderLine);
      grp.position.copy(arena2dToYup(sz.x_m, sz.y_m, 0.0, this.arenaH));
      grp.rotation.y = sz.yaw_rad;
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    if (markings.crosswalk) {
      const cw = markings.crosswalk;
      const grp = new THREE.Group();
      const n = 5;
      const stripeW = cw.width_m / (n * 2);
      for (let i = 0; i < n; i++) {
        const st = new THREE.Mesh(
          new THREE.PlaneGeometry(cw.length_m, stripeW),
          new THREE.MeshBasicMaterial({ color: 0x0f172a, side: THREE.DoubleSide })
        );
        st.rotation.x = -Math.PI / 2;
        st.position.set(0, 0.0042, ((i * 2 + 1) / (n * 2) - 0.5) * cw.width_m);
        grp.add(st);
      }
      grp.position.copy(arena2dToYup(cw.x_m, cw.y_m, 0.0, this.arenaH));
      grp.rotation.y = cw.yaw_rad;
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    for (const ts of markings.traffic_signs ?? []) {
      const grp = new THREE.Group();
      const post = new THREE.Mesh(
        new THREE.BoxGeometry(0.014, 0.070, 0.014),
        new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.7 })
      );
      post.position.y = 0.035;
      post.castShadow = true;
      const whiteBack = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.7 });
      const frontMat = new THREE.MeshStandardMaterial({
        map: makeTrafficSignTexture(ts.kind),
        roughness: 0.5,
      });
      let board: THREE.Mesh;
      if (ts.facing === "south") {
        board = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.095, 0.010), [
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
          frontMat,
          whiteBack,
        ]);
      } else if (ts.facing === "north") {
        board = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.095, 0.010), [
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
          frontMat,
        ]);
      } else if (ts.facing === "west") {
        board = new THREE.Mesh(new THREE.BoxGeometry(0.010, 0.095, 0.10), [
          whiteBack,
          frontMat,
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
        ]);
      } else {
        board = new THREE.Mesh(new THREE.BoxGeometry(0.010, 0.095, 0.10), [
          frontMat,
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
          whiteBack,
        ]);
      }
      board.position.y = 0.070 + 0.095 / 2;
      board.castShadow = true;
      grp.add(post, board);
      grp.position.copy(arena2dToYup(ts.x_m, ts.y_m, 0.0, this.arenaH));
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    for (const sm of markings.sign_markers ?? []) {
      const grp = new THREE.Group();
      const post = new THREE.Mesh(
        new THREE.BoxGeometry(0.016, 0.075, 0.016),
        new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.7 })
      );
      post.position.y = 0.0375;
      post.castShadow = true;
      const isRed = sm.kind === "red_sign_placeholder";
      const whiteSide = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.7 });
      let board: THREE.Mesh;
      if (isRed) {
        const redMat = new THREE.MeshStandardMaterial({
          color: 0xe11d48,
          emissive: 0xe11d48,
          emissiveIntensity: 0.42,
          roughness: 0.45,
        });
        board = new THREE.Mesh(new THREE.BoxGeometry(0.095, 0.085, 0.012), redMat);
        board.position.y = 0.075 + 0.085 / 2;
      } else {
        const qrFace = new THREE.MeshStandardMaterial({
          map: makeSignTexture("", "qr"),
          roughness: 0.55,
        });
        board = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.14, 0.012), [
          whiteSide,
          whiteSide,
          whiteSide,
          whiteSide,
          qrFace,
          qrFace,
        ]);
        board.position.y = 0.075 + 0.14 / 2;
      }
      board.castShadow = true;
      grp.add(post, board);
      const defaultYaw = sm.yaw_rad ?? Math.PI / 4;
      grp.position.copy(arena2dToYup(sm.x_m, sm.y_m, 0.0, this.arenaH));
      grp.rotation.y = defaultYaw;
      this.billboardSigns.push({ grp, defaultYaw });
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }
  }

  private buildA04Elements(payload: TrackPayload): void {
    // 1. Two cylindrical fog obstacles
    const obsMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.5 });
    const ringMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.6 });
    for (const obs of payload.track.fog_obstacles ?? []) {
      const grp = new THREE.Group();
      const cyl = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius_m, obs.radius_m, obs.height_m, 24),
        obsMat
      );
      cyl.position.y = obs.height_m * 0.5;
      cyl.castShadow = true;
      cyl.receiveShadow = true;
      const capRing = new THREE.Mesh(
        new THREE.RingGeometry(obs.radius_m * 0.72, obs.radius_m * 0.96, 24),
        ringMat
      );
      capRing.rotation.x = -Math.PI / 2;
      capRing.position.y = obs.height_m + 0.0008;
      grp.add(cyl, capRing);
      grp.position.copy(arena2dToYup(obs.x_m, obs.y_m, 0.0, this.arenaH));
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    // 2. White waffle-grid bumpy road mat
    const bumpyTex = makeBumpyMatTexture();
    const bumpySideMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.8 });
    const bumpyTopMat = new THREE.MeshStandardMaterial({ map: bumpyTex, roughness: 0.75 });
    for (const bz of payload.track.bumpy_zones ?? []) {
      const matMesh = new THREE.Mesh(
        new THREE.BoxGeometry(bz.length_m, 0.007, bz.width_m),
        [bumpySideMat, bumpySideMat, bumpyTopMat, bumpySideMat, bumpySideMat, bumpySideMat]
      );
      matMesh.position.copy(arena2dToYup(bz.x_m, bz.y_m, 0.0045, this.arenaH));
      matMesh.rotation.y = bz.yaw_rad ?? 0.0;
      matMesh.receiveShadow = true;
      matMesh.castShadow = true;
      setLayerRecursive(matMesh, LAYER_WORLD);
      this.scene.add(matMesh);
    }

    // 3. Traversable smooth white dome low_mounds (A01 / A04)
    const moundMat = new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.48 });
    const moundRingMat = new THREE.MeshStandardMaterial({ color: 0xbfdbfe, roughness: 0.65 });
    for (const md of payload.track.low_mounds ?? []) {
      const grp = new THREE.Group();
      const dome = new THREE.Mesh(
        new THREE.SphereGeometry(md.radius_m, 24, 12, 0, Math.PI * 2, 0, Math.PI * 0.5),
        moundMat
      );
      dome.scale.set(1, md.height_m / md.radius_m, 1);
      dome.position.y = 0.003;
      dome.castShadow = true;
      dome.receiveShadow = true;
      const baseRing = new THREE.Mesh(
        new THREE.RingGeometry(md.radius_m * 0.90, md.radius_m * 1.03, 24),
        moundRingMat
      );
      baseRing.rotation.x = -Math.PI / 2;
      baseRing.position.y = 0.0036;
      grp.add(dome, baseRing);
      grp.position.copy(arena2dToYup(md.x_m, md.y_m, 0.0, this.arenaH));
      setLayerRecursive(grp, LAYER_WORLD);
      this.scene.add(grp);
    }

    // 4. Stylized animated crossing pedestrian (~0.16m tall, V01 01:26 / A01)
    const peds = payload.track.pedestrians ?? [];
    if (peds.length > 0) {
      const p0 = peds[0];
      const legMat = new THREE.MeshStandardMaterial({ color: 0x1e3a5f, roughness: 0.7 });
      const vestMat = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.55 });
      const skinMat = new THREE.MeshStandardMaterial({ color: 0xfed7aa, roughness: 0.65 });

      const legGeo = new THREE.BoxGeometry(0.016, 0.056, 0.016);
      const lMesh = new THREE.Mesh(legGeo, legMat);
      lMesh.position.y = -0.028;
      lMesh.castShadow = true;
      this.pedLegL.position.set(0, 0.056, -0.012);
      this.pedLegL.add(lMesh);

      const rMesh = new THREE.Mesh(legGeo, legMat);
      rMesh.position.y = -0.028;
      rMesh.castShadow = true;
      this.pedLegR.position.set(0, 0.056, 0.012);
      this.pedLegR.add(rMesh);

      const torso = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.062, 0.044), vestMat);
      torso.position.y = 0.088;
      torso.castShadow = true;

      const stripe = new THREE.Mesh(
        new THREE.BoxGeometry(0.028, 0.010, 0.046),
        new THREE.MeshStandardMaterial({ color: 0xe2e8f0, emissive: 0xffffff, emissiveIntensity: 0.25 })
      );
      stripe.position.y = 0.080;

      const head = new THREE.Mesh(new THREE.SphereGeometry(0.020, 14, 12), skinMat);
      head.position.y = 0.140;
      head.castShadow = true;

      this.pedestrianGroup.add(this.pedLegL, this.pedLegR, torso, stripe, head);
      this.pedestrianGroup.position.copy(arena2dToYup(p0.start_x_m, p0.y_m, 0.0, this.arenaH));
      setLayerRecursive(this.pedestrianGroup, LAYER_WORLD);
      this.scene.add(this.pedestrianGroup);
    }
  }

  private buildVolumetricFogClouds(payload: TrackPayload): void {
    const fogZone = payload.track.zone_hints.find((z) => z.id === "zone_1_fog");
    if (!fogZone) return;
    const [x0, y0, x1, y1] = fogZone.rect_m;
    const lenX = x1 - x0;
    const cx = 0.5 * (x0 + x1);
    const cy = 0.5 * (y0 + y1);
    const yMin = Math.max(y0, 2.04);
    const yMax = Math.min(y1, 2.36);
    const fogWallTex = makeFogWallTexture();

    // Layered soft-edge translucent fog curtains spanning the fog straight (F14 #012-#060 / #230)
    const wallMat = new THREE.MeshBasicMaterial({
      map: fogWallTex,
      color: 0xeef4f8,
      transparent: true,
      opacity: 0.24,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
    const layers = 6;
    const wallH = 0.145;
    for (let i = 0; i < layers; i++) {
      const fy = yMin + (i / (layers - 1)) * (yMax - yMin);
      const plane = new THREE.Mesh(new THREE.PlaneGeometry(lenX, wallH), wallMat);
      plane.position.copy(arena2dToYup(cx, fy, 0.015 + wallH * 0.5, this.arenaH));
      this.fogCloudGroup.add(plane);
    }

    // Cross-sectional misty slices visible head-on as vehicle approaches the fog tunnel
    const sliceMat = new THREE.MeshBasicMaterial({
      map: fogWallTex,
      color: 0xf1f6fa,
      transparent: true,
      opacity: 0.16,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
    const slices = 7;
    for (let i = 0; i < slices; i++) {
      const fx = x0 + 0.05 + (i / (slices - 1)) * (lenX - 0.10);
      const slice = new THREE.Mesh(new THREE.PlaneGeometry(yMax - yMin + 0.08, wallH), sliceMat);
      slice.rotation.y = Math.PI / 2;
      slice.position.copy(arena2dToYup(fx, cy, 0.015 + wallH * 0.5, this.arenaH));
      this.fogCloudGroup.add(slice);
    }

    setLayerRecursive(this.fogCloudGroup, LAYER_WORLD);
    this.scene.add(this.fogCloudGroup);
  }

  private buildReferenceOverlays(payload: TrackPayload): void {
    for (const road of payload.track.roads) {
      const pts3 = road.points.map((p) => arena2dToYup(p.x, p.y, 0.006, this.arenaH));
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(pts3),
        new THREE.LineBasicMaterial({ color: 0xef4444 })
      );
      this.centerlinesGroup.add(line);
    }
    this.centerlinesGroup.visible = false;
    setLayerRecursive(this.centerlinesGroup, LAYER_GLOBAL_ONLY);
    this.scene.add(this.centerlinesGroup);

    for (const zh of payload.track.zone_hints) {
      const [x0, y0, x1, y1] = zh.rect_m;
      const box = new THREE.Box3Helper(
        new THREE.Box3(
          arena2dToYup(x0, y1, 0.005, this.arenaH),
          arena2dToYup(x1, y0, 0.18, this.arenaH)
        ),
        new THREE.Color(zh.color)
      );
      this.zoneHintsGroup.add(box);
    }
    this.zoneHintsGroup.visible = false;
    setLayerRecursive(this.zoneHintsGroup, LAYER_GLOBAL_ONLY);
    this.scene.add(this.zoneHintsGroup);

    const w = payload.track.arena.inner_width_m;
    const h = payload.track.arena.inner_height_m;
    const gridPts: THREE.Vector3[] = [];
    for (let x = 0; x <= w + 1e-4; x += 0.5) {
      gridPts.push(arena2dToYup(x, 0, 0.005, h), arena2dToYup(x, h, 0.005, h));
    }
    for (let y = 0; y <= h + 1e-4; y += 0.5) {
      gridPts.push(arena2dToYup(0, y, 0.005, h), arena2dToYup(w, y, 0.005, h));
    }
    const gridSegs = new THREE.LineSegments(
      new THREE.BufferGeometry().setFromPoints(gridPts),
      new THREE.LineBasicMaterial({ color: 0xfef08a, transparent: true, opacity: 0.45 })
    );
    this.gridGroup.add(gridSegs);
    this.gridGroup.visible = false;
    setLayerRecursive(this.gridGroup, LAYER_GLOBAL_ONLY);
    this.scene.add(this.gridGroup);
  }

  private buildCar(): void {
    // Load the pure BoshiweiLong C1 articulated CAD assembly (282.7 x 182.0 x 78.5 mm).
    const loader = new GLTFLoader();
    loader.load(
      "/models/boshi_c1.glb",
      (gltf) => {
        const root = gltf.scene;
        const names = [
          "ChassisStatic",
          "ServoHorn",
          "TieRod_L",
          "TieRod_R",
          "Knuckle_L",
          "Knuckle_R",
          "FrontWheel_L",
          "FrontWheel_R",
          "RearWheel_L",
          "RearWheel_R",
          "Pinion_L",
          "Pinion_R",
        ];
        root.traverse((obj) => {
          obj.layers.set(LAYER_GLOBAL_ONLY);
          if ((obj as THREE.Mesh).isMesh) {
            obj.castShadow = true;
            obj.receiveShadow = true;
          }
          if (names.includes(obj.name)) {
            this.c1Parts[obj.name] = obj;
          }
        });
        if (this.c1Parts.FrontWheel_L) this.c1Parts.FrontWheel_L.rotation.order = "YXZ";
        if (this.c1Parts.FrontWheel_R) this.c1Parts.FrontWheel_R.rotation.order = "YXZ";
        // Set neutral pivots immediately on load
        this.applyC1Pose(0, 0, 0, 0, 0, 0, 0);
        this.carGroup.add(root);
      },
      undefined,
      (err) => {
        console.error("Failed to load Boshi C1 GLB model:", err);
      }
    );

    // 15-beam front ToF range fan (LAYER_GLOBAL_ONLY, unaffected by fog)
    const numBeams = 15;
    const halfFov = THREE.MathUtils.degToRad(28);
    for (let i = 0; i < numBeams; i++) {
      const frac = i / (numBeams - 1);
      const ang = -halfFov + frac * (2 * halfFov);
      this.tofAngles.push(ang);
      const geo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(0.2507, 0.035, 0),
        new THREE.Vector3(0.2507 + 1.2 * Math.cos(ang), 0.035, -1.2 * Math.sin(ang)),
      ]);
      const line = new THREE.Line(
        geo,
        new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.55 })
      );
      this.tofLines.push(line);
      this.tofGroup.add(line);
    }
    this.carGroup.add(this.tofGroup);

    this.carGroup.rotation.order = "YXZ";
    setLayerRecursive(this.carGroup, LAYER_GLOBAL_ONLY);
    this.scene.add(this.carGroup);
  }

  private applyC1Pose(
    thL: number,
    thR: number,
    phi: number,
    angFL: number,
    angFR: number,
    angRL: number,
    angRR: number
  ): void {
    const HORN_X_MID = 0.2053;
    const X_HORN = 0.2035;
    const Z_SERVO_SHAFT = 0.0518;
    const HORN_R = 0.0268;
    const SAVER_DY = 0.008;
    const X_KP = 0.200;
    const Y_KP = 0.0635;
    const ARM_X = 0.011;
    const ARM_Y = 0.007164;
    const Z_TIE = 0.025;
    const SCRUB_R = 0.014;
    const HALF_TRACK = 0.0775;
    const WHEEL_Z = 0.032;
    const MOTOR_X = 0.02313677;
    const SPUR_Y = 0.05875;
    const MOTOR_Z = 0.0285;
    const GEAR_RATIO = 64.0 / 14.0;

    if (this.c1Parts.ServoHorn) {
      this.c1Parts.ServoHorn.position.set(HORN_X_MID, Z_SERVO_SHAFT, 0);
      this.c1Parts.ServoHorn.rotation.set(phi, 0, 0);
    }
    const updateTieRod = (name: string, side: number, th: number) => {
      const obj = this.c1Parts[name];
      if (!obj) return;
      const cp = Math.cos(phi);
      const sp = Math.sin(phi);
      const p0 = new THREE.Vector3(
        X_HORN,
        Z_SERVO_SHAFT + side * SAVER_DY * sp - HORN_R * cp,
        -(side * SAVER_DY * cp + HORN_R * sp)
      );
      const ct = Math.cos(th);
      const st = Math.sin(th);
      const vx = -ARM_X;
      const vy = -side * ARM_Y;
      const p1 = new THREE.Vector3(
        X_KP + vx * ct - vy * st,
        Z_TIE,
        -(side * Y_KP + vx * st + vy * ct)
      );
      obj.position.copy(p0).add(p1).multiplyScalar(0.5);
      const dir = p1.clone().sub(p0).normalize();
      obj.quaternion.setFromUnitVectors(this.c1UnitX, dir);
    };
    updateTieRod("TieRod_L", 1, thL);
    updateTieRod("TieRod_R", -1, thR);

    if (this.c1Parts.Knuckle_L) {
      this.c1Parts.Knuckle_L.position.set(X_KP, 0, -Y_KP);
      this.c1Parts.Knuckle_L.rotation.set(0, thL, 0);
    }
    if (this.c1Parts.Knuckle_R) {
      this.c1Parts.Knuckle_R.position.set(X_KP, 0, Y_KP);
      this.c1Parts.Knuckle_R.rotation.set(0, thR, 0);
    }
    if (this.c1Parts.FrontWheel_L) {
      this.c1Parts.FrontWheel_L.position.set(
        X_KP - SCRUB_R * Math.sin(thL),
        WHEEL_Z,
        -(Y_KP + SCRUB_R * Math.cos(thL))
      );
      this.c1Parts.FrontWheel_L.rotation.set(0, thL, -angFL);
    }
    if (this.c1Parts.FrontWheel_R) {
      this.c1Parts.FrontWheel_R.position.set(
        X_KP + SCRUB_R * Math.sin(thR),
        WHEEL_Z,
        Y_KP + SCRUB_R * Math.cos(thR)
      );
      this.c1Parts.FrontWheel_R.rotation.set(0, thR, -angFR);
    }
    if (this.c1Parts.RearWheel_L) {
      this.c1Parts.RearWheel_L.position.set(0, WHEEL_Z, -HALF_TRACK);
      this.c1Parts.RearWheel_L.rotation.set(0, 0, -angRL);
    }
    if (this.c1Parts.RearWheel_R) {
      this.c1Parts.RearWheel_R.position.set(0, WHEEL_Z, HALF_TRACK);
      this.c1Parts.RearWheel_R.rotation.set(0, 0, -angRR);
    }
    if (this.c1Parts.Pinion_L) {
      this.c1Parts.Pinion_L.position.set(MOTOR_X, MOTOR_Z, -SPUR_Y);
      this.c1Parts.Pinion_L.rotation.set(0, 0, GEAR_RATIO * angRL);
    }
    if (this.c1Parts.Pinion_R) {
      this.c1Parts.Pinion_R.position.set(MOTOR_X, MOTOR_Z, SPUR_Y);
      this.c1Parts.Pinion_R.rotation.set(0, 0, GEAR_RATIO * angRR);
    }
  }

  public faceCameraForFpv(camPos: THREE.Vector3): void {
    for (const s of this.billboardSigns) {
      s.grp.rotation.y = Math.atan2(camPos.x - s.grp.position.x, camPos.z - s.grp.position.z);
    }
  }

  public restoreGlobalSignYaw(): void {
    for (const s of this.billboardSigns) {
      s.grp.rotation.y = s.defaultYaw;
    }
  }

  public setOverlays(opts: {
    showZoneHints: boolean;
    showCenterlines: boolean;
    showGrid: boolean;
    showDemoRoute: boolean;
  }): void {
    this.zoneHintsGroup.visible = opts.showZoneHints;
    this.centerlinesGroup.visible = opts.showCenterlines;
    this.gridGroup.visible = opts.showGrid;
    this.demoRouteLine.visible = opts.showDemoRoute;
  }

  public updateFromFrame(frame: VehicleStateFrame): void {
    this.fogCloudGroup.visible = frame.fog_enabled;
    this.carGroup.position.set(frame.x_3d, frame.bump_heave_m, frame.z_3d);
    this.carGroup.rotation.y = frame.yaw_rad;
    this.carGroup.rotation.z = THREE.MathUtils.degToRad(frame.bump_pitch_deg);
    this.carGroup.rotation.x = THREE.MathUtils.degToRad(frame.bump_roll_deg);
    const flRad = THREE.MathUtils.degToRad(frame.steer_fl_deg ?? frame.steer_deg);
    const frRad = THREE.MathUtils.degToRad(frame.steer_fr_deg ?? frame.steer_deg);
    const phiRad = THREE.MathUtils.degToRad(frame.servo_horn_deg ?? (-frame.steer_deg * (11.435 / 23.79)));
    this.applyC1Pose(
      flRad,
      frRad,
      phiRad,
      frame.wheel_angle_fl_rad ?? 0,
      frame.wheel_angle_fr_rad ?? 0,
      frame.wheel_angle_rl_rad ?? 0,
      frame.wheel_angle_rr_rad ?? 0
    );

    // Update animated crossing pedestrian
    if (this.pedestrianGroup.children.length > 0) {
      this.pedestrianGroup.position.copy(
        arena2dToYup(frame.pedestrian_x_m, frame.pedestrian_y_m, 0.0, this.arenaH)
      );
      const swing = frame.pedestrian_state === "crossing" ? Math.sin(frame.time_s * 14.0) * 0.42 : 0.0;
      this.pedLegL.rotation.z = swing;
      this.pedLegR.rotation.z = -swing;
    }

    // Update 15-beam ToF ray fan lengths & hit colors
    if (frame.tof_ranges_m && frame.tof_ranges_m.length === this.tofLines.length) {
      for (let i = 0; i < this.tofLines.length; i++) {
        const d = frame.tof_ranges_m[i];
        const ang = this.tofAngles[i];
        const line = this.tofLines[i];
        const posAttr = line.geometry.getAttribute("position") as THREE.BufferAttribute;
        posAttr.setXYZ(1, 0.2507 + d * Math.cos(ang), 0.035, -d * Math.sin(ang));
        posAttr.needsUpdate = true;
        const mat = line.material as THREE.LineBasicMaterial;
        if (d < 0.35) {
          mat.color.setHex(0xef4444);
          mat.opacity = 0.92;
        } else if (d < 1.15) {
          mat.color.setHex(0xf97316);
          mat.opacity = 0.85;
        } else {
          mat.color.setHex(0x38bdf8);
          mat.opacity = 0.30;
        }
      }
    }

    if (frame.step === 0) {
      this.trailPoints.length = 0;
    }
    const p3 = new THREE.Vector3(frame.x_3d, 0.008, frame.z_3d);
    if (
      this.trailPoints.length === 0 ||
      this.trailPoints[this.trailPoints.length - 1].distanceToSquared(p3) > 0.00025
    ) {
      this.trailPoints.push(p3);
      if (this.trailPoints.length > 3000) this.trailPoints.shift();
      this.trailLine.geometry.dispose();
      this.trailLine.geometry = new THREE.BufferGeometry().setFromPoints(this.trailPoints);
    }
  }
}
