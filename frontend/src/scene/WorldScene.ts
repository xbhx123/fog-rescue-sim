import * as THREE from "three";
import { arena2dToYup } from "../coords";
import type { FrameState, ScenePayload } from "../types";

export const LAYER_SHARED_AR = 0;
export const LAYER_REFEREE_ONLY = 1;
export const LAYER_PHONE_TOP_CAR = 2;

function setLayerRecursive(obj: THREE.Object3D, layer: number): void {
  obj.layers.set(layer);
  obj.traverse((child) => {
    child.layers.set(layer);
  });
}

export class WorldScene {
  public readonly scene = new THREE.Scene();
  private readonly arenaH: number;
  private readonly refCarGroup = new THREE.Group();
  private readonly phoneCarGroup = new THREE.Group();
  private readonly frontLeftWheel = new THREE.Group();
  private readonly frontRightWheel = new THREE.Group();
  private readonly tofLines: THREE.Line[] = [];
  private readonly dynamicMeshes = new Map<number, THREE.Object3D>();
  private readonly trailPoints: THREE.Vector3[] = [];
  private readonly trailLine: THREE.Line;
  private readonly fogWireGroup = new THREE.Group();

  constructor(payload: ScenePayload) {
    const arena = payload.scene.arena;
    const arenaW = arena.inner_width_m;
    this.arenaH = arena.inner_height_m;

    this.scene.background = new THREE.Color(0x0b1120);

    // Ambient + directional lighting
    const hemi = new THREE.HemisphereLight(0xf8fafc, 0x334155, 1.05);
    this.scene.add(hemi);
    const dir = new THREE.DirectionalLight(0xffffff, 0.85);
    dir.position.set(2.5, 4.0, 2.2);
    this.scene.add(dir);

    this.buildArenaAndRoad(payload, arenaW, this.arenaH);
    this.buildTraversableTerrain(payload);
    this.buildTaskPlaceholders(payload);
    this.buildPhysicalRefereeObjects(payload);
    this.buildCars();

    // ToF rays (Layer 1)
    for (let i = 0; i < 15; i++) {
      const geo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(),
        new THREE.Vector3(),
      ]);
      const mat = new THREE.LineBasicMaterial({ color: 0x34d399 });
      const line = new THREE.Line(geo, mat);
      line.layers.set(LAYER_REFEREE_ONLY);
      this.tofLines.push(line);
      this.scene.add(line);
    }

    // Trajectory trail (Layer 1)
    const trailGeo = new THREE.BufferGeometry();
    const trailMat = new THREE.LineBasicMaterial({ color: 0x10b981 });
    this.trailLine = new THREE.Line(trailGeo, trailMat);
    this.trailLine.layers.set(LAYER_REFEREE_ONLY);
    this.scene.add(this.trailLine);
  }

  private buildArenaAndRoad(payload: ScenePayload, arenaW: number, arenaH: number): void {
    // Yellow outer tape (3.30 x 2.50 m)
    const yellowGeo = new THREE.BoxGeometry(
      payload.scene.arena.outer_width_m,
      0.004,
      payload.scene.arena.outer_height_m
    );
    const yellowMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.7 });
    const yellowMesh = new THREE.Mesh(yellowGeo, yellowMat);
    yellowMesh.position.set(arenaW / 2, -0.003, arenaH / 2);
    setLayerRecursive(yellowMesh, LAYER_SHARED_AR);
    this.scene.add(yellowMesh);

    // Blue arena floor (3.20 x 2.40 m)
    const blueGeo = new THREE.PlaneGeometry(arenaW, arenaH);
    blueGeo.rotateX(-Math.PI / 2);
    const blueMat = new THREE.MeshStandardMaterial({ color: 0x1e40af, roughness: 0.85 });
    const blueMesh = new THREE.Mesh(blueGeo, blueMat);
    blueMesh.position.set(arenaW / 2, 0.0, arenaH / 2);
    setLayerRecursive(blueMesh, LAYER_SHARED_AR);
    this.scene.add(blueMesh);

    // Virtual road ribbon + black border lines
    const pts = payload.centerline;
    const hw = payload.scene.virtual_road.road_width_m / 2;
    const positions: number[] = [];
    const innerLinePts: THREE.Vector3[] = [];
    const outerLinePts: THREE.Vector3[] = [];
    const centerLinePts: THREE.Vector3[] = [];

    for (let i = 0; i < pts.length - 1; i++) {
      const a = pts[i];
      const b = pts[i + 1];
      const nax = -Math.sin(a.heading);
      const nay = Math.cos(a.heading);
      const nbx = -Math.sin(b.heading);
      const nby = Math.cos(b.heading);

      const aIn = arena2dToYup(a.x + hw * nax, a.y + hw * nay, 0.002, arenaH);
      const aOut = arena2dToYup(a.x - hw * nax, a.y - hw * nay, 0.002, arenaH);
      const bIn = arena2dToYup(b.x + hw * nbx, b.y + hw * nby, 0.002, arenaH);
      const bOut = arena2dToYup(b.x - hw * nbx, b.y - hw * nby, 0.002, arenaH);

      positions.push(
        aIn.x, aIn.y, aIn.z,
        aOut.x, aOut.y, aOut.z,
        bOut.x, bOut.y, bOut.z,
        aIn.x, aIn.y, aIn.z,
        bOut.x, bOut.y, bOut.z,
        bIn.x, bIn.y, bIn.z
      );
      innerLinePts.push(new THREE.Vector3(aIn.x, 0.0035, aIn.z));
      outerLinePts.push(new THREE.Vector3(aOut.x, 0.0035, aOut.z));
      if (i % 6 === 0) {
        centerLinePts.push(arena2dToYup(a.x, a.y, 0.0035, arenaH));
      }
    }

    const roadGeo = new THREE.BufferGeometry();
    roadGeo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    roadGeo.computeVertexNormals();
    const roadMat = new THREE.MeshStandardMaterial({
      color: 0xf8fafc,
      roughness: 0.75,
      side: THREE.DoubleSide,
    });
    const roadMesh = new THREE.Mesh(roadGeo, roadMat);
    setLayerRecursive(roadMesh, LAYER_SHARED_AR);
    this.scene.add(roadMesh);

    const blackMat = new THREE.LineBasicMaterial({ color: 0x0f172a });
    const innerLoop = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(innerLinePts), blackMat);
    const outerLoop = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(outerLinePts), blackMat);
    setLayerRecursive(innerLoop, LAYER_SHARED_AR);
    setLayerRecursive(outerLoop, LAYER_SHARED_AR);
    this.scene.add(innerLoop, outerLoop);

    const dashMat = new THREE.LineBasicMaterial({ color: 0x94a3b8 });
    const centerLoop = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(centerLinePts), dashMat);
    setLayerRecursive(centerLoop, LAYER_SHARED_AR);
    this.scene.add(centerLoop);
  }

  private buildTraversableTerrain(payload: ScenePayload): void {
    for (const tr of payload.scene.traversable_terrain) {
      if (tr.kind === "low_mound" && tr.x_m !== undefined && tr.y_m !== undefined && tr.radius_m) {
        const geo = new THREE.CylinderGeometry(tr.radius_m * 0.45, tr.radius_m, tr.height_m || 0.015, 24);
        const mat = new THREE.MeshStandardMaterial({
          color: 0x38bdf8,
          transparent: true,
          opacity: 0.72,
        });
        const mesh = new THREE.Mesh(geo, mat);
        const p = arena2dToYup(tr.x_m, tr.y_m, (tr.height_m || 0.015) / 2, this.arenaH);
        mesh.position.copy(p);
        setLayerRecursive(mesh, LAYER_SHARED_AR);
        this.scene.add(mesh);
      } else if (tr.kind === "mesh_patch" && tr.rect_m) {
        const [x0, y0, x1, y1] = tr.rect_m;
        const w = x1 - x0;
        const h = y1 - y0;
        const plane = new THREE.Mesh(
          new THREE.PlaneGeometry(w, h),
          new THREE.MeshBasicMaterial({ color: 0x06b6d4, transparent: true, opacity: 0.35, side: THREE.DoubleSide })
        );
        plane.rotation.x = -Math.PI / 2;
        const p = arena2dToYup((x0 + x1) / 2, (y0 + y1) / 2, 0.004, this.arenaH);
        plane.position.copy(p);
        setLayerRecursive(plane, LAYER_SHARED_AR);
        this.scene.add(plane);
      }
    }
  }

  private buildTaskPlaceholders(payload: ScenePayload): void {
    const cw = payload.scene.task_placeholders.crosswalk_and_pedestrian.crosswalk_rect_m;
    const cwW = cw[2] - cw[0];
    const cwH = cw[3] - cw[1];
    for (let i = 0; i < 4; i++) {
      const stripe = new THREE.Mesh(
        new THREE.PlaneGeometry(cwW, cwH / 7),
        new THREE.MeshBasicMaterial({ color: 0x334155, side: THREE.DoubleSide })
      );
      stripe.rotation.x = -Math.PI / 2;
      const sy = cw[1] + ((i * 2 + 1) / 8) * cwH;
      stripe.position.copy(arena2dToYup((cw[0] + cw[2]) / 2, sy, 0.004, this.arenaH));
      setLayerRecursive(stripe, LAYER_SHARED_AR);
      this.scene.add(stripe);
    }

    const dw = payload.scene.task_placeholders.dwell_zone.rect_m;
    const dwPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(dw[2] - dw[0], dw[3] - dw[1]),
      new THREE.MeshBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.22, side: THREE.DoubleSide })
    );
    dwPlane.rotation.x = -Math.PI / 2;
    dwPlane.position.copy(arena2dToYup((dw[0] + dw[2]) / 2, (dw[1] + dw[3]) / 2, 0.003, this.arenaH));
    setLayerRecursive(dwPlane, LAYER_SHARED_AR);
    this.scene.add(dwPlane);
  }

  private buildPhysicalRefereeObjects(payload: ScenePayload): void {
    // Physical cylinders (ONLY visible on Referee Layer 1!)
    for (const obs of payload.scene.physical_obstacles) {
      const geo = new THREE.CylinderGeometry(obs.radius_m, obs.radius_m, obs.height_m, 24);
      const mat = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.45 });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.copy(arena2dToYup(obs.x_m, obs.y_m, obs.height_m / 2, this.arenaH));
      setLayerRecursive(mesh, LAYER_REFEREE_ONLY);
      this.scene.add(mesh);

      // White stripe ring for visibility
      const ring = new THREE.Mesh(
        new THREE.CylinderGeometry(obs.radius_m + 0.002, obs.radius_m + 0.002, 0.04, 24),
        new THREE.MeshBasicMaterial({ color: 0xffffff })
      );
      ring.position.copy(arena2dToYup(obs.x_m, obs.y_m, obs.height_m * 0.6, this.arenaH));
      setLayerRecursive(ring, LAYER_REFEREE_ONLY);
      this.scene.add(ring);
    }

    // Fog zone wireframe indicator on Referee Layer 1
    for (const fz of payload.scene.fog_zones) {
      const [ox0, oy0, ox1, oy1] = fz.outer_rect_m;
      const [cx0, cy0, cx1, cy1] = fz.core_rect_m;
      const outerBox = new THREE.Box3Helper(
        new THREE.Box3(
          arena2dToYup(ox0, oy1, 0.0, this.arenaH),
          arena2dToYup(ox1, oy0, 0.24, this.arenaH)
        ),
        0x94a3b8
      );
      const coreBox = new THREE.Box3Helper(
        new THREE.Box3(
          arena2dToYup(cx0, cy1, 0.0, this.arenaH),
          arena2dToYup(cx1, cy0, 0.22, this.arenaH)
        ),
        0xffffff
      );
      this.fogWireGroup.add(outerBox, coreBox);
    }
    setLayerRecursive(this.fogWireGroup, LAYER_REFEREE_ONLY);
    this.scene.add(this.fogWireGroup);
  }

  private createCarMesh(colorHex: number): THREE.Group {
    const g = new THREE.Group();
    // Chassis centered at rear axle: length 0.28 m (-0.05..+0.23), width 0.22 m
    const body = new THREE.Mesh(
      new THREE.BoxGeometry(0.28, 0.055, 0.20),
      new THREE.MeshStandardMaterial({ color: colorHex, roughness: 0.4 })
    );
    body.position.set(0.09, 0.045, 0);
    g.add(body);

    // Roof marker plate at y=0.145m (<= 0.15m rule)
    const mast = new THREE.Mesh(
      new THREE.CylinderGeometry(0.008, 0.008, 0.08, 8),
      new THREE.MeshStandardMaterial({ color: 0x94a3b8 })
    );
    mast.position.set(0.07, 0.105, 0);
    g.add(mast);

    const irBoard = new THREE.Mesh(
      new THREE.BoxGeometry(0.08, 0.006, 0.08),
      new THREE.MeshStandardMaterial({ color: 0x0f172a, emissive: 0xef4444, emissiveIntensity: 0.35 })
    );
    irBoard.position.set(0.07, 0.145, 0);
    g.add(irBoard);

    return g;
  }

  private buildCars(): void {
    const refMesh = this.createCarMesh(0x10b981);
    const wheelGeo = new THREE.CylinderGeometry(0.028, 0.028, 0.02, 16);
    wheelGeo.rotateX(Math.PI / 2);
    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x0f172a });

    const rl = new THREE.Mesh(wheelGeo, wheelMat);
    rl.position.set(0.0, 0.028, -0.105);
    const rr = new THREE.Mesh(wheelGeo, wheelMat);
    rr.position.set(0.0, 0.028, 0.105);
    refMesh.add(rl, rr);

    const flWheel = new THREE.Mesh(wheelGeo, wheelMat);
    this.frontLeftWheel.position.set(0.18, 0.028, -0.105);
    this.frontLeftWheel.add(flWheel);
    const frWheel = new THREE.Mesh(wheelGeo, wheelMat);
    this.frontRightWheel.position.set(0.18, 0.028, 0.105);
    this.frontRightWheel.add(frWheel);
    refMesh.add(this.frontLeftWheel, this.frontRightWheel);

    this.refCarGroup.add(refMesh);
    setLayerRecursive(this.refCarGroup, LAYER_REFEREE_ONLY);
    this.scene.add(this.refCarGroup);

    const phoneMesh = this.createCarMesh(0x22c55e);
    this.phoneCarGroup.add(phoneMesh);
    setLayerRecursive(this.phoneCarGroup, LAYER_PHONE_TOP_CAR);
    this.scene.add(this.phoneCarGroup);
  }

  private syncDynamicObjects(frame: FrameState): void {
    for (const dobj of frame.dynamic_objects) {
      let mesh = this.dynamicMeshes.get(dobj.id);
      if (!mesh) {
        if (dobj.kind === "pedestrian") {
          const ped = new THREE.Group();
          const torso = new THREE.Mesh(
            new THREE.CylinderGeometry(0.032, 0.038, 0.14, 14),
            new THREE.MeshStandardMaterial({ color: 0xf59e0b })
          );
          torso.position.y = 0.07;
          const head = new THREE.Mesh(
            new THREE.SphereGeometry(0.028, 12, 12),
            new THREE.MeshStandardMaterial({ color: 0xfef3c7 })
          );
          head.position.y = 0.165;
          ped.add(torso, head);
          mesh = ped;
        } else if (dobj.kind === "arch") {
          const arch = new THREE.Group();
          const pillarMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b });
          const leftP = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.24, 0.03), pillarMat);
          leftP.position.set(0, 0.12, -0.26);
          const rightP = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.24, 0.03), pillarMat);
          rightP.position.set(0, 0.12, 0.26);
          const topBar = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.035, 0.56), pillarMat);
          topBar.position.set(0, 0.24, 0);
          arch.add(leftP, rightP, topBar);
          mesh = arch;
        } else {
          const sign = new THREE.Group();
          const post = new THREE.Mesh(
            new THREE.CylinderGeometry(0.008, 0.008, 0.12, 8),
            new THREE.MeshStandardMaterial({ color: 0x64748b })
          );
          post.position.y = 0.06;
          const boardColor = dobj.kind === "sign_red" ? 0xef4444 : 0x1e293b;
          const board = new THREE.Mesh(
            new THREE.BoxGeometry(0.015, 0.08, 0.08),
            new THREE.MeshStandardMaterial({ color: boardColor })
          );
          board.position.y = 0.13;
          sign.add(post, board);
          mesh = sign;
        }
        setLayerRecursive(mesh, LAYER_SHARED_AR);
        this.dynamicMeshes.set(dobj.id, mesh);
        this.scene.add(mesh);
      }
      mesh.position.set(dobj.x_3d, 0.0, dobj.z_3d);
      mesh.rotation.y = dobj.yaw_rad;
    }
  }

  public updateFromFrame(frame: FrameState): void {
    this.fogWireGroup.visible = frame.config.fog_enabled;

    this.refCarGroup.position.set(frame.x_3d, 0.0, frame.z_3d);
    this.refCarGroup.rotation.y = frame.yaw_rad;
    const steerRad = THREE.MathUtils.degToRad(frame.steer_deg);
    this.frontLeftWheel.rotation.y = steerRad;
    this.frontRightWheel.rotation.y = steerRad;

    this.phoneCarGroup.position.set(frame.display_x_3d, 0.0, frame.display_z_3d);
    this.phoneCarGroup.rotation.y = frame.display_yaw_rad;

    // Update ToF beams
    const origin = arena2dToYup(frame.sensor_origin_2d[0], frame.sensor_origin_2d[1], 0.045, this.arenaH);
    for (let i = 0; i < this.tofLines.length; i++) {
      const line = this.tofLines[i];
      if (i < frame.tof_readings.length) {
        const r = frame.tof_readings[i];
        const end = arena2dToYup(r.hit_point_2d[0], r.hit_point_2d[1], 0.045, this.arenaH);
        line.geometry.setFromPoints([origin, end]);
        (line.material as THREE.LineBasicMaterial).color.setHex(r.hit ? 0xef4444 : 0x34d399);
        line.visible = true;
      } else {
        line.visible = false;
      }
    }

    // Update trajectory trail
    if (frame.step === 0) {
      this.trailPoints.length = 0;
    }
    const p3 = new THREE.Vector3(frame.x_3d, 0.008, frame.z_3d);
    if (
      this.trailPoints.length === 0 ||
      this.trailPoints[this.trailPoints.length - 1].distanceToSquared(p3) > 0.0002
    ) {
      this.trailPoints.push(p3);
      if (this.trailPoints.length > 2000) this.trailPoints.shift();
      this.trailLine.geometry.setFromPoints(this.trailPoints);
    }

    this.syncDynamicObjects(frame);
  }
}
