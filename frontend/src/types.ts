export interface RoadPoint {
  s: number;
  x: number;
  y: number;
  heading: number;
  curvature: number;
  lx: number;
  ly: number;
  rx: number;
  ry: number;
}

export interface RoadDef {
  id: string;
  label: string;
  kind: string;
  width_m: number;
  border_width_m: number;
  closed: boolean;
  length_m: number;
  points: RoadPoint[];
}

export interface ParkingBay {
  id: string;
  label: string;
  x0_m: number;
  x1_m: number;
  y0_m: number;
  y1_m: number;
  y_open_m: number;
  sign_y_m?: number;
  center_x_m: number;
  center_y_m: number;
  width_m: number;
  depth_m: number;
}

export interface SideBay {
  id: string;
  label: string;
  x0_m: number;
  x1_m: number;
  y0_m: number;
  y1_m: number;
  x_open_m: number;
  center_x_m: number;
  center_y_m: number;
  width_m: number;
  depth_m: number;
}

export interface ZoneHint {
  id: string;
  label: string;
  rect_m: [number, number, number, number];
  color: string;
}

export interface SpawnPoint {
  id: string;
  label: string;
  x_m: number;
  y_m: number;
  yaw_rad: number;
}

export interface DemoRoutePt {
  s: number;
  x: number;
  y: number;
  stage: string;
}

export interface TrackPayload {
  track: {
    track_id: string;
    title: string;
    arena: {
      surface_color: string;
      sky_color: string;
      inner_width_m: number;
      inner_height_m: number;
      yellow_border_width_m: number;
      outer_width_m: number;
      outer_height_m: number;
    };
    roads: RoadDef[];
    parking_bays: ParkingBay[];
    parking_meta: {
      border_width_m: number;
      divider_width_m: number;
      sign_y_m?: number;
    };
    side_bays?: SideBay[];
    side_bays_meta?: {
      border_width_m?: number;
      divider_width_m?: number;
      sign_pos_m?: [number, number];
    };
    markings: {
      arrows: Array<{ x_m: number; y_m: number; yaw_rad: number }>;
      fog_gates?: Array<{ x_m: number; y_m: number; width_m: number; yaw_rad: number; label: string }>;
      start_finish?: {
        x_m: number;
        y_m: number;
        yaw_rad: number;
        length_m: number;
        width_m: number;
      };
      crosswalk?: {
        x_m: number;
        y_m: number;
        yaw_rad: number;
        length_m: number;
        width_m: number;
      };
      sign_markers?: Array<{
        id: string;
        kind: string;
        x_m: number;
        y_m: number;
        yaw_rad?: number;
        label: string;
      }>;
    };
    fog_obstacles?: Array<{
      id: string;
      label?: string;
      x_m: number;
      y_m: number;
      radius_m: number;
      height_m: number;
    }>;
    bumpy_zones?: Array<{
      id: string;
      label?: string;
      x_m: number;
      y_m: number;
      length_m: number;
      width_m: number;
      yaw_rad?: number;
    }>;
    disc_beacons?: Array<{
      id: string;
      x_m: number;
      y_m: number;
      radius_m: number;
      height_m: number;
    }>;
    zone_hints: ZoneHint[];
    spawn_points: SpawnPoint[];
  };
  validation: {
    valid: boolean;
    errors: string[];
    outer_envelope_m: Record<string, number>;
    min_road_width_m: number;
    min_curve_radius_m: number | null;
    bay_count: number;
    side_bay_count?: number;
    fog_obstacle_count?: number;
    bumpy_zone_count?: number;
    disc_beacon_count?: number;
  };
  demo_route?: DemoRoutePt[];
}

export interface AgentMeta {
  agent_id: string;
  display_name: string;
  description: string;
}

export interface VehicleStateFrame {
  step: number;
  running: boolean;
  time_s: number;
  agent_id: string;
  target_bay: string;
  spawn_id: string;
  x_m: number;
  y_m: number;
  yaw_rad: number;
  x_3d: number;
  y_3d: number;
  z_3d: number;
  v_mps: number;
  steer_deg: number;
  obb_2d: [number, number][];
  in_bounds: boolean;
  current_zone: string;
  active_road_id: string;
  demo_stage: string;
  demo_progress_pct: number;
  dwell_status: "none" | "counting" | "completed";
  dwell_remaining_s: number;
  fog_alpha: number;
  fog_enabled: boolean;
  obstacle_hit: boolean;
  min_obstacle_clearance_m: number;
  on_bumpy_road: boolean;
  bump_pitch_deg: number;
  bump_roll_deg: number;
  bump_heave_m: number;
}

export interface CameraConfig {
  camHeightM: number;
  fovDeg: number;
  pitchDeg: number;
}
