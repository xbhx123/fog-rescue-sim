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
      start_zone?: {
        x_m: number;
        y_m: number;
        length_m: number;
        width_m: number;
        yaw_rad: number;
      };
      crosswalk?: {
        x_m: number;
        y_m: number;
        yaw_rad: number;
        length_m: number;
        width_m: number;
      };
      traffic_signs?: Array<{
        id: string;
        kind: string;
        x_m: number;
        y_m: number;
        facing: "south" | "west" | "east" | "north";
        label: string;
      }>;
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
    low_mounds?: Array<{
      id: string;
      label?: string;
      x_m: number;
      y_m: number;
      radius_m: number;
      height_m: number;
    }>;
    pedestrians?: Array<{
      id: string;
      label?: string;
      start_x_m: number;
      end_x_m: number;
      y_m: number;
      speed_mps: number;
      radius_m: number;
      trigger_x_max_m: number;
      trigger_y_range_m: [number, number];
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
    low_mound_count?: number;
    pedestrian_count?: number;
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
  pedestrian_x_m: number;
  pedestrian_y_m: number;
  pedestrian_state: "waiting" | "crossing" | "crossed";
  pedestrian_hit: boolean;
  pedestrian_yielded: boolean;
  on_low_mound: boolean;
  tof_min_range_m: number;
  tof_ranges_m: number[];
  yaw_rate_rad_s?: number;
  vx_mps?: number;
  vy_mps?: number;
  slip_angle_deg?: number;
  ax_mps2?: number;
  ay_mps2?: number;
  steer_fl_deg?: number;
  steer_fr_deg?: number;
  servo_horn_deg?: number;
  wheel_angle_fl_rad?: number;
  wheel_angle_fr_rad?: number;
  wheel_angle_rl_rad?: number;
  wheel_angle_rr_rad?: number;
  motor_rpm_l?: number;
  motor_rpm_r?: number;
  motor_current_l_a?: number;
  motor_current_r_a?: number;
  motor_torque_l_nm?: number;
  motor_torque_r_nm?: number;
  wheel_slip_l?: number;
  wheel_slip_r?: number;
  surface_mu?: number;
  friction_usage_pct?: number;
  traction_limited?: boolean;
}

export interface CameraConfig {
  camHeightM: number;
  fovDeg: number;
  pitchDeg: number;
}
