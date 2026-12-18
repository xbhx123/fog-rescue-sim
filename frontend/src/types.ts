export interface ToFReading {
  angle_local_rad: number;
  distance_m: number;
  hit: boolean;
  hit_point_2d: [number, number];
}

export interface DynamicObjectSnapshot {
  id: number;
  name: string;
  kind: string;
  x_m: number;
  y_m: number;
  height_m: number;
  x_3d: number;
  y_3d: number;
  z_3d: number;
  yaw_rad: number;
  radius_m: number;
  active: boolean;
}

export interface FactualEvent {
  event_type: string;
  referee_time_s: number;
  display_time_s: number;
  detail: Record<string, unknown>;
}

export interface FrameState {
  step: number;
  running: boolean;
  agent_id: string;
  referee_time_s: number;
  display_time_s: number;
  x_m: number;
  y_m: number;
  yaw_rad: number;
  x_3d: number;
  y_3d: number;
  z_3d: number;
  v_mps: number;
  steer_deg: number;
  obb_2d: [number, number][];
  display_x_m: number;
  display_y_m: number;
  display_yaw_rad: number;
  display_x_3d: number;
  display_y_3d: number;
  display_z_3d: number;
  display_fog_alpha: number;
  display_visual_confidence: number;
  fog_alpha: number;
  visual_confidence: number;
  min_front_tof_m: number;
  min_cylinder_clearance_m: number;
  in_bounds: boolean;
  imu_vibration_g: number;
  ctrl_state: string;
  sensor_origin_2d: [number, number];
  tof_readings: ToFReading[];
  dynamic_objects: DynamicObjectSnapshot[];
  official_score: number | null;
  config: {
    display_delay_ms: number;
    screen_degradation: boolean;
    layout_mode: "portrait" | "landscape";
    fog_enabled: boolean;
  };
  metrics: Record<string, unknown>;
  events: FactualEvent[];
}

export interface CenterlinePt {
  s: number;
  x: number;
  y: number;
  heading: number;
  curvature: number;
}

export interface ScenePayload {
  scene: {
    scene_id: string;
    arena: {
      inner_width_m: number;
      inner_height_m: number;
      yellow_border_width_m: number;
      outer_width_m: number;
      outer_height_m: number;
    };
    virtual_road: {
      road_width_m: number;
    };
    fog_zones: Array<{
      id: string;
      outer_rect_m: [number, number, number, number];
      core_rect_m: [number, number, number, number];
    }>;
    physical_obstacles: Array<{
      id: string;
      kind: string;
      x_m: number;
      y_m: number;
      radius_m: number;
      height_m: number;
    }>;
    traversable_terrain: Array<{
      id: string;
      kind: string;
      x_m?: number;
      y_m?: number;
      radius_m?: number;
      height_m?: number;
      rect_m?: [number, number, number, number];
    }>;
    task_placeholders: {
      start_zone: { rect_m: [number, number, number, number] };
      crosswalk_and_pedestrian: { crosswalk_rect_m: [number, number, number, number] };
      dwell_zone: { rect_m: [number, number, number, number] };
    };
  };
  centerline: CenterlinePt[];
}

export interface AgentMeta {
  agent_id: string;
  display_name: string;
  description: string;
}
