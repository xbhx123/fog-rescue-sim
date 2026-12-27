//! Wire contracts mirrored from the Python backend (extra fields are ignored).

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct FogObstacleState {
    pub id: String,
    pub label: String,
    pub x_m: f64,
    pub y_m: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub radius_m: f64,
    pub height_m: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Frame {
    pub step: u64,
    pub running: bool,
    pub time_s: f64,
    pub agent_id: String,
    pub target_bay: String,
    pub spawn_id: String,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
    pub x_3d: f64,
    pub y_3d: f64,
    pub z_3d: f64,
    pub v_mps: f64,
    pub steer_deg: f64,
    pub obb_2d: Vec<(f64, f64)>,
    pub in_bounds: bool,
    pub current_zone: String,
    pub active_road_id: String,
    pub demo_stage: String,
    pub demo_progress_pct: f64,
    pub dwell_status: String,
    pub dwell_remaining_s: f64,
    pub fog_alpha: f64,
    pub fog_enabled: bool,
    pub obstacle_hit: bool,
    pub min_obstacle_clearance_m: f64,
    pub on_bumpy_road: bool,
    pub on_low_mound: bool,
    pub pedestrian_x_m: f64,
    pub pedestrian_y_m: f64,
    pub pedestrian_state: String,
    pub pedestrian_hit: bool,
    pub pedestrian_yielded: bool,
    pub traction_limited: bool,
    pub surface_mu: f64,
    pub friction_usage_pct: f64,
    pub motor_current_l_a: f64,
    pub motor_current_r_a: f64,
    pub motor_rpm_l: f64,
    pub motor_rpm_r: f64,
    pub motor_torque_l_nm: f64,
    pub motor_torque_r_nm: f64,
    pub wheel_slip_l: f64,
    pub wheel_slip_r: f64,
    pub yaw_rate_rad_s: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub slip_angle_deg: f64,
    pub ax_mps2: f64,
    pub ay_mps2: f64,
    pub steer_fl_deg: f64,
    pub steer_fr_deg: f64,
    pub servo_horn_deg: f64,
    pub wheel_angle_fl_rad: f64,
    pub wheel_angle_fr_rad: f64,
    pub wheel_angle_rl_rad: f64,
    pub wheel_angle_rr_rad: f64,
    pub bump_heave_m: f64,
    pub bump_pitch_deg: f64,
    pub bump_roll_deg: f64,
    pub tof_min_range_m: f64,
    pub tof_ranges_m: Vec<f64>,
    pub fog_seed: u32,
    pub fog_obstacles: Vec<FogObstacleState>,
    pub bay_seed: u32,
    pub bay_numbers: Vec<String>,
    pub post_hit: bool,
    pub min_post_clearance_m: f64,
    pub wheels_off_road: u32,
    pub off_road_excursion_m: f64,
    pub park_obb_inside_pct: f64,
    pub park_heading_err_deg: f64,
    pub referee_verdict: String,
    pub referee_violations: u32,
    pub referee_warnings: u32,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Arena {
    pub surface_color: String,
    pub sky_color: String,
    pub inner_width_m: f64,
    pub inner_height_m: f64,
    pub yellow_border_width_m: f64,
    pub outer_width_m: f64,
    pub outer_height_m: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RoadPoint {
    pub x: f64,
    pub y: f64,
    pub lx: f64,
    pub ly: f64,
    pub rx: f64,
    pub ry: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Road {
    pub id: String,
    pub kind: String,
    pub width_m: f64,
    pub border_width_m: f64,
    pub points: Vec<RoadPoint>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Bay {
    pub id: String,
    pub label: String,
    pub x0_m: f64,
    pub x1_m: f64,
    pub y0_m: f64,
    pub y1_m: f64,
    pub x_open_m: f64,
    pub y_open_m: f64,
    pub center_x_m: f64,
    pub center_y_m: f64,
    pub width_m: f64,
    pub depth_m: f64,
    pub sign_y_m: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Marker {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
    pub width_m: f64,
    pub length_m: f64,
    pub kind: String,
    pub facing: String,
    pub label: String,
    pub id: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Bounds {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
    pub length_m: f64,
    pub width_m: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Markings {
    pub arrows: Vec<Marker>,
    pub fog_gates: Vec<Marker>,
    pub start_finish: Option<Bounds>,
    pub start_zone: Option<Bounds>,
    pub crosswalk: Option<Bounds>,
    pub traffic_signs: Vec<Marker>,
    pub sign_markers: Vec<Marker>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Obstacle {
    pub x_m: f64,
    pub y_m: f64,
    pub radius_m: f64,
    pub height_m: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct BumpyZone {
    pub x_m: f64,
    pub y_m: f64,
    pub length_m: f64,
    pub width_m: f64,
    pub yaw_rad: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct ZoneHint {
    pub id: String,
    pub rect_m: [f64; 4],
    pub color: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct ParkingMeta {
    pub sign_y_m: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct SideBaysMeta {
    pub sign_pos_m: Option<[f64; 2]>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct SpawnPoint {
    pub id: String,
    pub label: String,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Track {
    pub track_id: String,
    pub title: String,
    pub arena: Arena,
    pub roads: Vec<Road>,
    pub parking_bays: Vec<Bay>,
    pub parking_meta: ParkingMeta,
    pub side_bays: Vec<Bay>,
    pub side_bays_meta: SideBaysMeta,
    pub markings: Markings,
    pub fog_obstacles: Vec<Obstacle>,
    pub bumpy_zones: Vec<BumpyZone>,
    pub low_mounds: Vec<Obstacle>,
    pub zone_hints: Vec<ZoneHint>,
    pub spawn_points: Vec<SpawnPoint>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RoutePoint {
    pub x: f64,
    pub y: f64,
    pub stage: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct TrackPayload {
    pub track: Track,
    pub demo_route: Vec<RoutePoint>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct BuildSpec {
    pub kind: String,
    pub source_dir: String,
    pub target: Option<String>,
    pub build_type: String,
    pub args: Vec<String>,
    pub artifact: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct RunSpec {
    pub program: String,
    pub args: Vec<String>,
    pub cwd: String,
    pub env: std::collections::BTreeMap<String, String>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct NodeSummary {
    pub id: String,
    pub name: String,
    pub role: String,
    pub folder: String,
    pub builtin: bool,
    pub build: BuildSpec,
    pub run: RunSpec,
    pub has_artifact: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct Catalog {
    pub control: Vec<NodeSummary>,
    pub algorithm: Vec<NodeSummary>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct BuildJobView {
    pub id: String,
    pub node_id: String,
    pub node_name: String,
    pub status: String,
    pub command: Vec<String>,
    pub exit_code: Option<i32>,
    pub error: Option<String>,
    pub log_count: usize,
    pub artifact: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct BuildLogResponse {
    pub since: usize,
    pub next: usize,
    pub lines: Vec<String>,
    pub job: BuildJobView,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RunStatus {
    pub status: String,
    pub run_id: Option<String>,
    pub control: Option<String>,
    pub algorithm: Option<String>,
    pub error: Option<String>,
    pub ports: std::collections::BTreeMap<String, i64>,
    pub log_count: usize,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RunLogResponse {
    pub since: usize,
    pub next: usize,
    pub lines: Vec<String>,
    pub status: RunStatus,
}

#[derive(Clone, Debug, Serialize)]
pub struct NodeRegistrationInput {
    pub name: String,
    pub role: String,
    pub folder: String,
    pub build: BuildSpec,
    pub run: RunSpec,
}

#[derive(Clone, Debug, Serialize)]
pub struct RunRequest {
    pub control: String,
    pub algorithm: String,
}


#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct TaskStepDef {
    pub action: String,
    pub target: String,
    pub duration_s: f64,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct TaskPlanDef {
    pub board_id: u32,
    pub park_mode: String,
    pub steps: Vec<TaskStepDef>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct TaskStepState {
    pub action: String,
    pub target: String,
    pub duration_s: f64,
    pub state: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct TaskLedgerStatus {
    pub step_index: usize,
    pub total: usize,
    pub done: bool,
    pub step_elapsed_s: f64,
    pub steps: Vec<TaskStepState>,
    pub violations: Vec<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct TaskCurrent {
    pub preset: String,
    pub label: String,
    pub builtin: bool,
    pub plan: TaskPlanDef,
    pub matrix: Vec<Vec<u8>>,
    pub ledger: TaskLedgerStatus,
    pub stop_box: Vec<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct TaskPresetItem {
    pub name: String,
    pub label: String,
    pub builtin: bool,
    pub plan: TaskPlanDef,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct TaskPresetsResponse {
    pub presets: Vec<TaskPresetItem>,
}

#[derive(Clone, Debug, Serialize)]
pub struct TaskStepInput {
    pub action: String,
    pub target: String,
    pub duration_s: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct TaskCustomRequest {
    pub board_id: u32,
    pub park_mode: String,
    pub steps: Vec<TaskStepInput>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub save_name: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize, Serialize)]
#[serde(default)]
pub struct PhysicsParams {
    pub length_m: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub wheelbase_m: f64,
    pub track_width_m: f64,
    pub mass_kg: f64,
    pub mu_track: f64,
    pub mu_offroad: f64,
    pub mu_bumpy: f64,
    pub mu_mound: f64,
    pub battery_v: f64,
    pub gear_ratio: f64,
    pub max_motor_current_a: f64,
    pub max_steer_deg: f64,
    pub diff_mode: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct PhysicsDerived {
    pub min_turn_radius_m: f64,
    pub max_wheel_torque_nm: f64,
    pub max_drive_force_n: f64,
    pub no_load_top_speed_mps: f64,
    pub static_front_load_n: f64,
    pub static_rear_load_n: f64,
    pub max_lateral_accel_mps2: f64,
    pub footprint_compliant_30x30: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct PhysicsConfigResponse {
    pub params: PhysicsParams,
    pub derived: PhysicsDerived,
}

#[derive(Clone, Debug, Serialize)]
pub struct PhysicsUpdateRequest {
    pub length_m: f64,
    pub width_m: f64,
    pub wheelbase_m: f64,
    pub track_width_m: f64,
    pub mass_kg: f64,
    pub mu_track: f64,
    pub mu_offroad: f64,
    pub mu_bumpy: f64,
    pub mu_mound: f64,
    pub battery_v: f64,
    pub gear_ratio: f64,
    pub max_motor_current_a: f64,
    pub max_steer_deg: f64,
    pub diff_mode: String,
}

impl From<&PhysicsParams> for PhysicsUpdateRequest {
    fn from(p: &PhysicsParams) -> Self {
        Self {
            length_m: p.length_m,
            width_m: p.width_m,
            wheelbase_m: p.wheelbase_m,
            track_width_m: p.track_width_m,
            mass_kg: p.mass_kg,
            mu_track: p.mu_track,
            mu_offroad: p.mu_offroad,
            mu_bumpy: p.mu_bumpy,
            mu_mound: p.mu_mound,
            battery_v: p.battery_v,
            gear_ratio: p.gear_ratio,
            max_motor_current_a: p.max_motor_current_a,
            max_steer_deg: p.max_steer_deg,
            diff_mode: if p.diff_mode.is_empty() { "ackermann_ediff".into() } else { p.diff_mode.clone() },
        }
    }
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct HilCtrlStatus {
    pub peer_connected: bool,
    pub rx_packets: u64,
    pub tx_packets: u64,
    pub crc_errors: u64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct HilFpvStatus {
    pub delay_ms: f64,
    pub buffered_frames: usize,
    pub rx_frames: u64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct HilCameraStatus {
    pub enabled: bool,
    pub port: Option<u16>,
    pub clients: usize,
    pub tx_frames: u64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct HilReplayStatus {
    pub enabled: bool,
    pub path: String,
    pub frame_count: u64,
    pub error: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct HilInputLogStatus {
    pub enabled: bool,
    pub root: String,
    pub events: u64,
    pub sensors: u64,
    pub camera: u64,
    pub actuators: u64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct HilStatusResponse {
    pub agent_id: String,
    pub udp_port: Option<u16>,
    pub algo_v1_active: bool,
    pub ctrl: HilCtrlStatus,
    pub fpv: HilFpvStatus,
    pub a_camera: HilCameraStatus,
    pub fpv_replay: HilReplayStatus,
    pub a_input_log: HilInputLogStatus,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct ScenarioConfig {
    pub fog_seed: u32,
    pub bay_seed: u32,
    pub fog_seed_lock: Option<u32>,
    pub bay_seed_lock: Option<u32>,
    pub fog_obs_static: bool,
    pub time_scale: f64,
}

impl Default for ScenarioConfig {
    fn default() -> Self {
        Self {
            fog_seed: 0,
            bay_seed: 0,
            fog_seed_lock: None,
            bay_seed_lock: None,
            fog_obs_static: false,
            time_scale: 1.0,
        }
    }
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct ScenarioUpdateRequest {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fog_seed_lock: Option<Option<u32>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bay_seed_lock: Option<Option<u32>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fog_obs_static: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub time_scale: Option<f64>,
    pub apply_reset: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct QrScheduleEntryView {
    pub label: String,
    pub duration_s: f64,
    pub plan: TaskPlanDef,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct QrBoardView {
    pub slot: usize,
    pub id: String,
    pub name: String,
    pub enabled: bool,
    pub primary: bool,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
    pub schedule_mode: String,
    pub loop_timeline: bool,
    pub entries: Vec<QrScheduleEntryView>,
    pub active_index: usize,
    pub active_label: String,
    pub active_plan: TaskPlanDef,
    pub active_matrix: Vec<Vec<u8>>,
    pub active_hex: String,
    pub next_switch_in_s: Option<f64>,
    pub entry_summaries: Vec<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct QrBoardsState {
    pub revision: u64,
    pub sim_time_s: f64,
    pub round_index: u32,
    pub boards: Vec<QrBoardView>,
}

#[derive(Clone, Debug, Serialize)]
pub struct QrPlanInput {
    pub board_id: u32,
    pub park_mode: String,
    pub steps: Vec<TaskStepInput>,
}

#[derive(Clone, Debug, Serialize)]
pub struct QrScheduleEntryInput {
    pub label: String,
    pub duration_s: f64,
    pub plan: QrPlanInput,
}

#[derive(Clone, Debug, Serialize)]
pub struct QrBoardInput {
    pub id: String,
    pub name: String,
    pub enabled: bool,
    pub primary: bool,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
    pub schedule_mode: String,
    pub loop_timeline: bool,
    pub entries: Vec<QrScheduleEntryInput>,
    pub active_index: usize,
}

#[derive(Clone, Debug, Serialize)]
pub struct QrBoardsUpdateRequest {
    pub boards: Vec<QrBoardInput>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeSectorSplit {
    pub code: String,
    pub label: String,
    pub entered_at_s: Option<f64>,
    pub split_s: Option<f64>,
    pub visited: bool,
    pub skipped: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeChecklistItem {
    pub id: String,
    pub label: String,
    pub status: String,
    pub detail: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereePedestrianMetrics {
    pub status: String,
    pub hits: u32,
    pub stopped_before_crosswalk: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeCollisionMetrics {
    pub fog_hits: u32,
    pub fog_near_misses: u32,
    pub fog_contact_time_s: f64,
    pub min_fog_clearance_m: f64,
    pub post_hits: u32,
    pub post_contact_time_s: f64,
    pub min_post_clearance_m: f64,
    pub hit_post_ids: Vec<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeTrackMetrics {
    pub arena_oob_events: u32,
    pub arena_oob_time_s: f64,
    pub off_road_events: u32,
    pub off_road_time_s: f64,
    pub wheel_off_road_time_s: f64,
    pub max_excursion_m: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeParkingMetrics {
    pub bay_label: Option<String>,
    pub expected_bay: String,
    pub bay_correct: Option<bool>,
    pub actual_park_mode: Option<String>,
    pub expected_park_mode: Option<String>,
    pub park_mode_ok: Option<bool>,
    pub task_applicable: bool,
    pub obb_inside_pct: f64,
    pub all_corners_in_bay: bool,
    pub max_protrusion_mm: f64,
    pub center_offset_x_mm: f64,
    pub center_offset_y_mm: f64,
    pub heading_error_deg: f64,
    pub dwell_status: String,
    pub bay_rect: Option<[f64; 4]>,
    pub obb_2d: Vec<[f64; 2]>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeEvent {
    pub seq: u64,
    pub sim_time_s: f64,
    pub wall_time_s: f64,
    pub wall_ts_iso: String,
    pub step: u64,
    pub code: String,
    pub severity: String,
    pub message: String,
    pub pose: Vec<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeReport {
    pub profile: String,
    pub agent_id: String,
    pub target_bay: String,
    pub spawn_id: String,
    pub partial_run: bool,
    pub verdict: String,
    pub violation_count: u32,
    pub warning_count: u32,
    pub sim_time_s: f64,
    pub wall_time_s: f64,
    pub vehicle_spec_ok: bool,
    pub sectors_visited: usize,
    pub sectors_total: usize,
    pub sectors: Vec<RefereeSectorSplit>,
    pub pedestrian: RefereePedestrianMetrics,
    pub collisions: RefereeCollisionMetrics,
    pub track: RefereeTrackMetrics,
    pub parking: RefereeParkingMetrics,
    pub checklist: Vec<RefereeChecklistItem>,
    pub events: Vec<RefereeEvent>,
    pub auto_pause_on_violation: bool,
    pub last_auto_pause_reason: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct RefereeExportResponse {
    pub path: String,
    pub report: RefereeReport,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(default)]
pub struct VisionDebug {
    pub active: bool,
    pub agent_id: String,
    pub state: String,
    pub stage_cn: String,
    pub yaw_deg: f64,
    pub dist_m: f64,
    pub v_cmd: f64,
    pub steer_cmd_deg: f64,
    pub target_bay: String,
    pub park_mode: String,
    pub hint_applied: bool,
    pub seen_digits: Vec<i32>,
    pub decoded_boards_log: Vec<String>,
    pub fog_lat_m: f64,
    pub fog_lat_target_m: f64,
    pub has_frame: bool,
    pub lane_valid: bool,
    pub lane_error: f64,
    pub near_valid: bool,
    pub near_left_edge: f64,
    pub near_right_edge: f64,
    pub mid_valid: bool,
    pub mid_lane_error: f64,
    pub far_valid: bool,
    pub far_left_edge: f64,
    pub far_right_edge: f64,
    pub curvature_preview: f64,
    pub in_fog: bool,
    pub fog_score: f64,
    pub ped_detected: bool,
    pub ped_orange_ratio: f64,
    pub ped_cx: f64,
    pub crosswalk_detected: bool,
    pub red_sign_seen: bool,
    pub bay_sign_right: bool,
    pub bay_sign_rx: f64,
    pub bay_digit: i32,
    pub bay_digit_score: f64,
    pub bay_sign_width: f64,
    pub hint_detected: bool,
    pub hint_decoded: bool,
    pub hint_board_id: u32,
    pub hint_park_mode: String,
    pub tof_min_m: f64,
    pub tof_left_m: f64,
    pub tof_center_m: f64,
    pub tof_right_m: f64,
}
