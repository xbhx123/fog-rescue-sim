//! Pure-Rust FRS-1 timing-task hint board encoder & validator (matches backend/tasks/models.py).

use crate::types::TaskStepDef;

pub const TASK_MATRIX_SIZE: usize = 21;
pub const WAIT_DURATIONS: [f64; 4] = [0.5, 1.0, 1.5, 2.0];
pub const SIDE_STOP_DURATION: f64 = 0.8;
pub const BAY_LABELS: [&str; 4] = ["1", "2", "3", "4"];

#[derive(Clone, Debug, Default)]
pub struct ValidationReport {
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
}

impl ValidationReport {
    pub fn is_ok(&self) -> bool {
        self.errors.is_empty()
    }
}

pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

fn step_byte(step: &TaskStepDef) -> u8 {
    match step.action.as_str() {
        "wait" => {
            let dur_idx = if step.duration_s <= 0.0 {
                0
            } else {
                WAIT_DURATIONS
                    .iter()
                    .enumerate()
                    .min_by(|a, b| (a.1 - step.duration_s).abs().total_cmp(&(b.1 - step.duration_s).abs()))
                    .map(|(i, _)| i)
                    .unwrap_or(0)
            };
            dur_idx as u8
        }
        "side_stop" => {
            let bay = if step.target.eq_ignore_ascii_case("B") { 1u8 } else { 0u8 };
            (1u8 << 5) | (bay << 2)
        }
        _ => {
            let bay = BAY_LABELS
                .iter()
                .position(|&b| b == step.target.trim())
                .unwrap_or(3) as u8;
            (2u8 << 5) | (bay << 2)
        }
    }
}

pub fn payload_bytes(board_id: u32, park_mode: &str, steps: &[TaskStepDef]) -> Vec<u8> {
    let count = steps.len().min(6);
    let mode_bit = if park_mode == "reverse" { 1u8 } else { 0u8 };
    let mut raw = Vec::with_capacity(6 + count);
    raw.push(0x46); // 'F'
    raw.push(0x52); // 'R'
    raw.push(0x01); // version 1
    raw.push((board_id & 0xFF) as u8);
    raw.push((mode_bit << 7) | (((count as u8) & 0x07) << 3));
    for step in steps.iter().take(6) {
        raw.push(step_byte(step));
    }
    let crc = crc8(&raw);
    raw.push(crc);
    raw
}

pub fn payload_bits(board_id: u32, park_mode: &str, steps: &[TaskStepDef]) -> Vec<u8> {
    let raw = payload_bytes(board_id, park_mode, steps);
    let mut bits = Vec::with_capacity(raw.len() * 8);
    for byte in raw {
        for i in 0..8 {
            bits.push((byte >> (7 - i)) & 1);
        }
    }
    bits
}

fn fill_finder(matrix: &mut [Vec<u8>], x0: usize, y0: usize) {
    for r in 0..7 {
        for c in 0..7 {
            let border = r == 0 || r == 6 || c == 0 || c == 6;
            let inner = (2..=4).contains(&r) && (2..=4).contains(&c);
            if border || inner {
                matrix[y0 + r][x0 + c] = 1;
            }
        }
    }
}

pub fn plan_to_matrix(board_id: u32, park_mode: &str, steps: &[TaskStepDef]) -> Vec<Vec<u8>> {
    let n = TASK_MATRIX_SIZE;
    let mut m = vec![vec![0u8; n]; n];
    let mut reserved = vec![vec![false; n]; n];

    fill_finder(&mut m, 0, 0);
    fill_finder(&mut m, n - 7, 0);
    fill_finder(&mut m, 0, n - 7);

    for y in 0..9 {
        for x in 0..9 {
            reserved[y][x] = true;
        }
        for x in (n - 8)..n {
            reserved[y][x] = true;
        }
    }
    for y in (n - 8)..n {
        for x in 0..9 {
            reserved[y][x] = true;
        }
    }
    for x in 8..(n - 8) {
        m[6][x] = if x % 2 == 0 { 1 } else { 0 };
    }
    for y in 8..(n - 8) {
        m[y][6] = if y % 2 == 0 { 1 } else { 0 };
    }

    let bits = payload_bits(board_id, park_mode, steps);
    let mut idx = 0usize;
    for y in 0..n {
        for x in 0..n {
            if reserved[y][x] || y == 6 || x == 6 {
                continue;
            }
            if idx < bits.len() {
                m[y][x] = bits[idx];
                idx += 1;
            }
        }
    }
    m
}

pub fn describe_steps(park_mode: &str, steps: &[TaskStepDef]) -> String {
    if steps.is_empty() {
        return "空任务".into();
    }
    let mode_text = if park_mode == "reverse" { "倒车入" } else { "正向入" };
    steps
        .iter()
        .map(|s| match s.action.as_str() {
            "wait" => format!("等待 {:.1}s", s.duration_s),
            "side_stop" => format!("{} 侧停", s.target.to_uppercase()),
            _ => format!("{mode_text} {} 号位", s.target),
        })
        .collect::<Vec<_>>()
        .join(" → ")
}

pub fn validate_steps(board_id: u32, park_mode: &str, steps: &[TaskStepDef]) -> ValidationReport {
    let mut report = ValidationReport::default();
    if board_id > 255 {
        report.errors.push("提示板 ID 必须在 0~255（0x00~0xFF）之间".into());
    }
    if park_mode != "forward" && park_mode != "reverse" {
        report.errors.push("入库方向必须为正向 (forward) 或倒车 (reverse)".into());
    }
    if steps.is_empty() {
        report.errors.push("至少需要 1 个任务步骤".into());
    } else if steps.len() > 6 {
        report.errors.push("FRS-1 协议最多支持 6 个步骤".into());
    }

    let mut side_stops = 0usize;
    let mut final_bays = 0usize;
    for (i, step) in steps.iter().enumerate() {
        match step.action.as_str() {
            "wait" => {
                if !WAIT_DURATIONS.iter().any(|&d| (d - step.duration_s).abs() < 1e-3) {
                    report.errors.push(format!("第 {} 步等待时长须为 0.5 / 1.0 / 1.5 / 2.0 秒", i + 1));
                }
            }
            "side_stop" => {
                side_stops += 1;
                let t = step.target.to_uppercase();
                if t != "A" && t != "B" {
                    report.errors.push(format!("第 {} 步侧车位必须为 A 或 B", i + 1));
                }
            }
            "final_bay" => {
                final_bays += 1;
                if !BAY_LABELS.contains(&step.target.as_str()) {
                    report.errors.push(format!("第 {} 步目标车位必须为 1 / 2 / 3 / 4", i + 1));
                }
            }
            other => {
                report.errors.push(format!("第 {} 步动作未知: {other}", i + 1));
            }
        }
    }

    if !steps.is_empty() {
        if final_bays == 0 {
            report.warnings.push("未包含「最终入库」步骤：账本不会判定停入终库完成。".into());
        } else if final_bays > 1 {
            report.warnings.push("包含多个「最终入库」步骤：内置规划器仅执行最后一个目标车位。".into());
        }
        if side_stops > 1 {
            report.warnings.push("包含多个「侧车位停」步骤：内置规划器仅执行首个侧停任务，后续步骤需自定义算法支持。".into());
        }
        if let Some(last) = steps.last() {
            if last.action != "final_bay" && final_bays > 0 {
                report.warnings.push("建议将「最终入库」放在最后一步以符合常规任务顺序。".into());
            }
        }
    }
    report
}

pub fn format_hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(" ")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(action: &str, target: &str, duration_s: f64) -> TaskStepDef {
        TaskStepDef { action: action.into(), target: target.into(), duration_s }
    }

    #[test]
    fn payload_matches_python_frs1_spec() {
        let forward = vec![step("wait", "", 1.0), step("final_bay", "4", 0.0)];
        let bytes_f = payload_bytes(0x21, "forward", &forward);
        // Header: FR, ver 1, board_id 0x21, (mode 0 << 7) | (2 << 3) = 0x10
        assert_eq!(&bytes_f[..5], &[0x46, 0x52, 0x01, 0x21, 0x10]);
        // Step 0: wait 1.0s (idx 1) = 0x01; Step 1: final_bay 4 (idx 3) = (2<<5)|(3<<2) = 0x4C
        assert_eq!(&bytes_f[5..7], &[0x01, 0x4C]);
        assert_eq!(bytes_f[7], crc8(&bytes_f[..7]));

        let reverse = vec![step("wait", "", 1.0), step("final_bay", "4", 0.0)];
        let bytes_r = payload_bytes(0x42, "reverse", &reverse);
        assert_eq!(&bytes_r[..5], &[0x46, 0x52, 0x01, 0x42, 0x90]);

        let side_b = vec![
            step("wait", "", 1.0),
            step("side_stop", "B", 0.8),
            step("final_bay", "2", 0.0),
        ];
        let bytes_sb = payload_bytes(0x35, "forward", &side_b);
        assert_eq!(bytes_sb[4], 0x18); // 3 << 3
        assert_eq!(bytes_sb[5..8], [0x01, 0x24, 0x44]); // wait 1.0, side_stop B, final_bay 2

        let m = plan_to_matrix(0x21, "forward", &forward);
        assert_eq!(m.len(), TASK_MATRIX_SIZE);
        assert!(m.iter().all(|row| row.len() == TASK_MATRIX_SIZE));
        assert_eq!(m[0][..7], [1, 1, 1, 1, 1, 1, 1]);
        assert_eq!(m[1][..7], [1, 0, 0, 0, 0, 0, 1]);
        assert_eq!(m[3][3], 1);
        assert_ne!(m, plan_to_matrix(0x42, "reverse", &reverse));
    }

    #[test]
    fn validator_checks_errors_and_warnings() {
        assert!(!validate_steps(0, "forward", &[]).is_ok());
        assert!(!validate_steps(256, "forward", &[step("final_bay", "1", 0.0)]).is_ok());
        assert!(!validate_steps(1, "forward", &[step("wait", "", 0.7)]).is_ok());
        let warn_only = validate_steps(1, "forward", &[step("wait", "", 1.0)]);
        assert!(warn_only.is_ok());
        assert!(!warn_only.warnings.is_empty());
        let clean = validate_steps(1, "reverse", &[step("wait", "", 1.5), step("side_stop", "A", 0.8), step("final_bay", "3", 0.0)]);
        assert!(clean.is_ok());
        assert!(clean.warnings.is_empty());
    }
}
