//! Persisted desktop workbench UI preferences (`~/.local/share/fog-rescue-desktop/ui_state.json`).

use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

fn legacy_layout_version() -> u8 {
    0
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum DrawerTab {
    #[default]
    Monitor,
    Dynamics,
    Nodes,
    Scenario,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ViewportLayout {
    #[default]
    Split,
    GlobalFocus,
    FpvFocus,
}

fn default_true() -> bool {
    true
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct OverlayPrefs {
    pub route: bool,
    pub trail: bool,
    pub tof: bool,
    pub zones: bool,
    pub obb: bool,
    #[serde(default = "default_true")]
    pub vision_hud: bool,
}

impl Default for OverlayPrefs {
    fn default() -> Self {
        Self {
            route: true,
            trail: true,
            tof: true,
            zones: false,
            obb: false,
            vision_hud: true,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct UiPrefs {
    #[serde(default = "legacy_layout_version")]
    pub layout_version: u8,
    pub drawer_open: bool,
    pub active_drawer: DrawerTab,
    pub show_logs: bool,
    pub viewport_layout: ViewportLayout,
    pub global_split: f32,
    pub overlays: OverlayPrefs,
    pub selected_control: String,
    pub selected_algorithm: String,
}

impl Default for UiPrefs {
    fn default() -> Self {
        Self {
            layout_version: 2,
            drawer_open: true,
            active_drawer: DrawerTab::Monitor,
            show_logs: false,
            viewport_layout: ViewportLayout::Split,
            global_split: 0.55,
            overlays: OverlayPrefs::default(),
            selected_control: "builtin:control".into(),
            selected_algorithm: "builtin:algorithm".into(),
        }
    }
}

impl UiPrefs {
    pub fn default_path() -> PathBuf {
        #[cfg(windows)]
        {
            std::env::var_os("LOCALAPPDATA")
                .or_else(|| std::env::var_os("APPDATA"))
                .or_else(|| std::env::var_os("USERPROFILE"))
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from("."))
                .join("fog-rescue-desktop")
                .join("ui_state.json")
        }
        #[cfg(not(windows))]
        {
            std::env::var_os("XDG_DATA_HOME")
                .map(PathBuf::from)
                .unwrap_or_else(|| PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".local/share"))
                .join("fog-rescue-desktop")
                .join("ui_state.json")
        }
    }

    pub fn load_from(path: &Path) -> Self {
        let Ok(raw) = std::fs::read_to_string(path) else {
            return Self::default();
        };
        let mut prefs: Self = serde_json::from_str(&raw).unwrap_or_default();
        if prefs.layout_version < 2 {
            prefs.drawer_open = true;
            prefs.active_drawer = DrawerTab::Monitor;
            prefs.show_logs = false;
            prefs.layout_version = 2;
        }
        prefs.global_split = prefs.global_split.clamp(0.25, 0.80);
        prefs
    }

    pub fn load() -> Self {
        Self::load_from(&Self::default_path())
    }

    pub fn save_to(&self, path: &Path) {
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let Ok(json) = serde_json::to_string_pretty(self) else {
            return;
        };
        let tmp = path.with_extension("json.tmp");
        if std::fs::write(&tmp, json).is_ok() {
            let _ = std::fs::rename(&tmp, path);
        }
    }

    pub fn save(&self) {
        self.save_to(&Self::default_path());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ui_prefs_round_trip_and_clamp() {
        let p = std::env::temp_dir().join(format!("fog_prefs_{}.json", uuid::Uuid::new_v4().simple()));
        let prefs = UiPrefs {
            drawer_open: false,
            active_drawer: DrawerTab::Nodes,
            show_logs: true,
            global_split: 0.99,
            viewport_layout: ViewportLayout::FpvFocus,
            overlays: OverlayPrefs { zones: true, obb: true, ..Default::default() },
            selected_control: "node-1".into(),
            selected_algorithm: "builtin:algorithm_v2".into(),
            ..Default::default()
        };
        prefs.save_to(&p);
        let loaded = UiPrefs::load_from(&p);
        assert_eq!(loaded.layout_version, 2);
        assert!(!loaded.drawer_open);
        assert_eq!(loaded.active_drawer, DrawerTab::Nodes);
        assert!(loaded.show_logs);
        assert!((loaded.global_split - 0.80).abs() < 1e-5);
        assert_eq!(loaded.viewport_layout, ViewportLayout::FpvFocus);
        assert!(loaded.overlays.zones && loaded.overlays.obb && loaded.overlays.vision_hud);
        assert!(OverlayPrefs::default().vision_hud);
        assert_eq!(loaded.selected_algorithm, "builtin:algorithm_v2");
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn ui_prefs_migrates_v1_json() {
        let p = std::env::temp_dir().join(format!("fog_prefs_v1_{}.json", uuid::Uuid::new_v4().simple()));
        let legacy = r#"{
  "show_left": true,
  "show_right": true,
  "show_logs": true,
  "viewport_layout": "GlobalFocus",
  "global_split": 0.62,
  "overlays": { "route": false, "trail": true, "tof": true, "zones": true, "obb": false },
  "selected_control": "ctrl-x",
  "selected_algorithm": "builtin:algorithm_v2"
}"#;
        std::fs::write(&p, legacy).unwrap();
        let loaded = UiPrefs::load_from(&p);
        assert_eq!(loaded.layout_version, 2);
        assert!(loaded.drawer_open);
        assert_eq!(loaded.active_drawer, DrawerTab::Monitor);
        assert!(!loaded.show_logs);
        assert_eq!(loaded.viewport_layout, ViewportLayout::GlobalFocus);
        assert!((loaded.global_split - 0.62).abs() < 1e-5);
        assert!(!loaded.overlays.route && loaded.overlays.zones);
        assert_eq!(loaded.selected_control, "ctrl-x");
        assert_eq!(loaded.selected_algorithm, "builtin:algorithm_v2");
        let _ = std::fs::remove_file(&p);
    }
}
