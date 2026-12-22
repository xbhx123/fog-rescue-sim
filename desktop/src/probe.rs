//! Automatic folder probing and placeholder command preview for the node wizard.

use std::path::Path;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ProbeSuggestion {
    pub build_kind: String,
    pub source_dir: String,
    pub target: String,
    pub artifact: String,
    pub cmake_args: String,
    pub program: String,
    pub args: String,
    pub cwd: String,
    pub env: Vec<(String, String)>,
    pub summary: String,
}

fn parse_cmake_executable(text: &str) -> Option<String> {
    let lower = text.to_ascii_lowercase();
    let idx = lower.find("add_executable(")?;
    let rest = &text[idx + "add_executable(".len()..];
    let end = rest.find(')')?;
    let inside = &rest[..end];
    let target = inside.split_whitespace().next()?.trim();
    if target.is_empty() || target.starts_with('$') {
        None
    } else {
        Some(target.to_string())
    }
}

pub fn probe_folder(path: &Path, role: &str) -> ProbeSuggestion {
    let cmake_root = path.join("CMakeLists.txt");
    let cmake_sub = path.join("embedded/ctrl_rtos/CMakeLists.txt");
    if role == "control" {
        if cmake_root.is_file() {
            let text = std::fs::read_to_string(&cmake_root).unwrap_or_default();
            let target = parse_cmake_executable(&text).unwrap_or_default();
            let artifact = target.clone();
            return ProbeSuggestion {
                build_kind: "cmake".into(),
                source_dir: ".".into(),
                target: target.clone(),
                artifact,
                cmake_args: "-DTARGET_PORT=SIM".into(),
                program: "{artifact}".into(),
                args: "--sim-host {sim_host} --sim-port {sim_udp_port} --link {link_listen_url}".into(),
                cwd: ".".into(),
                env: Vec::new(),
                summary: if target.is_empty() {
                    "检测到 CMakeLists.txt，已预填 CMake 构建模板（请补充目标名与产物路径）。".into()
                } else {
                    format!("检测到 CMake 目标「{target}」，已自动填充构建与运行参数。")
                },
            };
        }
        if cmake_sub.is_file() {
            let text = std::fs::read_to_string(&cmake_sub).unwrap_or_default();
            let target = parse_cmake_executable(&text).unwrap_or_else(|| "ctrl_rtos_sim".into());
            return ProbeSuggestion {
                build_kind: "cmake".into(),
                source_dir: "embedded/ctrl_rtos".into(),
                target: target.clone(),
                artifact: target.clone(),
                cmake_args: String::new(),
                program: "{artifact}".into(),
                args: "--sim-host {sim_host} --sim-port {sim_udp_port} --link {link_listen_url}".into(),
                cwd: ".".into(),
                env: Vec::new(),
                summary: format!("检测到 embedded/ctrl_rtos CMake 工程（目标 {target}）。"),
            };
        }
        return ProbeSuggestion {
            build_kind: "none".into(),
            source_dir: ".".into(),
            target: String::new(),
            artifact: String::new(),
            cmake_args: String::new(),
            program: "{folder}/ctrl_node".into(),
            args: "--sim-host {sim_host} --sim-port {sim_udp_port} --link {link_listen_url}".into(),
            cwd: ".".into(),
            env: Vec::new(),
            summary: "未检测到 CMakeLists.txt，已按免构建可执行文件模板填充。".into(),
        };
    }

    // Algorithm role heuristics
    if path.join("embedded/algo_linux/runner.py").is_file() {
        return ProbeSuggestion {
            build_kind: "none".into(),
            source_dir: ".".into(),
            target: String::new(),
            artifact: String::new(),
            cmake_args: String::new(),
            program: "{python}".into(),
            args: "-m embedded.algo_linux.runner --link {link_url} --camera {camera_url}".into(),
            cwd: ".".into(),
            env: vec![("PYTHONPATH".into(), "{folder}".into())],
            summary: "检测到 embedded.algo_linux.runner 模块。".into(),
        };
    }
    for entry in ["runner.py", "main.py", "app.py"] {
        if path.join(entry).is_file() {
            return ProbeSuggestion {
                build_kind: "none".into(),
                source_dir: ".".into(),
                target: String::new(),
                artifact: String::new(),
                cmake_args: String::new(),
                program: "{python}".into(),
                args: format!("{entry} --link {{link_url}} --camera {{camera_url}}"),
                cwd: ".".into(),
                env: vec![("PYTHONPATH".into(), "{folder}".into())],
                summary: format!("检测到 Python 入口 {entry}，已自动填充启动命令。"),
            };
        }
    }
    if path.join("pyproject.toml").is_file() {
        return ProbeSuggestion {
            build_kind: "none".into(),
            source_dir: ".".into(),
            target: String::new(),
            artifact: String::new(),
            cmake_args: String::new(),
            program: "{python}".into(),
            args: "-m my_algo --link {link_url} --camera {camera_url}".into(),
            cwd: ".".into(),
            env: vec![("PYTHONPATH".into(), "{folder}".into())],
            summary: "检测到 pyproject.toml，请将 my_algo 替换为实际模块名。".into(),
        };
    }
    if cmake_root.is_file() {
        let text = std::fs::read_to_string(&cmake_root).unwrap_or_default();
        let target = parse_cmake_executable(&text).unwrap_or_default();
        return ProbeSuggestion {
            build_kind: "cmake".into(),
            source_dir: ".".into(),
            target: target.clone(),
            artifact: target.clone(),
            cmake_args: String::new(),
            program: "{artifact}".into(),
            args: "--link {link_url} --camera {camera_url}".into(),
            cwd: ".".into(),
            env: Vec::new(),
            summary: format!("检测到 C++ 算法工程（CMake 目标：{target}）。"),
        };
    }
    ProbeSuggestion {
        build_kind: "none".into(),
        source_dir: ".".into(),
        target: String::new(),
        artifact: String::new(),
        cmake_args: String::new(),
        program: "{python}".into(),
        args: "-m my_algo --link {link_url} --camera {camera_url}".into(),
        cwd: ".".into(),
        env: vec![("PYTHONPATH".into(), "{folder}".into())],
        summary: "未识别到常见入口，已填充默认 Python 算法模板。".into(),
    }
}

pub fn preview_command(folder: &str, program: &str, args: &str, artifact: &str) -> String {
    let f = if folder.trim().is_empty() { "<folder>" } else { folder.trim() };
    let art = if artifact.trim().is_empty() { "<build_artifact>" } else { artifact.trim() };
    let expand = |s: &str| -> String {
        s.replace("{sim_host}", "127.0.0.1")
            .replace("{sim_udp_port}", "9001")
            .replace("{link_port}", "9100")
            .replace("{link_url}", "tcp://127.0.0.1:9100")
            .replace("{link_listen_url}", "tcp://127.0.0.1:9100")
            .replace("{camera_port}", "9200")
            .replace("{camera_url}", "a-tcp://127.0.0.1:9200")
            .replace("{folder}", f)
            .replace("{artifact}", art)
            .replace("{python}", "python3")
    };
    let prog = expand(program.trim());
    let arg_str = args
        .split_whitespace()
        .map(expand)
        .collect::<Vec<_>>()
        .join(" ");
    if arg_str.is_empty() {
        prog
    } else {
        format!("{prog} {arg_str}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probes_cmake_control_and_python_algorithm() {
        let base = std::env::temp_dir().join(format!("fog_probe_test_{}", uuid::Uuid::new_v4().simple()));
        let ctrl = base.join("ctrl");
        let algo = base.join("algo");
        std::fs::create_dir_all(&ctrl).unwrap();
        std::fs::create_dir_all(&algo).unwrap();
        std::fs::write(
            ctrl.join("CMakeLists.txt"),
            "cmake_minimum_required(VERSION 3.16)\nadd_executable(my_ctrl main.c)\n",
        )
        .unwrap();
        std::fs::write(algo.join("runner.py"), "print('hi')\n").unwrap();

        let cs = probe_folder(&ctrl, "control");
        assert_eq!(cs.build_kind, "cmake");
        assert_eq!(cs.target, "my_ctrl");
        assert_eq!(cs.artifact, "my_ctrl");

        let al = probe_folder(&algo, "algorithm");
        assert_eq!(al.build_kind, "none");
        assert_eq!(al.program, "{python}");
        assert!(al.args.contains("runner.py"));

        let cmd = preview_command("/tmp/proj", "{artifact}", "--link {link_listen_url}", "my_ctrl");
        assert_eq!(cmd, "my_ctrl --link tcp://127.0.0.1:9100");
        let _ = std::fs::remove_dir_all(&base);
    }
}
