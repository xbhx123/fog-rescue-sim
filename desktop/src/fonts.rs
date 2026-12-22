//! System CJK and monospace font discovery shared by the UI and the procedural texture atlas.

pub fn load_cjk_font() -> Option<Vec<u8>> {
    let candidates = [
        "/usr/share/fonts/adobe-source-han-sans/SourceHanSansCN-Regular.otf",
        "/usr/share/fonts/opentype/source-han-sans/SourceHanSansCN-Regular.otf",
        "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/wenquanyi/wqy-zenhei/wqy-zenhei.ttc",
    ];
    candidates.iter().find_map(|path| std::fs::read(path).ok())
}

pub fn load_mono_font() -> Option<Vec<u8>> {
    let candidates = [
        "/usr/share/fonts/TTF/JetBrainsMonoNerdFont-Regular.ttf",
        "/usr/share/fonts/TTF/JetBrainsMonoNL-Medium.ttf",
        "/usr/share/fonts/TTF/JetBrainsMono-Regular.ttf",
        "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
    ];
    candidates.iter().find_map(|path| std::fs::read(path).ok())
}
