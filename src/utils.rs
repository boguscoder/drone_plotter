use drone_consts::telemetry::Mode;

pub fn load_app_icon() -> eframe::egui::IconData {
    eframe::icon_data::from_png_bytes(include_bytes!("../assets/icon.png"))
        .expect("invalid icon PNG")
}

pub fn mode_to_labels(mode: Mode) -> Vec<&'static str> {
    mode.labels().to_vec()
}
