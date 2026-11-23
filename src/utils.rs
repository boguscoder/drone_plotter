use drone_consts::telemetry::Mode;

pub fn load_app_icon() -> eframe::egui::IconData {
    eframe::icon_data::from_png_bytes(include_bytes!("../assets/icon.png"))
        .expect("invalid icon PNG")
}

pub fn mode_to_labels(mode: Mode) -> Vec<&'static str> {
    match mode {
        Mode::None => Vec::new(),
        Mode::Imu => {
            vec!["gyr(x)", "gyr(y)", "gyr(z)", "acc(x)", "acc(y)", "acc(z)"]
        }
        Mode::Rc => vec![
            "Roll",
            "Pitch",
            "Throttle",
            "Yaw",
            "Kp Gain",
            "Kd Gain",
            "Arming",
            "Bbox Record",
            "Bbox Flush",
        ],
        Mode::Attitude => vec!["roll", "pitch", "yaw"],
        Mode::Pid => vec!["roll", "pitch", "yaw", "roll_i", "pitch_i", "yaw_i"],
        Mode::Mix | Mode::Dshot => vec![
            "M1(Front Right)",
            "M2(Back Left)",
            "M3(Front Left)",
            "M4(Back Right)",
        ],
    }
}
