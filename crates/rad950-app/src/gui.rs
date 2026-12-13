//! Native cross-platform desktop GUI (`eframe` / `egui`) for RAD950.

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use eframe::egui;
use rad950_node::alert::{play_alert_tone, AlertTone};
use rad950_node::audio::list_audio_devices;
use rad950_node::config::{generate_station_name, SavedConfig};
use rad950_node::engine::{parse_call_and_suffix, parse_grid, AutoAnswer, Band, DigitalMode, OpMode};
use rad950_node::runner::{format_utc_hms, trigger_full_log_sync, NeededTag, SharedNodeState, SlotPhase};
use rad950_node::wspr::WsprDuty;

use crate::assistant::{
    apply_changes_to_draft, describe_changes, render_markdown, AssistantPanel, ProposalState,
};
use crate::waterfall::WaterfallWidget;

pub fn run_gui(
    state: Arc<Mutex<SharedNodeState>>,
    saved_cfg: SavedConfig,
    config_path: PathBuf,
) -> Result<(), String> {
    #[cfg(windows)]
    let wgpu_options = {
        use eframe::egui_wgpu::{WgpuConfiguration, WgpuSetup, WgpuSetupCreateNew};
        use eframe::wgpu::{Backend, DeviceType};
        WgpuConfiguration {
            wgpu_setup: WgpuSetup::CreateNew(WgpuSetupCreateNew {
                native_adapter_selector: Some(Arc::new(|adapters, surface| {
                    let rank = |a: &eframe::wgpu::Adapter| -> (u8, u8) {
                        let info = a.get_info();
                        let dev_rank = match info.device_type {
                            DeviceType::DiscreteGpu => 0,
                            DeviceType::IntegratedGpu => 1,
                            DeviceType::VirtualGpu => 2,
                            DeviceType::Cpu => 3, // Microsoft Basic Render Driver (WARP)
                            DeviceType::Other => 4,
                        };
                        let backend_rank = match info.backend {
                            Backend::Dx12 => 0,
                            Backend::Vulkan => 1,
                            Backend::Gl => 2,
                            _ => 3,
                        };
                        (dev_rank, backend_rank)
                    };
                    adapters
                        .iter()
                        .filter(|a| surface.map_or(true, |s| a.is_surface_supported(s)))
                        .min_by_key(|a| rank(a))
                        .cloned()
                        .ok_or_else(|| {
                            format!(
                                "no surface-compatible wgpu adapter among {} enumerated",
                                adapters.len()
                            )
                        })
                })),
                ..Default::default()
            }),
            ..Default::default()
        }
    };

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1140.0, 820.0])
            .with_min_inner_size([860.0, 620.0])
            .with_icon(Arc::new(build_app_icon()))
            .with_title(format!("RAD-950 v{} — Weak-Signal 4-FSK Transceiver", env!("CARGO_PKG_VERSION"))),
        #[cfg(windows)]
        wgpu_options,
        ..Default::default()
    };
    eframe::run_native(
        "RAD950",
        options,
        Box::new(move |cc| {
            apply_theme(&cc.egui_ctx);
            Ok(Box::new(Rad950Gui::new(state, saved_cfg, config_path)))
        }),
    )
    .map_err(|e| format!("GUI error: {e}"))
}

/// Generate a crisp 64×64 RGBA app icon matching the rad950.org 4-FSK ascending bars mark.
fn build_app_icon() -> egui::IconData {
    let sz = 64usize;
    let mut rgba = vec![0u8; sz * sz * 4];
    let set_px = |buf: &mut [u8], x: usize, y: usize, c: [u8; 4]| {
        if x < sz && y < sz {
            let i = (y * sz + x) * 4;
            buf[i..i + 4].copy_from_slice(&c);
        }
    };

    // Rounded dark-navy square background (#0a162c) with subtle border (#264473)
    let r = 12.0f32;
    for y in 0..sz {
        for x in 0..sz {
            let fx = x as f32 + 0.5;
            let fy = y as f32 + 0.5;
            let dx = (r - fx).max(0.0).max(fx - (sz as f32 - r));
            let dy = (r - fy).max(0.0).max(fy - (sz as f32 - r));
            let dist = (dx * dx + dy * dy).sqrt();
            if dist <= r {
                let border = dist > r - 2.0 || x < 2 || x >= sz - 2 || y < 2 || y >= sz - 2;
                let col = if border { [38, 68, 115, 255] } else { [10, 22, 44, 255] };
                set_px(&mut rgba, x, y, col);
            }
        }
    }

    // 4 ascending 4-FSK bars (matching rad950.org SVG: #737373 -> #a3a3a3 -> #d4d4d4 -> #ffffff)
    let bars: [(usize, usize, usize, [u8; 4]); 4] = [
        (11, 37, 16, [120, 140, 168, 255]),
        (22, 29, 24, [160, 182, 210, 255]),
        (33, 20, 33, [205, 222, 242, 255]),
        (44, 11, 42, [255, 255, 255, 255]),
    ];
    for (bx, by, bh, col) in bars {
        for y in by..(by + bh).min(sz - 10) {
            for x in bx..(bx + 8) {
                set_px(&mut rgba, x, y, col);
            }
        }
    }

    egui::IconData {
        rgba,
        width: sz as u32,
        height: sz as u32,
    }
}

/// Paint the rad950.org 4-FSK ascending-bars brand mark + `RAD950` wordmark.
fn paint_brand_logo(ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        let (rect, _) = ui.allocate_exact_size(egui::vec2(20.0, 20.0), egui::Sense::hover());
        let p = ui.painter_at(rect);
        let sx = rect.width() / 24.0;
        let sy = rect.height() / 24.0;
        let bars: [(f32, f32, f32, egui::Color32); 4] = [
            (2.0, 14.0, 8.0, egui::Color32::from_rgb(115, 130, 152)),
            (7.5, 10.0, 12.0, egui::Color32::from_rgb(163, 178, 198)),
            (13.0, 6.0, 16.0, egui::Color32::from_rgb(212, 222, 236)),
            (18.5, 2.0, 20.0, egui::Color32::WHITE),
        ];
        for (x, y, h, col) in bars {
            let r = egui::Rect::from_min_size(
                egui::pos2(rect.left() + x * sx, rect.top() + y * sy),
                egui::vec2(3.6 * sx, h * sy),
            );
            p.rect_filled(r, 1.0, col);
        }

        ui.spacing_mut().item_spacing.x = 0.0;
        ui.label(
            egui::RichText::new("RAD")
                .size(18.0)
                .color(egui::Color32::from_rgb(180, 196, 218)),
        );
        ui.label(
            egui::RichText::new("950")
                .size(18.0)
                .strong()
                .color(egui::Color32::WHITE),
        );
    });
}

fn apply_theme(ctx: &egui::Context) {
    ctx.set_theme(egui::Theme::Dark);
    ctx.options_mut(|o| o.theme_preference = egui::ThemePreference::Dark);
    let mut visuals = egui::Visuals::dark();
    visuals.window_fill = egui::Color32::from_rgb(18, 22, 30);
    visuals.panel_fill = egui::Color32::from_rgb(18, 22, 30);
    visuals.extreme_bg_color = egui::Color32::from_rgb(11, 14, 21);
    visuals.faint_bg_color = egui::Color32::from_rgb(24, 29, 40);
    visuals.widgets.noninteractive.bg_fill = egui::Color32::from_rgb(26, 32, 44);
    visuals.widgets.noninteractive.fg_stroke.color = egui::Color32::from_rgb(222, 228, 238);
    visuals.widgets.inactive.bg_fill = egui::Color32::from_rgb(36, 44, 58);
    visuals.widgets.inactive.fg_stroke.color = egui::Color32::from_rgb(232, 238, 248);
    visuals.widgets.hovered.bg_fill = egui::Color32::from_rgb(48, 59, 78);
    visuals.widgets.hovered.fg_stroke.color = egui::Color32::WHITE;
    visuals.widgets.active.bg_fill = egui::Color32::from_rgb(56, 114, 185);
    visuals.widgets.active.fg_stroke.color = egui::Color32::WHITE;
    visuals.selection.bg_fill = egui::Color32::from_rgb(42, 102, 175);
    visuals.selection.stroke.color = egui::Color32::WHITE;
    ctx.set_visuals(visuals);

    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.button_padding = egui::vec2(10.0, 5.0);
    style.text_styles.insert(
        egui::TextStyle::Heading,
        egui::FontId::proportional(17.0),
    );
    style.text_styles.insert(
        egui::TextStyle::Body,
        egui::FontId::proportional(13.5),
    );
    style.text_styles.insert(
        egui::TextStyle::Button,
        egui::FontId::proportional(13.5),
    );
    style.text_styles.insert(
        egui::TextStyle::Monospace,
        egui::FontId::monospace(13.5),
    );
    ctx.set_style(style);
}

fn fmt_mmss(total_sec: u64) -> String {
    let m = total_sec / 60;
    let s = total_sec % 60;
    format!("{m:02}:{s:02}")
}

/// Variant 5: Unified RDV & Next-Event Countdown Pill + Popover Control Card.
fn render_rdv_pill_widget(ui: &mut egui::Ui, st: &mut SharedNodeState, now_ms: u64) {
    use rad950_node::engine::RENDEZVOUS_SCHEDULE;

    let utc_sec = now_ms / 1000;
    let hour_sec = utc_sec % 3600;
    let min = (hour_sec / 60) as u64;

    let slot_len_sec: u64 = st.digital_mode.slot_ms() / 1000;
    let slot_idx = utc_sec / slot_len_sec;
    let slot_rem = slot_len_sec - (utc_sec % slot_len_sec);
    let is_even = (slot_idx % 2) == 0;
    let sec_to_even = if is_even { slot_len_sec + slot_rem } else { slot_rem };
    let sec_to_odd = if !is_even { slot_len_sec + slot_rem } else { slot_rem };

    // Active enabled Rendezvous window
    let active_win = RENDEZVOUS_SCHEDULE
        .iter()
        .copied()
        .find(|&(band, start, _)| {
            min >= start && min < start + 5 && st.engine.rdv_band_enabled(band)
        });
    let win_rem_sec = active_win.map(|(_, start, _)| (start + 5) * 60 - hour_sec);

    // Next enabled Rendezvous window
    let mut next_win: Option<(Band, u64, u64)> = None;
    let mut sec_to_next_win: u64 = u64::MAX;
    for &(band, start, dial_hz) in &RENDEZVOUS_SCHEDULE {
        if !st.engine.rdv_band_enabled(band) {
            continue;
        }
        let target = start * 60;
        let delta = if target > hour_sec {
            target - hour_sec
        } else {
            3600 - hour_sec + target
        };
        if delta < sec_to_next_win {
            sec_to_next_win = delta;
            next_win = Some((band, start, dial_hz));
        }
    }

    let tx_now = matches!(st.phase, SlotPhase::Tx | SlotPhase::DryTx);

    // Determine Next TX summary & countdown
    let (tx_label, tx_cd_str, tx_col) = if tx_now {
        let lbl = if st.dry_tx { "DRY TX NOW" } else { "TX NOW" };
        (
            lbl.to_string(),
            format!("{slot_rem}s"),
            egui::Color32::from_rgb(232, 72, 85),
        )
    } else if !st.tx_enabled {
        (
            "RX ONLY (ENABLE TX off)".to_string(),
            "OFF".to_string(),
            egui::Color32::from_gray(145),
        )
    } else if st.engine.rdv_call_listen && active_win.is_some() {
        (
            "RDV 50/50 check (EVEN)".to_string(),
            fmt_mmss(sec_to_even),
            egui::Color32::from_rgb(245, 190, 70),
        )
    } else if st.engine.mode == OpMode::AutoCqEven {
        (
            format!("Auto-CQ on {} (EVEN)", st.engine.band.label()),
            fmt_mmss(sec_to_even),
            egui::Color32::from_rgb(56, 214, 128),
        )
    } else if st.engine.mode == OpMode::AutoCqOdd {
        (
            format!("Auto-CQ on {} (ODD)", st.engine.band.label()),
            fmt_mmss(sec_to_odd),
            egui::Color32::from_rgb(56, 214, 128),
        )
    } else if st.engine.rdv_follow && st.engine.rdv_call_listen {
        if let Some((b, _, _)) = next_win {
            (
                format!("Armed for {} RDV 50/50", b.label()),
                fmt_mmss(sec_to_next_win),
                egui::Color32::from_rgb(93, 167, 232),
            )
        } else {
            (
                "No RDV bands selected".to_string(),
                "--:--".to_string(),
                egui::Color32::from_rgb(245, 190, 70),
            )
        }
    } else if st.engine.auto_answer != AutoAnswer::Off {
        (
            format!("Hunter ({}) — waiting", st.engine.auto_answer.label()),
            "RX".to_string(),
            egui::Color32::from_rgb(56, 214, 128),
        )
    } else {
        (
            "Standby (Monitor)".to_string(),
            "RX".to_string(),
            egui::Color32::from_gray(155),
        )
    };

    // Determine Next QSY summary & countdown
    let (qsy_label, qsy_cd_str, qsy_col) = if !st.engine.rdv_follow {
        (
            format!("Holding {} ({:.3} MHz)", st.engine.band.label(), st.engine.dial_hz as f64 / 1e6),
            "HOLD".to_string(),
            egui::Color32::from_gray(150),
        )
    } else if let Some((b, _, hz)) = active_win {
        (
            format!("Active: {} ({:.3} MHz)", b.label(), hz as f64 / 1e6),
            fmt_mmss(win_rem_sec.unwrap_or(0)),
            egui::Color32::from_rgb(56, 214, 128),
        )
    } else if let Some((b, _, hz)) = next_win {
        (
            format!("QSY -> {} ({:.3} MHz)", b.label(), hz as f64 / 1e6),
            fmt_mmss(sec_to_next_win),
            egui::Color32::from_rgb(245, 190, 70),
        )
    } else {
        (
            "No RDV bands enabled".to_string(),
            "--:--".to_string(),
            egui::Color32::from_rgb(245, 190, 70),
        )
    };

    // Compact toolbar pill text & status dot color
    let (dot_col, pill_txt) = if tx_now {
        (
            egui::Color32::from_rgb(232, 72, 85),
            format!("● {} ({slot_rem}s) ▾", if st.dry_tx { "DRY TX" } else { "TX NOW" }),
        )
    } else if st.engine.rdv_follow {
        if let Some((b, _, _)) = active_win {
            let tx_tag = if st.tx_enabled && st.engine.rdv_call_listen {
                format!(" · TX {sec_to_even}s")
            } else {
                " · RX".to_string()
            };
            (
                egui::Color32::from_rgb(56, 214, 128),
                format!("● RDV {} ({}){tx_tag} ▾", b.label(), fmt_mmss(win_rem_sec.unwrap_or(0))),
            )
        } else if let Some((b, _, _)) = next_win {
            (
                egui::Color32::from_rgb(245, 190, 70),
                format!("● RDV -> {} in {} ▾", b.label(), fmt_mmss(sec_to_next_win)),
            )
        } else {
            (
                egui::Color32::from_rgb(245, 190, 70),
                "● RDV (No Bands) ▾".to_string(),
            )
        }
    } else if st.tx_enabled && matches!(st.engine.mode, OpMode::AutoCqEven | OpMode::AutoCqOdd) {
        let s = if st.engine.mode == OpMode::AutoCqEven { sec_to_even } else { sec_to_odd };
        (
            egui::Color32::from_rgb(56, 214, 128),
            format!("● Next TX {s}s · RDV Off ▾"),
        )
    } else {
        (
            egui::Color32::from_gray(130),
            "● RDV Off ▾".to_string(),
        )
    };

    let popup_id = ui.make_persistent_id("rdv_popover_card");
    let pill_btn = egui::Button::new(
        egui::RichText::new(pill_txt)
            .monospace()
            .strong()
            .size(12.5)
            .color(if st.engine.rdv_follow || tx_now {
                egui::Color32::WHITE
            } else {
                egui::Color32::from_gray(215)
            }),
    )
    .fill(if tx_now {
        egui::Color32::from_rgb(68, 24, 30)
    } else if st.engine.rdv_follow && active_win.is_some() {
        egui::Color32::from_rgb(20, 48, 36)
    } else if st.engine.rdv_follow {
        egui::Color32::from_rgb(22, 36, 58)
    } else {
        egui::Color32::from_rgb(36, 42, 56)
    })
    .stroke(egui::Stroke::new(1.0, dot_col.linear_multiply(0.75)))
    .min_size(egui::vec2(215.0, 26.0));

    let resp = ui
        .add(pill_btn)
        .on_hover_text("Click to configure Hourly UTC Rendezvous bands, auto-QSY, 50/50 Call & Listen, and view live QSY/TX countdowns");
    if resp.clicked() {
        ui.memory_mut(|mem| mem.toggle_popup(popup_id));
    }

    egui::popup_below_widget(
        ui,
        popup_id,
        &resp,
        egui::PopupCloseBehavior::CloseOnClickOutside,
        |ui| {
            ui.set_min_width(385.0);
            ui.spacing_mut().item_spacing.y = 8.0;
            ui.vertical(|ui| {
                // Header row: title + prominent ON/OFF toggle button for RDV Follow
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Hourly UTC Rendezvous").strong().size(15.0));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (btn_txt, fill, fg) = if st.engine.rdv_follow && active_win.is_some() {
                            (
                                "● ON (LIVE)",
                                egui::Color32::from_rgb(30, 118, 72),
                                egui::Color32::WHITE,
                            )
                        } else if st.engine.rdv_follow {
                            (
                                "● ON (Auto-QSY)",
                                egui::Color32::from_rgb(42, 96, 158),
                                egui::Color32::WHITE,
                            )
                        } else {
                            (
                                "○ OFF",
                                egui::Color32::from_rgb(48, 54, 68),
                                egui::Color32::from_gray(215),
                            )
                        };
                        let sw = egui::Button::new(
                            egui::RichText::new(btn_txt).strong().size(13.0).color(fg),
                        )
                        .fill(fill)
                        .stroke(egui::Stroke::new(
                            1.0,
                            if st.engine.rdv_follow {
                                egui::Color32::from_rgb(120, 210, 170)
                            } else {
                                egui::Color32::from_gray(95)
                            },
                        ))
                        .min_size(egui::vec2(124.0, 26.0));
                        if ui
                            .add(sw)
                            .on_hover_text("Turn Hourly UTC Rendezvous Auto-QSY ON or OFF (RX-only unless 50/50 + ENABLE TX are also ON)")
                            .clicked()
                        {
                            st.engine.rdv_follow = !st.engine.rdv_follow;
                        }
                    });
                });

                // 50/50 Call & Listen toggle right beneath the master ON/OFF switch
                ui.horizontal(|ui| {
                    ui.checkbox(
                        &mut st.engine.rdv_call_listen,
                        egui::RichText::new("50/50 Call & Listen (CQ during window)").size(13.5),
                    )
                    .on_hover_text("During an active Rendezvous window, randomly alternate calling CQ & listening (requires ENABLE TX ON and Dry TX OFF).");
                });

                ui.separator();

                // Next QSY row
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Next QSY:").size(13.5).color(egui::Color32::from_gray(175)));
                    ui.label(egui::RichText::new(&qsy_label).size(13.5));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(egui::RichText::new(&qsy_cd_str).monospace().strong().size(15.0).color(qsy_col));
                    });
                });

                // Next TX row
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Next TX:").size(13.5).color(egui::Color32::from_gray(175)));
                    ui.label(egui::RichText::new(&tx_label).size(13.5));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(egui::RichText::new(&tx_cd_str).monospace().strong().size(15.0).color(tx_col));
                    });
                });

                ui.separator();

                // Allowed Bands row
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("Allowed Bands:").size(13.5).color(egui::Color32::from_gray(175)));
                    for (band, lbl, tip) in [
                        (Band::B10m, "10m", "10m (28.078 MHz) — :00–:04 UTC"),
                        (Band::B12m, "12m", "12m (24.919 MHz) — :15–:19 UTC"),
                        (Band::B15m, "15m", "15m (21.078 MHz) — :30–:34 UTC"),
                        (Band::B17m, "17m", "17m (18.104 MHz) — :45–:49 UTC"),
                    ] {
                        let on = st.engine.rdv_band_enabled(band);
                        let is_now = active_win.is_some_and(|(ab, _, _)| ab == band) && st.engine.rdv_follow;
                        let fill = if is_now {
                            egui::Color32::from_rgb(24, 68, 46)
                        } else if on {
                            egui::Color32::from_rgb(26, 52, 86)
                        } else {
                            egui::Color32::from_rgb(24, 28, 38)
                        };
                        let fg = if is_now {
                            egui::Color32::from_rgb(56, 214, 128)
                        } else if on {
                            egui::Color32::from_rgb(195, 226, 255)
                        } else {
                            egui::Color32::from_gray(120)
                        };
                        let btn = egui::Button::new(egui::RichText::new(lbl).monospace().strong().size(13.0).color(fg))
                            .fill(fill)
                            .stroke(egui::Stroke::new(1.0, if on { fg.linear_multiply(0.6) } else { egui::Color32::from_gray(60) }))
                            .min_size(egui::vec2(46.0, 26.0));
                        if ui.add(btn).on_hover_text(tip).clicked() {
                            st.engine.set_rdv_band(band, !on);
                        }
                    }
                });
            });
        },
    );
}

fn op_mode_label(m: OpMode) -> &'static str {
    match m {
        OpMode::Monitor => "Monitor (No Auto-CQ)",
        OpMode::AutoCqEven => "Run — Even Slots",
        OpMode::AutoCqOdd => "Run — Odd Slots",
        OpMode::Pounce => "Pounce (Answering)",
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    Operate,
    Log,
    Settings,
    Assistant,
}

struct Rad950Gui {
    state: Arc<Mutex<SharedNodeState>>,
    tab: Tab,
    pending_tab: Option<Tab>,
    wf: WaterfallWidget,
    assistant: AssistantPanel,
    audio_inputs: Vec<String>,
    audio_outputs: Vec<String>,
    serial_ports: Vec<String>,
    draft: SavedConfig,
    applied: SavedConfig,
    config_path: PathBuf,
    save_status: String,
    rig_model_str: String,
    rig_baud_str: String,
    applied_rig_model_str: String,
    applied_rig_baud_str: String,
    ft8_free_text_input: String,
}

impl Rad950Gui {
    fn new(state: Arc<Mutex<SharedNodeState>>, saved_cfg: SavedConfig, config_path: PathBuf) -> Self {
        let (audio_inputs, audio_outputs) = list_audio_devices();
        let serial_ports = rad950_node::rt950::list_serial_ports();
        let rig_model_str = saved_cfg.rig_model.map(|m| m.to_string()).unwrap_or_default();
        let rig_baud_str = saved_cfg.rig_baud.map(|b| b.to_string()).unwrap_or_default();
        Self {
            state,
            tab: Tab::Operate,
            pending_tab: None,
            wf: WaterfallWidget::new(),
            assistant: AssistantPanel::new(),
            audio_inputs,
            audio_outputs,
            serial_ports,
            applied: saved_cfg.clone(),
            draft: saved_cfg,
            config_path,
            save_status: String::new(),
            applied_rig_model_str: rig_model_str.clone(),
            applied_rig_baud_str: rig_baud_str.clone(),
            rig_model_str,
            rig_baud_str,
            ft8_free_text_input: String::new(),
        }
    }

    fn settings_dirty(&self) -> bool {
        self.draft != self.applied
            || self.rig_model_str != self.applied_rig_model_str
            || self.rig_baud_str != self.applied_rig_baud_str
    }

    fn discard_settings_changes(&mut self) {
        self.draft = self.applied.clone();
        self.rig_model_str = self.applied_rig_model_str.clone();
        self.rig_baud_str = self.applied_rig_baud_str.clone();
        self.save_status.clear();
    }

    fn request_tab(&mut self, target: Tab) {
        if target == self.tab {
            return;
        }
        if self.tab == Tab::Settings && self.settings_dirty() {
            self.pending_tab = Some(target);
        } else {
            self.tab = target;
        }
    }

    fn save_and_apply(&mut self) -> bool {
        self.draft.rig_model = self.rig_model_str.trim().parse::<u32>().ok();
        self.draft.rig_baud = self.rig_baud_str.trim().parse::<u32>().ok();
        {
            let st = self.state.lock().unwrap();
            self.draft.dry_tx = st.dry_tx;
            self.draft.mode60 = st.engine.mode60;
            self.draft.digital_mode = st.digital_mode.id().to_string();
            self.draft.ft8_tx_hz = st.ft8.tx_audio_hz;
            self.draft.wspr_duty = st.wspr.duty.label().to_string();
            self.draft.wspr_dbm = st.wspr.tx_dbm;
            self.draft.wspr_tx_hz = st.wspr.tx_audio_hz;
            self.draft.subch = st.engine.preferred_subch;
            self.draft.band = st.engine.band.label().to_string();
            self.draft.rdv_follow = st.engine.rdv_follow;
            self.draft.rdv_call_listen = st.engine.rdv_call_listen;
            self.draft.rdv_band_mask = st.engine.rdv_band_mask;
        }
        match (
            parse_call_and_suffix(&self.draft.call),
            parse_grid(&self.draft.grid),
            self.draft.to_node_config(),
        ) {
            (Ok((call, suf, disp)), Ok((g4, gs)), Ok(nc)) => {
                if self.draft.web_remote_station_name.trim().is_empty() {
                    self.draft.web_remote_station_name = generate_station_name();
                }
                let save_res = self.draft.save(&self.config_path);
                let mut st = self.state.lock().unwrap();
                st.engine.set_station(call, suf, disp, g4, gs);
                st.alert_tones = nc.alert_tones;
                st.cw_id = nc.cw_id;
                st.auto_upload_qso = nc.auto_upload_qso;
                st.spot_enabled = nc.spot_enabled;
                st.spot_url = nc.spot_url;
                st.spot_key = nc.spot_key;
                st.web_remote_enabled = self.draft.web_remote_enabled;
                st.web_remote_allow_tx = self.draft.web_remote_allow_tx;
                st.web_remote_station_name = self.draft.web_remote_station_name.trim().to_string();
                st.web_remote_station_id = self.draft.web_remote_station_id.clone();
                st.log_path = nc.log_path;
                st.all_txt_path = nc.all_txt_path;
                st.tx_watchdog_secs = (nc.tx_watchdog_mins as u64) * 60;
                st.reset_watchdog();
                st.pending_backend_reload = Some(nc.backend);
                self.applied = self.draft.clone();
                self.applied_rig_model_str = self.rig_model_str.clone();
                self.applied_rig_baud_str = self.rig_baud_str.clone();
                self.save_status = match save_res {
                    Ok(()) => "Saved & reloaded radio backend.".to_string(),
                    Err(e) => format!("Applied live, but save failed: {e}"),
                };
                true
            }
            (Err(e), _, _) | (_, Err(e), _) | (_, _, Err(e)) => {
                self.save_status = format!("Error: {e}");
                false
            }
        }
    }
}

impl eframe::App for Rad950Gui {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        ctx.request_repaint_after(Duration::from_millis(50));
        self.assistant.poll();

        let now_ms = rad950_node::ntp::utc_now_ms();
        let utc_sec = now_ms / 1000;

        let mut clicked_tab: Option<Tab> = None;
        let settings_dirty = self.settings_dirty();

        egui::TopBottomPanel::top("top_bar")
            .frame(
                egui::Frame::side_top_panel(&ctx.style())
                    .inner_margin(egui::Margin::symmetric(12, 8)),
            )
            .show(ctx, |ui| {
                let mut st = self.state.lock().unwrap();

                // Row 1: Brand Logo, Station Identity, Band selector, Navigation Tabs, UTC Clock
                ui.horizontal_wrapped(|ui| {
                    paint_brand_logo(ui);
                    ui.label(
                        egui::RichText::new(format!("v{}", env!("CARGO_PKG_VERSION")))
                            .small()
                            .monospace()
                            .color(egui::Color32::from_gray(145)),
                    );
                    ui.separator();
                    ui.label(
                        egui::RichText::new(format!("{} [{}]", st.engine.my_call_disp, st.engine.my_grid_str))
                            .strong()
                            .color(egui::Color32::WHITE),
                    );
                    ui.separator();

                    ui.label("Band:");
                    let mut cur_band = st.engine.band;
                    let cur_dm = st.digital_mode;
                    let selected_band_txt = if cur_dm == DigitalMode::Wspr {
                        format!("{}  ({:.4} MHz)", cur_band.label(), st.engine.dial_hz as f64 / 1e6)
                    } else {
                        format!("{}  ({:.3} MHz)", cur_band.label(), st.engine.dial_hz as f64 / 1e6)
                    };
                    egui::ComboBox::from_id_salt("band_cb")
                        .width(184.0)
                        .selected_text(selected_band_txt)
                        .show_ui(ui, |ui| {
                            for &b in Band::bands_for_mode(cur_dm) {
                                let hz = b.dial_hz_for_mode(cur_dm);
                                let suffix = if b.is_rt950_tx() { "" } else { " · RX on RT-950" };
                                let lbl = if cur_dm == DigitalMode::Wspr {
                                    format!("{}  ({:.4} MHz{})", b.label(), hz as f64 / 1e6, suffix)
                                } else {
                                    format!("{}  ({:.3} MHz{})", b.label(), hz as f64 / 1e6, suffix)
                                };
                                ui.selectable_value(&mut cur_band, b, lbl);
                            }
                        });
                    if cur_band != st.engine.band {
                        st.pending_dial_qsy = Some(cur_band.dial_hz_for_mode(cur_dm));
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.selectable_label(self.tab == Tab::Assistant, "Help").clicked() {
                            clicked_tab = Some(Tab::Assistant);
                        }
                        let settings_lbl = if settings_dirty {
                            "Settings *"
                        } else {
                            "Settings"
                        };
                        if ui.selectable_label(self.tab == Tab::Settings, settings_lbl).clicked() {
                            clicked_tab = Some(Tab::Settings);
                        }
                        if ui
                            .selectable_label(self.tab == Tab::Log, format!("Log ({})", st.qso_log.len()))
                            .clicked()
                        {
                            clicked_tab = Some(Tab::Log);
                        }
                        if ui.selectable_label(self.tab == Tab::Operate, "Operate").clicked() {
                            clicked_tab = Some(Tab::Operate);
                        }
                        ui.separator();
                        match rad950_node::ntp::ntp_status() {
                            Some((off_ms, rtt_ms)) if off_ms.abs() >= 250 => {
                                ui.label(
                                    egui::RichText::new(format!("NTP Δ {:+.1}s", off_ms as f64 / 1000.0))
                                        .small()
                                        .monospace()
                                        .color(egui::Color32::from_rgb(245, 195, 70)),
                                )
                                .on_hover_text(format!(
                                    "Your PC clock is off by {:+.2}s — RAD-950 is auto-correcting UTC internally (RTT {}ms)",
                                    off_ms as f64 / 1000.0,
                                    rtt_ms
                                ));
                            }
                            Some((off_ms, rtt_ms)) => {
                                ui.label(
                                    egui::RichText::new("NTP")
                                        .small()
                                        .monospace()
                                        .color(egui::Color32::from_rgb(90, 210, 125)),
                                )
                                .on_hover_text(format!(
                                    "SNTP clock synced (offset {:+}ms, RTT {}ms)",
                                    off_ms, rtt_ms
                                ));
                            }
                            None => {
                                ui.label(
                                    egui::RichText::new("Local")
                                        .small()
                                        .monospace()
                                        .color(egui::Color32::from_gray(120)),
                                )
                                .on_hover_text("Using local PC clock (SNTP sync pending or offline)");
                            }
                        }
                        ui.label(
                            egui::RichText::new(format!("{} UTC", format_utc_hms(utc_sec)))
                                .monospace()
                                .strong()
                                .color(egui::Color32::from_rgb(165, 215, 255)),
                        );
                        if let Some(upd) = st.update_available.clone() {
                            let btn = egui::Button::new(
                                egui::RichText::new(format!("Update {}", upd.latest_tag))
                                    .small()
                                    .strong()
                                    .color(egui::Color32::from_rgb(20, 24, 30)),
                            )
                            .fill(egui::Color32::from_rgb(245, 190, 70));
                            if ui
                                .add(btn)
                                .on_hover_text(format!(
                                    "Newer RAD-950 release {} available (running v{}). Click to open download page.",
                                    upd.latest_tag, upd.current
                                ))
                                .clicked()
                            {
                                ctx.open_url(egui::OpenUrl::new_tab(&upd.release_url));
                            }
                        }
                    });
                });

                ui.add_space(4.0);

                // Row 2: Standard Operating Controls
                ui.horizontal_wrapped(|ui| {
                    let (tx_btn_txt, tx_fill) = if st.tx_enabled {
                        ("DISABLE TX", egui::Color32::from_rgb(200, 44, 44))
                    } else {
                        ("ENABLE TX", egui::Color32::from_rgb(34, 128, 74))
                    };
                    let tx_btn = egui::Button::new(
                        egui::RichText::new(tx_btn_txt)
                            .strong()
                            .color(egui::Color32::WHITE),
                    )
                    .fill(tx_fill)
                    .min_size(egui::vec2(108.0, 26.0));
                    if ui
                        .add(tx_btn)
                        .on_hover_text("Master TX safety switch (like WSJT-X Enable Tx). Nothing can transmit while OFF. Must be ON for Auto-CQ, Auto-Pounce, Hunter, RDV 50/50, or answering a decoded CQ.")
                        .clicked()
                    {
                        st.tx_enabled = !st.tx_enabled;
                        if st.tx_enabled {
                            st.reset_watchdog();
                        }
                    }

                    ui.checkbox(&mut st.dry_tx, "Dry TX")
                        .on_hover_text("Test mode: simulates TX timing without keying your radio. Uncheck for real on-air transmissions.");

                    let mut dm_sel = st.digital_mode;
                    let dm_label = |m: DigitalMode| match m {
                        DigitalMode::Rad950 => "RAD950 (10s)",
                        DigitalMode::Rad950_60 => "RAD950-60 (1-Min)",
                        DigitalMode::Ft8 => "FT8 (15s)",
                        DigitalMode::Wspr => "WSPR (2-Min)",
                    };
                    egui::ComboBox::from_id_salt("digital_mode_cb")
                        .width(142.0)
                        .selected_text(dm_label(dm_sel))
                        .show_ui(ui, |ui| {
                            for m in DigitalMode::ALL {
                                ui.selectable_value(&mut dm_sel, m, dm_label(m));
                            }
                        });
                    if dm_sel != st.digital_mode {
                        st.set_digital_mode(dm_sel);
                    }

                    if st.digital_mode == DigitalMode::Ft8 {
                        ui.separator();
                        ui.label("FT8:");
                        let mut mode_sel = st.engine.mode;
                        egui::ComboBox::from_id_salt("ft8_op_mode_cb")
                            .width(146.0)
                            .selected_text(op_mode_label(mode_sel))
                            .show_ui(ui, |ui| {
                                for m in [OpMode::Monitor, OpMode::AutoCqEven, OpMode::AutoCqOdd] {
                                    ui.selectable_value(&mut mode_sel, m, op_mode_label(m));
                                }
                            });
                        if mode_sel != st.engine.mode {
                            st.engine.set_mode(mode_sel);
                            match mode_sel {
                                OpMode::Monitor => st.ft8.stop(),
                                OpMode::AutoCqEven => st.ft8.start_cq(0),
                                OpMode::AutoCqOdd => st.ft8.start_cq(1),
                                OpMode::Pounce => {}
                            }
                            st.reset_watchdog();
                        }
                        ui.label("TX Hz:");
                        let mut hz = st.ft8.tx_audio_hz;
                        if ui
                            .add(egui::DragValue::new(&mut hz).range(250..=2550).speed(5).suffix(" Hz"))
                            .changed()
                        {
                            st.ft8.tx_audio_hz = hz;
                        }
                        ui.label(
                            egui::RichText::new(format!("[{}]", st.ft8.stage.label()))
                                .small()
                                .strong()
                                .color(egui::Color32::from_rgb(100, 225, 225)),
                        );
                        ui.separator();
                        ui.add(
                            egui::TextEdit::singleline(&mut self.ft8_free_text_input)
                                .desired_width(110.0)
                                .char_limit(13)
                                .hint_text("Free text (13)"),
                        );
                        if ui.button("Send").clicked() && !self.ft8_free_text_input.trim().is_empty() {
                            let parity = ((now_ms / 15_000) & 1) as u8;
                            st.ft8.start_free_text(&self.ft8_free_text_input, parity);
                            st.tx_enabled = true;
                            st.reset_watchdog();
                        }
                        if ui.button("SOS").on_hover_text("Queue FT8 Free-Text SOS with grid").clicked() {
                            let g = st.engine.my_grid_str.clone();
                            let msg = format!("SOS {g}");
                            self.ft8_free_text_input = msg.clone();
                            let parity = ((now_ms / 15_000) & 1) as u8;
                            st.ft8.start_free_text(&msg, parity);
                            st.tx_enabled = true;
                            st.reset_watchdog();
                        }
                    } else if st.digital_mode == DigitalMode::Wspr {
                        ui.separator();
                        let b_on = st.wspr.beacon_on;
                        let b_btn = egui::Button::new(
                            egui::RichText::new(if b_on { "WSPR Beacon ON" } else { "WSPR Beacon OFF" })
                                .strong()
                                .color(if b_on { egui::Color32::BLACK } else { egui::Color32::WHITE }),
                        )
                        .fill(if b_on {
                            egui::Color32::from_rgb(180, 130, 255)
                        } else {
                            egui::Color32::from_rgb(48, 56, 72)
                        });
                        if ui.add(b_btn).clicked() {
                            st.wspr.beacon_on = !b_on;
                            if st.wspr.beacon_on {
                                st.wspr.slots_until_tx = 0;
                                st.reset_watchdog();
                            }
                        }
                        ui.label("Duty:");
                        let mut d_sel = st.wspr.duty;
                        egui::ComboBox::from_id_salt("wspr_duty_cb")
                            .width(68.0)
                            .selected_text(d_sel.label())
                            .show_ui(ui, |ui| {
                                for d in [WsprDuty::Pct20, WsprDuty::Pct33, WsprDuty::Pct50, WsprDuty::Pct100] {
                                    ui.selectable_value(&mut d_sel, d, d.label());
                                }
                            });
                        st.wspr.duty = d_sel;

                        ui.label("Report:")
                            .on_hover_text("Reported TX power (dBm) encoded inside the WSPR packet ONLY.\nDoes NOT change your radio's RF power — set output power on your transceiver!");
                        let mut dbm = st.wspr.tx_dbm;
                        egui::ComboBox::from_id_salt("wspr_dbm_cb")
                            .width(76.0)
                            .selected_text(format!("{dbm} dBm"))
                            .show_ui(ui, |ui| {
                                for &p in &[10u8, 20, 23, 27, 30, 33, 37, 40] {
                                    ui.selectable_value(&mut dbm, p, format!("{p} dBm"));
                                }
                            })
                            .response
                            .on_hover_text("Reported power encoded in WSPR message only (set RF power on your radio!)");
                        st.wspr.tx_dbm = dbm;
                        ui.label(
                            egui::RichText::new("(set RF on rig)")
                                .small()
                                .color(egui::Color32::from_rgb(165, 175, 195)),
                        );

                        ui.label("TX Hz:");
                        let mut whz = st.wspr.tx_audio_hz;
                        if ui
                            .add(egui::DragValue::new(&mut whz).range(1400..=1600).speed(2).suffix(" Hz"))
                            .changed()
                        {
                            st.wspr.tx_audio_hz = whz;
                        }
                        ui.label(
                            egui::RichText::new(format!("TXs: {}", st.wspr.tx_count))
                                .small()
                                .color(egui::Color32::from_rgb(200, 175, 255)),
                        );
                    } else {
                        ui.separator();
                        ui.label("Mode:")
                            .on_hover_text("Monitor (No Auto-CQ): listens without calling CQ (still allows Hunter, Auto-Pounce, or clicking a CQ when ENABLE TX is ON). Run Even/Odd: calls CQ automatically when ENABLE TX is ON.");
                        let mut mode_sel = st.engine.mode;
                        egui::ComboBox::from_id_salt("op_mode_cb")
                            .width(156.0)
                            .selected_text(op_mode_label(mode_sel))
                            .show_ui(ui, |ui| {
                                for m in [OpMode::Monitor, OpMode::AutoCqEven, OpMode::AutoCqOdd] {
                                    ui.selectable_value(&mut mode_sel, m, op_mode_label(m));
                                }
                            });
                        if mode_sel != st.engine.mode {
                            st.engine.set_mode(mode_sel);
                            st.reset_watchdog();
                            st.push_event(format!("Mode -> {}", op_mode_label(mode_sel)));
                        }

                        ui.separator();
                        let is_auto_pounce = st.engine.mode == OpMode::Monitor
                            && st.engine.auto_answer == AutoAnswer::AllCqs;
                        let ap_btn = egui::Button::new(
                            egui::RichText::new(if is_auto_pounce { "Auto-Pounce ON" } else { "Auto-Pounce" })
                                .strong()
                                .color(if is_auto_pounce { egui::Color32::BLACK } else { egui::Color32::WHITE }),
                        )
                        .fill(if is_auto_pounce {
                            egui::Color32::from_rgb(56, 214, 128)
                        } else {
                            egui::Color32::from_rgb(48, 56, 72)
                        });
                        if ui
                            .add(ap_btn)
                            .on_hover_text("Listen silently (never calls CQ) and automatically reply to incoming CQs while a control operator is present")
                            .clicked()
                        {
                            if is_auto_pounce {
                                st.engine.auto_answer = AutoAnswer::Off;
                                st.push_event("Auto-Pounce OFF".to_string());
                            } else {
                                st.engine.set_mode(OpMode::Monitor);
                                st.engine.auto_answer = AutoAnswer::AllCqs;
                                st.reset_watchdog();
                                st.push_event("Auto-Pounce ON (listening for CQs)".to_string());
                            }
                        }

                        ui.separator();
                        ui.label("Hunter:");
                        egui::ComboBox::from_id_salt("hunter_cb")
                            .width(146.0)
                            .selected_text(st.engine.auto_answer.label())
                            .show_ui(ui, |ui| {
                                for aa in [
                                    AutoAnswer::Off,
                                    AutoAnswer::NewGrid,
                                    AutoAnswer::NewBandGrid,
                                    AutoAnswer::AnyNeeded,
                                    AutoAnswer::AllCqs,
                                ] {
                                    ui.selectable_value(&mut st.engine.auto_answer, aa, aa.label());
                                }
                            });

                        ui.separator();
                        render_rdv_pill_widget(ui, &mut st, now_ms);
                        ui.separator();
                        ui.checkbox(&mut st.cw_id, "CW ID")
                            .on_hover_text("Send DE <CALL> RAD950.ORG in 22 WPM CW every 10 minutes on a CQ slot");
                    }
                });
            });

        // WSJT-X-style Bottom Status Bar (Receiving/TX badge, Mode, Decodes, Last Tx, Slot Progress Bar)
        egui::TopBottomPanel::bottom("status_bar")
            .frame(
                egui::Frame::side_top_panel(&ctx.style())
                    .fill(egui::Color32::from_rgb(24, 29, 40))
                    .inner_margin(egui::Margin::symmetric(10, 5)),
            )
            .show(ctx, |ui| {
                let mut st = self.state.lock().unwrap();
                let slot_ms_len = st.digital_mode.slot_ms();
                let elapsed_ms = now_ms % slot_ms_len;
                let slot_num = now_ms / slot_ms_len;
                let parity_lbl = if slot_num % 2 == 0 { "EVEN" } else { "ODD" };

                ui.horizontal(|ui| {
                    // 1. State pill (Receiving / Transmitting / Dry TX / Waiting)
                    let (phase_bg, phase_fg, phase_txt) = match st.phase {
                        SlotPhase::Rx => (egui::Color32::from_rgb(38, 178, 72), egui::Color32::BLACK, "Receiving"),
                        SlotPhase::Tx => (egui::Color32::from_rgb(215, 48, 48), egui::Color32::WHITE, "Transmitting"),
                        SlotPhase::DryTx => (egui::Color32::from_rgb(225, 165, 36), egui::Color32::BLACK, "Dry TX"),
                        SlotPhase::Waiting => (egui::Color32::from_rgb(72, 84, 102), egui::Color32::WHITE, "Waiting"),
                    };
                    egui::Frame::new()
                        .fill(phase_bg)
                        .corner_radius(3.0)
                        .inner_margin(egui::Margin::symmetric(10, 3))
                        .show(ui, |ui| {
                            ui.label(egui::RichText::new(phase_txt).strong().color(phase_fg));
                        });

                    // 2. Mode pill (RAD950 = navy, RAD950-60 = gold, FT8 = teal, WSPR = violet)
                    let (mode_lbl, mode_bg, mode_border, mode_fg) = match st.digital_mode {
                        DigitalMode::Rad950 => (
                            "RAD950",
                            egui::Color32::from_rgb(20, 38, 68),
                            egui::Color32::from_rgb(66, 114, 182),
                            egui::Color32::from_rgb(220, 234, 252),
                        ),
                        DigitalMode::Rad950_60 => (
                            "RAD950-60",
                            egui::Color32::from_rgb(56, 42, 18),
                            egui::Color32::from_rgb(212, 154, 56),
                            egui::Color32::from_rgb(255, 224, 145),
                        ),
                        DigitalMode::Ft8 => (
                            "FT8",
                            egui::Color32::from_rgb(16, 52, 58),
                            egui::Color32::from_rgb(52, 190, 200),
                            egui::Color32::from_rgb(180, 248, 252),
                        ),
                        DigitalMode::Wspr => (
                            "WSPR",
                            egui::Color32::from_rgb(44, 24, 68),
                            egui::Color32::from_rgb(168, 104, 235),
                            egui::Color32::from_rgb(232, 204, 255),
                        ),
                    };
                    egui::Frame::new()
                        .fill(mode_bg)
                        .stroke(egui::Stroke::new(1.0, mode_border))
                        .corner_radius(3.0)
                        .inner_margin(egui::Margin::symmetric(10, 2))
                        .show(ui, |ui| {
                            ui.label(egui::RichText::new(mode_lbl).strong().color(mode_fg));
                        });

                    // 3. Decodes / Parity pill
                    egui::Frame::new()
                        .fill(egui::Color32::from_rgb(38, 46, 62))
                        .corner_radius(3.0)
                        .inner_margin(egui::Margin::symmetric(8, 3))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(format!("{} | Rx {}", parity_lbl, st.frames_rx))
                                    .monospace()
                                    .color(egui::Color32::from_rgb(215, 224, 238)),
                            );
                        });

                    // 4. Last TX pill
                    let last_tx = if st.last_tx_summary.is_empty() {
                        format!("{} ({})", st.backend_label, st.cat_status)
                    } else {
                        format!("Last Tx: {}", st.last_tx_summary)
                    };
                    egui::Frame::new()
                        .fill(egui::Color32::from_rgb(32, 39, 52))
                        .corner_radius(3.0)
                        .inner_margin(egui::Margin::symmetric(8, 3))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(last_tx)
                                    .monospace()
                                    .color(egui::Color32::from_rgb(215, 224, 238)),
                            );
                        });

                    // 4b. Live Spotting counter pill (always visible when enabled, or after any spot sent)
                    if st.spot_enabled || st.spots_sent > 0 {
                        let (spot_txt, spot_col) = if st.spots_err > 0 {
                            (
                                format!("Spots: {} ({} err)", st.spots_sent, st.spots_err),
                                egui::Color32::from_rgb(255, 190, 75),
                            )
                        } else {
                            (
                                format!("Spots: {}", st.spots_sent),
                                egui::Color32::from_rgb(110, 225, 165),
                            )
                        };
                        egui::Frame::new()
                            .fill(egui::Color32::from_rgb(28, 38, 50))
                            .corner_radius(3.0)
                            .inner_margin(egui::Margin::symmetric(8, 3))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new(spot_txt).monospace().color(spot_col));
                            });
                    }

                    // 4c. Web Remote Control status pill
                    if st.web_remote_enabled {
                        let (rem_txt, rem_col) = if st.web_remote_connected {
                            if st.web_remote_allow_tx {
                                ("Web Remote: TX", egui::Color32::from_rgb(255, 165, 90))
                            } else {
                                ("Web Remote: RX", egui::Color32::from_rgb(100, 225, 165))
                            }
                        } else {
                            ("Web Remote: ...", egui::Color32::from_rgb(245, 195, 85))
                        };
                        egui::Frame::new()
                            .fill(egui::Color32::from_rgb(28, 38, 52))
                            .corner_radius(3.0)
                            .inner_margin(egui::Margin::symmetric(8, 3))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new(rem_txt).monospace().color(rem_col))
                                    .on_hover_text(&st.web_remote_status);
                            });
                    }

                    // 5. Right-aligned TX Watchdog (`WD:6m` / `WD:Beacon`) + Slot Interval Progress Bar
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let (wd_txt, wd_col, wd_tip) = if st.digital_mode == DigitalMode::Wspr {
                            (
                                "WD:Beacon".to_string(),
                                egui::Color32::from_rgb(190, 160, 255),
                                "TX Watchdog is disabled in WSPR mode for continuous beaconing",
                            )
                        } else {
                            match st.watchdog_remaining_secs() {
                                None => (
                                    "WD:Off".to_string(),
                                    egui::Color32::from_rgb(135, 145, 160),
                                    "TX Watchdog disabled in Settings",
                                ),
                                Some(rem) if rem < 60 && st.tx_enabled => (
                                    format!("WD:{rem}s"),
                                    egui::Color32::from_rgb(255, 185, 65),
                                    "TX Watchdog timer (click to reset)",
                                ),
                                Some(rem) => (
                                    format!("WD:{}m", (rem + 59) / 60),
                                    egui::Color32::from_rgb(195, 210, 230),
                                    "TX Watchdog timer (click to reset)",
                                ),
                            }
                        };
                        if ui
                            .add(
                                egui::Button::new(egui::RichText::new(wd_txt).monospace().color(wd_col))
                                    .fill(egui::Color32::from_rgb(34, 42, 56)),
                            )
                            .on_hover_text(wd_tip)
                            .clicked()
                        {
                            st.reset_watchdog();
                        }

                        let frac = (elapsed_ms as f32) / (slot_ms_len as f32);
                        let bar_col = match st.phase {
                            SlotPhase::Tx => egui::Color32::from_rgb(215, 52, 52),
                            SlotPhase::DryTx => egui::Color32::from_rgb(215, 155, 36),
                            SlotPhase::Rx => egui::Color32::from_rgb(86, 178, 240),
                            SlotPhase::Waiting => egui::Color32::from_rgb(92, 112, 142),
                        };
                        let sec_txt = format!("{}/{}", elapsed_ms / 1000, slot_ms_len / 1000);
                        ui.add(
                            egui::ProgressBar::new(frac)
                                .fill(bar_col)
                                .desired_width(240.0)
                                .desired_height(20.0)
                                .text(
                                    egui::RichText::new(sec_txt)
                                        .monospace()
                                        .strong()
                                        .color(egui::Color32::WHITE),
                                ),
                        );
                    });
                });
            });

        if let Some(t) = clicked_tab {
            self.request_tab(t);
        }

        egui::CentralPanel::default().show(ctx, |ui| match self.tab {
            Tab::Operate => self.show_operate(ui),
            Tab::Log => self.show_log(ui),
            Tab::Settings => self.show_settings(ui),
            Tab::Assistant => self.show_assistant(ui),
        });

        if let Some(target) = self.pending_tab {
            let mut action: Option<u8> = None; // 1 = save, 2 = discard, 3 = cancel
            egui::Window::new("Unsaved Settings")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.add_space(4.0);
                    ui.label("You have unsaved changes in Settings. Save and apply them before leaving?");
                    ui.add_space(10.0);
                    ui.horizontal(|ui| {
                        let save_btn = egui::Button::new(
                            egui::RichText::new("Save & Apply")
                                .strong()
                                .color(egui::Color32::WHITE),
                        )
                        .fill(egui::Color32::from_rgb(44, 114, 198));
                        if ui.add(save_btn).clicked() {
                            action = Some(1);
                        }
                        if ui.button("Discard Changes").clicked() {
                            action = Some(2);
                        }
                        if ui.button("Cancel").clicked() {
                            action = Some(3);
                        }
                    });
                });
            match action {
                Some(1) => {
                    self.pending_tab = None;
                    if self.save_and_apply() {
                        self.tab = target;
                    }
                }
                Some(2) => {
                    self.pending_tab = None;
                    self.discard_settings_changes();
                    self.tab = target;
                }
                Some(3) => {
                    self.pending_tab = None;
                }
                _ => {}
            }
        }
    }
}

impl Rad950Gui {
    fn show_operate(&mut self, ui: &mut egui::Ui) {
        let mut st = self.state.lock().unwrap();

        self.wf.ui(ui, &mut st);

        ui.add_space(6.0);

        let avail = ui.available_size();
        let pane_h = (avail.y - 46.0).max(120.0);
        ui.columns(2, |cols| {
            egui::Frame::group(cols[0].style())
                .inner_margin(egui::Margin::same(8))
                .show(&mut cols[0], |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("Band Activity")
                                .strong()
                                .size(14.5)
                                .color(egui::Color32::from_rgb(180, 215, 250)),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui
                                .small_button("Clear")
                                .on_hover_text("Clear Band Activity pane")
                                .clicked()
                            {
                                st.clear_heard();
                            }
                            ui.add_space(6.0);
                            for (lbl, col) in [
                                ("Dupe", egui::Color32::from_rgb(132, 145, 165)),
                                ("New", egui::Color32::from_rgb(110, 230, 145)),
                                ("BndGrid", egui::Color32::from_rgb(80, 220, 225)),
                                ("NewGrid", egui::Color32::from_rgb(245, 115, 230)),
                                ("ToMe", egui::Color32::from_rgb(255, 195, 70)),
                            ] {
                                ui.label(egui::RichText::new(lbl).size(11.0).strong().color(col));
                            }
                        });
                    });
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .id_salt("heard_scroll")
                        .max_height(pane_h)
                        .auto_shrink([false, false])
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            let mut pounce_req = None;
                            for (idx, h) in st.heard.iter().enumerate() {
                                let (badge_bg, badge_fg, text_col) = match h.needed {
                                    NeededTag::ToMe => (
                                        egui::Color32::from_rgb(205, 65, 55),
                                        egui::Color32::WHITE,
                                        egui::Color32::from_rgb(255, 210, 95),
                                    ),
                                    NeededTag::NewGrid => (
                                        egui::Color32::from_rgb(165, 48, 155),
                                        egui::Color32::WHITE,
                                        egui::Color32::from_rgb(250, 155, 240),
                                    ),
                                    NeededTag::NewBandGrid => (
                                        egui::Color32::from_rgb(32, 130, 142),
                                        egui::Color32::WHITE,
                                        egui::Color32::from_rgb(115, 230, 235),
                                    ),
                                    NeededTag::NewCall => (
                                        egui::Color32::from_rgb(38, 128, 68),
                                        egui::Color32::WHITE,
                                        egui::Color32::from_rgb(125, 235, 155),
                                    ),
                                    NeededTag::Dupe => (
                                        egui::Color32::from_rgb(50, 58, 70),
                                        egui::Color32::from_rgb(155, 165, 180),
                                        egui::Color32::from_rgb(138, 148, 165),
                                    ),
                                    NeededTag::Info => (
                                        egui::Color32::from_rgb(44, 52, 66),
                                        egui::Color32::from_rgb(190, 200, 215),
                                        egui::Color32::from_rgb(198, 208, 222),
                                    ),
                                };

                                ui.horizontal(|ui| {
                                    egui::Frame::new()
                                        .fill(badge_bg)
                                        .corner_radius(3.0)
                                        .inner_margin(egui::Margin::symmetric(5, 1))
                                        .show(ui, |ui| {
                                            ui.label(
                                                egui::RichText::new(format!("{:^8}", h.needed.badge()))
                                                    .monospace()
                                                    .size(10.5)
                                                    .strong()
                                                    .color(badge_fg),
                                            );
                                        });
                                    let line = format!(
                                        "{}  {:+3} dB  {:4} Hz  {}",
                                        h.utc_hms, h.snr_db, h.audio_hz, h.message
                                    );
                                    let hover_tip = if st.digital_mode == DigitalMode::Wspr {
                                        "WSPR propagation spot (receive-only)"
                                    } else {
                                        "Click to Answer / Pounce"
                                    };
                                    if ui
                                        .selectable_label(
                                            false,
                                            egui::RichText::new(line).monospace().size(13.5).color(text_col),
                                        )
                                        .on_hover_text(hover_tip)
                                        .clicked()
                                    {
                                        pounce_req = Some(idx);
                                    }
                                });
                            }
                            if let Some(idx) = pounce_req {
                                if st.digital_mode != DigitalMode::Wspr {
                                    let h = st.heard[idx].clone();
                                    if st.digital_mode == DigitalMode::Ft8 {
                                        st.ft8.pounce(&h.call, &h.grid, h.snr_db, (h.slot & 1) as u8);
                                        st.tx_enabled = true;
                                        st.reset_watchdog();
                                        st.push_event(format!("FT8 Calling -> {}", h.call));
                                    } else if st.engine.pounce_peer(h.raw_call, h.grid, h.snr_db, h.slot, h.is_rx0_to_me) {
                                        st.tx_enabled = true;
                                        st.reset_watchdog();
                                        st.push_event(format!("Pounce queued -> {}", h.call));
                                    }
                                }
                            }
                        });
                });

            egui::Frame::group(cols[1].style())
                .inner_margin(egui::Margin::same(8))
                .show(&mut cols[1], |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("My Activity & QSOs")
                                .strong()
                                .size(14.5)
                                .color(egui::Color32::from_rgb(180, 215, 250)),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui
                                .small_button("Clear")
                                .on_hover_text("Clear My Activity & QSOs pane")
                                .clicked()
                            {
                                st.clear_events();
                            }
                        });
                    });
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .id_salt("events_scroll")
                        .max_height(pane_h)
                        .auto_shrink([false, false])
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            for ev in &st.events {
                                let col = if ev.contains("QSO LOGGED") {
                                    egui::Color32::from_rgb(95, 235, 135)
                                } else if ev.contains("err:") || ev.contains("error") {
                                    egui::Color32::from_rgb(255, 110, 110)
                                } else if ev.contains("] TX ") {
                                    egui::Color32::from_rgb(255, 150, 130)
                                } else if ev.contains("DRY-TX") {
                                    egui::Color32::from_rgb(245, 195, 85)
                                } else if ev.contains("] RX ") {
                                    egui::Color32::from_rgb(150, 220, 250)
                                } else {
                                    egui::Color32::from_rgb(210, 218, 230)
                                };
                                ui.label(egui::RichText::new(ev).monospace().size(13.5).color(col));
                            }
                        });
                });
        });
    }

    fn show_log(&mut self, ui: &mut egui::Ui) {
        let mut sync_clicked = false;
        {
            let st = self.state.lock().unwrap();
            ui.horizontal(|ui| {
                ui.heading("QSO Log");
                ui.separator();
                ui.label(
                    egui::RichText::new(format!("{} QSOs  •  {}", st.qso_log.len(), st.log_path.display()))
                        .color(egui::Color32::from_rgb(165, 180, 200)),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let sync_btn = egui::Button::new(
                        egui::RichText::new("Sync Log to rad950.org")
                            .strong()
                            .color(egui::Color32::WHITE),
                    )
                    .fill(egui::Color32::from_rgb(42, 108, 188));
                    if ui.add(sync_btn).clicked() {
                        sync_clicked = true;
                    }
                });
            });
            if !st.log_sync_status.is_empty() {
                let is_err = st.log_sync_status.starts_with("Error:");
                let col = if is_err {
                    egui::Color32::from_rgb(255, 115, 115)
                } else {
                    egui::Color32::from_rgb(100, 230, 145)
                };
                ui.label(egui::RichText::new(&st.log_sync_status).color(col));
            }
            ui.add_space(6.0);

            egui::Frame::group(ui.style())
                .inner_margin(egui::Margin::same(10))
                .show(ui, |ui| {
                    ui.label(
                        egui::RichText::new("UTC       Band  Mode       Callsign    Grid  RX SNR   TX SNR")
                            .monospace()
                            .strong()
                            .size(13.5)
                            .color(egui::Color32::from_rgb(155, 205, 245)),
                    );
                    ui.separator();
                    if st.qso_log.is_empty() {
                        ui.add_space(8.0);
                        ui.label(
                            egui::RichText::new("No QSOs logged yet. Completed 3-slot RAD950 QSOs will appear here and save to ADIF automatically.")
                                .color(egui::Color32::from_rgb(155, 165, 180)),
                        );
                    } else {
                        egui::ScrollArea::vertical()
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                for q in &st.qso_log {
                                    let mode = q.digital_mode.label();
                                    ui.label(
                                        egui::RichText::new(format!(
                                            "{}  {:>4}  {:<9}  {:<10}  {:<4}  {:+3} dB   {:+3} dB",
                                            format_utc_hms(q.utc_sec),
                                            q.band.label(),
                                            mode,
                                            q.peer,
                                            q.grid,
                                            q.rx_snr,
                                            q.tx_snr
                                        ))
                                        .monospace()
                                        .size(13.5)
                                        .color(egui::Color32::from_rgb(225, 235, 248)),
                                    );
                                }
                            });
                    }
                });
        }
        if sync_clicked {
            trigger_full_log_sync(Arc::clone(&self.state));
        }
    }

    fn show_settings(&mut self, ui: &mut egui::Ui) {
        let section_hdr = |ui: &mut egui::Ui, title: &str, subtitle: &str| {
            ui.label(
                egui::RichText::new(title)
                    .strong()
                    .size(15.0)
                    .color(egui::Color32::from_rgb(130, 205, 255)),
            );
            ui.label(
                egui::RichText::new(subtitle)
                    .size(12.0)
                    .color(egui::Color32::from_rgb(150, 162, 180)),
            );
            ui.add_space(6.0);
        };

        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.set_max_width(780.0);

            ui.horizontal(|ui| {
                ui.heading("Settings");
                ui.separator();
                ui.label(
                    egui::RichText::new(self.config_path.display().to_string())
                        .monospace()
                        .size(12.0)
                        .color(egui::Color32::from_rgb(145, 158, 178)),
                );
            });
            ui.add_space(8.0);

            // 1. Station Identity
            egui::Frame::group(ui.style())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| {
                    section_hdr(
                        ui,
                        "Station Identity",
                        "Used for CQ/RX framing, ADIF logs, and live spots.",
                    );
                    egui::Grid::new("settings_station_grid")
                        .num_columns(2)
                        .spacing([16.0, 8.0])
                        .min_col_width(170.0)
                        .show(ui, |ui| {
                            ui.label("Callsign:");
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.call)
                                        .hint_text("NQ6N or NQ6N-1")
                                        .desired_width(150.0),
                                );
                                ui.label(
                                    egui::RichText::new("Optional numeric suffix -1..-15")
                                        .size(12.0)
                                        .color(egui::Color32::from_rgb(140, 152, 170)),
                                );
                            });
                            ui.end_row();

                            ui.label("Maidenhead Grid:");
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.grid)
                                        .hint_text("EN61")
                                        .desired_width(90.0),
                                );
                                ui.label(
                                    egui::RichText::new("4-character grid square (or ----)")
                                        .size(12.0)
                                        .color(egui::Color32::from_rgb(140, 152, 170)),
                                );
                            });
                            ui.end_row();

                            ui.label("TX Watchdog:");
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::DragValue::new(&mut self.draft.tx_watchdog_mins)
                                        .range(0..=60)
                                        .suffix(" min"),
                                );
                                ui.label(
                                    egui::RichText::new("Auto-disable TX if unanswered (0 = off)")
                                        .size(12.0)
                                        .color(egui::Color32::from_rgb(140, 152, 170)),
                                );
                            });
                            ui.end_row();
                        });
                });

            ui.add_space(10.0);

            // 2. Radio & Audio Backend
            egui::Frame::group(ui.style())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| {
                    section_hdr(
                        ui,
                        "Radio & Audio Backend",
                        "Choose how RAD950 connects to your transceiver or SDR. Changes hot-reload on Save & Apply.",
                    );

                    let backend_label = |b: &str| match b {
                        "tci" => "TCI Network SDR (WebSocket CAT + Audio)",
                        "hackrf" => "Direct HackRF One (USB)",
                        _ => "Audio Soundcard + Hamlib CAT",
                    };

                    egui::Grid::new("settings_backend_grid")
                        .num_columns(2)
                        .spacing([16.0, 8.0])
                        .min_col_width(170.0)
                        .show(ui, |ui| {
                            ui.label("Backend:");
                            let mut b_sel = self.draft.backend.clone();
                            egui::ComboBox::from_id_salt("settings_backend_cb")
                                .width(310.0)
                                .selected_text(backend_label(&b_sel))
                                .show_ui(ui, |ui| {
                                    for val in ["audio", "tci", "hackrf"] {
                                        ui.selectable_value(&mut b_sel, val.to_string(), backend_label(val));
                                    }
                                });
                            if b_sel != self.draft.backend {
                                self.draft.backend = b_sel;
                            }
                            ui.end_row();

                            if self.draft.backend == "audio" {
                                ui.label("Audio Input:");
                                ui.horizontal(|ui| {
                                    let cur_in = if self.draft.audio_in.is_empty() {
                                        "(System Default)"
                                    } else {
                                        self.draft.audio_in.as_str()
                                    };
                                    egui::ComboBox::from_id_salt("audio_in_cb")
                                        .width(260.0)
                                        .selected_text(cur_in)
                                        .show_ui(ui, |ui| {
                                            ui.selectable_value(&mut self.draft.audio_in, String::new(), "(System Default)");
                                            for d in &self.audio_inputs {
                                                ui.selectable_value(&mut self.draft.audio_in, d.clone(), d);
                                            }
                                        });
                                    if ui.button("Refresh").clicked() {
                                        let (ins, outs) = list_audio_devices();
                                        self.audio_inputs = ins;
                                        self.audio_outputs = outs;
                                    }
                                });
                                ui.end_row();

                                ui.label("Audio Output:");
                                let cur_out = if self.draft.audio_out.is_empty() {
                                    "(System Default)"
                                } else {
                                    self.draft.audio_out.as_str()
                                };
                                egui::ComboBox::from_id_salt("audio_out_cb")
                                    .width(260.0)
                                    .selected_text(cur_out)
                                    .show_ui(ui, |ui| {
                                        ui.selectable_value(&mut self.draft.audio_out, String::new(), "(System Default)");
                                        for d in &self.audio_outputs {
                                            ui.selectable_value(&mut self.draft.audio_out, d.clone(), d);
                                        }
                                    });
                                ui.end_row();

                                ui.label("TX Audio Level:");
                                ui.add(
                                    egui::Slider::new(&mut self.draft.tx_audio_gain, 0.05..=0.95)
                                        .fixed_decimals(2),
                                );
                                ui.end_row();

                                ui.label("Hamlib rigctld:");
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.rigctld_addr)
                                        .hint_text("127.0.0.1:4532 (blank = no CAT)")
                                        .desired_width(260.0),
                                );
                                ui.end_row();

                                ui.label("Auto-spawn rigctld:");
                                ui.horizontal(|ui| {
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.rig_model_str)
                                            .hint_text("Model #")
                                            .desired_width(72.0),
                                    );
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.draft.rig_port)
                                            .hint_text("/dev/ttyUSB0 or COM3")
                                            .desired_width(175.0),
                                    );
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.rig_baud_str)
                                            .hint_text("Baud")
                                            .desired_width(68.0),
                                    );
                                });
                                ui.end_row();
                            } else if self.draft.backend == "tci" {
                                ui.label("TCI Server (host:port):");
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.tci_addr)
                                        .hint_text("127.0.0.1:50001")
                                        .desired_width(260.0),
                                );
                                ui.end_row();

                                ui.label("TX Audio Level:");
                                ui.add(
                                    egui::Slider::new(&mut self.draft.tx_audio_gain, 0.05..=0.95)
                                        .fixed_decimals(2),
                                );
                                ui.end_row();
                            } else {
                                ui.label("Device Serial:");
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.hackrf_serial)
                                        .hint_text("Optional hex suffix (e.g. 550f)")
                                        .desired_width(260.0),
                                );
                                ui.end_row();

                                ui.label("RX LNA Gain (dB):");
                                ui.add(egui::Slider::new(&mut self.draft.lna_db, 0..=40).step_by(8.0));
                                ui.end_row();

                                ui.label("RX VGA Gain (dB):");
                                ui.add(egui::Slider::new(&mut self.draft.vga_db, 0..=62).step_by(2.0));
                                ui.end_row();

                                ui.label("TX VGA Gain (dB):");
                                ui.add(egui::Slider::new(&mut self.draft.tx_vga_db, 0..=47));
                                ui.end_row();

                                ui.label("Freq Calibration (ppm):");
                                ui.add(
                                    egui::DragValue::new(&mut self.draft.ppm)
                                        .speed(0.1)
                                        .range(-50.0..=50.0)
                                        .suffix(" ppm"),
                                );
                                ui.end_row();
                            }
                        });
                });

            ui.add_space(10.0);

            // 3. Logging & Live Spotting
            egui::Frame::group(ui.style())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| {
                    section_hdr(
                        ui,
                        "Logging & Live Spotting",
                        "Automatic ADIF QSO logging, WSJT-X-style ALL.TXT activity log, and optional rad950.org spotting.",
                    );
                    egui::Grid::new("settings_log_grid")
                        .num_columns(2)
                        .spacing([16.0, 8.0])
                        .min_col_width(170.0)
                        .show(ui, |ui| {
                            ui.label("ADIF QSO Log:");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.draft.log_path)
                                    .desired_width(440.0),
                            );
                            ui.end_row();

                            ui.label("Activity Log (ALL.TXT):");
                            ui.add(
                                egui::TextEdit::singleline(&mut self.draft.all_txt_path)
                                    .desired_width(440.0),
                            );
                            ui.end_row();

                            ui.label("Alert Tones:");
                            ui.horizontal(|ui| {
                                ui.checkbox(
                                    &mut self.draft.alert_tones,
                                    "Play chime when a new one is heard or worked",
                                );
                                ui.checkbox(&mut self.draft.cw_id, "Periodic CW ID (10m)");
                                if ui.small_button("Test Heard").clicked() {
                                    play_alert_tone(AlertTone::NewHeard);
                                }
                                if ui.small_button("Test Worked").clicked() {
                                    play_alert_tone(AlertTone::NewWorked);
                                }
                            });
                            ui.end_row();

                            ui.label("Cloud QSO Sync:");
                            ui.checkbox(
                                &mut self.draft.auto_upload_qso,
                                "Auto-upload completed QSOs to rad950.org",
                            );
                            ui.end_row();

                            ui.label("Live Spotting:");
                            ui.checkbox(&mut self.draft.spot_enabled, "Enable POST /api/spots on RX decodes");
                            ui.end_row();

                            if self.draft.spot_enabled
                                || self.draft.auto_upload_qso
                                || self.draft.web_remote_enabled
                                || !self.draft.spot_key.is_empty()
                            {
                                ui.label("rad950.org Spots URL:");
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.spot_url)
                                        .desired_width(360.0),
                                );
                                ui.end_row();

                                ui.label("rad950.org API Key:");
                                ui.horizontal(|ui| {
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.draft.spot_key)
                                            .password(true)
                                            .hint_text("r950_...")
                                            .desired_width(250.0),
                                    );
                                    if ui
                                        .button("Get API Key ↗")
                                        .on_hover_text("Open rad950.org/on-the-air/spots#api-key in your browser to generate an API key")
                                        .clicked()
                                    {
                                        ui.ctx().open_url(egui::OpenUrl::new_tab(
                                            "https://rad950.org/on-the-air/spots#api-key",
                                        ));
                                    }
                                });
                                ui.end_row();
                            }
                        });
                });

            ui.add_space(10.0);

            // 4. Web Remote Control
            egui::Frame::group(ui.style())
                .inner_margin(egui::Margin::same(12))
                .show(ui, |ui| {
                    section_hdr(
                        ui,
                        "Web Remote Control",
                        "Stream real-time panafall and decodes to your rad950.org account (rad950.org/remote) and control this station remotely.",
                    );
                    let (rem_connected, rem_status) = {
                        let st = self.state.lock().unwrap();
                        (st.web_remote_connected, st.web_remote_status.clone())
                    };
                    egui::Grid::new("settings_remote_grid")
                        .num_columns(2)
                        .spacing([16.0, 8.0])
                        .min_col_width(170.0)
                        .show(ui, |ui| {
                            ui.label("Web Remote Control:");
                            ui.checkbox(
                                &mut self.draft.web_remote_enabled,
                                "Enable remote viewing & control via rad950.org/remote",
                            );
                            ui.end_row();

                            ui.label("Remote Transmit:");
                            ui.add_enabled(
                                self.draft.web_remote_enabled,
                                egui::Checkbox::new(
                                    &mut self.draft.web_remote_allow_tx,
                                    "Allow remote TX (uncheck for monitor-only safety)",
                                ),
                            );
                            ui.end_row();

                            ui.label("Station Name:");
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.draft.web_remote_station_name)
                                        .hint_text("dipole-4821")
                                        .desired_width(200.0),
                                );
                                if ui.small_button("Randomize").clicked() {
                                    self.draft.web_remote_station_name = generate_station_name();
                                }
                                ui.label(
                                    egui::RichText::new("Identifies this station when multiple rigs are online")
                                        .size(12.0)
                                        .color(egui::Color32::from_rgb(140, 152, 170)),
                                );
                            });
                            ui.end_row();

                            ui.label("Connection Status:");
                            let status_col = if rem_connected {
                                egui::Color32::from_rgb(100, 230, 145)
                            } else if self.draft.web_remote_enabled {
                                egui::Color32::from_rgb(245, 195, 85)
                            } else {
                                egui::Color32::from_rgb(145, 158, 178)
                            };
                            ui.label(egui::RichText::new(rem_status).monospace().color(status_col));
                            ui.end_row();
                        });
                });

            ui.add_space(12.0);

            // Action Bar
            ui.horizontal(|ui| {
                let save_btn = egui::Button::new(
                    egui::RichText::new("Save & Apply")
                        .strong()
                        .color(egui::Color32::WHITE),
                )
                .fill(egui::Color32::from_rgb(44, 114, 198))
                .min_size(egui::vec2(130.0, 30.0));
                if ui.add(save_btn).clicked() {
                    self.save_and_apply();
                }

                if !self.save_status.is_empty() {
                    let is_err = self.save_status.starts_with("Error:") || self.save_status.contains("failed");
                    let col = if is_err {
                        egui::Color32::from_rgb(255, 115, 115)
                    } else {
                        egui::Color32::from_rgb(100, 230, 140)
                    };
                    ui.label(egui::RichText::new(&self.save_status).color(col));
                }
            });
        });
    }

    fn apply_assistant_proposal(&mut self, msg_idx: usize) {
        let Some(changes) = self
            .assistant
            .messages
            .get(msg_idx)
            .and_then(|m| m.proposal.as_ref())
            .map(|p| p.changes.clone())
        else {
            return;
        };

        apply_changes_to_draft(
            &changes,
            &mut self.draft,
            &mut self.rig_model_str,
            &mut self.rig_baud_str,
        );

        // Sync live-operating fields that save_and_apply() otherwise reads from SharedNodeState
        {
            let mut st = self.state.lock().unwrap();
            if changes.contains_key("dry_tx") {
                st.dry_tx = self.draft.dry_tx;
            }
            if changes.contains_key("mode60") {
                st.engine.set_mode60(self.draft.mode60);
            }
            if changes.contains_key("subch") {
                st.engine.preferred_subch = self.draft.subch.min(7);
            }
            if changes.contains_key("band") {
                if let Some((_, hz)) = Band::parse(&self.draft.band) {
                    st.engine.set_dial_hz(hz);
                    st.pending_dial_qsy = Some(hz);
                }
            }
            if changes.contains_key("auto_answer") {
                if let Ok(aa) = AutoAnswer::parse(&self.draft.auto_answer) {
                    st.engine.auto_answer = aa;
                }
            }
            if changes.contains_key("rdv_follow") {
                st.engine.rdv_follow = self.draft.rdv_follow;
            }
            if changes.contains_key("rdv_call_listen") {
                st.engine.rdv_call_listen = self.draft.rdv_call_listen;
            }
        }

        if self.save_and_apply() {
            if let Some(prop) = self
                .assistant
                .messages
                .get_mut(msg_idx)
                .and_then(|m| m.proposal.as_mut())
            {
                prop.state = ProposalState::Applied;
            }
        }
    }

    fn show_assistant(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("RAD-950 Help");
            ui.separator();
            ui.label(
                egui::RichText::new(format!(
                    "Auto-language: {} · Can inspect & update your settings",
                    self.assistant.locale
                ))
                .small()
                .color(egui::Color32::from_rgb(145, 165, 190)),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("Clear Chat").clicked() {
                    self.assistant.messages.clear();
                }
                if ui.small_button("Refresh Devices").clicked() {
                    let (ins, outs) = list_audio_devices();
                    self.audio_inputs = ins;
                    self.audio_outputs = outs;
                    self.serial_ports = rad950_node::rt950::list_serial_ports();
                }
            });
        });
        ui.separator();

        let mut quick_prompt: Option<String> = None;
        let mut apply_idx: Option<usize> = None;
        let mut dismiss_idx: Option<usize> = None;

        let chat_h = (ui.available_height() - 48.0).max(160.0);
        egui::ScrollArea::vertical()
            .id_salt("assistant_scroll")
            .max_height(chat_h)
            .stick_to_bottom(true)
            .show(ui, |ui| {
                if self.assistant.messages.is_empty() {
                    egui::Frame::group(ui.style())
                        .inner_margin(egui::Margin::same(12))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(
                                    "Ask me anything about RAD-950! I can see your current settings, audio devices, and serial ports — and update your configuration for you with one click.",
                                )
                                .color(egui::Color32::from_rgb(215, 228, 244)),
                            );
                            ui.add_space(8.0);
                            ui.horizontal_wrapped(|ui| {
                                for q in [
                                    "Help me set up my station and rig",
                                    "Check my settings and audio/serial devices",
                                    "Turn on Auto-Pounce on 20m",
                                    "Why am I not seeing decodes?",
                                ] {
                                    if ui.button(q).clicked() {
                                        quick_prompt = Some(q.to_string());
                                    }
                                }
                            });
                        });
                }

                for (idx, msg) in self.assistant.messages.iter().enumerate() {
                    let (bg, title, title_col) = match msg.role.as_str() {
                        "user" => (
                            egui::Color32::from_rgb(26, 56, 98),
                            "You",
                            egui::Color32::from_rgb(160, 205, 255),
                        ),
                        "error" => (
                            egui::Color32::from_rgb(70, 24, 32),
                            "Error",
                            egui::Color32::from_rgb(255, 130, 145),
                        ),
                        _ => (
                            egui::Color32::from_rgb(20, 30, 46),
                            "RAD-950 Assistant",
                            egui::Color32::from_rgb(110, 225, 180),
                        ),
                    };

                    egui::Frame::NONE
                        .fill(bg)
                        .corner_radius(8.0)
                        .inner_margin(egui::Margin::same(10))
                        .stroke(egui::Stroke::new(1.0, egui::Color32::from_rgb(40, 58, 84)))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width() - 8.0);
                            ui.label(egui::RichText::new(title).small().strong().color(title_col));
                            ui.add_space(2.0);
                            if msg.role == "assistant" {
                                render_markdown(ui, &msg.content);
                            } else {
                                ui.label(
                                    egui::RichText::new(&msg.content)
                                        .color(egui::Color32::from_rgb(232, 238, 248)),
                                );
                            }

                            if let Some(prop) = &msg.proposal {
                                ui.add_space(8.0);
                                egui::Frame::group(ui.style())
                                    .fill(egui::Color32::from_rgb(16, 26, 40))
                                    .inner_margin(egui::Margin::same(10))
                                    .show(ui, |ui| {
                                        ui.label(
                                            egui::RichText::new("Suggested Settings Update")
                                                .strong()
                                                .color(egui::Color32::from_rgb(140, 205, 255)),
                                        );
                                        ui.label(
                                            egui::RichText::new(&prop.summary)
                                                .small()
                                                .color(egui::Color32::from_rgb(210, 224, 240)),
                                        );
                                        ui.add_space(4.0);
                                        for line in describe_changes(&prop.changes) {
                                            ui.label(
                                                egui::RichText::new(format!("• {line}"))
                                                    .small()
                                                    .color(egui::Color32::from_rgb(185, 205, 228)),
                                            );
                                        }
                                        ui.add_space(6.0);
                                        match prop.state {
                                            ProposalState::Pending => {
                                                ui.horizontal(|ui| {
                                                    let btn = egui::Button::new(
                                                        egui::RichText::new("Apply Settings")
                                                            .strong()
                                                            .color(egui::Color32::WHITE),
                                                    )
                                                    .fill(egui::Color32::from_rgb(44, 128, 210));
                                                    if ui.add(btn).clicked() {
                                                        apply_idx = Some(idx);
                                                    }
                                                    if ui.button("Dismiss").clicked() {
                                                        dismiss_idx = Some(idx);
                                                    }
                                                });
                                            }
                                            ProposalState::Applied => {
                                                ui.label(
                                                    egui::RichText::new("✓ Settings applied & saved.")
                                                        .strong()
                                                        .color(egui::Color32::from_rgb(100, 230, 145)),
                                                );
                                            }
                                            ProposalState::Dismissed => {
                                                ui.label(
                                                    egui::RichText::new("Dismissed.")
                                                        .small()
                                                        .color(egui::Color32::from_gray(140)),
                                                );
                                            }
                                        }
                                    });
                            }
                        });
                    ui.add_space(6.0);
                }

                if self.assistant.is_busy() {
                    ui.label(
                        egui::RichText::new("Thinking...")
                            .italics()
                            .color(egui::Color32::from_rgb(150, 175, 205)),
                    );
                }
            });

        if let Some(idx) = apply_idx {
            self.apply_assistant_proposal(idx);
        }
        if let Some(idx) = dismiss_idx {
            if let Some(prop) = self
                .assistant
                .messages
                .get_mut(idx)
                .and_then(|m| m.proposal.as_mut())
            {
                prop.state = ProposalState::Dismissed;
            }
        }

        ui.add_space(6.0);
        let mut send_now = false;
        ui.horizontal(|ui| {
            let resp = ui.add_enabled(
                !self.assistant.is_busy(),
                egui::TextEdit::singleline(&mut self.assistant.input)
                    .hint_text("Ask for setup help, troubleshooting, or settings changes...")
                    .desired_width(ui.available_width() - 92.0),
            );
            if resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                send_now = true;
            }
            let send_btn = egui::Button::new(
                egui::RichText::new("Send")
                    .strong()
                    .color(egui::Color32::WHITE),
            )
            .fill(egui::Color32::from_rgb(44, 114, 198))
            .min_size(egui::vec2(76.0, 26.0));
            if ui.add_enabled(!self.assistant.is_busy(), send_btn).clicked() {
                send_now = true;
            }
        });

        let to_send = if let Some(q) = quick_prompt {
            Some(q)
        } else if send_now && !self.assistant.input.trim().is_empty() {
            Some(std::mem::take(&mut self.assistant.input))
        } else {
            None
        };

        if let Some(prompt) = to_send {
            let st = self.state.lock().unwrap();
            self.assistant.send_user_message(
                prompt,
                &self.applied,
                &self.audio_inputs,
                &self.audio_outputs,
                &self.serial_ports,
                &st,
            );
        }
    }
}
