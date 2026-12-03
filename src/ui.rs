//! Interface : arene vue de dessus, courbes, reglages, moniteur serie.
use crate::bridge;
use crate::engine::{Engine, HIST_SECONDS};
mod arena;

use crate::sim::{Forme, Gp2, Obstacle, Params};
use arena::{wrap_deg, DragState, Sel};
use eframe::egui::{self, Color32, Sense, Vec2};
use egui_plot::{Legend, Line, Plot, PlotPoints};

const COL_G: Color32 = Color32::from_rgb(80, 170, 255); // gauche
const COL_D: Color32 = Color32::from_rgb(255, 150, 60); // droite
const COL_M: Color32 = Color32::from_rgb(120, 220, 120);

pub fn run(p: Params) -> Result<(), String> {
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1400.0, 860.0]).with_title("Simulateur Pilomo"),
        ..Default::default()
    };
    eframe::run_native("Simulateur Pilomo", opts, Box::new(|_cc| Ok(Box::new(App::new(p))))).map_err(|e| e.to_string())
}

enum Status {
    Aucun,
    Compilation,
    Ok(String),
    Erreur(String),
}

struct App {
    e: Engine,
    status: Status,
    job: Option<std::sync::mpsc::Receiver<Result<std::path::PathBuf, String>>>,
    lib: Option<std::path::PathBuf>,
    serial: u64,
    mtime: Option<std::time::SystemTime>,
    next_check: f64,
    show_err: bool,
    running: bool,
    acc: f64,
    sel: Sel,
    drag: Option<DragState>,
    ctx_target: Sel,
    ctx_pos: (f64, f64),
    start_hold: bool,
    bt_input: String,
    serial_input: String,
    saved: String,
}

impl App {
    fn new(p: Params) -> Self {
        let saved = serde_json::to_string(&p).unwrap_or_default();
        let mut app = App {
            e: Engine::new(p),
            status: Status::Aucun,
            job: None,
            lib: None,
            serial: 0,
            mtime: None,
            next_check: 0.0,
            show_err: false,
            running: true,
            acc: 0.0,
            sel: Sel::None,
            drag: None,
            ctx_target: Sel::None,
            ctx_pos: (0.0, 0.0),
            start_hold: false,
            bt_input: String::new(),
            serial_input: String::new(),
            saved,
        };
        if !app.e.p.sketch_path.is_empty() {
            app.start_compile();
        }
        app
    }

    fn file_mtime(&self) -> Option<std::time::SystemTime> {
        std::fs::metadata(&self.e.p.sketch_path).and_then(|m| m.modified()).ok()
    }

    /// Lance la compilation du programme dans un fil d'execution a part (la fenetre reste fluide).
    fn start_compile(&mut self) {
        if self.job.is_some() || self.e.p.sketch_path.is_empty() {
            return;
        }
        self.mtime = self.file_mtime();
        self.serial += 1;
        let (tx, rx) = std::sync::mpsc::channel();
        let path = std::path::PathBuf::from(&self.e.p.sketch_path);
        let serial = self.serial;
        std::thread::spawn(move || {
            let _ = tx.send(crate::sketch::compile(&path, serial));
        });
        self.job = Some(rx);
        self.status = Status::Compilation;
    }

    /// Relance le programme deja compile : setup() repart de zero, robot remis au depart.
    fn restart(&mut self) {
        if let Some(lib) = self.lib.clone() {
            match bridge::start_sketch(&lib) {
                Ok(()) => self.e.reset(),
                Err(e) => {
                    self.status = Status::Erreur(e);
                    self.show_err = true;
                }
            }
        }
    }

    fn poll_program(&mut self, now: f64) {
        if let Some(rx) = &self.job {
            if let Ok(res) = rx.try_recv() {
                self.job = None;
                match res {
                    Ok(lib) => {
                        self.lib = Some(lib);
                        self.status = Status::Ok(format!("chargé à t = {:.1} s d'utilisation", now));
                        self.show_err = false;
                        self.restart();
                    }
                    Err(e) => {
                        // en cas d'erreur, l'ancien programme continue de tourner
                        self.status = Status::Erreur(e);
                        self.show_err = true;
                    }
                }
            }
        } else if self.e.p.auto_reload && now >= self.next_check {
            self.next_check = now + 0.5;
            let m = self.file_mtime();
            if m.is_some() && m != self.mtime {
                self.start_compile();
            }
        }
    }

    fn open_dialog(&mut self) {
        let mut d = rfd::FileDialog::new().set_title("Choisir le programme Arduino").add_filter("Programme Arduino", &["ino", "cpp", "c"]);
        if let Some(dir) = std::path::Path::new(&self.e.p.sketch_path).parent().filter(|d| d.is_dir()) {
            d = d.set_directory(dir);
        }
        if let Some(f) = d.pick_file() {
            self.e.p.sketch_path = f.display().to_string();
            self.start_compile();
        }
    }

    fn simulate(&mut self, dt_real: f64) {
        self.e.begin_frame();
        if !self.running {
            return;
        }
        self.acc += dt_real.min(0.1) * self.e.p.speed * 1000.0;
        let n = (self.acc as usize).min(400);
        self.acc -= n as f64;
        if self.acc > 400.0 {
            self.acc = 0.0;
        }
        for _ in 0..n {
            self.e.step();
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let dt = ctx.input(|i| i.stable_dt) as f64;
        let now = ctx.input(|i| i.time);
        // Espace = pause / lecture (sauf pendant la saisie d'un texte). La touche est "consommee"
        // avant les boutons, sinon un bouton qui a le focus serait aussi active par la barre d'espace.
        if !ctx.text_edit_focused() && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Space)) {
            self.running = !self.running;
        }
        // Le robot ne doit jamais rester coince dans un obstacle ou hors de l'arene
        // (arene retrecie, obstacle pose dessus...) : on le degage des que la souris est relachee.
        if self.drag.is_none() && !ctx.input(|i| i.pointer.any_down()) {
            let linked = self.robot_at_start();
            self.e.resolve_robot();
            if linked {
                self.e.p.start_pose = [self.e.w.x, self.e.w.y, self.e.w.th];
            }
            if let Sel::Obstacle(i) = self.sel {
                if i >= self.e.p.obstacles.len() {
                    self.sel = Sel::None;
                }
            }
        }
        self.poll_program(now);
        self.simulate(dt);
        ctx.request_repaint();

        egui::Panel::top("programme").show(ui, |ui| self.program_bar(ui));
        egui::Panel::top("barre").show(ui, |ui| self.top_bar(ui));
        if self.show_err {
            if let Status::Erreur(msg) = &self.status {
                let mut open = true;
                egui::Window::new("Erreur de compilation du programme Arduino").open(&mut open).default_width(700.0).show(&ctx, |ui| {
                    ui.label("Le programme précédent continue de tourner. Corrige le fichier puis recompile.");
                    egui::ScrollArea::both().max_height(380.0).show(ui, |ui| {
                        ui.add(egui::Label::new(egui::RichText::new(msg).monospace()).selectable(true).extend());
                    });
                });
                self.show_err = open;
            }
        }
        egui::Panel::left("reglages").default_size(270.0).show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| self.settings(ui));
        });
        egui::Panel::right("courbes").default_size(460.0).show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| self.plots(ui));
        });
        egui::Panel::bottom("console").default_size(170.0).show(ui, |ui| self.console(ui));
        egui::CentralPanel::default().show(ui, |ui| self.arena(ui));

        // sauvegarde automatique des reglages quand ils changent
        let now = serde_json::to_string(&self.e.p).unwrap_or_default();
        if now != self.saved && !ctx.input(|i| i.pointer.any_down()) {
            crate::save_params(&self.e.p);
            self.saved = now;
        }
    }
}

impl App {
    fn program_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.strong("Programme Arduino");
            if ui.button("📂 Ouvrir…").on_hover_text("Choisir le fichier .ino à simuler").clicked() {
                self.open_dialog();
            }
            let name = std::path::Path::new(&self.e.p.sketch_path).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| "(aucun)".into());
            ui.label(egui::RichText::new(name).monospace()).on_hover_text(self.e.p.sketch_path.clone());
            let busy = self.job.is_some();
            if ui.add_enabled(!busy && !self.e.p.sketch_path.is_empty(), egui::Button::new("⟳ Recompiler et relancer")).on_hover_text("Recompile le fichier et relance la simulation avec la nouvelle version").clicked() {
                self.start_compile();
            }
            if ui.add_enabled(self.lib.is_some(), egui::Button::new("⟲ Redémarrer")).on_hover_text("Relance setup() et remet le robot au départ, sans recompiler").clicked() {
                self.restart();
            }
            ui.checkbox(&mut self.e.p.auto_reload, "recharger à chaque sauvegarde du fichier");
            ui.separator();
            match &self.status {
                Status::Aucun => {
                    ui.label("aucun programme chargé");
                }
                Status::Compilation => {
                    ui.spinner();
                    ui.label("compilation…");
                }
                Status::Ok(t) => {
                    ui.colored_label(Color32::from_rgb(110, 210, 110), "✔ programme chargé").on_hover_text(t.clone());
                }
                Status::Erreur(_) => {
                    if ui.add(egui::Button::new(egui::RichText::new("✖ erreur de compilation (voir)").color(Color32::from_rgb(255, 110, 110)))).clicked() {
                        self.show_err = true;
                    }
                }
            }
        });
    }

    fn top_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if ui.button(if self.running { "⏸ Pause" } else { "▶ Lecture" }).on_hover_text("Raccourci : barre d'espace").clicked() {
                self.running = !self.running;
            }
            if ui.add_enabled(!self.running, egui::Button::new("Pas de 10 ms")).clicked() {
                for _ in 0..10 {
                    self.e.step();
                }
            }
            ui.separator();
            ui.label("Vitesse de simulation");
            ui.add(egui::Slider::new(&mut self.e.p.speed, 0.1..=10.0).logarithmic(true).suffix("×"));
            ui.separator();
            let b = ui.add(egui::Button::new("  BP Start  ").fill(if self.e.start_pressed { Color32::from_rgb(40, 140, 60) } else { Color32::from_rgb(60, 60, 60) }));
            let held = b.is_pointer_button_down_on();
            ui.checkbox(&mut self.start_hold, "maintenu");
            // PILOMO_AUTOSTART=1 : appui automatique sur le BP start a t = 0,5 s (pratique pour les essais)
            let auto = std::env::var_os("PILOMO_AUTOSTART").is_some() && (0.5..0.8).contains(&self.e.w.t);
            self.e.start_pressed = held || self.start_hold || auto;
            ui.separator();
            ui.label(format!("t = {:.2} s", self.e.w.t));
            if self.e.sketch_busy {
                ui.colored_label(Color32::YELLOW, "⚠ le programme tourne en boucle sans appel Arduino");
            }
        });
    }

    fn settings(&mut self, ui: &mut egui::Ui) {
        ui.heading("Réglages");
        self.selection_panel(ui);
        self.start_panel(ui);
        let p = &mut self.e.p;
        egui::CollapsingHeader::new("Moteurs et roues").default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Réduction");
                ui.add(egui::DragValue::new(&mut p.ratio).range(1.0..=3000.0).speed(0.5).suffix(":1"));
            });
            ui.horizontal_wrapped(|ui| {
                for r in [6.0, 11.0, 50.0, 100.0, 148.0] {
                    if ui.selectable_label(p.ratio == r, format!("{r}:1")).clicked() {
                        p.ratio = r;
                    }
                }
            });
            ui.add(egui::Slider::new(&mut p.wheel_diam_mm, 30.0..=120.0).text("Ø roue (mm)"));
            ui.add(egui::Slider::new(&mut p.track_mm, 100.0..=250.0).text("voie (mm)"));
            ui.add(egui::Slider::new(&mut p.mass_kg, 0.5..=6.0).text("masse (kg)"));
            ui.add(egui::Slider::new(&mut p.vbat, 9.0..=14.0).text("batterie (V)"));
            let r = p.wheel_diam_mm / 2000.0;
            let vmax = p.n0_rpm * std::f64::consts::TAU / 60.0 / p.ratio * r * p.vbat / 12.0;
            ui.label(format!("Vitesse à vide théorique : {vmax:.2} m/s"));
            ui.label("Écart entre les moteurs (à MLI égale) :").on_hover_text(
                "Deux moteurs « identiques » ne tournent jamais exactement à la même vitesse.\n\
                 Ex. : moteur droit à 97 % → à MLI égale, le robot dérive vers la droite.",
            );
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut p.motor_pct[0]).range(50.0..=150.0).speed(0.2).prefix("gauche : ").suffix(" %"));
                ui.add(egui::DragValue::new(&mut p.motor_pct[1]).range(50.0..=150.0).speed(0.2).prefix("droit : ").suffix(" %"));
            });
        });
        egui::CollapsingHeader::new("Moteur RE-385 (fiche technique)").show(ui, |ui| {
            ui.add(egui::DragValue::new(&mut p.n0_rpm).range(1000.0..=30000.0).prefix("vitesse à vide : ").suffix(" tr/min"));
            ui.add(egui::DragValue::new(&mut p.stall_a).range(0.5..=20.0).speed(0.01).prefix("courant bloqué : ").suffix(" A"));
            ui.add(egui::DragValue::new(&mut p.i0_a).range(0.0..=2.0).speed(0.01).prefix("courant à vide : ").suffix(" A"));
            ui.add(egui::Slider::new(&mut p.gear_eff, 0.2..=1.0).text("rendement réducteur"));
            ui.add(egui::Slider::new(&mut p.roll_n, 0.0..=3.0).text("frottement roue (N)"));
        });
        egui::CollapsingHeader::new("Capteurs GP2").default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut p.gp2, Gp2::A21, "GP2Y0A21 (10–80 cm)");
            });
            ui.horizontal(|ui| {
                ui.selectable_value(&mut p.gp2, Gp2::A41, "GP2Y0A41 (4–30 cm)");
            });
            ui.horizontal(|ui| {
                ui.selectable_value(&mut p.gp2, Gp2::A02, "GP2Y0A02 (20–150 cm)")
                    .on_hover_text("Courbe d = 62,3 × V^-1,07 (cm), mesurée en TP");
            });
            ui.add(egui::Slider::new(&mut p.sensor_angle_deg, 0.0..=60.0).text("angle (°)"));
            ui.add(egui::Slider::new(&mut p.sensor_noise_mv, 0.0..=50.0).text("bruit (mV)"));
        });
        let mut add: Option<Obstacle> = None;
        egui::CollapsingHeader::new("Arène et obstacles").default_open(true).show(ui, |ui| {
            ui.add(egui::Slider::new(&mut p.arena_w, 1.5..=8.0).text("largeur (m)"));
            ui.add(egui::Slider::new(&mut p.arena_h, 1.5..=4.0).text("hauteur (m)"));
            ui.label("Ajouter au centre :");
            ui.horizontal_wrapped(|ui| {
                let (cx, cy) = (p.arena_w / 2.0, p.arena_h / 2.0);
                if ui.button("▭ Bloc").clicked() {
                    add = Some(Obstacle::rect(cx, cy, 0.2, 0.2));
                }
                if ui.button("◯ Cylindre").clicked() {
                    add = Some(Obstacle::cercle(cx, cy, 0.15));
                }
                if ui.button("▬ Mur").clicked() {
                    add = Some(Obstacle::rect(cx, cy, 0.6, 0.04));
                }
            });
            ui.horizontal(|ui| {
                ui.label(format!("{} obstacle(s)", p.obstacles.len()));
                if ui.add_enabled(!p.obstacles.is_empty(), egui::Button::new("Tout effacer")).clicked() {
                    p.obstacles.clear();
                }
            });
            ui.label(egui::RichText::new("Clique sur un obstacle dans l'arène pour le modifier.").color(egui::Color32::from_rgb(255, 210, 60)));
        });
        egui::CollapsingHeader::new("Brochage").show(ui, |ui| {
            pin_edit(ui, "MLI moteur gauche", &mut p.pin_mli_g);
            pin_edit(ui, "MLI moteur droit", &mut p.pin_mli_d);
            pin_edit(ui, "GP2 gauche", &mut p.pin_gp2_g);
            pin_edit(ui, "GP2 droit", &mut p.pin_gp2_d);
            pin_edit(ui, "BP start", &mut p.pin_start);
            ui.checkbox(&mut p.start_active_low, "BP start actif à 0");
            pin_edit(ui, "Chocs (stop)", &mut p.pin_stop);
            ui.checkbox(&mut p.stop_active_low, "chocs actifs à 0");
            ui.checkbox(&mut p.mli_inversee, "MLI inversée (moteur à fond quand la broche est à 0)");
        });
        ui.separator();
        if ui.button("Effacer la trace").clicked() {
            self.e.trail.clear();
        }
        if let Some(o) = add {
            self.add_obstacle(o);
        }
        ui.separator();
        ui.small(format!("Programme : {}", self.e.p.sketch_path));
    }

    /// Encadre mis en avant : edition de l'obstacle selectionne.
    fn selection_panel(&mut self, ui: &mut egui::Ui) {
        let Sel::Obstacle(i) = self.sel else { return };
        if i >= self.e.p.obstacles.len() {
            return;
        }
        let mut action = 0;
        egui::Frame::new().fill(egui::Color32::from_rgb(60, 52, 20)).stroke(egui::Stroke::new(1.5, egui::Color32::from_rgb(255, 210, 60))).corner_radius(6.0).inner_margin(8.0).show(ui, |ui| {
            let o = &mut self.e.p.obstacles[i];
            ui.horizontal(|ui| {
                ui.strong(format!("Obstacle n° {}", i + 1));
                if ui.small_button("✕").on_hover_text("Désélectionner (Échap)").clicked() {
                    action = 3;
                }
            });
            ui.horizontal(|ui| {
                ui.label("Forme");
                let mut f = o.forme;
                ui.selectable_value(&mut f, Forme::Rectangle, "▭ Rectangle");
                ui.selectable_value(&mut f, Forme::Cercle, "◯ Cylindre");
                if f != o.forme {
                    o.set_forme(f);
                }
            });
            let (mut wcm, mut hcm) = (o.w * 100.0, o.h * 100.0);
            match o.forme {
                Forme::Rectangle => {
                    ui.horizontal(|ui| {
                        ui.label("Taille");
                        let a = ui.add(egui::DragValue::new(&mut wcm).range(3.0..=400.0).speed(0.5).max_decimals(1).suffix(" cm"));
                        ui.label("×");
                        let b = ui.add(egui::DragValue::new(&mut hcm).range(3.0..=400.0).speed(0.5).max_decimals(1).suffix(" cm"));
                        if a.changed() || b.changed() {
                            o.set_size(wcm / 100.0, hcm / 100.0);
                        }
                    });
                    let mut ang = o.angle_deg;
                    if ui.add(egui::Slider::new(&mut ang, -180.0..=180.0).step_by(1.0).suffix("°").text("rotation")).changed() {
                        o.angle_deg = ang;
                    }
                }
                Forme::Cercle => {
                    ui.horizontal(|ui| {
                        ui.label("Diamètre");
                        if ui.add(egui::DragValue::new(&mut wcm).range(3.0..=400.0).speed(0.5).max_decimals(1).suffix(" cm")).changed() {
                            o.set_size(wcm / 100.0, wcm / 100.0);
                        }
                    });
                }
            }
            let (mut cx, mut cy) = o.center();
            ui.horizontal(|ui| {
                ui.label("Centre");
                let a = ui.add(egui::DragValue::new(&mut cx).range(0.0..=8.0).speed(0.01).max_decimals(2).prefix("x ").suffix(" m"));
                let b = ui.add(egui::DragValue::new(&mut cy).range(0.0..=8.0).speed(0.01).max_decimals(2).prefix("y ").suffix(" m"));
                if a.changed() || b.changed() {
                    o.set_center(cx, cy);
                }
            });
            ui.horizontal(|ui| {
                if ui.button("Dupliquer").on_hover_text("Ctrl+D").clicked() {
                    action = 1;
                }
                if ui.button("🗑 Supprimer").on_hover_text("Touche Suppr").clicked() {
                    action = 2;
                }
            });
        });
        match action {
            1 => self.duplicate_obstacle(i),
            2 => self.delete_obstacle(i),
            3 => self.sel = Sel::None,
            _ => {}
        }
        ui.add_space(6.0);
    }

    /// Position et orientation de depart du robot.
    fn start_panel(&mut self, ui: &mut egui::Ui) {
        let highlight = matches!(self.sel, Sel::Start | Sel::Robot);
        let mut frame = egui::Frame::new().corner_radius(6.0).inner_margin(6.0);
        if highlight {
            frame = frame.stroke(egui::Stroke::new(1.5, egui::Color32::from_rgb(120, 220, 140)));
        }
        frame.show(ui, |ui| {
            ui.strong("Position de départ du robot");
            let linked = self.robot_at_start();
            let [mut x, mut y, th] = self.e.p.start_pose;
            let mut deg = wrap_deg(th.to_degrees());
            let mut changed = false;
            ui.horizontal(|ui| {
                changed |= ui.add(egui::DragValue::new(&mut x).range(0.0..=8.0).speed(0.01).max_decimals(2).prefix("x ").suffix(" m")).changed();
                changed |= ui.add(egui::DragValue::new(&mut y).range(0.0..=8.0).speed(0.01).max_decimals(2).prefix("y ").suffix(" m")).changed();
            });
            changed |= ui.add(egui::Slider::new(&mut deg, -180.0..=180.0).step_by(1.0).suffix("°").text("orientation")).changed();
            ui.horizontal(|ui| {
                for (label, d, tip) in [("→", 0.0, "vers la droite"), ("↑", 90.0, "vers le haut"), ("←", 180.0, "vers la gauche"), ("↓", -90.0, "vers le bas")] {
                    if ui.button(label).on_hover_text(tip).clicked() {
                        deg = d;
                        changed = true;
                    }
                }
            });
            if changed {
                self.e.p.start_pose = [x, y, deg.to_radians()];
                if linked {
                    self.e.place_robot(x, y, deg.to_radians());
                    self.e.p.start_pose = [self.e.w.x, self.e.w.y, self.e.w.th];
                }
            }
            ui.horizontal_wrapped(|ui| {
                if ui.add_enabled(!linked, egui::Button::new("Robot → départ")).on_hover_text("Remet le robot sur sa position de départ").clicked() {
                    let [x, y, th] = self.e.p.start_pose;
                    self.e.place_robot(x, y, th);
                    self.e.w.odo = 0.0;
                    self.e.w.moving_time = 0.0;
                }
                if ui.add_enabled(!linked, egui::Button::new("Départ ici")).on_hover_text("La position actuelle du robot devient la position de départ").clicked() {
                    self.e.p.start_pose = [self.e.w.x, self.e.w.y, self.e.w.th];
                }
            });
            ui.small(if linked {
                "Dans l'arène : glisse le robot ou sa poignée ⟳ pour régler le départ."
            } else {
                "Dans l'arène : glisse le fantôme « DÉPART » ou sa poignée ⟳."
            });
        });
        ui.add_space(4.0);
    }

    fn plots(&mut self, ui: &mut egui::Ui) {
        let (pg, pd) = (self.e.p.pin_mli_g, self.e.p.pin_mli_d);
        let (fg, fd, loops) = {
            let io = bridge::lock();
            (io.pwm_freq(pg), io.pwm_freq(pd), io.loops)
        };
        let w = &self.e.w;
        let (dg, dd) = (w.duty[0], w.duty[1]);

        ui.heading("Signaux MLI");
        ui.horizontal(|ui| {
            ui.colored_label(COL_G, format!("MG (D{pg}) : {:.0} %  {}", dg * 100.0, freq_txt(fg)));
            ui.colored_label(COL_D, format!("MD (D{pd}) : {:.0} %  {}", dd * 100.0, freq_txt(fd)));
        });
        // Oscilloscope : forme d'onde reconstruite a partir du rapport cyclique et de la frequence
        let f = if fg > 0.0 { fg } else if fd > 0.0 { fd } else { 1000.0 };
        let span_us = 4.0e6 / f;
        let wave = |duty: f64, freq: f64, off: f64| -> Vec<[f64; 2]> {
            let per = if freq > 0.0 { 1.0e6 / freq } else { span_us };
            let level = |high: bool| if high { off + 5.0 } else { off };
            if duty <= 0.001 || duty >= 0.999 || freq <= 0.0 {
                // signal continu : un simple trait
                return vec![[0.0, level(duty > 0.5)], [span_us, level(duty > 0.5)]];
            }
            // signal carre
            let mut v = vec![[0.0, level(true)]];
            let mut t = 0.0;
            while t < span_us {
                let fall = (t + per * duty).min(span_us);
                v.push([fall, level(true)]);
                if fall >= span_us {
                    break;
                }
                v.push([fall, level(false)]);
                let rise = (t + per).min(span_us);
                v.push([rise, level(false)]);
                if rise >= span_us {
                    break;
                }
                v.push([rise, level(true)]);
                t += per;
            }
            v
        };
        Plot::new("oscillo")
            .height(150.0)
            .allow_zoom(false)
            .allow_drag(false)
            .allow_scroll(false)
            .allow_boxed_zoom(false)
            .include_y(-0.5)
            .include_y(12.5)
            .x_axis_label("temps (µs)")
            .show(ui, |pu| {
                // allow_band(false) : sinon egui_plot fusionne les fronts verticaux en une surface pleine
                pu.line(Line::new("MG", PlotPoints::from(wave(dg, fg, 7.0))).color(COL_G).width(2.0).allow_band(false));
                pu.line(Line::new("MD", PlotPoints::from(wave(dd, fd, 0.0))).color(COL_D).width(2.0).allow_band(false));
            });

        let t1 = w.t;
        let t0 = t1 - HIST_SECONDS;
        let series = |f: &dyn Fn(&crate::engine::Sample) -> f64| -> Vec<[f64; 2]> { self.e.hist.iter().map(|s| [s.t, f(s)]).collect() };
        let hist_plot = |ui: &mut egui::Ui, id: &str, ymin: f64, ymax: f64, lines: Vec<(&str, Color32, Vec<[f64; 2]>)>| {
            Plot::new(id.to_owned())
                .height(140.0)
                .allow_zoom(false)
                .allow_drag(false)
                .allow_scroll(false)
                .allow_boxed_zoom(false)
                .include_x(t0)
                .include_x(t1)
                .include_y(ymin)
                .include_y(ymax)
                .legend(Legend::default())
                .show(ui, |pu| {
                    for (name, col, pts) in lines {
                        pu.line(Line::new(name, PlotPoints::from(pts)).color(col).width(1.5).allow_band(false));
                    }
                });
        };

        ui.add_space(4.0);
        ui.heading("Rapport cyclique (%)");
        hist_plot(ui, "duty", 0.0, 100.0, vec![("MG", COL_G, series(&|s| s.duty[0] * 100.0)), ("MD", COL_D, series(&|s| s.duty[1] * 100.0))]);

        ui.heading("Vitesse des roues (m/s)");
        ui.label(format!(
            "gauche {:.2}   droite {:.2}   robot {:.2} m/s   |   moyenne {:.2} m/s sur {:.2} m",
            w.v[0],
            w.v[1],
            w.speed(),
            w.mean_speed(),
            w.odo
        ));
        let r = self.e.p.wheel_diam_mm / 2000.0;
        ui.label(format!(
            "roues : {:.0} / {:.0} tr/min   |   courant moteurs : {:.2} / {:.2} A",
            w.v[0] / r * 60.0 / std::f64::consts::TAU,
            w.v[1] / r * 60.0 / std::f64::consts::TAU,
            w.current[0],
            w.current[1]
        ));
        hist_plot(
            ui,
            "vit",
            0.0,
            0.5,
            vec![("gauche", COL_G, series(&|s| s.v[0])), ("droite", COL_D, series(&|s| s.v[1])), ("robot", COL_M, series(&|s| 0.5 * (s.v[0] + s.v[1])))],
        );

        ui.heading("Capteurs GP2 (V)");
        ui.label(format!(
            "gauche : {:.2} V  (analogRead = {}, obstacle réel à {:.0} cm)\ndroite : {:.2} V  (analogRead = {}, obstacle réel à {:.0} cm)",
            w.volts[0],
            w.adc(0),
            w.dist[0] * 100.0,
            w.volts[1],
            w.adc(1),
            w.dist[1] * 100.0
        ));
        hist_plot(ui, "gp2", 0.0, 3.2, vec![("gauche", COL_G, series(&|s| s.volts[0])), ("droite", COL_D, series(&|s| s.volts[1]))]);
        ui.small(format!("Tours de loop() exécutés : {loops}"));
    }

    fn console(&mut self, ui: &mut egui::Ui) {
        let (serial, bt, lcd, leds, servo) = {
            let io = bridge::lock();
            let lcd = if io.lcd.used { Some((io.lcd.backlight, io.lcd.text.iter().map(|r| r.iter().collect::<String>()).collect::<Vec<_>>())) } else { None };
            let leds: Vec<(String, bool)> = [(13usize, "D13"), (16, "A2"), (17, "A3"), (7, "D7"), (8, "D8")]
                .iter()
                .filter(|(p, _)| io.mode[*p] == 1)
                .map(|(p, n)| (n.to_string(), io.out[*p]))
                .collect();
            let servo: Vec<(usize, i32)> = io.servo.iter().enumerate().filter_map(|(i, s)| s.map(|a| (i, a))).collect();
            (io.chans[0].out.clone(), io.chans[1].out.clone(), lcd, leds, servo)
        };
        ui.horizontal(|ui| {
            ui.strong("Moniteur série");
            let r = ui.add(egui::TextEdit::singleline(&mut self.serial_input).desired_width(120.0).hint_text("envoyer…"));
            if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                let mut io = bridge::lock();
                io.chans[0].inp.extend(self.serial_input.bytes());
                io.chans[0].inp.push_back(b'\n');
                self.serial_input.clear();
            }
            ui.separator();
            ui.strong("Bluetooth HC-05");
            let r = ui.add(egui::TextEdit::singleline(&mut self.bt_input).desired_width(80.0).hint_text("a z e s…"));
            if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                let mut io = bridge::lock();
                io.chans[1].inp.extend(self.bt_input.bytes());
                io.chans[1].inp.extend([10u8, 13u8]);
                self.bt_input.clear();
            }
            ui.separator();
            for (name, on) in &leds {
                let (rect, _) = ui.allocate_exact_size(Vec2::splat(14.0), Sense::hover());
                ui.painter().circle_filled(rect.center(), 6.0, if *on { Color32::from_rgb(255, 60, 40) } else { Color32::from_rgb(70, 30, 30) });
                ui.label(name);
            }
            for (pin, a) in &servo {
                ui.label(format!("servo D{pin} : {a}°"));
            }
            if self.e.w.bumper {
                ui.colored_label(Color32::RED, "CHOC");
            }
        });
        ui.horizontal_top(|ui| {
            if let Some((bl, rows)) = &lcd {
                egui::Frame::new().fill(if *bl { Color32::from_rgb(40, 90, 200) } else { Color32::from_rgb(25, 40, 70) }).inner_margin(6.0).show(ui, |ui| {
                    ui.vertical(|ui| {
                        for r in rows {
                            ui.label(egui::RichText::new(r).monospace().size(16.0).color(Color32::WHITE));
                        }
                    });
                });
            }
            let w_half = if bt.is_empty() { ui.available_width() } else { ui.available_width() / 2.0 };
            let text_box = |ui: &mut egui::Ui, id: &str, txt: &str, w: f32| {
                egui::ScrollArea::vertical().id_salt(id.to_owned()).stick_to_bottom(true).max_width(w).auto_shrink([false, false]).show(ui, |ui| {
                    ui.add(egui::Label::new(egui::RichText::new(tail(txt, 4000)).monospace()).wrap());
                });
            };
            text_box(ui, "serie", &serial, w_half - 8.0);
            if !bt.is_empty() {
                ui.separator();
                text_box(ui, "bt", &bt, w_half - 8.0);
            }
        });
    }
}

fn pin_edit(ui: &mut egui::Ui, label: &str, pin: &mut usize) {
    ui.horizontal(|ui| {
        ui.label(label);
        egui::ComboBox::from_id_salt(label.to_owned()).width(60.0).selected_text(pin_name(*pin)).show_ui(ui, |ui| {
            for p in 2..bridge::NPINS {
                ui.selectable_value(pin, p, pin_name(p));
            }
        });
    });
}

fn pin_name(p: usize) -> String {
    if p >= 14 {
        format!("A{}", p - 14)
    } else {
        format!("D{p}")
    }
}

fn freq_txt(f: f64) -> String {
    if f >= 1000.0 {
        format!("{:.1} kHz", f / 1000.0)
    } else if f > 0.0 {
        format!("{f:.0} Hz")
    } else {
        "(broche sans MLI)".into()
    }
}

fn tail(s: &str, max: usize) -> &str {
    if s.len() <= max {
        return s;
    }
    let mut i = s.len() - max;
    while !s.is_char_boundary(i) {
        i += 1;
    }
    &s[i..]
}
