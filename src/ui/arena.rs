//! Arene vue de dessus : dessin et edition a la souris (robot, depart, obstacles).
use super::{App, COL_D, COL_G};
use crate::sim::{self, Forme, Obstacle, World};
use eframe::egui::{self, Color32, CursorIcon, Pos2, Sense, Shape, Stroke, Vec2};

/// Ce qui est selectionne dans l'arene.
#[derive(PartialEq, Clone, Copy, Debug)]
pub enum Sel {
    None,
    Robot,
    Start,
    Obstacle(usize),
}

/// Partie saisie a la souris.
#[derive(PartialEq, Clone, Copy, Debug)]
pub enum Grip {
    Body,
    Rotate,
    Resize,
}

#[derive(Clone, Copy)]
pub struct DragState {
    target: Sel,
    grip: Grip,
    /// decalage entre la souris et le point de reference de l'objet (en m)
    offset: (f64, f64),
    /// centre de rotation (centre du robot) fige au debut du glisser
    pivot: (f64, f64),
    /// le robot est sur sa position de depart : on deplace les deux ensemble
    linked: bool,
}

const COL_SEL: Color32 = Color32::from_rgb(255, 210, 60);
const COL_START: Color32 = Color32::from_rgb(120, 220, 140);
const COL_OBST: Color32 = Color32::from_rgb(150, 150, 160);
/// distance (m) entre le centre du robot et le milieu de son corps
const BODY_MID: f64 = (sim::BODY_FRONT - sim::BODY_REAR) / 2.0;
/// rayon de saisie des poignees (pixels)
const GRIP_PX: f32 = 11.0;

pub fn wrap_deg(a: f64) -> f64 {
    let mut a = a % 360.0;
    if a > 180.0 {
        a -= 360.0;
    }
    if a <= -180.0 {
        a += 360.0;
    }
    a
}

fn snap(deg: f64, on: bool) -> f64 {
    if on {
        (deg / 15.0).round() * 15.0
    } else {
        deg
    }
}

/// Milieu du corps du robot (centre de rotation naturel pour l'utilisateur).
fn body_center(x: f64, y: f64, th: f64) -> (f64, f64) {
    (x + BODY_MID * th.cos(), y + BODY_MID * th.sin())
}

fn point_in_robot(x: f64, y: f64, th: f64, px: f64, py: f64, margin: f64) -> bool {
    let (s, c) = th.sin_cos();
    let (dx, dy) = (px - x, py - y);
    let (lx, ly) = (dx * c + dy * s, -dx * s + dy * c);
    lx >= -sim::BODY_REAR - margin && lx <= sim::BODY_FRONT + margin && ly.abs() <= sim::BODY_HALF_W + margin
}

impl App {
    pub(super) fn robot_at_start(&self) -> bool {
        let [x, y, th] = self.e.p.start_pose;
        let w = &self.e.w;
        (w.x - x).hypot(w.y - y) < 0.002 && wrap_deg((w.th - th).to_degrees()).abs() < 0.5
    }

    fn start_valid(&self) -> bool {
        let [x, y, th] = self.e.p.start_pose;
        !self.e.w.collides(&self.e.p, x, y, th)
    }

    /// Pose la position de depart ; si le robot y etait, il suit.
    pub(super) fn set_start(&mut self, x: f64, y: f64, th: f64, linked: bool) {
        self.e.p.start_pose = [x, y, th];
        if linked {
            self.set_robot_raw(x, y, th);
        }
    }

    /// Deplace le robot sans correction (pendant un glisser) ; corrige au relachement.
    fn set_robot_raw(&mut self, x: f64, y: f64, th: f64) {
        let w = &mut self.e.w;
        if (w.x - x).hypot(w.y - y) > 0.05 {
            self.e.trail.clear();
        }
        w.x = x;
        w.y = y;
        w.th = th;
        w.v = [0.0; 2];
        w.blocked = false;
        w.sense(&self.e.p);
    }

    pub(super) fn delete_obstacle(&mut self, i: usize) {
        if i < self.e.p.obstacles.len() {
            self.e.p.obstacles.remove(i);
        }
        self.sel = Sel::None;
    }

    pub(super) fn duplicate_obstacle(&mut self, i: usize) {
        if let Some(mut o) = self.e.p.obstacles.get(i).copied() {
            let (cx, cy) = o.center();
            o.set_center((cx + 0.15).min(self.e.p.arena_w), (cy - 0.15).max(0.0));
            self.e.p.obstacles.push(o);
            self.sel = Sel::Obstacle(self.e.p.obstacles.len() - 1);
        }
    }

    pub(super) fn add_obstacle(&mut self, o: Obstacle) {
        self.e.p.obstacles.push(o);
        self.sel = Sel::Obstacle(self.e.p.obstacles.len() - 1);
    }

    pub(super) fn arena(&mut self, ui: &mut egui::Ui) {
        let (resp, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let rect = resp.rect.shrink(12.0);
        let (aw, ah) = (self.e.p.arena_w, self.e.p.arena_h);
        let scale = (rect.width() as f64 / aw).min(rect.height() as f64 / ah);
        let org = Pos2::new(rect.center().x - (aw * scale / 2.0) as f32, rect.center().y + (ah * scale / 2.0) as f32);
        let to_px = |x: f64, y: f64| Pos2::new(org.x + (x * scale) as f32, org.y - (y * scale) as f32);
        let to_m = |p: Pos2| (((p.x - org.x) as f64) / scale, ((org.y - p.y) as f64) / scale);
        // longueur de la tige des poignees de rotation : 26 px a l'ecran
        let stem = 26.0 / scale;
        let linked_now = self.robot_at_start();

        // ---------- positions des poignees ----------
        let robot_handle = |x: f64, y: f64, th: f64| {
            let (cx, cy) = body_center(x, y, th);
            let d = sim::BODY_FRONT - BODY_MID + stem;
            (cx + d * th.cos(), cy + d * th.sin())
        };
        let obst_handles = |o: &Obstacle| -> (Option<(f64, f64)>, (f64, f64)) {
            match o.forme {
                Forme::Rectangle => (Some(o.to_world(0.0, o.h / 2.0 + stem)), o.to_world(o.w / 2.0, o.h / 2.0)),
                Forme::Cercle => (None, o.to_world(o.w / 2.0 * 0.7071, o.w / 2.0 * 0.7071)),
            }
        };

        // ---------- ce qui est sous la souris ----------
        let hit = |app: &App, pos: Pos2| -> (Sel, Grip) {
            let near = |m: (f64, f64)| to_px(m.0, m.1).distance(pos) <= GRIP_PX;
            let (mx, my) = to_m(pos);
            let p = &app.e.p;
            let w = &app.e.w;
            if let Sel::Obstacle(i) = app.sel {
                if let Some(o) = p.obstacles.get(i) {
                    let (rot, size) = obst_handles(o);
                    if rot.is_some_and(near) {
                        return (Sel::Obstacle(i), Grip::Rotate);
                    }
                    if near(size) {
                        return (Sel::Obstacle(i), Grip::Resize);
                    }
                }
            }
            if near(robot_handle(w.x, w.y, w.th)) {
                return (Sel::Robot, Grip::Rotate);
            }
            let [sx, sy, sth] = p.start_pose;
            if !linked_now && near(robot_handle(sx, sy, sth)) {
                return (Sel::Start, Grip::Rotate);
            }
            if point_in_robot(w.x, w.y, w.th, mx, my, 0.01) {
                return (Sel::Robot, Grip::Body);
            }
            if !linked_now && point_in_robot(sx, sy, sth, mx, my, 0.01) {
                return (Sel::Start, Grip::Body);
            }
            if let Some(i) = p.obstacles.iter().rposition(|o| o.contains(mx, my)) {
                return (Sel::Obstacle(i), Grip::Body);
            }
            (Sel::None, Grip::Body)
        };

        let hover = resp.hover_pos().map(|p| hit(self, p));
        let shift = ui.input(|i| i.modifiers.shift);

        // ---------- clavier ----------
        if !ui.ctx().text_edit_focused() {
            let (del, esc, dup) = ui.input_mut(|i| {
                (
                    i.consume_key(egui::Modifiers::NONE, egui::Key::Delete) || i.consume_key(egui::Modifiers::NONE, egui::Key::Backspace),
                    i.consume_key(egui::Modifiers::NONE, egui::Key::Escape),
                    i.consume_key(egui::Modifiers::COMMAND, egui::Key::D),
                )
            });
            if let Sel::Obstacle(i) = self.sel {
                if del {
                    self.delete_obstacle(i);
                } else if dup {
                    self.duplicate_obstacle(i);
                }
            }
            if esc {
                self.sel = Sel::None;
            }
        }

        // ---------- souris : debut du glisser ----------
        if resp.drag_started_by(egui::PointerButton::Primary) {
            let origin = ui.input(|i| i.pointer.press_origin()).or(resp.interact_pointer_pos());
            if let Some(o) = origin {
                let (target, grip) = hit(self, o);
                let (mx, my) = to_m(o);
                let w = &self.e.w;
                let reference = match target {
                    Sel::Robot => (w.x, w.y),
                    Sel::Start => (self.e.p.start_pose[0], self.e.p.start_pose[1]),
                    Sel::Obstacle(i) => self.e.p.obstacles[i].center(),
                    Sel::None => (mx, my),
                };
                let pivot = match target {
                    Sel::Robot => body_center(w.x, w.y, w.th),
                    Sel::Start => body_center(self.e.p.start_pose[0], self.e.p.start_pose[1], self.e.p.start_pose[2]),
                    _ => reference,
                };
                if target != Sel::None {
                    self.sel = target;
                    self.drag = Some(DragState { target, grip, offset: (mx - reference.0, my - reference.1), pivot, linked: linked_now });
                }
            }
        }

        // ---------- souris : glisser en cours ----------
        if let (Some(d), Some(pos)) = (self.drag, resp.interact_pointer_pos()) {
            let (mx, my) = to_m(pos);
            match (d.target, d.grip) {
                (Sel::Robot | Sel::Start, Grip::Body) => {
                    let (x, y) = ((mx - d.offset.0).clamp(0.0, aw), (my - d.offset.1).clamp(0.0, ah));
                    if d.target == Sel::Robot {
                        let th = self.e.w.th;
                        self.set_robot_raw(x, y, th);
                        if d.linked {
                            self.e.p.start_pose = [x, y, th];
                        }
                    } else {
                        let th = self.e.p.start_pose[2];
                        self.set_start(x, y, th, false);
                    }
                }
                (Sel::Robot | Sel::Start, _) => {
                    let th = snap((my - d.pivot.1).atan2(mx - d.pivot.0).to_degrees(), shift).to_radians();
                    let (x, y) = (d.pivot.0 - BODY_MID * th.cos(), d.pivot.1 - BODY_MID * th.sin());
                    if d.target == Sel::Robot {
                        self.set_robot_raw(x, y, th);
                        if d.linked {
                            self.e.p.start_pose = [x, y, th];
                        }
                    } else {
                        self.set_start(x, y, th, false);
                    }
                }
                (Sel::Obstacle(i), grip) => {
                    if let Some(o) = self.e.p.obstacles.get_mut(i) {
                        match grip {
                            Grip::Body => o.set_center((mx - d.offset.0).clamp(0.0, aw), (my - d.offset.1).clamp(0.0, ah)),
                            Grip::Rotate => {
                                let (cx, cy) = o.center();
                                o.angle_deg = wrap_deg(snap((my - cy).atan2(mx - cx).to_degrees() - 90.0, shift));
                            }
                            Grip::Resize => {
                                let (lx, ly) = o.to_local(mx, my);
                                let round = |v: f64| if shift { (v * 100.0).round() / 100.0 } else { v };
                                match o.forme {
                                    Forme::Rectangle => o.set_size(round(2.0 * lx.abs()), round(2.0 * ly.abs())),
                                    Forme::Cercle => {
                                        let dd = round(2.0 * lx.hypot(ly));
                                        o.set_size(dd, dd);
                                    }
                                }
                            }
                        }
                    }
                }
                (Sel::None, _) => {}
            }
        }
        if resp.drag_stopped() {
            if let Some(d) = self.drag.take() {
                if d.target == Sel::Start {
                    self.e.resolve_start();
                }
                if d.linked {
                    self.e.resolve_robot();
                    self.e.p.start_pose = [self.e.w.x, self.e.w.y, self.e.w.th];
                }
            }
        }

        // ---------- clics ----------
        if resp.clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                self.sel = hit(self, pos).0;
            }
        }
        if resp.double_clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                if hit(self, pos).0 == Sel::None {
                    let (mx, my) = to_m(pos);
                    self.add_obstacle(Obstacle::rect(mx, my, 0.2, 0.2));
                }
            }
        }
        if resp.secondary_clicked() {
            if let Some(pos) = resp.interact_pointer_pos() {
                self.ctx_target = hit(self, pos).0;
                self.ctx_pos = to_m(pos);
                if self.ctx_target != Sel::None {
                    self.sel = self.ctx_target;
                }
            }
        }
        resp.context_menu(|ui| self.context_menu(ui));

        // molette : tourner le robot (ou le depart) ou l'obstacle survole
        if let (Some(pos), Some((target, _))) = (resp.hover_pos(), hover) {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y) as f64;
            if scroll != 0.0 && self.drag.is_none() {
                let delta = scroll * 0.4;
                let _ = pos;
                match target {
                    Sel::Robot => {
                        let w = &self.e.w;
                        let (cx, cy) = body_center(w.x, w.y, w.th);
                        let th = w.th + delta.to_radians();
                        let (x, y) = (cx - BODY_MID * th.cos(), cy - BODY_MID * th.sin());
                        self.set_robot_raw(x, y, th);
                        if linked_now {
                            self.e.p.start_pose = [x, y, th];
                        }
                    }
                    Sel::Start => {
                        let [sx, sy, sth] = self.e.p.start_pose;
                        let (cx, cy) = body_center(sx, sy, sth);
                        let th = sth + delta.to_radians();
                        self.set_start(cx - BODY_MID * th.cos(), cy - BODY_MID * th.sin(), th, false);
                    }
                    Sel::Obstacle(i) => {
                        if let Some(o) = self.e.p.obstacles.get_mut(i) {
                            o.angle_deg = wrap_deg(o.angle_deg + delta);
                        }
                    }
                    Sel::None => {}
                }
            }
        }

        // ---------- curseur ----------
        let cur = match (self.drag.map(|d| d.grip), hover) {
            (Some(Grip::Body), _) => CursorIcon::Grabbing,
            (Some(Grip::Rotate), _) | (None, Some((_, Grip::Rotate))) => CursorIcon::Crosshair,
            (Some(Grip::Resize), _) | (None, Some((_, Grip::Resize))) => CursorIcon::ResizeNwSe,
            (None, Some((Sel::None, _))) | (None, None) => CursorIcon::Default,
            (None, Some(_)) => CursorIcon::Grab,
        };
        if resp.hovered() || self.drag.is_some() {
            ui.ctx().set_cursor_icon(cur);
        }

        // ========== dessin ==========
        let p = &self.e.p;
        let w = &self.e.w;
        let arena_rect = egui::Rect::from_min_max(to_px(0.0, ah), to_px(aw, 0.0));
        painter.rect_filled(arena_rect, 0.0, Color32::from_rgb(18, 24, 48));
        let grid = Stroke::new(1.0, Color32::from_rgb(34, 42, 72));
        let mut g = 0.5;
        while g < aw {
            painter.line_segment([to_px(g, 0.0), to_px(g, ah)], grid);
            g += 0.5;
        }
        g = 0.5;
        while g < ah {
            painter.line_segment([to_px(0.0, g), to_px(aw, g)], grid);
            g += 0.5;
        }
        painter.rect_stroke(arena_rect, 0.0, Stroke::new(4.0, Color32::from_rgb(200, 200, 210)), egui::StrokeKind::Outside);

        // obstacles
        for (i, o) in p.obstacles.iter().enumerate() {
            let pts: Vec<Pos2> = o.polygon().iter().map(|&(x, y)| to_px(x, y)).collect();
            let selected = self.sel == Sel::Obstacle(i);
            let hovered = matches!(hover, Some((Sel::Obstacle(k), _)) if k == i);
            let stroke = if selected {
                Stroke::new(2.5, COL_SEL)
            } else if hovered {
                Stroke::new(1.5, Color32::WHITE)
            } else {
                Stroke::NONE
            };
            painter.add(Shape::convex_polygon(pts, COL_OBST, stroke));
        }

        // trace
        if self.e.trail.len() > 1 {
            let pts: Vec<Pos2> = self.e.trail.iter().map(|&(x, y)| to_px(x, y)).collect();
            painter.add(Shape::line(pts, Stroke::new(1.5, Color32::from_rgb(90, 200, 120))));
        }

        // position de depart (fantome en pointilles), si le robot n'y est pas
        let [sx, sy, sth] = p.start_pose;
        let start_ok = self.start_valid();
        let start_col = if start_ok { COL_START } else { Color32::from_rgb(255, 90, 90) };
        if !linked_now {
            let mut ghost: Vec<Pos2> = World::body(sx, sy, sth, 0.0).iter().map(|&(x, y)| to_px(x, y)).collect();
            ghost.push(ghost[0]);
            let width = if self.sel == Sel::Start { 2.5 } else { 1.5 };
            painter.extend(Shape::dashed_line(&ghost, Stroke::new(width, start_col), 6.0, 4.0));
            let (cx, cy) = body_center(sx, sy, sth);
            painter.text(to_px(cx, cy), egui::Align2::CENTER_CENTER, "DÉPART", egui::FontId::proportional(11.0), start_col);
        }

        // faisceaux des capteurs
        for i in 0..2 {
            let (ox, oy, ang) = w.sensor_pose(p, i);
            let col = if i == 0 { COL_G } else { COL_D };
            let end = w.hit[i].unwrap_or((ox + sim::SENSOR_MAX * ang.cos(), oy + sim::SENSOR_MAX * ang.sin()));
            painter.line_segment([to_px(ox, oy), to_px(end.0, end.1)], Stroke::new(1.0, col.gamma_multiply(0.6)));
            if w.hit[i].is_some() {
                painter.circle_filled(to_px(end.0, end.1), 3.5, col);
            }
        }

        // robot
        let body: Vec<Pos2> = World::body(w.x, w.y, w.th, 0.0).iter().map(|&(x, y)| to_px(x, y)).collect();
        let body_col = if w.blocked { Color32::from_rgb(170, 60, 60) } else { Color32::from_rgb(90, 100, 115) };
        let outline = if self.sel == Sel::Robot { Stroke::new(2.5, COL_SEL) } else { Stroke::new(1.5, Color32::WHITE) };
        painter.add(Shape::convex_polygon(body, body_col, outline));
        let (s, c) = w.th.sin_cos();
        let tf = |lx: f64, ly: f64| to_px(w.x + lx * c - ly * s, w.y + lx * s + ly * c);
        let b2 = p.track_mm / 2000.0;
        let r = p.wheel_diam_mm / 2000.0;
        for (i, side) in [1.0, -1.0].into_iter().enumerate() {
            let col = if i == 0 { COL_G } else { COL_D };
            painter.line_segment([tf(-r, side * b2), tf(r, side * b2)], Stroke::new((0.02 * scale).max(3.0) as f32, col));
            painter.circle_filled(tf(sim::SENSOR_X, side * sim::SENSOR_Y), 4.0, col);
        }
        painter.line_segment([tf(0.03, 0.0), tf(0.15, 0.0)], Stroke::new(2.0, Color32::WHITE));
        painter.line_segment([tf(0.15, 0.0), tf(0.11, 0.03)], Stroke::new(2.0, Color32::WHITE));
        painter.line_segment([tf(0.15, 0.0), tf(0.11, -0.03)], Stroke::new(2.0, Color32::WHITE));
        if w.bumper {
            painter.line_segment([tf(sim::BODY_FRONT + 0.01, -0.1), tf(sim::BODY_FRONT + 0.01, 0.1)], Stroke::new(4.0, Color32::RED));
        }
        if linked_now {
            painter.text(tf(-sim::BODY_REAR - 0.02, 0.0), egui::Align2::RIGHT_CENTER, "départ", egui::FontId::proportional(11.0), start_col);
        }

        // poignees de rotation
        let hovered_grip = |t: Sel, g: Grip| self.drag.map(|d| (d.target, d.grip)) == Some((t, g)) || hover == Some((t, g));
        let draw_rot = |center: (f64, f64), handle: (f64, f64), col: Color32, active: bool| {
            let (hc, hp) = (to_px(center.0, center.1), to_px(handle.0, handle.1));
            painter.line_segment([hc, hp], Stroke::new(1.5, col.gamma_multiply(0.8)));
            let rad = if active { 10.0 } else { 8.0 };
            painter.circle(hp, rad, Color32::from_rgb(30, 34, 50), Stroke::new(2.0, col));
            painter.text(hp, egui::Align2::CENTER_CENTER, "⟳", egui::FontId::proportional(12.0), col);
        };
        let (cx, cy) = body_center(w.x, w.y, w.th);
        let front = (cx + (sim::BODY_FRONT - BODY_MID) * w.th.cos(), cy + (sim::BODY_FRONT - BODY_MID) * w.th.sin());
        draw_rot(front, robot_handle(w.x, w.y, w.th), Color32::WHITE, hovered_grip(Sel::Robot, Grip::Rotate));
        if !linked_now {
            let (gx, gy) = body_center(sx, sy, sth);
            let gfront = (gx + (sim::BODY_FRONT - BODY_MID) * sth.cos(), gy + (sim::BODY_FRONT - BODY_MID) * sth.sin());
            draw_rot(gfront, robot_handle(sx, sy, sth), start_col, hovered_grip(Sel::Start, Grip::Rotate));
        }
        if let Sel::Obstacle(i) = self.sel {
            if let Some(o) = p.obstacles.get(i) {
                let (rot, size) = obst_handles(o);
                if let Some(rh) = rot {
                    draw_rot(o.to_world(0.0, o.h / 2.0), rh, COL_SEL, hovered_grip(Sel::Obstacle(i), Grip::Rotate));
                }
                let sp = to_px(size.0, size.1);
                let half = if hovered_grip(Sel::Obstacle(i), Grip::Resize) { 7.0 } else { 5.5 };
                painter.rect_filled(egui::Rect::from_center_size(sp, Vec2::splat(half * 2.0)), 1.0, COL_SEL);
                // dimensions, affichees sous l'obstacle sur fond sombre (lisibles meme sur un petit obstacle)
                let label = match o.forme {
                    Forme::Rectangle => format!("{:.0} × {:.0} cm   {:.0}°", o.w * 100.0, o.h * 100.0, o.angle_deg),
                    Forme::Cercle => format!("Ø {:.0} cm", o.w * 100.0),
                };
                let poly = o.polygon();
                let low = poly.iter().map(|&(x, y)| to_px(x, y)).fold(Pos2::new(0.0, f32::MIN), |a, b| if b.y > a.y { b } else { a });
                let cx = to_px(o.center().0, o.center().1).x;
                let galley = painter.layout_no_wrap(label, egui::FontId::proportional(12.0), COL_SEL);
                let pos = Pos2::new(cx - galley.size().x / 2.0, low.y + 6.0);
                painter.rect_filled(egui::Rect::from_min_size(pos, galley.size()).expand(3.0), 4.0, Color32::from_black_alpha(200));
                painter.galley(pos, galley, COL_SEL);
            }
        }

        // ---------- en-tete et aide contextuelle ----------
        painter.text(
            arena_rect.left_top() + Vec2::new(8.0, 8.0),
            egui::Align2::LEFT_TOP,
            format!("{aw:.1} m × {ah:.1} m   —   bleu : gauche, orange : droite"),
            egui::FontId::proportional(13.0),
            Color32::from_gray(190),
        );
        let state = self.drag.map(|d| (d.target, d.grip)).or(hover);
        let help = match state {
            Some((Sel::Robot, Grip::Rotate)) | Some((Sel::Start, Grip::Rotate)) => "Glisser : tourner   •   Maj : par pas de 15°",
            Some((Sel::Robot, _)) if linked_now => "Glisser : déplacer le robot ET sa position de départ   •   Molette ou poignée ⟳ : tourner   •   Clic droit : menu",
            Some((Sel::Robot, _)) => "Glisser : déplacer le robot   •   Molette ou poignée ⟳ : tourner   •   Clic droit : menu",
            Some((Sel::Start, _)) => "Position de départ — glisser : déplacer   •   Molette ou poignée ⟳ : tourner",
            Some((Sel::Obstacle(_), Grip::Resize)) => "Glisser : redimensionner   •   Maj : au cm près",
            Some((Sel::Obstacle(_), Grip::Rotate)) => "Glisser : tourner l'obstacle   •   Maj : par pas de 15°",
            Some((Sel::Obstacle(_), _)) => "Clic : modifier   •   Glisser : déplacer   •   Molette : tourner   •   Suppr : effacer   •   Clic droit : menu",
            _ => "Double-clic : ajouter un obstacle   •   Clic droit : menu   •   Espace : pause / lecture",
        };
        let galley = painter.layout_no_wrap(help.to_owned(), egui::FontId::proportional(14.0), Color32::WHITE);
        let pos = Pos2::new(arena_rect.center().x - galley.size().x / 2.0, arena_rect.bottom() + 8.0);
        let bg = egui::Rect::from_min_size(pos, galley.size()).expand2(Vec2::new(10.0, 5.0));
        if bg.bottom() > resp.rect.bottom() {
            // pas la place sous l'arene : on l'affiche dedans, en bas
            let pos = Pos2::new(pos.x, arena_rect.bottom() - galley.size().y - 12.0);
            let bg = egui::Rect::from_min_size(pos, galley.size()).expand2(Vec2::new(10.0, 5.0));
            painter.rect_filled(bg, 6.0, Color32::from_black_alpha(190));
            painter.galley(pos, galley, Color32::WHITE);
        } else {
            painter.rect_filled(bg, 6.0, Color32::from_black_alpha(190));
            painter.galley(pos, galley, Color32::WHITE);
        }
    }

    fn context_menu(&mut self, ui: &mut egui::Ui) {
        let (mx, my) = self.ctx_pos;
        match self.ctx_target {
            Sel::Obstacle(i) if i < self.e.p.obstacles.len() => {
                ui.label(egui::RichText::new(format!("Obstacle n° {}", i + 1)).strong());
                let forme = self.e.p.obstacles[i].forme;
                if ui.add_enabled(forme != Forme::Rectangle, egui::Button::new("▭ Rectangle")).clicked() {
                    self.e.p.obstacles[i].set_forme(Forme::Rectangle);
                    ui.close();
                }
                if ui.add_enabled(forme != Forme::Cercle, egui::Button::new("◯ Cylindre")).clicked() {
                    self.e.p.obstacles[i].set_forme(Forme::Cercle);
                    ui.close();
                }
                if ui.button("↺ Remettre droit (0°)").clicked() {
                    self.e.p.obstacles[i].angle_deg = 0.0;
                    ui.close();
                }
                ui.separator();
                if ui.button("Dupliquer   (Ctrl+D)").clicked() {
                    self.duplicate_obstacle(i);
                    ui.close();
                }
                if ui.button("🗑 Supprimer   (Suppr)").clicked() {
                    self.delete_obstacle(i);
                    ui.close();
                }
            }
            Sel::Robot | Sel::Start => {
                if ui.button("Mettre le robot au départ").clicked() {
                    let [x, y, th] = self.e.p.start_pose;
                    self.e.place_robot(x, y, th);
                    ui.close();
                }
                if ui.button("Le départ = position actuelle du robot").clicked() {
                    self.e.p.start_pose = [self.e.w.x, self.e.w.y, self.e.w.th];
                    ui.close();
                }
                ui.separator();
                for (label, deg) in [("Orienter vers la droite →", 0.0), ("Orienter vers le haut ↑", 90.0), ("Orienter vers la gauche ←", 180.0), ("Orienter vers le bas ↓", -90.0)] {
                    if ui.button(label).clicked() {
                        let linked = self.robot_at_start();
                        let (x, y, th) = if self.ctx_target == Sel::Start { (self.e.p.start_pose[0], self.e.p.start_pose[1], self.e.p.start_pose[2]) } else { (self.e.w.x, self.e.w.y, self.e.w.th) };
                        let (cx, cy) = body_center(x, y, th);
                        let nth = f64::to_radians(deg);
                        let (nx, ny) = (cx - BODY_MID * nth.cos(), cy - BODY_MID * nth.sin());
                        if self.ctx_target == Sel::Start || linked {
                            self.e.p.start_pose = [nx, ny, nth];
                            self.e.resolve_start();
                        }
                        if self.ctx_target == Sel::Robot || linked {
                            self.e.place_robot(nx, ny, nth);
                        }
                        ui.close();
                    }
                }
            }
            _ => {
                ui.label(egui::RichText::new("Ajouter ici").strong());
                if ui.button("▭ Bloc 20 × 20 cm").clicked() {
                    self.add_obstacle(Obstacle::rect(mx, my, 0.2, 0.2));
                    ui.close();
                }
                if ui.button("◯ Cylindre Ø 15 cm").clicked() {
                    self.add_obstacle(Obstacle::cercle(mx, my, 0.15));
                    ui.close();
                }
                if ui.button("▬ Mur 60 × 4 cm").clicked() {
                    self.add_obstacle(Obstacle::rect(mx, my, 0.6, 0.04));
                    ui.close();
                }
                ui.separator();
                if ui.button("Placer le départ ici").clicked() {
                    let th = self.e.p.start_pose[2];
                    let linked = self.robot_at_start();
                    self.e.p.start_pose = [mx - BODY_MID * th.cos(), my - BODY_MID * th.sin(), th];
                    self.e.resolve_start();
                    if linked {
                        let [x, y, th] = self.e.p.start_pose;
                        self.e.place_robot(x, y, th);
                    }
                    ui.close();
                }
            }
        }
    }
}
