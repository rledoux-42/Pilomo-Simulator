//! Modele physique : moteurs CC + reducteurs, robot a deux roues independantes,
//! capteurs de distance GP2, interrupteurs de choc, arene avec bordures.
use serde::{Deserialize, Serialize};

pub const DT: f64 = 0.001; // pas de simulation : 1 ms

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Gp2 {
    /// GP2Y0A21 : 10 a 80 cm
    A21,
    /// GP2Y0A41 : 4 a 30 cm
    A41,
    /// GP2Y0A02 : 20 a 150 cm (courbe d = 62,3 x V^-1,07 mesuree en TP)
    A02,
}

#[derive(Clone, Copy, PartialEq, Debug, Default, Serialize, Deserialize)]
pub enum Forme {
    #[default]
    Rectangle,
    /// cylindre : diametre = largeur
    Cercle,
}

/// Obstacle pose dans l'arene. (x, y) = coin bas-gauche de la boite avant rotation,
/// la rotation se fait autour du centre. (Format compatible avec les anciens reglages.)
#[derive(Clone, Copy, PartialEq, Debug, Serialize, Deserialize)]
pub struct Obstacle {
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
    #[serde(default)]
    pub angle_deg: f64,
    #[serde(default)]
    pub forme: Forme,
}

pub const OBST_MIN: f64 = 0.03;
const CIRCLE_SIDES: usize = 32;

impl Obstacle {
    pub fn rect(cx: f64, cy: f64, w: f64, h: f64) -> Self {
        Obstacle { x: cx - w / 2.0, y: cy - h / 2.0, w, h, angle_deg: 0.0, forme: Forme::Rectangle }
    }
    pub fn cercle(cx: f64, cy: f64, diam: f64) -> Self {
        Obstacle { x: cx - diam / 2.0, y: cy - diam / 2.0, w: diam, h: diam, angle_deg: 0.0, forme: Forme::Cercle }
    }
    pub fn center(&self) -> (f64, f64) {
        (self.x + self.w / 2.0, self.y + self.h / 2.0)
    }
    pub fn set_center(&mut self, cx: f64, cy: f64) {
        self.x = cx - self.w / 2.0;
        self.y = cy - self.h / 2.0;
    }
    /// Change la taille en gardant le meme centre.
    pub fn set_size(&mut self, w: f64, h: f64) {
        let (cx, cy) = self.center();
        self.w = w.max(OBST_MIN);
        self.h = if self.forme == Forme::Cercle { self.w } else { h.max(OBST_MIN) };
        self.set_center(cx, cy);
    }
    pub fn set_forme(&mut self, f: Forme) {
        self.forme = f;
        if f == Forme::Cercle {
            let d = self.w.max(self.h);
            self.set_size(d, d);
        }
    }
    /// Point du repere local de l'obstacle (centre, axes tournes) vers le repere de l'arene.
    pub fn to_world(&self, lx: f64, ly: f64) -> (f64, f64) {
        let (cx, cy) = self.center();
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        (cx + lx * c - ly * s, cy + lx * s + ly * c)
    }
    /// Point de l'arene vers le repere local de l'obstacle.
    pub fn to_local(&self, x: f64, y: f64) -> (f64, f64) {
        let (cx, cy) = self.center();
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        let (dx, dy) = (x - cx, y - cy);
        (dx * c + dy * s, -dx * s + dy * c)
    }
    /// Contour (polygone convexe, sens trigonometrique). Un cercle est approche par 32 cotes.
    pub fn polygon(&self) -> Vec<(f64, f64)> {
        let (hw, hh) = (self.w / 2.0, self.h / 2.0);
        match self.forme {
            Forme::Rectangle => vec![self.to_world(-hw, -hh), self.to_world(hw, -hh), self.to_world(hw, hh), self.to_world(-hw, hh)],
            Forme::Cercle => (0..CIRCLE_SIDES)
                .map(|k| {
                    let a = k as f64 * std::f64::consts::TAU / CIRCLE_SIDES as f64;
                    // rayon corrige pour que le polygone ait la meme surface que le cercle
                    let r = hw * 1.0032;
                    self.to_world(r * a.cos(), r * a.sin())
                })
                .collect(),
        }
    }
    pub fn contains(&self, x: f64, y: f64) -> bool {
        let (lx, ly) = self.to_local(x, y);
        match self.forme {
            Forme::Rectangle => lx.abs() <= self.w / 2.0 && ly.abs() <= self.h / 2.0,
            Forme::Cercle => lx.hypot(ly) <= self.w / 2.0,
        }
    }
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Params {
    // --- arene ---
    pub arena_w: f64,
    pub arena_h: f64,
    pub obstacles: Vec<Obstacle>,
    pub start_pose: [f64; 3],
    // --- mecanique ---
    pub ratio: f64,
    pub wheel_diam_mm: f64,
    pub track_mm: f64,
    pub mass_kg: f64,
    pub gear_eff: f64,
    pub roll_n: f64,
    // --- moteur RE-385 (a 12 V) ---
    pub vbat: f64,
    pub n0_rpm: f64,
    pub stall_a: f64,
    pub i0_a: f64,
    /// vitesse relative de chaque moteur [gauche, droit] en % : deux moteurs « identiques » ne le sont jamais
    pub motor_pct: [f64; 2],
    // --- capteurs ---
    pub gp2: Gp2,
    pub sensor_angle_deg: f64,
    pub sensor_noise_mv: f64,
    // --- brochage ---
    pub pin_mli_g: usize,
    pub pin_mli_d: usize,
    pub pin_gp2_g: usize,
    pub pin_gp2_d: usize,
    pub pin_start: usize,
    pub pin_stop: usize,
    pub start_active_low: bool,
    pub stop_active_low: bool,
    pub mli_inversee: bool,
    // --- simulation ---
    pub speed: f64,
    pub sketch_path: String,
    pub auto_reload: bool,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            arena_w: 2.0,
            arena_h: 1.5,
            obstacles: vec![Obstacle::rect(1.0, 1.1, 0.2, 0.2)],
            start_pose: [0.3, 0.75, 0.0],
            ratio: 50.0,
            wheel_diam_mm: 70.0,
            track_mm: 180.0,
            mass_kg: 3.0,
            gear_eff: 0.65,
            roll_n: 0.3,
            vbat: 12.0,
            n0_rpm: 11646.0,
            stall_a: 4.62,
            i0_a: 0.18,
            motor_pct: [100.0, 100.0],
            gp2: Gp2::A21,
            sensor_angle_deg: 20.0,
            sensor_noise_mv: 8.0,
            pin_mli_g: 6,
            pin_mli_d: 5,
            pin_gp2_g: 21, // A7
            pin_gp2_d: 20, // A6
            pin_start: 4,
            pin_stop: 3,
            start_active_low: true,
            stop_active_low: true,
            mli_inversee: false,
            speed: 1.0,
            sketch_path: String::new(),
            auto_reload: true,
        }
    }
}

// Geometrie du robot (m), reperee par rapport au milieu de l'axe des roues (roues a l'arriere).
pub const BODY_REAR: f64 = 0.04;
pub const BODY_FRONT: f64 = 0.21;
pub const BODY_HALF_W: f64 = 0.10;
pub const SENSOR_X: f64 = 0.20;
pub const SENSOR_Y: f64 = 0.075;
pub const WHISKER: f64 = 0.02;
pub const SENSOR_MAX: f64 = 1.5;

pub struct World {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub th: f64,
    /// vitesses lineaires des roues [gauche, droite] (m/s)
    pub v: [f64; 2],
    pub current: [f64; 2],
    pub duty: [f64; 2],
    pub dist: [f64; 2],
    pub volts: [f64; 2],
    pub hit: [Option<(f64, f64)>; 2],
    pub bumper: bool,
    pub blocked: bool,
    pub odo: f64,
    pub moving_time: f64,
    rng: u64,
}

impl World {
    pub fn new(p: &Params) -> Self {
        let mut w = World {
            t: 0.0,
            x: p.start_pose[0],
            y: p.start_pose[1],
            th: p.start_pose[2],
            v: [0.0; 2],
            current: [0.0; 2],
            duty: [0.0; 2],
            dist: [SENSOR_MAX; 2],
            volts: [0.0; 2],
            hit: [None; 2],
            bumper: false,
            blocked: false,
            odo: 0.0,
            moving_time: 0.0,
            rng: 0x9E3779B97F4A7C15,
        };
        let (x, y, th) = (w.x, w.y, w.th);
        w.place(p, x, y, th);
        w
    }

    pub fn speed(&self) -> f64 {
        0.5 * (self.v[0] + self.v[1])
    }
    pub fn mean_speed(&self) -> f64 {
        if self.moving_time > 0.0 {
            self.odo / self.moving_time
        } else {
            0.0
        }
    }

    fn rand(&mut self) -> f64 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        (self.rng >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Avance d'un pas de 1 ms. `duty` = rapport cyclique applique a [moteur gauche, moteur droit].
    pub fn step(&mut self, p: &Params, duty: [f64; 2]) {
        let r = p.wheel_diam_mm / 2000.0;
        let b = p.track_mm / 1000.0;
        let n = p.ratio.max(0.1);
        let m = p.mass_kg.max(0.1);
        let iz = m * (0.25f64.powi(2) + 0.20f64.powi(2)) / 12.0;
        // Constantes du moteur tirees de la fiche technique (vitesse a vide, courants a 12 V)
        let res = 12.0 / p.stall_a.max(0.1);
        let w0 = p.n0_rpm * std::f64::consts::TAU / 60.0;
        let k = (12.0 - p.i0_a * res) / w0;
        let tau0 = k * p.i0_a; // couple de frottement du moteur
        let fc = p.roll_n + tau0 * n / r; // frottement sec ramene a la roue (N)

        let mut fm = [0.0; 2];
        for i in 0..2 {
            let d = if p.mli_inversee { 1.0 - duty[i] } else { duty[i] }.clamp(0.0, 1.0);
            self.duty[i] = d;
            let wm = self.v[i] / r * n;
            // Hacheur a un seul transistor + diode de roue libre : le courant ne peut pas s'inverser
            // un moteur a f % recoit l'equivalent de f % de la tension : vitesse et couple reduits d'autant
            let f = p.motor_pct[i].clamp(50.0, 150.0) / 100.0;
            let cur = ((d * p.vbat * f - k * wm) / res).max(0.0);
            self.current[i] = cur;
            fm[i] = k * cur * n * p.gear_eff / r;
        }

        const EPS: f64 = 1e-4;
        let a = 1.0 / m;
        let bb = (b / 2.0).powi(2) / iz;
        let stopped = [self.v[0].abs() < EPS, self.v[1].abs() < EPS];
        let mut f = [0.0; 2];
        for i in 0..2 {
            f[i] = if stopped[i] { (-fm[i]).clamp(-fc, fc) } else { -self.v[i].signum() * fc };
        }
        for _ in 0..3 {
            for i in 0..2 {
                if stopped[i] {
                    let j = 1 - i;
                    let fj = fm[j] + f[j];
                    f[i] = (-fm[i] - fj * (a - bb) / (a + bb)).clamp(-fc, fc);
                }
            }
        }
        let ft = [fm[0] + f[0], fm[1] + f[1]];
        let dv = [ft[0] * (a + bb) + ft[1] * (a - bb), ft[1] * (a + bb) + ft[0] * (a - bb)];
        for i in 0..2 {
            let nv = self.v[i] + dv[i] * DT;
            self.v[i] = if stopped[i] {
                if (dv[i] * DT).abs() < 1e-7 {
                    0.0
                } else {
                    nv
                }
            } else if nv * self.v[i] < 0.0 {
                0.0
            } else {
                nv
            };
        }

        let vlin = 0.5 * (self.v[0] + self.v[1]);
        let om = (self.v[1] - self.v[0]) / b;
        let nth = self.th + om * DT;
        let nx = self.x + vlin * nth.cos() * DT;
        let ny = self.y + vlin * nth.sin() * DT;
        // Contact avec une bordure : le robot ne traverse pas, mais il peut encore glisser.
        // On essaie d'abord le deplacement complet, puis la rotation seule, puis la translation seule.
        let dist = vlin.abs() * DT;
        // Si le robot est deja dans un obstacle (place la par l'utilisateur, arene retrecie...),
        // on le laisse bouger librement pour qu'il puisse en sortir au lieu de rester fige.
        let stuck_inside = self.collides(p, self.x, self.y, self.th);
        if stuck_inside || !self.collides(p, nx, ny, nth) {
            self.blocked = false;
            self.x = nx;
            self.y = ny;
            self.th = nth;
            self.odo += dist;
            if vlin.abs() > 1e-3 {
                self.moving_time += DT;
            }
        } else if om != 0.0 && !self.collides(p, self.x, self.y, nth) {
            // le robot frotte contre l'obstacle et pivote : les roues sont fortement freinees
            self.blocked = true;
            self.th = nth;
            self.v = [self.v[0] * 0.98, self.v[1] * 0.98];
        } else if vlin != 0.0 && !self.collides(p, nx, ny, self.th) {
            self.blocked = true;
            self.x = nx;
            self.y = ny;
            self.odo += dist;
            self.v = [vlin, vlin];
        } else {
            self.v = [0.0; 2];
            self.blocked = true;
        }
        self.t += DT;
        self.sense(p);
    }

    pub fn body(x: f64, y: f64, th: f64, extra_front: f64) -> [(f64, f64); 4] {
        let (s, c) = th.sin_cos();
        let tf = |lx: f64, ly: f64| (x + lx * c - ly * s, y + lx * s + ly * c);
        [
            tf(-BODY_REAR, -BODY_HALF_W),
            tf(BODY_FRONT + extra_front, -BODY_HALF_W),
            tf(BODY_FRONT + extra_front, BODY_HALF_W),
            tf(-BODY_REAR, BODY_HALF_W),
        ]
    }

    /// Tous les segments solides : bordure de l'arene + contour des obstacles.
    pub fn walls(p: &Params) -> Vec<[(f64, f64); 2]> {
        let mut v = Vec::new();
        let mut poly = |c: Vec<(f64, f64)>| {
            for i in 0..c.len() {
                v.push([c[i], c[(i + 1) % c.len()]]);
            }
        };
        poly(vec![(0.0, 0.0), (p.arena_w, 0.0), (p.arena_w, p.arena_h), (0.0, p.arena_h)]);
        for o in &p.obstacles {
            poly(o.polygon());
        }
        v
    }

    fn poly_hits(p: &Params, poly: &[(f64, f64); 4]) -> bool {
        for &(px, py) in poly {
            if px < 0.0 || py < 0.0 || px > p.arena_w || py > p.arena_h {
                return true;
            }
        }
        for o in &p.obstacles {
            if poly.iter().any(|&(px, py)| o.contains(px, py)) {
                return true;
            }
            let op = o.polygon();
            // obstacle plus petit que le robot, entierement dessous
            if op.iter().any(|&q| in_convex(poly, q)) {
                return true;
            }
            for i in 0..4 {
                let (a, b) = (poly[i], poly[(i + 1) % 4]);
                for k in 0..op.len() {
                    if seg_seg(a, b, op[k], op[(k + 1) % op.len()]) {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn collides(&self, p: &Params, x: f64, y: f64, th: f64) -> bool {
        Self::poly_hits(p, &Self::body(x, y, th, 0.0))
    }

    /// Cherche la position libre la plus proche (meme orientation), en spirale autour de (x, y).
    pub fn free_spot(&self, p: &Params, x: f64, y: f64, th: f64) -> Option<(f64, f64)> {
        if !self.collides(p, x, y, th) {
            return Some((x, y));
        }
        // hors de l'arene : on part du point le plus proche a l'interieur
        let m = BODY_FRONT;
        let (x, y) = (x.clamp(m.min(p.arena_w / 2.0), (p.arena_w - m).max(p.arena_w / 2.0)), y.clamp(m.min(p.arena_h / 2.0), (p.arena_h - m).max(p.arena_h / 2.0)));
        if !self.collides(p, x, y, th) {
            return Some((x, y));
        }
        let max_r = p.arena_w.hypot(p.arena_h);
        let mut r = 0.01;
        while r <= max_r {
            let n = ((r * 60.0) as usize).max(12);
            for k in 0..n {
                let a = k as f64 * std::f64::consts::TAU / n as f64;
                let (nx, ny) = (x + r * a.cos(), y + r * a.sin());
                if !self.collides(p, nx, ny, th) {
                    return Some((nx, ny));
                }
            }
            r += if r < 0.3 { 0.01 } else { 0.02 };
        }
        None
    }

    /// Place le robot (action de l'utilisateur). S'il tombe dans un obstacle ou hors de l'arene,
    /// il est pousse vers la place libre la plus proche. Renvoie false si aucune place n'a ete trouvee.
    pub fn place(&mut self, p: &Params, x: f64, y: f64, th: f64) -> bool {
        let spot = self.free_spot(p, x, y, th);
        let (nx, ny) = spot.unwrap_or((x, y));
        self.x = nx;
        self.y = ny;
        self.th = th;
        self.v = [0.0; 2];
        self.blocked = false;
        self.sense(p);
        spot.is_some()
    }

    pub fn sensor_pose(&self, p: &Params, i: usize) -> (f64, f64, f64) {
        let side = if i == 0 { 1.0 } else { -1.0 }; // 0 = gauche (+y), 1 = droite
        let (s, c) = self.th.sin_cos();
        let (lx, ly) = (SENSOR_X, side * SENSOR_Y);
        (self.x + lx * c - ly * s, self.y + lx * s + ly * c, self.th + side * p.sensor_angle_deg.to_radians())
    }

    pub fn sense(&mut self, p: &Params) {
        let walls = Self::walls(p);
        for i in 0..2 {
            let (ox, oy, ang) = self.sensor_pose(p, i);
            let (dx, dy) = (ang.cos(), ang.sin());
            let mut best = f64::INFINITY;
            for w in &walls {
                if let Some(t) = ray_seg((ox, oy), (dx, dy), w[0], w[1]) {
                    best = best.min(t);
                }
            }
            if best <= SENSOR_MAX {
                self.dist[i] = best;
                self.hit[i] = Some((ox + dx * best, oy + dy * best));
            } else {
                self.dist[i] = SENSOR_MAX;
                self.hit[i] = None;
            }
            let noise = (self.rand() - 0.5) * 2.0 * p.sensor_noise_mv / 1000.0;
            let v = if best <= SENSOR_MAX { gp2_volts(p.gp2, best) } else { 0.2 };
            self.volts[i] = (v + noise).clamp(0.0, 5.0);
        }
        self.bumper = Self::poly_hits(p, &Self::body(self.x, self.y, self.th, WHISKER));
    }

    pub fn adc(&self, i: usize) -> u16 {
        (self.volts[i] / 5.0 * 1023.0).round().clamp(0.0, 1023.0) as u16
    }
}

/// Tension de sortie d'un GP2 (V) en fonction de la distance (m) : courbe non lineaire,
/// avec repli en dessous de la distance minimale (comme le vrai capteur).
pub fn gp2_volts(model: Gp2, d_m: f64) -> f64 {
    let d = (d_m * 100.0).max(0.0);
    let (k, e, peak_v, peak_cm) = match model {
        Gp2::A21 => (27.86, 1.0 / 1.15, 3.1, 6.0),
        Gp2::A41 => (12.08, 1.0 / 1.058, 3.0, 3.0),
        Gp2::A02 => (62.311, 1.0 / 1.070, 2.9, 15.0),
    };
    if d < peak_cm {
        peak_v * d / peak_cm
    } else {
        (k / d).powf(e).min(peak_v)
    }
}

fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn ray_seg(o: (f64, f64), d: (f64, f64), a: (f64, f64), b: (f64, f64)) -> Option<f64> {
    let e = (b.0 - a.0, b.1 - a.1);
    let den = cross(d, e);
    if den.abs() < 1e-12 {
        return None;
    }
    let ao = (a.0 - o.0, a.1 - o.1);
    let t = cross(ao, e) / den;
    let u = cross(ao, d) / den;
    if t >= 0.0 && (0.0..=1.0).contains(&u) {
        Some(t)
    } else {
        None
    }
}

/// Point dans un polygone convexe (sommets dans l'ordre, sens quelconque).
fn in_convex(poly: &[(f64, f64)], q: (f64, f64)) -> bool {
    let n = poly.len();
    let mut sign = 0.0;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let c = cross((b.0 - a.0, b.1 - a.1), (q.0 - a.0, q.1 - a.1));
        if c.abs() < 1e-12 {
            continue;
        }
        if sign == 0.0 {
            sign = c.signum();
        } else if c.signum() != sign {
            return false;
        }
    }
    true
}

fn seg_seg(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let r = (b.0 - a.0, b.1 - a.1);
    let s = (d.0 - c.0, d.1 - c.1);
    let den = cross(r, s);
    if den.abs() < 1e-12 {
        return false;
    }
    let ca = (c.0 - a.0, c.1 - a.1);
    let t = cross(ca, s) / den;
    let u = cross(ca, r) / den;
    (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Grande arene vide, robot au milieu, capteurs sans bruit.
    fn params() -> Params {
        Params { arena_w: 8.0, arena_h: 4.0, obstacles: vec![], start_pose: [1.0, 2.0, 0.0], sensor_noise_mv: 0.0, ..Params::default() }
    }

    fn run(w: &mut World, p: &Params, duty: [f64; 2], secs: f64) {
        for _ in 0..(secs / DT) as usize {
            w.step(p, duty);
        }
    }

    #[test]
    fn gp2_a21_suit_la_fiche_technique() {
        let v10 = gp2_volts(Gp2::A21, 0.10);
        let v80 = gp2_volts(Gp2::A21, 0.80);
        assert!((2.2..2.7).contains(&v10), "10 cm -> {v10} V");
        assert!((0.3..0.5).contains(&v80), "80 cm -> {v80} V");
    }

    #[test]
    fn gp2_decroit_avec_la_distance_dans_sa_plage() {
        for model in [Gp2::A21, Gp2::A41] {
            let (min, max) = if model == Gp2::A21 { (0.10, 0.80) } else { (0.04, 0.30) };
            let mut prev = f64::INFINITY;
            let mut d = min;
            while d <= max {
                let v = gp2_volts(model, d);
                assert!(v < prev, "la tension doit baisser quand la distance augmente ({d} m)");
                prev = v;
                d += 0.01;
            }
        }
    }

    #[test]
    fn gp2_se_replie_en_dessous_de_la_distance_mini() {
        // Tout pres, le vrai capteur renvoie une tension plus faible : il "voit" l'obstacle plus loin.
        assert!(gp2_volts(Gp2::A21, 0.02) < gp2_volts(Gp2::A21, 0.08));
        assert_eq!(gp2_volts(Gp2::A21, 0.0), 0.0);
    }

    #[test]
    fn a_l_arret_sans_mli_le_robot_ne_bouge_pas() {
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [0.0, 0.0], 2.0);
        assert_eq!((w.x, w.y, w.th), (1.0, 2.0, 0.0));
        assert_eq!(w.v, [0.0, 0.0]);
        assert_eq!(w.current, [0.0, 0.0]);
    }

    #[test]
    fn deux_moteurs_egaux_donnent_une_ligne_droite() {
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [0.5, 0.5], 3.0);
        assert!(w.x > 1.5, "le robot doit avancer (x = {})", w.x);
        assert!((w.y - 2.0).abs() < 1e-9 && w.th.abs() < 1e-9, "pas de derive laterale");
        assert!((w.v[0] - w.v[1]).abs() < 1e-12);
        assert!((0.25..0.45).contains(&w.speed()), "vitesse a 50 % = {}", w.speed());
    }

    #[test]
    fn la_vitesse_a_100_pourcent_reste_sous_la_vitesse_a_vide() {
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [1.0, 1.0], 3.0);
        let r = p.wheel_diam_mm / 2000.0;
        let v_vide = p.n0_rpm * std::f64::consts::TAU / 60.0 / p.ratio * r;
        assert!(w.speed() < v_vide, "{} doit etre < {v_vide}", w.speed());
        assert!(w.speed() > 0.7 * v_vide, "{} trop lent par rapport a {v_vide}", w.speed());
    }

    #[test]
    fn la_vitesse_augmente_avec_le_rapport_cyclique() {
        let p = params();
        let mut prev = 0.0;
        for duty in [0.3, 0.5, 0.7, 1.0] {
            let mut w = World::new(&p);
            run(&mut w, &p, [duty, duty], 2.0);
            assert!(w.speed() > prev, "duty {duty} : {} <= {prev}", w.speed());
            prev = w.speed();
        }
    }

    #[test]
    fn une_petite_reduction_va_plus_vite() {
        let mut speeds = vec![];
        for ratio in [11.0, 50.0, 148.0] {
            let p = Params { ratio, ..params() };
            let mut w = World::new(&p);
            run(&mut w, &p, [1.0, 1.0], 1.2); // court : a 11:1 le robot traverse l'arene en 2 s
            assert!(!w.blocked);
            speeds.push(w.speed());
        }
        assert!(speeds[0] > speeds[1] && speeds[1] > speeds[2], "{speeds:?}");
    }

    #[test]
    fn moteur_gauche_seul_fait_tourner_a_droite() {
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [0.6, 0.0], 0.5);
        assert!(w.th < -0.2, "cap = {} rad", w.th);
        let mut w = World::new(&p);
        run(&mut w, &p, [0.0, 0.6], 0.5);
        assert!(w.th > 0.2, "cap = {} rad", w.th);
    }

    #[test]
    fn mli_coupee_le_robot_s_arrete_en_roue_libre() {
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [0.8, 0.8], 2.0);
        assert!(w.speed() > 0.3);
        run(&mut w, &p, [0.0, 0.0], 1.5);
        assert_eq!(w.v, [0.0, 0.0], "le robot doit etre arrete");
    }

    #[test]
    fn le_courant_n_est_jamais_negatif() {
        // Un seul transistor + diode de roue libre : pas de freinage par recuperation.
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [1.0, 1.0], 2.0);
        for _ in 0..500 {
            w.step(&p, [0.1, 0.1]);
            assert!(w.current[0] >= 0.0 && w.current[1] >= 0.0);
        }
    }

    #[test]
    fn le_courant_de_demarrage_vaut_le_courant_bloque() {
        let p = params();
        let mut w = World::new(&p);
        w.step(&p, [1.0, 1.0]);
        assert!((w.current[0] - p.stall_a).abs() < 0.05, "{} A", w.current[0]);
    }

    #[test]
    fn mli_inversee() {
        let p = Params { mli_inversee: true, ..params() };
        let mut w = World::new(&p);
        run(&mut w, &p, [1.0, 1.0], 1.0);
        assert_eq!(w.speed(), 0.0, "broche a 1 = moteur arrete");
        run(&mut w, &p, [0.0, 0.0], 1.0);
        assert!(w.speed() > 0.3, "broche a 0 = moteur a fond");
    }

    #[test]
    fn le_robot_ne_traverse_jamais_les_bordures() {
        let p = Params { arena_w: 1.5, arena_h: 1.5, start_pose: [0.5, 0.75, 0.3], ..params() };
        let mut w = World::new(&p);
        for i in 0..8000 {
            let duty = if (i / 1500) % 2 == 0 { [1.0, 1.0] } else { [1.0, 0.0] };
            w.step(&p, duty);
            for (x, y) in World::body(w.x, w.y, w.th, 0.0) {
                assert!((0.0..=p.arena_w).contains(&x) && (0.0..=p.arena_h).contains(&y), "coin hors arene a t = {}", w.t);
            }
        }
    }

    #[test]
    fn face_au_mur_le_choc_se_declenche_et_le_robot_est_bloque() {
        let p = Params { arena_w: 1.5, arena_h: 1.5, start_pose: [0.5, 0.75, 0.0], ..params() };
        let mut w = World::new(&p);
        assert!(!w.bumper);
        run(&mut w, &p, [0.6, 0.6], 5.0);
        assert!(w.bumper, "les moustaches doivent toucher la bordure");
        assert!(w.blocked);
        assert!(w.x + BODY_FRONT <= p.arena_w + 1e-9);
        assert!(w.x + BODY_FRONT > p.arena_w - 0.01, "le robot doit etre contre le mur");
        // moteurs bloques : le courant monte vers le courant de blocage
        assert!(w.current[0] > 2.0, "{} A", w.current[0]);
    }

    #[test]
    fn les_capteurs_mesurent_la_bonne_distance() {
        // Robot face au mur de droite, capteurs droit devant (angle 0)
        let p = Params { arena_w: 2.0, arena_h: 2.0, start_pose: [1.0, 1.0, 0.0], sensor_angle_deg: 0.0, ..params() };
        let w = World::new(&p);
        let attendu = 2.0 - (1.0 + SENSOR_X);
        for i in 0..2 {
            assert!((w.dist[i] - attendu).abs() < 1e-9, "capteur {i} : {} m", w.dist[i]);
            assert!((w.volts[i] - gp2_volts(p.gp2, attendu)).abs() < 1e-9);
            assert!(w.hit[i].is_some());
        }
    }

    #[test]
    fn les_capteurs_voient_les_obstacles() {
        let p = Params { obstacles: vec![Obstacle::rect(1.7, 2.0, 0.4, 0.4)], sensor_angle_deg: 0.0, ..params() };
        let w = World::new(&p);
        let attendu = 1.5 - (1.0 + SENSOR_X);
        assert!((w.dist[0] - attendu).abs() < 1e-9 && (w.dist[1] - attendu).abs() < 1e-9, "{:?}", w.dist);
    }

    #[test]
    fn hors_de_portee_le_capteur_renvoie_une_tension_basse() {
        let p = params(); // mur a plus de 1,5 m
        let w = World::new(&p);
        assert!(w.hit[0].is_none() && w.hit[1].is_none());
        assert!(w.volts[0] < 0.3 && w.adc(0) < 70);
    }

    #[test]
    fn la_conversion_adc_est_sur_10_bits_et_5_volts() {
        let p = Params { arena_w: 2.0, arena_h: 2.0, start_pose: [1.0, 1.0, 0.0], sensor_angle_deg: 0.0, ..params() };
        let w = World::new(&p);
        assert_eq!(w.adc(0), (w.volts[0] / 5.0 * 1023.0).round() as u16);
        assert!(w.adc(0) <= 1023);
    }

    #[test]
    fn le_capteur_gauche_est_a_gauche() {
        // Mur tout proche a gauche du robot (robot qui longe le mur du haut)
        let p = Params { arena_w: 4.0, arena_h: 2.0, start_pose: [1.0, 1.75, 0.0], sensor_angle_deg: 30.0, ..params() };
        let w = World::new(&p);
        assert!(w.dist[0] < w.dist[1], "gauche {} m, droite {} m", w.dist[0], w.dist[1]);
    }

    #[test]
    fn l_odometrie_et_la_vitesse_moyenne_sont_coherentes() {
        let p = params();
        let mut w = World::new(&p);
        run(&mut w, &p, [0.5, 0.5], 3.0);
        assert!((w.odo - (w.x - 1.0)).abs() < 1e-6, "en ligne droite, distance = deplacement");
        assert!((w.mean_speed() - w.odo / w.moving_time).abs() < 1e-12);
    }

    #[test]
    fn intersections_de_segments() {
        assert!(seg_seg((0.0, 0.0), (1.0, 1.0), (0.0, 1.0), (1.0, 0.0)));
        assert!(!seg_seg((0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)));
        assert_eq!(ray_seg((0.0, 0.0), (1.0, 0.0), (2.0, -1.0), (2.0, 1.0)), Some(2.0));
        assert_eq!(ray_seg((0.0, 0.0), (-1.0, 0.0), (2.0, -1.0), (2.0, 1.0)), None);
    }

    // ---------- obstacles : formes et rotation ----------

    #[test]
    fn le_capteur_voit_un_cylindre_a_la_bonne_distance() {
        let p = Params { obstacles: vec![Obstacle::cercle(2.0, 2.0, 0.4)], sensor_angle_deg: 0.0, start_pose: [1.0, 2.0 + SENSOR_Y, 0.0], ..params() };
        let w = World::new(&p);
        // le capteur droit est sur l'axe du cylindre : distance = (2,0 - 0,2) - (1,0 + SENSOR_X)
        let attendu = 1.8 - (1.0 + SENSOR_X);
        assert!((w.dist[1] - attendu).abs() < 0.002, "{} m au lieu de {attendu}", w.dist[1]);
    }

    #[test]
    fn un_obstacle_tourne_change_ce_que_voient_les_capteurs() {
        // Mur fin de 1 m, a 0,8 m devant le robot. Tourne de 90 deg, il devient parallele au faisceau.
        let mut o = Obstacle::rect(2.0, 2.0, 0.04, 1.0);
        let p = Params { obstacles: vec![o], sensor_angle_deg: 0.0, ..params() };
        let w = World::new(&p);
        assert!(w.dist[0] < 0.8, "mur en travers : {} m", w.dist[0]);
        o.angle_deg = 90.0;
        let p = Params { obstacles: vec![o], ..p };
        let w = World::new(&p);
        assert!(w.dist[0] > 1.4, "mur tourne de 90 deg : le faisceau passe a cote ({} m)", w.dist[0]);
    }

    #[test]
    fn contains_tient_compte_de_la_forme_et_de_l_angle() {
        let mut o = Obstacle::rect(0.0, 0.0, 1.0, 0.2);
        assert!(o.contains(0.45, 0.0) && !o.contains(0.0, 0.45));
        o.angle_deg = 90.0;
        assert!(!o.contains(0.45, 0.0) && o.contains(0.0, 0.45));
        let c = Obstacle::cercle(0.0, 0.0, 1.0);
        assert!(c.contains(0.49, 0.0) && !c.contains(0.4, 0.4), "le coin de la boite n'est pas dans le cercle");
    }

    #[test]
    fn redimensionner_garde_le_centre() {
        let mut o = Obstacle::rect(1.0, 2.0, 0.2, 0.2);
        o.set_size(0.6, 0.1);
        assert_eq!(o.center(), (1.0, 2.0));
        assert_eq!((o.w, o.h), (0.6, 0.1));
        o.set_size(0.0, -1.0);
        assert_eq!((o.w, o.h), (OBST_MIN, OBST_MIN), "taille minimale");
        o.set_size(0.6, 0.1);
        o.set_forme(Forme::Cercle);
        assert_eq!((o.w, o.h), (0.6, 0.6), "un cylindre prend le plus grand cote comme diametre");
        assert_eq!(o.center(), (1.0, 2.0));
    }

    #[test]
    fn local_et_monde_sont_inverses() {
        let mut o = Obstacle::rect(1.0, 2.0, 0.3, 0.1);
        o.angle_deg = 37.0;
        let (x, y) = o.to_world(0.12, -0.04);
        let (lx, ly) = o.to_local(x, y);
        assert!((lx - 0.12).abs() < 1e-12 && (ly + 0.04).abs() < 1e-12);
    }

    #[test]
    fn le_robot_ne_traverse_pas_un_obstacle_tourne() {
        let mut o = Obstacle::rect(2.0, 2.0, 0.6, 0.04);
        o.angle_deg = 45.0;
        let p = Params { obstacles: vec![o], ..params() };
        let mut w = World::new(&p);
        run(&mut w, &p, [0.6, 0.6], 5.0);
        assert!(w.x < 2.0, "le robot doit etre arrete par le mur en biais (x = {})", w.x);
        assert!(!w.collides(&p, w.x, w.y, w.th));
    }

    #[test]
    fn un_petit_obstacle_sous_le_robot_est_detecte() {
        // cylindre de 3 cm entierement sous le corps du robot : aucun coin du robot n'est dedans
        let p = Params { obstacles: vec![Obstacle::cercle(1.08, 2.0, 0.03)], ..params() };
        let w = World { x: 1.0, y: 2.0, th: 0.0, ..World::new(&params()) };
        assert!(w.collides(&p, 1.0, 2.0, 0.0));
    }

    // ---------- le robot ne reste jamais coince ----------

    #[test]
    fn un_depart_dans_un_obstacle_est_corrige() {
        let p = Params { obstacles: vec![Obstacle::rect(1.1, 2.0, 0.3, 0.3)], start_pose: [1.0, 2.0, 0.0], ..params() };
        let w = World::new(&p);
        assert!(!w.collides(&p, w.x, w.y, w.th), "le robot doit etre pousse hors de l'obstacle");
        assert!((w.x - 1.0).hypot(w.y - 2.0) < 0.5, "au plus pres de la position demandee");
        assert_eq!(w.th, 0.0, "l'orientation est conservee");
    }

    #[test]
    fn placer_le_robot_hors_de_l_arene_le_ramene_dedans() {
        let p = Params { arena_w: 1.5, arena_h: 1.5, ..params() };
        let mut w = World::new(&Params { start_pose: [0.5, 0.5, 0.0], ..p.clone() });
        assert!(w.place(&p, 1.45, 0.75, 0.0));
        assert!(!w.collides(&p, w.x, w.y, w.th));
        assert!(w.x + BODY_FRONT <= 1.5);
    }

    #[test]
    fn un_robot_coince_peut_quand_meme_repartir() {
        // Situation de l'ancien bug : le robot est DANS un obstacle (pose la a la main).
        let p = Params { obstacles: vec![Obstacle::rect(1.02, 2.0, 0.06, 0.06)], ..params() };
        let mut w = World::new(&params());
        w.x = 1.0;
        w.y = 2.0;
        w.th = std::f64::consts::PI; // dos a l'obstacle
        assert!(w.collides(&p, w.x, w.y, w.th));
        run(&mut w, &p, [0.6, 0.6], 2.0);
        assert!(w.x < 0.8, "le robot doit pouvoir s'en eloigner (x = {})", w.x);
        assert!(!w.collides(&p, w.x, w.y, w.th));
    }

    #[test]
    fn aucune_place_libre_ne_bloque_pas_le_programme() {
        // arene entierement remplie : place() renvoie false mais ne plante pas
        let p = Params { arena_w: 1.5, arena_h: 1.5, obstacles: vec![Obstacle::rect(0.75, 0.75, 1.5, 1.5)], ..params() };
        let mut w = World::new(&params());
        assert!(!w.place(&p, 0.75, 0.75, 0.0));
    }

    #[test]
    fn les_anciens_reglages_restent_lisibles() {
        // format des reglages avant l'ajout des formes et de la rotation
        let json = r#"{"arena_w":2.0,"arena_h":1.5,"obstacles":[{"x":0.9,"y":1.0,"w":0.2,"h":0.3}],"ratio":100.0}"#;
        let p: Params = serde_json::from_str(json).expect("ancien format");
        assert_eq!(p.ratio, 100.0);
        assert_eq!(p.obstacles[0], Obstacle { x: 0.9, y: 1.0, w: 0.2, h: 0.3, angle_deg: 0.0, forme: Forme::Rectangle });
        let back: Params = serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(back.obstacles, p.obstacles);
    }

    #[test]
    fn gp2_a02_suit_la_calibration_mesuree_en_tp() {
        // en cours : distance (cm) = 62,311 x V^-1,070
        for d_cm in [25.0, 40.0, 60.0, 100.0, 140.0] {
            let v = gp2_volts(Gp2::A02, d_cm / 100.0);
            let d_calib = 62.311 * v.powf(-1.070);
            assert!((d_calib - d_cm).abs() < 0.5, "{d_cm} cm -> {v:.2} V -> {d_calib:.1} cm");
        }
        assert!(gp2_volts(Gp2::A02, 0.05) < gp2_volts(Gp2::A02, 0.15), "repli sous 15 cm");
    }

    #[test]
    fn un_moteur_plus_lent_fait_deriver_le_robot() {
        let mut p = Params { obstacles: vec![], arena_w: 8.0, arena_h: 4.0, start_pose: [1.0, 2.0, 0.0], ..Params::default() };
        p.motor_pct = [100.0, 95.0];
        let mut w = World::new(&p);
        for _ in 0..2000 {
            w.step(&p, [0.5, 0.5]);
        }
        let rapport = w.v[1] / w.v[0];
        assert!((rapport - 0.95).abs() < 0.02, "vitesse droite / gauche = {rapport:.3}");
        assert!(w.th < -0.05, "le robot doit tourner vers la droite (cap = {:.3} rad)", w.th);
    }
}
