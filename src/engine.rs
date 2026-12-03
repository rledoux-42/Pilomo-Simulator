//! Relie le monde simule aux broches de l'Arduino.
use crate::bridge;
use crate::sim::{Params, World, DT};
use std::collections::VecDeque;

#[derive(Clone, Copy)]
pub struct Sample {
    pub t: f64,
    pub duty: [f64; 2],
    pub v: [f64; 2],
    pub volts: [f64; 2],
    #[allow(dead_code)]
    pub dist: [f64; 2],
    #[allow(dead_code)]
    pub current: [f64; 2],
}

pub struct Engine {
    pub p: Params,
    pub w: World,
    pub start_pressed: bool,
    pub hist: VecDeque<Sample>,
    pub trail: Vec<(f64, f64)>,
    pub sketch_busy: bool,
    wait_ok: bool,
    n: u64,
}

pub const HIST_SECONDS: f64 = 12.0;

impl Engine {
    pub fn new(p: Params) -> Self {
        let w = World::new(&p);
        let mut e = Engine { p, w, start_pressed: false, hist: VecDeque::new(), trail: Vec::new(), sketch_busy: false, wait_ok: true, n: 0 };
        e.write_inputs();
        e
    }

    fn write_inputs(&mut self) {
        let mut io = bridge::lock();
        io.din = [None; bridge::NPINS];
        let (ps, pt) = (self.p.pin_start, self.p.pin_stop);
        if ps < bridge::NPINS {
            io.din[ps] = Some(self.start_pressed != self.p.start_active_low);
        }
        if pt < bridge::NPINS {
            io.din[pt] = Some(self.w.bumper != self.p.stop_active_low);
        }
        io.ain = [0; 8];
        for (i, pin) in [self.p.pin_gp2_g, self.p.pin_gp2_d].into_iter().enumerate() {
            if (14..22).contains(&pin) {
                io.ain[pin - 14] = self.w.adc(i);
            }
        }
    }

    /// Remet le monde a zero (nouveau programme charge).
    pub fn reset(&mut self) {
        self.w = World::new(&self.p);
        self.hist.clear();
        self.trail.clear();
        self.n = 0;
        self.write_inputs();
    }

    /// A appeler au debut de chaque image : on retente la synchronisation avec le programme.
    pub fn begin_frame(&mut self) {
        self.wait_ok = true;
    }

    /// Un pas de 1 ms.
    pub fn step(&mut self) {
        let duty = {
            let io = bridge::lock();
            [io.duty(self.p.pin_mli_g), io.duty(self.p.pin_mli_d)]
        };
        self.w.step(&self.p, duty);
        self.write_inputs();
        let ok = bridge::advance(DT * 1e6, self.wait_ok);
        if !ok {
            self.wait_ok = false;
        }
        self.sketch_busy = !self.wait_ok;
        self.n += 1;
        if self.n % 10 == 0 {
            self.hist.push_back(Sample {
                t: self.w.t,
                duty: self.w.duty,
                v: self.w.v,
                volts: self.w.volts,
                dist: self.w.dist,
                current: self.w.current,
            });
            while self.hist.front().map_or(false, |s| s.t < self.w.t - HIST_SECONDS) {
                self.hist.pop_front();
            }
        }
        if self.n % 20 == 0 {
            let pt = (self.w.x, self.w.y);
            if self.trail.last().map_or(true, |l| (l.0 - pt.0).hypot(l.1 - pt.1) > 0.005) {
                self.trail.push(pt);
                if self.trail.len() > 20_000 {
                    self.trail.drain(..5_000);
                }
            }
        }
    }

    /// Replace le robot (souris ou boutons) sans relancer le programme.
    /// Une position invalide (dans un obstacle, hors arene) est corrigee vers la place libre la plus proche.
    pub fn place_robot(&mut self, x: f64, y: f64, th: f64) {
        let (ox, oy) = (self.w.x, self.w.y);
        self.w.place(&self.p, x, y, th);
        if (self.w.x - ox).hypot(self.w.y - oy) > 0.05 {
            self.trail.clear();
        }
        self.write_inputs();
    }

    /// Apres une modification de l'arene ou des obstacles : si le robot se retrouve coince, on le degage.
    pub fn resolve_robot(&mut self) {
        if self.w.collides(&self.p, self.w.x, self.w.y, self.w.th) {
            let (x, y, th) = (self.w.x, self.w.y, self.w.th);
            self.place_robot(x, y, th);
        }
    }

    /// Meme chose pour la position de depart.
    pub fn resolve_start(&mut self) {
        let [x, y, th] = self.p.start_pose;
        if let Some((nx, ny)) = self.w.free_spot(&self.p, x, y, th) {
            self.p.start_pose = [nx, ny, th];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Obstacle;

    #[test]
    fn un_obstacle_pose_sur_le_robot_le_pousse_a_cote() {
        let p = Params { arena_w: 3.0, arena_h: 2.0, obstacles: vec![], start_pose: [1.0, 1.0, 0.0], ..Params::default() };
        let mut e = Engine::new(p);
        e.p.obstacles.push(Obstacle::rect(1.1, 1.0, 0.3, 0.3));
        e.resolve_robot();
        assert!(!e.w.collides(&e.p, e.w.x, e.w.y, e.w.th));
    }

    #[test]
    fn retrecir_l_arene_ramene_le_robot_et_le_depart() {
        let p = Params { arena_w: 4.0, arena_h: 3.0, obstacles: vec![], start_pose: [3.5, 2.5, 0.0], ..Params::default() };
        let mut e = Engine::new(p);
        e.p.arena_w = 1.5;
        e.p.arena_h = 1.5;
        e.resolve_robot();
        e.resolve_start();
        assert!(!e.w.collides(&e.p, e.w.x, e.w.y, e.w.th), "robot en ({}, {})", e.w.x, e.w.y);
        let [x, y, th] = e.p.start_pose;
        assert!(!e.w.collides(&e.p, x, y, th), "depart en ({x}, {y})");
    }
}
