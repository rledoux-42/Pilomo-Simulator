//! Pont entre le programme Arduino (compile en C++) et le simulateur.
//! Le programme tourne dans son propre fil d'execution ; chaque appel Arduino
//! (digitalRead, analogWrite, delay...) "coute" du temps simule, et le programme
//! attend quand il est en avance sur la simulation.
use std::collections::VecDeque;
use std::os::raw::{c_long, c_char, c_int};
use std::sync::{Condvar, Mutex, MutexGuard, OnceLock};

pub const NPINS: usize = 22;

type RegFn = unsafe extern "C" fn(c_int) -> c_int;

thread_local! {
    /// (generation du programme, lecture de ses registres) pour le fil d'execution courant
    static CTX: std::cell::Cell<(u64, Option<RegFn>)> = const { std::cell::Cell::new((0, None)) };
}

/// Table de fonctions passee au programme Arduino (meme ordre que `struct SimApi` dans Arduino.h)
#[repr(C)]
pub struct SimApi {
    pin_mode: extern "C" fn(c_int, c_int),
    digital_write: extern "C" fn(c_int, c_int),
    digital_read: extern "C" fn(c_int) -> c_int,
    analog_read: extern "C" fn(c_int) -> c_int,
    analog_write: extern "C" fn(c_int, c_int),
    millis: extern "C" fn() -> u64,
    micros: extern "C" fn() -> u64,
    delay_us: extern "C" fn(f64),
    serial_write: extern "C" fn(c_int, *const c_char, c_int),
    serial_available: extern "C" fn(c_int) -> c_int,
    serial_read: extern "C" fn(c_int) -> c_int,
    lcd_cmd: extern "C" fn(c_int, c_int, c_int),
    servo_write: extern "C" fn(c_int, c_int),
    serial_begin: extern "C" fn(c_int, c_long),
}

static API: SimApi = SimApi {
    pin_mode: sim_pin_mode,
    digital_write: sim_digital_write,
    digital_read: sim_digital_read,
    analog_read: sim_analog_read,
    analog_write: sim_analog_write,
    millis: sim_millis,
    micros: sim_micros,
    delay_us: sim_delay_us,
    serial_write: sim_serial_write,
    serial_available: sim_serial_available,
    serial_read: sim_serial_read,
    lcd_cmd: sim_lcd_cmd,
    servo_write: sim_servo_write,
    serial_begin: sim_serial_begin,
};

#[derive(Default)]
pub struct Chan {
    pub out: String,
    pub inp: VecDeque<u8>,
    /// debit choisi par Serial.begin() (0 = pas encore appele : pas d'attente simulee)
    pub baud: u32,
    /// instant (temps reel du programme, us) ou le dernier octet aura fini de partir
    pub tx_fin_us: f64,
}

pub struct Lcd {
    pub used: bool,
    pub backlight: bool,
    pub cols: usize,
    pub rows: usize,
    pub text: Vec<Vec<char>>,
    pub col: usize,
    pub row: usize,
}

pub struct Io {
    /// numero du programme charge : un ancien programme (generation depassee) est mis en sommeil
    pub gen: u64,
    pub sim_us: f64,
    pub sketch_us: f64,
    pub ard_us: f64,
    pub waiting: bool,
    pub mode: [u8; NPINS],
    pub out: [bool; NPINS],
    pub pwm: [Option<u8>; NPINS],
    /// Niveau impose par le simulateur sur une entree numerique (None = rien de branche)
    pub din: [Option<bool>; NPINS],
    pub ain: [u16; 8],
    pub chans: [Chan; 2],
    pub lcd: Lcd,
    pub servo: [Option<i32>; NPINS],
    pub tccr: [u8; 3],
    pub loops: u64,
}

pub struct Shared {
    pub io: Mutex<Io>,
    pub cv_sketch: Condvar,
    pub cv_sim: Condvar,
}

static SHARED: OnceLock<Shared> = OnceLock::new();

pub fn shared() -> &'static Shared {
    SHARED.get_or_init(|| Shared {
        io: Mutex::new(Io::fresh(0)),
        cv_sketch: Condvar::new(),
        cv_sim: Condvar::new(),
    })
}

pub fn lock() -> MutexGuard<'static, Io> {
    shared().io.lock().unwrap_or_else(|e| e.into_inner())
}

impl Io {
    pub fn fresh(gen: u64) -> Io {
        Io {
            gen,
            sim_us: 0.0,
            sketch_us: 0.0,
            ard_us: 0.0,
            waiting: false,
            mode: [0; NPINS],
            out: [false; NPINS],
            pwm: [None; NPINS],
            din: [None; NPINS],
            ain: [0; 8],
            chans: [Chan::default(), Chan::default()],
            lcd: Lcd { used: false, backlight: false, cols: 16, rows: 2, text: vec![vec![' '; 16]; 2], col: 0, row: 0 },
            servo: [None; NPINS],
            tccr: [3, 3, 4],
            loops: 0,
        }
    }
    /// Prediviseur du Timer0 (il fixe la frequence MLI de D5/D6 et la vitesse de delay/millis)
    pub fn prescale0(&self) -> f64 {
        match self.tccr[0] & 7 {
            1 => 1.0,
            2 => 8.0,
            4 => 256.0,
            5 => 1024.0,
            _ => 64.0,
        }
    }
    /// Frequence MLI d'une broche (Hz), d'apres le registre du timer correspondant
    pub fn pwm_freq(&self, pin: usize) -> f64 {
        match pin {
            5 | 6 => 16.0e6 / (self.prescale0() * 256.0),
            9 | 10 => {
                let p = match self.tccr[1] & 7 {
                    1 => 1.0,
                    2 => 8.0,
                    4 => 256.0,
                    5 => 1024.0,
                    _ => 64.0,
                };
                16.0e6 / (p * 510.0)
            }
            3 | 11 => {
                let p = match self.tccr[2] & 7 {
                    1 => 1.0,
                    2 => 8.0,
                    3 => 32.0,
                    5 => 128.0,
                    6 => 256.0,
                    7 => 1024.0,
                    _ => 64.0,
                };
                16.0e6 / (p * 510.0)
            }
            _ => 0.0,
        }
    }
    /// Rapport cyclique (0..1) vu sur une broche de sortie
    pub fn duty(&self, pin: usize) -> f64 {
        if pin >= NPINS {
            return 0.0;
        }
        match self.pwm[pin] {
            Some(v) => v as f64 / 255.0,
            None => {
                if self.out[pin] {
                    1.0
                } else {
                    0.0
                }
            }
        }
    }
}

/// Le programme consomme `real_us` de temps simule et `ard_us` de temps "vu par l'Arduino".
/// Un programme remplace par une version plus recente ne doit plus jamais s'executer.
fn retire(io: MutexGuard<'static, Io>) -> ! {
    drop(io);
    loop {
        std::thread::park();
    }
}

fn tick(real_us: f64, ard_us: Option<f64>) -> MutexGuard<'static, Io> {
    let sh = shared();
    let (gen, reg) = CTX.get();
    let mut io = lock();
    if io.gen != gen {
        retire(io);
    }
    if let Some(reg) = reg {
        io.tccr = unsafe { [reg(0) as u8, reg(1) as u8, reg(2) as u8] };
    }
    let factor = 64.0 / io.prescale0();
    io.sketch_us += real_us;
    io.ard_us += ard_us.unwrap_or(real_us * factor);
    while io.sketch_us > io.sim_us {
        io.waiting = true;
        sh.cv_sim.notify_all();
        io = sh.cv_sketch.wait(io).unwrap_or_else(|e| e.into_inner());
        if io.gen != gen {
            retire(io);
        }
    }
    io
}

fn pin_ok(pin: c_int) -> Option<usize> {
    if (0..NPINS as c_int).contains(&pin) {
        Some(pin as usize)
    } else {
        None
    }
}

extern "C" fn sim_pin_mode(pin: c_int, mode: c_int) {
    let mut io = tick(4.0, None);
    if let Some(p) = pin_ok(pin) {
        io.mode[p] = mode as u8;
    }
}

extern "C" fn sim_digital_write(pin: c_int, val: c_int) {
    let mut io = tick(5.0, None);
    if let Some(p) = pin_ok(pin) {
        io.out[p] = val != 0;
        io.pwm[p] = None;
    }
}

extern "C" fn sim_digital_read(pin: c_int) -> c_int {
    let io = tick(5.0, None);
    let Some(p) = pin_ok(pin) else { return 0 };
    let v = match io.din[p] {
        Some(v) => v,
        None => {
            if io.mode[p] == 1 {
                io.out[p]
            } else {
                io.mode[p] == 2 // INPUT_PULLUP en l'air = niveau haut
            }
        }
    };
    v as c_int
}

extern "C" fn sim_analog_read(pin: c_int) -> c_int {
    // une conversion de l'ADC dure environ 112 us sur une Nano
    let io = tick(112.0, None);
    let ch = if (14..22).contains(&pin) { pin - 14 } else { pin };
    if !(0..8).contains(&ch) {
        return 0;
    }
    io.ain[ch as usize] as c_int
}

extern "C" fn sim_analog_write(pin: c_int, val: c_int) {
    let mut io = tick(8.0, None);
    let Some(p) = pin_ok(pin) else { return };
    let v = val.clamp(0, 255) as u8;
    if matches!(p, 3 | 5 | 6 | 9 | 10 | 11) {
        match v {
            0 => {
                io.pwm[p] = None;
                io.out[p] = false;
            }
            255 => {
                io.pwm[p] = None;
                io.out[p] = true;
            }
            _ => io.pwm[p] = Some(v),
        }
    } else {
        // broche sans MLI : comme sur Arduino, niveau haut a partir de 128
        io.pwm[p] = None;
        io.out[p] = v >= 128;
    }
}

extern "C" fn sim_millis() -> u64 {
    let io = tick(2.0, None);
    (io.ard_us / 1000.0) as u64
}

extern "C" fn sim_micros() -> u64 {
    let io = tick(2.0, None);
    io.ard_us as u64
}

extern "C" fn sim_delay_us(us: f64) {
    // delay() compte des "tops" du Timer0 : si on change son prediviseur, la duree reelle change
    let factor = {
        let io = lock();
        64.0 / io.prescale0()
    };
    let real = (us / factor).max(1.0);
    drop(tick(real, Some(us)));
}

extern "C" fn sim_serial_write(chan: c_int, buf: *const c_char, len: c_int) {
    if buf.is_null() || len <= 0 {
        return;
    }
    let bytes = unsafe { std::slice::from_raw_parts(buf as *const u8, len as usize) };
    let mut io = tick(10.0 * len as f64, None);
    // Comme sur la Nano : un octet = 10 bits (depart + 8 + stop). Serial a un tampon d'envoi de
    // 64 octets : print() ne bloque que lorsqu'il est plein. SoftwareSerial n'a pas de tampon.
    let attente = {
        let now = io.sketch_us;
        let c = &mut io.chans[(chan == 1) as usize];
        if c.baud == 0 {
            0.0
        } else {
            let octet_us = 10.0e6 / c.baud as f64;
            let fin = c.tx_fin_us.max(now) + len as f64 * octet_us;
            c.tx_fin_us = fin;
            let tampon = if chan == 1 { 0.0 } else { SERIAL_TX_BUFFER as f64 };
            (fin - tampon * octet_us - now).max(0.0)
        }
    };
    if attente > 0.0 {
        io = { drop(io); tick(attente, None) };
    }
    let c = &mut io.chans[(chan == 1) as usize];
    c.out.push_str(&String::from_utf8_lossy(bytes).replace('\r', ""));
    if c.out.len() > 20_000 {
        let mut cut = c.out.len() - 15_000;
        while !c.out.is_char_boundary(cut) {
            cut += 1;
        }
        c.out.drain(..cut);
    }
}

/// Taille du tampon d'envoi de Serial sur une Nano (HardwareSerial)
pub const SERIAL_TX_BUFFER: usize = 64;

extern "C" fn sim_serial_begin(chan: c_int, baud: c_long) {
    let mut io = tick(5.0, None);
    let now = io.sketch_us;
    let c = &mut io.chans[(chan == 1) as usize];
    c.baud = baud.clamp(0, 2_000_000) as u32;
    c.tx_fin_us = now;
}

extern "C" fn sim_serial_available(chan: c_int) -> c_int {
    let io = tick(3.0, None);
    io.chans[(chan == 1) as usize].inp.len() as c_int
}

extern "C" fn sim_serial_read(chan: c_int) -> c_int {
    let mut io = tick(3.0, None);
    io.chans[(chan == 1) as usize].inp.pop_front().map(|b| b as c_int).unwrap_or(-1)
}

extern "C" fn sim_lcd_cmd(cmd: c_int, a: c_int, b: c_int) {
    let mut io = tick(40.0, None);
    let lcd = &mut io.lcd;
    lcd.used = true;
    match cmd {
        0 => {
            lcd.cols = (a.clamp(1, 40)) as usize;
            lcd.rows = (b.clamp(1, 4)) as usize;
            lcd.text = vec![vec![' '; lcd.cols]; lcd.rows];
        }
        1 => {
            for r in lcd.text.iter_mut() {
                r.fill(' ');
            }
            lcd.col = 0;
            lcd.row = 0;
        }
        2 => {
            lcd.col = a.max(0) as usize;
            lcd.row = (b.max(0) as usize).min(lcd.rows - 1);
        }
        3 => lcd.backlight = a != 0,
        4 => {
            let (r, c) = (lcd.row, lcd.col);
            if c < lcd.cols {
                lcd.text[r][c] = char::from_u32(a as u32).filter(|ch| !ch.is_control()).unwrap_or('?');
            }
            lcd.col += 1;
        }
        _ => {}
    }
}

extern "C" fn sim_servo_write(pin: c_int, angle: c_int) {
    let mut io = tick(10.0, None);
    if let Some(p) = pin_ok(pin) {
        io.servo[p] = Some(angle);
    }
}

/// Arrete le programme en cours (s'il y en a un) et remet les broches a zero.
pub fn reset() -> u64 {
    let sh = shared();
    let mut io = lock();
    let gen = io.gen + 1;
    *io = Io::fresh(gen);
    sh.cv_sketch.notify_all();
    gen
}

/// Charge un programme compile (bibliotheque dynamique) et lance setup() puis loop() en boucle.
/// Le fichier est copie sous un nom unique : chaque chargement repart de variables globales neuves.
pub fn start_sketch(lib: &std::path::Path) -> Result<(), String> {
    let gen = reset();
    let ext = lib.extension().and_then(|e| e.to_str()).unwrap_or("dll");
    let copy = lib.with_file_name(format!("run_{}_{}.{}", std::process::id(), gen, ext));
    std::fs::copy(lib, &copy).map_err(|e| format!("copie de {} : {e}", lib.display()))?;
    unsafe {
        let l = libloading::Library::new(&copy).map_err(|e| format!("chargement du programme : {e}"))?;
        let init: unsafe extern "C" fn(*const SimApi) = *l.get(b"pilomo_init\0").map_err(|e| e.to_string())?;
        let setup: unsafe extern "C" fn() = *l.get(b"pilomo_setup\0").map_err(|e| e.to_string())?;
        let lp: unsafe extern "C" fn() = *l.get(b"pilomo_loop\0").map_err(|e| e.to_string())?;
        let reg: RegFn = *l.get(b"pilomo_reg\0").map_err(|e| e.to_string())?;
        std::mem::forget(l); // le programme reste charge jusqu'a la fermeture du simulateur
        init(&API);
        std::thread::Builder::new()
            .name("programme-arduino".into())
            .spawn(move || {
                CTX.set((gen, Some(reg)));
                drop(tick(100.0, None));
                setup();
                loop {
                    lp();
                    let mut io = tick(2.0, None);
                    io.loops += 1;
                }
            })
            .map_err(|e| e.to_string())?;
    }
    Ok(())
}

/// Avance le temps simule de `dt_us` et laisse le programme rattraper.
/// Renvoie false si le programme n'a pas rendu la main (boucle sans appel Arduino).
pub fn advance(dt_us: f64, wait: bool) -> bool {
    let sh = shared();
    let mut io = lock();
    io.sim_us += dt_us;
    if io.sketch_us <= io.sim_us {
        io.waiting = false;
        sh.cv_sketch.notify_all();
        if wait {
            let (g, res) = sh
                .cv_sim
                .wait_timeout_while(io, std::time::Duration::from_millis(20), |io| !io.waiting)
                .unwrap_or_else(|e| e.into_inner());
            drop(g);
            return !res.timed_out();
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frequence_mli_par_defaut_d_une_nano() {
        let io = Io::fresh(0);
        assert!((io.pwm_freq(5) - 976.5625).abs() < 1e-6);
        assert!((io.pwm_freq(6) - 976.5625).abs() < 1e-6);
        assert!((io.pwm_freq(9) - 490.196).abs() < 0.01);
        assert!((io.pwm_freq(3) - 490.196).abs() < 0.01);
        assert_eq!(io.pwm_freq(4), 0.0, "D4 n'a pas de MLI");
    }

    #[test]
    fn le_prediviseur_du_timer0_change_la_frequence_de_d5_d6() {
        let mut io = Io::fresh(0);
        for (bits, hz) in [(1u8, 62500.0), (2, 7812.5), (3, 976.5625), (4, 244.140625), (5, 61.03515625)] {
            io.tccr[0] = 0b0000_0000 | bits;
            assert!((io.pwm_freq(5) - hz).abs() < 1e-6, "TCCR0B = {bits} -> {} Hz", io.pwm_freq(5));
        }
        // les bits de poids fort du registre ne comptent pas
        io.tccr[0] = 0b1111_1010;
        assert_eq!(io.prescale0(), 8.0);
    }

    #[test]
    fn frequences_des_timers_1_et_2() {
        let mut io = Io::fresh(0);
        io.tccr[1] = 1;
        assert!((io.pwm_freq(9) - 31372.55).abs() < 0.01);
        io.tccr[2] = 1;
        assert!((io.pwm_freq(11) - 31372.55).abs() < 0.01);
        io.tccr[2] = 2;
        assert!((io.pwm_freq(3) - 3921.57).abs() < 0.01);
    }

    #[test]
    fn rapport_cyclique_d_une_broche() {
        let mut io = Io::fresh(0);
        assert_eq!(io.duty(6), 0.0);
        io.pwm[6] = Some(127);
        assert!((io.duty(6) - 127.0 / 255.0).abs() < 1e-12);
        io.pwm[6] = None;
        io.out[6] = true;
        assert_eq!(io.duty(6), 1.0);
        assert_eq!(io.duty(99), 0.0, "broche inexistante");
    }
}
