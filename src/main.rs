//! Simulateur du robot Pilomo : fait tourner un programme Arduino sur le PC
//! et simule moteurs, capteurs GP2 et deplacement du robot dans une arene.

// Release Windows : pas de fenetre de console noire derriere le simulateur.
#![cfg_attr(feature = "sans-console", windows_subsystem = "windows")]
mod bridge;
mod engine;
mod sim;
mod sketch;
mod ui;

use sim::Params;

pub const SETTINGS_FILE: &str = "pilomo_sim_reglages.json";

pub fn load_params() -> Params {
    std::fs::read_to_string(SETTINGS_FILE).ok().and_then(|s| serde_json::from_str(&s).ok()).unwrap_or_default()
}

pub fn save_params(p: &Params) {
    if let Ok(s) = serde_json::to_string_pretty(p) {
        let _ = std::fs::write(SETTINGS_FILE, s);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    sketch::clean_old();
    // Mode test sans fenetre : pilomo-sim --test <secondes> [programme.ino]
    if args.first().map(String::as_str) == Some("--test") {
        let secs: f64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(10.0);
        headless(secs, args.get(2).map(String::as_str).unwrap_or("sketch/sketch.ino"), args.get(3).map(String::as_str));
        return;
    }
    let mut p = load_params();
    // pilomo-sim <programme.ino> : ouvre directement ce programme
    if let Some(path) = args.first() {
        p.sketch_path = path.clone();
    }
    if p.sketch_path.is_empty() && std::path::Path::new("sketch/sketch.ino").exists() {
        p.sketch_path = "sketch/sketch.ino".into();
    }
    if let Err(e) = ui::run(p) {
        eprintln!("Erreur d'affichage : {e}");
    }
}

/// Mode test sans fenetre. `params` : fichier de reglages optionnel (arene, obstacles, depart...).
fn headless(secs: f64, path: &str, params: Option<&str>) {
    let lib = match sketch::compile(std::path::Path::new(path), 0) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("ERREUR DE COMPILATION\n{e}");
            std::process::exit(1);
        }
    };
    let p = params.and_then(|f| std::fs::read_to_string(f).ok()).and_then(|s| serde_json::from_str(&s).ok()).unwrap_or_default();
    let mut e = engine::Engine::new(p);
    for round in 0..2 {
        // deux passages : verifie aussi le rechargement a chaud
        bridge::start_sketch(&lib).expect("chargement");
        e.reset();
        println!("=== passage {} ===", round + 1);
        let steps = (secs * 1000.0) as u64;
        for n in 0..steps {
            e.begin_frame();
            e.start_pressed = (500..800).contains(&n);
            e.step();
            if n % (std::env::var("PILOMO_PAS").ok().and_then(|v| v.parse().ok()).unwrap_or(500u64)) == 0 {
                let w = &e.w;
                println!(
                    "t={:5.2}s  pos=({:.2},{:.2}) cap={:6.1}deg  MLI=[{:3.0}%,{:3.0}%]  v=[{:.3},{:.3}] m/s  I=[{:.2},{:.2}] A  GP2=[{:.2} V/{:3.0} cm, {:.2} V/{:3.0} cm]  choc={} bloque={}",
                    w.t, w.x, w.y, w.th.to_degrees(), w.duty[0] * 100.0, w.duty[1] * 100.0, w.v[0], w.v[1],
                    w.current[0], w.current[1], w.volts[0], w.dist[0] * 100.0, w.volts[1], w.dist[1] * 100.0, w.bumper, w.blocked
                );
            }
        }
        let io = bridge::lock();
        let mut lignes: Vec<(&str, usize)> = Vec::new();
        for l in io.chans[0].out.lines() {
            match lignes.iter_mut().find(|(k, _)| *k == l) {
                Some(e) => e.1 += 1,
                None => lignes.push((l, 1)),
            }
        }
        for (l, n) in lignes.iter().filter(|(l, _)| !l.chars().next().is_some_and(|c| c.is_ascii_digit())).take(8) {
            println!("serie x{n} : {l}");
        }
        println!("distance parcourue = {:.2} m, vitesse moyenne = {:.2} m/s", e.w.odo, e.w.mean_speed());
        println!("serie : {} caracteres, MLI D5/D6 = {:.1} Hz, tours de loop() = {}", io.chans[0].out.len(), io.pwm_freq(5), io.loops);
    }
    std::process::exit(0);
}

#[cfg(test)]
mod tests {
    //! Test de bout en bout : compile un vrai programme Arduino, le charge et le fait tourner.
    //! Tout est dans UN seul test, car le pont avec le programme est un etat global.
    use crate::{bridge, engine::Engine, sim::Params, sketch};

    const PROG: &str = r#"
        int compteur = 0;            // doit repartir de 0 a chaque chargement
        void setup() {
          TCCR0B = TCCR0B & B11111000 | B00000010;
          Serial.begin(9600);
          pinMode(4, INPUT_PULLUP);
          while (digitalRead(4) == HIGH);
          Serial.println("depart");
        }
        void loop() {
          compteur++;
          avance(analogRead(A7) > 300 ? 0 : 127);
          Serial.println(compteur);
          delay(800);                // 100 ms reels avec le Timer0 modifie
        }
        void avance(int mli) { analogWrite(6, mli); analogWrite(5, mli); }
    "#;

    fn run(e: &mut Engine, secs: f64, start: std::ops::Range<u64>) {
        for n in 0..(secs * 1000.0) as u64 {
            e.begin_frame();
            e.start_pressed = start.contains(&n);
            e.step();
        }
    }

    #[test]
    fn programme_arduino_de_bout_en_bout() {
        let dir = std::env::temp_dir().join("pilomo-sim-tests");
        std::fs::create_dir_all(&dir).unwrap();
        let ino = dir.join("essai.ino");
        std::fs::write(&ino, PROG).unwrap();
        let lib = match sketch::compile(&ino, 9000) {
            Ok(l) => l,
            Err(e) if e.contains("Aucun compilateur") && std::env::var_os("PILOMO_EXIGER_COMPILATEUR").is_none() => {
                eprintln!("test ignore : pas de compilateur C++ sur cette machine");
                return;
            }
            Err(e) => panic!("le programme d'essai doit compiler :\n{e}"),
        };

        let p = Params { arena_w: 3.0, arena_h: 2.0, obstacles: vec![], start_pose: [0.5, 1.0, 0.0], sensor_angle_deg: 0.0, sensor_noise_mv: 0.0, ..Params::default() };
        let mut e = Engine::new(p);
        bridge::start_sketch(&lib).unwrap();
        e.reset();

        // 1) tant que le BP start n'est pas appuye, rien ne bouge
        run(&mut e, 0.5, 0..0);
        assert_eq!(e.w.x, 0.5);
        assert!(bridge::lock().chans[0].out.is_empty());

        // 2) appui sur start : le robot avance a 50 %, puis s'arrete devant le mur
        run(&mut e, 12.0, 0..200);
        {
            let io = bridge::lock();
            assert!(io.chans[0].out.starts_with("depart\n"), "serie = {:?}", &io.chans[0].out[..io.chans[0].out.len().min(40)]);
            assert!((io.pwm_freq(5) - 7812.5).abs() < 1e-6, "le reglage de TCCR0B doit etre pris en compte");
            // delay(800) dure 100 ms : environ 10 tours de loop() par seconde
            assert!((100..=125).contains(&io.loops), "tours de loop() = {}", io.loops);
        }
        assert!(e.w.x > 1.5, "le robot doit avoir avance (x = {})", e.w.x);
        assert_eq!(e.w.v, [0.0, 0.0], "il doit s'etre arrete devant le mur");
        assert!(!e.w.bumper, "sans toucher le mur");

        // 3) rechargement a chaud : tout repart de zero, y compris les variables globales
        bridge::start_sketch(&lib).unwrap();
        e.reset();
        assert_eq!(e.w.x, 0.5);
        run(&mut e, 1.0, 0..200);
        let io = bridge::lock();
        assert!(io.chans[0].out.starts_with("depart\n1\n2\n"), "le compteur doit repartir de 1 : {:?}", io.chans[0].out);
        assert!(io.sim_us < 1.1e6);
        drop(io);

        // 4) a 9600 bauds, 100 caracteres par tour de loop() prennent ~104 ms : environ 10 tours/s
        let bavard = dir.join("bavard.ino");
        std::fs::write(&bavard, "void setup() { Serial.begin(9600); }\nvoid loop() {\n  for (int i = 0; i < 99; i++) Serial.print('x');\n  Serial.print('\\n');\n}\n").unwrap();
        let lib = sketch::compile(&bavard, 9002).expect("bavard.ino doit compiler");
        bridge::start_sketch(&lib).unwrap();
        e.reset();
        run(&mut e, 2.0, 0..0);
        let io = bridge::lock();
        assert!((18..=21).contains(&io.loops), "tours de loop() en 2 s a 9600 bauds = {}", io.loops);
    }

    #[test]
    fn une_erreur_de_compilation_donne_le_numero_de_ligne() {
        let dir = std::env::temp_dir().join("pilomo-sim-tests");
        std::fs::create_dir_all(&dir).unwrap();
        let ino = dir.join("faux.ino");
        std::fs::write(&ino, "void setup() {\n}\nvoid loop() {\n  inconnue();\n}\n").unwrap();
        match sketch::compile(&ino, 9001) {
            Ok(_) => panic!("ce programme ne doit pas compiler"),
            Err(e) if e.contains("Aucun compilateur") && std::env::var_os("PILOMO_EXIGER_COMPILATEUR").is_none() => eprintln!("test ignore : pas de compilateur C++"),
            Err(e) => {
                assert!(e.contains("faux.ino"), "{e}");
                assert!(e.contains("inconnue"), "{e}");
                assert!(e.contains(":4") || e.contains("(4)"), "la ligne 4 doit etre citee : {e}");
            }
        }
    }
}
