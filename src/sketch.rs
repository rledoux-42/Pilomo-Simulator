//! Compile un programme Arduino (.ino) en bibliotheque dynamique chargeable par le simulateur.
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

const HEADERS: [(&str, &str); 6] = [
    ("Arduino.h", include_str!("../arduino/Arduino.h")),
    ("Wire.h", include_str!("../arduino/Wire.h")),
    ("Servo.h", include_str!("../arduino/Servo.h")),
    ("SoftwareSerial.h", include_str!("../arduino/SoftwareSerial.h")),
    ("LiquidCrystal_I2C.h", include_str!("../arduino/LiquidCrystal_I2C.h")),
    ("runtime.cpp", include_str!("../arduino/runtime.cpp")),
];

pub fn work_dir() -> PathBuf {
    std::env::temp_dir().join("pilomo-sim")
}

/// Supprime les programmes compiles lors des sessions precedentes.
pub fn clean_old() {
    if let Ok(rd) = fs::read_dir(work_dir()) {
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().to_string();
            if n.starts_with("run_") || n.starts_with("prog_") || n.starts_with("code_") {
                let _ = fs::remove_file(e.path());
            }
        }
    }
}

fn lib_ext() -> &'static str {
    if cfg!(windows) {
        "dll"
    } else if cfg!(target_os = "macos") {
        "dylib"
    } else {
        "so"
    }
}

/// Compile `sketch` ; renvoie le chemin de la bibliotheque, ou les messages d'erreur du compilateur.
pub fn compile(sketch: &Path, serial: u64) -> Result<PathBuf, String> {
    let sketch = fs::canonicalize(sketch).map_err(|_| format!("Fichier introuvable : {}", sketch.display()))?;
    let sketch = PathBuf::from(display_path(&sketch));
    let dir = work_dir();
    fs::create_dir_all(&dir).map_err(|e| format!("creation de {} : {e}", dir.display()))?;
    for (name, text) in HEADERS {
        fs::write(dir.join(name), text).map_err(|e| e.to_string())?;
    }
    // binary.h : constantes B0 ... B11111111 comme sur Arduino
    let mut bin = String::from("#pragma once\n");
    for len in 1..=8u32 {
        for v in 0..(1u32 << len) {
            let _ = writeln!(bin, "#define B{:0width$b} {}", v, v, width = len as usize);
        }
    }
    fs::write(dir.join("binary.h"), bin).map_err(|e| e.to_string())?;

    // Le .ino devient un .cpp : include Arduino.h + prototypes automatiques (comme l'IDE Arduino)
    let src = fs::read_to_string(&sketch).map_err(|e| format!("lecture de {} : {e}", sketch.display()))?;
    let src = src.trim_start_matches('\u{feff}').replace("\r\n", "\n");
    let (protos, first_line) = prototypes(&src);
    let fname = display_path(&sketch).replace('\\', "\\\\");
    let lines: Vec<&str> = src.split('\n').collect();
    let cut = first_line.unwrap_or(lines.len()).min(lines.len());
    let mut cpp = String::from("#include \"Arduino.h\"\n");
    let _ = writeln!(cpp, "#line 1 \"{fname}\"");
    for l in &lines[..cut] {
        cpp.push_str(l);
        cpp.push('\n');
    }
    for p in &protos {
        cpp.push_str(p);
        cpp.push_str(";\n");
    }
    let _ = writeln!(cpp, "#line {} \"{fname}\"", cut + 1);
    for l in &lines[cut..] {
        cpp.push_str(l);
        cpp.push('\n');
    }
    cpp.push_str("\nPILOMO_EXPORT void pilomo_setup() { setup(); }\nPILOMO_EXPORT void pilomo_loop() { loop(); }\n");
    // un fichier par compilation : deux compilations simultanees ne se marchent pas dessus
    let wrapper = format!("code_{}_{}.cpp", std::process::id(), serial);
    fs::write(dir.join(&wrapper), cpp).map_err(|e| e.to_string())?;

    let out = dir.join(format!("prog_{}_{}.{}", std::process::id(), serial, lib_ext()));
    let sketch_dir = sketch.parent().unwrap_or(Path::new(".")).to_path_buf();

    let mut tried = Vec::new();
    for (mut cmd, label) in compilers(&dir, &sketch_dir, &wrapper, &out) {
        cmd.current_dir(&dir);
        #[cfg(windows)]
        {
            // pas de fenetre de console qui clignote a chaque compilation
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
        }
        match cmd.output() {
            Ok(o) if o.status.success() && out.exists() => return Ok(out),
            Ok(o) => {
                // le compilateur existe : ses messages sont les erreurs du programme
                let mut msg = String::from_utf8_lossy(&o.stdout).to_string();
                msg.push_str(&String::from_utf8_lossy(&o.stderr));
                let msg: String = msg.lines().filter(|l| !l.trim().is_empty() && !l.trim().eq(wrapper.as_str()) && !l.trim().eq("runtime.cpp") && !l.contains("Generating Code") && !l.contains("Génération de code")).collect::<Vec<_>>().join("\n");
                return Err(if msg.is_empty() { format!("Le compilateur ({label}) a échoué sans message.") } else { msg });
            }
            Err(e) => tried.push(format!("{label} : {e}")),
        }
    }
    Err(format!(
        "Aucun compilateur C++ trouvé.\nInstalle « Build Tools pour Visual Studio » (charge de travail C++) ou g++ (MSYS2/MinGW) dans le PATH.\n\nEssais :\n{}",
        tried.join("\n")
    ))
}

/// Compilateurs a essayer, dans l'ordre : celui que trouve `cc` (MSVC sous Windows), puis g++ et clang++.
fn compilers(dir: &Path, sketch_dir: &Path, wrapper: &str, out: &Path) -> Vec<(Command, String)> {
    let mut v = Vec::new();
    let target = env!("PILOMO_TARGET");
    let gnu_args = |cmd: &mut Command| {
        cmd.args(["-shared", "-O1", "-w", "-fpermissive", "-I"]).arg(dir).arg("-I").arg(sketch_dir).args([wrapper, "runtime.cpp", "-o"]).arg(out);
        if cfg!(windows) {
            // bibliotheque C++ incluse dans la DLL : elle ne depend de rien d'autre
            cmd.arg("-static");
        } else {
            cmd.arg("-fPIC");
        }
    };
    // 1) compilateur fourni avec le simulateur (release Windows), toujours prioritaire
    if let Some(c) = bundled_compiler() {
        let mut cmd = Command::new(&c);
        gnu_args(&mut cmd);
        v.push((cmd, c.display().to_string()));
    }
    // 2) compilateur installe sur le PC (Visual Studio sous Windows)
    if let Ok(tool) = cc::Build::new().cpp(true).target(target).host(target).opt_level(1).debug(false).cargo_metadata(false).warnings(false).try_get_compiler() {
        let label = tool.path().display().to_string();
        let mut cmd = tool.to_command(); // chemin du compilateur + variables d'environnement (INCLUDE, LIB...)
        if tool.is_like_msvc() {
            let mut fe = std::ffi::OsString::from("/Fe:");
            fe.push(out);
            cmd.args(["/nologo", "/EHsc", "/utf-8", "/LD", "/O1", "/w", "/I"]).arg(dir).arg("/I").arg(sketch_dir).args([wrapper, "runtime.cpp"]).arg(fe);
        } else {
            gnu_args(&mut cmd);
        }
        v.push((cmd, label));
    }
    // 3) compilateurs du PATH (MSYS2, Linux...)
    for name in ["g++", "clang++"] {
        let mut cmd = Command::new(name);
        gnu_args(&mut cmd);
        v.push((cmd, name.to_string()));
    }
    v
}

/// Compilateur C++ portable livre avec la release Windows : dossier `compilateur` a cote de l'executable.
/// La variable d'environnement PILOMO_COMPILATEUR permet d'en imposer un autre (utilisee par les tests).
fn bundled_compiler() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("PILOMO_COMPILATEUR") {
        let p = PathBuf::from(p);
        if p.exists() {
            return Some(p);
        }
    }
    let exe = std::env::current_exe().ok()?;
    let bin = exe.parent()?.join("compilateur").join("bin");
    ["x86_64-w64-mingw32-clang++.exe", "clang++.exe", "clang++"].iter().map(|n| bin.join(n)).find(|p| p.exists())
}

fn display_path(p: &Path) -> String {
    let s = p.display().to_string();
    s.strip_prefix(r"\\?\").unwrap_or(&s).to_string()
}

/// Cherche les definitions de fonctions au niveau global et renvoie leurs prototypes,
/// ainsi que la ligne (base 0) de la premiere fonction.
fn prototypes(src: &str) -> (Vec<String>, Option<usize>) {
    // 1) on efface commentaires, chaines et lignes de preprocesseur (en gardant les retours a la ligne)
    let b: Vec<char> = src.chars().collect();
    let mut clean = String::with_capacity(b.len());
    let mut i = 0;
    let mut line_start = true;
    while i < b.len() {
        let c = b[i];
        if c == '/' && i + 1 < b.len() && b[i + 1] == '/' {
            while i < b.len() && b[i] != '\n' {
                clean.push(' ');
                i += 1;
            }
        } else if c == '/' && i + 1 < b.len() && b[i + 1] == '*' {
            while i < b.len() && !(b[i] == '*' && i + 1 < b.len() && b[i + 1] == '/') {
                clean.push(if b[i] == '\n' { '\n' } else { ' ' });
                i += 1;
            }
            clean.push_str("  ");
            i += 2;
        } else if c == '"' || c == '\'' {
            clean.push(' ');
            i += 1;
            while i < b.len() && b[i] != c && b[i] != '\n' {
                if b[i] == '\\' {
                    clean.push(' ');
                    i += 1;
                }
                clean.push(' ');
                i += 1;
            }
            clean.push(' ');
            i += 1;
        } else if c == '#' && line_start {
            loop {
                while i < b.len() && b[i] != '\n' {
                    clean.push(' ');
                    i += 1;
                }
                // ligne de preprocesseur prolongee par un antislash
                if i >= 2 && b[i - 1] == '\\' && i < b.len() {
                    clean.push('\n');
                    i += 1;
                } else {
                    break;
                }
            }
        } else {
            if c == '\n' {
                line_start = true;
            } else if !c.is_whitespace() {
                line_start = false;
            }
            clean.push(c);
            i += 1;
            continue;
        }
        line_start = false;
    }

    // 2) parcours au niveau d'accolade 0
    let mut protos = Vec::new();
    let mut first = None;
    let mut depth = 0i32;
    let mut stmt = String::new();
    let mut stmt_line = 0usize;
    let mut line = 0usize;
    for c in clean.chars() {
        match c {
            '{' => {
                if depth == 0 {
                    if let Some(p) = as_function(&stmt) {
                        if first.is_none() {
                            first = Some(stmt_line);
                        }
                        if !p.contains(" setup(") && !p.contains(" loop(") {
                            protos.push(p);
                        }
                    }
                    stmt.clear();
                }
                depth += 1;
            }
            '}' => {
                depth -= 1;
                if depth == 0 {
                    stmt.clear();
                }
            }
            ';' if depth == 0 => stmt.clear(),
            _ if depth == 0 => {
                if stmt.trim().is_empty() && !c.is_whitespace() {
                    stmt_line = line;
                }
                stmt.push(c);
            }
            _ => {}
        }
        if c == '\n' {
            line += 1;
        }
    }
    (protos, first)
}

fn as_function(stmt: &str) -> Option<String> {
    let s: String = stmt.split_whitespace().collect::<Vec<_>>().join(" ");
    if !s.ends_with(')') || s.contains('=') {
        return None;
    }
    let open = s.find('(')?;
    let head = s[..open].trim_end();
    let name_start = head.rfind(|ch: char| !(ch.is_alphanumeric() || ch == '_')).map(|p| p + 1)?;
    let name = &head[name_start..];
    let ret = head[..name_start].trim();
    if name.is_empty() || ret.is_empty() || ret.contains("::") {
        return None;
    }
    let first_word = ret.split(|ch: char| !(ch.is_alphanumeric() || ch == '_')).next().unwrap_or("");
    const KW: [&str; 12] = [
        "if", "else", "for", "while", "switch", "do", "return", "class", "struct", "namespace", "enum", "typedef",
    ];
    if KW.contains(&first_word) || KW.contains(&name) {
        return None;
    }
    Some(s)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trouve_les_fonctions_et_ignore_setup_et_loop() {
        let src = "int x = 3;\nvoid setup() {\n}\nvoid loop() {\n  avancer(1);\n}\nvoid avancer(int v) {\n}\nint lire(void)\n{\n  return 0;\n}\n";
        let (protos, first) = prototypes(src);
        assert_eq!(protos, vec!["void avancer(int v)", "int lire(void)"]);
        assert_eq!(first, Some(1), "la premiere fonction (setup) est a la ligne 2");
    }

    #[test]
    fn ignore_commentaires_chaines_et_preprocesseur() {
        let src = "// void faux1() {\n/* void faux2() { */\n#define M(x) do { x; } while (0)\nconst char *s = \"void faux3() {\";\nvoid vrai() {\n  if (a) { }\n  while (b) { }\n}\n";
        let (protos, first) = prototypes(src);
        assert_eq!(protos, vec!["void vrai()"]);
        assert_eq!(first, Some(4));
    }

    #[test]
    fn ignore_structures_tableaux_et_instructions() {
        let src = "struct P { int a; };\nint t[] = { 1, 2 };\nclass C { void m() { } };\nunsigned long duree(unsigned long a, int *b) {\n  return a;\n}\n";
        let (protos, _) = prototypes(src);
        assert_eq!(protos, vec!["unsigned long duree(unsigned long a, int *b)"]);
    }

    #[test]
    fn reconnait_ce_qui_est_une_fonction() {
        assert!(as_function("void f()").is_some());
        assert!(as_function("static inline bool  ok ( int a )").is_some());
        assert!(as_function("if (x)").is_none());
        assert!(as_function("f()").is_none(), "pas de type de retour");
        assert!(as_function("int t[2] = g()").is_none());
        assert!(as_function("void C::m()").is_none(), "methode de classe : deja declaree");
    }

    #[test]
    fn sans_fonction_pas_de_point_d_insertion() {
        let (protos, first) = prototypes("int a;\n#include <Wire.h>\n");
        assert!(protos.is_empty());
        assert_eq!(first, None);
    }
}
