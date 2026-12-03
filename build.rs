// Transmet la plate-forme cible au programme : il en a besoin pour trouver le compilateur C++.
fn main() {
    println!("cargo:rustc-env=PILOMO_TARGET={}", std::env::var("TARGET").unwrap());
    println!("cargo:rerun-if-changed=build.rs");
}
