use std::{env, fs, path::PathBuf};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    // Align .text to the next 32 KB flash MMU page so `esptool elf2image`
    // places .rodata (0x42000020) and .text (0x42008000+) in separate MMU pages.
    fs::write(
        out.join("esptool-mmu.x"),
        r#"
SECTIONS {
  .esptool_mmu_align (NOLOAD) : {
    . = ORIGIN(ROM) + 0x8000;
  } > ROM
}
INSERT BEFORE .text;
"#,
    )
    .unwrap();

    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rustc-link-arg=-Tlinkall.x");
    println!("cargo:rustc-link-arg=-Tesptool-mmu.x");
}
