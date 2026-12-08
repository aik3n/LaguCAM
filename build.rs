//! Recurso de icono de Windows, derivado del ICO sin dependencias Cargo nuevas.
use std::{env, fs, path::PathBuf, process::Command};

fn u16_at(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap())
}
fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}
fn put16(out: &mut Vec<u8>, value: u16) {
    out.extend_from_slice(&value.to_le_bytes());
}
fn put32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_le_bytes());
}

// Formato RES de Win32: identificadores ordinales y alineacion DWORD.
fn resource(out: &mut Vec<u8>, kind: u16, id: u16, data: &[u8]) {
    put32(out, u32::try_from(data.len()).unwrap());
    put32(out, 32); // HeaderSize
    put16(out, 0xffff);
    put16(out, kind);
    put16(out, 0xffff);
    put16(out, id);
    put32(out, 0); // DataVersion
    put16(out, if kind == 0 { 0 } else { 0x1030 }); // MemoryFlags
    put16(out, if kind == 16 { 0x0409 } else { 0 }); // LanguageID
    put32(out, 0); // Version
    put32(out, 0); // Characteristics
    out.extend_from_slice(data);
    while !out.len().is_multiple_of(4) {
        out.push(0);
    }
}

fn icon_res(ico: &[u8]) -> Vec<u8> {
    assert_eq!(u16_at(ico, 0), 0);
    assert_eq!(u16_at(ico, 2), 1);
    let count = u16_at(ico, 4);
    assert!(count > 0);
    let mut group = ico[..6].to_vec();
    let mut res = Vec::new();
    resource(&mut res, 0, 0, &[]); // Cabecera nula obligatoria.
    for i in 0..count {
        let at = 6 + usize::from(i) * 16;
        let len = u32_at(ico, at + 8) as usize;
        let start = u32_at(ico, at + 12) as usize;
        let id = i + 1;
        // GRPICONDIRENTRY conserva los primeros 12 bytes de ICONDIRENTRY
        // y sustituye el offset por el identificador RT_ICON.
        group.extend_from_slice(&ico[at..at + 12]);
        put16(&mut group, id);
        resource(&mut res, 3, id, &ico[start..start + len]);
    }
    resource(&mut res, 14, 1, &group); // RT_GROUP_ICON
    res
}

// VERSIONINFO de Windows. Las longitudes de cadenas se expresan en UTF-16;
// las de datos binarios en bytes. Cada bloque y sus hijos se alinean a DWORD.
fn utf16(value: &str) -> Vec<u8> {
    value
        .encode_utf16()
        .chain(Some(0))
        .flat_map(u16::to_le_bytes)
        .collect()
}

fn align(out: &mut Vec<u8>) {
    while !out.len().is_multiple_of(4) {
        out.push(0);
    }
}

fn version_block(key: &str, text: bool, value: &[u8], children: &[Vec<u8>]) -> Vec<u8> {
    let mut out = vec![0, 0];
    let value_len = if text { value.len() / 2 } else { value.len() };
    put16(&mut out, u16::try_from(value_len).unwrap());
    put16(&mut out, if text { 1 } else { 0 });
    out.extend(utf16(key));
    align(&mut out);
    out.extend_from_slice(value);
    for child in children {
        align(&mut out);
        out.extend_from_slice(child);
    }
    let len = u16::try_from(out.len()).unwrap();
    out[..2].copy_from_slice(&len.to_le_bytes());
    out
}

fn version_info() -> Vec<u8> {
    let version = env!("CARGO_PKG_VERSION");
    let major: u16 = env!("CARGO_PKG_VERSION_MAJOR").parse().unwrap();
    let minor: u16 = env!("CARGO_PKG_VERSION_MINOR").parse().unwrap();
    let patch: u16 = env!("CARGO_PKG_VERSION_PATCH").parse().unwrap();
    let ms = (u32::from(major) << 16) | u32::from(minor);
    let ls = u32::from(patch) << 16;
    let mut fixed = Vec::new();
    for value in [
        0xfeef04bd, 0x10000, ms, ls, ms, ls, 0x3f, 0, 0x40004, 1, 0, 0, 0,
    ] {
        put32(&mut fixed, value);
    }
    let strings: Vec<_> = [
        ("FileDescription", "LaguCAM - CAM CNC 3 ejes"),
        ("ProductName", "LaguCAM"),
        ("InternalName", "LaguCAM"),
        ("OriginalFilename", "LaguCAM.exe"),
        ("FileVersion", version),
        ("ProductVersion", version),
    ]
    .into_iter()
    .map(|(key, value)| version_block(key, true, &utf16(value), &[]))
    .collect();
    let table = version_block("040904B0", true, &[], &strings);
    let string_info = version_block("StringFileInfo", true, &[], &[table]);
    let translation = version_block("Translation", false, &[0x09, 0x04, 0xb0, 0x04], &[]);
    let var_info = version_block("VarFileInfo", true, &[], &[translation]);
    version_block("VS_VERSION_INFO", false, &fixed, &[string_info, var_info])
}

fn main() {
    println!("cargo:rerun-if-changed=assets/lagucam.ico");
    println!("cargo:rerun-if-changed=build.rs");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        return;
    }
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));
    let res = out.join("lagucam.res");
    let mut resources = icon_res(include_bytes!("assets/lagucam.ico"));
    resource(&mut resources, 16, 1, &version_info());
    fs::write(&res, resources).expect("No se pudo preparar el recurso Windows");
    let linker_input = if env::var("CARGO_CFG_TARGET_ENV").as_deref() == Ok("msvc") {
        // link.exe y lld-link aceptan directamente el formato RES.
        res
    } else {
        // MinGW necesita COFF. Permitir elegir el windres del toolchain.
        println!("cargo:rerun-if-env-changed=WINDRES");
        let target = env::var("TARGET").expect("TARGET");
        let arch = env::var("CARGO_CFG_TARGET_ARCH").expect("TARGET_ARCH");
        let format = match arch.as_str() {
            "x86" => "pe-i386",
            "x86_64" => "pe-x86-64",
            "aarch64" => "pe-aarch64-little",
            _ => panic!("Arquitectura Windows no soportada para recursos: {arch}"),
        };
        let obj = out.join("lagucam-icon.o");
        let mut candidates = Vec::new();
        if let Some(tool) = env::var_os("WINDRES") {
            candidates.push(tool);
        } else {
            candidates.push(format!("{target}-windres").into());
            let mingw_arch = if arch == "x86" { "i686" } else { arch.as_str() };
            candidates.push(format!("{mingw_arch}-w64-mingw32-windres").into());
            candidates.push("windres".into());
        }
        let mut linked = false;
        for tool in candidates {
            match Command::new(&tool)
                .args(["-J", "res", "-O", "coff", "-F", format, "-i"])
                .arg(&res)
                .arg("-o")
                .arg(&obj)
                .status()
            {
                Ok(status) if status.success() => {
                    linked = true;
                    break;
                }
                _ => continue,
            }
        }
        assert!(
            linked,
            "MinGW requiere windres; configura WINDRES con su ruta"
        );
        obj
    };
    println!(
        "cargo:rustc-link-arg-bin=LaguCAM={}",
        linker_input.display()
    );
}
