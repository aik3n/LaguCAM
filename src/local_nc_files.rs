//! Carpeta global de NC y vista de archivos del proyecto, sin dependencia CAM.
use eframe::egui;
use std::{
    collections::BTreeSet,
    fs,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

fn id(key: &str) -> egui::Id {
    egui::Id::unique(("local_nc_files", key))
}
pub fn publish_output(ctx: &egui::Context, path: Option<PathBuf>) {
    ctx.data_mut(|d| {
        if d.get_temp::<Option<PathBuf>>(id("output")).flatten() != path {
            d.insert_temp(id("tree"), State::default());
        }
        d.insert_temp(id("output"), path);
    });
}
pub fn publish_project(ctx: &egui::Context, path: Option<&Path>) {
    let next = path.map(Path::to_path_buf);
    ctx.data_mut(|d| {
        if d.get_temp::<Option<PathBuf>>(id("project")).flatten() != next {
            d.insert_temp(id("tree"), State::default());
            d.insert_temp(id("project"), next);
        }
    });
}
pub fn output_root(ctx: &egui::Context) -> Result<PathBuf, String> {
    if let Some(path) = ctx
        .data(|d| d.get_temp::<Option<PathBuf>>(id("output")))
        .flatten()
    {
        if !path.is_absolute() {
            return Err("La carpeta personalizada debe ser absoluta".into());
        }
        return Ok(path);
    }
    let settings = crate::portable::config_file("settings.json")?;
    let base = settings
        .parent()
        .and_then(Path::parent)
        .ok_or("Raiz portable no disponible")?;
    Ok(base.join("gcode"))
}
// Presentacion exclusivamente: nunca utilizar estas cadenas para acceder al disco.
fn is_portable(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp::<Option<PathBuf>>(id("output")))
        .flatten()
        .is_none()
}
pub fn absolute_label(path: &Path) -> String {
    let value = path.to_string_lossy();
    #[cfg(windows)]
    {
        if let Some(rest) = value.strip_prefix(r"\\?\UNC\") {
            return format!(r"\\{rest}");
        }
        if let Some(rest) = value.strip_prefix(r"\\?\") {
            return rest.to_owned();
        }
    }
    value.into_owned()
}
pub fn directory_label(ctx: &egui::Context, path: &Path) -> String {
    if is_portable(ctx) {
        if let Ok(root) = output_root(ctx) {
            if let Ok(relative) = path.strip_prefix(&root) {
                let suffix = relative.to_string_lossy().replace('\\', "/");
                return if suffix.is_empty() {
                    "/gcode/".into()
                } else {
                    format!("/gcode/{suffix}/")
                };
            }
        }
    }
    absolute_label(path)
}
fn invalidate_tree(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        if let Some(mut state) = d.get_temp::<State>(id("tree")) {
            state.refreshed = None;
            d.insert_temp(id("tree"), state);
        }
    });
    ctx.request_repaint();
}
fn project_dir(ctx: &egui::Context) -> Result<Option<PathBuf>, String> {
    let project = ctx
        .data(|d| d.get_temp::<Option<PathBuf>>(id("project")))
        .flatten();
    project
        .map(|p| {
            let name = p
                .file_stem()
                .filter(|n| !n.is_empty())
                .ok_or("Nombre de proyecto invalido")?;
            Ok(output_root(ctx)?.join(name))
        })
        .transpose()
}
pub fn destination(ui: &mut egui::Ui, key: &str) {
    let dir = project_dir(ui.ctx());
    let mut custom = ui
        .ctx()
        .data(|d| d.get_temp::<bool>(id("custom")))
        .unwrap_or(false);
    ui.push_id(key, |ui| {
        ui.label("Destino de exportacion");
        match dir {
            Ok(Some(path)) => {
                ui.radio_value(&mut custom, false, "Carpeta del proyecto");
                ui.small(directory_label(ui.ctx(), &path))
                    .on_hover_text(absolute_label(&path));
                ui.radio_value(&mut custom, true, "Elegir ubicacion");
            }
            Ok(None) => {
                ui.small("Proyecto sin guardar: elegir ubicacion.");
            }
            Err(error) => {
                ui.colored_label(ui.visuals().error_fg_color, error);
            }
        }
    });
    ui.ctx().data_mut(|d| d.insert_temp(id("custom"), custom));
}
pub fn export_path(
    ctx: &egui::Context,
    filename: &str,
    extension: &str,
) -> Result<Option<PathBuf>, String> {
    let custom = ctx
        .data(|d| d.get_temp::<bool>(id("custom")))
        .unwrap_or(false);
    let dir = if custom { None } else { project_dir(ctx)? };
    if let Some(dir) = dir {
        fs::create_dir_all(&dir)
            .map_err(|e| format!("No se puede crear {}: {e}", dir.display()))?;
        // El nombre se puede editar, conservando el destino automatico.
        let path = rfd::FileDialog::new()
            .set_directory(&dir)
            .add_filter("Programa CNC", &[extension])
            .set_file_name(filename)
            .save_file();
        if let Some(path) = &path {
            let parent = path.parent().ok_or("Ruta sin carpeta")?;
            if parent.canonicalize().map_err(|e| e.to_string())?
                != dir.canonicalize().map_err(|e| e.to_string())?
            {
                return Err(
                    "Para exportar fuera de la carpeta del proyecto selecciona Elegir ubicacion"
                        .into(),
                );
            }
        }
        if path.is_some() {
            invalidate_tree(ctx);
        }
        return Ok(path);
    }
    let path = rfd::FileDialog::new()
        .add_filter("Programa CNC", &[extension])
        .set_file_name(filename)
        .save_file();
    if path.is_some() {
        invalidate_tree(ctx);
    }
    Ok(path)
}
#[derive(Clone)]
struct Entry {
    path: PathBuf,
    folder: bool,
    children: Vec<Entry>,
}
#[derive(Clone, Default)]
struct State {
    root: Option<PathBuf>,
    refreshed: Option<Instant>,
    entries: Vec<Entry>,
    selected: BTreeSet<PathBuf>,
    error: Option<String>,
}
fn scan(path: &Path, depth: usize, budget: &mut usize) -> Result<Vec<Entry>, String> {
    if depth >= 16 {
        return Ok(Vec::new());
    }
    let mut entries = Vec::new();
    for item in fs::read_dir(path).map_err(|e| e.to_string())? {
        if *budget == 0 {
            return Err("Demasiados elementos en la carpeta NC".into());
        }
        *budget -= 1;
        let item = item.map_err(|e| e.to_string())?;
        let ty = item.file_type().map_err(|e| e.to_string())?;
        if ty.is_symlink() {
            continue;
        }
        #[cfg(windows)]
        {
            use std::os::windows::fs::MetadataExt;
            if item
                .metadata()
                .map_err(|e| e.to_string())?
                .file_attributes()
                & 0x400
                != 0
            {
                continue;
            }
        }
        let p = item.path();
        if ty.is_dir() {
            entries.push(Entry {
                children: scan(&p, depth + 1, budget)?,
                path: p,
                folder: true,
            });
        } else if ty.is_file()
            && p.extension().and_then(|v| v.to_str()).is_some_and(|v| {
                ["nc", "gcode", "tap", "ngc", "cnc"]
                    .iter()
                    .any(|e| v.eq_ignore_ascii_case(e))
            })
        {
            entries.push(Entry {
                path: p,
                folder: false,
                children: Vec::new(),
            });
        }
    }
    entries.sort_by(|a, b| b.folder.cmp(&a.folder).then_with(|| a.path.cmp(&b.path)));
    Ok(entries)
}
// Abrir un documento mediante la asociacion del sistema, sin cmd.exe ni espera del editor.
fn open_in_default_app(ctx: &egui::Context, path: PathBuf) {
    let ctx = ctx.clone();
    let worker_ctx = ctx.clone();
    if let Err(error) = std::thread::Builder::new()
        .name("nc-open".into())
        .spawn(move || {
            let result = launch_document(&path);
            worker_ctx.data_mut(|d| d.insert_temp(id("open_error"), result.err()));
            worker_ctx.request_repaint();
        })
    {
        ctx.data_mut(|d| {
            d.insert_temp(
                id("open_error"),
                Some(format!("No se puede abrir el archivo: {error}")),
            )
        });
        ctx.request_repaint();
    }
}

#[cfg(windows)]
fn launch_document(path: &Path) -> Result<(), String> {
    use std::{ffi::c_void, os::windows::ffi::OsStrExt, ptr::null};
    #[repr(C)]
    struct OpenAsInfo {
        file: *const u16,
        class: *const u16,
        flags: u32,
    }
    #[link(name = "shell32")]
    unsafe extern "system" {
        fn ShellExecuteW(
            hwnd: *mut c_void,
            verb: *const u16,
            file: *const u16,
            parameters: *const u16,
            directory: *const u16,
            show: i32,
        ) -> isize;
        fn SHOpenWithDialog(hwnd: *mut c_void, info: *const OpenAsInfo) -> i32;
    }
    #[link(name = "ole32")]
    unsafe extern "system" {
        fn CoInitializeEx(reserved: *mut c_void, flags: u32) -> i32;
        fn CoUninitialize();
    }
    if !path.is_file() {
        return Err("El archivo ya no existe o no es accesible".into());
    }
    // ShellExecute no necesita el prefijo de ruta extendida para rutas normales.
    let name = absolute_label(path);
    let wide: Vec<u16> = std::ffi::OsStr::new(&name)
        .encode_wide()
        .chain(Some(0))
        .collect();
    let hr = unsafe { CoInitializeEx(std::ptr::null_mut(), 2) };
    if hr < 0 {
        return Err(format!("No se pudo inicializar COM: 0x{:08X}", hr as u32));
    }
    let code = unsafe {
        ShellExecuteW(
            std::ptr::null_mut(),
            null(),
            wide.as_ptr(),
            null(),
            null(),
            1,
        )
    };
    let result = if code > 32 {
        Ok(())
    } else if code == 31 || code == 27 {
        let info = OpenAsInfo {
            file: wide.as_ptr(),
            class: null(),
            flags: 4,
        };
        let hr = unsafe { SHOpenWithDialog(std::ptr::null_mut(), &info) };
        // ERROR_CANCELLED: cerrar el selector no constituye un error.
        if hr >= 0 || hr as u32 == 0x800704C7 {
            Ok(())
        } else {
            Err(format!(
                "No se pudo abrir el selector de aplicaciones: 0x{:08X}",
                hr as u32
            ))
        }
    } else {
        Err(format!("Windows no pudo abrir el archivo (codigo {code})"))
    };
    unsafe {
        CoUninitialize();
    }
    result
}

#[cfg(not(windows))]
fn launch_document(path: &Path) -> Result<(), String> {
    if !path.is_file() {
        return Err("El archivo ya no existe o no es accesible".into());
    }
    let program = if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let status = std::process::Command::new(program)
        .arg(path)
        .status()
        .map_err(|e| e.to_string())?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("No se pudo abrir el archivo: {status}"))
    }
}

fn render(ui: &mut egui::Ui, entries: &[Entry], selected: &mut BTreeSet<PathBuf>) {
    for e in entries {
        let name = e.path.file_name().unwrap_or_default().to_string_lossy();
        ui.push_id(&e.path, |ui| {
            if e.folder {
                egui::CollapsingHeader::new(format!("📁 {name}"))
                    .show(ui, |ui| render(ui, &e.children, selected));
            } else {
                let response =
                    ui.selectable_label(selected.contains(&e.path), format!("     {name}"));
                crate::icons::paint(
                    ui,
                    egui::pos2(response.rect.left() + 9.0, response.rect.center().y),
                    crate::icons::LIST,
                    ui.visuals().text_color(),
                    14.0,
                );
                if response.double_clicked() {
                    selected.clear();
                    selected.insert(e.path.clone());
                    open_in_default_app(ui.ctx(), e.path.clone());
                } else if response.clicked() {
                    let multi = ui.input(|i| i.modifiers.ctrl || i.modifiers.command);
                    if !multi {
                        selected.clear();
                    }
                    if !selected.insert(e.path.clone()) {
                        selected.remove(&e.path);
                    }
                }
            }
        });
    }
}
fn retain_files(entries: &[Entry], selected: &mut BTreeSet<PathBuf>) {
    fn collect(entries: &[Entry], paths: &mut BTreeSet<PathBuf>) {
        for e in entries {
            if e.folder {
                collect(&e.children, paths);
            } else {
                paths.insert(e.path.clone());
            }
        }
    }
    let mut paths = BTreeSet::new();
    collect(entries, &mut paths);
    selected.retain(|p| paths.contains(p));
}
pub fn tree(ui: &mut egui::Ui) {
    let dir = project_dir(ui.ctx());
    egui::CollapsingHeader::new("Archivos")
        .default_open(false)
        .show(ui, |ui| {
            let root = match dir {
                Ok(Some(path)) => path,
                Ok(None) => {
                    ui.small("Guarda el proyecto para utilizar su carpeta NC.");
                    return;
                }
                Err(e) => {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                    return;
                }
            };
            let mut state = ui
                .ctx()
                .data(|d| d.get_temp::<State>(id("tree")))
                .unwrap_or_default();
            if state.root.as_ref() != Some(&root) {
                state = State {
                    root: Some(root.clone()),
                    ..Default::default()
                };
            }
            ui.small(directory_label(ui.ctx(), &root))
                .on_hover_text(absolute_label(&root));
            if state
                .refreshed
                .is_none_or(|t| t.elapsed() >= Duration::from_secs(2))
            {
                let result = if root.exists() {
                    scan(&root, 0, &mut 10000)
                } else {
                    Ok(Vec::new())
                };
                match result {
                    Ok(entries) => {
                        state.entries = entries;
                        state.error = None;
                        retain_files(&state.entries, &mut state.selected);
                    }
                    Err(error) => {
                        state.entries.clear();
                        state.selected.clear();
                        state.error = Some(error);
                    }
                }
                state.refreshed = Some(Instant::now());
            }
            if let Some(error) = &state.error {
                ui.colored_label(ui.visuals().error_fg_color, error);
            }
            if state.entries.is_empty() {
                ui.small("No hay programas NC en esta carpeta.");
            }
            render(ui, &state.entries, &mut state.selected);
            if let Some(error) = ui
                .ctx()
                .data(|d| d.get_temp::<Option<String>>(id("open_error")))
                .flatten()
            {
                ui.colored_label(ui.visuals().error_fg_color, error);
                if ui.small_button("Cerrar aviso").clicked() {
                    ui.ctx()
                        .data_mut(|d| d.insert_temp(id("open_error"), None::<String>));
                }
            }
            if !state.selected.is_empty() {
                ui.small(format!("{} archivos seleccionados", state.selected.len()));
            }
            ui.ctx().data_mut(|d| d.insert_temp(id("tree"), state));
            ui.ctx().request_repaint_after(Duration::from_secs(2));
        });
}
// La seleccion local no altera Selection ni invalida los calculos CAM.
pub fn clear_selection(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        if let Some(mut state) = d.get_temp::<State>(id("tree")) {
            state.selected.clear();
            d.insert_temp(id("tree"), state);
        }
    });
}

fn checked_file(root: &Path, path: &Path) -> Result<fs::Metadata, String> {
    let relative = path
        .strip_prefix(root)
        .map_err(|_| "Archivo fuera del proyecto")?;
    if relative.as_os_str().is_empty() {
        return Err("Ruta de archivo invalida".into());
    }
    let mut current = root.to_path_buf();
    for component in relative.components() {
        if !matches!(component, std::path::Component::Normal(_)) {
            return Err("Ruta de archivo invalida".into());
        }
        current.push(component);
        let meta = fs::symlink_metadata(&current).map_err(|e| e.to_string())?;
        if meta.file_type().is_symlink() {
            return Err("No se admiten enlaces".into());
        }
        #[cfg(windows)]
        {
            use std::os::windows::fs::MetadataExt;
            if meta.file_attributes() & 0x400 != 0 {
                return Err("No se admiten puntos de reanalisis".into());
            }
        }
    }
    let meta = fs::symlink_metadata(path).map_err(|e| e.to_string())?;
    if !meta.is_file() {
        return Err("El archivo no existe o no es un archivo normal".into());
    }
    Ok(meta)
}
fn size_label(n: u64) -> String {
    if n < 1024 {
        format!("{n} B")
    } else if n < 1024 * 1024 {
        format!("{:.2} KiB", n as f64 / 1024.0)
    } else if n < 1024 * 1024 * 1024 {
        format!("{:.2} MiB", n as f64 / 1048576.0)
    } else {
        format!("{:.2} GiB", n as f64 / 1073741824.0)
    }
}
// Conversion de dias Unix a calendario gregoriano, sin dependencias adicionales.
fn modified_label(time: std::time::SystemTime) -> String {
    let Ok(d) = time.duration_since(std::time::UNIX_EPOCH) else {
        return "No disponible".into();
    };
    let seconds = d.as_secs();
    let z = (seconds / 86400) as i64 + 719468;
    let era = z / 146097;
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = mp + if mp < 10 { 3 } else { -9 };
    let year = y + if month <= 2 { 1 } else { 0 };
    format!(
        "{day:02}/{month:02}/{year:04} {:02}:{:02} UTC",
        seconds / 3600 % 24,
        seconds / 60 % 60
    )
}
fn valid_name(name: &str) -> bool {
    !name.is_empty()
        && name.trim() == name
        && !name.ends_with('.')
        && name != "."
        && name != ".."
        && !name.chars().any(|c| {
            c.is_control() || matches!(c, '/' | '\\' | ':' | '*' | '?' | '"' | '<' | '>' | '|')
        })
        && !matches!(
            name.split('.')
                .next()
                .unwrap_or("")
                .to_ascii_uppercase()
                .as_str(),
            "CON"
                | "PRN"
                | "AUX"
                | "NUL"
                | "COM1"
                | "COM2"
                | "COM3"
                | "COM4"
                | "COM5"
                | "COM6"
                | "COM7"
                | "COM8"
                | "COM9"
                | "LPT1"
                | "LPT2"
                | "LPT3"
                | "LPT4"
                | "LPT5"
                | "LPT6"
                | "LPT7"
                | "LPT8"
                | "LPT9"
        )
}
#[cfg(windows)]
fn rename_no_replace(from: &Path, to: &Path) -> Result<(), String> {
    use std::os::windows::ffi::OsStrExt;
    #[link(name = "Kernel32")]
    unsafe extern "system" {
        fn MoveFileW(old: *const u16, new: *const u16) -> i32;
    }
    let a: Vec<u16> = from.as_os_str().encode_wide().chain(Some(0)).collect();
    let b: Vec<u16> = to.as_os_str().encode_wide().chain(Some(0)).collect();
    if unsafe { MoveFileW(a.as_ptr(), b.as_ptr()) } == 0 {
        Err(std::io::Error::last_os_error().to_string())
    } else {
        Ok(())
    }
}
#[cfg(not(windows))]
fn rename_no_replace(from: &Path, to: &Path) -> Result<(), String> {
    // hard_link fails if destination already exists; never overwrite it.
    fs::hard_link(from, to).map_err(|e| e.to_string())?;
    if let Err(e) = fs::remove_file(from) {
        return Err(format!(
            "No se pudo quitar el nombre anterior; se conservan ambos: {e}"
        ));
    }
    Ok(())
}
#[derive(Clone, Default)]
struct EditState {
    target: Option<PathBuf>,
    name: String,
    confirm: Vec<PathBuf>,
    error: Option<String>,
}

/// Returns true only when local files own the Properties panel.
pub fn properties(ui: &mut egui::Ui) -> bool {
    let ctx = ui.ctx().clone();
    let Ok(Some(root)) = project_dir(&ctx) else {
        return false;
    };
    let mut state = ctx
        .data(|d| d.get_temp::<State>(id("tree")))
        .unwrap_or_default();
    if state.root.as_ref() != Some(&root) || state.selected.is_empty() {
        return false;
    }
    let paths: Vec<_> = state.selected.iter().cloned().collect();
    let mut edit = ctx
        .data(|d| d.get_temp::<EditState>(id("edit")))
        .unwrap_or_default();
    if edit
        .target
        .as_ref()
        .is_some_and(|p| paths.len() != 1 || !paths.contains(p))
    {
        edit.target = None;
    }
    if !edit.confirm.is_empty() && edit.confirm != paths {
        edit.confirm.clear();
    }
    let mut total = 0u64;
    let mut valid = true;
    for path in &paths {
        match checked_file(&root, path) {
            Ok(m) => {
                total = total.saturating_add(m.len());
                if paths.len() == 1 {
                    ui.heading(path.file_name().unwrap_or_default().to_string_lossy());
                    ui.label(format!("Tamaño: {}", size_label(m.len())))
                        .on_hover_text(format!("{} bytes", m.len()));
                    ui.label(format!(
                        "Modificado: {}",
                        m.modified()
                            .map(modified_label)
                            .unwrap_or_else(|_| "No disponible".into())
                    ));
                }
            }
            Err(e) => {
                valid = false;
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    format!("{}: {e}", absolute_label(path)),
                );
            }
        }
    }
    if paths.len() > 1 {
        ui.heading(format!("{} archivos seleccionados", paths.len()));
        ui.label(format!("Tamaño total: {}", size_label(total)));
    }
    let parent = paths[0].parent().unwrap_or(&root);
    let same_parent = paths.iter().all(|p| p.parent() == Some(parent));
    if same_parent {
        ui.small(directory_label(&ctx, parent))
            .on_hover_text(absolute_label(parent));
    } else {
        ui.small("Varias carpetas");
    }
    ui.separator();
    if valid && paths.len() == 1 && ui.button("Abrir archivo").clicked() {
        open_in_default_app(&ctx, paths[0].clone());
    }
    if valid && same_parent && ui.button("Abrir ubicación").clicked() {
        #[cfg(windows)]
        let result = std::process::Command::new("explorer.exe")
            .arg(absolute_label(parent))
            .spawn();
        #[cfg(not(windows))]
        let result = std::process::Command::new("xdg-open").arg(parent).spawn();
        if let Err(e) = result {
            edit.error = Some(e.to_string());
        }
    }
    if valid && ui.button("Enviar a CNC...").clicked() {
        crate::cnc_files_ui::open_with_files(&ctx, paths.clone());
    }
    if valid && paths.len() == 1 && ui.button("Renombrar").clicked() {
        edit.target = Some(paths[0].clone());
        edit.name = paths[0]
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        edit.confirm.clear();
        edit.error = None;
    }
    if let Some(from) = edit.target.clone() {
        ui.label("Nombre (sin extensión)");
        ui.text_edit_singleline(&mut edit.name);
        ui.horizontal(|ui| {
            if ui.button("Aceptar").clicked() {
                let result = (|| -> Result<PathBuf, String> {
                    checked_file(&root, &from)?;
                    if !valid_name(&edit.name) {
                        return Err("Nombre no válido".into());
                    }
                    let ext = from.extension().ok_or("Archivo sin extensión")?;
                    let mut name = std::ffi::OsString::from(&edit.name);
                    name.push(".");
                    name.push(ext);
                    let to = from.with_file_name(name);
                    if to != from {
                        rename_no_replace(&from, &to)?;
                    }
                    Ok(to)
                })();
                match result {
                    Ok(to) => {
                        state.selected.clear();
                        state.selected.insert(to);
                        state.refreshed = None;
                        edit.target = None;
                        edit.error = None;
                    }
                    Err(e) => edit.error = Some(e),
                }
            }
            if ui.button("Cancelar").clicked() {
                edit.target = None;
            }
        });
    }
    if valid
        && ui
            .button(if paths.len() == 1 {
                "Eliminar archivo"
            } else {
                "Eliminar archivos"
            })
            .clicked()
    {
        edit.confirm = paths.clone();
        edit.target = None;
        edit.error = None;
    }
    if !edit.confirm.is_empty() {
        ui.colored_label(
            ui.visuals().warn_fg_color,
            format!(
                "Eliminar definitivamente {} archivo(s)?",
                edit.confirm.len()
            ),
        );
        ui.horizontal(|ui| {
            if ui.button("Confirmar eliminación").clicked() {
                let mut errors = Vec::new();
                for path in std::mem::take(&mut edit.confirm) {
                    match checked_file(&root, &path)
                        .and_then(|_| fs::remove_file(&path).map_err(|e| e.to_string()))
                    {
                        Ok(()) => {
                            state.selected.remove(&path);
                        }
                        Err(e) => errors.push(format!("{}: {e}", absolute_label(&path))),
                    }
                }
                state.refreshed = None;
                edit.error = if errors.is_empty() {
                    None
                } else {
                    Some(errors.join("\n"))
                };
            }
            if ui.button("Cancelar").clicked() {
                edit.confirm.clear();
            }
        });
    }
    if let Some(e) = &edit.error {
        ui.colored_label(ui.visuals().error_fg_color, e);
    }
    if let Some(e) = ctx
        .data(|d| d.get_temp::<Option<String>>(id("open_error")))
        .flatten()
    {
        ui.colored_label(ui.visuals().error_fg_color, e);
    }
    ctx.data_mut(|d| {
        d.insert_temp(id("tree"), state);
        d.insert_temp(id("edit"), edit);
    });
    ctx.request_repaint_after(Duration::from_secs(2));
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn property_helpers() {
        assert_eq!(size_label(1024), "1.00 KiB");
        assert_eq!(
            modified_label(std::time::UNIX_EPOCH),
            "01/01/1970 00:00 UTC"
        );
        assert!(valid_name("Desbaste 2"));
        for name in ["", "..", "a/b", "CON", "x."] {
            assert!(!valid_name(name));
        }
    }
    #[test]
    fn portable_labels_and_custom_labels() {
        let ctx = egui::Context::default();
        let root = output_root(&ctx).unwrap();
        assert_eq!(directory_label(&ctx, &root), "/gcode/");
        assert_eq!(
            directory_label(&ctx, &root.join("terrain_demo")),
            "/gcode/terrain_demo/"
        );
        publish_output(&ctx, Some(root.clone()));
        assert_eq!(directory_label(&ctx, &root), absolute_label(&root));
    }
    #[test]
    fn project_folder_follows_current_name() {
        let ctx = egui::Context::default();
        let base = std::env::temp_dir().join("lagucam-test-nc");
        publish_output(&ctx, Some(base.clone()));
        assert_eq!(project_dir(&ctx).unwrap(), None);
        publish_project(&ctx, Some(Path::new("Relieve.lagucam")));
        assert_eq!(project_dir(&ctx).unwrap(), Some(base.join("Relieve")));
        publish_project(&ctx, Some(Path::new("Soporte.lagucam")));
        assert_eq!(project_dir(&ctx).unwrap(), Some(base.join("Soporte")));
    }
}
