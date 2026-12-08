//! Ventana de consulta común. No conoce objetos de proyecto ni parámetros CAM.
use eframe::egui;

#[derive(Clone)]
struct Information {
    title: String,
    text: String,
}

fn key() -> egui::Id {
    egui::Id::unique("lagucam_information_snapshot")
}

pub(crate) fn open(ctx: &egui::Context, title: String, text: String) {
    ctx.data_mut(|data| data.insert_temp(key(), Information { title, text }));
    ctx.request_repaint();
}

pub(crate) fn clear(ctx: &egui::Context) {
    ctx.data_mut(|data| data.remove::<Information>(key()));
}

pub(crate) fn show(ctx: &egui::Context) {
    let Some(info) = ctx.data(|data| data.get_temp::<Information>(key())) else {
        return;
    };
    let mut open = true;
    let mut close = false;
    egui::Window::new(format!("Información · {}", info.title))
        .id(egui::Id::unique("lagucam_information_window"))
        .open(&mut open)
        .default_size([480.0, 340.0])
        .resizable(true)
        .show(ctx, |ui| {
            ui.small("Datos al abrir la ventana");
            ui.separator();
            egui::ScrollArea::vertical()
                .max_height(420.0)
                .show(ui, |ui| {
                    ui.monospace(&info.text);
                });
            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Copiar").clicked() {
                    ctx.copy_text(info.text.clone());
                }
                close = ui.button("Cerrar").clicked();
            });
        });
    if close || !open {
        clear(ctx);
    }
}
