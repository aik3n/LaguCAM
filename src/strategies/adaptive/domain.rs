//! Resolucion especifica del area de desbaste adaptativo.
//! Los datos de montaje comunes se resuelven fuera de las estrategias.
pub(crate) use crate::project::cam_mounting::{
    CamMounting as AdaptiveMounting, resolve_clearance, resolve_stock,
};
use crate::project::{Project, cam_mounting::bounds_valid, operations::OperationArea};
use cam_libre_visor::cam_inputs::Bounds;

pub(crate) fn resolve_operation(
    project: &Project,
    area: OperationArea,
    stock: Bounds,
) -> Result<Bounds, String> {
    let area = area.model_bounds(project)?;
    let operation = Bounds {
        min: area.min,
        max: area.max,
    };
    if !bounds_valid(operation)
        || (0..3).any(|i| operation.min[i].max(stock.min[i]) >= operation.max[i].min(stock.max[i]))
    {
        return Err("Area Z sin interseccion volumetrica con el bruto".into());
    }
    // Fase 4: bruto original lleno; no suponer material superior retirado.
    if operation.max[2] < stock.max[2] {
        return Err(
            "El techo del area Z queda bajo el bruto original; material superior no retirado"
                .into(),
        );
    }
    Ok(operation)
}
