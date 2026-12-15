//! Resolucion del dominio fisico Z, compartida por el adaptador y la procedencia.
//! No consulta el STL, no calcula trayectorias ni modifica el proyecto.
use crate::project::{Project, operations::OperationArea};
use cam_libre_visor::cam_inputs::{AreaXY, Bounds, validate_clearance_mm};

fn bounds_valid(b: Bounds) -> bool {
    (0..3).all(|i| {
        b.min[i].is_finite()
            && b.max[i].is_finite()
            && b.min[i] < b.max[i]
            && (b.max[i] - b.min[i]).is_finite()
    })
}

pub(crate) fn resolve_stock(project: &Project) -> Result<Bounds, String> {
    let stock = project.stock.as_ref().ok_or("Falta configurar el bruto")?;
    stock.validate().map_err(str::to_owned)?;
    let result = Bounds {
        min: stock.min,
        max: stock.max().ok_or("Bruto invalido")?,
    };
    if !bounds_valid(result) {
        return Err("Bruto Z no representable".into());
    }
    Ok(result)
}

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

pub(crate) fn resolve_clearance(project: &Project, stock: Bounds) -> Result<f64, String> {
    let model = project.model.as_ref().ok_or("Falta el STL del proyecto")?;
    validate_clearance_mm(project.clearance_mm)?;
    if !model.bounds.max[2].is_finite() {
        return Err("Cota superior STL no finita".into());
    }
    let top = model.bounds.max[2].max(stock.max[2]);
    let clearance_z = top + project.clearance_mm;
    if !clearance_z.is_finite() || clearance_z <= top {
        return Err("Despeje global Z no representable".into());
    }
    Ok(clearance_z)
}

fn resolve_workspace(project: &Project, stock: Bounds) -> Result<AreaXY, String> {
    let rect = project
        .workspace
        .rectangle(stock.min, stock.max)
        .map_err(str::to_owned)?;
    let area = AreaXY {
        x_min: rect.min[0],
        x_max: rect.max[0],
        y_min: rect.min[1],
        y_max: rect.max[1],
    };
    area.validate()?;
    Ok(area)
}

fn active_bounds(
    obstacle: &crate::project::obstacle::Obstacle,
    stock: Bounds,
    clearance_z: f64,
) -> Result<Bounds, String> {
    let (min, max) = obstacle
        .bounds(stock.min)
        .map_err(|e| format!("{}: {e}", obstacle.name))?;
    let b = Bounds { min, max };
    if !bounds_valid(b) {
        return Err(format!("Obstaculo Z no representable: {}", obstacle.name));
    }
    if b.max[2] >= clearance_z {
        return Err(format!(
            "Obstaculo activo alcanza el despeje global Z: {}",
            obstacle.name
        ));
    }
    Ok(b)
}

/// Solo geometria efectiva, no identificadores, nombre o visibilidad.
#[derive(Clone, Debug)]
pub(crate) struct RoughZMounting {
    pub(crate) workspace: AreaXY,
    pub(crate) obstacles: Vec<Bounds>,
}

impl RoughZMounting {
    pub(crate) fn capture(
        project: &Project,
        stock: Bounds,
        clearance_z: f64,
    ) -> Result<Self, String> {
        let workspace = resolve_workspace(project, stock)?;
        let mut obstacles = Vec::new();
        obstacles
            .try_reserve_exact(project.obstacles.iter().filter(|o| o.active).count())
            .map_err(|_| "Memoria insuficiente para montaje Z")?;
        for obstacle in project.obstacles.iter().filter(|o| o.active) {
            obstacles.push(active_bounds(obstacle, stock, clearance_z)?);
        }
        Ok(Self {
            workspace,
            obstacles,
        })
    }

    /// Comprobacion por ciclo UI sin reservar vectores ni leer el STL.
    pub(crate) fn is_current(&self, project: &Project) -> bool {
        let Ok(stock) = resolve_stock(project) else {
            return false;
        };
        let Ok(clearance_z) = resolve_clearance(project, stock) else {
            return false;
        };
        if resolve_workspace(project, stock).ok() != Some(self.workspace) {
            return false;
        }
        let mut active = project.obstacles.iter().filter(|o| o.active);
        for old in &self.obstacles {
            let Some(obstacle) = active.next() else {
                return false;
            };
            let Ok(now) = active_bounds(obstacle, stock, clearance_z) else {
                return false;
            };
            if old.min != now.min || old.max != now.max {
                return false;
            }
        }
        active.next().is_none()
    }
}
