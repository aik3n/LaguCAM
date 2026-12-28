//! Barreras de arquitectura: comprobaciones textuales complementarias al compilador.
//! No son un analizador de dependencias Rust ni prueban ausencia de ciclos transitivos.
use std::{fs, path::Path};

fn source(path: &str) -> String {
    fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join(path))
        .unwrap_or_else(|e| panic!("{path}: {e}"))
        .replace("\r\n", "\n")
}

// Solo se omiten los modulos finales de regresion, no el primer cfg(test):
// algunos archivos contienen funciones de prueba antes del codigo productivo.
fn production(source: &str) -> &str {
    source
        .find("\n#[cfg(test)]\nmod ")
        .map_or(source, |i| &source[..i])
}

fn tokens(source: &str) -> Vec<&str> {
    // Conservador: tambien considera identificadores de literales y comentarios
    // de bloque. No se pretende interpretar macros, alias ni expansion de cfg.
    source
        .lines()
        .flat_map(|line| {
            line.split("//")
                .next()
                .unwrap_or("")
                .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
                .filter(|s| !s.is_empty())
        })
        .collect()
}

fn forbid(path: &str, body: &str, forbidden: &[&str]) {
    let words = tokens(body);
    for &name in forbidden {
        assert!(
            !words.contains(&name),
            "{path}: referencia arquitectonica prohibida: {name}"
        );
    }
}

// Registro explicito de nucleos: ampliar al integrar cada estrategia.
const CORES: &[(&str, &[&str])] = &[
    (
        "rough_3d",
        &["compensation.rs", "levels.rs", "regions.rs", "clearing.rs", "quality.rs", "xyz.rs", "params.rs"],
    ),
    ("adaptive", &["core.rs", "params.rs"]),
    (
        "parallel",
        &["kernel.rs", "core_params.rs", "links.rs", "validation.rs"],
    ),
    (
        "rough_z",
        &[
            "geometry.rs",
            "passes.rs",
            "material.rs",
            "planning.rs",
            "turns.rs",
            "entries.rs",
            "contours.rs",
            "regions.rs",
            "multilevel.rs",
            "multilevel_zgrid.rs",
        ],
    ),
];

#[test]
fn strategy_cores_do_not_depend_on_application_nc_or_other_strategies() {
    let forbidden = [
        "strategies",
        "Project",
        "eframe",
        "egui",
        "CamSession",
        "CamJob",
        "CamResult",
        "CamResults",
        "GeometryCache",
        "CachedSource",
        "PhaseProgress",
        "cam_session",
        "cam_execution",
        "cam_results",
        "cam_geometry_cache",
        "task_progress",
        "operation_editor",
        "persistence",
        "nc_post",
        "nc_interpreter",
        "nc_contract",
        "nc_verify",
        "material_sim",
        "sparse_material",
        "sparse_nc",
        "sparse_runtime",
        "nc_playback_ui",
        "material_ui",
    ];
    for &(name, files) in CORES {
        for file in files {
            let path = format!("src/strategies/{name}/{file}");
            let src = source(&path);
            let body = production(&src);
            forbid(&path, body, &forbidden);
            let compact: String = body
                .lines()
                .map(|l| l.split("//").next().unwrap_or(""))
                .flat_map(str::chars)
                .filter(|c| !c.is_whitespace())
                .collect();
            for pattern in [
                "super::params::",
                "super::{params,",
                "super::{params::",
                "crate::",
                "super::super::",
            ] {
                assert!(
                    !compact.contains(pattern),
                    "{path}: ruta de adaptador o aplicacion: {pattern}"
                );
            }
            for &(other, _) in CORES {
                if other != name {
                    forbid(&path, body, &[other]);
                }
            }
        }
    }
}

#[test]
fn simulator_and_interpreter_do_not_consume_cam_paths() {
    for path in [
        "src/material_sim.rs",
        "src/sparse_material.rs",
        "src/sparse_nc.rs",
        "src/sparse_runtime.rs",
        "src/simulation_clock.rs",
        "src/nc_contract.rs",
        "src/nc_interpreter.rs",
        "src/nc_verify.rs",
    ] {
        let src = source(path);
        forbid(
            path,
            production(&src),
            &[
                "strategies",
                "ParallelTestParameters",
                "StrategyResultDetails",
                "CamResult",
                "CamResults",
                "CamSession",
                "PlannedToolpath",
                "PlannedMove",
                "PlannedMoveKind",
                "toolpath_links",
                "toolpath_validation",
                "cam_plan",
                "cam_results",
            ],
        );
    }
    // material_sim puede consumir GeneratedBatchNc para interpretar SU texto.
    // El interprete no puede recurrir al generador ni al motor de material.
    let src = source("src/nc_interpreter.rs");
    forbid(
        "src/nc_interpreter.rs",
        production(&src),
        &["nc_post", "material_sim", "sparse_material"],
    );
}

#[test]
fn library_and_postprocessor_do_not_pull_in_strategy_kernels() {
    // Los #[path] de lib.rs pertenecen al bloque de pruebas aisladas.
    let src = source("src/lib.rs");
    let body = src.split("\n#[cfg(test)]").next().unwrap();
    forbid(
        "src/lib.rs",
        body,
        &[
            "strategies",
            "parallel",
            "kernel",
            "core_params",
            "egui",
            "eframe",
        ],
    );
    let src = source("src/nc_post.rs");
    forbid(
        "src/nc_post.rs",
        production(&src),
        &[
            "strategies",
            "ParallelTestParameters",
            "CamSession",
            "material_sim",
            "sparse_material",
            "sparse_runtime",
            "nc_playback_ui",
        ],
    );
}

#[test]
fn simulation_clock_and_worker_do_not_depend_on_graphics() {
    for path in ["src/simulation_clock.rs", "src/sparse_runtime.rs"] {
        let src = source(path);
        forbid(
            path,
            production(&src),
            &[
                "egui",
                "eframe",
                "nc_playback_ui",
                "material_ui",
                "sparse_scene_gpu",
            ],
        );
    }
}

#[test]
fn material_geometry_is_independent_of_cam_and_nc_consumers() {
    let path = "src/material_geometry.rs";
    let src = source(path);
    forbid(
        path,
        production(&src),
        &[
            "strategies",
            "Project",
            "CamSession",
            "CamResult",
            "toolpath_links",
            "PlannedToolpath",
            "PlannedMove",
            "nc_contract",
            "nc_interpreter",
            "nc_post",
            "material_sim",
            "sparse_material",
            "sparse_runtime",
            "egui",
            "eframe",
        ],
    );
}

#[test]
fn cam_material_uses_neutral_paths_not_simulation_or_strategy_state() {
    let path = "src/cam_material.rs";
    let src = source(path);
    forbid(
        path,
        production(&src),
        &[
            "strategies",
            "Project",
            "CamSession",
            "CamResult",
            "nc_contract",
            "nc_interpreter",
            "nc_post",
            "material_sim",
            "sparse_material",
            "sparse_nc",
            "sparse_runtime",
            "egui",
            "eframe",
        ],
    );
    for path in [
        "src/material_sim.rs",
        "src/sparse_material.rs",
        "src/sparse_nc.rs",
    ] {
        let src = source(path);
        forbid(
            path,
            production(&src),
            &["cam_material", "CamMaterial", "MaterialPass"],
        );
    }
}

#[test]
fn legacy_material_types_are_the_shared_physical_types() {
    use cam_libre_visor::{material_geometry as physical, material_sim as legacy};

    let cutter: legacy::CutterSpec = physical::CutterSpec {
        shape: physical::CutterShape::Flat,
        diameter_mm: 6.0,
        cutting_length_mm: 10.0,
    };
    let stock: legacy::StockBox = physical::StockBox {
        min_mm: [0.0; 3],
        size_mm: [20.0; 3],
    };
    assert!(cutter.validate().is_ok());
    assert!(stock.validate().is_ok());
    assert_eq!(cutter.nominal_profile().unwrap().radius(), 3.0);
}
