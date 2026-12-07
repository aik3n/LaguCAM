//! Preparacion NC en CPU: instantaneas ligeras, cancelacion y publicacion vigente.
use crate::{
    cam_results::CamResults,
    nc_playback_ui::material_cache_context,
    post_ui::PostUi,
    project::{
        Project,
        operations::{OperationKind, OperationStatus},
    },
    task_progress::PhaseProgress,
    tools::{
        cam_adapter::ToolSignature,
        model::{Tool, ToolLibrary},
    },
};
use cam_libre_visor::{nc_post::PostProcessorProfile, sparse_material::MaterialCacheContext};
use eframe::egui;
use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, TryRecvError},
    },
    time::Duration,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Scope {
    One(usize),
    // Incluye la operacion solicitada aunque este desactivada (via individual).
    Prefix(Option<usize>),
}

impl Scope {
    /// El alcance NC decide los indices; el almacen CAM no conoce la politica NC.
    pub(crate) fn snapshot(self, project: &Project, results: &CamResults) -> CamResults {
        results.snapshot(
            project
                .operations
                .items
                .iter()
                .enumerate()
                .filter(|(index, op)| self.includes(*index, op.active))
                .map(|(index, _)| index),
        )
    }

    pub(crate) fn includes(self, index: usize, active: bool) -> bool {
        match self {
            Self::One(i) => index == i,
            Self::Prefix(Some(i)) => index == i || (index < i && active),
            Self::Prefix(None) => active,
        }
    }
}

#[derive(Clone, PartialEq)]
struct OperationRevision {
    index: usize,
    active: bool,
    name: String,
    kind: OperationKind,
    status: OperationStatus,
    tool_id: Option<String>,
    tool_number: Option<u32>,
    result_id: Option<u64>,
    signature: Option<ToolSignature>,
    tool: Option<Tool>,
}

#[derive(Clone, PartialEq)]
pub(crate) struct Revision {
    scope: Scope,
    setup: MaterialCacheContext,
    profile: Option<PostProcessorProfile>,
    operations: Vec<OperationRevision>,
}

impl Revision {
    pub(crate) fn capture(
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
        scope: Scope,
    ) -> Self {
        let operations = project
            .operations
            .items
            .iter()
            .enumerate()
            .filter(|(index, op)| scope.includes(*index, op.active))
            .map(|(index, op)| OperationRevision {
                index,
                active: op.active,
                name: op.name.clone(),
                kind: op.kind.clone(),
                status: op.status.clone(),
                tool_id: op.tool_id.clone(),
                tool_number: op.tool_number,
                result_id: results.simulation_result_id(index),
                signature: results.simulation_tool_signature(index),
                tool: op
                    .tool_id
                    .as_deref()
                    .and_then(|id| library.get(id))
                    .cloned(),
            })
            .collect();
        Self {
            scope,
            setup: material_cache_context(project),
            profile: post.profiles_for_export().into_iter().next(),
            operations,
        }
    }
    /// Dos alcances de simulacion pueden describir exactamente el mismo lote NC.
    /// No sirve para exportaciones individuales ni operaciones inactivas.
    pub(crate) fn same_batch_program(&self, other: &Self) -> bool {
        matches!(self.scope, Scope::Prefix(_))
            && matches!(other.scope, Scope::Prefix(_))
            && !self.operations.is_empty()
            && self.operations.iter().all(|op| op.active)
            && self.setup == other.setup
            && self.profile == other.profile
            && self.operations == other.operations
    }

    /// Un lote NC puede servir una vista de un prefijo activo identico.
    /// Todas solo puede reutilizar un lote con exactamente sus operaciones.
    pub(crate) fn covers_batch_prefix(&self, other: &Self) -> bool {
        self.same_batch_program(other)
            || (matches!(self.scope, Scope::Prefix(_))
                && matches!(other.scope, Scope::Prefix(Some(_)))
                && !other.operations.is_empty()
                && self.operations.iter().all(|op| op.active)
                && self.setup == other.setup
                && self.profile == other.profile
                && self.operations.starts_with(&other.operations))
    }

    /// Si cambia el sufijo, conservar exclusivamente el prefijo vigente.
    /// No consulta movimientos ni acepta una operacion nueva o reordenada.
    pub(crate) fn current_batch_prefix(
        &self,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
    ) -> Option<(Self, usize)> {
        if !matches!(self.scope, Scope::Prefix(_)) || !self.operations.iter().all(|op| op.active) {
            return None;
        }
        let current = Self::capture(project, results, library, post, Scope::Prefix(None));
        if self.setup != current.setup || self.profile != current.profile {
            return None;
        }
        let index = self
            .operations
            .iter()
            .zip(&current.operations)
            .take_while(|(old, new)| old == new)
            .last()?
            .0
            .index;
        let prefix = Self::capture(project, results, library, post, Scope::Prefix(Some(index)));
        self.covers_batch_prefix(&prefix).then_some((prefix, index))
    }

    pub(crate) fn current(
        &self,
        project: &Project,
        results: &CamResults,
        library: &ToolLibrary,
        post: &PostUi,
    ) -> bool {
        *self == Self::capture(project, results, library, post, self.scope)
    }
}

static RUNNING: AtomicBool = AtomicBool::new(false);
pub(crate) fn busy() -> bool {
    RUNNING.load(Ordering::Acquire)
}
struct Permit;
impl Permit {
    fn acquire() -> Result<Self, String> {
        RUNNING
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .map(|_| Self)
            .map_err(|_| "Hay otra preparacion NC en curso".into())
    }
}
impl Drop for Permit {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Release);
    }
}

pub(crate) struct Work {
    cancel: Arc<AtomicBool>,
    phases: Arc<PhaseProgress>,
}
impl Work {
    pub(crate) fn check(&self) -> Result<(), String> {
        if self.cancel.load(Ordering::Acquire) {
            Err("Preparacion NC cancelada".into())
        } else {
            Ok(())
        }
    }
    pub(crate) fn advance(&self, next: usize) -> Result<(), String> {
        self.check()?;
        self.phases.advance(next);
        Ok(())
    }
}

pub(crate) struct Job<T> {
    pub(crate) revision: Revision,
    rx: Receiver<Result<T, String>>,
    cancel: Arc<AtomicBool>,
    phases: Arc<PhaseProgress>,
    labels: &'static [&'static str],
}
impl<T: Send + 'static> Job<T> {
    pub(crate) fn start(
        revision: Revision,
        labels: &'static [&'static str],
        work: impl FnOnce(&Work) -> Result<T, String> + Send + 'static,
    ) -> Result<Self, String> {
        Self::start_with_completion(revision, labels, labels.len(), work)
    }
    /// A simulation can carry the same measured phase state into the material worker.
    pub(crate) fn start_with_completion(
        revision: Revision,
        labels: &'static [&'static str],
        completion_phase: usize,
        work: impl FnOnce(&Work) -> Result<T, String> + Send + 'static,
    ) -> Result<Self, String> {
        assert!(completion_phase > 0 && completion_phase <= labels.len());
        let permit = Permit::acquire()?;
        let cancel = Arc::new(AtomicBool::new(false));
        let phases = Arc::new(PhaseProgress::new(labels));
        let worker = Work {
            cancel: cancel.clone(),
            phases: phases.clone(),
        };
        let (tx, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("lagucam-nc-prepare".into())
            .spawn(move || {
                let _permit = permit;
                let result = worker
                    .check()
                    .and_then(|_| work(&worker))
                    .and_then(|value| {
                        worker.advance(completion_phase)?;
                        Ok(value)
                    });
                if result.is_err() || completion_phase == labels.len() {
                    worker.phases.stop();
                    worker.phases.snapshot().log(
                        "NC",
                        if result.is_ok() {
                            "complete"
                        } else {
                            "error/cancel"
                        },
                    );
                }
                let _ = tx.send(result);
            })
            .map_err(|error| format!("No se pudo iniciar preparacion NC: {error}"))?;
        Ok(Self {
            revision,
            rx,
            cancel,
            phases,
            labels,
        })
    }
    pub(crate) fn cancel(&self) {
        self.cancel.store(true, Ordering::Release);
    }
    pub(crate) fn cancelling(&self) -> bool {
        self.cancel.load(Ordering::Acquire)
    }
    pub(crate) fn label(&self) -> &'static str {
        if self.cancelling() {
            return "Cancelando NC...";
        }
        self.phases
            .snapshot()
            .active_index()
            .and_then(|i| self.labels.get(i).copied())
            .unwrap_or("Publicando NC...")
    }
    pub(crate) fn poll(&self, ctx: &egui::Context) -> Option<Result<T, String>> {
        match self.rx.try_recv() {
            Ok(result) => Some(if self.cancelling() {
                Err("Preparacion NC cancelada".into())
            } else {
                result
            }),
            Err(TryRecvError::Disconnected) => {
                Some(Err("El trabajador NC termino sin resultado".into()))
            }
            Err(TryRecvError::Empty) => {
                ctx.request_repaint_after(Duration::from_millis(80));
                None
            }
        }
    }
    pub(crate) fn phases(&self) -> Arc<PhaseProgress> {
        Arc::clone(&self.phases)
    }
    pub(crate) fn show(&self, ui: &mut egui::Ui) {
        let phases = self.phases.snapshot();
        let cancelling = self.cancelling();
        if crate::task_progress::show_window(
            ui.ctx(),
            "Preparando NC",
            "lagucam_nc_progress",
            phases.elapsed_seconds(),
            "",
            cancelling,
            egui::Align2::CENTER_TOP,
            egui::vec2(0.0, 52.0),
            |ui| phases.show(ui, None, cancelling),
        ) {
            self.cancel();
        }
    }
}
impl<T> Drop for Job<T> {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::operations::Operation;
    fn operation(active: bool) -> Operation {
        Operation {
            name: "test".into(),
            active,
            visible: true,
            kind: OperationKind::ParallelTest(Default::default()),
            area: Default::default(),
            conditions: crate::project::operations::default_cutting_conditions(),
            status: OperationStatus::Ready,
            tool_id: None,
            tool_number: None,
            toolpath_id: None,
        }
    }
    #[test]
    fn scopes_follow_active_prefix_not_visibility() {
        let scope = Scope::Prefix(Some(2));
        assert!(scope.includes(0, true));
        assert!(!scope.includes(1, false));
        assert!(scope.includes(2, false));
        assert!(!scope.includes(3, true));
        assert!(Scope::One(2).includes(2, false));
        assert!(!Scope::One(2).includes(1, true));
    }
    #[test]
    fn revision_rejects_changes_but_not_visibility_or_later_operations() {
        // No se lee configuracion personal: esta prueba construye el post en memoria.
        let post = PostUi::test_default();
        let mut project = Project::default();
        project.operations.items = vec![operation(true), operation(true), operation(true)];
        let results = CamResults::default();
        let library = ToolLibrary::default();
        let rev = Revision::capture(&project, &results, &library, &post, Scope::Prefix(Some(1)));
        project.operations.items[0].visible = false;
        project.operations.items[2].active = false;
        assert!(rev.current(&project, &results, &library, &post));
        project.operations.items[0].active = false;
        assert!(!rev.current(&project, &results, &library, &post));
        project.operations.items[0].active = true;
        project.model_session += 1;
        assert!(!rev.current(&project, &results, &library, &post));
    }
    #[test]
    fn equivalent_batch_scopes_share_only_identical_active_programs() {
        let post = PostUi::test_default();
        let mut project = Project::default();
        project.operations.items = vec![operation(true), operation(true), operation(false)];
        let results = CamResults::default();
        let library = ToolLibrary::default();
        let capture =
            |project: &Project, scope| Revision::capture(project, &results, &library, &post, scope);
        let all = capture(&project, Scope::Prefix(None));
        let last = capture(&project, Scope::Prefix(Some(1)));
        assert_ne!(all.scope, last.scope);
        assert!(all.same_batch_program(&last));
        assert!(last.same_batch_program(&all));
        assert!(!all.same_batch_program(&capture(&project, Scope::Prefix(Some(0)))));
        assert!(!all.same_batch_program(&capture(&project, Scope::Prefix(Some(2)))));
        assert!(!all.same_batch_program(&capture(&project, Scope::One(1))));
        project.operations.items[0].visible = false;
        assert!(last.same_batch_program(&capture(&project, Scope::Prefix(None))));
        project.operations.items[2].active = true;
        assert!(!last.same_batch_program(&capture(&project, Scope::Prefix(None))));
    }

    #[test]
    fn batch_prefix_survives_suffix_edit_but_not_earlier_change() {
        let post = PostUi::test_default();
        let mut project = Project::default();
        project.operations.items = vec![operation(true), operation(true), operation(true)];
        let results = CamResults::default();
        let library = ToolLibrary::default();
        let all = Revision::capture(&project, &results, &library, &post, Scope::Prefix(None));
        let first = Revision::capture(&project, &results, &library, &post, Scope::Prefix(Some(0)));
        assert!(all.covers_batch_prefix(&first));
        assert!(!first.covers_batch_prefix(&all));
        project.operations.items[2].name = "changed".into();
        let (prefix, index) = all
            .current_batch_prefix(&project, &results, &library, &post)
            .unwrap();
        assert_eq!(index, 1);
        assert!(prefix.current(&project, &results, &library, &post));
        assert!(prefix.covers_batch_prefix(&first));
        assert!(!prefix.covers_batch_prefix(&all));
        project.operations.items[0].active = false;
        assert!(
            all.current_batch_prefix(&project, &results, &library, &post)
                .is_none()
        );
        project.operations.items[0].active = true;
        project.model_session += 1;
        assert!(
            all.current_batch_prefix(&project, &results, &library, &post)
                .is_none()
        );
    }

    #[test]
    fn cancelled_ready_job_never_returns_value() {
        let post = PostUi::test_default();
        let revision = Revision::capture(
            &Project::default(),
            &CamResults::default(),
            &ToolLibrary::default(),
            &post,
            Scope::Prefix(None),
        );
        let (tx, rx) = mpsc::channel();
        let job = Job::start(revision, &["test"], move |_| {
            tx.send(()).unwrap();
            Ok(42)
        })
        .unwrap();
        rx.recv_timeout(Duration::from_secs(2)).unwrap();
        job.cancel();
        let ctx = egui::Context::default();
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        loop {
            if let Some(result) = job.poll(&ctx) {
                assert!(result.is_err());
                break;
            }
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}
