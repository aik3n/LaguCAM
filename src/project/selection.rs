#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Selection {
    #[default]
    Model,
    Stock,
    Workspace,
    Origin,
    Operations,
    Operation(usize),
}
