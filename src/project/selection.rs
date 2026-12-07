#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Selection {
    #[default]
    Model,
    Stock,
    Workspace,
    Obstacle(usize),
    Origin,
    Operations,
    Operation(usize),
}
