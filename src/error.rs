#[derive(Debug, thiserror::Error)]
pub enum ComplibError {
    #[error("Bad Input")]
    BadInput,
}

pub type Result<T> = std::result::Result<T, ComplibError>;
