use crate::driver::ArmDriverError;

#[inline]
pub(crate) fn check_stop<S: PartialEq>(
    blocked: impl FnOnce() -> bool,
    expected: Option<S>,
    current: impl FnOnce() -> S,
) -> Result<(), ArmDriverError> {
    if blocked() || expected.is_some_and(|stamp| current() != stamp) {
        return Err(ArmDriverError::EstopInhibited);
    }
    Ok(())
}
