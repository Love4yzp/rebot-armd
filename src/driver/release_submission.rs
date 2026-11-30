//! The first disable submission and every E-stop are serialized by the same atomic word.

use crate::driver::ArmDriverError;
use crate::transport::TransportError;

/// A transport-defined zero-write outcome rolls back the authorization only when this was the
/// first submission. Once a frame might have reached the transport, later E-stops leave
/// requested disable in progress.
pub(crate) fn submit<T>(
    estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
    transmit: impl FnOnce() -> T,
    nothing_submitted: impl FnOnce(&T) -> bool,
) -> Result<T, ArmDriverError> {
    if !estop.feedback_still_fresh() {
        return Err(ArmDriverError::TxDeferred { pending: 1 });
    }
    let first = !estop.release_dispatching();
    if first && !estop.authorize_release_dispatch() {
        return Err(ArmDriverError::EstopInhibited);
    }
    let result = transmit();
    if first && nothing_submitted(&result) {
        estop.reset_unsubmitted_release_dispatch();
    }
    Ok(result)
}

pub(crate) fn submit_transport<T>(
    estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
    transmit: impl FnOnce() -> Result<T, TransportError>,
) -> Result<Result<T, TransportError>, ArmDriverError> {
    submit(estop, transmit, |result| {
        result
            .as_ref()
            .is_err_and(|error| error.is_tx_backpressure())
    })
}
