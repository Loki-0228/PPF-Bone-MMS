use crate::worker_pool::WorkerPool;
use crate::{PPF_MMS_STATUS_INVALID_ARGUMENT, PPF_MMS_STATUS_PANIC, PPF_MMS_STATUS_STEP_ERROR};
use ppf_cts_solver::bridge::{BridgeScene, BridgeSession};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::mpsc::{channel, Sender};
use std::sync::{Arc, Condvar, Mutex};

pub(super) struct NativeError(i32, String);

impl NativeError {
    pub(super) fn invalid(message: String) -> Self {
        Self(PPF_MMS_STATUS_INVALID_ARGUMENT, message)
    }

    pub(super) fn solver(message: String) -> Self {
        Self(PPF_MMS_STATUS_STEP_ERROR, message)
    }

    fn stopped() -> Self {
        Self(
            PPF_MMS_STATUS_PANIC,
            "native solver worker stopped unexpectedly".into(),
        )
    }

    pub(super) fn report(self, api: &str) -> i32 {
        crate::set_error(format!("{api}: {}", self.1));
        self.0
    }
}

pub(super) struct NativeBody {
    pub start: usize,
    pub count: usize,
}

pub(super) struct SolverState {
    pub session: BridgeSession,
    pub bodies: Vec<NativeBody>,
}

type Job = Box<dyn FnOnce(&mut SolverState) + Send>;

// A blocking channel receive caches a Rust parking context on the calling
// thread. The host owns that thread and can keep it alive across DLL unload.
// A condition variable keeps all reply state in the lifetime of this call.
struct Completion<T> {
    result: Mutex<Option<Result<T, NativeError>>>,
    ready: Condvar,
}

struct Reply<T>(Option<Arc<Completion<T>>>);

impl<T> Reply<T> {
    fn finish(&mut self, result: Result<T, NativeError>) {
        if let Some(state) = self.0.take() {
            *state.result.lock().unwrap() = Some(result);
            state.ready.notify_one();
        }
    }
}

impl<T> Drop for Reply<T> {
    fn drop(&mut self) {
        if self.0.is_some() {
            self.finish(Err(NativeError::stopped()));
        }
    }
}

fn wait_for_worker<T>(dispatch: impl FnOnce(Reply<T>)) -> Result<T, NativeError> {
    let state = Arc::new(Completion {
        result: Mutex::new(None),
        ready: Condvar::new(),
    });
    dispatch(Reply(Some(Arc::clone(&state))));
    let pending = state.result.lock().unwrap();
    let mut result = state
        .ready
        .wait_while(pending, |value| value.is_none())
        .unwrap();
    result.take().unwrap()
}

pub(super) struct NativeBridge {
    pub body_count: usize,
    // Field drop order disconnects the loop before the pool joins its workers.
    jobs: Sender<Job>,
    _workers: WorkerPool,
}

impl NativeBridge {
    pub(super) fn new(spec: BridgeScene, bodies: Vec<NativeBody>) -> Result<Self, NativeError> {
        let body_count = bodies.len();
        let workers = WorkerPool::new().map_err(NativeError::solver)?;
        let (jobs, requests) = channel::<Job>();
        wait_for_worker(|mut ready| {
            workers.spawn(move || {
                // BridgeSession owns native pointers. Construct, use and drop it on one
                // worker so all nested Rayon operations also inherit this world's pool.
                // Unwinding drops the active reply sender and closes the request loop.
                let _ = catch_unwind(AssertUnwindSafe(move || {
                    let session = match BridgeSession::create(&spec) {
                        Ok(session) => session,
                        Err(error) => {
                            ready.finish(Err(NativeError::solver(error)));
                            return;
                        }
                    };
                    drop(spec);
                    let mut state = SolverState { session, bodies };
                    ready.finish(Ok(()));
                    for job in requests {
                        job(&mut state);
                    }
                }));
            })
        })?;
        Ok(Self {
            body_count,
            jobs,
            _workers: workers,
        })
    }

    pub(super) fn call<R: Send + 'static>(
        &self,
        operation: impl FnOnce(&mut SolverState) -> Result<R, NativeError> + Send + 'static,
    ) -> Result<R, NativeError> {
        wait_for_worker(|mut reply| {
            // If the worker has already unwound, dropping the unsent job
            // completes the waiting call with a stopped-worker error.
            let _ = self
                .jobs
                .send(Box::new(move |state| reply.finish(operation(state))));
        })
    }
}
