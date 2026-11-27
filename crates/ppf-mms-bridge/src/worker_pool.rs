use rayon::{ThreadPool, ThreadPoolBuilder};
use std::thread::{self, JoinHandle};

pub(crate) struct WorkerPool {
    // Fields drop in declaration order. Rayon first signals termination,
    // then we wait for the native threads (including their TLS destructors).
    pool: ThreadPool,
    _workers: WorkerThreads,
}

#[derive(Default)]
struct WorkerThreads(Vec<JoinHandle<()>>);

impl Drop for WorkerThreads {
    fn drop(&mut self) {
        for worker in self.0.drain(..) {
            let _ = worker.join();
        }
    }
}

impl WorkerPool {
    pub(crate) fn new() -> Result<Self, String> {
        // On a partial build failure Rayon signals the workers already
        // started. This local owner joins those threads on the error path.
        let mut workers = WorkerThreads::default();
        let pool = ThreadPoolBuilder::new()
            .spawn_handler(|worker| {
                let mut builder =
                    thread::Builder::new().name(format!("ppf-mms-{}", worker.index()));
                if let Some(stack_size) = worker.stack_size() {
                    builder = builder.stack_size(stack_size);
                }
                workers.0.push(builder.spawn(move || worker.run())?);
                Ok(())
            })
            .build()
            .map_err(|e| format!("creating bridge worker pool: {e}"))?;
        Ok(Self {
            pool,
            _workers: workers,
        })
    }

    pub(crate) fn spawn(&self, task: impl FnOnce() + Send + 'static) {
        self.pool.spawn(task);
    }
}
