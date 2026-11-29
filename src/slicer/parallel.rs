//! Reusable worker pools for full slices and background editor previews.
use std::{cell::Cell, sync::OnceLock};

thread_local! {
    static PREVIEW: Cell<bool> = const { Cell::new(false) };
}

pub(super) fn with_preview_pool<T>(work: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            PREVIEW.set(self.0);
        }
    }
    let _restore = Restore(PREVIEW.replace(true));
    work()
}

pub(super) fn install<T: Send>(work: impl FnOnce() -> T + Send) -> crate::Result<T> {
    static POOL: OnceLock<Result<rayon::ThreadPool, String>> = OnceLock::new();
    static PREVIEW_POOL: OnceLock<Result<rayon::ThreadPool, String>> = OnceLock::new();
    let preview = PREVIEW.get();
    // Preview workers are created by the lower-priority editor thread and
    // inherit its priority. Full Slice keeps its own pool and worker budget.
    let pool = if preview { &PREVIEW_POOL } else { &POOL };
    let pool = pool.get_or_init(|| {
        let available = std::thread::available_parallelism().map_or(1, usize::from);
        let reserved = available.saturating_sub(1).max(1);
        let maximum = if preview { reserved.min(3) } else { available.min(32) };
        let threads = std::env::var("ANYCUBIC_SLICER_THREADS")
            .ok()
            .and_then(|value| value.parse::<usize>().ok())
            .filter(|count| *count > 0)
            .unwrap_or(reserved.min(8))
            .clamp(1, maximum);
        let role = if preview { "live" } else { "slicer" };
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .thread_name(move |index| format!("anycubic-{role}-{index}"))
            .build()
            .map_err(|error| format!("cannot create slicer worker pool: {error}"))
    });
    match pool {
        Ok(pool) => Ok(pool.install(work)),
        Err(message) => Err(std::io::Error::other(message.clone()).into()),
    }
}
