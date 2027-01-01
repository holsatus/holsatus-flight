use core::{
    ops::{Deref, DerefMut},
    sync::atomic::Ordering,
};

use futures::FutureExt;
use maitake_sync::{RwLock, RwLockReadGuard, RwLockWriteGuard, WaitQueue};
use portable_atomic::{AtomicBool, AtomicUsize};

pub struct ParamTable<T: ?Sized> {
    name: &'static str,
    waiters: WaitQueue,
    generation: AtomicUsize,
    loaded: AtomicBool,
    params: RwLock<T>,
}

pub struct ParamReadGuard<'a, T: ?Sized> {
    guard: RwLockReadGuard<'a, T>,
}

pub struct ParamWriteGuard<'a, T: ?Sized> {
    table: Option<&'a ParamTable<T>>,
    guard: RwLockWriteGuard<'a, T>,
}

impl<T: ?Sized> Deref for ParamReadGuard<'_, T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        &self.guard
    }
}

impl<T: ?Sized> Deref for ParamWriteGuard<'_, T> {
    type Target = T;

    fn deref(&self) -> &Self::Target {
        &self.guard
    }
}

impl<T: ?Sized> DerefMut for ParamWriteGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.guard
    }
}

impl<T: ?Sized> Drop for ParamWriteGuard<'_, T> {
    fn drop(&mut self) {
        if let Some(table) = self.table.take() {
            table.commit_written();
        }
    }
}

pub struct ParamReceiver<'a, T: ?Sized> {
    table: &'a ParamTable<T>,
    seen_generation: usize,
}

impl<T: ?Sized> ParamReceiver<'_, T> {
    pub async fn changed(&mut self) -> ParamReadGuard<'_, T> {
        let this_generation = self
            .table
            .waiters
            .wait_for_value(|| {
                let this_generation = self.table.generation.load(Ordering::Acquire);
                (this_generation != self.seen_generation).then_some(this_generation)
            })
            .await
            .expect("The waitqueue is never closed");

        let guard = self.table.pure_read().await;

        self.seen_generation = this_generation;

        guard
    }
}

impl<T: mav_param::Node> ParamTable<T> {
    pub const fn new(name: &'static str, data: T) -> Self {
        ParamTable {
            name,
            waiters: WaitQueue::new(),
            generation: AtomicUsize::new(0),
            loaded: AtomicBool::new(false),
            params: RwLock::new(data),
        }
    }

    pub const fn default(name: &'static str) -> Self
    where
        T: crate::utils::const_default::ConstDefault,
    {
        Self::new(name, T::DEFAULT)
    }

    pub async fn reset(&self)
    where
        T: crate::utils::const_default::ConstDefault,
    {
        *self.waking_write().await = T::DEFAULT;
    }

    /// Register an async callback which executes whenever the table has been updated.
    ///
    /// There is an internal 10 ms debounce to ensure waiters are not spammed for batched updates.
    pub async fn run_notifier<Fut: Future>(&self, func: impl Fn() -> Fut) -> ! {
        let mut generation = 0;
        loop {
            _ = self
                .waiters
                .wait_for(|| {
                    let table_generation = self.generation.load(Ordering::Acquire);
                    let updated = table_generation != generation;
                    generation = table_generation;
                    updated
                })
                .await;

            embassy_time::Timer::after_millis(10).await;

            // If the generation is stable, assume the parameter changes are finished.
            if self.generation.load(Ordering::Acquire) == generation {
                func().await;
            }
        }
    }
}

impl<T: ?Sized> ParamTable<T> {
    /// Get the name of this parameter table.
    pub const fn name(&self) -> &'static str {
        self.name
    }

    /// Obtain a read-only lock on the table, waiting for values to be loaded.
    ///
    /// This only needs to be called for the first reading of the table. Once it
    /// has loaded, subsequent reads return immediately from RAM.
    pub fn read(&self) -> impl Future<Output = ParamReadGuard<'_, T>> {
        self.await_loaded().then(|_| self.pure_read())
    }

    /// Obtain a read-only lock on the table.
    pub fn pure_read(&self) -> impl Future<Output = ParamReadGuard<'_, T>> {
        self.params.read().map(|guard| ParamReadGuard { guard })
    }

    /// Obtain an exclusive write-capable lock on this table.
    ///
    /// Once the [`ParamWriteGuard`] is dropped, all waiting tasks will be notified.
    pub fn waking_write(&self) -> impl Future<Output = ParamWriteGuard<'_, T>> {
        self.params.write().map(|guard| ParamWriteGuard {
            guard,
            table: Some(self),
        })
    }

    /// Obtain an exclusive write-capable lock on this table.
    ///
    /// This writer will NOT increment the generation or wake.
    /// Use [`ParamTable::commit_written`] to wake all subscribed tasks.
    pub fn silent_write(&self) -> impl Future<Output = ParamWriteGuard<'_, T>> {
        self.params
            .write()
            .map(|guard| ParamWriteGuard { guard, table: None })
    }

    /// Obtain a scoped writer lock on this table.
    pub fn scoped_write(&self, func: impl FnOnce(&mut T)) -> impl Future<Output = ()> {
        self.waking_write().map(|mut table| func(&mut *table))
    }

    /// Notify anyone waiting, that one or more values in this table has been updated.
    pub fn commit_written(&self) {
        self.generation.fetch_add(1, Ordering::Release);
        self.waiters.wake_all();
    }

    /// Mark this table as loaded, unblocking waiting readers.
    ///
    /// Called by the parameter storage task after persisted values have been
    /// applied, or when loading failed / nothing was stored. Readers then
    /// proceed with whatever is currently in RAM — the compiled-in defaults if
    /// loading failed.
    pub(crate) fn mark_loaded(&self) {
        self.loaded.store(true, Ordering::Release);
        self.waiters.wake_all();
    }

    /// Wait for the parameter storage task to finish loading persisted values
    /// for this table into RAM.
    pub async fn await_loaded(&self) {
        _ = self
            .waiters
            .wait_for(|| self.loaded.load(Ordering::Acquire))
            .await;
    }
}

impl ParamTable<dyn mav_param::Node> {
    /// Get the number of values currently present in this table.
    ///
    /// This does not reflect the maximum number of possible values, but only the current set.
    /// This should only be considered a hint, since the table may be modified after calling this function.
    pub async fn size_hint(&self) -> usize {
        let lock = self.pure_read().await;
        mav_param::param_iter(&*lock)
            .filter(|entry| entry.is_ok())
            .count()
    }
}

#[cfg(test)]
mod tests {
    use core::sync::atomic::{AtomicI32, Ordering};

    use futures::{FutureExt, task::SpawnExt};

    use super::ParamTable;

    #[derive(mav_param::Tree)]
    struct TestData {
        value: i32,
    }

    crate::const_default!(TestData => { value: 0 });

    // Each test uses a uniquely named table. These are deliberately constructed
    // directly with `ParamTable::new` rather than via `param_table!`, which would
    // register into the global linkme slice and pollute other tests.

    #[test]
    fn read_pends_until_marked_loaded() {
        let table = ParamTable::<TestData>::default("wp1_test_pend");

        // No storage task has marked this table loaded yet, so `read()` must stay
        // pending.
        assert!(table.read().now_or_never().is_none());

        table.mark_loaded();

        // Once marked, it resolves immediately from RAM.
        assert!(table.read().now_or_never().is_some());
    }

    #[test]
    fn read_after_mark_loaded_returns_current_values() {
        let table = ParamTable::<TestData>::default("wp1_test_current");

        table.mark_loaded();

        let guard = table
            .read()
            .now_or_never()
            .expect("read should resolve after mark_loaded");
        assert_eq!(guard.value, 0);
    }

    #[test]
    fn blocked_reader_observes_load_sequence() {
        static TABLE: ParamTable<TestData> = ParamTable::default("wp1_test_seq");
        static READ_VALUE: AtomicI32 = AtomicI32::new(-1);

        let mut pool = futures_executor::LocalPool::new();

        // Reader: blocks in `read()` until the storage task marks the table
        // loaded, then observes whatever value was written.
        pool.spawner()
            .spawn(async {
                let guard = TABLE.read().await;
                READ_VALUE.store(guard.value, Ordering::SeqCst);
            })
            .unwrap();

        // Storage task: the exact `handle_load_all` sequence — silent write,
        // then `commit_written`, then `mark_loaded`.
        pool.spawner()
            .spawn(async {
                {
                    let mut writer = TABLE.silent_write().await;
                    writer.value = 42;
                }
                TABLE.commit_written();
                TABLE.mark_loaded();
            })
            .unwrap();

        pool.run();

        assert_eq!(READ_VALUE.load(Ordering::SeqCst), 42);
    }

    #[test]
    fn generation_wait_still_fires_after_mark_loaded() {
        let table = ParamTable::<TestData>::default("wp1_test_generation");

        table.mark_loaded();

        // Snapshot the generation and subscribe before any further commit.
        let generation = table.generation.load(Ordering::Acquire);
        let mut wait = core::pin::pin!(
            table
                .waiters
                .wait_for(|| { table.generation.load(Ordering::Acquire) != generation })
        );

        assert!(wait.as_mut().now_or_never().is_none());

        // A later commit (as a fresh parameter write would perform) must still
        // wake the waiter even though the table is already loaded.
        table.commit_written();

        assert!(wait.as_mut().now_or_never().is_some());
    }
}
