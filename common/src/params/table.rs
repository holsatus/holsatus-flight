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

    /// Obtain a read-only lock on the table, loading persisted values first.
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
    /// Once the [`TableWriteGuard`] is dropped, all waiting tasks will be notified.
    pub fn waking_write(&self) -> impl Future<Output = ParamWriteGuard<'_, T>> {
        self.params.write().map(|guard| ParamWriteGuard {
            guard,
            table: Some(self),
        })
    }

    /// Obtain an exclusive write-capable lock on this table.
    ///
    /// This writer will NOT increment the generation or wake.
    /// Use [`ParamTable::notify`] to wake all subscribed tasks.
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

    /// Ensure that persisted values for this table have been loaded into RAM.
    ///
    /// This is idempotent and safe to call concurrently: the first caller
    /// performs the load, while any others wait for it to complete.
    pub async fn await_loaded(&self) {
        _ = self
            .waiters
            .wait_for(|| self.loaded.load(Ordering::Acquire));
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
