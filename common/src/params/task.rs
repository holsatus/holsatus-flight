use core::ops::Range;

use embedded_storage_async::nor_flash::NorFlash;
use mav_param::Ident;
use sequential_storage::cache::NoCache;

use crate::{
    errors::adapter::sequential_storage::SequentialError, params::registry::ParamRegistry,
    sync::procedure::Procedure,
};

use super::{
    ParamError,
    storage::{ParamStorage, WrappedValue},
};

#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Request {
    SaveAll,
    SaveParam(Ident),
    SaveTable(&'static str),
    LoadTable(&'static str),
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Response {
    Success,
    Failure,
}

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    #[error("Parameter error: {0}")]
    Param(#[from] ParamError),
    #[error("Storage error: {0}")]
    Seq(#[from] SequentialError),
}

static PROCEDURE: Procedure<Request, Response, 1> = Procedure::new();

pub async fn request(req: Request) -> Option<Response> {
    PROCEDURE.request(req).await
}

struct StorageTask<F: NorFlash> {
    storage: ParamStorage<F, NoCache, 32>,
}

pub async fn entry<F: NorFlash>(flash: F, range: Range<u32>) -> ! {
    StorageTask::new(flash, range).run().await
}

impl<F: NorFlash> StorageTask<F> {
    pub fn new(flash: F, range: Range<u32>) -> Self {
        Self {
            storage: ParamStorage::new(flash, NoCache::new(), range),
        }
    }

    pub async fn run(&mut self) -> ! {
        info!("[param_storage]: Starting parameter preload");

        // Ensure all parameter tables are loaded early at startup
        if let Err(error) = self.handle_load_all().await {
            error!("[param_storage]: Setup error: {:?}", error);
        }

        // Notify all awaiting tasks only after loading everything
        for table in ParamRegistry::iter() {
            table.mark_loaded();
        }

        info!("[param_storage]: Preload finished, looping");

        loop {
            if let Err(error) = self.run_inner().await {
                error!("[param_storage]: Loop error: {:?}", error);
            }
        }
    }

    pub async fn run_inner(&mut self) -> Result<(), Error> {
        let (request, handle) = PROCEDURE.receive_request().await;
        let result = match request {
            Request::SaveAll => self.handle_save_all().await,
            Request::SaveParam(ident) => self.handle_save_param(ident).await,
            Request::SaveTable(table) => self.handle_save_table(table).await,
            Request::LoadTable(table) => self.handle_load_table(table).await,
        };

        // Ensure the requestee is made aware of any failure
        handle.respond(match result {
            Ok(_) => Response::Success,
            Err(_) => Response::Failure,
        });

        result
    }

    /// Save all parameters in all tables to persistent storage
    pub async fn handle_save_all(&mut self) -> Result<(), Error> {
        for table in ParamRegistry::iter() {
            self.handle_save_table(table.name()).await?;
        }

        Ok(())
    }

    /// Save a single parameter to persistent storage
    pub async fn handle_save_param(&mut self, ident: Ident) -> Result<(), Error> {
        let value = ParamRegistry::get_param(ident.as_raw()).await?;
        self.storage.save(ident, value).await?;
        Ok(())
    }

    /// Save an entire table of parameters to persistent storage.
    pub async fn handle_save_table(&mut self, name: &str) -> Result<(), Error> {
        let table = ParamRegistry::get_table(name).ok_or(ParamError::NoMachingTable)?;
        let params = table.pure_read().await;

        for result in mav_param::param_iter_named(&*params, name) {
            let param = result.map_err(|_| ParamError::InvalidIdentifier)?;
            self.storage.save(param.ident.clone(), param.value).await?;
        }

        Ok(())
    }

    /// Load all parameters from persistent storage for a given table
    pub async fn handle_load_table(&mut self, name: &str) -> Result<(), Error> {
        let table = ParamRegistry::get_table(name).ok_or(ParamError::NoMachingTable)?;
        let mut params = table.waking_write().await;

        let mut load_iter = self.storage.load_iter().await?;
        while let Some((key, WrappedValue(value))) = load_iter
            .next(&mut [0u8; 32])
            .await
            .map_err(SequentialError::from)?
        {
            // Note: Even though these should be handled as errors, they
            // should not prevent us from loading valid parameters for this
            // table. There could just be garbage in the flash, but perhaps
            // that should be more loud than just an error message?

            let Ok(ident) = Ident::try_from(&key) else {
                error!("[param_storage] Invalid identifier, {:?}", key);
                continue;
            };

            let Some((table_ident, param_ident)) = ident.as_str().split_once('.') else {
                error!("[param_storage] No table fragment: {:?}", ident.as_str());
                continue;
            };

            if table_ident != table.name() {
                continue;
            }

            mav_param::set_value(&mut *params, param_ident, value);
        }

        Ok(())
    }

    /// Load all parameters from persistent storage for a given table
    pub async fn handle_load_all(&mut self) -> Result<(), Error> {
        let mut load_iter = self.storage.load_iter().await?;
        while let Some((key, WrappedValue(value))) = load_iter
            .next(&mut [0u8; 32])
            .await
            .map_err(SequentialError::from)?
        {
            let Ok(ident) = Ident::try_from(&key) else {
                error!("[param_storage] Invalid identifier, {:?}", key);
                continue;
            };

            let Some((table_ident, param_ident)) = ident.as_str().split_once('.') else {
                error!("[param_storage] No table fragment: {:?}", ident.as_str());
                continue;
            };

            let Some(table) = ParamRegistry::get_table(table_ident) else {
                error!("[param_storage] Unknown table fragment: {:?}", table_ident);
                continue;
            };

            let mut params = table.silent_write().await;

            mav_param::set_value(&mut *params, param_ident, value);
        }

        // We are not tracking which individual tables were updated, so notify all
        for table in ParamRegistry::iter() {
            table.commit_written();
        }

        Ok(())
    }
}
