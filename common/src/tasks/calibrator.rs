use embassy_futures::select::{Either, select};

use crate::{
    calibration::{
        Calibrate, Feedback,
        acc_routine::calibrate_acc,
        gyr_routine::calibrate_gyr_bias,
        mag_routine::{MagCalState, calibrate_mag},
    },
    signals::{self as s, register_error},
};

#[derive(Debug, PartialEq, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Sensor {
    Acc,
    Gyr,
    Mag(MagCalState),
}

#[derive(Debug, PartialEq, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CalibratorState {
    Idle,
    Calibrating(Sensor),
}

#[embassy_executor::task]
pub async fn main() -> ! {
    const ID: &str = "calibrator";
    let mut rcv_calibrate = s::CMD_CALIBRATE.receiver();
    let snd_calibrator_state = s::CALIBRATOR_STATE.sender();

    loop {
        snd_calibrator_state.send(CalibratorState::Idle);
        match rcv_calibrate.changed().await {
            // Calibrate accelerometer
            Calibrate::Acc(acc_calib, _) => {
                let idx = 0;
                snd_calibrator_state.send(CalibratorState::Calibrating(Sensor::Acc));
                match calibrate_acc(acc_calib, idx).await {
                    Ok(calibration) => {
                        use crate::tasks::imu_reader::{CHANNELS, Message, params::TABLES};

                        // TODO: This is hacky. Subsystems should not modify parameter tables directly
                        if let Some(table) = TABLES.get(idx as usize) {
                            info!("[{}] Setting acc calib: {:?}", ID, calibration);
                            table.waking_write().await.acc_cal = calibration;

                            use crate::params::{Request, request};
                            request(Request::SaveTable(table.name())).await;

                            if let Some(channel) = CHANNELS.get(idx as usize) {
                                channel.send(Message::ReloadParams).await;
                            }
                        }
                    }
                    Err(error) => {
                        register_error(error);
                        warn!("{}: ACC calibration failed: {:?}", ID, error);
                    }
                }
            }
            // Calibrate gyroscope
            Calibrate::Gyr(gyr_calib, _) => {
                let idx = 0;
                snd_calibrator_state.send(CalibratorState::Calibrating(Sensor::Gyr));
                match calibrate_gyr_bias(gyr_calib, idx).await {
                    Ok(calibration_bias) => {
                        use crate::tasks::imu_reader::{CHANNELS, Message, params::TABLES};

                        if let Some(table) = TABLES.get(idx as usize) {
                            // TODO: This is hacky. Subsystems should not modify parameter tables directly
                            info!("[{}] Setting acc calib: {:?}", ID, calibration_bias);
                            table.waking_write().await.gyr_cal.bias = calibration_bias.into();

                            use crate::params::{Request, request};
                            request(Request::SaveTable(table.name())).await;

                            if let Some(channel) = CHANNELS.get(idx as usize) {
                                channel.send(Message::ReloadParams).await;
                            }
                        }
                    }
                    Err(error) => {
                        register_error(error);
                        warn!("{}: GYR calibration failed: {:?}", ID, error);
                    }
                }
            }
            // Calibrate magnetometer
            Calibrate::Mag(mag_calib, _) => {
                let idx = 0;
                warn!("Unimplemented!");
                let feedback = Feedback::new();
                match select(calibrate_mag(mag_calib, idx, feedback.handle()), async {
                    while let Some(state) = feedback.receive().await {
                        snd_calibrator_state.send(CalibratorState::Calibrating(Sensor::Mag(state)));
                    }
                })
                .await
                {
                    Either::First(Ok(_calibration)) => {
                        warn!("Unimplemented!")
                    }
                    Either::First(Err(error)) => {
                        register_error(error);
                        warn!("{}: GYR calibration failed: {:?}", ID, error);
                    }
                    Either::Second(_) => {
                        error!("Calibration feedback signal was dropped")
                    }
                }
            }
        }
    }
}
