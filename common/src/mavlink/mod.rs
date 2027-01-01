use core::num::{NonZeroU16, Wrapping};

use embassy_executor::SendSpawner;
use maitake_sync::WaitMap;

use crate::errors::Debounce;
use crate::mavlink::handler::Handler;
use crate::sync::channel::Channel;
use crate::{errors::adapter::embedded_io::EmbeddedIoError, mavlink::messages::Generator};
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::{Read, Write};
use heapless::Vec;
use mavio::{
    Frame,
    prelude::{V2, Versioned},
    protocol::FrameParser,
};

use params::{Identity, Parameters};

use crate::serial::{IoStream, StreamId};

mod handler;
pub mod mav_mode;
pub mod mav_state;
mod messages;
mod microservice;
pub mod params;

/// Maximum number of ports/IO this MAVLink instance may use
const MAX_NUM_INTERFACES: usize = 2;

/// Maximum number of peers each port may remember.
const MAX_NUM_PEERS: usize = 4;

/// Maximum number of data streamers that can be active
const MAX_NUM_STREAMS: usize = 8;

macro_rules! enforce_mav_target {
    ($self:ident, $msg:ident) => {
        let target_id = Identity {
            sys: $msg.target_system,
            com: $msg.target_component,
        };

        if $self.param.id != target_id {
            return Ok(());
        }
    };
}

// The tasks state and saved parameters
struct MavlinkServer {
    param: Parameters,
    interface: Interface,
    next_peer_timeout: Option<(Identity, Instant)>,
}

#[derive(Debug)]
struct Interface {
    stream: IoStream,
    stream_id: StreamId,
    parser: FrameParser<V2>,
    sequence: Wrapping<u8>,
    peers: Vec<Peer, MAX_NUM_PEERS>,
}

impl Interface {
    fn new(stream: IoStream) -> Self {
        Self {
            stream_id: stream.name().id(),
            stream,
            parser: FrameParser::new(),
            sequence: Wrapping(0),
            peers: Vec::new(),
        }
    }

    #[inline(never)]
    pub async fn send_frame(
        &mut self,
        message: &dyn mavio::Message,
        param: &Parameters,
    ) -> Result<(), Error> {
        let frame = mavio::Frame::builder()
            .system_id(param.id.sys)
            .component_id(param.id.com)
            .sequence(self.sequence.0)
            .version(V2::v())
            .message(message)?
            .build();

        let mut buffer = [0u8; 280];
        let bytes = frame.serialize(&mut buffer)?;
        let slice = &buffer[..bytes];

        self.stream
            .write_all(slice)
            .await
            .map_err(|error| Error::Io {
                err: error,
                stream_id: self.stream_id,
            })?;

        self.sequence += 1;

        Ok(())
    }

    /// Find the next peer to timeout.
    ///
    /// This is used to determine when the server should check for
    /// inactive peers and remove them.
    fn find_next_peer_timeout(&mut self) -> Option<(Identity, Instant)> {
        let mut soonest_timeout = (Identity::default(), Instant::MAX);
        if let Some(peer) = self.peers.iter().min_by_key(|p| p.last_seen) {
            if peer.last_seen < soonest_timeout.1 {
                soonest_timeout = (peer.identity, peer.last_seen);
            }
        }

        (soonest_timeout.1 != Instant::MAX).then_some(soonest_timeout)
    }

    pub async fn recv_frame(&mut self) -> Result<Frame<V2>, EmbeddedIoError> {
        loop {
            let buf = self.parser.buffer_to_fill();
            let bytes = self.stream.read(buf).await?;

            if bytes == 0 {
                return Err(EmbeddedIoError::UnexpectedEof);
            }

            if let Some(frame) = self.parser.commit_bytes(bytes) {
                return Ok(frame);
            }
        }
    }
}

/// Propagate message stream configuration to runner tasks
static STREAM_MAP: WaitMap<u8, Option<params::Stream>> = WaitMap::new();

#[embassy_executor::task(pool_size = MAX_NUM_STREAMS)]
async fn stream_runner(id: u8) {
    let mut opt_stream = None;
    loop {
        match select(STREAM_MAP.wait(id), async {
            match opt_stream {
                // Send the generator for broadcast and wait the duration.
                // Waiting the duration is not as precise timing-wise
                // as using a ticker, but it does degrade more gracefully
                // during high throughput.
                Some((generator, duration)) => loop {
                    CHANNEL.send(Message::Broadcast { generator }).await;
                    Timer::after(duration).await;
                },
                // We are not configured to do anything, pend forever
                None => core::future::pending::<()>().await,
            }
        })
        .await
        {
            Either::First(Ok(new_stream)) => {
                // Map the message into something more useful
                opt_stream = new_stream.and_then(|stream| {
                    Some((
                        Generator::from_id(stream.message_id)?,
                        Duration::from_millis(stream.interval_ms as u64),
                    ))
                });
            }
            _ => (),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Peer {
    /// The Mavlink ID of the peer
    identity: Identity,
    /// The last time a message was seen from this peer
    last_seen: Instant,
    /// Number of messages received from this peer
    num_received: usize,
}

// Errors this task may produce
#[derive(thiserror::Error, Debug, Clone)]
pub enum Error {
    #[error("Received unsupported message ID: {id}")]
    UnsupportedMsg { id: u32 },
    #[error("Maximum number of peers ({max}) reached for {stream_id:?}")]
    MaxNumberPeers { max: u8, stream_id: StreamId },
    #[error("Maximum number of ports reached, max of {MAX_NUM_INTERFACES}")]
    MaxNumberPorts,
    #[error("Error on interface {err:?}: {stream_id:?}")]
    Io {
        err: EmbeddedIoError,
        stream_id: StreamId,
    },
    #[error("Reached EOF on interface {port_id:?}")]
    InterfaceEof { port_id: StreamId },
    #[error("Mavio spec error: {0:?}")]
    SpecError(mavio::error::SpecError),
    #[error("Mavio frame error: {0:?}")]
    FrameError(mavio::error::FrameError),
}

impl From<mavio::error::FrameError> for Error {
    fn from(error: mavio::error::FrameError) -> Self {
        Error::FrameError(error)
    }
}

impl From<mavio::error::SpecError> for Error {
    fn from(error: mavio::error::SpecError) -> Self {
        Error::SpecError(error)
    }
}

impl From<mavio::error::Error> for Error {
    fn from(error: mavio::error::Error) -> Self {
        match error {
            mavio::Error::Io(_) => unreachable!("We do not use mavio Io"),
            mavio::Error::Frame(frame_error) => Error::FrameError(frame_error),
            mavio::Error::Spec(spec_error) => Error::SpecError(spec_error),
        }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Target {
    /// Send the message on all ports
    Broadcast,
    /// Send the message on all ports
    /// that are connected to the given peers
    /// (identified by their MavlinkId)
    Peers(Vec<Identity, MAX_NUM_PEERS>),
    /// Send the message on the given ports
    Ports(Vec<StreamId, MAX_NUM_INTERFACES>),
}

impl From<Identity> for Target {
    fn from(value: Identity) -> Self {
        Target::Peers(Vec::from_slice(&[value]).unwrap())
    }
}

impl From<StreamId> for Target {
    fn from(value: StreamId) -> Self {
        Target::Ports(Vec::from_slice(&[value]).unwrap())
    }
}

// Messages other tasks can send this task
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Message {
    Broadcast {
        generator: messages::Generator,
    },
    StreamGenerator {
        generator: messages::Generator,
        period_ms: GeneratorPeriod,
    },
    Foo,
}

#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum GeneratorPeriod {
    Disable,
    Default,
    Millis(NonZeroU16),
}

static CHANNEL: Channel<Message, 5> = Channel::new();

pub async fn send(message: Message) {
    CHANNEL.send(message).await
}

#[embassy_executor::task]
pub async fn main(stream_id: &'static str) -> ! {
    MavlinkServer::new(stream_id).await.run().await
}

impl MavlinkServer {
    async fn new(stream_id: &'static str) -> Self {
        let spawner = SendSpawner::for_current_executor().await;

        // Spawn all streamer runners and yield once so they are guaranteed
        // to be ready ready once the parameters are loaded.
        for id in 0..MAX_NUM_STREAMS as u8 {
            spawner.spawn(stream_runner(id as u8).unwrap());
            embassy_futures::yield_now().await;
        }

        // The hearbeat microservice makes basic info available to others
        spawner.spawn(microservice::heartbeat::service_heartbeat().unwrap());

        // Request and wait for the parameter table to be loaded
        let param = params::TABLE.read().await.clone();

        // Propagate all stream configurations to the streamer tasks
        for (id, stream) in param.stream.iter().enumerate() {
            STREAM_MAP.wake(&(id as u8), *stream);
        }

        // Claim a serial port to be used
        let io_stream = crate::serial::claim(stream_id).unwrap();

        Self {
            param,
            interface: Interface::new(io_stream),
            next_peer_timeout: None,
        }
    }

    async fn run(&mut self) -> ! {
        let mut debounce = Debounce::new(Duration::from_secs(1));
        info!("[mavlink] Task started");
        loop {
            if let Err(_error) = self.run_inner().await {
                if let Some(_) = debounce.evaluate(0u8) {
                    error!("[mavlink] Error logged");
                    // broadcast_error(error);
                }
            }
        }
    }

    async fn run_inner(&mut self) -> Result<(), Error> {
        // Returns a [`Timer`] future that expires at the soonest peer timeout.
        // If there is no such peer timeout, this future will be pending forever.
        let next_peer_timeout = async {
            match self.next_peer_timeout {
                Some((_, timeout)) => Timer::at(timeout).await,
                None => core::future::pending().await,
            }
        };

        match select3(
            CHANNEL.receive(),
            next_peer_timeout,
            self.interface.recv_frame(),
        )
        .await
        {
            // TODO We "block" receiving until a message is done sending. This can add major delays.
            Either3::First(message) => self.handle_message(message).await?,
            Either3::Second(()) => {
                warn!("[mavlink] A peer timed out, refreshing peer list");
                self.on_peer_timeout();
            }
            Either3::Third(Ok(frame)) => {
                self.handle_mav_frame(frame).await?;
            }
            Either3::Third(Err(error)) => {
                error!(
                    "[mavlink] Encountered an error reading from port: {:?}",
                    self.interface.stream.name()
                );
                return Err(Error::Io {
                    err: error.into(),
                    stream_id: self.interface.stream_id,
                });
            }
        }

        Ok(())
    }

    async fn handle_message(&mut self, message: Message) -> Result<(), Error> {
        match message {
            Message::Foo => todo!(),
            Message::Broadcast { generator } => {
                let message = generator.generate()?;
                self.interface.send_frame(&message, &self.param).await?
            }
            Message::StreamGenerator { .. } => {
                /* There are several cases that need to be handled here.
                - If there is already a task streaming the message_id, update it
                - If there is an inactive streamer task, run it
                - If the requested period is Default, re-fetch the parameters
                for (id, stream) in self.param.stream.iter().enumerate() {
                    if stream.is_some_and(|stream|stream.message_id == generator as u32) {
                        STREAM_MAP.wake(&id, val)
                    }
                }
                */
                warn!("[mavlink] TODO: Implement StreamGenerator")
            }
        }
        Ok(())
    }
    async fn handle_mav_frame(&mut self, frame: Frame<V2>) -> Result<(), Error> {
        // Register the frame with the link ID, updating the peer list
        self.register_frame(&frame)?;

        use mavio::default_dialect::messages as m;
        match frame.message_id() {
            m::Heartbeat::ID => {
                let _msg = frame.decode_message::<m::Heartbeat>()?;
                let id = Identity::from(&frame);
                trace!("[mavlink] Got heartbeat from {:?}", id);
            }

            m::Ping::ID => {
                let mut msg = frame.decode_message::<m::Ping>()?;

                // If the target is non-zero, this is not a ping request
                if msg.target_system != 0 || msg.target_component != 0 {
                    return Ok(());
                }

                msg.target_system = frame.header().system_id();
                msg.target_component = frame.header().component_id();

                self.interface.send_frame(&msg, &self.param).await?
            }

            // TODO: SetGpsGlobalOrigin::ID => (right click menu in QGroundControl)

            // Parameter-protocol related messages
            m::ParamRequestRead::ID => m::ParamRequestRead::handle(self, frame).await?,
            m::ParamRequestList::ID => m::ParamRequestList::handle(self, frame).await?,
            m::ParamSet::ID => m::ParamSet::handle(self, frame).await?,

            m::CommandInt::ID => {
                let msg = frame.decode_message::<m::CommandInt>()?;
                enforce_mav_target!(self, msg);
                m::CommandInt::handle(self, frame).await?;
            }
            m::CommandLong::ID => {
                let msg = frame.decode_message::<m::CommandLong>()?;
                enforce_mav_target!(self, msg);
                m::CommandLong::handle(self, frame).await?;
            }

            m::SetAttitudeTarget::ID => {
                let msg = frame.decode_message::<m::SetAttitudeTarget>()?;
                enforce_mav_target!(self, msg);
                m::SetAttitudeTarget::handle(self, frame).await?;
            }

            m::ViconPositionEstimate::ID => {
                let msg = frame.decode_message::<m::ViconPositionEstimate>()?;

                // The covariance matrices are bogus since they do not
                // seem to exist for the Vicon tracker my Uni uses..
                // Also, DO NOT use UnitQUaternion::from_euler_angles(..)
                // with the attitude provided here, since it uses a different
                // rotation order.
                let vicon_data = crate::types::measurements::ViconData {
                    timestamp_us: msg.usec,
                    position: [msg.x, msg.y, msg.z],
                    pos_var: [[0.001, 0.0, 0.0], [0.0, 0.001, 0.0], [0.0, 0.0, 0.001]],
                    attitude: [msg.roll, msg.pitch, msg.yaw],
                    att_var: [[0.01, 0.0, 0.0], [0.0, 0.01, 0.0], [0.0, 0.0, 0.01]],
                };

                crate::signals::VICON_POSITION_ESTIMATE.send(vicon_data);
            }

            m::RcChannelsOverride::ID => {
                let msg = frame.decode_message::<m::RcChannelsOverride>()?;

                let channels = [
                    msg.chan1_raw,
                    msg.chan2_raw,
                    msg.chan3_raw,
                    msg.chan4_raw,
                    msg.chan5_raw,
                    msg.chan6_raw,
                    msg.chan7_raw,
                    msg.chan8_raw,
                    msg.chan9_raw,
                    msg.chan10_raw,
                    msg.chan11_raw,
                    msg.chan12_raw,
                    msg.chan13_raw,
                    msg.chan14_raw,
                    msg.chan15_raw,
                    msg.chan16_raw,
                ];

                crate::signals::RC_CHANNELS_RAW.send(Some(channels));
            }

            m::RadioStatus::ID => {
                let _msg = frame.decode_message::<m::RadioStatus>()?;
            }

            id => {
                warn!("[mavlink] Cannot handle unsupported message id: {}", id);
                return Err(Error::UnsupportedMsg { id });
            }
        }

        Ok(())
    }

    pub async fn send_frame(&mut self, message: &dyn mavio::Message) -> Result<(), Error> {
        self.interface.send_frame(message, &self.param).await
    }

    fn register_frame(&mut self, frame: &Frame<V2>) -> Result<(), Error> {
        let frame_seen = Instant::now();
        let frame_identity = Identity::from(frame);

        // TODO: Maybe spacial behavior for heartbeats?
        // let is_heartbeat = frame.message_id() == Heartbeat::ID;

        match self
            .interface
            .peers
            .iter_mut()
            .find(|peer| peer.identity == frame_identity)
        {
            Some(existing_peer) => {
                existing_peer.last_seen = frame_seen;
                existing_peer.num_received += 1;
            }
            None => {
                self.interface
                    .peers
                    .push(Peer {
                        identity: frame_identity,
                        last_seen: frame_seen,
                        num_received: 0,
                    })
                    .map_err(|_| {
                        error!(
                            "[mavlink] Too many peers registered for link {:?}",
                            self.interface.stream_id
                        );
                        Error::MaxNumberPeers {
                            max: MAX_NUM_PEERS as u8,
                            stream_id: self.interface.stream_id,
                        }
                    })?;
            }
        }

        if self
            .next_peer_timeout
            .is_some_and(|(peer, _)| peer == frame_identity)
        {
            self.update_next_peer_timeout();
        } else if self.next_peer_timeout.is_none() {
            self.next_peer_timeout = Some((frame_identity, frame_seen + self.param.timeout()))
        }

        match self.next_peer_timeout {
            Some((id, _)) if id == frame_identity => {
                self.update_next_peer_timeout();
            }
            None => {
                self.next_peer_timeout = Some((frame_identity, frame_seen + self.param.timeout()))
            }
            _ => (),
        }

        if self.next_peer_timeout.is_none() {
            self.next_peer_timeout = Some((frame_identity, frame_seen + self.param.timeout()));
        }

        Ok(())
    }

    fn on_peer_timeout(&mut self) {
        self.retain_active_peers();
        self.update_next_peer_timeout();
    }

    /// Remove all peers that have not been seen for a while.
    ///
    /// Peers will only be removed from the links they timed out on.
    fn retain_active_peers(&mut self) {
        let now = Instant::now();
        self.interface.peers.retain(|peer| {
            let retain = peer.last_seen + self.param.timeout() > now;
            if !retain {
                debug!(
                    "[mavlink] Peer {:?} timed out on stream {:?}",
                    peer.identity, self.interface.stream_id
                );
            }
            retain
        });
    }

    /// Find the next peer to timeout.
    ///
    /// This is used to determine when the server should check for
    /// inactive peers and remove them.
    fn update_next_peer_timeout(&mut self) {
        self.next_peer_timeout = self
            .interface
            .find_next_peer_timeout()
            .map(|(identity, instant)| (identity, instant + self.param.timeout()))
    }
}
