//! Bluetooth Low Energy HCI interface
//!
//! The usage of BLE is currently incompatible with the usage of IEEE 802.15.4.

#[cfg(bt_controller = "btdm")]
pub(crate) mod btdm;

#[cfg(bt_controller = "npl")]
pub(crate) mod npl;

use alloc::boxed::Box;
#[cfg(esp32)]
mod ingress_queue;
use core::mem::MaybeUninit;
#[cfg(esp32)]
pub use ingress_queue::{Fault as RxIngressFault, Stats as RxIngressStats};

pub(crate) use ble::{ble_deinit, ble_init, send_hci};
use docsplay::Display;
use esp_sync::NonReentrantMutex;

/// An error that is returned when the configuration is invalid.
#[derive(Display, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct InvalidConfigError;

impl core::error::Error for InvalidConfigError {}

// Expose chip-specific configuration types
pub use ble::ble_os_adapter_chip_specific::*;

#[cfg(bt_controller = "btdm")]
use self::btdm as ble;
#[cfg(bt_controller = "npl")]
use self::npl as ble;

unstable_module! {
    pub mod controller;
}

pub(crate) unsafe extern "C" fn malloc(size: u32) -> *mut crate::sys::c_types::c_void {
    unsafe { crate::compat::malloc::malloc(size as usize).cast() }
}

#[cfg(any(esp32, esp32c3, esp32s3))]
pub(crate) unsafe extern "C" fn malloc_internal(size: u32) -> *mut crate::sys::c_types::c_void {
    unsafe { crate::compat::malloc::malloc_internal(size as usize).cast() }
}

pub(crate) unsafe extern "C" fn free(ptr: *mut crate::sys::c_types::c_void) {
    unsafe { crate::compat::malloc::free(ptr.cast()) }
}

/// Gets the MAC address of the device.
#[instability::unstable]
pub fn mac() -> [u8; 6] {
    let mut mac = [0u8; 6];
    unsafe {
        crate::common_adapter::read_mac(mac.as_mut_ptr(), 2);
    }
    mac
}

#[cfg(not(esp32))]
use alloc::{collections::vec_deque::VecDeque, vec::Vec};
#[cfg(not(esp32))]
struct BleState {
    pub rx_queue: VecDeque<ReceivedPacket>,
    pub hci_read_data: Vec<u8>,
}

#[cfg(not(esp32))]
static BT_STATE: NonReentrantMutex<BleState> = NonReentrantMutex::new(BleState {
    rx_queue: VecDeque::new(),
    hci_read_data: Vec::new(),
});

#[cfg(esp32)]
type IngressQueue = ingress_queue::Queue<2048, 16>;
#[cfg(esp32)]
struct BleState {
    queue: *mut IngressQueue,
}
// SAFETY: arena lives forever; publication and all access are serialized by
// BT_STATE. Initialization occurs before callback registration, never concurrently.
#[cfg(esp32)]
unsafe impl Send for BleState {}
#[cfg(esp32)]
static BT_STATE: NonReentrantMutex<BleState> = NonReentrantMutex::new(BleState {
    queue: core::ptr::null_mut(),
});
#[cfg(esp32)]
fn with_ingress<R>(f: impl FnOnce(&mut IngressQueue) -> R) -> Option<R> {
    BT_STATE.with(|state| {
        if state.queue.is_null() {
            None
        } else {
            // SAFETY: initialized before publication; never freed; mutex owns access.
            Some(f(unsafe { &mut *state.queue }))
        }
    })
}
/// Aggregate ESP32 host ingress measurements, not RF loss.
#[cfg(esp32)]
#[derive(Clone, Copy, Debug)]
pub struct RxIngressStatus {
    /// Queue payload reservation; allocator header/rounding are additional.
    pub reserved_bytes: usize,
    pub fault: Option<RxIngressFault>,
    pub bytes: usize,
    pub packets: usize,
    pub counters: RxIngressStats,
}
#[cfg(esp32)]
pub fn ingress_status() -> RxIngressStatus {
    with_ingress(|state| {
        let (bytes, packets) = state.occupancy();
        RxIngressStatus {
            reserved_bytes: core::mem::size_of::<IngressQueue>(),
            fault: state.fault(),
            bytes,
            packets,
            counters: state.stats(),
        }
    })
    .unwrap_or(RxIngressStatus {
        reserved_bytes: 0,
        fault: None,
        bytes: 0,
        packets: 0,
        counters: RxIngressStats::default(),
    })
}
pub(crate) fn reset_ingress() -> Result<(), controller::BleInitError> {
    #[cfg(esp32)]
    {
        // Unique BT peripheral ownership and prior controller teardown exclude
        // callbacks here. Storage is never freed, including on later init failure.
        const {
            assert!(core::mem::align_of::<IngressQueue>() <= 4);
        }
        // Status readers also use this mutex. Reset retained storage while
        // holding it, even though controller callbacks are already excluded.
        let reused = BT_STATE.with(|state| {
            if state.queue.is_null() {
                false
            } else {
                unsafe {
                    (&mut *state.queue).reset();
                }
                true
            }
        });
        if !reused {
            let pointer = unsafe {
                ingress_queue::prepare_arena(
                    core::ptr::null_mut(),
                    |size| crate::compat::malloc::malloc_internal(size),
                    1024,
                    4,
                )
            }
            .ok_or(controller::BleInitError::IngressMemory)?;
            BT_STATE.with(|state| state.queue = pointer);
        }
    }
    Ok(())
}
pub(crate) fn ingress_check() -> Result<(), controller::BleConnectorError> {
    #[cfg(esp32)]
    if with_ingress(|state| state.fault()).flatten().is_some() {
        return Err(controller::BleConnectorError::RxIngress);
    }
    Ok(())
}
#[cfg(esp32)]
pub(crate) fn receive_hci(data: &[u8]) {
    let wake = with_ingress(|state| {
        let failed = state.fault().is_some();
        match state.push(data) {
            ingress_queue::Admission::Queued => true,
            ingress_queue::Admission::Fault(_) => !failed,
            ingress_queue::Admission::AdvertisingRejected => false,
        }
    })
    .unwrap_or(false);
    if wake {
        controller::hci_read_data_available();
    }
}
#[cfg(esp32)]
pub(crate) fn ingress_fault(fault: RxIngressFault) {
    with_ingress(|state| state.latch_fault(fault));
    controller::hci_read_data_available();
}

static mut HCI_OUT_COLLECTOR: MaybeUninit<HciOutCollector> = MaybeUninit::uninit();

#[derive(PartialEq, Debug)]
enum HciOutType {
    Unknown,
    Acl,
    Command,
}

struct HciOutCollector {
    data: [u8; 256],
    index: usize,
    ready: bool,
    kind: HciOutType,
}

impl HciOutCollector {
    fn new() -> HciOutCollector {
        HciOutCollector {
            data: [0u8; 256],
            index: 0,
            ready: false,
            kind: HciOutType::Unknown,
        }
    }

    fn is_ready(&self) -> bool {
        self.ready
    }

    fn push(&mut self, data: &[u8]) {
        self.data[self.index..(self.index + data.len())].copy_from_slice(data);
        self.index += data.len();

        if self.kind == HciOutType::Unknown {
            self.kind = match self.data[0] {
                1 => HciOutType::Command,
                2 => HciOutType::Acl,
                _ => HciOutType::Unknown,
            };
        }

        if !self.ready {
            if self.kind == HciOutType::Command && self.index >= 4 {
                if self.index == self.data[3] as usize + 4 {
                    self.ready = true;
                }
            } else if self.kind == HciOutType::Acl
                && self.index >= 5
                && self.index == (self.data[3] as usize) + ((self.data[4] as usize) << 8) + 5
            {
                self.ready = true;
            }
        }
    }

    fn reset(&mut self) {
        self.index = 0;
        self.ready = false;
        self.kind = HciOutType::Unknown;
    }

    fn packet(&self) -> &[u8] {
        &self.data[0..self.index]
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
/// Represents a received BLE packet.
#[instability::unstable]
pub struct ReceivedPacket {
    /// The data of the received packet.
    pub data: Box<[u8]>,
}

#[cfg(feature = "defmt")]
impl defmt::Format for ReceivedPacket {
    fn format(&self, fmt: defmt::Formatter<'_>) {
        defmt::write!(fmt, "ReceivedPacket {}", &self.data[..])
    }
}

/// Checks if there is any HCI data available to read.
#[instability::unstable]
pub fn have_hci_read_data() -> bool {
    #[cfg(esp32)]
    {
        with_ingress(|state| state.ready()).unwrap_or(false)
    }
    #[cfg(not(esp32))]
    {
        BT_STATE.with(|state| !state.rx_queue.is_empty() || !state.hci_read_data.is_empty())
    }
}
pub(crate) fn read_next(data: &mut [u8]) -> Result<usize, controller::BleConnectorError> {
    #[cfg(esp32)]
    {
        with_ingress(|state| {
            state
                .read_packet(data)
                .map_err(|_| controller::BleConnectorError::RxIngress)
        })
        .unwrap_or(Err(controller::BleConnectorError::RxIngress))
    }
    #[cfg(not(esp32))]
    {
        if let Some(packet) = BT_STATE.with(|state| state.rx_queue.pop_front()) {
            data[..packet.data.len()].copy_from_slice(&packet.data);
            Ok(packet.data.len())
        } else {
            Ok(0)
        }
    }
}
/// Read HCI stream bytes or report a terminal ESP32 ingress fault.
pub fn read_hci(data: &mut [u8]) -> Result<usize, controller::BleConnectorError> {
    #[cfg(esp32)]
    {
        with_ingress(|state| {
            state
                .read(data)
                .map_err(|_| controller::BleConnectorError::RxIngress)
        })
        .unwrap_or(Err(controller::BleConnectorError::RxIngress))
    }
    #[cfg(not(esp32))]
    {
        Ok(BT_STATE.with(|state| {
            if state.hci_read_data.is_empty()
                && let Some(packet) = state.rx_queue.pop_front()
            {
                state.hci_read_data.extend_from_slice(&packet.data);
            }
            let len = usize::min(state.hci_read_data.len(), data.len());
            data[..len].copy_from_slice(&state.hci_read_data[..len]);
            state.hci_read_data.drain(..len);
            len
        }))
    }
}

fn dump_packet_info(_buffer: &[u8]) {
    #[cfg(dump_packets)]
    info!("@HCIFRAME {:?}", _buffer);
}

macro_rules! validate_range {
    ($this:ident, $field:ident, $min:literal, $max:literal) => {
        if !($min..=$max).contains(&$this.$field) {
            error!(
                "{} must be between {} and {}, current value is {}",
                stringify!($field),
                $min,
                $max,
                $this.$field
            );
            return Err(InvalidConfigError);
        }
    };
}
pub(crate) use validate_range;
