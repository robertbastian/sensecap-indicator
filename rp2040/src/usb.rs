use embassy_futures::join::join;
use embassy_rp::Peri;
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::peripherals::{FLASH, USB};
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_time::Timer;
use embassy_usb::class::cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State};
use embassy_usb::control::{OutResponse, Recipient, Request, RequestType};
use embassy_usb::types::InterfaceNumber;
use embassy_usb::{Builder, Config, Handler, UsbDevice};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
});

const RESET_INTERFACE_CLASS: u8 = 0xFF;
const RESET_INTERFACE_SUBCLASS: u8 = 0x00;
const RESET_INTERFACE_PROTOCOL: u8 = 0x01;
const RESET_REQUEST_BOOTSEL: u8 = 0x01;

struct ResetHandler {
    iface: InterfaceNumber,
}

impl Handler for ResetHandler {
    fn control_out(&mut self, req: Request, _data: &[u8]) -> Option<OutResponse> {
        if req.request_type == RequestType::Class
            && req.recipient == Recipient::Interface
            && req.index == u16::from(self.iface.0)
            && req.request == RESET_REQUEST_BOOTSEL
        {
            embassy_rp::rom_data::reset_to_usb_boot(0, 0);
        }
        None
    }
}

/// USB device providing both the Pico SDK reset interface (for `picotool load -f`)
/// and a CDC serial port with 1200-baud touch bootloader reset.
pub struct Usb {
    runner: UsbRunner,
    tx: UsbTx,
}

/// Background runner for the USB device and bootloader-reset handlers.
pub struct UsbRunner {
    device: UsbDevice<'static, Driver<'static, USB>>,
    control: ControlChanged<'static>,
    receiver: Receiver<'static, Driver<'static, USB>>,
}

/// Write half of the USB CDC serial port (e.g. for debug logging).
pub struct UsbTx {
    sender: Sender<'static, Driver<'static, USB>>,
}

impl Usb {
    /// Configures the USB CDC serial port and Pico SDK reset interface, reading
    /// the device serial number from `flash`.
    pub fn new(usb: Peri<'static, USB>, flash: Peri<'static, FLASH>) -> Self {
        static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
        static STATE: StaticCell<State<'static>> = StaticCell::new();
        static RESET_HANDLER: StaticCell<ResetHandler> = StaticCell::new();
        static SERIAL_BUF: StaticCell<[u8; 16]> = StaticCell::new();

        // Match the 16-char uppercase hex unique ID that the RP2040 ROM
        // bootloader reports so `picotool load -f` tracks the device across reboot.
        let mut uid = [0u8; 8];
        let mut flash = Flash::<_, Blocking, { 2 * 1024 * 1024 }>::new_blocking(flash);
        let _ = flash.blocking_unique_id(&mut uid);
        const HEX: &[u8; 16] = b"0123456789ABCDEF";
        let serial_bytes = SERIAL_BUF.init([0; 16]);
        for (i, &b) in uid.iter().enumerate() {
            serial_bytes[i * 2] = HEX[(b >> 4) as usize];
            serial_bytes[i * 2 + 1] = HEX[(b & 0x0F) as usize];
        }
        let serial = core::str::from_utf8(serial_bytes).expect("ASCII hex");

        let driver = Driver::new(usb, Irqs);

        // Raspberry Pi VID + Pico SDK CDC PID so `picotool load -f` finds it automatically.
        let mut config = Config::new(0x2E8A, 0x000A);
        config.manufacturer = Some("Seeed Studio");
        config.product = Some("SenseCAP Indicator RP2040");
        config.serial_number = Some(serial);
        config.max_power = 100;
        config.max_packet_size_0 = 64;

        let mut builder = Builder::new(
            driver,
            config,
            CONFIG_DESC.init([0; 256]),
            BOS_DESC.init([0; 256]),
            MSOS_DESC.init([0; 256]),
            CONTROL_BUF.init([0; 64]),
        );

        let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), 64);
        let (sender, receiver, control) = class.split_with_control();

        // Pico SDK vendor-specific reset interface so `picotool load -f` can
        // reboot the RP2040 into BOOTSEL without touching a serial port.
        let mut func = builder.function(
            RESET_INTERFACE_CLASS,
            RESET_INTERFACE_SUBCLASS,
            RESET_INTERFACE_PROTOCOL,
        );
        let mut iface = func.interface();
        let iface_num = iface.interface_number();
        let _alt = iface.alt_setting(
            RESET_INTERFACE_CLASS,
            RESET_INTERFACE_SUBCLASS,
            RESET_INTERFACE_PROTOCOL,
            None,
        );
        drop(func);
        builder.handler(RESET_HANDLER.init(ResetHandler { iface: iface_num }));

        let device = builder.build();

        Self {
            runner: UsbRunner {
                device,
                control,
                receiver,
            },
            tx: UsbTx { sender },
        }
    }

    /// Splits into the background USB runner and a CDC serial writer.
    pub fn split(self) -> (UsbRunner, UsbTx) {
        (self.runner, self.tx)
    }

    /// Runs the USB stack, handling `picotool load -f` reset requests and
    /// 1200-baud CDC touches.
    pub async fn run(self) -> ! {
        self.runner.run().await
    }
}

impl UsbRunner {
    /// Runs the USB stack, handling `picotool load -f` reset requests and
    /// 1200-baud CDC touches.
    pub async fn run(mut self) -> ! {
        let usb_fut = self.device.run();
        let reset_fut = async {
            loop {
                self.control.control_changed().await;
                if self.receiver.line_coding().data_rate() == 1200 {
                    // Let the host's SET_LINE_CODING control transfer finish.
                    Timer::after_millis(50).await;
                    embassy_rp::rom_data::reset_to_usb_boot(0, 0);
                }
            }
        };
        join(usb_fut, reset_fut).await;
        unreachable!()
    }
}

impl UsbTx {
    /// Writes bytes to the USB CDC serial port if a host terminal has DTR asserted.
    pub async fn write_bytes(&mut self, data: &[u8]) {
        if !self.sender.dtr() {
            return;
        }
        for chunk in data.chunks(64) {
            if self.sender.write_packet(chunk).await.is_err() {
                break;
            }
        }
    }
}
