use core::ops::Deref;
use esp_hal::gpio::{Input, InputConfig, Pull};

/// Maximum number of simultaneous touch points reported by the FT6336U.
pub const MAX_TOUCHES: usize = 2;

/// Highest coordinate along either axis of the 480×480 panel.
const PANEL_MAX: u16 = 479;
/// Panel revisions use `0x48` (GX) or `0x38` (DX / standard FT6336U).
const CANDIDATE_ADDRS: [u8; 2] = [0x48, 0x38];

const REG_MODE: u8 = 0x00;
const REG_TD_STATUS: u8 = 0x02;
const REG_G_MODE: u8 = 0xA4;
const REG_VENDOR_ID: u8 = 0xA8;

const PCA9555_ADDR: u8 = 0x20;
const PCA9555_REG_INPUT0: u8 = 0x00;

/// I²C error returned by the touchscreen controller.
pub type Error = esp_hal::i2c::master::Error;

/// Peripherals required to drive the capacitive touchscreen.
pub struct Peripherals {
    pub(crate) i2c: esp_hal::i2c::master::I2c<'static, esp_hal::Blocking>,
    pub(crate) int: esp_hal::peripherals::GPIO42<'static>,
}

/// A single active touch point in panel coordinates (`0..=479` on both axes),
/// oriented to match [`crate::Lcd`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TouchPoint {
    pub id: u8,
    pub x: u16,
    pub y: u16,
}

impl From<TouchPoint> for embedded_graphics::prelude::Point {
    fn from(p: TouchPoint) -> Self {
        Self::new(i32::from(p.x), i32::from(p.y))
    }
}

/// Up to [`MAX_TOUCHES`] simultaneous active touch points.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Touches {
    points: [TouchPoint; MAX_TOUCHES],
    len: u8,
}

impl Touches {
    /// Returns the active touch points as a slice.
    pub fn as_slice(&self) -> &[TouchPoint] {
        &self.points[..usize::from(self.len)]
    }
}

impl Deref for Touches {
    type Target = [TouchPoint];

    fn deref(&self) -> &Self::Target {
        self.as_slice()
    }
}

/// By-value iterator over [`Touches`].
pub struct IntoIter {
    points: [TouchPoint; MAX_TOUCHES],
    index: u8,
    len: u8,
}

impl Iterator for IntoIter {
    type Item = TouchPoint;

    fn next(&mut self) -> Option<Self::Item> {
        if self.index < self.len {
            let point = self.points[usize::from(self.index)];
            self.index += 1;
            Some(point)
        } else {
            None
        }
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = usize::from(self.len - self.index);
        (remaining, Some(remaining))
    }
}

impl ExactSizeIterator for IntoIter {}

impl IntoIterator for Touches {
    type Item = TouchPoint;
    type IntoIter = IntoIter;

    fn into_iter(self) -> Self::IntoIter {
        IntoIter {
            points: self.points,
            index: 0,
            len: self.len,
        }
    }
}

impl<'a> IntoIterator for &'a Touches {
    type Item = &'a TouchPoint;
    type IntoIter = core::slice::Iter<'a, TouchPoint>;

    fn into_iter(self) -> Self::IntoIter {
        self.as_slice().iter()
    }
}

/// Driver for the SenseCAP Indicator's FocalTech FT6336U capacitive touchscreen
/// controller.
///
/// The FT6336U is a 2-touch self-capacitive controller, so two fingers at a
/// similar vertical position may merge into a single midpoint.
pub struct Touch {
    i2c: esp_hal::i2c::master::I2c<'static, esp_hal::Async>,
    int: Input<'static>,
    addr: u8,
    last: Touches,
}

impl Touch {
    /// Probes `0x48` and `0x38`, binds the async I²C interrupt handler on the
    /// calling core, places the controller in normal operating and
    /// interrupt-trigger mode, and clears any latched PCA9555 interrupt.
    pub async fn new(p: Peripherals) -> Result<Self, Error> {
        let mut i2c = p.i2c.into_async();
        let int = Input::new(p.int, InputConfig::default().with_pull(Pull::Up));

        let mut found = None;
        let mut last_err = None;
        for addr in CANDIDATE_ADDRS {
            let mut vendor = [0u8; 1];
            let res = match i2c.write_async(addr, &[REG_MODE, 0x00]).await {
                Ok(()) => {
                    i2c.write_read_async(addr, &[REG_VENDOR_ID], &mut vendor)
                        .await
                }
                Err(e) => Err(e),
            };
            match res {
                Ok(()) => {
                    found = Some(addr);
                    break;
                }
                Err(e) => last_err = Some(e),
            }
        }
        let addr = match found {
            Some(addr) => addr,
            None => return Err(last_err.unwrap()),
        };

        // Interrupt trigger mode so TP_INT asserts on press, move, and release.
        i2c.write_async(addr, &[REG_G_MODE, 0x01]).await?;
        // Clear any latched active-low PCA9555 INT from reset/boot.
        let mut _px_in = [0u8; 2];
        i2c.write_read_async(PCA9555_ADDR, &[PCA9555_REG_INPUT0], &mut _px_in)
            .await?;

        Ok(Self {
            i2c,
            int,
            addr,
            last: Touches::default(),
        })
    }

    async fn read_raw(&mut self) -> Result<Touches, Error> {
        let mut buf = [0u8; 1 + MAX_TOUCHES * 6];
        self.i2c
            .write_read_async(self.addr, &[REG_TD_STATUS], &mut buf)
            .await?;

        let count = usize::from(buf[0] & 0x0F);
        if usize::from(buf[0]) > MAX_TOUCHES || count == 0 {
            return Ok(Touches::default());
        }

        let mut touches = Touches::default();
        for d in buf[1..1 + count * 6].as_chunks::<6>().0 {
            let event = d[0] >> 6;
            // 0 = Press Down, 2 = Contact (ignore Lift Up / Reserved).
            if event != 0 && event != 2 {
                continue;
            }
            let id = d[2] >> 4;
            if id == 0x0F {
                continue;
            }
            let raw_x = (u16::from(d[0] & 0x0F) << 8) | u16::from(d[1]);
            let raw_y = (u16::from(d[2] & 0x0F) << 8) | u16::from(d[3]);
            let x = PANEL_MAX - raw_x.min(PANEL_MAX);
            let y = PANEL_MAX - raw_y.min(PANEL_MAX);
            if usize::from(touches.len) < MAX_TOUCHES {
                touches.points[usize::from(touches.len)] = TouchPoint { id, x, y };
                touches.len += 1;
            }
        }
        touches.points[..usize::from(touches.len)].sort_unstable_by_key(|p| p.id);
        Ok(touches)
    }

    /// Reads the currently active touch points, mirrored on both axes to match
    /// [`crate::Lcd`].
    pub async fn read(&mut self) -> Result<Touches, Error> {
        let touches = self.read_raw().await?;
        self.last = touches;
        Ok(touches)
    }

    /// Waits for the touchscreen state to change and returns the new active
    /// touch points (empty on release).
    pub async fn wait(&mut self) -> Result<Touches, Error> {
        loop {
            self.int.wait_for_low().await;
            // Clear PCA9555's latched active-low INT by reading both input ports.
            let mut _px_in = [0u8; 2];
            self.i2c
                .write_read_async(PCA9555_ADDR, &[PCA9555_REG_INPUT0], &mut _px_in)
                .await?;
            let touches = self.read_raw().await?;
            if touches != self.last {
                self.last = touches;
                return Ok(touches);
            }
        }
    }
}

// Compile-time check that `Peripherals` can be moved across cores before
// `Touch::new` binds the async I²C interrupt handler on the calling core.
const _: fn() = || {
    fn assert_send<T: Send>() {}
    assert_send::<Peripherals>();
};
