//! # I2S in Camera Slave receiving mode.
//!
//! ## Overview
//! The I2S peripheral supports a camera slave mode for high-speed data
//! transfer from external camera modules.
//! The driver mandates DMA for efficient data transfer.
//!
//! ## Examples
//! ```rust, no_run
#![doc = crate::before_snippet!()]
//! # use esp_hal::i2s::master::camera::{Camera, Config};
//! # use esp_hal::dma_rx_stream_buffer;
//!
//! # const BUF_SIZE: usize = 20 * 1000;
//! # let dma_rx_buf = dma_rx_stream_buffer!(BUF_SIZE, 1000);
//!
//! let cam_siod = peripherals.GPIO26;
//! let cam_sioc = peripherals.GPIO27;
//! let cam_xclk = peripherals.GPIO32;
//!
//! let camera = Camera::new(
//!     peripherals.I2S0,
//!     Config::default(),
//!     peripherals.DMA_I2S0,
//! )
//! .with_ws(peripherals.GPIO22)
//! .with_vsync(peripherals.GPIO25)
//! .with_hsync(peripherals.GPIO23)
//! .with_data_pins(
//!     peripherals.GPIO5,
//!     peripherals.GPIO18,
//!     peripherals.GPIO19,
//!     peripherals.GPIO21,
//!     peripherals.GPIO36,
//!     peripherals.GPIO39,
//!     peripherals.GPIO34,
//!     peripherals.GPIO35,
//! );
//!
//! let mut transfer = camera.receive(dma_rx_buf, BUF_SIZE).unwrap();
//!
//! # Ok(())
//! # }
//! ```

use core::{
    mem::ManuallyDrop,
    ops::{Deref, DerefMut},
};

use core::marker::PhantomData;

use crate::{
    dma::{
        Channel, ChannelRx, DmaChannelFor, DmaEligible, DmaError, DmaRxBuffer, PeripheralRxChannel,
    },
    gpio::interconnect::PeripheralInput,
    gpio::{InputConfig, Level},
    i2s::master::{Error, ExtendedSignals, RegisterAccess},
    system::PeripheralGuard,
    Blocking,
};

/// Supported data formats
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataFormat {
    /// camera sends byte sequence: s1, s2, s3, s4, ...
    /// fifo receives: 00 s1 00 s2, 00 s2 00 s3, 00 s3 00 s4, ...
    DualChannel16   = 0,
    /// camera sends byte sequence: s1, s2, s3, s4, ...
    /// fifo receives: 00 s1 00 s2, 00 s3 00 s4, ...
    SingleChannel16 = 1,
    // DualChannel32   = 2, // not present in https://github.com/espressif/esp32-camera/blob/4467667b71f22a4c7db226f24105a9350abe7a05/target/esp32/ll_cam.c#L66
    /// camera sends byte sequence: s1, s2, s3, s4, ...
    /// fifo receives: 00 s1 00 00, 00 s2 00 00, 00 s3 00 00, ...
    SingleChannel32 = 3,
}

/// Represents the camera interface.
pub struct Camera<'d, I2S: DmaEligible> {
    _i2s: I2S,
    _guard: PeripheralGuard,
    rx_channel: ChannelRx<Blocking, PeripheralRxChannel<I2S>>,
    _phantom: PhantomData<&'d ()>,
}

impl<'d, I2S> Camera<'d, I2S>
where
    I2S: RegisterAccess + ExtendedSignals,
{
    /// Creates a new `Camera` instance with DMA support.
    pub fn new(
        i2s: I2S,
        config: Config,
        channel: impl DmaChannelFor<I2S>,
    ) -> Self {
        let channel = Channel::new(channel.degrade());
        channel.runtime_ensure_compatible(&i2s);

        let peripheral = i2s.peripheral();
        let _guard = PeripheralGuard::new(peripheral);

        let regs = i2s.regs();

        // Configuration and start/stop bits
        regs.conf().modify(|_, w| {
            // Enable slave receiver mode
            w.rx_slave_mod()
                .set_bit()
                // Receive left-channel data first.
                .rx_right_first()
                .clear_bit()
                // Place left-channel data at the MSB in the FIFO
                .rx_msb_right()
                .clear_bit()
                // Do not enable receiver in Philips standard mode
                .rx_msb_shift()
                .clear_bit()
                // Do not enable receiver's mono mode in PCM standard mode
                .rx_mono()
                .clear_bit()
                // Do not enable receiver in PCM standard mode
                .rx_short_sync()
                .clear_bit()
        });

        // ADC/LCD/camera configuration register
        regs.conf2().modify(|_, w| {
            // Enable LCD mode.
            w.lcd_en()
                .set_bit()
                // Enable camera mode.
                .camera_en()
                .set_bit()
        });

        // Configure clock divider
        regs.clkm_conf().modify(|_, w| unsafe {
            w.clkm_div_a()
                .bits(0) // Fractional clock divider's denominator value (6 bits)
                .clkm_div_b()
                .bits(0) // Fractional clock divider's numerator value. (6 bits)
                .clkm_div_num()
                .bits(2) // I2S clock divider's integral value. (8 bits)
        });

        regs.fifo_conf().modify(|_, w| unsafe {
            // Enable I2S DMA mode.
            w.dscr_en()
                .set_bit()
                // Receive FIFO mode configuration bit. (3 bits)
                .rx_fifo_mod()
                .bits(config.data_format as _)
                // The bit should always be set to 1.
                .rx_fifo_mod_force_en()
                .set_bit()
        });

        regs.conf_chan().modify(|_, w| unsafe {
            // I2S receiver channel mode configuration bit. (2 bits)
            w.rx_chan_mod().bits(1)
        });

        // Configure the bit length of I2S receiver channel. (6 bits)
        regs.sample_rate_conf()
            .modify(|_, w| unsafe { w.rx_bits_mod().bits(16) });

        // Synchronize signals into the receiver in double sync method.
        regs.timing().modify(|_, w| w.rx_dsync_sw().set_bit());

        // Default these signals to high in case user doesn't provide them.
        I2S::v_sync_signal().connect_to(&Level::High);
        I2S::h_sync_signal().connect_to(&Level::High);
        I2S::h_enable_signal().connect_to(&Level::High);

        let rx_channel = channel.rx;

        Self {
            _i2s: i2s,
            _guard,
            rx_channel,
            _phantom: PhantomData,
        }
    }
}

impl<'d, I2S> Camera<'d, I2S>
where
    I2S: RegisterAccess + ExtendedSignals,
{
    /// Configures the data pins for the camera interface.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    #[allow(clippy::too_many_arguments)]
    pub fn with_data_pins(
        self,
        d0: impl PeripheralInput<'d>,
        d1: impl PeripheralInput<'d>,
        d2: impl PeripheralInput<'d>,
        d3: impl PeripheralInput<'d>,
        d4: impl PeripheralInput<'d>,
        d5: impl PeripheralInput<'d>,
        d6: impl PeripheralInput<'d>,
        d7: impl PeripheralInput<'d>,
    ) -> Self {
        self.with_d0(d0)
            .with_d1(d1)
            .with_d2(d2)
            .with_d3(d3)
            .with_d4(d4)
            .with_d5(d5)
            .with_d6(d6)
            .with_d7(d7)
    }

    /// Configures the d0 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d0(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din0_signal().connect_to(&pin);
        self
    }

    /// Configures the d1 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d1(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din1_signal().connect_to(&pin);
        self
    }

    /// Configures the d2 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d2(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din2_signal().connect_to(&pin);
        self
    }

    /// Configures the d3 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d3(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din3_signal().connect_to(&pin);
        self
    }

    /// Configures the d4 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d4(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din4_signal().connect_to(&pin);
        self
    }

    /// Configures the d5 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d5(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din5_signal().connect_to(&pin);
        self
    }

    /// Configures the d6 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d6(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din6_signal().connect_to(&pin);
        self
    }

    /// Configures the d7 pin.
    /// Use either [`Self::with_data_pins`] *or*
    /// [`Self::with_d0`]..[`Self::with_d7`].
    pub fn with_d7(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::din7_signal().connect_to(&pin);
        self
    }

    /// Configures the pixel clock pin for the camera interface.
    pub fn with_ws(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::ws_in_signal().connect_to(&pin);
        self
    }

    /// Configures the vertical sync (VSYNC) pin for the camera interface.
    pub fn with_vsync(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::v_sync_signal().connect_to(&pin);
        self
    }

    /// Configures the horizontal sync (HSYNC) pin for the camera interface.
    pub fn with_hsync(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::h_sync_signal().connect_to(&pin);
        self
    }

    /// Configures the horizontal sync enable pin for the camera interface.
    pub fn with_henable(self, pin: impl PeripheralInput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_input_config(&InputConfig::default());
        pin.set_input_enable(true);
        I2S::h_enable_signal().connect_to(&pin);
        self
    }
}

impl<'d, I2S> Camera<'d, I2S>
where
    I2S: RegisterAccess,
{
    /// Starts a DMA transfer to receive data from the camera peripheral.
    pub fn receive<BUF: DmaRxBuffer>(
        mut self,
        mut buf: BUF,
        len: usize,
    ) -> Result<CameraTransfer<'d, I2S, BUF>, Error> {
        if len % 4 != 0 {
            return Err(Error::IllegalArgument);
        }

        // Reset RX unit and RX FIFO
        self._i2s.reset_rx();

        // configure DMA outlink
        unsafe {
            self.rx_channel
                .prepare_transfer(self._i2s.dma_peripheral(), &mut buf)
                .and_then(|_| self.rx_channel.start_transfer())?;
        }

        // start: set I2S_RX_START
        self._i2s.rx_start(len);

        Ok(CameraTransfer {
            camera: ManuallyDrop::new(self),
            buffer_view: ManuallyDrop::new(buf.into_view()),
        })
    }
}

/// Represents an ongoing (or potentially stopped) transfer from the Camera to a
/// DMA buffer.
pub struct CameraTransfer<'d, I2S: DmaEligible + RegisterAccess, BUF: DmaRxBuffer> {
    camera: ManuallyDrop<Camera<'d, I2S>>,
    buffer_view: ManuallyDrop<BUF::View>,
}

impl<'d, I2S: RegisterAccess, BUF: DmaRxBuffer> CameraTransfer<'d, I2S, BUF> {
    /// Returns true when [Self::wait] will not block.
    pub fn is_done(&self) -> bool {
        self.camera.rx_channel.has_dscr_empty_error() // IN_DSCR_EMPTY (i.e. No more buffer space)
            || self.camera.rx_channel.has_error() // IN_DSCR_ERR (i.e. bad
                                                  // descriptor)
    }

    /// Stops this transfer on the spot and returns the peripheral and buffer.
    pub fn stop(mut self) -> (Camera<'d, I2S>, BUF::Final) {
        self.stop_peripherals();
        let (camera, view) = self.release();
        (camera, BUF::from_view(view))
    }

    /// Waits for the transfer to stop and returns the peripheral and buffer.
    ///
    /// Note: The camera doesn't really "finish" its transfer, so what you're
    /// really waiting for here is a DMA Error. You typically just want to
    /// call [Self::stop] once you have the data you need.
    pub fn wait(mut self) -> (Result<(), DmaError>, Camera<'d, I2S>, BUF::Final) {
        while !self.is_done() {}

        // Stop the DMA as it doesn't know that the camera has stopped.
        self.stop_peripherals();

        // Note: There is no "done" interrupt to clear.

        let (camera, view) = self.release();

        let result = if camera.rx_channel.has_error() {
            Err(DmaError::DescriptorError)
        } else {
            Ok(())
        };

        (result, camera, BUF::from_view(view))
    }

    fn release(mut self) -> (Camera<'d, I2S>, BUF::View) {
        // SAFETY: Since forget is called on self, we know that self.camera and
        // self.buffer_view won't be touched again.
        let result = unsafe {
            let camera = ManuallyDrop::take(&mut self.camera);
            let view = ManuallyDrop::take(&mut self.buffer_view);
            (camera, view)
        };
        core::mem::forget(self);
        result
    }

    fn stop_peripherals(&mut self) {
        self.camera.rx_channel.stop_transfer();
        self.camera._i2s.rx_stop();
    }
}

impl<I2S: DmaEligible + RegisterAccess, BUF: DmaRxBuffer> Deref for CameraTransfer<'_, I2S, BUF> {
    type Target = BUF::View;

    fn deref(&self) -> &Self::Target {
        &self.buffer_view
    }
}

impl<I2S: DmaEligible + RegisterAccess, BUF: DmaRxBuffer> DerefMut
    for CameraTransfer<'_, I2S, BUF>
{
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.buffer_view
    }
}

impl<I2S: DmaEligible + RegisterAccess, BUF: DmaRxBuffer> Drop for CameraTransfer<'_, I2S, BUF> {
    fn drop(&mut self) {
        self.stop_peripherals();

        // SAFETY: This is Drop, we know that self.camera and self.buffer_view
        // won't be touched again.
        unsafe {
            ManuallyDrop::drop(&mut self.camera);
            ManuallyDrop::drop(&mut self.buffer_view);
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Configuration settings for the Camera interface.
pub struct Config {
    /// Format used for the data transfer.
    data_format: DataFormat,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            data_format: DataFormat::SingleChannel16,
        }
    }
}
