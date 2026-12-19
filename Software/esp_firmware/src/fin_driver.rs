use defmt::{error, info};
use esp_hal::{
    delay::Delay,
    gpio::{
        dedicated::{DedicatedGpio, DedicatedGpioOutput, DedicatedGpioOutputChannel},
        AnyPin, Input, InputConfig, Level, NoPin, Output, OutputConfig,
    },
    pcnt::{
        channel::{CtrlMode, EdgeMode},
        Unit,
    },
    peripherals::{GPIO_DEDICATED, PCNT, PCNT0_UNIT0, PCNT0_UNIT1, PCNT0_UNIT2, PCNT0_UNIT3},
    time::{Duration, Instant},
    uart::{self, RxError, TxError, Uart},
    Blocking,
};
use num_enum::TryFromPrimitiveError;
use shared::fin_commands::FinCommands;

const NUM_FINS: usize = 1;

pub struct FinsIdle(());
pub struct FinsStarted(());

#[derive(Clone, Copy, PartialEq, defmt::Format, Debug)]
pub enum FinCommsError {
    NoUart,
    UartTx(TxError),
    UartRx(RxError),
    InvalidCommand(u8),
    BadCommandHeader([u8; 3]),
    Timeout,
}

impl From<TxError> for FinCommsError {
    fn from(value: TxError) -> Self {
        Self::UartTx(value)
    }
}

impl From<RxError> for FinCommsError {
    fn from(value: RxError) -> Self {
        Self::UartRx(value)
    }
}

impl From<TryFromPrimitiveError<FinCommands>> for FinCommsError {
    fn from(value: TryFromPrimitiveError<FinCommands>) -> Self {
        Self::InvalidCommand(value.number)
    }
}

pub struct FinPins<'d> {
    rx: AnyPin<'d>,
    tx: AnyPin<'d>,
}

pub struct Fins<'d> {
    raw_pins: [FinPins<'d>; 4],

    uart: Option<Uart<'d, Blocking>>,

    pcnts: [Unit<'d>; 4],

    delay: Delay,

    _dgpio_chans: DedicatedGpio<'d>,
    synced_output: Option<DedicatedGpioOutput<'d>>,
}

impl<'d> Fins<'d> {
    pub fn new(
        uart: impl uart::Instance + 'd,
        dgpio: GPIO_DEDICATED<'d>,
        pcnt_u0: PCNT0_UNIT0<'d>,
        pcnt_u1: PCNT0_UNIT1<'d>,
        pcnt_u2: PCNT0_UNIT2<'d>,
        pcnt_u3: PCNT0_UNIT3<'d>,
        fin0_rx: AnyPin<'d>,
        fin0_tx: AnyPin<'d>,
        fin1_rx: AnyPin<'d>,
        fin1_tx: AnyPin<'d>,
        fin2_rx: AnyPin<'d>,
        fin2_tx: AnyPin<'d>,
        fin3_rx: AnyPin<'d>,
        fin3_tx: AnyPin<'d>,
    ) -> Result<(Self, FinsIdle), FinCommsError> {
        let mut this = Self {
            raw_pins: [
                FinPins {
                    rx: fin0_rx,
                    tx: fin0_tx,
                },
                FinPins {
                    rx: fin1_rx,
                    tx: fin1_tx,
                },
                FinPins {
                    rx: fin2_rx,
                    tx: fin2_tx,
                },
                FinPins {
                    rx: fin3_rx,
                    tx: fin3_tx,
                },
            ],

            uart: Some(
                Uart::new(
                    uart,
                    uart::Config::default()
                        .with_baudrate(1800)
                        .with_stop_bits(uart::StopBits::_1),
                )
                .ok()
                .ok_or(FinCommsError::NoUart)?,
            ),

            pcnts: [
                Unit::new(pcnt_u0),
                Unit::new(pcnt_u1),
                Unit::new(pcnt_u2),
                Unit::new(pcnt_u3),
            ],

            delay: Delay::new(),

            _dgpio_chans: DedicatedGpio::new(dgpio),
            synced_output: None,
        };

        this.enable_synced();

        let pcnt = unsafe { PCNT::steal() };
        let pcnt_regs = pcnt.register_block();
        for unit in 0..4 {
            let conf0 = pcnt_regs.unit(unit).conf0();

            conf0.modify(|_, w| {
                w.ch0_lctrl_mode()
                    .variant(CtrlMode::Disable)
                    .ch0_hctrl_mode()
                    .variant(CtrlMode::Keep)
                    .ch0_neg_mode()
                    .variant(EdgeMode::Increment)
                    .ch0_pos_mode()
                    .variant(EdgeMode::Increment)
            });
        }
        this.set_pcnt_ctrls(Level::Low);
        this.pcnts[0].clear();
        this.pcnts[1].clear();
        this.pcnts[2].clear();
        this.pcnts[3].clear();

        Ok((this, FinsIdle(())))
    }

    // SAFETY NOTE: the following functions use `clone_unchecked` in a bunch of places because the compiler cannot know that there is only one copy of each peripheral in use, due to the dynamic nature of this code.
    // We ensure safety by always dropping all other structs that could be holding a peripheral before using it. `Option`s are used to do this dropping since you can't actually `drop` a struct field without moving the whole struct.

    fn select_fin(&mut self, idx: usize) {
        // Drops any pin peripherals used for uart.
        // IMPORTANT: even though directly putting in the new rx and tx pins would also drop the old ones,
        // we must do it this way in case the old and new pins are actually the same, in which case
        // the drop will undo the effects of adding them, since the drop runs last.
        let u = self
            .uart
            .take()
            .unwrap()
            .with_rx(Level::High)
            .with_tx(NoPin);
        self.uart = Some(u);
        // NOTE: this disconnects the pins from the dedicated gpio peripheral and disables the corresponding output drivers
        self.synced_output = None;
        self.set_pcnt_ctrls(Level::Low);

        let u = self
            .uart
            .take()
            .unwrap()
            .with_rx(unsafe { self.raw_pins[idx].rx.clone_unchecked() })
            .with_tx(unsafe { self.raw_pins[idx].tx.clone_unchecked() });
        self.uart = Some(u);
    }

    fn set_pcnt_ctrls(&mut self, level: Level) {
        self.pcnts[0].channel0.set_ctrl_signal(level);
        self.pcnts[1].channel0.set_ctrl_signal(level);
        self.pcnts[2].channel0.set_ctrl_signal(level);
        self.pcnts[3].channel0.set_ctrl_signal(level);
    }

    fn enable_synced(&mut self) -> FinsStarted {
        // Drops any pin peripherals used for uart.
        let u = self
            .uart
            .take()
            .unwrap()
            .with_rx(Level::High)
            .with_tx(NoPin);
        self.uart = Some(u);
        // NOTE: this disconnects the pins from the dedicated gpio peripheral and disables the corresponding output drivers
        self.synced_output = None;

        let [(out0, in0), (out1, in1), (out2, in2), (out3, in3)] =
            self.raw_pins.each_mut().map(|p| {
                (
                    Output::new(
                        unsafe { p.tx.clone_unchecked() }, // SAFETY: The top of this function drops the two things that could be using the pin peripherals
                        Level::High,
                        OutputConfig::default(), // .with_drive_strength(esp_hal::gpio::DriveStrength::_40mA),
                    ),
                    Input::new(unsafe { p.rx.clone_unchecked() }, InputConfig::default()),
                )
            });

        // SAFETY: the DedicatedGpio peripheral has been setup, and we own it, so nothing else should be using this (or any) channel
        let mut dedicated_output =
            DedicatedGpioOutput::new(unsafe { DedicatedGpioOutputChannel::<0>::steal() });
        dedicated_output.set_level(Level::High); // Since UART is idle High, we will use a falling edge to trigger the synced start, and thus we should ensure the pins stay high when attached to dedicated gpio
        self.synced_output = Some(
            dedicated_output
                .with_pin(out0)
                .with_pin(out1)
                .with_pin(out2)
                .with_pin(out3),
        );

        self.pcnts[0].channel0.set_edge_signal(in0);
        self.pcnts[1].channel0.set_edge_signal(in1);
        self.pcnts[2].channel0.set_edge_signal(in2);
        self.pcnts[3].channel0.set_edge_signal(in3);

        self.set_pcnt_ctrls(Level::High);

        FinsStarted(())
    }

    fn send_fin_cmd(&mut self, cmd: FinCommands) -> Result<(usize, [u8; 64]), FinCommsError> {
        let mut resp = [0u8; 64];
        let uart = self.uart.as_mut().unwrap();

        uart.write(b"FIN")?;
        uart.write(&[cmd as u8])?;
        uart.write(&[0xff])?;
        uart.flush()?;

        let send_time = Instant::now();

        let mut i = 0;
        loop {
            if send_time.elapsed() >= Duration::from_millis(1000) {
                return Err(FinCommsError::Timeout);
            }

            if let Ok(n) = uart.read_buffered(&mut resp[i..]) {
                i += n;
                if n != 0 {
                    info!("{} {} {:?}", n, i, resp[..i]);
                }
                if i >= 4 {
                    break;
                }
            }
        }
        if &resp[0..3] == b"FIN" {
            loop {
                if let Ok(n) = uart.read_buffered(&mut resp[i..]) {
                    i += n;
                    if resp[i - 1] == 0xff {
                        break;
                    }
                }
            }
        } else {
            error!(
                "Did not find 'FIN' header in response from fin (got {})",
                resp[0..3]
            );
            return Err(FinCommsError::BadCommandHeader(
                resp[0..3].try_into().unwrap(),
            ));
        }

        Ok((i, resp))
    }

    pub fn start_fins(
        &mut self,
        _: FinsIdle,
    ) -> (FinsStarted, [Result<FinCommands, FinCommsError>; NUM_FINS]) {
        info!("Starting fins");

        let mut errs = [Ok(FinCommands::Failure); NUM_FINS];
        for i in 0..NUM_FINS {
            info!("Fin {}", i);
            self.select_fin(i);

            errs[i] = self
                .send_fin_cmd(FinCommands::RecordData)
                .map(|(_, data)| FinCommands::try_from(data[3]).unwrap());
        }

        let started = self.enable_synced();

        self.delay.delay_millis(10);

        self.synced_output.as_mut().unwrap().set_level(Level::Low);

        (started, errs)
    }

    pub fn erase_fin_flashes(
        &mut self,
        selected_fins: [bool; 4],
    ) -> [Result<FinCommands, FinCommsError>; NUM_FINS] {
        info!("Erasing fin flashes");

        let mut errs = [Ok(FinCommands::Failure); NUM_FINS];
        for i in 0..4 {
            if selected_fins[i] {
                info!("Fin {}", i);
                self.select_fin(i);
                errs[i] = self
                    .send_fin_cmd(FinCommands::EraseFlash)
                    .map(|(_, data)| FinCommands::try_from(data[3]).unwrap());
                if errs[i] == Ok(FinCommands::Success) {
                    self.clear_block_count(i);
                }
            }
        }

        errs
    }

    pub fn get_blocks_written(&self, fin_idx: usize) -> i16 {
        match fin_idx {
            0 => self.pcnts[0].value(),
            1 => self.pcnts[1].value(),
            2 => self.pcnts[2].value(),
            3 => self.pcnts[3].value(),
            _ => 0,
        }
    }

    pub fn clear_block_count(&self, fin_idx: usize) {
        match fin_idx {
            0 => self.pcnts[0].clear(),
            1 => self.pcnts[1].clear(),
            2 => self.pcnts[2].clear(),
            3 => self.pcnts[3].clear(),
            _ => {}
        }
    }

    pub fn get_fin_status(&mut self) -> [Result<[u8; 6], FinCommsError>; NUM_FINS] {
        info!("Getting fin statuses");

        let mut ret = [Ok([0; 6]); NUM_FINS];
        for i in 0..NUM_FINS {
            self.select_fin(i);
            ret[i] = self
                .send_fin_cmd(FinCommands::SendStatus)
                .map(|(_, data)| data[4..10].try_into().unwrap());
        }

        ret
    }

    pub fn stop_fins(&mut self) {
        self.synced_output.as_mut().unwrap().set_level(Level::High);
    }
}
