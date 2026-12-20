use core::ptr::copy;
use core::sync::atomic::Ordering;
use defmt::{error, info};
use embedded_io::Write;
use hal::access_global;
use hal::instant::Instant;
use hal::pac::TIM1;

use crate::adc::{self, ADC};
use crate::adxl::ADXL;
use crate::flash::{self, WinbondFlash};
use crate::statemachine::FinState;
use crate::{
    ADC_DATA_READY, ADC_ERROR_COUNT, COMMAND_READY, LAST_ADC_ERROR, LAST_WINBOND_ERROR,
    PULSE_READY, RX_BUF, RX_LEN, SPI, UART, WINBOND_ERROR_COUNT,
};
use core::ops::Deref;
use embedded_hal::spi::{MODE_0, MODE_1, Mode};
use hal::{
    delay_ms,
    flash::{Bank, Flash},
    gpio::{Edge, Pin, PinMode},
    timer::Timer,
    usart::UsartInterrupt,
};
use shared::errors::{AdcError, WinbondFlashError};
use shared::fin_commands::FinCommands;

pub struct StateHandler {
    adc: ADC,
    adxl1: ADXL,
    adxl2: ADXL,
    winbond_flash: WinbondFlash,
    internal_flash: Flash,
    timer: Timer<TIM1>,
    timer_start: Instant,
    recording_start: Option<Instant>,
    tx: Pin,
    rx: Pin,
    record_buf: [u8; 2048],
    record_idx: usize,
    page: u32,
}

impl StateHandler {
    pub fn new(
        adc: ADC,
        adxl1: ADXL,
        adxl2: ADXL,
        winbond_flash: WinbondFlash,
        internal_flash: Flash,
        mut timer: Timer<TIM1>,
        timer_start: Instant,
        tx: Pin,
        rx: Pin,
    ) -> (Self, FinState) {
        let page = if rx.is_low() {
            let mut meta = [0u8; 4];
            internal_flash.read(Bank::B1, 31, 0, &mut meta);
            u32::from_ne_bytes(meta[0..4].try_into().unwrap())
        } else {
            0
        };

        let curr_time = timer.now().as_millis(); 
        let mut rx_low_count = 0; 
        while(timer.now().as_millis() - curr_time < 500){
            if rx.is_low(){
                rx_low_count = rx_low_count + 1; 
            }
        }

        let recording_start = if rx_low_count > 30000000 { Some(timer.now()) } else { None };
    
        let state = if rx_low_count > 30000000 {
            FinState::RecordData
        } else {
            FinState::WaitForCommand
        };

        (
            Self {
                adc,
                adxl1,
                adxl2,
                winbond_flash,
                internal_flash,
                timer,
                timer_start,
                recording_start,
                tx,
                rx,
                record_buf: [0u8; 2048],
                record_idx: 0,
                page,
            },
            state,
        )
    }

    fn persist_status(&mut self) {
        let mut flash_data = [0; 8];
        flash_data[0..4].copy_from_slice(&self.page.to_le_bytes());
        flash_data[4..8].copy_from_slice(&self.record_idx.to_le_bytes());

        let _ = self.internal_flash.unlock();
        let _ = self
            .internal_flash
            .erase_write_page(Bank::B1, 31, &flash_data)
            .inspect_err(|e| error!("Failed to write to internal flash: {}", e)); // TODO: Error handling? 
        let _ = self.internal_flash.lock();
    }

    pub fn handle_wait_for_command(&mut self) -> Option<FinState> {
        info!("Entered Wait for Command Handler");

        // Make sure reception is armed and we're not carrying over a stale partial
        // count from a previous state (e.g. WaitForPulse disables these).
        critical_section::with(|cs| {
            access_global!(UART, uart, cs);
            let _ = uart.enable_interrupt(UsartInterrupt::Idle);
            let _ = uart.enable_interrupt(UsartInterrupt::ReadNotEmpty);
            RX_LEN.borrow(cs).set(0);
        });

        while !COMMAND_READY.swap(false, Ordering::AcqRel) {
            cortex_m::asm::wfi();
        }

        // Bytes were already captured one-at-a-time by the USART3 ISR; just read
        // out the completed frame it assembled.
        let command = critical_section::with(|cs| RX_BUF.borrow(cs).get());

        info!("Received Command: {}", command);
        //info!("Received Command: {}", command[3]);

        if &command[0..3] == b"FIN" {
            match FinCommands::try_from(command[3]).unwrap() {
                FinCommands::RecordData => Some(FinState::WaitForRecordPulse),
                FinCommands::EraseFlash => Some(FinState::EraseFlash),
                FinCommands::SendStatus => Some(FinState::SendStatus),
                _ => None,
            }
        } else {
            None
        }
    }

    pub fn handle_wait_for_pulse(&mut self) -> Option<FinState> {
        info!("Entered wait for pulse handler");

        // Send ready to esp
        critical_section::with(|cs| {
            access_global!(UART, uart, cs);
            uart.write(b"FIN").unwrap();
            info!("Sent FIN");
            uart.write(&[FinCommands::Success as u8, 0xff]).unwrap();
            info!("Sent Success and FF");
            uart.flush();
        });

        critical_section::with(|cs| {
            access_global!(UART, uart, cs);
            uart.disable_interrupt(UsartInterrupt::Idle);
            uart.disable_interrupt(UsartInterrupt::ReadNotEmpty);
        });
        self.tx.mode(PinMode::Output);
        self.rx.mode(PinMode::Input);
        self.rx.enable_interrupt(Edge::Falling);

        while !PULSE_READY.swap(false, Ordering::AcqRel) {
            cortex_m::asm::wfi();
        }

        self.rx.clear_interrupt();
        self.rx.enable_interrupt(Edge::Rising);

        self.recording_start = Some(self.timer.now());

        Some(FinState::RecordData)
    }

    pub fn handle_record_data(&mut self) -> Option<FinState> {
        info!("Entered Record Data Handler");
        //TODO: Does this if statement need to be here if wait for pulse sets the interrupt for rising edge?
        if PULSE_READY.swap(false, Ordering::AcqRel) {
            return Some(FinState::StopRecord);
        }

        // If ADC data is ready
        if ADC_DATA_READY.swap(false, Ordering::AcqRel) {
            // Record sample time TODO: Make sure buffer length is correct and has 184 bits of padding
            self.record_buf[self.record_idx..self.record_idx + 4].copy_from_slice(
                &(self
                    .timer
                    .elapsed(self.recording_start.unwrap())
                    .as_millis() as u32)
                    .to_le_bytes(),
            );
            self.record_idx += 4;

            match self.adc.read_adc_data() {
                Ok(samples) => {
                    //info!("ADC Reading: {}", samples);

                    // Record Sample
                    self.record_buf[self.record_idx..self.record_idx + 15]
                        .copy_from_slice(&samples);
                    self.record_idx += 15;
                    // info!("Idx: {}", self.record_idx);
                    // info!("Buff: {}", self.record_buf);
                }

                Err(e) => {
                    self.record_buf[self.record_idx..self.record_idx + 15]
                        .copy_from_slice(&[0_u8; 15]);
                    self.record_idx += 15;
                    critical_section::with(|cs| {
                        let count = ADC_ERROR_COUNT.borrow(cs).get();
                        ADC_ERROR_COUNT.borrow(cs).set(count + 1);
                        LAST_ADC_ERROR.borrow(cs).set(Some(e))
                    });
                }
            }

            // Set SPI mode and read adxl data
            self.set_spi_mode(MODE_0);
            let mut adxl1_dat = self.adxl1.read_accel_registers();
            let mut adxl2_dat = self.adxl2.read_accel_registers();
            self.set_spi_mode(MODE_1);

            // Put ADXL data in flash
            self.record_buf[self.record_idx..self.record_idx + 6].copy_from_slice(
                adxl1_dat
                    .map(u16::to_le_bytes)
                    .as_flattened()
            );
            self.record_idx += 6;

            self.record_buf[self.record_idx..self.record_idx + 6].copy_from_slice(
                adxl2_dat
                    .map(u16::to_le_bytes)
                    .as_flattened()
            );
            self.record_idx += 6;

            // Once pae buffer full write page to flash
            if self.record_idx == self.record_buf.len() - 23{
                info!("Writing to Flash");
                match self.winbond_flash.write_page(self.record_buf, self.page) {
                    Ok(()) => {
                        self.record_idx = 0;
                        self.page += 1;
                        info!("Wrote to Flash");
                        if self.page % 10 == 0 {
                            self.persist_status();
                        }
                        self.tx.toggle();
                    }

                    Err(e) => {
                        critical_section::with(|cs| {
                            let count = ADC_ERROR_COUNT.borrow(cs).get();
                            WINBOND_ERROR_COUNT.borrow(cs).set(count + 1);
                            LAST_WINBOND_ERROR.borrow(cs).set(Some(e))
                        });
                    }
                } 
            }
        }
        None
    }

    pub fn handle_stop_recording(&mut self) -> Option<FinState> {
        info!("Stop recording handler entered");
        // Finish recording final buffer
        // self.winbond_flash.write_page(self.record_buf);
        self.page += 1;

        // Set flight flag to off
        self.persist_status();

        Some(FinState::WaitForCommand)
    }

    pub fn handle_erase_flash(&mut self) -> Option<FinState> {
        info!("Erase flash handler entered");
        match self.winbond_flash.erase_chip() {
            Ok(()) => {
                critical_section::with(|cs| {
                    access_global!(UART, uart, cs);
                    info!("Success in erasing");
                    uart.write(b"FIN").unwrap();
                    uart.write(&[FinCommands::Success as u8, 0xff]).unwrap();
                });
                Some(FinState::WaitForCommand)
            }
            Err(e) => {
                critical_section::with(|cs| {
                    access_global!(UART, uart, cs);
                    error!("Failed to erase");

                    let err_str = match e {
                        WinbondFlashError::FailToErase => b"Erase failed",
                        WinbondFlashError::FailToWrite => b"Write failed",
                    };

                    uart.write(b"FIN").unwrap();
                    uart.write(&[FinCommands::Failure as u8]).unwrap();
                    uart.write(err_str).unwrap();
                    uart.write_one(0xff); // Idle signals end of frame
                });

                Some(FinState::WaitForCommand)
            }
        }
    }

    pub fn handle_status_cmd(&mut self) -> Option<FinState> {
        info!("Entered Status Handler");
        critical_section::with(|cs| {
            let adc_count = ADC_ERROR_COUNT.borrow(cs).get();
            let last_adc = LAST_ADC_ERROR.borrow(cs).get();

            let winbond_count = WINBOND_ERROR_COUNT.borrow(cs).get();
            let last_winbond = LAST_WINBOND_ERROR.borrow(cs).get();

            access_global!(UART, uart, cs);
            uart.write(b"FIN").unwrap();
            uart.write(&[FinCommands::Success as u8]).unwrap();
            uart.write(&adc_count.to_le_bytes()).unwrap();
            uart.write(&[last_adc.map_or(0, |e| 1 + e as u8)]).unwrap();
            uart.write(&winbond_count.to_le_bytes()).unwrap();
            uart.write(&[last_winbond.map_or(0, |e| 1 + e as u8)])
                .unwrap();
            uart.write(&[0xFFu8]).unwrap();
        });
        Some(FinState::WaitForCommand)
    }

    pub fn set_spi_mode(&mut self, new_mode: Mode) {
        critical_section::with(|cs| {
            access_global!(SPI, spi, cs);
            spi.disable().unwrap();
            spi.regs.cr1().modify(|_, w| {
                w.cpol()
                    .bit(new_mode.polarity as u8 != 0)
                    .cpha()
                    .bit(new_mode.phase as u8 != 0)
                    .spe()
                    .bit(true)
            });
        });
    }
}
