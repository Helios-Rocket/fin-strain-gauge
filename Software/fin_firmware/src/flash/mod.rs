use cortex_m::asm::nop;
use defmt::{info, println, warn};
use hal::{
    clocks::Clocks,
    delay_ms, delay_us,
    gpio::{Pin, PinMode, Port},
    pac::{QUADSPI, RCC},
    qspi::Qspi,
};
use shared::errors::WinbondFlashError;
use shared::winbond_flash::{WinbondInstruction, WinbondStatusReg};

pub const BYTES_PER_PAGE: usize = 2048;
pub const PAGES_PER_BLOCK: u32 = 64;

#[cfg(feature = "prototype")]
pub const BLOCKS_IN_FLASH: u32 = 512;
#[cfg(not(feature = "prototype"))]
pub const BLOCKS_IN_FLASH: u32 = 2048;

pub const FLASH_SIZE_BYTES: u32 = BLOCKS_IN_FLASH * PAGES_PER_BLOCK * BYTES_PER_PAGE as u32;

pub struct WinbondFlash {
    // TODO: Finish this
    clk_freq: u32,
    page_count: u16,
    regs: QUADSPI,
}

impl WinbondFlash {
    pub fn new(rcc: &mut RCC, regs: QUADSPI, clk_config: &Clocks) -> Self {
        println!("New Flash!");

        let clk_freq = clk_config.apb1();

        // Read page count currently stored in stm flash
        // let page_count = stm_flash.read(bank, page, offset, buf);
        // if(page_count != )

        // // Write initial page count to the stm flash
        // let page_count = 0;
        // stm_flash.unlock();
        // stm_flash.erase_write_page(0, 0, 0); //Write 0 to bank 0, page 0 change to be correct size
        // stm_flash.lock();

        let _sck = Pin::new(Port::A, 3, PinMode::Alt(10));
        let _cs = Pin::new(Port::A, 2, PinMode::Alt(10));
        let _io0 = Pin::new(Port::B, 1, PinMode::Alt(10));
        let _io1 = Pin::new(Port::B, 0, PinMode::Alt(10));
        let _io2 = Pin::new(Port::A, 7, PinMode::Alt(10));
        let _io3 = Pin::new(Port::A, 6, PinMode::Alt(10));

        // Enable QSPI clocks
        rcc.ahb3enr().modify(|_, w| w.qspien().set_bit());
        rcc.ahb3rstr().modify(|_, w| w.qspirst().set_bit());
        rcc.ahb3rstr().modify(|_, w| w.qspirst().clear_bit());

        // Disable the QUADSPI peripheral before configuring it
        regs.cr().write(|w| w.en().disabled());

        // Wait for BUSY to clear
        while regs.sr().read().busy().is_busy() {}

        // We don't setup the ccr register here, since it might have different configurations on each use

        // Set the flash size, which is ~~512Mbits~~ 2Gbits
        // The actual size is given by 2^(FSIZE + 1)
        let fsize = FLASH_SIZE_BYTES.ilog2() - 1;
        regs.dcr().modify(|_, w| w.fsize().set(fsize as u8));

        // Set the CLK speed
        regs.cr().modify(|_, w| w.prescaler().set(0)); // TODO: ensure correct prescaler 

        // Enable the QUADSPI peripheral
        regs.cr().modify(|_, w| w.en().enabled());

        let mut flash = Self {
            clk_freq,
            page_count: 0,
            regs,
        };

        flash.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::DeviceReset as u8)
        });
        while flash.regs.sr().read().tcf().is_not_complete() {}
        flash.regs.fcr().write(|w| w.ctcf().clear());

        delay_us(500, clk_freq);

        while flash.read_status_register(WinbondStatusReg::Three) & 1 != 0 {}

        flash.regs.dlr().write(|w| w.dl().set(0));
        flash.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::WriteStatusRegister as u8)
                .admode()
                .single_line()
                .adsize()
                .bit8()
                .dmode()
                .single_line()
        });

        flash
            .regs
            .ar()
            .write(|w| w.address().set((WinbondStatusReg::One as u8) as u32));
        flash.regs.dr8().write(|w| w.data().set(0));

        while flash.regs.sr().read().tcf().is_not_complete() {}
        flash.regs.fcr().write(|w| w.ctcf().clear());

        flash.regs.dlr().write(|w| w.dl().set(0));
        flash.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::WriteStatusRegister as u8)
                .admode()
                .single_line()
                .adsize()
                .bit8()
                .dmode()
                .single_line()
        });

        flash
            .regs
            .ar()
            .write(|w| w.address().set((WinbondStatusReg::Two as u8) as u32));
        flash.regs.dr8().write(|w| w.data().set(0b10001)); // Enable ECC and Quad IO

        while flash.regs.sr().read().tcf().is_not_complete() {}
        flash.regs.fcr().write(|w| w.ctcf().clear());

        flash
    }

    pub fn is_block_bad(&mut self, addr: u32) -> bool {
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::PageDataRead as u8)
                .admode()
                .single_line()
                .adsize()
                .bit24()
                .dmode()
                .no_data()
        });

        self.regs
            .ar()
            .write(|w| w.address().set((addr * 64) as u32));

        while self.regs.sr().read().tcf().is_not_complete() {}
        self.regs.fcr().write(|w| w.ctcf().clear());

        // NOTE: the winbond datasheet says a 5us delays is needed before issuing another command after Page Data Read, but sometimes we need more than that?
        delay_us(500, self.clk_freq);

        while self.read_status_register(WinbondStatusReg::Three) & 1 != 0 {}

        // We only need the first byte of data returned, though the flash chip would continue outputting up to 2048 bytes if we wanted
        self.regs.dlr().write(|w| w.dl().set(0));
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_read()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::FastReadQuadOutput as u8)
                .admode()
                .single_line()
                .adsize()
                .bit16()
                .dcyc()
                .set(8)
                .dmode()
                .four_lines()
        });

        self.regs.ar().write(|w| w.address().set(0));

        let mut data = [0u8; 1];
        for i in 0..1 {
            while self.regs.sr().read().flevel().bits() == 0 {}
            let word = self.regs.dr8().read().bits();
            data[i] = word;
        }

        while self.regs.sr().read().tcf().is_not_complete() {}

        if data[0] != 0xff {
            warn!("First byte: 0x{:x}", data[0]);
        }

        data[0] != 0xff
        // false
    }

    pub fn read_status_register(&mut self, r: WinbondStatusReg) -> u8 {
        // Protection (SR-1): Axh
        // Configuration (SR-2): Bxh
        // Status (SR-3):  Cxh
        // "accessed by Read Status Register and Write Status Register commands combined with 1-Byte Register Address respectively"
        self.regs.dlr().write(|w| w.dl().set(0));

        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_read()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::ReadStatusRegister as u8)
                .admode()
                .single_line()
                .adsize()
                .bit8()
                .dmode()
                .single_line()
        });

        self.regs.ar().write(|w| w.address().set((r as u8) as u32));

        while self.regs.sr().read().tcf().is_not_complete() {}
        self.regs.fcr().write(|w| w.ctcf().clear());

        let word = self.regs.dr8().read().bits(); // data register 8 bit access, read the bits 

        // NOTE: This seems to be required to stop the code from either hanging or reporting wrong values on a following read... no clue why.
        for _ in 0..32 {
            nop();
        }

        word
    }

    pub fn get_id(&mut self) -> [u8; 2] {
        self.regs.dlr().write(|w| w.dl().set(1));

        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_read()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::ReadJedecId as u8)
                .admode()
                .single_line()
                .adsize()
                .bit8()
                .dmode()
                .single_line()
        });

        self.regs.ar().write(|w| w.address().set(0));

        while self.regs.sr().read().tcf().is_not_complete() {}
        self.regs.fcr().write(|w| w.ctcf().clear());

        [self.regs.dr8().read().bits(), self.regs.dr8().read().bits()]
    }

    pub fn write_page(
        &mut self,
        data: [u8; BYTES_PER_PAGE],
        addr: u32,
    ) -> Result<(), WinbondFlashError> {
        // Write Enable command
        self.regs.fcr().write(|w| w.ctcf().clear());
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::WriteEnable as u8) //instruction sent to the external device
                .admode()
                .no_address()
                .dmode()
                .no_data()
        });

        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait 
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(1, self.clk_freq);

        // Quad load program data command- loads data onto 2,112 byte buffer
        self.regs.fcr().write(|w| w.ctcf().clear());
        self.regs.dlr().write(|w| w.dl().set(2047));
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write() // QUADSPI functional mode of operation
                .imode()
                .single_line() // instruction phase mode of operation
                .instruction()
                .set(WinbondInstruction::QuadLoadProgramData as u8) //instruction sent to the external device
                .admode()
                .single_line()
                .adsize()
                .bit16()
                .dmode()
                .four_lines() // data phase mode of operation
        });

        self.regs.ar().write(|w| w.address().set(0));
        for word in data {
            while self.regs.sr().read().flevel().bits() == 16 {}
            self.regs.dr8().write(|w| w.data().set(word));
        }

        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait 
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(1, self.clk_freq);

        // Program execute- transfers the data from the buffer to the designated page
        self.regs.fcr().write(|w| w.ctcf().clear());
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::ProgramExecute as u8) //instruction sent to the external device
                .admode()
                .single_line()
                .adsize()
                .bit24()
        });

        self.regs.ar().write(
            |w| w.address().set(addr), // .set(self.page_count as u32)
        );
        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait 
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(1, self.clk_freq);

        while self.read_status_register(WinbondStatusReg::Three) & 1 != 0 {}

        if self.read_status_register(WinbondStatusReg::Three) & 0b1000 != 0 {
            Err(WinbondFlashError::FailToWrite)
        } else {
            self.page_count += 1;
            Ok(())
        }
    }

    pub fn read_page(&mut self, addr: u32) -> [u8; 2048] {
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::PageDataRead as u8)
                .admode()
                .single_line()
                .adsize()
                .bit24()
                .dmode()
                .no_data()
        });

        self.regs.ar().write(|w| w.address().set(addr));

        while self.regs.sr().read().tcf().is_not_complete() {}
        self.regs.fcr().write(|w| w.ctcf().clear());

        // NOTE: the winbond datasheet says a 5us delays is needed before issuing another command after Page Data Read, but sometimes we need more than that?
        delay_us(500, self.clk_freq);

        while self.read_status_register(WinbondStatusReg::Three) & 1 != 0 {}

        self.regs.dlr().write(|w| w.dl().set(2047));
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_read()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::FastReadQuadOutput as u8)
                .admode()
                .single_line()
                .adsize()
                .bit16()
                .dcyc()
                .set(8)
                .dmode()
                .four_lines()
        });

        self.regs.ar().write(|w| w.address().set(0));

        let mut data = [0u8; 2048];
        for i in 0..2048 {
            while self.regs.sr().read().flevel().bits() == 0 {}
            let word = self.regs.dr8().read().bits();
            data[i] = word;
        }

        while self.regs.sr().read().tcf().is_not_complete() {}

        return data;
    }

    /// Erases the block corresponding to the given page
    pub fn erase_block(&mut self, addr: u32) -> Result<(), WinbondFlashError> {
        // Write Enable command
        // TODO: Add in error handling
        self.regs.fcr().write(|w| w.ctcf().clear());
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::WriteEnable as u8) //instruction sent to the external device
                .admode()
                .no_address()
                .dmode()
                .no_data()
        });

        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(1, self.clk_freq);

        // Erase Chip
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::BlockErase as u8)
                .admode()
                .single_line()
                .admode()
                .single_line()
                .adsize()
                .bit24()
                .dmode()
                .no_data()
        });

        self.regs.ar().write(|w| w.address().set(addr));

        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(500, self.clk_freq);

        while self.read_status_register(WinbondStatusReg::Three) & 1 != 0 {}

        if self.read_status_register(WinbondStatusReg::Three) & 0b100 != 0 {
            //TODO: Check right bit
            //self.page_count += 1;
            Err(WinbondFlashError::FailToErase)
        } else {
            Ok(())
        }
    }

    pub fn erase_chip(&mut self) -> Result<(), WinbondFlashError> {
        // Write Enable command
        // TODO: Add in error handling
        self.regs.fcr().write(|w| w.ctcf().clear());
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::WriteEnable as u8) //instruction sent to the external device
                .admode()
                .no_address()
                .dmode()
                .no_data()
        });

        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(1, self.clk_freq);

        // Erase Chip
        self.regs.ccr().write(|w| {
            w.fmode()
                .indirect_write()
                .imode()
                .single_line()
                .instruction()
                .set(WinbondInstruction::ChipErase as u8)
                .admode()
                .no_address()
                .dmode()
                .no_data()
        });

        while self.regs.sr().read().tcf().is_not_complete() {} // While the transfer complete flag is on, wait
        self.regs.fcr().write(|w| w.ctcf().clear());
        delay_us(500, self.clk_freq);

        while self.read_status_register(WinbondStatusReg::Three) & 1 != 0 {}

        if self.read_status_register(WinbondStatusReg::Three) & 0b100 != 0 {
            //TODO: Check right bit
            //self.page_count += 1;
            Err(WinbondFlashError::FailToErase)
        } else {
            Ok(())
        }
    }
}
