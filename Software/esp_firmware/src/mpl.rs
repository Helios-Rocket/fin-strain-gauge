use defmt::warn;
use esp_hal::{i2c::master::I2c, Blocking};

const I2C_ADDR: u8 = 0x60;

const WHO_AM_I_ADDR: u8 = 0x0C;

mod ctrl_reg1 {
    pub const ADDR: u8 = 0x26;
    pub mod alt {
        pub const SHIFT: u8 = 7;
    }
    pub mod os {
        pub const SHIFT: u8 = 3;
    }
    pub mod ost {
        pub const SHIFT: u8 = 1;
    }
}

mod ctrl_reg4 {
    pub const ADDR: u8 = 0x29;
    pub mod int_en_drdy {
        pub const SHIFT: u8 = 7;
    }
}

const CTRL_REG1_VAL: u8 = (0b1 << ctrl_reg1::alt::SHIFT) | (0b001 << ctrl_reg1::os::SHIFT);

pub struct Mpl<'a> {
    i2c: I2c<'a, Blocking>,
}

impl<'a> Mpl<'a> {
    pub fn new(i2c: I2c<'a, Blocking>) -> Self {
        let mut this = Self { i2c };

        let mut who_am_i = [0u8; 1];
        this.read_register(WHO_AM_I_ADDR, &mut who_am_i);
        if who_am_i[0] != 0xC4 {
            warn!(
                "Failed to initialize MPL3115A2 (who_am_i = {:x})",
                who_am_i[0]
            );
        }

        this.write_register(ctrl_reg4::ADDR, 0b1 << ctrl_reg4::int_en_drdy::SHIFT);
        this.init_meas();

        this
    }

    fn init_meas(&mut self) {
        self.write_register(
            ctrl_reg1::ADDR,
            CTRL_REG1_VAL | 0b1 << ctrl_reg1::ost::SHIFT,
        );
    }

    fn read_register(&mut self, addr: u8, buf: &mut [u8]) {
        self.i2c.write_read(I2C_ADDR, &[addr], buf).unwrap();
    }

    fn write_register(&mut self, addr: u8, value: u8) {
        self.i2c.write(I2C_ADDR, &[addr, value]).unwrap();
    }
}
