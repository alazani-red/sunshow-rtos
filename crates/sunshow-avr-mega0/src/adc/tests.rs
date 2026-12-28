use super::*;
use registers::Reg;
use std::vec::Vec;

/// W1C、変換開始、結果読出しによる副作用を模擬する。実アドレスには触れない。
pub(super) struct Registers {
    bytes: [u8; 0x0617],
    writes: Vec<(Reg, u8)>,
    low_read: bool,
}

impl Registers {
    pub(super) unsafe fn new() -> Self {
        Self {
            bytes: [0; 0x0617],
            writes: Vec::new(),
            low_read: false,
        }
    }

    pub(super) fn enabled(&self) -> bool {
        self.bytes[0x0600] & 1 != 0
    }

    pub(super) fn read(&mut self, reg: Reg) -> u8 {
        match reg {
            ResL => {
                assert_ne!(self.bytes[0x060b] & 1, 0);
                self.low_read = true;
            }
            ResH => {
                assert!(self.low_read);
                self.low_read = false;
                self.bytes[0x060b] &= !1;
            }
            _ => {}
        }
        self.bytes[reg as usize]
    }

    pub(super) fn write(&mut self, reg: Reg, value: u8) {
        self.writes.push((reg, value));
        if reg == IntFlags {
            self.bytes[0x060b] &= !value;
            return;
        }
        if reg == CtrlA && value & 1 == 0 {
            self.bytes[0x0608] = 0;
        }
        self.bytes[reg as usize] = value;
    }

    fn complete(&mut self, value: u16) {
        assert_eq!(self.bytes[0x0608], 1);
        self.bytes[0x0608] = 0;
        self.bytes[0x060b] |= 1;
        [self.bytes[0x0610], self.bytes[0x0611]] = value.to_le_bytes();
    }
}

const CONFIG: Config = Config {
    clk_per_hz: 5_000_000,
    vdd_mv: 3300,
    reference: Reference::V2_5,
    prescaler: Prescaler::Div8,
    sample_len: 28,
};

fn adc() -> Mega0Adc {
    // SAFETY: テスト専用の独立した模擬レジスタを使用する。
    unsafe { Mega0Adc::init(CONFIG) }.unwrap()
}

#[test]
fn configure_only_while_disabled_and_preserve_comparator() {
    let mut a = adc();
    a.io.bytes[0xa0] = 0x47;
    a.io.bytes[0x0601..=0x0605].fill(0xff);
    a.io.bytes[0x0609..=0x060b].fill(0xff);
    a.configure(CONFIG).unwrap();
    assert_eq!(a.io.bytes[0xa0], 0x27);
    assert_eq!(&a.io.bytes[0x0600..=0x0605], &[0, 0, 0x42, 0x80, 0, 28]);
    assert_eq!(&a.io.bytes[0x0609..=0x060b], &[0, 0, 0xfe]);
    assert_eq!(a.io.bytes[0x0616], 1);
    assert!(!a.is_enabled());
    assert_eq!(a.start(0, 0, 4), Err(HalError::InvalidConfig));
    a.enable();
    assert_eq!(a.io.bytes[0x0600], 1);
    a.io.writes.clear();
    assert_eq!(a.configure(CONFIG), Err(HalError::BusBusy));
    assert!(a.io.writes.is_empty());
    a.disable();
    a.io.bytes[0x0608] = 1;
    a.io.writes.clear();
    assert_eq!(a.configure(CONFIG), Err(HalError::BusBusy));
    assert!(a.io.writes.is_empty());
}

#[test]
fn references_supply_limits_and_capacitance() {
    let mut a = adc();
    for (reference, code, min_mv) in [
        (Reference::V0_55, 0, 1800),
        (Reference::V1_1, 1, 1800),
        (Reference::V2_5, 2, 3000),
        (Reference::V4_3, 3, 4800),
        (Reference::V1_5, 4, 2000),
    ] {
        let c = Config {
            reference,
            clk_per_hz: 1_600_000,
            vdd_mv: min_mv,
            ..CONFIG
        };
        a.configure(c).unwrap();
        assert_eq!(a.io.bytes[0xa0], code << 4);
        assert_eq!(a.io.bytes[0x0602], if code == 0 { 2 } else { 0x42 });
        a.io.writes.clear();
        for vdd_mv in [min_mv - 1, 5501] {
            assert_eq!(
                a.configure(Config { vdd_mv, ..c }),
                Err(HalError::InvalidConfig)
            );
        }
        assert!(a.io.writes.is_empty());
    }
}

#[test]
fn validate_clock_before_writing_without_rounding() {
    let mut a = adc();
    for (reference, min, max) in [
        (Reference::V0_55, 800_000, 2_080_000),
        (Reference::V2_5, 1_600_000, 12_000_000),
    ] {
        let c = Config {
            reference,
            vdd_mv: 5000,
            ..CONFIG
        };
        for (clk_per_hz, sample_len) in [(min, 0), (max, 31)] {
            a.configure(Config {
                clk_per_hz,
                sample_len,
                ..c
            })
            .unwrap();
            assert_eq!(a.io.bytes[0x0605], sample_len);
        }
        a.io.writes.clear();
        for clk_per_hz in [0, min - 1, max + 1, u32::MAX] {
            assert_eq!(
                a.configure(Config { clk_per_hz, ..c }),
                Err(HalError::InvalidConfig)
            );
        }
        assert_eq!(
            a.configure(Config {
                sample_len: 32,
                ..c
            }),
            Err(HalError::InvalidConfig)
        );
        assert!(a.io.writes.is_empty());
    }
}

#[test]
fn multiplexer_start_order_stale_flags_and_unread_sample() {
    let mut a = adc();
    a.enable();
    for (channel, raw) in [(0, 0), (1, 0x02a5), (15, 1023)] {
        a.io.bytes[0x060b] = 3;
        a.io.writes.clear();
        a.start(channel, 1, 5).unwrap();
        assert_eq!(
            a.io.writes,
            [(MuxPos, channel), (IntFlags, 1), (Command, 1)]
        );
        assert_eq!(a.io.bytes[0x0606], channel);
        assert_eq!(a.poll(2), Ok(None));
        assert_eq!(a.start(5, 2, 5), Err(HalError::BusBusy));
        a.io.complete(raw);
        assert_eq!(a.start(6, 3, 5), Err(HalError::BusBusy));
        assert_eq!(a.io.writes.len(), 3);
        assert_eq!(a.poll(6), Ok(Some(raw)));
        assert_eq!(a.io.bytes[0x060b], 2);
        assert_eq!(a.poll(6), Err(HalError::InvalidConfig));
    }
}

#[test]
fn invalid_start_and_hardware_busy_do_not_touch_mux() {
    let mut a = adc();
    a.enable();
    a.io.writes.clear();
    for (channel, timeout) in [(16, 2), (255, 2), (0, 0), (1, 32768)] {
        assert_eq!(a.start(channel, 0, timeout), Err(HalError::InvalidConfig));
    }
    a.io.bytes[0x0608] = 1;
    assert_eq!(a.start(0, 0, 2), Err(HalError::BusBusy));
    assert!(a.io.writes.is_empty());
}

#[test]
fn timeout_wrap_disable_and_restart() {
    let mut a = adc();
    a.enable();
    a.start(3, 65534, 4).unwrap();
    assert_eq!(a.poll(1), Ok(None));
    assert_eq!(a.poll(2), Err(HalError::Timeout));
    assert!(!a.is_enabled());
    assert_eq!(a.poll(3), Err(HalError::InvalidConfig));
    a.enable();
    a.start(1, 3, 32767).unwrap();
    assert_eq!(a.poll(4), Ok(None));
    a.disable();
    assert_eq!(a.poll(5), Err(HalError::InvalidConfig));
    a.enable();
    a.start(1, 5, 1).unwrap();
    a.io.complete(123);
    assert_eq!(a.poll(9), Ok(Some(123)));
}

#[test]
fn invalid_result_or_lost_enable_is_a_fault() {
    let mut a = adc();
    a.enable();
    a.start(0, 0, 2).unwrap();
    a.io.complete(1024);
    assert_eq!(a.poll(1), Err(HalError::HardwareFault));
    assert!(!a.is_enabled());
    a.enable();
    a.start(1, 1, 2).unwrap();
    a.io.bytes[0x0600] = 0;
    assert_eq!(a.poll(2), Err(HalError::HardwareFault));
}

#[test]
fn prescaler_encoding_and_supply_speed_limits() {
    let mut a = adc();
    for (prescaler, hz, code) in [
        (Prescaler::Div2, 2_000_000, 0),
        (Prescaler::Div4, 4_000_000, 1),
        (Prescaler::Div8, 5_000_000, 2),
        (Prescaler::Div16, 10_000_000, 3),
        (Prescaler::Div32, 20_000_000, 4),
        (Prescaler::Div64, 20_000_000, 5),
    ] {
        a.configure(Config {
            prescaler,
            clk_per_hz: hz,
            vdd_mv: 5000,
            ..CONFIG
        })
        .unwrap();
        assert_eq!(a.io.bytes[0x0602], 0x40 | code);
    }
    let c = Config {
        reference: Reference::V0_55,
        prescaler: Prescaler::Div128,
        clk_per_hz: 20_000_000,
        vdd_mv: 4500,
        ..CONFIG
    };
    a.configure(c).unwrap();
    assert_eq!(a.io.bytes[0x0602], 6);
    assert_eq!(
        a.configure(Config {
            prescaler: Prescaler::Div256,
            ..c
        }),
        Err(HalError::InvalidConfig)
    );
    assert_eq!(
        a.configure(Config { vdd_mv: 4499, ..c }),
        Err(HalError::InvalidConfig)
    );
    assert_eq!(
        a.configure(Config {
            clk_per_hz: 20_000_001,
            ..c
        }),
        Err(HalError::InvalidConfig)
    );
}

#[test]
fn non_blocking_adc_trait_drives_single_conversion() {
    use sunshow_hal::NonBlockingAdc;

    fn sample_via_trait<A: NonBlockingAdc<Channel = u8>>(adc: &mut A) -> u16 {
        assert_eq!(adc.resolution_bits(), 10);
        adc.start_conversion(3, 10, 5).unwrap();
        adc.poll_conversion(11).unwrap().unwrap()
    }

    let mut a = adc();
    a.enable();
    a.start_conversion(3, 10, 5).unwrap();
    assert_eq!(a.poll_conversion(10), Ok(None));
    a.io.complete(512);
    assert_eq!(a.poll_conversion(11), Ok(Some(512)));
    assert_eq!(a.resolution_bits(), 10);

    // ジェネリック関数経由での利用確認（再開始＋即時完了）
    a.start_conversion(3, 10, 5).unwrap();
    a.io.complete(777);
    assert_eq!(a.poll_conversion(11), Ok(Some(777)));
    let _ = sample_via_trait::<Mega0Adc>;
}

#[test]
fn analog_pin_disables_digital_input_and_pullup_only_on_target() {
    let mut port = PortRegs::zeroed();
    port.pinctrl = [0x8b; 8]; // INVEN、PULLUPEN、FALLING
    // SAFETY: ローカルの模擬 PORT を排他使用する。
    unsafe { configure_input_pin_at(&raw mut port, 7) }.unwrap();
    assert_eq!(port.dirclr, 0x80);
    assert_eq!(port.pinctrl[..7], [0x8b; 7]);
    assert_eq!(port.pinctrl[7], 0x84);
    assert_eq!(port.intflags, 0);

    // SAFETY: 番号の検証も同一の模擬 PORT で行う。
    let invalid = unsafe { configure_input_pin_at(&raw mut port, 8) };
    assert_eq!(invalid, Err(HalError::InvalidConfig));
    assert_eq!(port.dirclr, 0x80);
    assert_eq!(port.pinctrl[7], 0x84);
}
