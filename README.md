# `ina230`

[![Crate][crate-image]][crate-link]
[![Docs][docs-image]][docs-link]
![MIT licensed][license-image]

Platform-agnostic Rust driver for the Texas Instruments INA230 current, voltage and power monitor with alert, based on the [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) traits.

The INA230 measures the voltage across a shunt resistor (±81.92 mV, 2.5 µV per bit) on the high or the low side, and the bus voltage (0 V to 36 V, 1.25 mV per bit). Once calibrated for its shunt, it also reports the current and the power. Its open-drain ALERT pin follows one limit and/or the end of each conversion. It has 16 I2C addresses, set by its A0 and A1 pins.

- Shunt voltage in nV or µV, bus voltage in µV or mV, current in µA or mA, power in µW or mW, all integers, and the raw registers.
- Calibration from the shunt resistance (µΩ) and either the maximum expected current or a chosen current LSB, with the system-level correction from a measured current; no floating point.
- Averaging (1 to 1024 samples), shunt and bus conversion times (140 µs to 8.244 ms), continuous or triggered conversions, power-down, reset.
- Alerts on shunt voltage, bus voltage, power or current limits in physical units, conversion ready, polarity, latch; the Alert Function, Conversion Ready and Math Overflow flags; the SMBus Alert Response.
- Blocking (`sync`, default) and `async` APIs from one implementation; `defmt` or `log` logging.

## Usage

```rust
use ina230::{address, AddressPin, Averaging, Calibration, ConversionTime, INA230};

// A1 tied to VS, A0 to GND: address 0x44.
let mut ina230 = INA230::with_address(i2c, address(AddressPin::Vs, AddressPin::Gnd))?;
ina230
    .set_averaging(Averaging::Avg16)?
    .set_shunt_conversion_time(ConversionTime::Us2116)?;
// 2 mΩ shunt, 15 A at most: 457.764 µA per bit.
ina230.set_calibration(Calibration::from_max_current(2_000, 15_000_000).unwrap())?;

let bus_uv = ina230.bus_voltage_uv()?;
let current_ua = ina230.current_ua()?;
let power_uw = ina230.power_uw()?;

// ALERT asserted while the current exceeds 12 A.
ina230.set_current_over_limit_alert(12_000_000)?;
```

A triggered conversion:

```rust
use ina230::Mode;

ina230.set_mode(Mode::ShuntBusTriggered)?; // starts the first conversion
let flags = ina230.wait_conversion(&mut delay)?;
let shunt_nv = ina230.shunt_voltage_nv()?;
ina230.trigger()?; // the next one
```

The `AsyncINA230` driver (feature `async`) has the same methods, to `.await`.

## Features

| Feature | Default | Effect |
|---------|---------|--------|
| `sync`  | yes | `INA230`, over `embedded_hal::i2c::I2c` |
| `async` | no  | `AsyncINA230`, over `embedded_hal_async::i2c::I2c` |
| `defmt` | no  | `defmt::Format` for the public types, register accesses logged with `defmt` |
| `log`   | no  | register accesses logged with `log` (not used when `defmt` is enabled too) |

At least one of `sync` and `async` is required, and both can be enabled together.

## Resources

- [INA230 product page][product-page]
- [INA230 datasheet][datasheet]

## License

Dual licensed under your choice of either of:

 - Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
   http://www.apache.org/licenses/LICENSE-2.0)
 - MIT license ([LICENSE-MIT](LICENSE-MIT) or
   http://opensource.org/licenses/MIT)

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.

[crate-image]: https://img.shields.io/crates/v/ina230.svg
[crate-link]: https://crates.io/crates/ina230
[docs-image]: https://docs.rs/ina230/badge.svg
[docs-link]: https://docs.rs/ina230/
[license-image]: https://img.shields.io/badge/license-Apache2.0/MIT-blue.svg
[product-page]: https://www.ti.com/product/INA230
[datasheet]: https://www.ti.com/lit/ds/symlink/ina230.pdf
