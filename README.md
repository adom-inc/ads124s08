# ADS124S08

A `#![no_std]`, async Rust driver for the TI [ADS124S08](https://www.ti.com/product/ADS124S08) 24-bit delta-sigma ADC, generic over `embedded-hal` 1.0 and `embedded-hal-async`.

- Single-shot conversions only: each conversion starts after the input mux is set.
- Nothing panics: every bus and pin operation returns a `Result`.
- Register encoders are `const fn`, so a board's whole ADC configuration can be a compile-time constant.
- The register map models the fields used by the UV cure controller (`workcell/firmware/devices/uv-cure`); other fields are written as their reset defaults.

## Cargo Features

All features are disabled by default.

- `defmt` - Implements `defmt::Format` for the public types so they can be printed using `defmt::info!()` and relatives
