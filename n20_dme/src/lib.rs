//! Drop-in `no_std` Rust Infineon TriCore TC1797 DME Firmware (BMW N20B20O0 MEVD17.2.9).

#![no_std]

pub mod regs;
pub mod scu;
pub mod ports;
pub mod can;
pub mod asic;
pub mod crank;
pub mod actuators;
pub mod flexray;
pub mod ews4;
pub mod chassis;
pub mod mechatronics;
pub mod knock;
pub mod pcp2;
pub mod calmaps;
pub mod cy320;
pub mod obd_safety;
pub mod plausibility;
pub mod sensors;
pub mod control;
pub mod dsm;
pub mod uds;
pub mod uds_services;
pub mod adaptations;
pub mod thermal_transient;
pub mod variants;

use core::panic::PanicInfo;

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {}
}

/// Silicon hardware bring-up: SCU/WDT/STM, Ports P0..P16, MultiCAN, FlexRay ERAY,
/// CY320/CJ125/HDEV5 ASICs, GPTA0/1 silicon init, 60-2 crank sync, chassis/EWS4/mechatronics.
#[no_mangle]
pub extern "C" fn rust_hw_init() {
    scu::scu_stm_init();
    ports::ports_init();
    can::can_silicon_init();
    flexray::flexray_silicon_init();
    asic::ssc0_cy320_init();
    asic::ssc1_cj125_init();
    asic::msc0_hdev5_init();
    actuators::gpta_silicon_init();
    crank::rust_crank_reset();
    chassis::chassis_init();
    ews4::ews4_init();
    mechatronics::mechatronics_init();
    knock::fadc_silicon_init();
    knock::rust_knock_reset();
    pcp2::pcp2_silicon_init();
    cy320::rust_cy320_reset();
    obd_safety::rust_obd_safety_reset();
    plausibility::rust_plausibility_reset();
    uds_services::rust_uds_services_reset();
    adaptations::rust_adapt_reset();
    let _ = adaptations::rust_nvm_load();
    thermal_transient::rust_thermal_transient_reset();
    variants::rust_variant_reset();
}

/// Boot initialization (`0x800F7F3E`): initializes TC1797 silicon + ASICs, ADC0/1/2, DSM/DFES, GPTA.
#[no_mangle]
pub extern "C" fn rust_dme_cstart() {
    rust_hw_init();
    sensors::adc_hw_init();
    dsm::dsm_init();
    let _ = adaptations::rust_nvm_load();
    control::control_init();
}

/// Complete N20B20O0 closed-loop control step (`0x800F0000`) in pure `no_std` Rust.
#[no_mangle]
pub extern "C" fn rust_dme_cyclic_step() {
    let s = sensors::acquire_sensors();
    let step_cnt = control::run_control_step(&s);
    scu::wdt_service();
    let _ = asic::ssc0_cy320_service_watchdog(step_cnt);
}

/// Real TriCore UDS `0x22` handler (`0x800EF328`).
#[no_mangle]
pub extern "C" fn rust_dme_uds22_handler(cfg_ptr: u32, msg_ptr: u32) {
    uds::uds22_handler_impl(cfg_ptr, msg_ptr);
}

/// Real TriCore UDS `0x19 02 <mask>` handler (`0x800EFF02`).
#[no_mangle]
pub extern "C" fn rust_dme_uds19_handler(cfg_ptr: u32, msg_ptr: u32) {
    uds::uds19_handler_impl(cfg_ptr, msg_ptr);
}

/// Real TriCore DSM monitor entry (`0x80085E0E`).
#[no_mangle]
pub extern "C" fn rust_dme_dsm_report_check(
    dfc_id: u32,
    status: u32,
    fault_active: u32,
    debounce: u32,
) {
    dsm::dsm_report_check_impl(dfc_id, status, fault_active, debounce);
}
