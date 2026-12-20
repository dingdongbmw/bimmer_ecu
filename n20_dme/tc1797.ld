/* Infineon TriCore TC1797 Drop-In Bosch MEVD17.2.9 Flash & DSPR Linker Script */

ENTRY(stub_cstart_entry)

MEMORY
{
    PFLASH (rx) : ORIGIN = 0x80000000, LENGTH = 4M
    PSPR   (rwx): ORIGIN = 0xC0000000, LENGTH = 64K
    DSPR   (rw) : ORIGIN = 0xD0019000, LENGTH = 6K
}

SECTIONS
{
    /* SWE BTLD SGBMID at exact Bosch address 0x8000FD00 (btld_000018ff compat identity) */
    .swe_btld 0x8000FD00 : {
        KEEP(*(.swe_btld))
    } > PFLASH

    /* Main Rust/C code & rodata strictly inside swfl_00001bc9 (0x80020200..0x80042307).
     * 0x80020000..0x800201FF (512 B) is reserved for the native Bosch MEVD17.2.9 ASW0 (0x40)
     * block header + sub-block table + entry_ptr (0x800200A0 -> 0x800F7F3E cstart). */
    .text 0x80020200 : {
        *(.text*)
    } > PFLASH

    .rodata : {
        *(.rodata*)
    } > PFLASH

    /* MultiCAN MO descriptor table (0x80042308) & CAN ID array (0x80042E90) */
    .multican_mo 0x80042308 : {
        KEEP(*(.multican_mo))
    } > PFLASH

    .multican_ids 0x80042E90 : {
        KEEP(*(.multican_ids))
    } > PFLASH

    /* Exact Bosch MEVD17.2.9 flash entrypoints (4-byte TriCore `ja` jump stubs) */
    .stub_dsm_report 0x80085E0E : {
        KEEP(*(.stub_dsm_report))
    } > PFLASH

    .stub_uds22 0x800EF328 : {
        KEEP(*(.stub_uds22))
    } > PFLASH

    .stub_uds19 0x800EFF02 : {
        KEEP(*(.stub_uds19))
    } > PFLASH

    .stub_cyclic 0x800F0000 : {
        KEEP(*(.stub_cyclic))
    } > PFLASH

    .stub_cstart 0x800F7F3E : {
        KEEP(*(.stub_cstart))
    } > PFLASH

    /* SGBD index (0xF150) at 0x801CF949 */
    .sgbd_idx 0x801CF949 : {
        KEEP(*(.sgbd_idx))
    } > PFLASH

    /* SWE SWFL CAL SGBMID at 0x801FFD00 */
    .swe_swfl_cal 0x801FFD00 : {
        KEEP(*(.swe_swfl_cal))
    } > PFLASH

    /* SWE SWFL PROG SGBMID at 0x803FFD00 */
    .swe_swfl_prog 0x803FFD00 : {
        KEEP(*(.swe_swfl_prog))
    } > PFLASH

    /* Runtime data/BSS in safe DSPR window (0xD0019000..0xD001A7FF), initialized by rust_dme_cstart() */
    .data (NOLOAD) : {
        *(.data*)
    } > DSPR

    .bss (NOLOAD) : {
        *(.bss*)
        *(COMMON)
    } > DSPR
}
