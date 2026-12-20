#!/usr/bin/env python3
"""Generate 7 publication-grade vector SVG architecture & waveform oscillograms for bimmer_ecu/n20_dme."""

from __future__ import annotations

import math
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "docs/images"


def svg_wrap(w: int, h: int, title: str, subtitle: str, body: str) -> str:
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" '
        f'font-family="monospace, sans-serif">\n'
        f'<rect width="{w}" height="{h}" fill="#0f172a"/>\n'
        f'<rect x="0" y="0" width="{w}" height="52" fill="#1e293b"/>\n'
        f'<text x="18" y="24" fill="#f8fafc" font-size="16" font-weight="bold">{title}</text>\n'
        f'<text x="18" y="42" fill="#94a3b8" font-size="11">{subtitle}</text>\n'
        f'{body}\n</svg>\n'
    )


def grid(x0: int, y0: int, gw: int, gh: int, nx: int = 10, ny: int = 4) -> str:
    parts = [f'<rect x="{x0}" y="{y0}" width="{gw}" height="{gh}" fill="#020617" stroke="#334155" stroke-width="1.5"/>']
    for i in range(1, nx):
        x = x0 + gw * i / nx
        parts.append(f'<line x1="{x:.1f}" y1="{y0}" x2="{x:.1f}" y2="{y0+gh}" stroke="#1e293b" stroke-dasharray="3,3"/>')
    for j in range(1, ny):
        y = y0 + gh * j / ny
        parts.append(f'<line x1="{x0}" y1="{y:.1f}" x2="{x0+gw}" y2="{y:.1f}" stroke="#1e293b" stroke-dasharray="3,3"/>')
    return "\n".join(parts)


def gen_01_tc1797_arch() -> None:
    body = """
    <rect x="20" y="70" width="410" height="170" rx="6" fill="#1e293b" stroke="#38bdf8" stroke-width="2"/>
    <text x="35" y="95" fill="#38bdf8" font-size="14" font-weight="bold">TriCore 1.3.1 Main CPU (180 MHz, 32-bit LE)</text>
    <text x="35" y="116" fill="#e2e8f0" font-size="11">• Dual-pipeline Superscalar (A0-A15 addr, D0-D15 data)</text>
    <text x="35" y="134" fill="#e2e8f0" font-size="11">• Hardware Context Save Areas (CSA) @ SAFE_CSA_BASE=0xD001D000</text>
    <text x="35" y="152" fill="#e2e8f0" font-size="11">• BIV=0x8007B000 (Interrupt Vector) | BTV (Trap Vector)</text>
    <text x="35" y="170" fill="#e2e8f0" font-size="11">• ENDINIT Watchdog (SCU_WDTCON0/1 @ 0xF0000520)</text>
    <text x="35" y="192" fill="#fbbf24" font-size="11">• Runs 2ms cyclic_step() + UDS 0x22/0x19/0x2F/0x31 + DSM</text>
    <text x="35" y="210" fill="#34d399" font-size="11">• Rust ELF: 60,855 B strictly inside swfl_00001bc9</text>

    <rect x="450" y="70" width="430" height="170" rx="6" fill="#1e293b" stroke="#a78bfa" stroke-width="2"/>
    <text x="465" y="95" fill="#a78bfa" font-size="14" font-weight="bold">PCP2 Coprocessor + GPTA0/1/LTCA2 Timers</text>
    <text x="465" y="116" fill="#e2e8f0" font-size="11">• CMEM @ 0xF0060000 (128x16-bit microcode, CRC=0xDABE0327)</text>
    <text x="465" y="134" fill="#e2e8f0" font-size="11">• PRAM @ 0xF0050000 (Ch0-Ch3 contexts &amp; mailboxes)</text>
    <text x="465" y="152" fill="#e2e8f0" font-size="11">• 9x GPTA/LTCA2 TOS=1 Service Request Nodes (SRNs)</text>
    <text x="465" y="170" fill="#e2e8f0" font-size="11">• Microsecond-accurate 60-2 crank tooth capture</text>
    <text x="465" y="192" fill="#fbbf24" font-size="11">• Schedules 1P/2P/3P DI injection &amp; <=4500us ignition dwell</text>

    <rect x="20" y="260" width="860" height="190" rx="6" fill="#1e293b" stroke="#34d399" stroke-width="2"/>
    <text x="35" y="285" fill="#34d399" font-size="14" font-weight="bold">TC1797 Physical Address &amp; Memory Map (MEVD17.2.9)</text>
    <rect x="35" y="300" width="195" height="62" fill="#0f172a" stroke="#38bdf8"/>
    <text x="45" y="320" fill="#38bdf8" font-size="11" font-weight="bold">PFLASH (4 MB)</text>
    <text x="45" y="336" fill="#cbd5e1" font-size="10">0x80000000..0x803FFFFF</text>
    <text x="45" y="352" fill="#94a3b8" font-size="10">BTLD+OTP | ASW0/1 | CAL</text>

    <rect x="245" y="300" width="195" height="62" fill="#0f172a" stroke="#fbbf24"/>
    <text x="255" y="320" fill="#fbbf24" font-size="11" font-weight="bold">DSPR SRAM (128 KB)</text>
    <text x="255" y="336" fill="#cbd5e1" font-size="10">0xD0000000..0xD001FFFF</text>
    <text x="255" y="352" fill="#94a3b8" font-size="10">Structs &lt;0xD001D000 | CSA</text>

    <rect x="455" y="300" width="195" height="62" fill="#0f172a" stroke="#f472b6"/>
    <text x="465" y="320" fill="#f472b6" font-size="11" font-weight="bold">DFLASH NVM (64 KB)</text>
    <text x="465" y="336" fill="#cbd5e1" font-size="10">0xAF000000..0xAF00FFFF</text>
    <text x="465" y="352" fill="#94a3b8" font-size="10">ISN + NVM1 Adaptations</text>

    <rect x="665" y="300" width="200" height="62" fill="#0f172a" stroke="#a78bfa"/>
    <text x="675" y="320" fill="#a78bfa" font-size="11" font-weight="bold">SFR / MMIO Peripherals</text>
    <text x="675" y="336" fill="#cbd5e1" font-size="10">0xF0000000..0xF030FFFF</text>
    <text x="675" y="352" fill="#94a3b8" font-size="10">SCU, CAN, ERAY, FADC, P0-16</text>

    <text x="35" y="395" fill="#e2e8f0" font-size="11">Peripherals: MultiCAN (PT-CAN/PT-CAN2 500kbps, 101 MOs) | FlexRay ERAY (0xF0010000, 80MHz, 62 MBs, Slot 103 EWS4)</text>
    <text x="35" y="415" fill="#e2e8f0" font-size="11">Analog/ASIC: ADC0/1/2 (12-bit 0-5V) | FADC (0xF0100400 Knock DSP) | SSC0 (CY320/CJ125 SPI) | MSC0 (HDEV5 DI ASIC)</text>
    <text x="35" y="435" fill="#94a3b8" font-size="10">Note: 0xA0000000..0xA03FFFFF is the uncached mirror of PFLASH 0x80000000..0x803FFFFF.</text>
    """
    (OUT / "01_tc1797_architecture_and_memory_map.svg").write_text(
        svg_wrap(900, 470, "Infineon TriCore TC1797 — MEVD17.2.9 Architecture & Memory Map",
                 "180 MHz Superscalar MCU + PCP2 Coprocessor + 4 MB PFLASH + 128 KB DSPR + 64 KB DFLASH", body),
        encoding="utf-8",
    )


def gen_02_crank_cam() -> None:
    g1 = grid(60, 75, 800, 140)
    # 60-2 crank teeth over 720 deg CA (2 revolutions, 2 missing-tooth gaps at 360 and 720)
    pts_ckp = []
    for i in range(800):
        deg = (i / 800.0) * 720.0
        rev_deg = deg % 360.0
        tooth = int(rev_deg / 6.0)
        in_gap = tooth >= 58
        hi = (not in_gap) and ((rev_deg % 6.0) < 3.0)
        y = 100 if hi else 190
        pts_ckp.append(f"{60+i},{y}")
    # 4-window intake cam (uneven windows over 720 deg for quick 720-deg phase sync)
    g2 = grid(60, 245, 800, 120)
    windows = [(40, 160), (220, 270), (390, 520), (590, 640)]
    pts_cmp = []
    for i in range(800):
        deg = (i / 800.0) * 720.0
        hi = any(a <= deg <= b for a, b in windows)
        y = 270 if hi else 340
        pts_cmp.append(f"{60+i},{y}")
    body = (
        g1 + g2
        + f'<polyline fill="none" stroke="#38bdf8" stroke-width="1.8" points="{" ".join(pts_ckp)}"/>'
        + f'<polyline fill="none" stroke="#34d399" stroke-width="2.2" points="{" ".join(pts_cmp)}"/>'
        + '<text x="68" y="92" fill="#38bdf8" font-size="11" font-weight="bold">CH1: CKP 60-2 Hall (0-5V) — 6°/tooth, 2-tooth gap @ 354° &amp; 714° CA (TDC Cyl1 = +114° after gap)</text>'
        + '<text x="68" y="262" fill="#34d399" font-size="11" font-weight="bold">CH2: Intake CMP 4-Window Hall (0-5V) — Asymmetric windows disambiguate 0..360° vs 360..720°</text>'
        + '<text x="60" y="390" fill="#fbbf24" font-size="11">Firing Order: 1 - 3 - 4 - 2 (180° CA spacing) | At 760 RPM idle: 1 tooth = 1.316 ms | At 6500 RPM: 1 tooth = 153.8 µs</text>'
    )
    (OUT / "02_crank_60_2_and_cam_waveforms.svg").write_text(
        svg_wrap(900, 415, "N20B20O0 Timing Inputs — 60-2 Crankshaft & 4-Window Camshaft Waveforms",
                 "720° Crank-Angle 4-Stroke Cycle Sync (src/crank.rs & GPTA0 Tooth Capture)", body),
        encoding="utf-8",
    )


def gen_03_hdev5_injector() -> None:
    g1 = grid(60, 75, 800, 145)
    g2 = grid(60, 245, 800, 145)
    # Time axis 0..2.5 ms: t=0.3ms boost 65V (0.25ms), then 12V PWM hold until 1.8ms, then -65V flyback clamp
    v_pts, i_pts = [], []
    for x in range(800):
        t = (x / 800.0) * 2.5
        if t < 0.30:
            v, curr = 0.0, 0.0
        elif t < 0.55:
            v = 65.0
            curr = 12.0 * ((t - 0.30) / 0.25)
        elif t < 0.70:
            v = 0.0
            curr = 12.0 - 7.5 * ((t - 0.55) / 0.15)
        elif t < 1.80:
            v = 14.0 if (int(t * 40) % 2 == 0) else 0.0
            curr = 4.5 + 0.5 * math.sin(t * 120.0)
        elif t < 1.92:
            v = -45.0 * (1.0 - (t - 1.80) / 0.12)
            curr = 4.5 * (1.0 - (t - 1.80) / 0.12)
        else:
            v, curr = 0.0, 0.0
        yv = 175 - (v / 70.0) * 85
        yi = 375 - (curr / 14.0) * 115
        v_pts.append(f"{60+x},{yv:.1f}")
        i_pts.append(f"{60+x},{yi:.1f}")
    body = (
        g1 + g2
        + f'<polyline fill="none" stroke="#f59e0b" stroke-width="2" points="{" ".join(v_pts)}"/>'
        + f'<polyline fill="none" stroke="#38bdf8" stroke-width="2.2" points="{" ".join(i_pts)}"/>'
        + '<text x="68" y="92" fill="#f59e0b" font-size="11" font-weight="bold">CH1: HDEV5 Injector High-Side Voltage (+65V DC-DC Boost -> 14V Hold PWM -> -45V Flyback Clamp)</text>'
        + '<text x="68" y="262" fill="#38bdf8" font-size="11" font-weight="bold">CH2: Solenoid Current (12A Peak Pull-In in 250µs -> 4.5A Hold -> Fast 120µs Shutoff)</text>'
        + '<text x="60" y="410" fill="#cbd5e1" font-size="11">Rail Pressure: 50-200 bar (5-20 MPa) | Split Injection: 1P (WOT), 2P (Part Load), 3P (Cold Cat-Heat)</text>'
    )
    (OUT / "03_hdev5_di_injector_peak_and_hold.svg").write_text(
        svg_wrap(900, 425, "Bosch HDEV5 Direct Injector — 65V Peak-and-Hold Output Waveforms",
                 "Driven by TC1797 MSC0 + Power-Stage ASIC (src/actuators.rs & src/pcp2.rs)", body),
        encoding="utf-8",
    )


def gen_04_coil_knock() -> None:
    g1 = grid(60, 75, 800, 140)
    g2 = grid(60, 245, 800, 140)
    c_pts, k_pts = [], []
    for x in range(800):
        t = (x / 800.0) * 8.0  # ms
        # Dwell 1.0..3.6 ms (2.6 ms), spark at 3.6 ms
        if 1.0 <= t <= 3.6:
            i_coil = 9.5 * (1.0 - math.exp(-(t - 1.0) / 1.1))
        else:
            i_coil = 0.0
        # Knock window 4.2..6.5 ms: 6.5 kHz damped burst
        if 4.4 <= t <= 6.2:
            env = math.exp(-(t - 4.4) * 1.9)
            kv = 1.6 * env * math.sin(2 * math.pi * 6.5 * (t - 4.4))
        else:
            kv = 0.08 * math.sin(2 * math.pi * 3.1 * t)
        c_pts.append(f"{60+x},{200 - (i_coil/11.0)*110:.1f}")
        k_pts.append(f"{60+x},{315 - kv*42:.1f}")
    body = (
        g1 + g2
        + '<rect x="500" y="245" width="220" height="140" fill="#ef4444" fill-opacity="0.14"/>'
        + f'<polyline fill="none" stroke="#f43f5e" stroke-width="2.2" points="{" ".join(c_pts)}"/>'
        + f'<polyline fill="none" stroke="#a78bfa" stroke-width="1.8" points="{" ".join(k_pts)}"/>'
        + '<text x="68" y="92" fill="#f43f5e" font-size="11" font-weight="bold">CH1: Smart Ignition Coil Primary Current (Dwell 2.6 ms @ 14V, Hard Safety Clamp <= 4.5 ms)</text>'
        + '<text x="68" y="262" fill="#a78bfa" font-size="11" font-weight="bold">CH2: Piezo Knock Sensor Bandpass (6.5 kHz) — Red Shaded = FADC Crank Window (5°..65° ATDC)</text>'
        + '<text x="60" y="405" fill="#fbbf24" font-size="11">FADC 0xF0100400 (src/knock.rs): Per-cyl EMA noise floor -> +1.5°/+3.0° retard (max 12°) -> EWG 0% boost cut >=9°</text>'
    )
    (OUT / "04_ignition_coil_dwell_and_knock_fadc.svg").write_text(
        svg_wrap(900, 420, "Ignition Coil Dwell & TC1797 FADC Knock Window Waveforms",
                 "Smart Coil IGBT Primary Ramp + 6.5 kHz Piezo Knock Resonance Detection", body),
        encoding="utf-8",
    )


def gen_05_vvt_vanos_ewg() -> None:
    g1 = grid(60, 75, 800, 140)
    g2 = grid(60, 245, 800, 140)
    u_pts, v_pts, w_pts, pwm_pts = [], [], [], []
    for x in range(800):
        t = (x / 800.0) * 10.0
        u = math.sin(2 * math.pi * 0.4 * t)
        v = math.sin(2 * math.pi * 0.4 * t - 2 * math.pi / 3)
        w = math.sin(2 * math.pi * 0.4 * t - 4 * math.pi / 3)
        u_pts.append(f"{60+x},{145 - u*48:.1f}")
        v_pts.append(f"{60+x},{145 - v*48:.1f}")
        w_pts.append(f"{60+x},{145 - w*48:.1f}")
        hi = ((t * 3.0) % 1.0) < 0.62
        pwm_pts.append(f"{60+x},{270 if hi else 360}")
    body = (
        g1 + g2
        + f'<polyline fill="none" stroke="#38bdf8" stroke-width="2" points="{" ".join(u_pts)}"/>'
        + f'<polyline fill="none" stroke="#34d399" stroke-width="2" points="{" ".join(v_pts)}"/>'
        + f'<polyline fill="none" stroke="#f59e0b" stroke-width="2" points="{" ".join(w_pts)}"/>'
        + f'<polyline fill="none" stroke="#f472b6" stroke-width="2" points="{" ".join(pwm_pts)}"/>'
        + '<text x="68" y="92" fill="#e2e8f0" font-size="11" font-weight="bold">CH1: Valvetronic III 3-Phase BLDC Motor Currents U/V/W (±35A peak, 0.3..9.9mm lift, 5-Hall feedback)</text>'
        + '<text x="68" y="262" fill="#f472b6" font-size="11" font-weight="bold">CH2: VANOS Oil-Control Solenoid PWM (300 Hz, 62% duty -> 0.65A hold, -70°..+55° phaser range)</text>'
        + '<text x="60" y="405" fill="#cbd5e1" font-size="11">EWG &amp; DK Throttle: 1 kHz H-Bridge PWM with dual opposing 0.5-4.5V Hall/Potentiometer position feedback</text>'
    )
    (OUT / "05_valvetronic_bldc_and_vanos_ewg_pwm.svg").write_text(
        svg_wrap(900, 420, "Mechatronic Outputs — Valvetronic III BLDC, VANOS & EWG PWM",
                 "Closed-Loop Air-Path & Valve-Lift Actuators (src/mechatronics.rs)", body),
        encoding="utf-8",
    )


def gen_06_sensors_cy320() -> None:
    g1 = grid(60, 75, 380, 150, nx=5, ny=4)
    g2 = grid(480, 75, 380, 150, nx=5, ny=4)
    ntc_pts, map_pts = [], []
    for i in range(380):
        frac = i / 380.0
        # NTC voltage drops exponentially with temperature (-40..140 C)
        v_ntc = 4.7 * math.exp(-2.6 * frac) + 0.15
        v_map = 0.5 + 4.0 * frac
        ntc_pts.append(f"{60+i},{215 - (v_ntc/5.0)*130:.1f}")
        map_pts.append(f"{480+i},{215 - (v_map/5.0)*130:.1f}")
    body = (
        g1 + g2
        + f'<polyline fill="none" stroke="#38bdf8" stroke-width="2.4" points="{" ".join(ntc_pts)}"/>'
        + f'<polyline fill="none" stroke="#34d399" stroke-width="2.4" points="{" ".join(map_pts)}"/>'
        + '<text x="68" y="92" fill="#38bdf8" font-size="11" font-weight="bold">NTC Thermistor (ECT/IAT/Oil): 0.25-4.75V</text>'
        + '<text x="488" y="92" fill="#34d399" font-size="11" font-weight="bold">Linear Ratiometric (MAP/TMAP/Rail): 0.5-4.5V</text>'
        + '<rect x="60" y="250" width="800" height="140" rx="6" fill="#1e293b" stroke="#f59e0b" stroke-width="1.8"/>'
        + '<text x="76" y="274" fill="#f59e0b" font-size="13" font-weight="bold">Bosch CY320 / R2S2 Power &amp; Safety ASIC — 16x4 SPI Q&amp;A Watchdog (SSC0_TB 0xF0100120)</text>'
        + '<text x="76" y="298" fill="#e2e8f0" font-size="11">1. CY320 sends 4-bit Question Seed (0..15) over SPI0 every 10 ms</text>'
        + '<text x="76" y="318" fill="#e2e8f0" font-size="11">2. TC1797 (src/cy320.rs) computes 4-byte Response Sequence from 16x4 LUT and writes SSC0_TB</text>'
        + '<text x="76" y="338" fill="#e2e8f0" font-size="11">3. Correct answer -> Error counter decrements -> ABE (Aktive Beschaltung) output stays HIGH (Power stages enabled)</text>'
        + '<text x="76" y="358" fill="#f43f5e" font-size="11">4. 7 consecutive Q&amp;A errors -> CY320 pulls ABE LOW -> hardware cuts injectors, coils &amp; throttle + DTC 0x1F0532</text>'
        + '<text x="76" y="378" fill="#94a3b8" font-size="10">Also handles OL/SCG/SCB/OT power-stage fault readback &amp; CJ125 LSU 4.9 wideband pump current control.</text>'
    )
    (OUT / "06_analog_sensors_and_cy320_spi.svg").write_text(
        svg_wrap(900, 410, "Analog Sensor Transfer Curves & CY320 SPI Q&A Watchdog",
                 "TC1797 12-bit ADC Plausibility Windows (src/plausibility.rs) & Safety ASIC (src/cy320.rs)", body),
        encoding="utf-8",
    )


def gen_07_pflash_checksums() -> None:
    body = """
    <rect x="25" y="75" width="850" height="105" rx="6" fill="#1e293b" stroke="#38bdf8" stroke-width="2"/>
    <text x="40" y="98" fill="#38bdf8" font-size="13" font-weight="bold">Bosch MEVD17.2.9 — 4 MB PFLASH Layout (0x80000000 .. 0x803FFFFF)</text>

    <rect x="40" y="112" width="140" height="52" fill="#dc2626" fill-opacity="0.35" stroke="#ef4444" stroke-width="2"/>
    <text x="50" y="133" fill="#fecaca" font-size="11" font-weight="bold">BTLD + OTP</text>
    <text x="50" y="149" fill="#fca5a5" font-size="9">0x80000000-0x8001FFFF</text>
    <text x="50" y="160" fill="#ffffff" font-size="8">NEVER MODIFY (0 B!)</text>

    <rect x="190" y="112" width="260" height="52" fill="#16a34a" fill-opacity="0.35" stroke="#22c55e" stroke-width="2"/>
    <text x="200" y="133" fill="#bbf7d0" font-size="11" font-weight="bold">ASW0 — Rust DME (swfl_00001bc9)</text>
    <text x="200" y="149" fill="#86efac" font-size="9">0x80020000 hdr | 0x80020200 .text (60.8 KB)</text>
    <text x="200" y="160" fill="#ffffff" font-size="8">0xFADECAFE -> 0xCAFEAFFE + 0xDEADBEEF</text>

    <rect x="460" y="112" width="200" height="52" fill="#2563eb" fill-opacity="0.3" stroke="#60a5fa" stroke-width="1.5"/>
    <text x="470" y="133" fill="#bfdbfe" font-size="11" font-weight="bold">ASW1 (Bosch Aux)</text>
    <text x="470" y="149" fill="#93c5fd" font-size="9">0x80200000..0x8037FFFF</text>
    <text x="470" y="160" fill="#e2e8f0" font-size="8">Preserved + Chain-Linked</text>

    <rect x="670" y="112" width="190" height="52" fill="#d97706" fill-opacity="0.35" stroke="#fbbf24" stroke-width="1.5"/>
    <text x="680" y="133" fill="#fde68a" font-size="11" font-weight="bold">CAL + N20C Override</text>
    <text x="680" y="149" fill="#fcd34d" font-size="9">0x801FF000 &amp; 0x80380000+</text>
    <text x="680" y="160" fill="#ffffff" font-size="8">Stock Maps + Live Tune</text>

    <rect x="25" y="200" width="850" height="190" rx="6" fill="#1e293b" stroke="#34d399" stroke-width="2"/>
    <text x="40" y="224" fill="#34d399" font-size="13" font-weight="bold">100% Offline 4-Layer Bosch Checksum Engine (tools/mevd1729_checksum.py) &amp; FC200 Bench Flow</text>
    <text x="40" y="248" fill="#e2e8f0" font-size="11">Layer 1: O(1) Algebraic Block Integrity — Type 0x1000 (CRC-32/IEEE), 0x1010 (SUM16+LAST32), 0x1001 (SUM32-LE)</text>
    <text x="40" y="268" fill="#e2e8f0" font-size="11">Layer 2: Header &amp; Table Descriptor CRC-32 + Validity Markers (0xFADECAFE -&gt; 0xCAFEAFFE, 0xDEADBEEF)</text>
    <text x="40" y="288" fill="#e2e8f0" font-size="11">Layer 3: Cross-Block Chain Links connecting BTLD -&gt; ASW0 -&gt; ASW1 -&gt; CAL</text>
    <text x="40" y="308" fill="#e2e8f0" font-size="11">Layer 4: Strict OTP/SBOOT Protection Guard (verifies 0 bytes modified inside 0x80000000..0x8001FFFF)</text>
    <text x="40" y="336" fill="#fbbf24" font-size="11" font-weight="bold">Bench Flash Procedure: 1) Backup Donor PFLASH+DFLASH via CG FC200  2) Run patch_fc200_pflash.py (auto-fixes all 4 layers)</text>
    <text x="40" y="356" fill="#fbbf24" font-size="11" font-weight="bold">3) Verify 100% PASS with mevd1729_checksum.py  4) Write PFLASH in CG FC200 with Checksum=OFF (no online server needed!)</text>
    <text x="40" y="376" fill="#94a3b8" font-size="10">For on-car dyno testing: clone original car DFLASH (64 KB, contains 16-byte EWS4 AES-128 ISN) onto donor MEVD17.2.9.</text>
    """
    (OUT / "07_pflash_4layer_checksum_and_flash_flow.svg").write_text(
        svg_wrap(900, 410, "MEVD17.2.9 4 MB PFLASH Map, Offline Checksums & FC200 Bench Flashing",
                 "Zero-Brick Donor ECU Workflow (tools/mevd1729_checksum.py & tools/patch_fc200_pflash.py)", body),
        encoding="utf-8",
    )


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    gen_01_tc1797_arch()
    gen_02_crank_cam()
    gen_03_hdev5_injector()
    gen_04_coil_knock()
    gen_05_vvt_vanos_ewg()
    gen_06_sensors_cy320()
    gen_07_pflash_checksums()
    print(f"Generated 7 vector SVG diagrams in {OUT}")


if __name__ == "__main__":
    main()
