# IR illumination upgrade — research, 2026-12-06

Web research for the flash-pattern design
(`docs/superpowers/specs/2026-12-06-flash-patterns-per-shot-design.md`), which
moves full swings to 8 ms exposure (16x today's room light) and wants
20–30 µs flashes. Done by a research agent; the two items marked
**verified** were checked against the primary datasheet afterwards. Prices
are distributor snapshots. Nothing bought.

**Owner decision, same day: no hardware change.** "no hardware change! we
are fine like this for now. only hardware change would be new cameras or ir
arrays, not a selfmade array with solo leds to solder. also no filter. i
really dont want to recalibrate again soon." This file is a record only.

## Today's hardware
Two Cenpek FY-S54-F style 850 nm CCTV boards (4 LEDs, 12 V, on-board LDR and
Q-transistors, current set by on-board resistors for continuous use), gated
on the 12 V return by an IRLZ44N driven straight from Teensy pin 3 at 3.3 V
(LOGBOOK hardware registry). Measured: ~1.6 grey per µs of flash on the ball
at 0.5 ms exposure (CLAUDE.md, 2026-11-13). Board internals and LED current:
unknown.

## Findings, ranked by gain per euro
1. **850 nm pass filter on both cameras.** **Verified:** the B0332 has "No
   IR-Cut filter, sensitive to IR" (Arducam B0332 datasheet V1.0, 2021, §3) —
   it integrates all room light. White LED room lighting emits almost nothing
   near 850 nm (ICNIRP 2020 LED statement; phosphor emission ends ~650 nm);
   halogen and daylight do. At 70° FOV rays hit a filter at up to ~35°, and a
   narrow interference filter shifts blue with angle, so prefer a wide or
   coloured-glass type (e.g. MidOpt BP850, 820–910 nm, FWHM 160 nm) or a
   ≥ 780 nm long-pass. Behind the lens it moves the focus (refocus + full
   recalibration); in front it needs a holder with enough clear aperture —
   recheck the calibration either way.
2. **Gate driver for the MOSFET.** IRLZ44N R_DS(on) is specified only at
   4 V / 5 V; at 3.3 V a typical part works, a part near the 2 V threshold
   limit may current-limit. The Teensy pin (4 mA) charging 48 nC gives edges
   of ~0.3–3 µs (agent's estimate), significant against 10–30 µs pulses. Fix:
   TI UCC27517 (3.3 V-compatible input, 4 A, from 12 V) with a 10–22 Ω gate
   resistor.
3. **Pulse-rated emitters instead of the CCTV boards**, e.g. 8–12 Vishay
   VSMA1085250X02 on aluminium boards, local capacitors, some ±60°
   VSMA1085600X02, one row aimed up for high launches. **Verified (Vishay
   datasheet 80242, rev. 1.1, 2023):** 850 nm peak, ±28°, 1.5 A DC, surge
   5 A at t_p = 100 µs, radiant intensity 6000 mW/sr typ (4975 min) at
   5 A / 100 µs, V_F 3.9 V typ at 5 A, rise 13 ns. Planned duty (~2.5–3 %)
   is within the pulse charts (agent's reading of the derating figure).
   12 V: 2 in series + ~0.8 Ω per string, or better 24 V strings / a
   constant-current sink (PiTrac V3 board appears to use one).
4. Secondary optics (Carclo 10203 elliptical TIR, LEDiL) only if coverage is
   still short.
5. Commercial 850 nm strobe bars with strobe input (Smart Vision Lights
   OverDrive): ~$511–1118.

Other shortlisted emitters (agent, not re-verified): Lumileds LUXEON IR
Domed L1I0-0850050200000 / -060 (5 A pulsed), Luminus SST-10-IRD-B50H-V850
(5 A, rise time should be > 0.5 µs), ams OSRAM SFH 4715AS (3 A; "not planned
for new design"; A01 variant 5 A), LZ4-00R608 (4 dice, 5 A, needs ~20–24 V).

**940 nm: no.** OV9281 sensitivity 13000 vs 6500 mV/(µW·cm⁻²·s) at 850 vs
940 nm (OmniVision product brief); sunlight at 940 nm about half that at
850 nm — about even in daylight, worse indoors.

**Eye safety:** IEC 62471 limits (ams OSRAM AN090). Agent's estimate, not a
classification: 8 emitters at 5 A, 2.5 % duty → ~30 W/m² at 200 mm (exempt),
~120 W/m² at 100 mm (risk group 1). 850 nm triggers almost no blink reflex.

## Consequences for this project (my notes)
- With a pass filter everything that uses room light goes dark: calibration
  captures, the dashboard live view, ambient-lit setup images. Those then
  need IR light (the CCTV boards run continuously; a new pulsed array would
  need a low continuous mode).
- Any filter or optics change at the cameras needs the calibration rechecked
  (CLAUDE.md: re-aim ⇒ full recalibration).

## Sources
- Arducam B0332 datasheet: https://www.uctronics.com/download/Amazon/B0332_OV9281_Global_Shutter_UVC_Camera_Datasheet.pdf
- Vishay VSMA1085250X02: https://www.vishay.com/docs/80242/vsma1085250x02.pdf ; VSMA1085600X02: https://www.vishay.com/docs/80262/vsma1085600x02.pdf
- Lumileds DS191: https://lumileds.com/DS191-LUXEON-IR-Domed-Line-Datasheet
- Luminus SST-10-IRD: https://download.luminus.com/datasheets/Luminus_SST-10-IRD-BxxH_850_Datasheet.pdf
- ams OSRAM SFH 4715AS: https://look.ams-osram.com/m/3a147ddac0391319/original/SFH-4715AS.pdf ; A01: https://look.ams-osram.com/m/597061415877617c/original/SFH-4715AS-A01.pdf ; LZ4-00R608: https://look.ams-osram.com/m/3633cd350dd7d37c/original/LZ4-00R608.pdf
- OV9281 sensitivity: https://dlscorp.com/wp-content/uploads/2019/06/OmniVision_OV9281.pdf
- IRLZ44N: https://www.thierry-lequeu.fr/data/IRLZ44N.pdf ; UCC27517: https://www.ti.com/lit/ds/symlink/ucc27517.pdf
- PiTrac PCB: https://docs.pitrac.org/hardware/pcb-assembly/ ; td0g µs strobe: https://td0g.ca/2020/06/29/e2-a-the-high-speed-led-strobe-mk-2/
- Filters: https://fjwoptical.com/products/bp850 , https://commonlands.com/collections/optical-filters/products/850nm-bandpass-filter , https://edmundoptics.com/knowledge-center/application-notes/imaging/filtering-in-machine-vision
- Optics: https://www.carclo-optics.com/optic-10203-led-osram-oslon-black-sfh-4725s-ir
- Ambient: https://www.icnirp.org/cms/upload/publications/ICNIRPled2020.pdf ; https://www.analog.com/media/en/analog-dialogue/volume-55/number-3/tof-system-design-part-2-optical-design-for-time-of-flight-depth-sensing-cameras.pdf
- Eye safety: https://look.ams-osram.com/m/563d74f4395107c7/original/Eye-safety-of-IREDs-used-in-lamp-applications.pdf
- Commercial: https://machinevisiondirect.com/products/odl300-850 , https://machinevisiondirect.com/products/lm75-850
