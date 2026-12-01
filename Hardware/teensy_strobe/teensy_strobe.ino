// teensy_strobe.ino — IR strobe controller firmware for Jetson LM
//
// Architecture: Jetson computes the pulse-train intervals (ms) for fast
// (driver/iron swing) and slow (putter) modes from PiTrac's existing
// BuildPulseTrain math, then pushes them once at startup via USB serial.
// A GPIO pulse from the Jetson on FIRE_PIN kicks off the configured pulse
// train; this firmware generates the LED-gate waveform with sub-microsecond
// precision via Teensy 4.0's hardware-timer-backed delayMicroseconds().
//
// Wire protocol (text, line-terminated, 115200 baud — baud ignored on
// Teensy native USB but works in any terminal):
//   PULSES_FAST,3.5,2.8,2.1,1.5,0   → OK | ERR <reason>
//   PULSES_SLOW,15,12,10,8,0        → OK | ERR <reason>
//   ON_BITS,4                       → OK
//   BAUD,38400                      → OK    (computes on_pulse_us = on_bits/baud*1e6)
//   MODE,FAST | MODE,SLOW           → OK
//   READY?                          → READY | WAITING_SETUP
//   STATUS                          → multi-field state dump
//   TEST_FIRE                       → FIRED  (manual fire without Jetson GPIO)
//   RUN[,max_ms]                    → OK | ERR <reason>   continuous strobe
//   STOP                            → OK <pulses fired>
//   TRIG_ARM | TRIG_DISARM          → OK    camera trigger lines driven / released
//   SHOT,<mask>,<delay_us>,<pulse_us> → OK | ERR <reason>  trigger cameras, flash
//   TRIG_RUN,<period_us>,<delay_us>,<pulse_us>[,max_ms] → OK | ERR <reason>
//                                   continuous trigger; STOP → OK <triggers>
//   SEQ,<t_us>:<event>,...          → OK | ERR <reason>   store a schedule
//   SEQ_SHOT                        → OK | ERR <reason>   play it once
//   SEQ_RUN,<period_us>[,max_ms]    → OK | ERR <reason>   repeat it; STOP → OK <periods>
//   KEEP,<window_ms>                → OK | ERR <reason>   host keepalive (0 = off, <= 60000)
//   K                               → (no reply)          feed the keepalive
//
// KEEP (added 2026-11-30, v0.5, live shots design): RUN / TRIG_RUN / SEQ_RUN
// accept max_ms 0 = no cap, but only while the keepalive is on; such a run stops
// as STOP would when no K line arrived within window_ms, so a dead host never
// leaves the LEDs running. Capped runs keep their own max_ms and ignore it. K has no reply on purpose: a feeder
// thread on the host never has to read. STATUS shows KEEP=<window> KSTOPS=<n>.
// The logic is keepalive.h, host-tested in host_test/test_keepalive.cpp.
//
// SEQ (added 2026-11-21, v0.4): one period as a list of timed events, in time
// order - E1 / E2 = rising trigger edge on camera 1 / 2 (line low 10 us before),
// F<pulse_us> = flash. Parsed and checked by seq_schedule.h (host-tested in
// host_test/test_seq_schedule.cpp): one edge per camera, flashes 1..1000 us and apart.
// Purpose: the offset trigger of the ball-marks design (part 3) - cam2 edged
// ~1 ms after cam1, each camera with its own flash inside its own exposure:
//   SEQ,0:E1,900:F100,1000:E2,1900:F100
// SEQ_RUN has TRIG_RUN's guards (armed, period >= TRIG_RUN_MIN_PERIOD_US,
// flash duty <= MAX_RUN_DUTY, schedule + 200 us within the period, max_ms);
// SEQ_SHOT has SHOT's spacing guard, lengthened to keep the flash duty <= MAX_RUN_DUTY
// (seq_min_spacing_us). Transitions are played on the cycle
// counter; interrupts stay on (a few us of USB jitter, as for SHOT).
//
// TRIG_RUN (added 2026-11-12): SHOT repeated on a fixed period - both
// cameras get an edge every <period_us>, one flash of <pulse_us> (0 = none)
// follows each edge at <delay_us>. Measured: exposure starts 0.78 ms after
// the edge, both cameras within 25 us, so a delay of ~0.9 ms puts the flash
// inside a 0.5 ms exposure. Same guards as RUN: max_ms (default 60 s, cap
// 10 min), duty <= MAX_RUN_DUTY, and period >= TRIG_RUN_MIN_PERIOD_US.
// Needs TRIG_ARM first. Schedule accumulates without drift; each period
// blocks for delay + pulse (~1 ms).
//
// Camera trigger (added 2026-11-12). The B0332 boards (UC-844) have a trigger
// input at pad F: ~3 kOhm pull-up to 3.3 V, a frame per RISING edge once the
// camera is in trigger mode (UVC exposure_auto_priority=1). CAM1_TRIG / CAM2_TRIG
// drive those pads directly. Disarmed they are inputs (high impedance) and the
// cameras behave as if nothing were connected; armed they idle HIGH. SHOT pulls
// the lines in <mask> (bit 0 = cam1, bit 1 = cam2) LOW for TRIG_LOW_US and
// releases them HIGH - that rising edge is t0 - then fires one flash of
// <pulse_us> (0 = no flash) at t0 + <delay_us>, timed on the cycle counter.
// Interrupts stay on, so USB service can add a few microseconds. Purpose first:
// measure when each camera actually exposes after its edge
// (sp1_vision/trigger_sweep.py). SHOT is refused while RUN is active.
//
// Continuous strobe (added 2026-11-11). The UVC cameras free-run without a
// trigger input and deliver frames 11-20 ms late, so reacting to a hit is
// impossible; instead the strobe runs continuously while armed, both cameras
// expose nearly the whole frame period, and the shot is found afterwards in a
// ring buffer (sp1_vision/strobe_runs/README.md). RUN repeats the ACTIVE
// mode's interval list cyclically - each entry is ON for on_pulse_us, then off
// for the interval - until STOP or max_ms (default 60 s, cap 10 min). A
// trailing 0 (the end marker of a one-shot train) is ignored; other zero
// intervals are refused, as is a duty cycle above MAX_RUN_DUTY. While running,
// the FIRE pin and TEST_FIRE are ignored and the status LED is off.
// Timing is polled in loop(): the pulse width is a blocking
// delayMicroseconds (exact), the schedule accumulates without drift, and the
// serial handling between pulses costs at most a few microseconds of jitter
// on the start of a pulse.
//
// Flash via Arduino IDE + Teensyduino add-on. Pin map below.

#include <Arduino.h>

#include "keepalive.h"
#include "seq_schedule.h"

constexpr uint8_t FIRE_PIN   = 2;   // input from Jetson GPIO (RISING edge)
constexpr uint8_t LED_GATE   = 3;   // output to MOSFET gate
constexpr uint8_t STATUS_LED = 13;  // onboard LED — slow blink = waiting setup, solid = ready
constexpr uint8_t CAM1_TRIG  = 4;   // to pad F of camera 1 (G to GND)
constexpr uint8_t CAM2_TRIG  = 5;   // to pad F of camera 2

constexpr uint32_t TRIG_LOW_US        = 10;      // camera needs >= 2 us
constexpr uint32_t SHOT_MAX_DELAY_US  = 100000;
constexpr uint32_t SHOT_MAX_PULSE_US  = 1000;
constexpr uint32_t SHOT_MIN_SPACING_US = 5000;   // LED protection between SHOTs
constexpr uint32_t TRIG_RUN_MIN_PERIOD_US = 5000;

constexpr size_t MAX_INTERVALS    = 64;
constexpr size_t SERIAL_BUF_SIZE  = 512;
constexpr uint32_t BOOT_WAIT_MS   = 1000;
constexpr uint32_t BLINK_PERIOD_MS = 500;

constexpr uint32_t RUN_DEFAULT_MAX_MS = 60000;
constexpr uint32_t RUN_CAP_MAX_MS     = 600000;
constexpr float    MAX_RUN_DUTY       = 0.25f;   // CCTV illuminators, rated continuous
constexpr uint32_t KEEP_MAX_WINDOW_MS = 60000;

enum class State : uint8_t { WAITING_SETUP, READY, FIRING, RUNNING };
enum class Mode  : uint8_t { FAST, SLOW };

volatile State current_state = State::WAITING_SETUP;
Mode  active_mode = Mode::FAST;

float  pulse_intervals_fast_ms[MAX_INTERVALS];
size_t num_pulse_intervals_fast = 0;
bool   fast_received = false;

float  pulse_intervals_slow_ms[MAX_INTERVALS];
size_t num_pulse_intervals_slow = 0;
bool   slow_received = false;

uint16_t on_bits      = 0;
uint32_t baud_rate    = 0;
uint32_t on_pulse_us  = 0;
bool     on_bits_received = false;
bool     baud_received    = false;

char   serial_buf[SERIAL_BUF_SIZE];
size_t serial_buf_pos = 0;

uint32_t last_blink_ms = 0;

// Continuous strobe state (RUN / STOP).
const float* run_intervals = nullptr;
size_t   run_n          = 0;
size_t   run_idx        = 0;
uint32_t run_next_us    = 0;
uint32_t run_started_ms = 0;
uint32_t run_max_ms     = RUN_DEFAULT_MAX_MS;
uint32_t run_pulses     = 0;

// Camera trigger state (TRIG_ARM / SHOT).
bool     trig_armed     = false;
bool     shot_fired     = false;
uint32_t last_shot_us   = 0;

// Continuous trigger (TRIG_RUN): shares State::RUNNING, run_started_ms,
// run_max_ms and run_pulses (counted edges) with RUN.
bool     trig_running   = false;
uint32_t trun_period_us = 0;
uint32_t trun_delay_us  = 0;
uint32_t trun_pulse_us  = 0;

// Schedule (SEQ / SEQ_SHOT / SEQ_RUN): SEQ_RUN shares State::RUNNING,
// run_started_ms, run_max_ms and run_pulses (counted periods) with RUN.
SeqSchedule seq;
bool     seq_loaded     = false;
bool     seq_running    = false;
uint32_t seq_period_us  = 0;

// Host keepalive (KEEP / K).
Keepalive keep;
uint32_t  keep_stops = 0;

// Forward decls
bool runMaxMs(long* max_ms);
void armTrigger(bool on);
void shot(char* args);
void fireEdgeAndFlash(uint8_t mask, uint32_t delay_us, uint32_t pulse_us);
void startTrigRun(char* args);
void trigRunStep();
void seqCommand(char* args);
void seqShot();
void startSeqRun(char* args);
void seqRunStep();
void playSchedule(const SeqSchedule& s);
void runStep();
void startRun(char* args);
void stopRun();
void onFire();
void executePulseTrain();
void handleLine(char* line);
void handlePulses(char* args, float* dst, size_t* count_dst, bool* received_flag);
bool parseFloatList(char* args, float* dst, size_t max_count, size_t* out_count);
void recomputeOnPulseUs();
void updateState();
void sendOk();
void sendErr(const char* reason);

void setup() {
    pinMode(FIRE_PIN,   INPUT);
    pinMode(LED_GATE,   OUTPUT);
    pinMode(STATUS_LED, OUTPUT);
    pinMode(CAM1_TRIG,  INPUT);     // disarmed: released, the camera's pull-up holds F
    pinMode(CAM2_TRIG,  INPUT);
    digitalWriteFast(LED_GATE,   LOW);
    digitalWriteFast(STATUS_LED, LOW);

    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && (millis() - t0) < BOOT_WAIT_MS) { /* spin */ }
    Serial.println("BOOT teensy_strobe firmware v0.5 (camera trigger, TRIG_RUN, SEQ, KEEP)");

    attachInterrupt(digitalPinToInterrupt(FIRE_PIN), onFire, RISING);
}

void loop() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            serial_buf[serial_buf_pos] = '\0';
            if (serial_buf_pos > 0) {
                handleLine(serial_buf);
            }
            serial_buf_pos = 0;
        } else if (serial_buf_pos < SERIAL_BUF_SIZE - 1) {
            serial_buf[serial_buf_pos++] = c;
        } else {
            sendErr("line too long");
            serial_buf_pos = 0;
        }
    }

    if (current_state == State::RUNNING) {
        if (keepalive_stops_run(keep, run_max_ms == 0, millis())) { stopRun(); keep_stops++; return; }
        if (seq_running) seqRunStep();
        else if (trig_running) trigRunStep();
        else runStep();
        return;
    }

    const uint32_t now = millis();
    if (current_state == State::WAITING_SETUP) {
        if (now - last_blink_ms >= BLINK_PERIOD_MS) {
            digitalToggleFast(STATUS_LED);
            last_blink_ms = now;
        }
    } else if (current_state == State::READY) {
        digitalWriteFast(STATUS_LED, HIGH);
    }
    // FIRING is short-lived — handled inline in executePulseTrain
}

// ISR — entry from Jetson GPIO trigger. Detaches itself for the duration of
// the pulse train so a glitch can't double-fire.
void onFire() {
    if (current_state != State::READY) return;
    detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
    current_state = State::FIRING;
    executePulseTrain();
    current_state = State::READY;
    attachInterrupt(digitalPinToInterrupt(FIRE_PIN), onFire, RISING);
}

void executePulseTrain() {
    const float* intervals = (active_mode == Mode::FAST)
                              ? pulse_intervals_fast_ms
                              : pulse_intervals_slow_ms;
    const size_t n = (active_mode == Mode::FAST)
                      ? num_pulse_intervals_fast
                      : num_pulse_intervals_slow;
    if (n == 0 || on_pulse_us == 0) return;

    digitalWriteFast(STATUS_LED, LOW);
    for (size_t i = 0; i < n; ++i) {
        digitalWriteFast(LED_GATE, HIGH);
        delayMicroseconds(on_pulse_us);
        digitalWriteFast(LED_GATE, LOW);
        const uint32_t off_us = (uint32_t)(intervals[i] * 1000.0f);
        if (off_us > 0) {
            delayMicroseconds(off_us);
        }
    }
    digitalWriteFast(LED_GATE,   LOW);
    digitalWriteFast(STATUS_LED, HIGH);
}

void handleLine(char* line) {
    char* comma = strchr(line, ',');
    char* args  = nullptr;
    if (comma) {
        *comma = '\0';
        args = comma + 1;
    }

    if (strcmp(line, "PULSES_FAST") == 0) {
        handlePulses(args, pulse_intervals_fast_ms,
                     &num_pulse_intervals_fast, &fast_received);
    } else if (strcmp(line, "PULSES_SLOW") == 0) {
        handlePulses(args, pulse_intervals_slow_ms,
                     &num_pulse_intervals_slow, &slow_received);
    } else if (strcmp(line, "ON_BITS") == 0) {
        if (!args) { sendErr("ON_BITS missing arg"); return; }
        long v = atol(args);
        if (v < 1 || v > 64) { sendErr("ON_BITS out of range 1..64"); return; }
        on_bits = (uint16_t)v;
        on_bits_received = true;
        recomputeOnPulseUs();
        sendOk();
    } else if (strcmp(line, "BAUD") == 0) {
        if (!args) { sendErr("BAUD missing arg"); return; }
        long v = atol(args);
        if (v < 1) { sendErr("BAUD must be > 0"); return; }
        baud_rate = (uint32_t)v;
        baud_received = true;
        recomputeOnPulseUs();
        sendOk();
    } else if (strcmp(line, "MODE") == 0) {
        if (!args) { sendErr("MODE missing arg"); return; }
        if      (strcmp(args, "FAST") == 0) active_mode = Mode::FAST;
        else if (strcmp(args, "SLOW") == 0) active_mode = Mode::SLOW;
        else { sendErr("MODE must be FAST or SLOW"); return; }
        sendOk();
    } else if (strcmp(line, "READY?") == 0) {
        Serial.println(current_state == State::WAITING_SETUP ? "WAITING_SETUP" : "READY");
    } else if (strcmp(line, "TEST_FIRE") == 0) {
        if (current_state != State::READY) { sendErr("not READY"); return; }
        // Inline (no ISR) so the user can drive this from a serial terminal
        // without the Jetson present.
        detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
        current_state = State::FIRING;
        executePulseTrain();
        current_state = State::READY;
        attachInterrupt(digitalPinToInterrupt(FIRE_PIN), onFire, RISING);
        Serial.println("FIRED");
    } else if (strcmp(line, "RUN") == 0) {
        startRun(args);
    } else if (strcmp(line, "K") == 0) {
        keepalive_feed(keep, millis());            // no reply (see KEEP above)
    } else if (strcmp(line, "KEEP") == 0) {
        if (!args) { sendErr("KEEP missing arg"); return; }
        long v = atol(args);
        if (v < 0 || v > (long)KEEP_MAX_WINDOW_MS) { sendErr("keepalive window"); return; }
        keepalive_set(keep, (uint32_t)v, millis());
        sendOk();
    } else if (strcmp(line, "STOP") == 0) {
        const uint32_t fired = run_pulses;
        stopRun();
        Serial.print("OK ");
        Serial.println(fired);
    } else if (strcmp(line, "STATUS") == 0) {
        Serial.print("STATE=");
        switch (current_state) {
            case State::WAITING_SETUP: Serial.print("WAITING_SETUP"); break;
            case State::READY:         Serial.print("READY");         break;
            case State::FIRING:        Serial.print("FIRING");        break;
            case State::RUNNING:       Serial.print("RUNNING");       break;
        }
        Serial.print(" MODE=");        Serial.print(active_mode == Mode::FAST ? "FAST" : "SLOW");
        Serial.print(" ON_BITS=");     Serial.print(on_bits);
        Serial.print(" BAUD=");        Serial.print(baud_rate);
        Serial.print(" ON_PULSE_US="); Serial.print(on_pulse_us);
        Serial.print(" N_FAST=");      Serial.print(num_pulse_intervals_fast);
        Serial.print(" N_SLOW=");      Serial.print(num_pulse_intervals_slow);
        Serial.print(" TRIG=");        Serial.print(trig_armed ? "ARMED" : "OFF");
        Serial.print(" SEQ=");         Serial.print(seq_loaded ? seq.events : 0);
        Serial.print(" KEEP=");        Serial.print(keep.window_ms);
        Serial.print(" KSTOPS=");      Serial.print(keep_stops);
        Serial.print(" RUN_PULSES=");  Serial.println(run_pulses);
    } else if (strcmp(line, "TRIG_ARM") == 0) {
        armTrigger(true);
        sendOk();
    } else if (strcmp(line, "TRIG_DISARM") == 0) {
        armTrigger(false);
        sendOk();
    } else if (strcmp(line, "SHOT") == 0) {
        shot(args);
    } else if (strcmp(line, "TRIG_RUN") == 0) {
        startTrigRun(args);
    } else if (strcmp(line, "SEQ") == 0) {
        seqCommand(args);
    } else if (strcmp(line, "SEQ_SHOT") == 0) {
        seqShot();
    } else if (strcmp(line, "SEQ_RUN") == 0) {
        startSeqRun(args);
    } else {
        sendErr("unknown command");
    }
}

void handlePulses(char* args, float* dst, size_t* count_dst, bool* received_flag) {
    if (!args) { sendErr("missing intervals"); return; }
    size_t count = 0;
    if (!parseFloatList(args, dst, MAX_INTERVALS, &count)) {
        sendErr("interval parse failed");
        return;
    }
    if (count == 0) { sendErr("empty interval list"); return; }
    *count_dst     = count;
    *received_flag = true;
    updateState();
    sendOk();
}

bool parseFloatList(char* args, float* dst, size_t max_count, size_t* out_count) {
    size_t n = 0;
    char*  p = args;
    while (*p && n < max_count) {
        char* end;
        float v = strtof(p, &end);
        if (end == p) return false;
        dst[n++] = v;
        p = end;
        if (*p == ',') { p++; continue; }
        if (*p == '\0') break;
        return false;
    }
    *out_count = n;
    return true;
}

void recomputeOnPulseUs() {
    if (on_bits_received && baud_received && baud_rate > 0) {
        on_pulse_us = (uint32_t)(((uint64_t)on_bits * 1000000ULL) / baud_rate);
    }
    updateState();
}

void updateState() {
    if (current_state == State::FIRING) return;
    const bool ready = on_bits_received && baud_received
                       && (fast_received || slow_received) && on_pulse_us > 0;
    current_state = ready ? State::READY : State::WAITING_SETUP;
}

// --- continuous strobe -----------------------------------------------------

void startRun(char* args) {
    if (current_state == State::RUNNING) { sendErr("already running"); return; }
    if (current_state != State::READY)   { sendErr("not READY"); return; }
    const float* iv = (active_mode == Mode::FAST) ? pulse_intervals_fast_ms
                                                  : pulse_intervals_slow_ms;
    size_t n = (active_mode == Mode::FAST) ? num_pulse_intervals_fast
                                           : num_pulse_intervals_slow;
    if (n > 0 && iv[n - 1] == 0.0f) n--;          // one-shot end marker
    if (n == 0) { sendErr("no intervals"); return; }
    float on_total_us = 0.0f, cycle_us = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        if (iv[i] <= 0.0f) { sendErr("zero interval in a RUN pattern"); return; }
        on_total_us += (float)on_pulse_us;
        cycle_us    += (float)on_pulse_us + iv[i] * 1000.0f;
    }
    if (on_total_us / cycle_us > MAX_RUN_DUTY) { sendErr("duty cycle above limit"); return; }

    long max_ms = (long)RUN_DEFAULT_MAX_MS;
    if (args) max_ms = atol(args);
    if (!runMaxMs(&max_ms)) return;

    run_intervals  = iv;
    run_n          = n;
    run_idx        = 0;
    run_pulses     = 0;
    run_max_ms     = (uint32_t)max_ms;
    run_started_ms = millis();
    run_next_us    = micros();
    detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
    digitalWriteFast(STATUS_LED, LOW);
    current_state = State::RUNNING;
    sendOk();
}

void runStep() {
    if (run_max_ms != 0 && millis() - run_started_ms >= run_max_ms) { stopRun(); return; }
    if ((int32_t)(micros() - run_next_us) < 0) return;
    digitalWriteFast(LED_GATE, HIGH);
    delayMicroseconds(on_pulse_us);
    digitalWriteFast(LED_GATE, LOW);
    run_pulses++;
    run_next_us += on_pulse_us + (uint32_t)(run_intervals[run_idx] * 1000.0f);
    run_idx = (run_idx + 1) % run_n;
}

void stopRun() {
    if (current_state != State::RUNNING) return;
    digitalWriteFast(LED_GATE, LOW);
    if (trig_running || seq_running) {
        digitalWriteFast(CAM1_TRIG, HIGH);    // armed idle level
        digitalWriteFast(CAM2_TRIG, HIGH);
        trig_running = false;
        seq_running  = false;
    }
    current_state = State::READY;
    updateState();
    attachInterrupt(digitalPinToInterrupt(FIRE_PIN), onFire, RISING);
}

// --- camera trigger --------------------------------------------------------

void armTrigger(bool on) {
    if (on) {
        // Data register HIGH before the pin becomes an output, so arming never
        // drives a LOW glitch onto F (a LOW-HIGH would trigger a frame).
        digitalWriteFast(CAM1_TRIG, HIGH);
        digitalWriteFast(CAM2_TRIG, HIGH);
        pinMode(CAM1_TRIG, OUTPUT);
        pinMode(CAM2_TRIG, OUTPUT);
        digitalWriteFast(CAM1_TRIG, HIGH);
        digitalWriteFast(CAM2_TRIG, HIGH);
    } else {
        pinMode(CAM1_TRIG, INPUT);
        pinMode(CAM2_TRIG, INPUT);
    }
    trig_armed = on;
}

static bool nextLong(char** p, long* out) {
    if (!*p || !**p) return false;
    char* end;
    *out = strtol(*p, &end, 10);
    if (end == *p) return false;
    *p = (*end == ',') ? end + 1 : end;
    return true;
}

void shot(char* args) {
    if (current_state == State::RUNNING) { sendErr("RUN active"); return; }
    if (!trig_armed) { sendErr("not armed"); return; }
    long mask, delay_us, pulse_us;
    char* p = args;
    if (!nextLong(&p, &mask) || !nextLong(&p, &delay_us) || !nextLong(&p, &pulse_us)) {
        sendErr("SHOT needs mask,delay_us,pulse_us"); return;
    }
    if (mask < 1 || mask > 3) { sendErr("mask must be 1..3"); return; }
    if (delay_us < 0 || delay_us > (long)SHOT_MAX_DELAY_US) { sendErr("delay out of range"); return; }
    if (pulse_us < 0 || pulse_us > (long)SHOT_MAX_PULSE_US) { sendErr("pulse out of range"); return; }
    if (shot_fired && (micros() - last_shot_us) < SHOT_MIN_SPACING_US) {
        sendErr("too soon after last SHOT"); return;
    }

    detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
    fireEdgeAndFlash((uint8_t)mask, (uint32_t)delay_us, (uint32_t)pulse_us);
    last_shot_us = micros();
    shot_fired = true;
    if (current_state != State::RUNNING) {
        attachInterrupt(digitalPinToInterrupt(FIRE_PIN), onFire, RISING);
    }
    sendOk();
}

// Edge on the cameras in <mask>, then one flash <delay_us> after it.
void fireEdgeAndFlash(uint8_t mask, uint32_t delay_us, uint32_t pulse_us) {
    const uint32_t cycles_per_us = F_CPU_ACTUAL / 1000000;
    if (mask & 1) digitalWriteFast(CAM1_TRIG, LOW);
    if (mask & 2) digitalWriteFast(CAM2_TRIG, LOW);
    delayMicroseconds(TRIG_LOW_US);
    digitalWriteFast(CAM1_TRIG, HIGH);
    digitalWriteFast(CAM2_TRIG, HIGH);
    const uint32_t c0 = ARM_DWT_CYCCNT;            // t0: the rising edge
    if (pulse_us > 0) {
        const uint32_t wait = delay_us * cycles_per_us;
        while ((ARM_DWT_CYCCNT - c0) < wait) { /* spin */ }
        digitalWriteFast(LED_GATE, HIGH);
        delayMicroseconds(pulse_us);
        digitalWriteFast(LED_GATE, LOW);
    }
}

void startTrigRun(char* args) {
    if (current_state == State::RUNNING) { sendErr("already running"); return; }
    if (!trig_armed) { sendErr("not armed"); return; }
    long period_us, delay_us, pulse_us, max_ms = (long)RUN_DEFAULT_MAX_MS;
    char* p = args;
    if (!nextLong(&p, &period_us) || !nextLong(&p, &delay_us) || !nextLong(&p, &pulse_us)) {
        sendErr("TRIG_RUN needs period_us,delay_us,pulse_us[,max_ms]"); return;
    }
    if (p && *p && !nextLong(&p, &max_ms)) { sendErr("bad max_ms"); return; }
    if (period_us < (long)TRIG_RUN_MIN_PERIOD_US) { sendErr("period below minimum"); return; }
    if (delay_us < 0 || pulse_us < 0 || pulse_us > (long)SHOT_MAX_PULSE_US) {
        sendErr("delay/pulse out of range"); return;
    }
    if ((long)TRIG_LOW_US + delay_us + pulse_us + 200 > period_us) {
        sendErr("delay + pulse do not fit the period"); return;
    }
    if ((float)pulse_us / (float)period_us > MAX_RUN_DUTY) { sendErr("duty cycle above limit"); return; }
    if (!runMaxMs(&max_ms)) return;

    trun_period_us = (uint32_t)period_us;
    trun_delay_us  = (uint32_t)delay_us;
    trun_pulse_us  = (uint32_t)pulse_us;
    run_pulses     = 0;
    run_max_ms     = (uint32_t)max_ms;
    run_started_ms = millis();
    run_next_us    = micros();
    detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
    digitalWriteFast(STATUS_LED, LOW);
    trig_running   = true;
    current_state  = State::RUNNING;
    sendOk();
}

void trigRunStep() {
    if (run_max_ms != 0 && millis() - run_started_ms >= run_max_ms) { stopRun(); return; }
    if ((int32_t)(micros() - run_next_us) < 0) return;
    fireEdgeAndFlash(3, trun_delay_us, trun_pulse_us);
    run_pulses++;
    run_next_us += trun_period_us;
}

// --- schedule (SEQ) ---------------------------------------------------------

void seqCommand(char* args) {
    if (current_state == State::RUNNING) { sendErr("RUN active"); return; }
    const char* err = seq_parse(args, &seq);   // seq untouched on error
    if (err) { sendErr(err); return; }
    seq_loaded = true;
    sendOk();
}

// Each transition at its time after c0; ends at the armed idle levels.
void playSchedule(const SeqSchedule& s) {
    const uint32_t cycles_per_us = F_CPU_ACTUAL / 1000000;
    const uint32_t c0 = ARM_DWT_CYCCNT;
    for (uint8_t i = 0; i < s.n; ++i) {
        const uint32_t wait = s.tr[i].t_us * cycles_per_us;
        while ((ARM_DWT_CYCCNT - c0) < wait) { /* spin */ }
        const uint8_t pin = s.tr[i].line == SEQ_LINE_CAM1 ? CAM1_TRIG
                          : s.tr[i].line == SEQ_LINE_CAM2 ? CAM2_TRIG
                          : LED_GATE;
        digitalWriteFast(pin, s.tr[i].level ? HIGH : LOW);
    }
    digitalWriteFast(LED_GATE, LOW);
    digitalWriteFast(CAM1_TRIG, HIGH);
    digitalWriteFast(CAM2_TRIG, HIGH);
}

void seqShot() {
    if (current_state == State::RUNNING) { sendErr("RUN active"); return; }
    if (!trig_armed) { sendErr("not armed"); return; }
    if (!seq_loaded) { sendErr("no SEQ loaded"); return; }
    if (shot_fired && (micros() - last_shot_us)
                      < seq_min_spacing_us(seq, SHOT_MIN_SPACING_US, MAX_RUN_DUTY)) {
        sendErr("too soon after last SHOT"); return;
    }
    detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
    playSchedule(seq);
    last_shot_us = micros();
    shot_fired = true;
    attachInterrupt(digitalPinToInterrupt(FIRE_PIN), onFire, RISING);
    sendOk();
}

void startSeqRun(char* args) {
    if (current_state == State::RUNNING) { sendErr("already running"); return; }
    if (!trig_armed) { sendErr("not armed"); return; }
    if (!seq_loaded) { sendErr("no SEQ loaded"); return; }
    long period_us, max_ms = (long)RUN_DEFAULT_MAX_MS;
    char* p = args;
    if (!nextLong(&p, &period_us)) { sendErr("SEQ_RUN needs period_us[,max_ms]"); return; }
    if (p && *p && !nextLong(&p, &max_ms)) { sendErr("bad max_ms"); return; }
    if (period_us < (long)TRIG_RUN_MIN_PERIOD_US) { sendErr("period below minimum"); return; }
    if ((long)seq.end_us + 200 > period_us) { sendErr("schedule does not fit the period"); return; }
    if ((float)seq.flash_us / (float)period_us > MAX_RUN_DUTY) { sendErr("duty cycle above limit"); return; }
    if (!runMaxMs(&max_ms)) return;

    seq_period_us  = (uint32_t)period_us;
    run_pulses     = 0;
    run_max_ms     = (uint32_t)max_ms;
    run_started_ms = millis();
    run_next_us    = micros();
    detachInterrupt(digitalPinToInterrupt(FIRE_PIN));
    digitalWriteFast(STATUS_LED, LOW);
    seq_running    = true;
    current_state  = State::RUNNING;
    sendOk();
}

void seqRunStep() {
    if (run_max_ms != 0 && millis() - run_started_ms >= run_max_ms) { stopRun(); return; }
    if ((int32_t)(micros() - run_next_us) < 0) return;
    playSchedule(seq);
    run_pulses++;
    run_next_us += seq_period_us;
}

// A run's max_ms: < 0 refused; 0 (no cap) only with the keepalive on; above the
// cap clamped as before. Starting a run feeds the keepalive, so a stale feed
// from before cannot stop it at once.
bool runMaxMs(long* max_ms) {
    if (*max_ms < 0) { sendErr("RUN max_ms must be >= 0"); return false; }
    if (!run_max_allowed((uint32_t)*max_ms, keep, 0xFFFFFFFFu)) {
        sendErr("max_ms 0 needs KEEP"); return false;
    }
    if (*max_ms > (long)RUN_CAP_MAX_MS) *max_ms = RUN_CAP_MAX_MS;
    keepalive_feed(keep, millis());
    return true;
}

void sendOk()  { Serial.println("OK"); }
void sendErr(const char* reason) {
    Serial.print("ERR ");
    Serial.println(reason);
}
