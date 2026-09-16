# Pump Controller Integration Guide

## Overview
The Pump Controller manages pump operations for the Twin Falls Water System. It communicates bidirectionally with the Tank Controller via HC-12 wireless transceiver and responds to both local keypad commands and remote SMS directives.

---

## System Architecture

### Communication Channels
1. **HC-12 (2-way radio)**: Primary control link with Tank Controller
   - Baud: 1200
   - Pins: RX=11, TX=10
   - Protocol: Text commands (e.g., "411"=pump on, "412"=pump off)

2. **Serial Monitor**: Development feedback (9600 baud)

3. **Local Keypad**: Real-time operator control via DTMF decoder
   - Pins 50-53: DTMF bit inputs
   - Pin 49: Tone detect flag

---

## Key Commands

### Pump Control
| Code | Function | Source | Response |
|------|----------|--------|----------|
| `411` | Turn pump ON | Tank/Keypad | Sends "Pump is ON" |
| `412` | Turn pump OFF | Tank/Keypad | Sends "Pump is OFF" |
| `505` | Query pump status | Tank/Keypad | "Pump is ON" or "Pump is OFF" |
| `515` | Reset pump software | Tank | Uses watchdog timer |

### Diagnostics
| Code | Function | Source | Response |
|------|----------|--------|----------|
| `499` | Pump control status | Tank | Full system report |
| `777` | Fault status report | Tank | Detailed fault flags (FS1Pump, FS2Pump, etc.) |
| `513` | Reset pump EEPROM | Tank | Clears stored fault state |

---

## Fault Flags (Pump Side)

**FS1Pump**: Pump running too long  
**FS2Pump**: Pump control supply voltage too low  
**FS3Pump**: (Reserved for future use)  

### Fault Handling
- Pump automatically **turns OFF** when any fault is detected
- Tank Controller is notified immediately via HC-12
- Fault report sent to SMS distribution list after threshold time
- Faults latch until explicit reset (`413` command)

---

## Pump Control Logic

### Pin Assignments (Assumed)
- **Pump relay control**: Typical relay driver pin (e.g., Pin 3, Pin 5, or Pin 9)
- **Power monitoring**: Analog input for 12V and 5V supply rails
- **Status feedback**: Digital input confirming pump state (optional)

### Pump Actuation Rules
1. Pump energizes **only if FaultFlagMain == 0**
2. While running, continuous monitoring for:
   - Run-time duration (FS1Pump trigger)
   - Supply voltage collapse (FS2Pump trigger)
   - Communication loss to Tank (FS3Pump trigger)
3. Immediate OFF on any fault condition
4. Debounce all trigger edges (3-second default for on/off, 1.5s for critical cutoffs)

---

## Debounce & Settle Mechanism

### Why Debounce?
Water level sensor signals are noisy due to turbulence and sloshing. Without debounce, a single voltage ripple could falsely trigger the pump multiple times per second.

### Current Implementation
**For Pump On/Off (pin 7, pin 6):**
```
PUMP_ON_OFF_DEBOUNCE_MS = 3000  // 3 seconds stable required
```

**For Critical Safety Levels (pin 22, pin 30):**
```
CRITICAL_DEBOUNCE_MS = 1500     // 1.5 seconds stable required
```

**Pump Settle Window (post-transition):**
```
PUMP_SETTLE_MS = 8000           // Suppress re-trigger for 8s after pump start/stop
// (Water is too turbulent to read reliably during this window)
```

### Adjustment Guidance
- **Increase debounce time** if you see false on/off cycles
- **Decrease debounce time** if you want faster response (but watch for noise)
- **Pump settle window** depends on tank size and turbulence duration; 5-10s typical

---

## State Machine Pattern

The pump controller uses a **non-blocking state machine** for all long-running operations:

```
readinput() → tone detected
    ↓
acc() → accumulates DTMF digits
    ↓
finalKeyEntry set → command dispatch
    ↓
PumpOn() / PumpOff() → immediate state change + HC-12 notify
    ↓
displaydetectors() → every loop pass (cheap debounce check)
    ↓
verbose report (once/minute, in keep-alive block)
```

**Key principle**: Never use `delay()` in a state machine—use `millis()` comparison instead.

---

## SIM7000 Integration (Tank Controller Only)

### Keep-Alive Strategy
**Proposed 10-minute cycle** (recommended update):
1. **Every 10 minutes**: Send `AT+CEREG?` to query network registration
2. **On success**: Log it, continue normally
3. **On failure**: 
   - Attempt soft re-attach (`AT+CFUN=1`, `AT+COPS=0,0`, `AT+CGATT=1`)
   - Wait up to 60 seconds for re-registration
   - If still failed: Trigger strong recovery (PWRKEY power-cycle)
4. **Every 10 minutes**: Send `AT+CSQ` to log signal quality (informational only)

### Strong Recovery (Non-Blocking)
- Only runs if keep-alive + soft re-attach both fail
- Uses state machine (`runRecoveryStateMachine()`) called every loop pass
- Captures any incoming SMS that arrives during recovery in `pendingRecoverySMS`
- Replays captured SMS after recovery completes
- Total runtime: ~10-15 seconds (vs. old blocking ~60-90s)

---

## Pump Controller Checklist (Implementation)

- [ ] Confirm pump relay pin assignment and logic (active-high or active-low?)
- [ ] Verify power supply voltage dividers on analog inputs
- [ ] Test pump on/off via local keypad (DTMF 411/412)
- [ ] Test HC-12 command reception (command 411/412 from serial monitor)
- [ ] Verify debounce timings match your tank dynamics
- [ ] Confirm fault reporting sends to Tank Controller
- [ ] Test FS1Pump (run-time overage) trigger
- [ ] Test FS2Pump (low voltage) trigger
- [ ] Verify pump shuts off on any fault
- [ ] Test HC-12 timeout counter (send message, then manually break link 3+ times)
- [ ] Confirm software reset via watchdog (command 515)

---

## Tank Controller Checklist (Keep-Alive & Recovery)

- [ ] Verify keep-alive interval set to 10 minutes (600,000 ms)
- [ ] Test soft re-attach sequence (`AT+CFUN=1`, `AT+COPS=0,0`, `AT+CGATT=1`)
- [ ] Measure time to re-registration (should be <60s on good signal)
- [ ] Trigger strong recovery manually (command 2 via keypad, or `lastRecovery = 2100`)
- [ ] Verify SMS capture during recovery (send SMS while recovery in progress)
- [ ] Confirm recovery state machine completes and modem is responsive after
- [ ] Monitor Serial output for keep-alive and recovery state transitions
- [ ] Log signal quality (`AT+CSQ`) results for trend analysis

---

## Troubleshooting

### Pump Won't Turn On
1. Check FaultFlagMain—any active fault?
2. Verify HC-12 link to Tank Controller (send 505 from tank, confirm receipt)
3. Test local DTMF keypad (411 command)
4. Check relay wiring and power supply

### Pump Cycles Continuously
1. Water level sensors may be oscillating—increase debounce time
2. Adjust pump settle window if turbulence lingers longer than expected
3. Verify pin7/pin6 thresholds are correct for your tank geometry

### Tank Controller Unresponsive After Recovery
1. Check Serial output for "=== RECOVERY COMPLETE ===" message
2. Verify modem responds to `AT` commands in keep-alive block
3. If recovery loops, disable strong recovery temporarily and use soft re-attach only
4. Check SIM card balance and carrier coverage

### HC-12 Timeouts Frequent
1. Reduce HC-12 baud rate if link distance is large (try 600 baud)
2. Check antenna orientation and range
3. Add HC-12 power supply filtering (10µF + 0.1µF ceramic caps)
4. Verify pump controller is powered and awake when receiving

---

## Future Enhancements

1. **MQTT gateway**: Publish pump/tank status to cloud dashboard
2. **Predictive maintenance**: Log run hours and voltage trends
3. **Manual over-ride**: Physical button to bypass SMS lockout in emergency
4. **Dual-tank failover**: Automatic switch if Tank 1 fails
5. **GPS logging**: Track water delivery point and timestamp

---

## References

- **Tank Controller Sketch**: `Tank_Controller_With__Pin6_Pin7_LoopTiming_20260822.ino`
- **SIM7000A Datasheet**: CAT-M1 LTE modem (non-blocking SMS + network mgmt)
- **HC-12 Module**: 433 MHz ISM band, 1200-9600 baud, ~1 km range open field
- **Adafruit BME680**: Temperature, humidity, pressure sensor (I2C)
- **Adafruit LIS3DH**: 3-axis accelerometer for earthquake detection (I2C)

---

*Last updated: 2026-09-16*  
*Document applies to: Tank Controller v20260822, Pump Controller (parallel architecture)*
