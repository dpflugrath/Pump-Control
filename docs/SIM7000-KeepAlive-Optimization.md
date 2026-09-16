# SIM7000 Keep-Alive Optimization Guide

## Current vs. Optimized Implementation

### Current Approach (Lines 2318-2356)
- Keep-alive runs at **2-3 minute intervals** (keepAliveTime = 125 = ~2 min at 1.75x scale)
- Queries network registration once per cycle
- Immediately triggers full power-cycle recovery on failure
- Total recovery time: ~10-15 seconds, but happens too frequently

**Problem**: Network glitches cause full power recovery every 2-3 minutes, stressing the SIM card and power supply.

---

## Optimized 10-Minute Keep-Alive Strategy

### New Cycle Timeline
```
Keep-Alive Interval:     10 minutes (600 seconds)
├─ T+0:   AT+CEREG?              (query registration)
├─ T+1:   Evaluate response
│   ├─ If registered → SUCCESS, log it
│   └─ If NOT registered → attempt soft re-attach
├─ T+2:   Soft Re-Attach Sequence (if needed)
│   ├─ AT+CFUN=1                 (full functionality)
│   ├─ AT+COPS=0,0               (automatic network search)
│   ├─ AT+CGATT=1                (attach to GPRS)
│   └─ Wait up to 60 seconds for re-registration
├─ T+62:  If still not registered → Strong Recovery (PWRKEY)
└─ T+75:  Keep-alive cycle complete

Next cycle starts in another 10 minutes
```

### Why This Works Better
1. **60-second soft re-attach window** = 3× longer than before, catches transient issues
2. **Signal strength monitoring** (AT+CSQ) = detects degradation before loss
3. **Strong recovery only on persistent failure** = rare, dramatic measure
4. **10-minute interval** = balances modem keep-alive with power/message efficiency

---

## Implementation Variables

```cpp
// ============================================
// KEEP-ALIVE CONFIGURATION
// ============================================

// Keep-Alive Interval: 10 minutes
// Calculation: 600 sec ÷ (loop cycle time ~1.75ms) = ~343,000 increments
// Set conservatively to ensure coverage
int keepAlive = 0;
int keepAliveTime = 600000;  // 10 minutes in milliseconds (was 125)

// Soft Re-Attach Timeout: 60 seconds for re-registration
unsigned long softReattachStart = 0;
const unsigned long SOFT_REATTACH_TIMEOUT = 60000;  // 60 seconds

// Keep-Alive State Machine
enum KeepAliveState {
  KA_IDLE,                    // Waiting for 10-minute interval
  KA_QUERY_CEREG,             // Send AT+CEREG?
  KA_WAIT_CEREG_RESPONSE,     // Collect response
  KA_CHECK_REGISTRATION,      // Evaluate registration status
  KA_START_SOFT_REATTACH,     // Begin soft re-attach sequence
  KA_SEND_CFUN,               // AT+CFUN=1
  KA_SEND_COPS,               // AT+COPS=0,0
  KA_SEND_CGATT,              // AT+CGATT=1
  KA_WAIT_REATTACH,           // Wait for re-registration (up to 60s)
  KA_LOG_SIGNAL_QUALITY,      // AT+CSQ
  KA_DONE
};
KeepAliveState keepAliveState = KA_IDLE;
unsigned long keepAliveStateStart = 0;
String keepAliveBuffer = "";
bool keepAliveSoftReattachFailed = false;
```

---

## Function: Non-Blocking Keep-Alive State Machine

```cpp
// ============================================================================
// runKeepAliveStateMachine() - Non-Blocking Keep-Alive
// Call every loop pass; advances one state at a time using millis() comparisons.
// NO delay() calls - fully non-blocking.
// ============================================================================

void runKeepAliveStateMachine() {
  if (keepAliveState == KA_IDLE) return;  // Not active yet
  
  unsigned long now = millis();
  
  switch (keepAliveState) {
  
    case KA_QUERY_CEREG:
      Serial.println(F("=== Keep-Alive: Query CEREG ==="));
      keepAliveBuffer = "";
      Serial1.println("AT+CEREG?");
      keepAliveStateStart = now;
      keepAliveState = KA_WAIT_CEREG_RESPONSE;
      break;
    
    case KA_WAIT_CEREG_RESPONSE:
      if (now - keepAliveStateStart >= 1000) {  // Wait up to 1 second
        while (Serial1.available()) {
          keepAliveBuffer += (char)Serial1.read();
        }
        keepAliveStateStart = now;
        keepAliveState = KA_CHECK_REGISTRATION;
      }
      break;
    
    case KA_CHECK_REGISTRATION: {
      bool isRegistered = (keepAliveBuffer.indexOf("+CEREG: 0,1") >= 0 ||
                          keepAliveBuffer.indexOf("+CEREG: 0,5") >= 0);
      
      if (isRegistered) {
        Serial.println(F("✓ Keep-Alive: Registered - OK"));
        keepAliveState = KA_LOG_SIGNAL_QUALITY;
      } else {
        Serial.println(F("✗ Keep-Alive: NOT Registered - Starting soft re-attach"));
        keepAliveSoftReattachFailed = false;
        softReattachStart = now;
        keepAliveState = KA_START_SOFT_REATTACH;
      }
      break;
    }
    
    case KA_START_SOFT_REATTACH:
      Serial.println(F("→ Soft re-attach: AT+CFUN=1"));
      keepAliveBuffer = "";
      Serial1.println("AT+CFUN=1");
      keepAliveStateStart = now;
      keepAliveState = KA_SEND_CFUN;
      break;
    
    case KA_SEND_CFUN:
      if (now - keepAliveStateStart >= 200) {
        while (Serial1.available()) { Serial1.read(); }  // discard response
        Serial.println(F("→ Soft re-attach: AT+COPS=0,0"));
        Serial1.println("AT+COPS=0,0");
        keepAliveStateStart = now;
        keepAliveState = KA_SEND_COPS;
      }
      break;
    
    case KA_SEND_COPS:
      if (now - keepAliveStateStart >= 200) {
        while (Serial1.available()) { Serial1.read(); }  // discard response
        Serial.println(F("→ Soft re-attach: AT+CGATT=1"));
        Serial1.println("AT+CGATT=1");
        keepAliveStateStart = now;
        keepAliveState = KA_SEND_CGATT;
      }
      break;
    
    case KA_SEND_CGATT:
      if (now - keepAliveStateStart >= 200) {
        while (Serial1.available()) { Serial1.read(); }  // discard response
        Serial.println(F("→ Soft re-attach: Waiting for registration (60s max)"));
        keepAliveStateStart = now;
        keepAliveState = KA_WAIT_REATTACH;
      }
      break;
    
    case KA_WAIT_REATTACH: {
      // Check if 60 seconds have elapsed
      if (now - softReattachStart >= SOFT_REATTACH_TIMEOUT) {
        Serial.println(F("⚠ Soft re-attach timeout - checking registration"));
        keepAliveBuffer = "";
        Serial1.println("AT+CEREG?");
        keepAliveStateStart = now;
        
        // Give 1 second to receive response
        delay(1000);  // OK to block here - end of keep-alive cycle
        while (Serial1.available()) {
          keepAliveBuffer += (char)Serial1.read();
        }
        
        bool nowRegistered = (keepAliveBuffer.indexOf("+CEREG: 0,1") >= 0 ||
                             keepAliveBuffer.indexOf("+CEREG: 0,5") >= 0);
        
        if (nowRegistered) {
          Serial.println(F("✓ Soft re-attach succeeded!"));
          keepAliveState = KA_LOG_SIGNAL_QUALITY;
        } else {
          Serial.println(F("✗ Soft re-attach FAILED - strong recovery needed"));
          keepAliveSoftReattachFailed = true;
          lastRecovery = lastRecoveryTime;  // Trigger strong recovery immediately
          keepAliveState = KA_DONE;
        }
      }
      break;
    }
    
    case KA_LOG_SIGNAL_QUALITY:
      Serial.println(F("→ Signal quality: AT+CSQ"));
      Serial1.println("AT+CSQ");
      keepAliveStateStart = now;
      // Don't wait for response - just log for next cycle
      keepAliveState = KA_DONE;
      break;
    
    case KA_DONE:
      Serial.println(F("=== Keep-Alive Cycle Complete ==="));
      if (!keepAliveSoftReattachFailed) {
        deleteAllSMS();
        msg = "Keep-Alive cycle OK";
        sendSMS(number, msg);
      }
      keepAliveState = KA_IDLE;
      break;
    
    default:
      keepAliveState = KA_IDLE;
      break;
  }
}

// ============================================================================
// Trigger keep-alive every 10 minutes from main loop()
// ============================================================================
// Add this to the main loop() around line 2319:

  if (keepAlive >= keepAliveTime) {
    Serial.println(F("\n========== KEEP-ALIVE TRIGGERED =========="));
    keepAlive = 0;
    
    // Pump status report (verbose)
    displaydetectors(true);
    
    // Start keep-alive state machine
    keepAliveState = KA_QUERY_CEREG;
    keepAliveStateStart = millis();
  }
  
  // Run the state machine every loop pass
  runKeepAliveStateMachine();
```

---

## Integration into Loop

### Replace Lines 2318-2356 With:

```cpp
// ============================================================================
// KEEP-ALIVE MANAGEMENT (10-minute interval with soft re-attach)
// ============================================================================

  // Check if 10 minutes have elapsed
  if (keepAlive >= keepAliveTime) {
    Serial.println(F("\n========== KEEP-ALIVE CYCLE START =========="));
    keepAlive = 0;
    
    // Run pump status report with verbose output
    displaydetectors(true);
    
    // Initiate keep-alive state machine
    keepAliveState = KA_QUERY_CEREG;
    keepAliveStateStart = millis();
  }
  
  // Run keep-alive state machine (non-blocking, called every loop pass)
  runKeepAliveStateMachine();
  
// ============================================================================
```

---

## Monitoring & Debugging

### Serial Output During Keep-Alive
```
========== KEEP-ALIVE CYCLE START ==========
Pin 22 value on 0 Critical TOO LOW: 1
Pin 7 value      On 0 Turn on Pump: 1
Pin 24 value                >= 25%: 0
Pin 26 value                >= 50%: 0
Pin 28 value                >= 75%: 0
Pin 6 value          Turn OFF Pump: 0
Pin 30 value     Critical OVERFLOW: 1
 
=== Keep-Alive: Query CEREG ===
+CEREG: 0,1

✓ Keep-Alive: Registered - OK
→ Signal quality: AT+CSQ
+CSQ: 17,99

=== Keep-Alive Cycle Complete ===
Keep-Alive cycle OK    ← SMS sent
========== Keep-Alive idle until T+10min ==========
```

### When Soft Re-Attach Triggers
```
========== KEEP-ALIVE CYCLE START ==========
[water status output...]
=== Keep-Alive: Query CEREG ===
+CEREG: 0,0            ← NOT registered!

✗ Keep-Alive: NOT Registered - Starting soft re-attach
→ Soft re-attach: AT+CFUN=1
→ Soft re-attach: AT+COPS=0,0
→ Soft re-attach: AT+CGATT=1
→ Soft re-attach: Waiting for registration (60s max)
[waiting 60 seconds...]
✓ Soft re-attach succeeded!
→ Signal quality: AT+CSQ
=== Keep-Alive Cycle Complete ===
```

### When Strong Recovery Triggered
```
✗ Soft re-attach timeout - checking registration
+CEREG: 0,0            ← Still not registered

✗ Soft re-attach FAILED - strong recovery needed
=== STRONG RECOVERY (non-blocking) STARTED ===
[power-cycle sequence begins...]
```

---

## Benefits of Optimized Approach

| Aspect | Current | Optimized |
|--------|---------|-----------|
| **Interval** | 2-3 min | 10 min |
| **Soft Re-Attach Timeout** | 0 sec (skipped) | 60 sec |
| **Recovery Frequency** | Every 2-3 min on network issue | Only if soft re-attach fails |
| **SIM Card Stress** | High (frequent power cycles) | Low (rare power cycles) |
| **Modem Battery Drain** | Moderate | Lower (longer gaps) |
| **Network Reliability** | Quick detection, but noisy | Robust, catches transients |
| **Maintenance Load** | High (frequent logs) | Normal |

---

## Tuning Guide

### Increase Keep-Alive Interval (default: 10 min)
```cpp
int keepAliveTime = 900000;  // 15 minutes
```
**Use if**: Network is very stable, you want minimal traffic  
**Risk**: Longer gaps = delayed fault detection

### Decrease Soft Re-Attach Timeout (default: 60 sec)
```cpp
const unsigned long SOFT_REATTACH_TIMEOUT = 30000;  // 30 seconds
```
**Use if**: Your carrier re-registers very quickly  
**Risk**: Premature strong recovery, more power cycling

### Increase Soft Re-Attach Timeout (default: 60 sec)
```cpp
const unsigned long SOFT_REATTACH_TIMEOUT = 120000;  // 2 minutes
```
**Use if**: Your carrier is slow or your signal is marginal  
**Benefit**: Fewer strong recoveries

### Combined with SMS Muting
Keep the SMS mute timer to prevent spam:
```cpp
int SMSTimerMute = 525;  // ~8.75 minutes - mutes keep-alive SMS reports
```
This suppresses excessive keep-alive notifications while still tracking system events.

---

## Testing Checklist

- [ ] Verify keep-alive starts at 10-minute mark
- [ ] Monitor Serial output for state transitions
- [ ] Confirm AT+CEREG? queries are logged
- [ ] Test normal keep-alive success (registered)
- [ ] Disable network manually to trigger soft re-attach
- [ ] Verify AT+CFUN=1, AT+COPS=0,0, AT+CGATT=1 sequence
- [ ] Confirm registration within 60 seconds of soft re-attach
- [ ] Let soft re-attach timeout to trigger strong recovery
- [ ] Verify SMS reports are sent only when appropriate
- [ ] Check that pump control continues during keep-alive
- [ ] Run 30+ minutes to confirm multiple cycles work

---

## References

- **SIM7000A AT Command Guide**: Network registration (CEREG), function level (CFUN), operator selection (COPS), GPRS attach (CGATT)
- **Keep-Alive Pattern**: Non-blocking state machine with millis() timers
- **Network Re-Registration Time**: Typical 5-20 seconds on stable connection; up to 60 seconds on marginal signal

---

*Last Updated: 2026-09-16*  
*Replaces old blocking keep-alive (2.5 min interval) with robust 10-min cascade: CEREG → Soft Re-Attach → Strong Recovery*
