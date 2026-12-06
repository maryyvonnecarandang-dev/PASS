#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <U8g2lib.h>
#include <Servo.h>
#include <avr/interrupt.h>
#include <math.h>


LiquidCrystal_I2C lcd(0x27, 16, 2);
U8G2_SSD1306_128X64_NONAME_1_SW_I2C oled(U8G2_R0, A3, A2, U8X8_PIN_NONE);
Servo barrier;


const byte PED=4, IR2=2, IR3=3, VIO=9;
const byte BUZZ=5, RED=6, GREEN=7, YELLOW=8;
const byte TRIG=10, ECHO=11, SERVO_PIN=12;


// **********************************************************************
const unsigned long GRACE_MS       = 2500UL; // IR2 arrives <=2.5s after IR1
const float ETA_OVERSPEED_SEC      = 1.50f;  // ETA <1.50s -> OVERSPEED + violation
const float ETA_PASS_MAX_SEC       = 5.50f;  // 1.50 - 5.50s + EARLY -> CAR MAY PASS
const float FAST_START_KMH        = 0.40f;  // labels only; NOT crossing decision
// ***********************************************************************
const float SPEED_GAP_M           = 0.05f;
const float CROSSING_GAP_M        = 0.23f;
const unsigned long NO_CAR_MS     = 4000UL;
const unsigned long CHECKING_CAR_MS = 4000UL;
const unsigned long CLEAR_MS      = 4000UL;
const unsigned long PASS_CLEAR_MS = 2000UL; // 2 seconds AFTER CAR MAY PASS appears
const unsigned long STOP_MS       = 2000UL;
const unsigned long GO_MS         = 10000UL;
const unsigned long VIOLATION_MS  = 500UL;
const unsigned long VIO_CLEAR_MS  = 100UL;
const unsigned long GO_BUZZ_MS    = 200UL;
const unsigned long VIO_BUZZ_MS   = 200UL;
const unsigned long VIO_GAP_MS    = 100UL;
const unsigned long SPEED_TIMEOUT_US = 8000000UL;


// Program states
// WAIT: pedestrian request registered, vehicle situation being evaluated.
enum Mode { IDLE, WAIT, GO };
enum Display { NO_MSG, MEASURE, PASS, STOP, OVER, OLD, ERROR_MSG, STOP_VIO };
enum Path { NO_PATH, OLD_CAR, TIMED_CAR };
Mode mode = IDLE;
Display message = NO_MSG;
Path path = NO_PATH;


// ISR-shared data: no Serial.print() or LCD/OLED calls in interrupts.
volatile unsigned int ir2Hits=0, ir3Hits=0, missedPairs=0;
volatile unsigned int ignoredIR2Retriggers=0; // diagnostic: duplicate IR2 edges while timing
volatile unsigned int ir2WatchEdges=0;        
volatile unsigned long lastIR2Us=0, lastIR3Us=0, lastIR2Ms=0, lastIR3Ms=0;
volatile unsigned long prevIR2Us=0, prevIR3Us=0;
volatile unsigned long speedStartUs=0, speedStartMs=0;
volatile bool timing=false;


// Completed measurement buffer: new IR2 edges cannot erase the last result.
volatile bool pairReady=false;
volatile unsigned long pairStartUs=0, pairEndUs=0, pairStartMs=0;


// Capture D4's initial falling edge, not a delayed main-loop timestamp.
volatile byte lastPortD=0;
volatile bool pedLow=false, pedPulse=false;
volatile unsigned long pedStartUs=0, pedStartMs=0, pedPulseMs=0;


// D9 requires >=12ms LOW to register a vehicle.
volatile bool vioLow=false, vioPulse=false;
volatile unsigned int vioEdges=0; // D9 activity even if the pulse finishes between loops
volatile unsigned long vioStartUs=0;


unsigned int seenIR2=0, seenIR3=0, hitsWhenGo=0;
unsigned long pedAt=0, goAt=0, clearAt=0, vioClearAt=0;
unsigned long lastUltra=0, lastScreen=0, stableAt=0, beepAt=0;
unsigned long violationAt=0, pedClearAt=0, lastWaitLog=0;
unsigned long passClearAt=0;
unsigned long checkingCarAt=0;
bool checkingCarDisplayed=false;  // timer begins when CHECKING CAR is on LCD
bool passDisplayed=false; // true only after LCD actually shows CAR MAY PASS
unsigned int passIR2WatchSnapshot=0;  // IR2-only countdown activity snapshot
unsigned long totalViolations=0, speedViolations=0, stopViolations=0;
float speedKmh=0, etaSeconds=0, distanceCm=-1, referenceCm=-1;
unsigned long travelTimeMs=0; // Measured time from IR2 to IR3, shown on OLED
bool early=false, validSpeed=false, object=false, stationary=false, moving=false;
bool pendingViolation=false, countedThisCar=false, pedArmed=true;
bool fromViolation=false, hazardReported=false;
bool oldCarD9Seen=false;          // D9 is passage, not violation, for OLD_CAR
bool oldCarIR3Seen=false;         // Scenario 7: IR3 must confirm old car before PASS/GO


bool isActive(byte pin) { return digitalRead(pin)==LOW; }
bool speedIRClear() { return !isActive(IR2) && !isActive(IR3); }
bool allIRClear() { return speedIRClear() && !isActive(VIO); }


// Correct even if millis() eventually rolls over; returns false for pre-ped cars.
bool withinGrace(unsigned long vehicleMs) {
  long difference = (long)(vehicleMs - pedAt);
  return difference >= 0 && (unsigned long)difference <= GRACE_MS;
}


void onIR2() {
  unsigned long u=micros();
  if (prevIR2Us && (unsigned long)(u-prevIR2Us)<60000UL) return;
  prevIR2Us=u;
  // Always count the accepted IR2 FALLING edge for CAR MAY PASS's
  // post-message timer, even if we deliberately ignore it for speed timing.
  ++ir2WatchEdges;


  // Lock the FIRST valid IR2 edge until IR3 arrives (or timeout).
  // Otherwise repeated LOW/HIGH pulses from one slow toy car can
  // restart the stopwatch and create false speeds such as 4 km/h.
  if (timing && (unsigned long)(u-speedStartUs)<SPEED_TIMEOUT_US) {
    ++ignoredIR2Retriggers;
    return;
  }


  lastIR2Us=u;
  lastIR2Ms=millis();
  ++ir2Hits;
  speedStartUs=u;
  speedStartMs=lastIR2Ms;
  timing=true;
  // Do NOT clear pairReady here; the previous completed pair is preserved.
}


void onIR3() {
  unsigned long u=micros();
  if (prevIR3Us && (unsigned long)(u-prevIR3Us)<60000UL) return;
  prevIR3Us=u;
  lastIR3Us=u;
  lastIR3Ms=millis();
  ++ir3Hits;
  if (timing) {
    if (!pairReady) {
      pairStartUs=speedStartUs;
      pairStartMs=speedStartMs;
      pairEndUs=u;
      pairReady=true;
    } else {
      ++missedPairs; // More cars arrived than the one-result buffer can hold.
    }
    timing=false;
  }
}


ISR(PCINT2_vect) { // Pedestrian IR sensor on D4
  byte current=PIND;
  bool wasLow=(lastPortD & _BV(PD4))==0;
  bool isLow=(current & _BV(PD4))==0;
  lastPortD=current;
  if (!wasLow && isLow) {
    pedLow=true;
    pedStartUs=micros();
    pedStartMs=millis();
  } else if (wasLow && !isLow && pedLow) {
    if ((unsigned long)(micros()-pedStartUs)>=8000UL) {
      pedPulse=true;
      pedPulseMs=pedStartMs;
    }
    pedLow=false;
  }
}


ISR(PCINT0_vect) { // Violation sensor on D9 (PB1)
  bool low=(PINB & _BV(PB1))==0;
  if (low && !vioLow) {
    vioLow=true;
    ++vioEdges;
    vioStartUs=micros();
  } else if (!low && vioLow) {
    if ((unsigned long)(micros()-vioStartUs)>=12000UL) vioPulse=true;
    vioLow=false;
  }
}


void startWait(unsigned long detectedMs) {
  mode=WAIT;
  pedAt=detectedMs;
  pedArmed=false;
  pedClearAt=0;
  path=NO_PATH;
  message=NO_MSG;
  early=false;
  validSpeed=false;
  countedThisCar=false;
  pendingViolation=false;
  speedKmh=etaSeconds=0;
  travelTimeMs=0;
  clearAt=vioClearAt=beepAt=violationAt=lastWaitLog=0;
  passClearAt=0;
  passDisplayed=false;
  checkingCarAt=0;
  checkingCarDisplayed=false;
  oldCarD9Seen=false;
  oldCarIR3Seen=false;
  object=stationary=moving=false;
  referenceCm=distanceCm=-1;


  unsigned long latest2Ms, latest2Us, latest3Us, latest3Ms;
  unsigned int number2, number3;
  noInterrupts();
  latest2Ms=lastIR2Ms;
  latest2Us=lastIR2Us;
  latest3Us=lastIR3Us;
  latest3Ms=lastIR3Ms;
  number2=ir2Hits;
  number3=ir3Hits;
  pedPulse=false;
  interrupts();


  bool qualifyingNewIR2 = number2 && withinGrace(latest2Ms);
  seenIR2 = qualifyingNewIR2 ? (unsigned int)(number2-1) : number2;
  seenIR3 = number3;
  // Preserve post-ped IR2 measurements, but discard stale pre-ped pairs.
  // Otherwise Scenario 7C's next car could lose its speed measurement.
  noInterrupts();
  if (pairReady && (long)(pairStartMs-pedAt)<0) pairReady=false;
  if (timing && (long)(speedStartMs-pedAt)<0) timing=false;
  interrupts();


  unsigned long nowUs=micros();
  bool oldIR = (latest2Us && (unsigned long)(nowUs-latest2Us)<=4000000UL) ||
               (latest3Us && (unsigned long)(nowUs-latest3Us)<=4000000UL);
  if (!qualifyingNewIR2 && (oldIR || !speedIRClear() || isActive(VIO))) {
    path=OLD_CAR;
    // IR3 must be currently blocked or have fired after pedestrian detection.
    // A stale IR3 hit before the pedestrian is not a new confirmation.
    oldCarIR3Seen=isActive(IR3) ||
      (number3 && (long)(latest3Ms-pedAt)>=0);
    message=oldCarIR3Seen ? PASS : OLD;
    if (oldCarIR3Seen) {
      Serial.println(F("[SCENARIO 7] IR3 confirmed existing car -> CAR MAY PASS"));
    } else {
      Serial.println(F("[SCENARIO 7] Existing car -> CHECKING CAR; waiting for IR3"));
    }
  }


  Serial.print(F("[PED] at=")); Serial.print(pedAt);
  Serial.print(F("ms, preserved_new_IR2=")); Serial.print(qualifyingNewIR2);
  Serial.print(F(", existing_car=")); Serial.println(path==OLD_CAR);
}


void startGo(bool violation=false, bool ir2Only=false, bool oldCarGo=false) {
  // MINIATURE ONLY: each scenario uses its specified sensor rule.
  // TIMED_CAR PASS -> IR2 alone; OLD_CAR -> D9 must be clear.
  // All other paths retain all-IR-clear protection.
  if (ir2Only) {
    if (isActive(IR2)) return;
  } else if (oldCarGo) {
    if (isActive(VIO)) return; // Never lower while D9 is physically blocked.
  } else if (!allIRClear()) return;
  mode=GO;
  goAt=millis();
  pendingViolation=false;
  passDisplayed=false;
  passClearAt=0;
  fromViolation=violation;
  hazardReported=false;
  beepAt=0;
  noInterrupts(); hitsWhenGo=ir2Hits; interrupts();
  barrier.write(80);
  Serial.print(F("[GO] barrier=80 deg, 10-second countdown; violation="));
  Serial.println(violation);
}


// Ultrasonic: 3..50cm and a stable reading for 2s is a proxy for stationary.
// A stable distance does NOT prove a car is physically stopped.
void updateUltrasonic() {
  unsigned long now=millis();
  if ((unsigned long)(now-lastUltra)<100UL) return;
  lastUltra=now;
  digitalWrite(TRIG,LOW); delayMicroseconds(2);
  digitalWrite(TRIG,HIGH); delayMicroseconds(10); digitalWrite(TRIG,LOW);
  unsigned long echo=pulseIn(ECHO,HIGH,20000UL);
  float cm=echo ? echo*0.01715f : -1.0f;
  moving=false;
  if (cm<3 || cm>50) {
    object=stationary=false;
    referenceCm=distanceCm=-1;
    return;
  }
  if (!object) {
    object=true;
    stationary=false;
    referenceCm=cm;
    stableAt=millis();
  } else if (fabsf(cm-referenceCm)>2.0f) {
    moving=true;
    stationary=false;
    referenceCm=cm;
    stableAt=millis();
  }
  distanceCm=cm;
  if ((unsigned long)(millis()-stableAt)>=STOP_MS) stationary=true;
}


void printSpeedCategory() {
  if (etaSeconds < ETA_OVERSPEED_SEC) Serial.print(F("OVERSPEED"));
  else if (etaSeconds > ETA_PASS_MAX_SEC) Serial.print(F("SLOW"));
  else if (speedKmh < FAST_START_KMH) Serial.print(F("MODERATE"));
  else Serial.print(F("FAST"));
}


void readVehicleEvents() {
  unsigned int count2, count3, dropped, duplicateStarts;
  unsigned long ir2TimeMs, ir3TimeMs, startUs, endUs, pairTimeMs;
  bool ready, isTiming;
  noInterrupts();
  duplicateStarts=ignoredIR2Retriggers;
  count2=ir2Hits;
  count3=ir3Hits;
  ir2TimeMs=lastIR2Ms;
  ir3TimeMs=lastIR3Ms;
  ready=pairReady;
  startUs=pairStartUs;
  endUs=pairEndUs;
  pairTimeMs=pairStartMs;
  if (ready) pairReady=false;
  isTiming=timing;
  dropped=missedPairs;
  interrupts();


  if (count2!=seenIR2) {
    seenIR2=count2;
    if (!pendingViolation && message!=OVER) {
      oldCarD9Seen=false;
      oldCarIR3Seen=false;
      path=TIMED_CAR;
      message=MEASURE;
      validSpeed=false;
      early=withinGrace(ir2TimeMs);
      clearAt=0;
      passClearAt=0;
      passDisplayed=false; // new vehicle before PASS countdown starts
      Serial.print(F("[IR2] gap="));
      long difference=(long)(ir2TimeMs-pedAt);
      Serial.print(difference);
      Serial.print(F(" ms, grace=")); Serial.print(GRACE_MS);
      Serial.println(early?F(" -> EARLY"):F(" -> LATE"));
    }
  }


  if (count3!=seenIR3) {
    seenIR3=count3;
    if ((long)(ir3TimeMs-pedAt)>=0 && !pendingViolation &&
        (path==OLD_CAR || (path==NO_PATH && !validSpeed))) {
      path=OLD_CAR;
      if (!oldCarIR3Seen) {
        oldCarIR3Seen=true;
        message=PASS;
        Serial.println(F("[SCENARIO 7] IR3 detected existing car -> CAR MAY PASS; monitor ultrasonic/D9"));
      }
    }
  }


  if (ready && !pendingViolation && message!=OVER) {
    long msAfterPed=(long)(pairTimeMs-pedAt);
    if (msAfterPed<0) {
      Serial.println(F("[IR3] Ignored existing-car measurement before IR1"));
    } else {
      path=TIMED_CAR;
      unsigned long dt=(unsigned long)(endUs-startUs);
      if (dt<2000UL || dt>SPEED_TIMEOUT_US) {
        message=ERROR_MSG;
        validSpeed=false;
        Serial.println(F("[IR3] ERROR invalid time interval"));
      } else {
        // Restart clearance after the LAST speed sensor (IR3), not IR2.
        // This also catches a short IR3 pulse that finished between loops.
        clearAt=0;
        passClearAt=0;
        passDisplayed=false;
        travelTimeMs=(dt+500UL)/1000UL; // Rounded measurement in milliseconds
        speedKmh=(SPEED_GAP_M*3600000.0f)/(float)dt;
        // ETA = 23 cm / (measured speed converted to m/s).
        // Equivalent to 4.6 * travel time for a 23cm / 5cm distance ratio.
        etaSeconds=(CROSSING_GAP_M*3.6f)/speedKmh;
        validSpeed=true;
        early=withinGrace(pairTimeMs);
        // The crossing decision is determined by ETA, not speed thresholds.
        bool passETA=(etaSeconds>=ETA_OVERSPEED_SEC &&
                      etaSeconds<=ETA_PASS_MAX_SEC);
        if (etaSeconds<ETA_OVERSPEED_SEC) {
          message=OVER;
          if (!countedThisCar) {
            countedThisCar=true;
            ++totalViolations;
            ++speedViolations;
            beepAt=millis();
          }
        } else {
          message=(early && passETA) ? PASS : STOP;
          countedThisCar=false;
        }


        Serial.print(F("[IR3] travel=")); Serial.print(dt/1000.0f,1);
        Serial.print(F("ms speed=")); Serial.print(speedKmh,3);
        Serial.print(F("km/h ETA=")); Serial.print(etaSeconds,2);
        Serial.print(F("s category=")); printSpeedCategory();
        Serial.print(F(" LCD="));
        if (message==PASS) Serial.println(F("CAR MAY PASS"));
        else if (message==OVER) Serial.println(F("OVERSPEED VIOL!"));
        else Serial.println(F("STOP / SLOW"));
        Serial.print(F("[CHECK] gap=")); Serial.print(msAfterPed);
        Serial.print(F("ms EARLY=")); Serial.print(early);
        Serial.print(F(" ETA_in_pass_range=")); Serial.print(passETA);
        Serial.print(F(" ETA_overspeed=")); Serial.print(etaSeconds<ETA_OVERSPEED_SEC);
        Serial.print(F(" PASS=")); Serial.println(message==PASS);
        Serial.print(F("[SPEED DEBUG] dt_us=")); Serial.print(dt);
        Serial.print(F(" ignored_duplicate_IR2=")); Serial.print(duplicateStarts);
        Serial.print(F(" missed_pairs=")); Serial.println(dropped);
      }
    }
  }


  // Abandoned measurement: don't leave LCD stuck on MEASURING forever.
  if (isTiming && !ready && mode==WAIT && message==MEASURE) {
    unsigned long initialUs;
    noInterrupts(); initialUs=speedStartUs; interrupts();
    if ((unsigned long)(micros()-initialUs)>SPEED_TIMEOUT_US) {
      noInterrupts(); timing=false; interrupts();
      validSpeed=false;
      message=ERROR_MSG;
      Serial.println(F("[IR3] TIMEOUT: IR3 was not triggered"));
    }
  }
  (void)dropped;
}


void readViolation() {
  bool pulse, blocked;
  unsigned long started;
  noInterrupts();
  pulse=vioPulse;
  vioPulse=false;
  blocked=vioLow;
  started=vioStartUs;
  interrupts();
  bool validHit=pulse ||
    (blocked && (unsigned long)(micros()-started)>=12000UL);
  if (!validHit || pendingViolation || mode!=WAIT) return;


  if (path==OLD_CAR || (path==NO_PATH && !validSpeed)) {
    if (path==NO_PATH) {
      path=OLD_CAR;
      message=OLD;
    }
    if (!oldCarIR3Seen) {
      Serial.println(F("[SCENARIO 7] D9 observed before IR3: still CHECKING CAR, no violation"));
      return;
    }
    message=PASS;
    if (!oldCarD9Seen) {
      oldCarD9Seen=true;
      Serial.println(F("[SCENARIO 7] D9 confirms old car passed; NOT a violation; waiting for D9 clear"));
    }
    return;
  }


  if (path!=TIMED_CAR) return;
  if (message==OVER && countedThisCar) {
    pendingViolation=true; // already counted at IR3
  } else if (message==STOP && validSpeed && !countedThisCar) {
    countedThisCar=true;
    pendingViolation=true;
    message=STOP_VIO;
    ++totalViolations;
    ++stopViolations;
    beepAt=millis();
  }
  if (pendingViolation) {
    violationAt=millis();
    vioClearAt=0;
    lastScreen=violationAt-250UL; // refresh the OLED STOP promptly
    Serial.print(F("[D9] VIOLATION, STOP >=500ms; total="));
    Serial.print(totalViolations);
    Serial.print(F(" speed=")); Serial.print(speedViolations);
    Serial.print(F(" stop=")); Serial.println(stopViolations);
  }
}


void runState() {
  unsigned long now=millis();


  if (mode==IDLE) {
    bool pulse,low; unsigned long pressMs,startUs;
    noInterrupts();
    pulse=pedPulse;
    pressMs=pedPulseMs;
    pedPulse=false;
    low=pedLow;
    startUs=pedStartUs;
    if (!pulse && low) pressMs=pedStartMs;
    interrupts();


    // Re-arm only after the sensor returns HIGH for >=100 ms.
    if (!isActive(PED)) {
      if (!pedClearAt) pedClearAt=now;
      if ((unsigned long)(now-pedClearAt)>=100UL) pedArmed=true;
    } else pedClearAt=0;


    bool heldLongEnough = low &&
      (unsigned long)(micros()-startUs)>=8000UL;
    if (pedArmed && (pulse || heldLongEnough)) startWait(pressMs);
    return;
  }


  if (mode==GO) {
    unsigned int hits;
    noInterrupts(); hits=ir2Hits; interrupts();
    if (!hazardReported && (hits!=hitsWhenGo || (object && moving))) {
      hazardReported=true;
      Serial.println(F("[WARNING] Vehicle activity during pedestrian GO"));
    }
    if ((unsigned long)(now-goAt)>=GO_MS) {
      mode=IDLE;
      message=NO_MSG;
      pedArmed=false;
      pedClearAt=0;
      noInterrupts(); pedPulse=false; interrupts();
      barrier.write(180);
      Serial.println(F("[RESET] pedestrian GO ended; barrier=180"));
    }
    return;
  }


  // SPEED-MEASURED CAR MAY PASS: once shown on LCD, ONLY IR2 is used for the 2-second clearance.
  if (path==TIMED_CAR && message==PASS && passDisplayed && !pendingViolation) {
    unsigned int currentIR2Edges;
    noInterrupts(); currentIR2Edges=ir2WatchEdges; interrupts();
    bool newIR2Event=(currentIR2Edges!=passIR2WatchSnapshot);
    passIR2WatchSnapshot=currentIR2Edges;
    bool ir2Occupied=isActive(IR2);


    if (newIR2Event || ir2Occupied) {
      if (passClearAt) Serial.println(F("[PASS] IR2 detected a car: restarting 2s timer"));
      passClearAt=0;
    } else {
      if (!passClearAt) {
        passClearAt=now;
        Serial.println(F("[PASS] IR2 clear: 2-second countdown START"));
      }
      if ((unsigned long)(now-passClearAt)>=PASS_CLEAR_MS) {
        Serial.println(F("[PASS] IR2 clear for 2s -> PEDESTRIAN GO, barrier=80"));
        startGo(false, true);  // ONLY checks IR2 for this mode
      }
    }
    return;
  }


  // WAIT: speed is updated before D9, so fast cars can be identified even
  // when both interrupt events occur before the next loop iteration.
  if (!pendingViolation) readVehicleEvents();
  readViolation();
  now=millis();


  if (path!=TIMED_CAR || message!=PASS || pendingViolation) {
    passDisplayed=false;
    passClearAt=0;
  }


  // Continuous clearance: reset the clock whenever a sensor sees an object.
  bool clear=allIRClear() && !object;
  if (clear) {
    if (!clearAt) clearAt=now;
  } else clearAt=0;
  if (!isActive(VIO)) {
    if (!vioClearAt) vioClearAt=now;
  } else vioClearAt=0;


  if (pendingViolation) {
    bool delayDone=(unsigned long)(now-violationAt)>=VIOLATION_MS;
    bool d9Clear=vioClearAt && (unsigned long)(now-vioClearAt)>=VIO_CLEAR_MS;
    bool alertDone=!beepAt || (unsigned long)(now-beepAt)>=500UL;
    // MINIATURE ONLY: ultrasound does not block GO after a D9 violation.
    // IR2, IR3, D9 must all be released; the car must clear the sensors.
    if (delayDone && d9Clear && allIRClear() && alertDone) startGo(true);
    else if (!lastWaitLog || (unsigned long)(now-lastWaitLog)>=1000UL) {
      lastWaitLog=now;
      Serial.print(F("[WAIT D9] delay=")); Serial.print(delayDone);
      Serial.print(F(" d9Clear=")); Serial.print(d9Clear);
      Serial.print(F(" irClear=")); Serial.println(allIRClear());
    }
    return;
  }


  // Ultrasonic presence may identify an existing car, but CAR MAY PASS
  // appears ONLY AFTER IR3 detects the car. D9 and ultrasonic may lead
  // to GO only after that IR3 confirmation.
  if (path==NO_PATH && object) {
    path=OLD_CAR;
    message=OLD;
    Serial.println(F("[SCENARIO 7] Ultrasonic sees car -> CHECKING CAR; waiting for IR3"));
  }


  if (path==OLD_CAR) {
    if (!oldCarIR3Seen) {
      message=OLD;
      // Scenario 7 fallback: if IR3 never confirms the existing vehicle,
      // wait 4 seconds AFTER LCD CHECKING CAR appears, then permit GO.
      // IR2, IR3 and D9 must be physically clear at that point.
      // No ultrasonic clearance is imposed for this MINIATURE fallback.
      if (checkingCarDisplayed &&
          (unsigned long)(now-checkingCarAt)>=CHECKING_CAR_MS) {
        if (allIRClear()) {
          Serial.println(F("[CHECKING CAR] 4s completed, IR clear -> GO"));
          startGo();
        } else if (!lastWaitLog ||
                   (unsigned long)(now-lastWaitLog)>=1000UL) {
          lastWaitLog=now;
          Serial.println(F("[CHECKING CAR] 4s done; waiting for IR2/IR3/D9 release"));
        }
      }
      return;
    }
    if (message!=PASS) message=PASS;


    // Option A: IR3 already confirmed; car reaches D9, then releases D9.
    // Waiting 100 ms after release avoids GO while the car is still over D9.
    bool oldCarPassedD9=oldCarD9Seen && !isActive(VIO) &&
      vioClearAt && (unsigned long)(now-vioClearAt)>=VIO_CLEAR_MS;


    // Option B: Ultrasonic sees the car stationary (stable distance >=2s).
    // This is a miniature proxy and is not proof that a real car stopped.
    bool oldCarStopped=object && stationary && !isActive(VIO);


    if (oldCarPassedD9) {
      Serial.println(F("[OLD CAR] D9 passage complete -> GO, NO violation counted"));
      startGo(false, false, true);
    } else if (oldCarStopped) {
      Serial.println(F("[OLD CAR] Ultrasonic stationary >=2s -> GO, NO violation counted"));
      startGo(false, false, true);
    }
    return;
  } else if (path==NO_PATH) {
    // No IR2 trigger AND no ultrasonic car -> GO after 4s from IR1.
    if (clear && (unsigned long)(now-pedAt)>=NO_CAR_MS) {
      Serial.println(F("[NO CAR] No IR2/ultrasonic vehicle for 4s -> GO"));
      startGo();
    }
  } else if (message==STOP && validSpeed) {
    if (object && stationary && allIRClear()) startGo();
  }
  // OVER will remain STOP/RED until D9 detects the violation.
}


void updateOutputs() {
  bool waiting=mode==WAIT, go=mode==GO;
  bool isViolation=message==OVER || message==STOP_VIO || pendingViolation;
  digitalWrite(GREEN,mode==IDLE?HIGH:LOW);
  digitalWrite(RED,(go || (waiting &&
    (isViolation || message==STOP || message==ERROR_MSG)))?HIGH:LOW);
  digitalWrite(YELLOW,(waiting && !isViolation &&
    message!=STOP && message!=ERROR_MSG)?HIGH:LOW);


  // Exactly one short buzz for NORMAL GO (including CAR MAY PASS -> GO).
  // A violation gets exactly TWO short buzzes when detected, without
  // an additional GO buzz later. No repeating buzzer during GO.
  unsigned long elapsed=millis()-beepAt;
  bool violationTwoBuzzes=waiting && beepAt &&
    (elapsed<VIO_BUZZ_MS ||
     (elapsed>=VIO_BUZZ_MS+VIO_GAP_MS &&
      elapsed<2UL*VIO_BUZZ_MS+VIO_GAP_MS));
  bool normalGoOneBuzz=go && !fromViolation &&
    (unsigned long)(millis()-goAt)<GO_BUZZ_MS;
  digitalWrite(BUZZ,(violationTwoBuzzes || normalGoOneBuzz)?HIGH:LOW);
}


void updateDisplays() {
  if ((unsigned long)(millis()-lastScreen)<200UL) return;
  lastScreen=millis();


  const __FlashStringHelper *line=F("WAIT FOR CARS");
  if (mode==IDLE) line=F("VEHICLES: GO");
  else if (mode==GO) line=F("STOP! CROSSING");
  else if (pendingViolation) line=F("PEDESTRIAN STOP");
  else if (message==MEASURE) line=F("MEASURING CAR");
  else if (message==PASS) line=F("CAR MAY PASS");
  else if (message==STOP) line=F("STOP / SLOW");
  else if (message==OVER) line=F("OVERSPEED VIOL!");
  else if (message==OLD) line=F("CHECKING CAR");
  else if (message==STOP_VIO) line=F("VIOLATION!");
  else if (message==ERROR_MSG) line=F("CHECK SPEED IR");


  lcd.setCursor(0,0); lcd.print(F("                "));
  lcd.setCursor(0,0); lcd.print(line);
  // Start Scenario 7's 4s WAIT countdown after CHECKING CAR has actually appeared on the LCD. If IR3 arrives first, the timer isn't used.
  if (mode==WAIT && path==OLD_CAR && !oldCarIR3Seen &&
      message==OLD && !checkingCarDisplayed) {
    checkingCarDisplayed=true;
    checkingCarAt=millis();
    Serial.println(F("[CHECKING CAR] LCD shown; 4s pedestrian WAIT started"));
  }
  // The IR2-only countdown starts ONLY after a speed-measured PASS (Scenario 3).
  // Scenario 7's PASS does not use that timer: IR3 then D9/ultrasonic instead.
  if (mode==WAIT && path==TIMED_CAR && message==PASS && !pendingViolation && !passDisplayed) {
    passDisplayed=true;
    passClearAt=0;
    noInterrupts(); passIR2WatchSnapshot=ir2WatchEdges; interrupts();
    Serial.println(F("[PASS] CAR MAY PASS displayed -> IR2 ONLY for 2s"));
  }
  lcd.setCursor(0,1); lcd.print(F("                "));
  lcd.setCursor(0,1);
  if (mode==GO) {
    unsigned long elapsed=millis()-goAt;
    lcd.print(F("GO "));
    lcd.print(elapsed<GO_MS ? (GO_MS-elapsed+999UL)/1000UL : 0);
    lcd.print(F(" sec"));
  } else if (mode==WAIT && path==OLD_CAR && message==OLD && !oldCarIR3Seen) {
    if (checkingCarDisplayed) {
      unsigned long elapsed=(unsigned long)(millis()-checkingCarAt);
      unsigned long left=elapsed<CHECKING_CAR_MS ? CHECKING_CAR_MS-elapsed : 0;
      lcd.print(F("PED WAIT "));
      lcd.print((left+999UL)/1000UL);
      lcd.print(F("s"));
    } else lcd.print(F("PEDESTRIAN WAIT"));
  } else if (mode==WAIT && path==TIMED_CAR && message==PASS && passDisplayed) {
    if (passClearAt) {
      unsigned long elapsed=(unsigned long)(millis()-passClearAt);
      unsigned long left=elapsed<PASS_CLEAR_MS ? PASS_CLEAR_MS-elapsed : 0;
      lcd.print(F("IR2 CLEAR "));
      lcd.print((left+999UL)/1000UL);
      lcd.print(F("s"));
    } else lcd.print(F("CHECKING IR2"));
  } else if (mode==WAIT && validSpeed) {
    lcd.print(speedKmh,2); lcd.print(F(" km/h"));
  } else {
    lcd.print(mode==IDLE?F("SYSTEM IDLE"):F("PEDESTRIAN WAIT"));
  }


  oled.firstPage();
  do {
    oled.setFont(u8g2_font_6x10_tr);
    oled.drawStr((128 - oled.getStrWidth("PASS")) / 2, 11, "PASS");


    const char* status = mode==IDLE ? "READY" :
                         mode==GO ? "GO" :
                         pendingViolation ? "STOP" : "WAIT";
    bool showingMeasurements = mode==WAIT && validSpeed && !pendingViolation;
    if (showingMeasurements) {
      oled.setFont(u8g2_font_ncenB12_tr);
      oled.drawStr((128 - oled.getStrWidth(status)) / 2, 31, status);
    } else {
      oled.setFont(u8g2_font_ncenB18_tr);
      oled.drawStr((128 - oled.getStrWidth(status)) / 2, 39, status);
    }


    oled.setFont(u8g2_font_6x10_tr);
    if (mode==GO) {
      unsigned long elapsed=millis()-goAt;
      oled.setCursor(12,57);
      oled.print(F("Remaining "));
      oled.print(elapsed<GO_MS ? (GO_MS-elapsed+999UL)/1000UL : 0);
      oled.print(F("s"));
    } else if (pendingViolation) {
      oled.setCursor(12,57);
      oled.print(F("Do not cross yet"));
    } else if (mode==WAIT && path==OLD_CAR && message==OLD && !oldCarIR3Seen) {
      oled.setCursor(12,57);
      if (checkingCarDisplayed) {
        unsigned long elapsed=(unsigned long)(millis()-checkingCarAt);
        unsigned long left=elapsed<CHECKING_CAR_MS ? CHECKING_CAR_MS-elapsed : 0;
        oled.print(F("Pedestrian WAIT "));
        oled.print((left+999UL)/1000UL);
        oled.print(F("s"));
      } else oled.print(F("Pedestrian WAIT"));
    } else if (mode==WAIT && validSpeed) {
      // Line 1 fits speed and the measured IR2-to-IR3 travel time.
      // Example: "0.45km/h T:400ms" (<128 pixels with the 6x10 font).
      oled.setCursor(9,43);
      oled.print(speedKmh,2);
      oled.print(F("km/h T:"));
      oled.print(travelTimeMs);
      oled.print(F("ms"));


      // Line 2: ETA to the crossing (23 cm), now also the decision threshold.
      oled.setCursor(9,53);
      oled.print(F("ETA: "));
      oled.print(etaSeconds,2);
      oled.print(F("s"));


      // Line 3: preserve the post-CAR MAY PASS IR2-only countdown.
      if (path==TIMED_CAR && message==PASS && passDisplayed) {
        oled.setCursor(9,63);
        if (passClearAt) {
          unsigned long elapsed=(unsigned long)(millis()-passClearAt);
          unsigned long left=elapsed<PASS_CLEAR_MS ? PASS_CLEAR_MS-elapsed : 0;
          oled.print(F("IR2 clear "));
          oled.print((left+999UL)/1000UL);
          oled.print(F("s"));
        } else oled.print(F("Checking IR2..."));
      }
    } else {
      oled.setCursor(12,57);
      oled.print(mode==IDLE?F("Stand near sensor"):F("Do not cross"));
    }
  } while (oled.nextPage());
}


void setup() {
  Serial.begin(9600);
  pinMode(PED,INPUT_PULLUP);
  pinMode(IR2,INPUT_PULLUP);
  pinMode(IR3,INPUT_PULLUP);
  pinMode(VIO,INPUT_PULLUP);
  pinMode(TRIG,OUTPUT); pinMode(ECHO,INPUT);
  pinMode(BUZZ,OUTPUT); pinMode(RED,OUTPUT);
  pinMode(GREEN,OUTPUT); pinMode(YELLOW,OUTPUT);
  digitalWrite(BUZZ,LOW);
  barrier.attach(SERVO_PIN);
  barrier.write(180);
  Wire.begin(); lcd.init(); lcd.backlight(); oled.begin();
  attachInterrupt(digitalPinToInterrupt(IR2),onIR2,FALLING);
  attachInterrupt(digitalPinToInterrupt(IR3),onIR3,FALLING);


  noInterrupts();
  lastPortD=PIND;
  pedLow=(lastPortD & _BV(PD4))==0;
  pedStartUs=micros(); pedStartMs=millis();
  PCMSK2 |= _BV(PCINT20); // D4
  PCICR  |= _BV(PCIE2);
  vioLow=(PINB & _BV(PB1))==0;
  vioStartUs=micros();
  PCMSK0 |= _BV(PCINT1);  // D9
  PCICR  |= _BV(PCIE0);
  interrupts();


  Serial.println(F("=== PASS MINIATURE / ETA-BASED DECISIONS ==="));
  Serial.print(F("GRACE=")); Serial.print(GRACE_MS);
  Serial.print(F("ms; ETA_OVERSPEED<")); Serial.print(ETA_OVERSPEED_SEC,2);
  Serial.print(F("s; ETA_PASS_MAX=")); Serial.print(ETA_PASS_MAX_SEC,2);
  Serial.println(F("s (23cm to crossing)"));
  Serial.println(F("IR2-IR3: 5cm; IR3-crossing: 23cm; servo GO: 80 deg"));
  Serial.println(F("SPEED PASS: only IR2 quiet for 2s -> GO; ULTRA PASS: moving WAIT, stationary 2s -> GO"));
  Serial.println(F("NO IR2 + no car: GO after 4s; OVERSPEED ETA<1.50s (~<326ms IR2->IR3)"));
  Serial.println(F("SCENARIO 7: CHECKING CAR waits 4s -> GO if IR clear (if no IR3)"));
  Serial.println(F("If IR3 triggers before 4s: CAR MAY PASS, then D9/ultrasonic evaluation"));
  Serial.println(F("SCENARIO 7 after IR3: D9 passage + 100ms clear OR ultrasonic stationary 2s -> GO"));
  Serial.println(F("D9 for OLD CAR is NOT a violation; D9 for measured STOP/OVER is a violation"));
  Serial.println(F("Watch [CHECK] EARLY=1 ETA_in_pass_range=1 PASS=1"));
  Serial.println(F("Speed timing: FIRST IR2 pulse locked until IR3; watch [SPEED DEBUG]"));
  Serial.println(F("BUZZER: normal GO = 1x 200ms; violation = 2x 200ms, 100ms gap"));
}


void loop() {
  // Include GO so approaching activity can be reported during crossing.
  if (mode==WAIT || mode==GO) updateUltrasonic();
  runState();
  updateOutputs();
  updateDisplays();
}
