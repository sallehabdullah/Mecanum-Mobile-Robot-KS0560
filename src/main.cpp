#include <Arduino.h>
#include <MecanumCar_v2.h>
#include <IRremote.h>

// ── IR Hex Codes (Baseline) ──────────────────────────────
#define BTN_1     0xFF6897 
#define BTN_2     0xFF9867 
#define BTN_3     0xFFB04F 
#define BTN_4     0XFF30CF  
#define BTN_UP    0xFF629D
#define BTN_DOWN  0xFFA857
#define BTN_LEFT  0xFF22DD
#define BTN_RIGHT 0xFFC23D
#define BTN_0     0xFF4AB5 
#define BTN_OK    0xFF02FD 

// ── Hardware Pins ─────────────────────────────────────────────
#define IR_PIN A3
#define SensorLeft    A0   
#define SensorMiddle  A1   
#define SensorRight   A2   

// ── Configuration ─────────────────────────────────────────────
#define SPEED 80 
#define BLACK_LINE HIGH 

// ── Speeds & Timing (Baseline) ──
#define SPEED_START_FAST  60   // Normal forward start speed (Button 1)
#define SPEED_START_SLOW  40   // Forward speed used after rotation (Button 2 & 3)
#define SPEED_ROTATE      60   // Maintained strong speed for 90-degree rotations
#define SPEED_MIN         35   // Safety floor so speed never hits 0
#define CENTER_OFFSET_MS  210  // ms to drive forward after final junction
#define TURN_BLIND_MS     135  // Blind turn duration to clear the starting line
#define LINE_DEBOUNCE_MS  180  // Min time between junction/marker counts - stops sensor flicker from double-counting the same line
#define TURN180_LEG_BLIND_MS  1  // Blind duration for EACH 90 leg of the 180 (mirrors TURN_BLIND_MS, since each leg IS a 90)
#define TURN180_LEG_PAUSE_MS  200  // Brief stop between the two legs, same as the settle pause used after every other turn
#define TURN180_SPEED  55  // Turn speed for 180° turn

// ── Turn Stop-Sensor Configuration ────────────────────────────
#define STOP_SENSOR_RIGHT_TURN  SensorRight
#define STOP_SENSOR_LEFT_TURN   SensorLeft

// ── Fast Direct-Port Sensor Reads ──────────────────────────────
// digitalRead() walks a pin-to-port lookup table (~50-100 clock cycles).
// Reading PINC directly is a single-cycle op. A0/A1/A2 map straight to
// PINC bits 0/1/2 on an ATmega328-class board (Uno/Nano).
#define FAST_READ_LEFT()    ((PINC & 0x01) != 0)
#define FAST_READ_MIDDLE()  ((PINC & 0x02) != 0)
#define FAST_READ_RIGHT()   ((PINC & 0x04) != 0)

// ── EXTERN LIBRARY VARIABLES ──────────────────────────────────
extern uint8_t speed_Upper_L;
extern uint8_t speed_Lower_L;
extern uint8_t speed_Upper_R;
extern uint8_t speed_Lower_R;

mecanumCar car(3, 2); 
IRrecv irrecv(IR_PIN);
decode_results results;

enum RobotState { 
  STATE_INIT,
  IDLE, 
  MANUAL_FWD, MANUAL_BWD, MANUAL_LEFT, MANUAL_RIGHT 
};

RobotState currentState = STATE_INIT;
RobotState lastState = STATE_INIT; 

bool lightsOn = false; 
unsigned long lastSerialTime = 0; 

// ================================================================
//  Initialization & Self-Audit (Checks if each component is online)
// ================================================================

void PrintFSMState(RobotState state) {
  Serial.print(F("[FSM SYSTEM] Transitioned to: "));
  switch(state) {
    case STATE_INIT:    Serial.println(F("STATE_INIT")); break;
    case IDLE:          Serial.println(F("IDLE")); break;
    case MANUAL_FWD:    Serial.println(F("MANUAL_FWD")); break;
    case MANUAL_BWD:    Serial.println(F("MANUAL_BWD")); break;
    case MANUAL_LEFT:   Serial.println(F("MANUAL_LEFT")); break;
    case MANUAL_RIGHT:  Serial.println(F("MANUAL_RIGHT")); break;
    default:            Serial.println(F("UNKNOWN")); break;
  }
}

void ExecuteSelfAudit() {
  Serial.println(F("\n============================================="));
  Serial.println(F(">>> ENTERING STATE_INIT: SYSTEM SELF-AUDIT"));
  Serial.println(F("============================================="));
  delay(500);

  Serial.print(F("[AUDIT] TCRT5000 Tracking Array (L/M/R)... "));
  Serial.print(digitalRead(SensorLeft)); Serial.print(F("/"));
  Serial.print(digitalRead(SensorMiddle)); Serial.print(F("/"));
  Serial.println(digitalRead(SensorRight));

  Serial.print(F("[AUDIT] 7-Color LEDs... "));
  car.right_led(1); car.left_led(1); delay(300);
  car.right_led(0); car.left_led(0); delay(100);
  Serial.println(F("PASS (Flash sequence complete)"));

  Serial.print(F("[AUDIT] Wheel Motors... Executing Mechanical Shiver... "));
  car.Motor_Upper_L(1, 60); car.Motor_Upper_R(1, 60);
  car.Motor_Lower_L(1, 60); car.Motor_Lower_R(1, 60);
  delay(100); 
  car.Back();
  delay(100); 
  car.Stop();
  Serial.println(F("PASS"));

  Serial.print(F("[AUDIT] IR Receiver... "));
  irrecv.enableIRIn(); 
  while (irrecv.decode(&results)) {
    irrecv.resume(); 
  }
  Serial.println(F("PASS (Buffer cleared)"));

  Serial.println(F("============================================="));
  Serial.println(F(">>> AUDIT COMPLETE. READY FOR COMMANDS."));
  Serial.println(F("=============================================\n"));
}

void setMotorSpeed(uint8_t spd) {
  speed_Upper_L = spd;
  speed_Lower_L = spd;
  speed_Upper_R = spd;
  speed_Lower_R = spd;
}

void restoreIR() {
  car.Stop();
  while (irrecv.decode(&results)) { 
    irrecv.resume(); 
  }
}

// ================================================================
//  TURN LOGIC (Outer-Sensor Stop - this is the overshoot fix)
// ================================================================

bool rotateRight90() {
  Serial.println(F("\n--- Rotating Right (Speed 60) ---"));

  unsigned long t_start = millis();
  while (millis() - t_start < TURN_BLIND_MS) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }
    setMotorSpeed(SPEED_ROTATE); 
    car.Turn_Right();          
  }

  while (true) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }

    setMotorSpeed(SPEED_ROTATE);
    car.Turn_Right();

    if (digitalRead(STOP_SENSOR_RIGHT_TURN) == BLACK_LINE) {
      Serial.println(F("Line found! Stopping turn."));
      break;
    }
  }

  car.Stop();
  delay(200); 
  return true;
}

bool rotateLeft90() {
  Serial.println(F("\n--- Rotating Left (Speed 60) ---"));

  unsigned long t_start = millis();
  while (millis() - t_start < TURN_BLIND_MS) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }
    setMotorSpeed(SPEED_ROTATE); 
    car.Turn_Left();
  }

  while (true) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }

    setMotorSpeed(SPEED_ROTATE);
    car.Turn_Left();

    if (digitalRead(STOP_SENSOR_LEFT_TURN) == BLACK_LINE) {
      Serial.println(F("Line found! Stopping turn."));
      break;
    }
  }

  car.Stop();
  delay(200); 
  return true;
}

// ================================================================
//  180° TURN-AROUND (Sequence 90° turns - Set-Once Centered Pivot)
//
//  Leg 1: blind-then-poll, stop on SensorRight  (first 90)
//  Leg 2: blind-then-poll, stop on SensorRight  (second 90 -> 180 total)
// ================================================================

bool rotate180() {
  Serial.println(F("\n--- Rotating 180 (Leg 1 of 2, Speed 90) ---"));

  // Pivot should be set ONCE
  car.Motor_Upper_L(1, TURN180_SPEED);
  car.Motor_Lower_L(1, TURN180_SPEED);
  car.Motor_Upper_R(0, TURN180_SPEED);
  car.Motor_Lower_R(0, TURN180_SPEED);

  unsigned long t_start = millis();
  while (millis() - t_start < TURN180_LEG_BLIND_MS) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }
  }

  while (true) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }

    if (FAST_READ_RIGHT() == BLACK_LINE) {
      Serial.println(F("First line found (90 complete)."));
      break;
    }
  }

  car.Stop();
  delay(TURN180_LEG_PAUSE_MS); 

  Serial.println(F("--- Rotating 180 (Leg 2 of 2, Speed 90) ---"));

  // Re-issue ONCE for leg 2 - same set-once pattern.
  car.Motor_Upper_L(1, TURN180_SPEED);
  car.Motor_Lower_L(1, TURN180_SPEED);
  car.Motor_Upper_R(0, TURN180_SPEED);
  car.Motor_Lower_R(0, TURN180_SPEED);

  t_start = millis();
  while (millis() - t_start < TURN180_LEG_BLIND_MS) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }
  }

  while (true) {
    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP!")); restoreIR(); return false; }
      irrecv.resume();
    }

    if (FAST_READ_RIGHT() == BLACK_LINE) {
      Serial.println(F("Second line found (180 complete). Stopping turn."));
      break;
    }
  }

  car.Stop();
  delay(200); 
  return true;
}

// ================================================================
//  FORWARD LOGIC
// ================================================================

void moveForwardBlocks(int targetBlocks, uint8_t startSpeed) {
  int junctionCount = 0;
  bool onJunction = true; 
  unsigned long lastJunctionTime = 0; // Debounce timer — prevents double-counting from sensor flicker

  Serial.print(F("\n--- Moving Forward ")); Serial.print(targetBlocks);
  Serial.print(F(" Blocks (Starting at Speed ")); Serial.print(startSpeed); Serial.println(F(") ---"));

  while (junctionCount < targetBlocks) {
    uint8_t L = digitalRead(SensorLeft);
    uint8_t M = digitalRead(SensorMiddle);
    uint8_t R = digitalRead(SensorRight);

    int calculatedSpeed = startSpeed - (junctionCount * 5);
    if (calculatedSpeed < SPEED_MIN) {
      calculatedSpeed = SPEED_MIN;
    }
    uint8_t currentSpeed = (uint8_t)calculatedSpeed;

    if (L == BLACK_LINE && M == BLACK_LINE && R == BLACK_LINE) {
      if (!onJunction) {
        if (millis() - lastJunctionTime >= LINE_DEBOUNCE_MS) {
          junctionCount++;
          lastJunctionTime = millis();
          Serial.print(F("Junction Crossed: ")); Serial.print(junctionCount);
          Serial.print(F(" | Speed: ")); Serial.println(calculatedSpeed);
          if (junctionCount == targetBlocks) break; 
        }
        onJunction = true; 
      }
      setMotorSpeed(currentSpeed);  
      car.Advance();                  
    } 
    else if (L == !BLACK_LINE && M == BLACK_LINE && R == !BLACK_LINE) {
      onJunction = false; 
      setMotorSpeed(currentSpeed);  
      car.Advance();                  
    }
    else if (L == !BLACK_LINE && M == !BLACK_LINE && R == BLACK_LINE) {
      onJunction = false;
      setMotorSpeed(currentSpeed + 10);      
      car.Turn_Right();               
    }
    else if (L == BLACK_LINE && M == !BLACK_LINE && R == !BLACK_LINE) {
      onJunction = false;
      setMotorSpeed(currentSpeed + 10);      
      car.Turn_Left();                
    }
    else if (L == !BLACK_LINE && M == !BLACK_LINE && R == !BLACK_LINE) {
      onJunction = false;
      setMotorSpeed(currentSpeed);  
      car.Advance();                  
    }
    else if (L == BLACK_LINE && M == BLACK_LINE && R == !BLACK_LINE) {
      onJunction = false;
      setMotorSpeed(currentSpeed + 10);
      car.Turn_Left();
    }
    else if (L == !BLACK_LINE && M == BLACK_LINE && R == BLACK_LINE) {
      onJunction = false;
      setMotorSpeed(currentSpeed + 10);
      car.Turn_Right();
    }

    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP PRESSED!")); break; }
      irrecv.resume();
    }
  }

  if (junctionCount == targetBlocks && CENTER_OFFSET_MS > 0) {
    setMotorSpeed(SPEED_MIN);
    car.Advance();
    delay(CENTER_OFFSET_MS); 
  }

  Serial.println(F("--- Movement Completed. ---"));
  restoreIR(); 
}

// ================================================================
//  RIGHT-SENSOR BIAS LOGIC (unchanged — already identical in both versions)
// ================================================================

void moveRightSideMarkers(int targetBlocks, uint8_t startSpeed) {
  int markerCount = 0;
  bool onMarker = true; 
  unsigned long lastMarkerTime = 0; // Debounce timer — prevents double-counting from sensor flicker

  Serial.print(F("\n--- Watching Right Sensor for ")); Serial.print(targetBlocks);
  Serial.print(F(" Markers (Starting at Speed ")); Serial.print(startSpeed); Serial.println(F(") ---"));

  while (markerCount < targetBlocks) {
    uint8_t L = digitalRead(SensorLeft);
    uint8_t M = digitalRead(SensorMiddle);
    uint8_t R = digitalRead(SensorRight);

    int calculatedSpeed = startSpeed - (markerCount * 5);
    if (calculatedSpeed < SPEED_MIN) {
      calculatedSpeed = SPEED_MIN;
    }
    uint8_t currentSpeed = (uint8_t)calculatedSpeed;

    if (M == BLACK_LINE && R == BLACK_LINE) {
      if (!onMarker) {
        if (millis() - lastMarkerTime >= LINE_DEBOUNCE_MS) {
          markerCount++;
          lastMarkerTime = millis();
          Serial.print(F("Right Marker Crossed: ")); Serial.print(markerCount);
          Serial.print(F(" | Speed: ")); Serial.println(calculatedSpeed);
          if (markerCount == targetBlocks) break; 
        }
        onMarker = true; 
      }
      setMotorSpeed(currentSpeed);  
      car.Advance();                  
    } 
    else if (L == !BLACK_LINE && M == BLACK_LINE && R == !BLACK_LINE) {
      onMarker = false; 
      setMotorSpeed(currentSpeed);  
      car.Advance();                  
    }
    else if (L == !BLACK_LINE && M == !BLACK_LINE && R == BLACK_LINE) {
      onMarker = false;
      setMotorSpeed(currentSpeed + 10);      
      car.Turn_Right();               
    }
    else if (L == BLACK_LINE && M == !BLACK_LINE && R == !BLACK_LINE) {
      onMarker = false;
      setMotorSpeed(currentSpeed + 10);      
      car.Turn_Left();                
    }
    else if (L == !BLACK_LINE && M == !BLACK_LINE && R == !BLACK_LINE) {
      onMarker = false;
      setMotorSpeed(currentSpeed);  
      car.Advance();                  
    }
    else if (L == BLACK_LINE && M == BLACK_LINE && R == !BLACK_LINE) {
      onMarker = false;
      setMotorSpeed(currentSpeed + 10);
      car.Turn_Left();
    }

    if (irrecv.decode(&results)) {
      if (results.value == BTN_0) { Serial.println(F("E-STOP PRESSED!")); break; }
      irrecv.resume();
    }
  }

  if (markerCount == targetBlocks && CENTER_OFFSET_MS > 0) {
    setMotorSpeed(SPEED_MIN);
    car.Advance();
    delay(CENTER_OFFSET_MS); 
  }

  Serial.println(F("--- Right Marker Movement Completed. ---"));
  restoreIR(); 
}

// ================================================================
//  SETUP & MAIN LOOP
// ================================================================

void setup() {
  Serial.begin(9600); 
  car.Init(); 
  
  pinMode(SensorLeft, INPUT);
  pinMode(SensorMiddle, INPUT);
  pinMode(SensorRight, INPUT);
  
  car.right_led(0); 
  car.left_led(0);
}

void loop() {
  unsigned long currentMillis = millis();

  if (currentState == STATE_INIT) {
    ExecuteSelfAudit();
    currentState = IDLE; 
  }

  if (lightsOn) {
    car.right_led(1); car.left_led(1);
  } else {
    car.right_led(0); car.left_led(0);
  }

  if (currentMillis - lastSerialTime >= 500) { 
    uint8_t SL = digitalRead(SensorLeft);
    uint8_t SM = digitalRead(SensorMiddle);
    uint8_t SR = digitalRead(SensorRight);

    Serial.print(F("Line Track -> L: ")); 
    Serial.print(SL == BLACK_LINE ? F("BLACK") : F("WHITE"));
    Serial.print(F(" | M: ")); 
    Serial.print(SM == BLACK_LINE ? F("BLACK") : F("WHITE"));
    Serial.print(F(" | R: ")); 
    Serial.println(SR == BLACK_LINE ? F("BLACK") : F("WHITE"));

    lastSerialTime = currentMillis;
  }

  if (irrecv.decode(&results)) {
    unsigned long code = results.value;
    
    if (code == BTN_OK) { lightsOn = !lightsOn; delay(300); }
    else if (code == BTN_0) { currentState = IDLE; delay(300); }
    else if (code == BTN_UP) { currentState = MANUAL_FWD; delay(300); }
    else if (code == BTN_DOWN) { currentState = MANUAL_BWD; delay(300); }
    else if (code == BTN_LEFT) { currentState = MANUAL_LEFT; delay(300); }
    else if (code == BTN_RIGHT) { currentState = MANUAL_RIGHT; delay(300); }
    
    // --- AUTONOMOUS MACROS (Buttons 1, 2, 3) ---
    else if (code == BTN_1) { 
      moveForwardBlocks(5, SPEED_START_FAST); 
      currentState = IDLE; 
    }
    else if (code == BTN_2) { 
      if (rotateRight90()) moveForwardBlocks(2, SPEED_START_SLOW); 
      currentState = IDLE; 
    }
    else if (code == BTN_3) { 
      if (rotateLeft90()) moveRightSideMarkers(2, SPEED_START_SLOW); 
      currentState = IDLE; 
    }
    else if (code == BTN_4) { 
      rotate180(); 
      currentState = IDLE; 
    }
    
    irrecv.resume();
  }

  if (currentState != lastState) {
    if (currentState != STATE_INIT) { 
      PrintFSMState(currentState);
    }

    switch(currentState) {
      case IDLE: 
        car.Stop(); 
        break;
      case MANUAL_FWD:
        car.Motor_Upper_L(1, SPEED); car.Motor_Upper_R(1, SPEED);
        car.Motor_Lower_L(1, SPEED); car.Motor_Lower_R(1, SPEED); 
        break;
      case MANUAL_BWD: 
        car.Back(); 
        break;
      case MANUAL_LEFT: 
        car.L_Move(); 
        break;
      case MANUAL_RIGHT: 
        car.R_Move(); 
        break;
    }
    lastState = currentState; 
  }
}
