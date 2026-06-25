#include <Arduino.h>
#include <MecanumCar_v2.h>
#include <IRremote.h>
#include <Servo.h> 

// ── IR Hex Codes ──────────────────────────────────────────────
#define BTN_1     0xFF6897   // Start line tracking
#define BTN_0     0xFF4AB5   // Stop -> IDLE (manual override; no auto wall-stop anymore)
#define BTN_OK    0xFF02FD   // Toggle status LEDs

// ── Hardware Pins ─────────────────────────────────────────────
#define IR_PIN A3
#define SensorLeft    A0   
#define SensorMiddle  A1   
#define SensorRight   A2   
#define GripperPin    9    

// ── TCS3200 Color Sensor Pins ─────────────────────────────────
#define S0 4
#define S1 5
#define S2 6
#define S3 7
#define sensorOut 8

// ── Configuration ─────────────────────────────────────────────
#define SPEED 60          // Base driving speed
#define TURN_BOOST 10     // Speed added to outer wheels during drift correction

// ── EXTERN LIBRARY VARIABLES ──────────────────────────────────
extern uint8_t speed_Upper_L;
extern uint8_t speed_Lower_L;
extern uint8_t speed_Upper_R;
extern uint8_t speed_Lower_R;

mecanumCar car(3, 2); 
IRrecv irrecv(IR_PIN);
decode_results results;
Servo gripper;

enum RobotState { 
  STATE_INIT,
  IDLE, 
  MOVE_1 // Standard Line Tracking
};

enum ColorDetected { NONE, RED, GREEN, BLUE };

RobotState currentState = STATE_INIT;
RobotState lastState = STATE_INIT; 

bool lightsOn = false; 
unsigned long lastColorTime = 0;

ColorDetected currentDetectedColor = NONE; 

int rawR = 0;
int rawG = 0;
int rawB = 0;

// ================================================================
//  HELPERS
// ================================================================

void setMotorSpeed(uint8_t spd) {
  speed_Upper_L = spd;
  speed_Lower_L = spd;
  speed_Upper_R = spd;
  speed_Lower_R = spd;
}

ColorDetected IdentifyColor() {
  car.right_led(0); 
  car.left_led(0);
  delay(10); 

  digitalWrite(S2, LOW); digitalWrite(S3, LOW); delay(15); 
  rawR = pulseIn(sensorOut, LOW, 20000); 
  
  digitalWrite(S2, HIGH); digitalWrite(S3, HIGH); delay(15); 
  rawG = pulseIn(sensorOut, LOW, 20000);
  
  digitalWrite(S2, LOW); digitalWrite(S3, HIGH); delay(15); 
  rawB = pulseIn(sensorOut, LOW, 20000);

  if (rawR == 0 || rawG == 0 || rawB == 0) return NONE;
  if (rawR > 350 && rawG > 350 && rawB > 350) return NONE; 

  if (rawR < (rawG - 15) && rawR < (rawB - 15)) return RED;
  else if (rawG < (rawR - 15) && rawG < (rawB - 15)) return GREEN;
  else if (rawB < (rawR - 15) && rawB < (rawG - 15)) return BLUE;

  return NONE;
}

void PrintFSMState(RobotState state) {
  Serial.print(F("[FSM SYSTEM] Transitioned to: "));
  switch(state) {
    case STATE_INIT: Serial.println(F("STATE_INIT")); break;
    case IDLE:        Serial.println(F("IDLE")); break;
    case MOVE_1:      Serial.println(F("MOVE_1 (Line Tracking)")); break;
    default:          Serial.println(F("UNKNOWN")); break;
  }
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(9600); 
  car.Init(); 
  gripper.attach(GripperPin);
  
  pinMode(SensorLeft, INPUT);
  pinMode(SensorMiddle, INPUT);
  pinMode(SensorRight, INPUT);

  pinMode(S0, OUTPUT); pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT); pinMode(S3, OUTPUT);
  pinMode(sensorOut, INPUT);
  
  digitalWrite(S0, HIGH); digitalWrite(S1, LOW); 
  
  irrecv.enableIRIn();
}

// ================================================================
//  MAIN LOOP
// ================================================================
void loop() {
  unsigned long currentMillis = millis();

  if (currentState == STATE_INIT) {
    currentState = IDLE; 
  }

  // 1. Color Detection & LED Patterns
  // Paused while line tracking so its blocking pulseIn()/delay() calls
  // don't steal the loop time the TCRT5000 correction logic needs.
  if (currentState != MOVE_1 && (currentMillis - lastColorTime >= 100)) { 
    currentDetectedColor = IdentifyColor(); 
    
    if (lightsOn) {
      car.right_led(1); car.left_led(1);
    } 
    else {
      switch(currentDetectedColor) {
        case NONE:  car.right_led(0); car.left_led(0); break;
        case GREEN: car.right_led(1); car.left_led(1); break;
        case RED:
          if ((currentMillis / 100) % 2 == 0) { car.right_led(1); car.left_led(1); } 
          else { car.right_led(0); car.left_led(0); } break;
        case BLUE:
          if ((currentMillis / 500) % 2 == 0) { car.right_led(1); car.left_led(1); } 
          else { car.right_led(0); car.left_led(0); } break;
      }
    }
    lastColorTime = currentMillis;
  }

  // 2. Digital Perception Block (IR Remote)
  if (irrecv.decode(&results)) {
    unsigned long code = results.value;
    
    if (code == BTN_OK) { lightsOn = !lightsOn; delay(300); }
    else if (code == BTN_0) { currentState = IDLE; delay(300); }
    else if (code == BTN_1) { currentState = MOVE_1; delay(300); } 
    
    irrecv.resume();
  }

  // 3. Line Tracking Logic
  if (currentState == MOVE_1) {
    uint8_t L = digitalRead(SensorLeft);
    uint8_t M = digitalRead(SensorMiddle);
    uint8_t R = digitalRead(SensorRight);

    if (L == HIGH && M == HIGH && R == HIGH) {
      setMotorSpeed(SPEED); car.Advance();
    } else if (L == LOW && M == HIGH && R == LOW) {
      setMotorSpeed(SPEED); car.Advance();
    } else if (L == LOW && M == LOW && R == HIGH) {
      setMotorSpeed(SPEED + TURN_BOOST); car.Turn_Right();
    } else if (L == HIGH && M == LOW && R == LOW) {
      setMotorSpeed(SPEED + TURN_BOOST); car.Turn_Left();
    } else if (L == LOW && M == LOW && R == LOW) {
      setMotorSpeed(SPEED); car.Advance(); 
    } else if (L == HIGH && M == HIGH && R == LOW) {
      setMotorSpeed(SPEED + TURN_BOOST); car.Turn_Left();
    } else if (L == LOW && M == HIGH && R == HIGH) {
      setMotorSpeed(SPEED + TURN_BOOST); car.Turn_Right();
    }
  }

  // 4. FSM Monitor & Static Logic Execution
  if (currentState != lastState) {
    if (currentState != STATE_INIT) { 
      PrintFSMState(currentState);
    }

    switch(currentState) {
      case IDLE: 
        car.Stop(); 
        break;
      default:
        break;
    }
    lastState = currentState; 
  }
}