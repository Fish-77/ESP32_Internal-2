#include <Wire.h>

//I2C bus 1 with master esp: Wire
#define LOCOMOTION_ADDR 0x10
const int MAS_SDA = 21;
const int MAS_SCL = 22;

//data struct received from master esp
struct __attribute__((packed)) LocomotionPacket {
  float x, y, rot;
};

//holds data from master
LocomotionPacket loco = {0, 0, 0};
volatile unsigned long lastI2CTime = 0;
                                                    
//motor pins
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

// const int BLED = 2;

const float MAX_PWM = 130.0;
const float DEADZONE = 55.0;

//motor struct
struct Motor{
  int dirPin, pwmPin;
  bool isInverted;

  Motor (int dir, int pwm, bool inverted){
    dirPin = dir;
    pwmPin = pwm;
    isInverted = inverted;
  }

  //called in setup func
  void begin(){
    pinMode(dirPin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    driveMotor(0);
  }

  //called in begin struct function and locomotion funct
  void driveMotor(int pwm){
    if (pwm > MAX_PWM) pwm = MAX_PWM;
    if (pwm < -MAX_PWM) pwm = -MAX_PWM;

    if (pwm > 0 && pwm < DEADZONE) pwm = DEADZONE;
    if (pwm < 0 && pwm > -DEADZONE) pwm = -DEADZONE;

    if (pwm >= 0){
      digitalWrite(dirPin, isInverted ? LOW : HIGH);
      analogWrite(pwmPin, pwm);
    }
    else{
      digitalWrite(dirPin, isInverted ? HIGH : LOW);
      analogWrite(pwmPin, abs(pwm));
    }
  }
};

//create motor objects
Motor mFL(DIR_FL, PWM_FL, false);
Motor mFR(DIR_FR, PWM_FR, true);
Motor mBL(DIR_BL, PWM_BL, true);
Motor mBR(DIR_BR, PWM_BR, false);

//called when recer=ived data from master
void whenReceive(int masterDataBytes){
  if (masterDataBytes == sizeof(LocomotionPacket)){
    //Wire.readBytes(destination, length)
    Wire.readBytes(((uint8_t*)&loco), sizeof(LocomotionPacket));
    lastI2CTime = millis();
  }
  else{
    while (Wire.available()) {Wire.read();}
  }
}

void locomotion(){
  
  if (millis() - lastI2CTime >= 500){
    mFL.driveMotor(0);
    mFR.driveMotor(0);
    mBL.driveMotor(0);
    mBR.driveMotor(0);
    // digitalWrite(BLED, HIGH);
    return;
  }
  // digitalWrite(BLED, LOW);

  noInterrupts();
  float LY = loco.y;
  float LX = loco.x;
  float RX = loco.rot;
  interrupts();


  if (abs(LY) < DEADZONE) LY = 0;
  if (abs(LX) < DEADZONE) LX = 0;
  if (abs(RX) < DEADZONE) RX = 0;

  float fwd = (LY / 512.0) * MAX_PWM;
  float str = (LX / 512.0) * MAX_PWM;
  float rot = (RX / 512.0) * MAX_PWM;

  float targetFL = fwd + str + rot;
  float targetFR = fwd - str - rot;
  float targetBL = fwd - str + rot;
  float targetBR = fwd + str - rot;

  float maxPWM = max(abs(targetFL), max(abs(targetFR), max(abs(targetBL), abs(targetBR))));
  if (maxPWM > MAX_PWM){
    targetFL = (targetFL / maxPWM) * MAX_PWM;
    targetFR = (targetFR / maxPWM) * MAX_PWM;
    targetBL = ((targetBL / maxPWM) * MAX_PWM) * 0.6;
    targetBR = (targetBR / maxPWM) * MAX_PWM;
  }

  mFL.driveMotor((int)targetFL);
  mFR.driveMotor((int)targetFR);
  mBL.driveMotor((int)targetBL);
  mBR.driveMotor((int)targetBR);

  Serial.printf("LY: %.0f | LX: %.0f | RX: %.0f\n", LY, LX, RX);
}

void setup() {
  Serial.begin(115200);
  // pinMode(BLED, OUTPUT);
  // digitalWrite(BLED, LOW);

  if(!Wire.begin((uint8_t)LOCOMOTION_ADDR, MAS_SDA, MAS_SCL, 100000)){
    // digitalWrite(BLED, HIGH);
    Serial.println("Master not connected!");
  }
  Wire.onReceive(whenReceive);

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  Serial.println("Locomotion ESP32 ready.");
}

void loop() {
  locomotion();
  delay(5);
}
