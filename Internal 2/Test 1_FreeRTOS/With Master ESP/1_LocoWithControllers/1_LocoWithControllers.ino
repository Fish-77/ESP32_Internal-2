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

//motor pins (will change)
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE = 55.0;
const float DEADZONE_Head = 30.0;

SemaphoreHandle_t dataMutex;


//motor struct
struct Motor{
  int dirPin, pwmPin;
  bool isInverted;

  Motor(int dir, int pwm, bool inverted){
    dirPin = dir;
    pwmPin = pwm;
    isInverted = inverted;
  }

  void begin(){
    pinMode(dirPin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    driveMotor(0);    
  }

  void driveMotor(int pwm){
    if (pwm > MAX_PWM) pwm = MAX_PWM;
    if (pwm < -MAX_PWM) pwm = -MAX_PWM;

    if (pwm > 0 && pwm < DEADZONE_Head) pwm = DEADZONE_Head;
    if (pwm < 0 && pwm > -DEADZONE_Head) pwm = -DEADZONE_Head;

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

Motor mFL(DIR_FL, PWM_FL, false); // to be confirm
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

void LocomotionTask(void *para){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xLocoFreq = pdMS_TO_TICKS(20);

  float LY, LX, RX;

  while(1){

    if (millis() - lastI2CTime <= 500){

      noInterrupts();
      LY = loco.y;
      LX = loco.x;
      RX = loco.rot;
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
        targetBL = (targetBL / maxPWM) * MAX_PWM;
        targetBR = (targetBR / maxPWM) * MAX_PWM;
      }

      mFL.driveMotor((int)targetFL);
      mFR.driveMotor((int)targetFR);
      mBL.driveMotor((int)targetBL);
      mBR.driveMotor((int)targetBR);

    }else{

      mFL.driveMotor(0);
      mFR.driveMotor(0);
      mBL.driveMotor(0);
      mBR.driveMotor(0);
    }

    Serial.printf("LX: %.0f | LY: %.0f | RX: %.0f\n", LX, LY, RX);
    
    vTaskDelayUntil(&xLastWakeTime, xLocoFreq);
  }
}
void setup() {
  Serial.begin(115200);

  if(!Wire.begin((uint8_t)LOCOMOTION_ADDR, MAS_SDA, MAS_SCL, 100000)){
    
    Serial.println("Master not connected!");
  }
  
  Wire.onReceive(whenReceive);

  dataMutex = xSemaphoreCreateMutex();

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  Serial.println("Loco ESP ready.");

  //xTaskCreatePinnedToCore(TaskFucntionName, "Task NAme", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(LocomotionTask, "LocoTask", 4096, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelete(NULL);
}
