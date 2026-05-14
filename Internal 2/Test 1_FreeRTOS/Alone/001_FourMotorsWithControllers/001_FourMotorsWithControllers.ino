#include <Bluepad32.h>

//motor pins (will change)
const int DIR_FL = 5; const int PWM_FL = 16;
const int DIR_FR = 23; const int PWM_FR = 19;
const int DIR_BL = 12; const int PWM_BL = 4;
const int DIR_BR = 13; const int PWM_BR = 18;

const float MAX_PWM = 130.0;
const float DEADZONE = 55.0;
const float DEADZONE_Head = 30.0;

ControllerPtr myController = nullptr;
bool controllerConnected = false;

SemaphoreHandle_t dataMutex;

//share variables
float share_LY = 0.0;
float share_LX = 0.0;
float share_RX = 0.0;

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

void onConnectedController(ControllerPtr ctl){
  myController = ctl;
  ctl->setColorLED(204, 200, 255);
  Serial.println("Controller connected!");
}

void onDisconnectedController(ControllerPtr ctl){
  myController = nullptr;
}

void BluepadTask(void *para){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xBluepadFreq = pdMS_TO_TICKS(10);

  while(1){
    BP32.update();

    if (myController && myController->isConnected()){
      if(xSemaphoreTake(dataMutex, pdMS_TO_TICKS(2)) == pdTRUE){
        share_LY = -myController->axisY();
        share_LX = myController->axisX();
        share_RX = myController->axisRX();
        controllerConnected = (myController && myController->isConnected());

        xSemaphoreGive(dataMutex);
      }
    }
    vTaskDelayUntil(&xLastWakeTime, xBluepadFreq);
  }
}

void LocomotionTask(void *para){
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xLocoFreq = pdMS_TO_TICKS(20);

  float LY, LX, RX;

  while(1){

    if(xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE){
      LY = share_LY;
      LX = share_LX;
      RX = share_RX;

      xSemaphoreGive(dataMutex);
    }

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

    if (controllerConnected){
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

    //Serial.printf("LX: %.0f | rot: %.0f | Target: %.1f | Actual: %.1f\n", LX, rot, targetHeading, robotHeading);
    
    vTaskDelayUntil(&xLastWakeTime, xLocoFreq);
  }
}
void setup() {
  Serial.begin(115200);

  dataMutex = xSemaphoreCreateMutex();

  mFL.begin();
  mFR.begin();
  mBL.begin();
  mBR.begin();

  BP32.setup(&onConnectedController, &onDisconnectedController);
  BP32.forgetBluetoothKeys();

  xTaskCreatePinnedToCore(BluepadTask, "BluepadTask", 4096, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(LocomotionTask, "LocoTask", 4096, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelete(NULL);
}
