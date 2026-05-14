#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <driver/pcnt.h>

Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);
const int BNO_SDA = 33;
const int BNO_SCL = 32;

float headingDeg = 0.0;

const int ENC_X_A = 34; const int ENC_X_B = 35;
const int ENC_Y_A = 36; const int ENC_Y_B = 39; 

const float WHEEL_DIA_M = 0.0564;  
const float TPR = 2000.0;
const float M_PER_TICK = (M_PI * WHEEL_DIA_M) / TPR;

const float TRACK_RAD_X = 0.1205; //jus tassume, need to change after this
const float TRACK_RAD_Y = 0.1200; 

float globalX = 0.0;
float globalY = 0.0;
float prevHeadingRad = 0.0;
float headingRad = 0.0;
float delHeadingRad = 0.0;

void readBNO(){
  sensors_event_t event;
  bno.getEvent(&event);
  headingDeg = event.orientation.x;
  if (headingDeg > 180.0) headingDeg -= 360.0;
  if (headingDeg < -180.0) headingDeg += 360.0;
}

void setupEncoder(pcnt_unit_t unit, int pinA, int pinB){
  pcnt_config_t pcnt_cfg = {};

  pcnt_cfg.pulse_gpio_num = pinA;
  pcnt_cfg.ctrl_gpio_num = pinB;
  pcnt_cfg.channel = PCNT_CHANNEL_0;
  pcnt_cfg.unit = unit;

  pcnt_cfg.pos_mode = PCNT_COUNT_INC;
  pcnt_cfg.neg_mode = PCNT_COUNT_DEC;
  pcnt_cfg.lctrl_mode = PCNT_MODE_REVERSE; //alert that the value must increases with positive axis
  pcnt_cfg.hctrl_mode = PCNT_MODE_KEEP;

  pcnt_cfg.counter_h_lim = 30000;
  pcnt_cfg.counter_l_lim = -30000;

  pcnt_unit_config(&pcnt_cfg);

  // to remove noise
  //pcnt_filter_enable(unit);
  //pcnt_filter_value_set(unit, 10);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

void updateGlobal(){
  headingRad = - headingDeg * (M_PI / 180.0); // since the formula use ccw as positive angle by default but bno is cw positive by default
  delHeadingRad = headingRad - prevHeadingRad;

  if (delHeadingRad > M_PI) delHeadingRad -= 2.0 * M_PI;
  if (delHeadingRad < -M_PI) delHeadingRad += 2.0 * M_PI;

  int16_t rawX = 0;
  int16_t rawY = 0;

  pcnt_get_counter_value(PCNT_UNIT_0, &rawX);
  pcnt_get_counter_value(PCNT_UNIT_1, &rawY);

  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_1);

  float rawlocalX = (rawX * M_PER_TICK);
  float rawlocalY = (rawY * M_PER_TICK);

  float localX = rawlocalX - (TRACK_RAD_X * delHeadingRad);
  float localY = rawlocalY - (TRACK_RAD_Y * delHeadingRad);

  globalX += ((localX * cos(headingRad)) - (localY * sin(headingRad)));
  globalY += ((localX * sin(headingRad)) + (localY * cos(headingRad)));
  prevHeadingRad = headingRad;

}


void setup() {
  Serial.begin(115200);
  Wire.begin(BNO_SDA, BNO_SCL, 100000); 

  if(!bno.begin()){
    Serial.println("BNO not found.");
    while(1);
  }
  bno.setExtCrystalUse(true);

  setupEncoder(PCNT_UNIT_0, ENC_X_A, ENC_X_B);
  setupEncoder(PCNT_UNIT_1, ENC_Y_A, ENC_Y_B);

  Serial.println("REady.");

}

void loop() {
  readBNO();
  updateGlobal();

  static unsigned long lastPrintTime = 0;

  if (millis() - lastPrintTime >= 50){
    Serial.printf("Global X: %8.4f m | Global Y: %8.4f m | delAngle_rad: %.4f | angle_rad: %.4f\n", globalX, globalY, delHeadingRad, headingRad);
    lastPrintTime = millis();
  }

  delay(10);

}
