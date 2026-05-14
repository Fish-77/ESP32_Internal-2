#include <math.h>
#include <driver/pcnt.h>

const int ENC_X_A = 34; const int ENC_X_B = 35;
const int ENC_Y_A = 36; const int ENC_Y_B = 39; 

const float WHEEL_DIA__M = 0.0564;
const float TPR = 2000.0;
const float M_PER_TICK = (M_PI * WHEEL_DIA__M) / TPR;

float localX = 0.0;
float localY = 0.0;

void setupEncoder(pcnt_unit_t unit, int pinA, int pinB){
  pcnt_config_t pcnt_cfg = {};

  pcnt_cfg.pulse_gpio_num = pinA;
  pcnt_cfg.ctrl_gpio_num = pinB;
  pcnt_cfg.channel = PCNT_CHANNEL_0;
  pcnt_cfg.unit = unit;

  pcnt_cfg.pos_mode = PCNT_COUNT_INC;
  pcnt_cfg.neg_mode = PCNT_COUNT_DEC;
  pcnt_cfg.lctrl_mode = PCNT_MODE_REVERSE;
  pcnt_cfg.hctrl_mode = PCNT_MODE_KEEP;

  pcnt_cfg.counter_h_lim = 30000;
  pcnt_cfg.counter_l_lim = -30000;

  pcnt_unit_config(&pcnt_cfg);

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

void updateLocal(){
  int16_t rawX = 0;
  int16_t rawY = 0;

  pcnt_get_counter_value(PCNT_UNIT_0, &rawX);
  pcnt_get_counter_value(PCNT_UNIT_1, &rawY);

  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_1);

  localX += (rawX * M_PER_TICK);
  localY += (rawY * M_PER_TICK);

}


void setup() {
  Serial.begin(115200);

  setupEncoder(PCNT_UNIT_0, ENC_X_A, ENC_X_B);
  setupEncoder(PCNT_UNIT_1, ENC_Y_A, ENC_Y_B);

  Serial.println("REady.");

}

void loop() {
  updateLocal();

  static unsigned long lastPrintTime = 0;

  if (millis() - lastPrintTime >= 200){
    Serial.printf("Local X: %8.4f m | Local Y: %8.4f m\n", localX, localY);
    lastPrintTime = millis();
  }

  delay(10);

}
