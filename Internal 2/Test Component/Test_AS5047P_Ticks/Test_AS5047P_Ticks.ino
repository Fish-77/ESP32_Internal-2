#include <SPI.h>

const int v_MOSI = 26;
const int v_MISO = 27;
const int v_SCL = 14;
const int v_CS = 17;

const int ANGLE_MASK = 0x3FFF;
const float AS5047_MAX_TICKS = 16384.0;
const float AS5047_HALF_TICKS = 8192.0;

//rpm setting


uint16_t prev5047Ticks = 0;
unsigned long prev5047Time = 0;

float currentRPM = 0.0;
uint16_t current5047Ticks = 0;

const int spiCLK = 10000000;

SPISettings encoderSetting(spiCLK, MSBFIRST, SPI_MODE1);


uint16_t read5047(){
  SPI.beginTransaction(encoderSetting);
  digitalWrite(v_CS, LOW);
  uint16_t rawData = SPI.transfer16(0xFFFF);
  digitalWrite(v_CS, HIGH);
  uint16_t encoderTicks =  rawData & ANGLE_MASK;
  SPI.endTransaction();

  return encoderTicks;
}

void calculateRPM(){
  unsigned long current5047Time = millis();
  float tickdt = (current5047Time - prev5047Time) / 1000.0;

  if (tickdt > 0){
    current5047Ticks = read5047();
    float delTicks = current5047Ticks - prev5047Ticks;

    if (delTicks > AS5047_HALF_TICKS) delTicks -= AS5047_MAX_TICKS;
    if (delTicks < -AS5047_HALF_TICKS) delTicks += AS5047_MAX_TICKS;

    currentRPM = (delTicks / AS5047_MAX_TICKS) * (60.0/ tickdt);

    prev5047Ticks = current5047Ticks;
    prev5047Time = current5047Time;
  }
}

void setup() {
  Serial.begin(115200);
  SPI.begin(v_SCL, v_MISO, v_MOSI);
  pinMode(v_CS, OUTPUT);
  digitalWrite(v_CS, HIGH);

  Serial.println("see 5047 ticks and rpm.");

}

void loop() {
  calculateRPM();
  Serial.printf("Ticks: %d | RPM: %1.1f\n", current5047Ticks, currentRPM);
  delay(200);

}
