#include <Wire.h>
#define LOCO_ADDR 0x10

const int MAS_SDA = 21;
const int MAS_SCL = 22;

//data struct received from master esp
struct __attribute__((packed)) LocomotionPacket {
  float x, y, rot;
  int bno;
};

LocomotionPacket moveData = {60,70,0,0};

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Wire.begin(MAS_SDA, MAS_SCL, 100000);


}

void loop() {
  // put your main code here, to run repeatedly:

  moveData.x ++;
  moveData.y += 2;

  Serial.print("x: "); Serial.print(moveData.x);
  Serial.print(" y: "); Serial.println(moveData.y);

  Wire.beginTransmission(LOCO_ADDR);
  Wire.write((uint8_t*)&moveData, sizeof(moveData));
  Wire.endTransmission();

  delay(2000);


}
