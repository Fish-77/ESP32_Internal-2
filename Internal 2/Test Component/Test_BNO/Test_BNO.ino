#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

#define I2C_SDA 22
#define I2C_SCL 21

// Create the sensor object
// id = 55, address = 0x28 (default) or 0x29
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire);

void setup()
{
  Serial.begin(115200);
  pinMode(33, OUTPUT);
  Serial.println("Orientation Sensor Test"); Serial.println("");

  Wire.begin(I2C_SDA, I2C_SCL);

  if(!bno.begin())
  {
    Serial.print("Ooops, no BNO055 detected ... Check your wiring or I2C ADDR!");
    while(1);
  }

  bno.setExtCrystalUse(true);

  delay(1000);
}

void loop()
{
  sensors_event_t event;
  bno.getEvent(&event);
  
  Serial.print("Heading: ");
  Serial.print(event.orientation.x, 4);
  Serial.print("\tPitch: ");
  Serial.print(event.orientation.y, 4);
  Serial.print("\tRoll: ");
  Serial.print(event.orientation.z, 4);
  Serial.println("");

  delay(100);
}