#include <AS5047P.h>

// ESP32 usually has the built-in LED on GPIO 2
#define LED_PIN 2

#define AS5047P_CHIP_SELECT_PORT 5 

#define AS5047P_CUSTOM_SPI_BUS_SPEED 100000

AS5047P as5047p(AS5047P_CHIP_SELECT_PORT, AS5047P_CUSTOM_SPI_BUS_SPEED);

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);

  while (!as5047p.initSPI()) {
    Serial.println(F("Can't connect to the AS5047P sensor! Please check the connection..."));
    delay(5000);
  }
}

void loop() {
  digitalWrite(LED_PIN, HIGH);                   
  Serial.print("Angle: ");                       
  Serial.println(as5047p.readAngleDegree());      
  delay(500);                                     

  digitalWrite(LED_PIN, LOW);                     
  delay(500);                                     
}