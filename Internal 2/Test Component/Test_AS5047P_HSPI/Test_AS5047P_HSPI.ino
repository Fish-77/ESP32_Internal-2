#include <AS5047P.h>
#include <SPI.h> // include the base SPI library to change pins

#define LED_PIN 2

// Define the standard ESP32 HSPI pins
#define HSPI_SCK  18
#define HSPI_MISO 19
#define HSPI_MOSI 23
#define AS5047P_CHIP_SELECT_PORT 5 // Standard HSPI CS pin

#define AS5047P_CUSTOM_SPI_BUS_SPEED 100000

AS5047P as5047p(AS5047P_CHIP_SELECT_PORT, AS5047P_CUSTOM_SPI_BUS_SPEED);

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);

  // CRITICAL STEP: Remap the default SPI bus to use HSPI pins
  // You must do this BEFORE calling as5047p.initSPI()
  SPI.begin(HSPI_SCK, HSPI_MISO, HSPI_MOSI, AS5047P_CHIP_SELECT_PORT);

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