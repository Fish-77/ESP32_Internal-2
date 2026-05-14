//Task 2 Local AS5600

void taskI2C_Encoder(void *pv) {
  for (;;) {
            I2C_Encoder.beginTransmission(AS5600_ADDR);
            I2C_Encoder.write(0x0E); //Angle register
            I2C_Encoder.endTransmission();
            I2C_Encoder.requestFrom(AS5600_ADDR, 2);
            if (I2C_Encoder.available() == 2) {
            uint16_t rawAngle = (I2C_Encoder.read() << 8) | I2C_Encoder.read();
              if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5))) {
                //Serial.println("Start.4");
                kfsData.slideEncoder = rawAngle;
                xSemaphoreGive(dataMutex);
                //Serial.println("End.4");
            }
          }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }