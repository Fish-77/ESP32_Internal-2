//Task 3 Slave Communications
void taskI2C_Slaves(void *pv) { 
  for (;;) {
     if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10))) {
      //Serial.println("Start.3");
      // 1. Locomotion Slave 
      Wire.beginTransmission(SLAVE_LOCOMOTION_ADDR);
      Wire.write((uint8_t*)&moveData, sizeof(moveData));
      Wire.endTransmission();

      // 2. KFS Gripper Slave
      Wire.beginTransmission(KFS_GRIPPER_ADDR);
      Wire.write((uint8_t*)&kfsData, sizeof(kfsData));
      Wire.endTransmission();

      // 3. Spearhead Slave
      Wire.beginTransmission(SPEARHEAD_ADDR);
      Wire.write((uint8_t*)&spearData, sizeof(spearData));
      Wire.endTransmission();

      // 4. Lifting Slave
      Wire.beginTransmission(LIFTING_ADDR);
      Wire.write((uint8_t*)&liftData, sizeof(liftData));
      Wire.endTransmission();

      xSemaphoreGive(dataMutex);
      //Serial.println("End.3:");
    }
    vTaskDelay(pdMS_TO_TICKS(20)); //50Hz update rate
  }
}