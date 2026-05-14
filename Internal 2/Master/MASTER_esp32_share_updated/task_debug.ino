void taskDebug(void *pv) {
  for (;;) {

     if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10))) {
      //Serial.println("Start.1");
      /*Serial.printf("STK[X:%.0f Y:%.0f R:%.0f] | PNEU[F:%d B:%d] | KFS[S:%d L:%d C:%d 180:%d E:%u] | SPR[G:%d 90:%d L:%d]\n", 
                    moveData.x, moveData.y, moveData.rot, frontExtended, backExtended,
                    kfsData.slideCmd, kfsData.liftCmd, kfsData.clawCmd, kfsData.rotate180Cmd, kfsData.slideEncoder,
                    spearData.gripperCmd, spearData.rotate90Cmd, spearData.liftCmd, liftData.liftfrontCmd, liftData.liftbackCmd);*/
      
      //need to add the int bno

      xSemaphoreGive(dataMutex);
      //Serial.println("End.1");
    }
    // Delay outside the semaphore to allow other tasks to use the I2C bus
    vTaskDelay(pdMS_TO_TICKS(50)); 
  }
}
