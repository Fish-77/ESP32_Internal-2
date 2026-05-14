void taskBluepad(void *pv) {
  BP32.setup(&onConnectedController, &onDisconnectedController);
  
  for (;;) {
    BP32.update(); 
    //Serial.println("TASK2 START");

    if (myControllers[0] && myControllers[0]->isConnected()) {
      
      // 1. Handle Rumble Timer
      if(isRumbling && (millis() - rumbleStartTime > RUMBLE_DURATION)){
        myControllers[0]->setRumble(0x00, 0x00);
        isRumbling = false;
      }

      // 2. Try to take Mutex (Non-blocking)
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) { 
        //Serial.println("Start.2"); 
          
          uint8_t misc = myControllers[0]->miscButtons(); // Share/Options/PS
          uint16_t buttons = myControllers[0]->buttons(); // X, O, Triangle, Square, L1, R1
          uint8_t dpad = myControllers[0]->dpad(); 

          // --- SYSTEM RESET LOGIC (Options Button 0x04) ---
          bool optionsIsPressed = (misc & 0x04); 
          //moveData.bno = 0; // Default BNO reset to 0

          if (optionsIsPressed) {
            setRainbowLED(myControllers[0], (millis() / 5) % 255);
            if (!optionsWasPressed) {
              optionsPressStartTime = millis();
              optionsWasPressed = true;
              optionsVibrated = true; //this should be true not the false 
            }

            if (millis() - optionsPressStartTime > 3000 && !optionsVibrated) {
              moveData.x = 0; 
              moveData.y = 0; 
              moveData.rot = 0; 
              //moveData.bno = 1; 
              kfsData.slideCmd = 0; 
              kfsData.liftCmd = 0; 
              kfsData.clawCmd = 0;
              kfsData.rotate180Cmd = 0;
              spearData.gripperCmd = 0; 
              spearData.liftCmd = 0;
              spearData.rotate90Cmd = 0;
              liftData.liftfrontCmd = 0;
              liftData.liftbackCmd = 0;

              lastShareState = true; 
              //lastCrossState = true;
              lastDpadLeft = true;
              lastDpadRight = true;

              frontExtended = false;
              backExtended = false;
              digitalWrite(RELAY_BACK, RETRACT); 
              digitalWrite(RELAY_FRONT, RETRACT);
              pneumaticStep = 0;
              leftStep = 0;

              myControllers[0]->setRumble(0xff, 0xff); 
              rumbleStartTime = millis();
              isRumbling = true;
              optionsVibrated = true; 
              Serial.println("SYSTEM RESET!");
            }
          } else {
            if (optionsWasPressed) myControllers[0]->setColorLED(255, 20, 147);
            optionsWasPressed = false;
            optionsVibrated = false;
          }

          // --- NORMAL OPERATION ---
          if (!optionsVibrated) {
            // Locomotion (Joysticks)
            moveData.x = (abs(myControllers[0]->axisX()) < 40) ? 0 : (float)myControllers[0]->axisX();
            moveData.y = (abs(myControllers[0]->axisY()) < 40) ? 0 : -(float)myControllers[0]->axisY();
            moveData.rot = (abs(myControllers[0]->axisRX()) < 40) ? 0 : (float)myControllers[0]->axisRX();

            //Serial.println("GET");

            // Pneumatics (D-pad Left/Right)
            // --- Updated Pneumatics Logic ---

              // 1. D-pad LEFT: Sync Toggle (Both together)
              bool currentDpadLeft = (dpad & 0x04);
                if(currentDpadLeft && !lastDpadLeft) {
                  leftStep++; 
                  if (leftStep > 3) leftStep = 1; // Cycle back to step 1

                  switch(leftStep) {
                    case 1: // First Press: Both Fully Extend
                      frontExtended = true;
                      backExtended = true;
                      liftData.liftfrontCmd = 1;
                      liftData.liftbackCmd = 1;
                      digitalWrite(RELAY_FRONT, EXTEND);
                      digitalWrite(RELAY_BACK, EXTEND);
                      pneumaticStep = 2; // Sync Right D-pad to "Both Extended" step
                      Serial.println("LEFT STEP 1: Both Extended");
                      break;

                    case 2: // Second Press: Front Retract, Back stays Extended
                      frontExtended = false;
                      backExtended = true;
                      liftData.liftfrontCmd = 2;
                      liftData.liftbackCmd = 1;
                      digitalWrite(RELAY_FRONT, RETRACT);
                      digitalWrite(RELAY_BACK, EXTEND);
                      pneumaticStep = 3; // Sync Right D-pad to "Front Retracted" step
                      Serial.println("LEFT STEP 2: Front Retracted, Back Extended");
                      break;

                    case 3: // Third Press: Back Retract, Front stays Retracted (All Reset)
                      frontExtended = false;
                      backExtended = false;
                      liftData.liftfrontCmd = 2;
                      liftData.liftbackCmd = 2;
                      digitalWrite(RELAY_FRONT, RETRACT);
                      digitalWrite(RELAY_BACK, RETRACT);
                      leftStep = 0;      // Reset Left counter
                      pneumaticStep = 0; // Reset Right counter
                      Serial.println("LEFT STEP 3: Both Retracted (Reset)");
                      break;
                  }
                }
                lastDpadLeft = currentDpadLeft;

              // 2. D-pad RIGHT: 4-Step Sequence
              bool currentDpadRight = (dpad & 0x08);
              if(currentDpadRight && !lastDpadRight) {
                pneumaticStep++; // Move to next step
                if (pneumaticStep > 3) pneumaticStep = 1; // Loop back to step 1 after sequence finishes

                switch(pneumaticStep) {
                  case 1: // Front extend only
                    frontExtended = true;
                    backExtended = false;
                    liftData.liftfrontCmd = 1;
                    liftData.liftbackCmd = 2;
                    digitalWrite(RELAY_FRONT, EXTEND);
                    digitalWrite(RELAY_BACK, RETRACT);
                    Serial.println("STEP 1: Front Extended");
                    break;
                  case 2: // Back extend (Both are now extended)
                    frontExtended = true;
                    backExtended = true;
                    liftData.liftfrontCmd = 1;
                    liftData.liftbackCmd = 1;
                    digitalWrite(RELAY_FRONT, EXTEND);
                    digitalWrite(RELAY_BACK, EXTEND);
                    Serial.println("STEP 2: Back Extended (Both)");
                    break;
                  case 3: // Back retract (Reset to All Retracted)
                    frontExtended = false;
                    backExtended = false;
                    liftData.liftfrontCmd = 2;
                    liftData.liftbackCmd = 2;
                    digitalWrite(RELAY_FRONT, RETRACT);
                    digitalWrite(RELAY_BACK, RETRACT);
                    pneumaticStep = 0; // Fully reset the cycle
                    Serial.println("STEP 3: Back Retracted (All Reset)");
                    break;
                }
              }
              lastDpadRight = currentDpadRight;

             //Serial.println("GET..2");

            // KFS: 180° Rotation (Share Button 0x02)
            bool currentShare = (misc & 0x02);
            if(currentShare && !lastShareState) {
              kfsData.rotate180Cmd = !kfsData.rotate180Cmd;
            }
            lastShareState = currentShare;
            //Serial.println("GET...3");

            // KFS: Slide (L2/R2)
            //this one need to update to the 90deg
            if (buttons & 0x0080) spearData.rotate90Cmd = 1;
            else if (buttons & 0x0040) spearData.rotate90Cmd = 2;
            else spearData.rotate90Cmd = 0;
            //Serial.println("GET....4");

            // KFS: Lift (Triangle/Square)
            if (buttons & 0x0008) kfsData.liftCmd = 1; 
            else if (buttons & 0x0004) kfsData.liftCmd = 2; 
            else kfsData.liftCmd = 0;
            //Serial.println("GET.....5");

            // KFS: Claw (Circle)
            kfsData.clawCmd = (buttons & 0x0002) ? 1 : 0;
            //Serial.println("GET......6");

            // SPEARHEAD: 90° Rotation (Cross Button 0x0001)
            //bool currentCross = (buttons & 0x0001);
            //if(currentCross && !lastCrossState) {
              //spearData.rotate90Cmd = !spearData.rotate90Cmd;
            //}
            //lastCrossState = currentCross;
            //Serial.println("GET.......7");

            // SPEARHEAD: Gripper (L1/R1)  
            if (buttons & 0x0010) spearData.gripperCmd = 1; 
            else if (buttons & 0x0020) spearData.gripperCmd = 2; 
            else spearData.gripperCmd = 0;
            //Serial.println("GET........8");

            // SPEARHEAD: Lift (D-pad Up/Down)
            if (dpad & 0x01) spearData.liftCmd = 1; 
            else if (dpad & 0x02) spearData.liftCmd = 2;
            else spearData.liftCmd = 0;
            //Serial.println("GET.........9");
          }

          xSemaphoreGive(dataMutex);
          //Serial.println("End.2");
      }
    }
    //Serial.println("End.....2");
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
