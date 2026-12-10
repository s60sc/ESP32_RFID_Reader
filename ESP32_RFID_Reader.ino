/*
* App to decode EM4100 or FDX-B tags (pet chips)
* and display reading on a web page and an optional LCD 1602 
* 
* s60sc 2023
* 
*/

#include "appGlobals.h"

void setup() {
  bool res = utilsStartup();
  // start webserver
  if (startNetwork()) {
    if (res) {
      // start app services
      prepI2C();
      appSetup(); // setup rfid reader
      checkMemory();
    }
  }
  appSetupDone = checkAppReady();
  LOG_INF("=============== Total tasks: %u ===============\n", uxTaskGetNumberOfTasks());
}

void loop() {
  if (appSetupDone) rfidRead();
  delay(50);
}
