#include "SensorMesh.h"

class MyMesh : public SensorMesh {
public:
  MyMesh(mesh::MainBoard& board, mesh::Radio& radio, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
     : SensorMesh(board, radio, ms, rng, rtc, tables), 
       battery_data(12*24, 5*60)    // 24 hours worth of battery data, every 5 minutes
  {
  }

protected:
  /* ========================== custom logic here ========================== */
  Trigger presence_alert, critical_batt, power_alert;
  TimeSeriesData  battery_data;
  bool power_initialized = false;
  bool was_on_usb = true;
  uint8_t power_alert_hold_secs = 0;
  char power_msg[48];

  int32_t getSwedenOffset(uint32_t utc) {
    uint32_t days = utc / 86400UL;
    uint32_t year = 1970 + (days * 400) / 146097;
    uint32_t doy = days - ((year - 1970) * 365 + (year - 1969) / 4);
    bool is_summer = (doy > 85 && doy < 300);
    return is_summer ? 7200 : 3600;
  }

  void onSensorDataRead() override {
    float batt_voltage = getVoltage(TELEM_CHANNEL_SELF);

    battery_data.recordData(getRTCClock(), batt_voltage);   // record battery
    alertIf(batt_voltage < 3.4f, critical_batt, HIGH_PRI_ALERT, "Battery is critical!");

    // Wait 10s after boot so sensors.loop() settles before monitoring USB 5V changes
    if (millis() > 10000) {
      bool usb_now = sensors.isRadarConnected();
      if (!power_initialized) {
        was_on_usb = usb_now;
        power_initialized = true;
      } else if (was_on_usb && !usb_now) {
        was_on_usb = false;
        snprintf(power_msg, sizeof(power_msg), "Power: Switched to BATTERY (%.2fV)", batt_voltage);
        power_alert_hold_secs = 2;
      } else if (!was_on_usb && usb_now) {
        was_on_usb = true;
        snprintf(power_msg, sizeof(power_msg), "Power: USB 5V restored (%.2fV)", batt_voltage);
        power_alert_hold_secs = 2;
      }
    }

    if (power_alert_hold_secs > 0) {
      alertIf(true, power_alert, LOW_PRI_ALERT, power_msg);
      power_alert_hold_secs--;
    } else {
      alertIf(false, power_alert, LOW_PRI_ALERT, power_msg);
    }

    // Format HH:MM:SS in Sweden local time (only when RTC is synced past Jan 1, 2027)
    uint32_t utc_now = getRTCClock()->getCurrentTime();
    char msg[48];
    if (utc_now > 1798700000UL) {
      uint32_t local_secs = utc_now + getSwedenOffset(utc_now);
      uint8_t hh = (local_secs % 86400UL) / 3600;
      uint8_t mm = (local_secs % 3600) / 60;
      uint8_t ss = local_secs % 60;
      snprintf(msg, sizeof(msg), "Motion detected! (%02u:%02u:%02u)", hh, mm, ss);
    } else {
      snprintf(msg, sizeof(msg), "Motion detected! (clock unsynced)");
    }
    alertIf(sensors.isArmed() && sensors.isMotionDetected(), presence_alert, LOW_PRI_ALERT, msg);
  }


  int querySeriesData(uint32_t start_secs_ago, uint32_t end_secs_ago, MinMaxAvg dest[], int max_num) override {
    battery_data.calcMinMaxAvg(getRTCClock(), start_secs_ago, end_secs_ago, &dest[0], TELEM_CHANNEL_SELF, LPP_VOLTAGE);
    return 1;
  }

  bool handleCustomCommand(uint32_t sender_timestamp, char* command, char* reply) override {
    if (sender_timestamp > 1798700000UL) {
      getRTCClock()->setCurrentTime(sender_timestamp);
    }

    if (strcmp(command, "arm") == 0) {
      sensors.setArmed(true);
      strcpy(reply, "OK - armed");
      return true;
    } else if (strcmp(command, "disarm") == 0) {
      sensors.setArmed(false);
      strcpy(reply, "OK - disarmed");
      return true;
    } else if (strcmp(command, "config range") == 0) {
      if (sensors.configureForMaxRange()) {
        strcpy(reply, "OK - configured for max range");
      } else {
        strcpy(reply, "ERR - unable to configure");
      }
      return true;
    } else if (strncmp(command, "time ", 5) == 0) {
      uint32_t epoch = strtoul(&command[5], NULL, 10);
      if (epoch > 1798700000UL) {
        getRTCClock()->setCurrentTime(epoch);
        strcpy(reply, "OK - time synced");
      } else {
        strcpy(reply, "ERR - invalid time");
      }
      return true;
    }
    return false;
  }

  bool handleIncomingMsg(ClientInfo& from, uint32_t timestamp, uint8_t* data, uint8_t flags, size_t len) override {
    if (from.isAdmin() && timestamp > 1798700000UL) {
      getRTCClock()->setCurrentTime(timestamp);
    }
    return false;
  }

  /* ======================================================================= */
};

StdRNG fast_rng;
SimpleMeshTables tables;

MyMesh the_mesh(board, radio_driver, *new ArduinoMillis(), fast_rng, rtc_clock, tables);

void halt() {
  while (1) ;
}

static char command[160];

void setup() {
  Serial.begin(115200);
  delay(1000);

  board.begin();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.begin();
#endif

#ifdef DISPLAY_CLASS
  if (display.begin()) {
    display.startFrame();
    display.print("Please wait...");
    display.endFrame();
  }
#endif

  if (!radio_init()) { halt(); }

  fast_rng.begin(radio_driver.getRngSeed());

  FILESYSTEM* fs;
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  InternalFS.begin();
  fs = &InternalFS;
  IdentityStore store(InternalFS, "");
#elif defined(ESP32)
  SPIFFS.begin(true);
  fs = &SPIFFS;
  IdentityStore store(SPIFFS, "/identity");
#elif defined(RP2040_PLATFORM)
  LittleFS.begin();
  fs = &LittleFS;
  IdentityStore store(LittleFS, "/identity");
  store.begin();
#else
  #error "need to define filesystem"
#endif
  if (!store.load("_main", the_mesh.self_id)) {
    MESH_DEBUG_PRINTLN("Generating new keypair");
    the_mesh.self_id = radio_new_identity();   // create new random identity
    int count = 0;
    while (count < 10 && (the_mesh.self_id.pub_key[0] == 0x00 || the_mesh.self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
      the_mesh.self_id = radio_new_identity(); count++;
    }
    store.save("_main", the_mesh.self_id);
  }

  Serial.print("Sensor ID: ");
  mesh::Utils::printHex(Serial, the_mesh.self_id.pub_key, PUB_KEY_SIZE); Serial.println();

  command[0] = 0;

  sensors.begin();

  the_mesh.begin(fs);

#ifdef DISPLAY_CLASS
  ui_task.begin(the_mesh.getNodePrefs(), FIRMWARE_BUILD_DATE, FIRMWARE_VERSION, "< Sensor >");
#endif

  // send out initial zero hop Advertisement to the mesh
#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendSelfAdvertisement(16000, false);
#endif
}

void loop() {
  int len = strlen(command);
  // `command` must stay NUL-terminated within its bounds. If it ever isn't,
  // strlen() above can return >= sizeof(command) and the loop below would then
  // index past the buffer, so clamp defensively.
  if (len >= (int)sizeof(command)) {
    command[0] = 0;
    len = 0;
  }
  while (Serial.available() && len < sizeof(command)-1) {
    char c = Serial.read();
    if (c != '\n') {
      command[len++] = c;
      command[len] = 0;
    }
    Serial.print(c);
  }
  if (len == sizeof(command)-1) {  // buffer full: treat as a completed line
    command[sizeof(command)-2] = '\r';  // place end-of-line marker inside the buffer
    command[sizeof(command)-1] = 0;     // keep the buffer NUL-terminated
  }

  if (len > 0 && command[len - 1] == '\r') {  // received complete line
    command[len - 1] = 0;  // replace newline with C string null terminator
    char reply[160];
    the_mesh.handleCommand(NULL, 0, command, reply);  // NOTE: there is no sender_timestamp via serial!
    if (reply[0]) {
      Serial.print("  -> "); Serial.println(reply);
    }

    command[0] = 0;  // reset command buffer
  }

  board.loop();   // let the board feed its watchdog, run periodic housekeeping
  the_mesh.loop();
  sensors.loop();
#ifdef DISPLAY_CLASS
  ui_task.loop();
#endif
  rtc_clock.tick();
#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.loop();
#endif
}
