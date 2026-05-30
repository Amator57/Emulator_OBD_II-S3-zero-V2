#include <Arduino.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <driver/twai.h>
#include <ArduinoJson.h>
#include <Preferences.h>

#include "shared.h"

const int CYCLES_THRESHOLD = 3;

// --- Emulator Modes ---
EmulatorMode emulatorMode = MODE_OBD_11BIT;
int canBitrate = 500000;

// ############## Налаштування Wi-Fi та веб-сервера ##############
const char* ap_ssid = "OBD-II-Emulator-B";
const char* ap_password = "987654321";
String wifi_ssid = "";
String wifi_password = "";
String wifi_ip = "192.168.1.100";
String wifi_gw = "192.168.1.1";
String wifi_sn = "255.255.255.0";
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

Preferences preferences;
// --- Global simulation state (controlled by web UI) ---
volatile bool dynamic_rpm_enabled = false;
volatile bool misfire_simulation_enabled = false;
volatile bool lean_mixture_simulation_enabled = false;
int frame_delay_ms = 0; // Frame delay injection
int error_injection_rate = 0; // 0-100% probability of dropping a frame
bool fault_incorrect_sequence = false;
bool fault_silent_mode = false;
bool fault_multiple_responses = false;
bool fault_stmin_overflow = false;
bool fault_wrong_flow_control = false;
bool fault_partial_vin = false;

// Global flags and variables for web server communication
volatile bool need_websocket_update = false;
volatile bool need_can_reinit = false;
volatile bool need_clear_dtcs = false;
volatile bool need_drive_cycle = false;
volatile bool need_load_config = false;
volatile bool need_save_config = false;
volatile bool simulation_running = false;
bool can_logging_enabled = false;
String pending_config_json = "";
SemaphoreHandle_t configMutex = NULL;
volatile bool need_system_restart = false;
unsigned long restart_time = 0;

// --- Function Prototypes (from other modules) ---
bool initCAN(int bitrate);
void pollCANStatus();
void setupEcus();
void setupWebServer();
void clearDTCs(ECU &ecu, bool use29bit, bool sendResponse);
bool addDTC(ECU &ecu, const char* new_dtc);
void completeDrivingCycle(ECU &ecu, bool use29bit);
void parseJsonConfig(String &json_buffer);
void saveConfig();
void loadConfig();
void logCAN(const twai_message_t& frame, bool rx);
void notifyClients();
void handleOBDRequest(uint32_t id, const uint8_t* data, uint16_t len);
void isotp_init();
void isotp_on_frame(const twai_message_t& frame);
void isotp_poll();
bool isotp_get_message(uint32_t* id, uint8_t* data, uint16_t* len);
void saveWifi(String ssid, String pass);
void saveWifi(String ssid, String pass, String ip, String gw, String sn);



void setup() {
  Serial.begin(115200);
  Serial.println("Booting..."); 
   delay(3000);
  Serial.println("OBD-II Emulator-B Starting...");

  setupEcus();
  
  loadConfig(); // Завантажуємо збережену конфігурацію при старті

  // --- Налаштування CAN ---
  // Ініціалізуємо CAN перед Wi-Fi, щоб емулятор міг відповідати сканеру, поки йде підключення до мережі
  if (initCAN(canBitrate)) Serial.println("TWAI (CAN) bus initialized.");
  else Serial.println("Failed to init TWAI driver");
  isotp_init();

  configMutex = xSemaphoreCreateMutex();
  if (configMutex == NULL) {
      Serial.println("Failed to create config mutex!");
  }

  // --- Налаштування Wi-Fi (STA або AP) ---
  bool connected = false;
  if (wifi_ssid.length() > 0) {
      Serial.printf("Connecting to WiFi: %s\n", wifi_ssid.c_str());
      WiFi.mode(WIFI_STA);
      WiFi.setSleep(false); // Вимикаємо режим сну Wi-Fi, щоб уникнути проблем з CAN
      
      if (wifi_ip.length() > 0) {
          IPAddress ip, gw, sn;
          if (ip.fromString(wifi_ip) && gw.fromString(wifi_gw) && sn.fromString(wifi_sn)) {
              WiFi.config(ip, gw, sn);
              Serial.printf("Using static IP: %s\n", wifi_ip.c_str());
          }
      }
      
      WiFi.begin(wifi_ssid.c_str(), wifi_password.c_str());
      
      unsigned long connect_start = millis();
      Serial.print("Connecting");
      while (WiFi.status() != WL_CONNECTED && millis() - connect_start < 10000) { // 10 секунд таймаут
          Serial.print(".");
          // Обслуговуємо CAN шину, поки чекаємо на підключення до Wi-Fi, щоб уникнути тайм-ауту сканера
          twai_message_t rx_frame;
          if (twai_receive(&rx_frame, pdMS_TO_TICKS(10)) == ESP_OK) {
              logCAN(rx_frame, true);
              isotp_on_frame(rx_frame);
          }
          pollCANStatus(); // Перевіряємо статус шини, поки чекаємо Wi-Fi
          isotp_poll();
          uint32_t rxId = 0;
          uint8_t rxData[ISOTP_MAX_DATA_LEN] = {0};
          uint16_t rxLen = 0;
          if (isotp_get_message(&rxId, rxData, &rxLen)) {
              handleOBDRequest(rxId, rxData, rxLen);
          }
          delay(50); // Невелика затримка, щоб дати попрацювати іншим задачам
      }

      if (WiFi.status() == WL_CONNECTED) {
          connected = true;
          Serial.println("\nWiFi Connected!");
          Serial.print("IP: "); Serial.println(WiFi.localIP());
      } else {
          Serial.println("\nConnection failed. Falling back to AP mode.");
      }
  }

  if (!connected) {
      Serial.print("Creating Access Point...");
      WiFi.disconnect(true, true); // Вимикаємо STA і очищаємо його налаштування
      delay(100);
      WiFi.mode(WIFI_AP);
      // Явно задаємо налаштування для AP, щоб уникнути конфліктів підмереж
      WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
      WiFi.softAP(ap_ssid, ap_password);
      IPAddress ip = WiFi.softAPIP();
      Serial.print(" AP IP: "); Serial.println(ip);
  }

  setupWebServer();

  Serial.println("Web server started.");
  delay(1000); // Зменшено затримку, щоб прискорити старт
}

void loop() {
  unsigned long now = millis();

  // --- 1. CAN Reception (Common for all modes) ---
  twai_message_t rx_frame;
  bool frame_received = false;
  if (twai_receive(&rx_frame, pdMS_TO_TICKS(5)) == ESP_OK) {
      frame_received = true;
      logCAN(rx_frame, true);
      isotp_on_frame(rx_frame);
  }

  // --- 2. Auto-detect Logic ---
  if (emulatorMode == MODE_AUTODETECT) {
      static unsigned long last_switch = 0;
      static int detect_stage = 0; // 0=500k, 1=250k
      
      if (!frame_received) {
          if (now - last_switch > 2000) {
              detect_stage = !detect_stage;
              canBitrate = (detect_stage == 0) ? 500000 : 250000;
              initCAN(canBitrate);
              Serial.printf("Auto-detect: Switching to %d bps\n", canBitrate);
              last_switch = now;
          }
      }
  } else {
      // --- Безпечний перезапуск CAN з основного потоку ---
      if (need_can_reinit) {
          if (initCAN(canBitrate)) {
              Serial.println("TWAI (CAN) re-initialized via Web Request.");
              isotp_init(); 
          }
          need_can_reinit = false;
      }
  }

  pollCANStatus(); 
  isotp_poll(); 

  uint32_t rxId = 0;
  uint8_t rxData[ISOTP_MAX_DATA_LEN] = {0};
  uint16_t rxLen = 0;
  String jsonToSend = ""; 
  static unsigned long last_ws_update = 0; 

  // Захищена секція: обробка даних, які можуть змінюватися веб-сервером
  if (xSemaphoreTake(configMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      if (isotp_get_message(&rxId, rxData, &rxLen)) {
          handleOBDRequest(rxId, rxData, rxLen);
      }

      // --- Відкладені дії з веб-інтерфейсу (виконуються в безпечному контексті) ---
      if (need_load_config) {
          parseJsonConfig(pending_config_json);
          pending_config_json = "";
          need_load_config = false;
      }
      if (need_save_config) {
          saveConfig();
          need_save_config = false;
      }
      if (need_clear_dtcs) {
          for (int i = 0; i < NUM_ECUS; i++) {
              clearDTCs(ecus[i], (emulatorMode == MODE_UDS_29BIT || emulatorMode == MODE_HYBRID), false);
          }
          need_clear_dtcs = false;
          notifyClients();
      }
      if (need_drive_cycle) {
          for (int i = 0; i < NUM_ECUS; i++) {
              completeDrivingCycle(ecus[i], (emulatorMode == MODE_UDS_29BIT || emulatorMode == MODE_HYBRID));
          }
          need_drive_cycle = false;
      }

      // Обмежуємо частоту відправки JSON (не частіше 250 мс), щоб не перевантажити мережу
      if (need_websocket_update && (now - last_ws_update > 250)) {
          jsonToSend = getJsonState(); 
          need_websocket_update = false;
          last_ws_update = now;
      }

      // --- Simulation Logic (affects ECM - ecus[0]) ---
      if (dynamic_rpm_enabled) {
          double phase = (double)(now % 5000) / 5000.0 * 2.0 * 3.14159265;
          ecus[0].engine_rpm = 2500 + (int)(1500.0 * sin(phase));
          ecus[1].engine_rpm = ecus[0].engine_rpm;
          
          ecus[0].maf_rate = 5.0 + (ecus[0].engine_rpm / 100.0); 
          ecus[0].fuel_rate = 0.5 + (ecus[0].engine_rpm / 1000.0); 
          
          ecus[0].throttle_pos = (ecus[0].engine_rpm - 800.0) / 60.0; 
          if(ecus[0].throttle_pos < 0) ecus[0].throttle_pos = 0;
          if(ecus[0].throttle_pos > 100) ecus[0].throttle_pos = 100;

          ecus[0].engine_load = 15.0 + (ecus[0].throttle_pos * 0.8);
          ecus[0].map_pressure = 30 + (int)(ecus[0].engine_load * 0.7); 
          
          ecus[0].o2_voltage = 0.5 + 0.4 * sin((double)now / 200.0);
          
          if (!lean_mixture_simulation_enabled) ecus[0].fuel_pressure = 350 + (ecus[0].engine_rpm / 50);

          float gear_ratios[] = {0, 0.008, 0.014, 0.022, 0.030, 0.042, 0.055}; 
          if (ecus[0].engine_rpm > 3500 && ecus[1].current_gear < 6) ecus[1].current_gear++;
          else if (ecus[0].engine_rpm < 1200 && ecus[1].current_gear > 1) ecus[1].current_gear--;
          
          ecus[0].vehicle_speed = ecus[0].engine_rpm * gear_ratios[ecus[1].current_gear];

          if (ecus[0].num_dtcs > 0) {
              static unsigned long last_dist_update = 0;
              if (now - last_dist_update > 5000) { 
                  ecus[0].distance_with_mil++;
                  last_dist_update = now;
              }
          }

          if (misfire_simulation_enabled && ecus[0].engine_rpm > 3500) {
              if (addDTC(ecus[0], "P0300")) {
                  notifyClients();
              }
          }

          if (lean_mixture_simulation_enabled) {
              ecus[0].fuel_pressure = 150 + (rand() % 30); 
              if (ecus[0].fuel_pressure < 200 && ecus[0].engine_rpm > 2000) {
                  if (addDTC(ecus[0], "P0171")) {
                      notifyClients();
                  }
              }
          }

          static unsigned long last_notify = 0;
          if (now - last_notify > 500) {
              last_notify = now;
              need_websocket_update = true; 
          }
      }
      
      xSemaphoreGive(configMutex);
  }

  // Відправка даних клієнтам відбувається ПОЗА межами м'ютекса, щоб уникнути Deadlock
  if (jsonToSend.length() > 0) {
      ws.textAll(jsonToSend);
  }

  // --- 5. System Tasks (Common) ---
  if (need_system_restart && (now - restart_time > 1000)) {
      Serial.println("Rebooting...");
      ESP.restart();
  }

  ws.cleanupClients();
}

// Допоміжна функція для додавання DTC, якщо він ще не існує
bool addDTC(ECU &ecu, const char* new_dtc) {
    bool added_to_current = false;
    bool added_to_permanent = false;

    // Додаємо до поточних DTC, якщо є місце і код ще не існує
    if (ecu.num_dtcs < 5) {
        bool exists = false;
        for (int i = 0; i < ecu.num_dtcs; i++) {
            if (strcmp(ecu.dtcs[i], new_dtc) == 0) {
                exists = true;
                break;
            }
        }
        if (!exists) {
            strncpy(ecu.dtcs[ecu.num_dtcs], new_dtc, 5);
            ecu.dtcs[ecu.num_dtcs][5] = '\0';
            ecu.num_dtcs++;
            added_to_current = true;
        }
    }

    // Додаємо до постійних DTC, якщо є місце і код ще не існує
    if (ecu.num_permanent_dtcs < 5) {
        bool exists = false;
        for (int i = 0; i < ecu.num_permanent_dtcs; i++) {
            if (strcmp(ecu.permanent_dtcs[i], new_dtc) == 0) {
                exists = true;
                break;
            }
        }
        if (!exists) {
            strncpy(ecu.permanent_dtcs[ecu.num_permanent_dtcs], new_dtc, 5);
            ecu.permanent_dtcs[ecu.num_permanent_dtcs][5] = '\0';
            ecu.num_permanent_dtcs++;
            added_to_permanent = true;
        }
    }

    if (added_to_current && !ecu.freezeFrameSet) {
        ecu.freezeFrame.rpm = ecu.engine_rpm;
        ecu.freezeFrame.speed = ecu.vehicle_speed;
        ecu.freezeFrame.temp = ecu.engine_temp;
        ecu.freezeFrame.maf = ecu.maf_rate;
        ecu.freezeFrame.fuel_pressure = ecu.fuel_pressure;
        ecu.freezeFrameSet = true;
        Serial.println("Freeze Frame captured.");
    }

    if (added_to_current || added_to_permanent) {
        Serial.printf("Misfire detected! Added DTC: %s. Current: %d, Permanent: %d\n", new_dtc, ecu.num_dtcs, ecu.num_permanent_dtcs);
        return true; // Повертаємо true, якщо код було додано хоча б до одного списку
    }
    return false;
}



String getJsonConfig() {
    JsonDocument doc;

    // Only saving config for the main ECU (ecus[0]) for now
    doc["vin"] = ecus[0].vin;
    doc["cal_id"] = ecus[0].cal_id;
    doc["cvn"] = ecus[0].cvn;
    doc["engine_temp"] = ecus[0].engine_temp;
    doc["engine_rpm"] = ecus[0].engine_rpm;
    doc["vehicle_speed"] = ecus[0].vehicle_speed;
    doc["maf_rate"] = ecus[0].maf_rate;
    doc["timing_advance"] = ecus[0].timing_advance;
    doc["engine_load"] = ecus[0].engine_load;
    doc["map_pressure"] = ecus[0].map_pressure;
    doc["throttle_pos"] = ecus[0].throttle_pos;
    doc["intake_temp"] = ecus[0].intake_temp;
    doc["fuel_trim_s"] = ecus[0].short_term_fuel_trim;
    doc["fuel_trim_l"] = ecus[0].long_term_fuel_trim;
    doc["o2_volts"] = ecus[0].o2_voltage;

    doc["fuel_rate"] = ecus[0].fuel_rate;
    doc["fuel_pressure"] = ecus[0].fuel_pressure;
    doc["fuel_level"] = ecus[0].fuel_level;
    doc["dist_mil"] = ecus[0].distance_with_mil;
    doc["voltage"] = ecus[0].battery_voltage;
    doc["dynamic_rpm_enabled"] = dynamic_rpm_enabled;
    doc["misfire_simulation_enabled"] = misfire_simulation_enabled;
    doc["lean_mixture_simulation_enabled"] = lean_mixture_simulation_enabled;

    doc["mode"] = (int)emulatorMode;
    doc["bitrate"] = canBitrate;
    doc["frame_delay"] = frame_delay_ms;
    doc["error_rate"] = error_injection_rate;

    doc["ff_set"] = ecus[0].freezeFrameSet;
    doc["ff_rpm"] = ecus[0].freezeFrame.rpm;
    doc["ff_speed"] = ecus[0].freezeFrame.speed;
    doc["ff_temp"] = ecus[0].freezeFrame.temp;
    doc["ff_maf"] = ecus[0].freezeFrame.maf;
    doc["ff_pres"] = ecus[0].freezeFrame.fuel_pressure;

    JsonArray dtcs_array = doc["dtcs"].to<JsonArray>();
    for (int i = 0; i < ecus[0].num_dtcs; i++) {
        dtcs_array.add(ecus[0].dtcs[i]);
    }

    String output;
    serializeJson(doc, output);
    return output;
}

void parseJsonConfig(String &json_buffer) {
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, json_buffer);

    if (error) {
        Serial.print(F("deserializeJson() failed: "));
        Serial.println(error.c_str());
        return;
    }

    // Parse and update global variables for the main ECU (ecus[0])
    strncpy(ecus[0].vin, doc["vin"] | "VIN_NOT_SET", 17);
    strncpy(ecus[0].cal_id, doc["cal_id"] | "EMULATOR_CAL_ID", 16);
    strncpy(ecus[0].cvn, doc["cvn"] | "A1B2C3D4", 8);

    ecus[0].engine_temp = doc["engine_temp"] | 90;
    ecus[0].engine_rpm = doc["engine_rpm"] | 1500;
    ecus[0].vehicle_speed = doc["vehicle_speed"] | 60;
    ecus[0].maf_rate = doc["maf_rate"] | 10.0;
    ecus[0].timing_advance = doc["timing_advance"] | 5.0;
    ecus[0].engine_load = doc["engine_load"] | 35.0;
    ecus[0].map_pressure = doc["map_pressure"] | 40;
    ecus[0].throttle_pos = doc["throttle_pos"] | 15.0;
    ecus[0].intake_temp = doc["intake_temp"] | 30;
    ecus[0].short_term_fuel_trim = doc["fuel_trim_s"] | 0.0;
    ecus[0].long_term_fuel_trim = doc["fuel_trim_l"] | 2.5;
    ecus[0].o2_voltage = doc["o2_volts"] | 0.45;

    ecus[0].fuel_rate = doc["fuel_rate"] | 1.5;
    ecus[0].fuel_pressure = doc["fuel_pressure"] | 350;
    ecus[0].fuel_level = doc["fuel_level"] | 75.0;
    ecus[0].distance_with_mil = doc["dist_mil"] | 0;
    ecus[0].battery_voltage = doc["voltage"] | 14.2;

    // TCM
    ecus[1].current_gear = doc["tcm_gear"] | 1;

    dynamic_rpm_enabled = doc["dynamic_rpm_enabled"] | false;
    misfire_simulation_enabled = doc["misfire_simulation_enabled"] | false;
    lean_mixture_simulation_enabled = doc["lean_mixture_simulation_enabled"] | false;

    emulatorMode = (EmulatorMode)(doc["mode"] | (int)MODE_OBD_11BIT);
    canBitrate = doc["bitrate"] | 500000;
    frame_delay_ms = doc["frame_delay"] | 0;
    error_injection_rate = doc["error_rate"] | 0;

    // Freeze Frame Data
    ecus[0].freezeFrameSet = doc["ff_set"] | ecus[0].freezeFrameSet;
    ecus[0].freezeFrame.rpm = doc["ff_rpm"] | ecus[0].freezeFrame.rpm;
    ecus[0].freezeFrame.speed = doc["ff_speed"] | ecus[0].freezeFrame.speed;
    ecus[0].freezeFrame.temp = doc["ff_temp"] | ecus[0].freezeFrame.temp;
    ecus[0].freezeFrame.maf = doc["ff_maf"] | ecus[0].freezeFrame.maf;
    ecus[0].freezeFrame.fuel_pressure = doc["ff_pres"] | ecus[0].freezeFrame.fuel_pressure;

    // Clear existing DTCs before loading new ones
    clearDTCs(ecus[0], false, false); // Не відправляємо CAN-відповідь при завантаженні конфігу

    if (doc["dtcs"]) {
        JsonArray dtcs_array = doc["dtcs"].as<JsonArray>();
        for(JsonVariant v : dtcs_array) {
            const char* dtc_str = v.as<const char*>();
            addDTC(ecus[0], dtc_str); // Use addDTC to correctly set freeze frame
        }
    }

    Serial.println("Configuration loaded from JSON.");
    notifyClients();
}

void saveWifi(String ssid, String pass) {
    preferences.begin("obd-config", false);
    preferences.putString("wifi_ssid", ssid);
    preferences.putString("wifi_pass", pass);
    preferences.putBool("configSaved", true); // Також встановлюємо прапорець, що конфігурація існує
    preferences.end();
    Serial.println("WiFi settings saved to NVS.");
}

// Overload for 5-parameter version
void saveWifi(String ssid, String pass, String ip, String gw, String sn) {
    preferences.begin("obd-config", false);
    preferences.putString("wifi_ssid", ssid);
    preferences.putString("wifi_pass", pass);
    preferences.putString("wifi_ip", ip);
    preferences.putString("wifi_gw", gw);
    preferences.putString("wifi_sn", sn);
    preferences.putBool("configSaved", true);
    preferences.end();
    Serial.println("WiFi settings (with IP config) saved to NVS.");
}

void saveConfig() {
    preferences.begin("obd-config", false); // R/W mode

    // --- Global Sim State ---
    preferences.putBool("dynRpm", dynamic_rpm_enabled);
    preferences.putBool("misfireSim", misfire_simulation_enabled);
    preferences.putBool("leanSim", lean_mixture_simulation_enabled);
    
    preferences.putInt("mode", (int)emulatorMode);
    preferences.putInt("bitrate", canBitrate);
    preferences.putInt("fDelay", frame_delay_ms);
    preferences.putInt("errRate", error_injection_rate);

    // --- ECM Data (ecus[0]) ---
    preferences.putString("vin", ecus[0].vin);
    preferences.putString("calId", ecus[0].cal_id);
    preferences.putString("cvn", ecus[0].cvn);
    preferences.putInt("temp", ecus[0].engine_temp);
    preferences.putInt("rpm", ecus[0].engine_rpm);
    preferences.putInt("speed", ecus[0].vehicle_speed);
    preferences.putFloat("maf", ecus[0].maf_rate);
    preferences.putFloat("timing", ecus[0].timing_advance);
    preferences.putFloat("load", ecus[0].engine_load);
    preferences.putInt("map", ecus[0].map_pressure);
    preferences.putFloat("tps", ecus[0].throttle_pos);
    preferences.putInt("iat", ecus[0].intake_temp);
    preferences.putFloat("stft", ecus[0].short_term_fuel_trim);
    preferences.putFloat("ltft", ecus[0].long_term_fuel_trim);

    preferences.putFloat("fuelRate", ecus[0].fuel_rate);
    preferences.putInt("fuelPres", ecus[0].fuel_pressure);
    preferences.putFloat("fuelLvl", ecus[0].fuel_level);
    preferences.putInt("distMil", ecus[0].distance_with_mil);
    preferences.putFloat("voltage", ecus[0].battery_voltage);

    // --- Freeze Frame ---
    preferences.putBool("ff_set", ecus[0].freezeFrameSet);
    preferences.putInt("ff_rpm", ecus[0].freezeFrame.rpm);
    preferences.putInt("ff_speed", ecus[0].freezeFrame.speed);
    preferences.putInt("ff_temp", ecus[0].freezeFrame.temp);
    preferences.putFloat("ff_maf", ecus[0].freezeFrame.maf);
    preferences.putInt("ff_pres", ecus[0].freezeFrame.fuel_pressure);

    // Save DTCs as a string
    String dtcString = "";
    for (int i = 0; i < ecus[0].num_dtcs; i++) {
        dtcString += ecus[0].dtcs[i];
        if (i < ecus[0].num_dtcs - 1) {
            dtcString += ",";
        }
    }
    preferences.putString("dtcs", dtcString);

    // --- TCM Data (ecus[1]) ---
    preferences.putInt("gear", ecus[1].current_gear);
    
    preferences.putBool("configSaved", true); // Magic key to indicate that config exists
    preferences.end();
    Serial.println("Configuration saved to NVS.");
}

void loadConfig() {
    preferences.begin("obd-config", true); // Read-only mode
    
    // --- WiFi ---
    // Завантажуємо налаштування Wi-Fi в першу чергу, незалежно від іншого конфігу.
    wifi_ssid = preferences.getString("wifi_ssid", "");
    wifi_password = preferences.getString("wifi_pass", "");
    wifi_ip = preferences.getString("wifi_ip", "192.168.1.100");
    wifi_gw = preferences.getString("wifi_gw", "192.168.1.1");
    wifi_sn = preferences.getString("wifi_sn", "255.255.255.0");

    if (!preferences.getBool("configSaved", false)) {
        Serial.println("No full configuration found in NVS. Using defaults for other settings.");
        preferences.end();
        return;
    }

    Serial.println("Loading configuration from NVS...");

    // --- Global Sim State ---
    dynamic_rpm_enabled = preferences.getBool("dynRpm", false);
    misfire_simulation_enabled = preferences.getBool("misfireSim", false);
    lean_mixture_simulation_enabled = preferences.getBool("leanSim", false);
    
    emulatorMode = (EmulatorMode)preferences.getInt("mode", (int)MODE_OBD_11BIT);
    canBitrate = preferences.getInt("bitrate", 500000);
    frame_delay_ms = preferences.getInt("fDelay", 0);
    error_injection_rate = preferences.getInt("errRate", 0);

    // --- ECM Data (ecus[0]) ---
    strncpy(ecus[0].vin, preferences.getString("vin", "NVS_VIN_ECM").c_str(), 17);
    strncpy(ecus[0].cal_id, preferences.getString("calId", "NVS_CALID_ECM").c_str(), 16);
    strncpy(ecus[0].cvn, preferences.getString("cvn", "NVSE1E2E3").c_str(), 8);
    ecus[0].engine_temp = preferences.getInt("temp", 90);
    ecus[0].engine_rpm = preferences.getInt("rpm", 800);
    ecus[0].vehicle_speed = preferences.getInt("speed", 0);
    ecus[0].maf_rate = preferences.getFloat("maf", 2.5);
    ecus[0].timing_advance = preferences.getFloat("timing", 10.0);
    ecus[0].engine_load = preferences.getFloat("load", 35.0);
    ecus[0].map_pressure = preferences.getInt("map", 40);
    ecus[0].throttle_pos = preferences.getFloat("tps", 15.0);
    ecus[0].intake_temp = preferences.getInt("iat", 30);
    ecus[0].short_term_fuel_trim = preferences.getFloat("stft", 0.0);
    ecus[0].long_term_fuel_trim = preferences.getFloat("ltft", 2.5);

    ecus[0].fuel_rate = preferences.getFloat("fuelRate", 0.8);
    ecus[0].fuel_pressure = preferences.getInt("fuelPres", 350);
    ecus[0].fuel_level = preferences.getFloat("fuelLvl", 50.0);
    ecus[0].distance_with_mil = preferences.getInt("distMil", 0);
    ecus[0].battery_voltage = preferences.getFloat("voltage", 12.5);

    // --- Freeze Frame ---
    ecus[0].freezeFrameSet = preferences.getBool("ff_set", false);
    ecus[0].freezeFrame.rpm = preferences.getInt("ff_rpm", 0);
    ecus[0].freezeFrame.speed = preferences.getInt("ff_speed", 0);
    ecus[0].freezeFrame.temp = preferences.getInt("ff_temp", 0);
    ecus[0].freezeFrame.maf = preferences.getFloat("ff_maf", 0.0);
    ecus[0].freezeFrame.fuel_pressure = preferences.getInt("ff_pres", 0);

    // Load and parse DTCs
    String dtcString = preferences.getString("dtcs", "");
    ecus[0].num_dtcs = 0; // Reset before loading
    ecus[0].freezeFrameSet = false;
    if (dtcString.length() > 0) {
        int start = 0;
        while(ecus[0].num_dtcs < 5){
            int comma = dtcString.indexOf(',', start);
            String token;
            if(comma == -1) {
                token = dtcString.substring(start);
            } else {
                token = dtcString.substring(start, comma);
            }
            token.trim();
            if(token.length() == 5){
                addDTC(ecus[0], token.c_str()); // This will also set freeze frame if it's the first DTC
            }
            if(comma == -1) break;
            start = comma + 1;
        }
    }
    // Sync permanent DTCs on load
    ecus[0].num_permanent_dtcs = ecus[0].num_dtcs;
    for(int i=0; i<ecus[0].num_dtcs; i++) {
        strcpy(ecus[0].permanent_dtcs[i], ecus[0].dtcs[i]);
    }

    // --- TCM Data (ecus[1]) ---
    ecus[1].current_gear = preferences.getInt("gear", 0);

    preferences.end();
}

void completeDrivingCycle(ECU &ecu, bool use29bit) {
    Serial.println("Simulating Driving Cycle...");
    bool dtc_added_this_cycle = false;

    // --- Part 1: Simulate high RPM/load conditions to trigger faults ---
    if (misfire_simulation_enabled || lean_mixture_simulation_enabled) {
        int original_rpm = ecu.engine_rpm;
        int original_fuel_pressure = ecu.fuel_pressure;
        
        Serial.println("  - Simulating high load phase to check for faults...");
        ecu.engine_rpm = 4000; // Temporarily set high RPM to trigger simulations

        if (misfire_simulation_enabled) {
            if (addDTC(ecu, "P0300")) {
                Serial.println("    -> Misfire simulation triggered P0300.");
                dtc_added_this_cycle = true;
            }
        }

        if (lean_mixture_simulation_enabled) {
            ecu.fuel_pressure = 150 + (rand() % 30); // Simulate low pressure
            if (addDTC(ecu, "P0171")) {
                Serial.println("    -> Lean mixture simulation triggered P0171.");
                dtc_added_this_cycle = true;
            }
        }

        // Restore original values
        ecu.engine_rpm = original_rpm;
        ecu.fuel_pressure = original_fuel_pressure;
        Serial.println("  - High load phase finished.");
    }

    // --- Part 2: Original logic for clearing permanent DTCs ---
    if (ecu.num_dtcs == 0) {
        ecu.error_free_cycles++;
        Serial.printf("  No current DTCs. Error-free cycles: %d/%d\n", ecu.error_free_cycles, CYCLES_THRESHOLD);
        
        if (ecu.error_free_cycles >= CYCLES_THRESHOLD) {
            if (ecu.num_permanent_dtcs > 0) {
                ecu.num_permanent_dtcs = 0; // Clear all permanent DTCs
                for(int i=0; i<MAX_DTCS_PER_ECU; i++) ecu.permanent_dtcs[i][0] = '\0';
                Serial.println("  Threshold reached! Permanent DTCs cleared.");
            }
        }
    } else {
        if (!dtc_added_this_cycle) {
            ecu.error_free_cycles = 0;
            Serial.println("  Current DTCs were present. Error-free cycles counter reset to 0.");
        }
    }
    notifyClients();
}
