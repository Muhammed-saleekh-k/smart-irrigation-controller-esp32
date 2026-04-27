#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <WiFi.h>
#include <PubSubClient.h>
#include <EEPROM.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <RTClib.h>
#include <SPI.h>
#include <SD.h>
#include "Adafruit_PCF8574.h"
#include <Wire.h>
#include <rom/rtc.h>

#define EEPROM_SIZE 4096  // 4KB
#define SSID_ADDR   0
#define PASS_ADDR   32
#define RESET_BUTTON 4
#define LED_BUILTIN 2

//#define Master_power_pin   32 
// --- GLOBAL FLAGS FOR HARDWARE SAFETY ---
bool pcfReady_A = false;
bool pcfReady_B = false;
bool rtcReady   = false;
bool sdReady    = false;

String macAddress;
String statusTopic = "project/irrigation/"+ macAddress + "/status";
String lwtMessage = "offline";

unsigned long previousMillis_1 = 0; // sensor loop
unsigned long previousMillis_2 = 0; // SD log loop
//unsigned long previousMillis_3 = 0;
unsigned long previousMillis_4 = 0; // Timer loop

//EEPROM 
//Capacitive Soil Sensor
const int EEPROM_soilSensor1 = 100;
const int EEPROM_soilSensor2 = EEPROM_soilSensor1 + sizeof(float) * 4 ;

//DHT 22
const int EEPROM_dht22 = EEPROM_soilSensor2 + sizeof(float) * 4;

// DS18B20
const int EEPROM_ds18b20 = EEPROM_dht22 + sizeof(float) * 4;

// Timer
const int EEPROM_timer = 200;
#define MAX_SCHEDULES 30
#define TOTAL_VALVES  12
// Array for 12 valves (index 0 is unused)
bool manualOverride[13] = {false};

//DHT 22
#define DHTPIN 33
#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);
float humidity, dhtTemp;

//Capacitive Soil Moisture Sensor
#define AOUT1 34
#define AOUT2 35
const int numReadings = 10; // for average of soil moisture sensor
int readings1[numReadings]; // array to store values from soil moisture sensor 1  
int readings2[numReadings]; //array to store values from soil moisture sensor 2
int currentIndex = 0;
float total1 = 0; // total readings of sensor 1
float total2 = 0; // total readings of sensor 2
float userHighLimit,userLowLimit;
float avgSensor1, avgSensor2; 

//DS18B20
#define ONE_WIRE_BUS 27
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
float ds18b20Temp = 0.0;

//RTC
RTC_DS3231 rtc;

// SD card
const int chipSelect = 5;

//IO expander
Adafruit_PCF8574 pcf_A; // for valves 1-6 (address 0x20) (pins 0-5)
Adafruit_PCF8574 pcf_B; // for valves 7-12(address 0x21) (pins 0-5)

//Timer
struct ScheduleData {
  uint8_t id;
  char StartTime[6]; 
  char EndTime[6]; 
  char valveName[10];
  uint8_t valveStatus;
  char day[30];
};
#define SIZE_SCHEDULE sizeof(ScheduleData)

// WebServer for provisioning
WebServer server(80);

//MQTT settings
const char* mqtt_server = "46.202.167.106";
const int   mqtt_port   = 1883;
WiFiClient espClient;
PubSubClient client(espClient);
TaskHandle_t mqttTask;
bool firstPublishDone = false;

// Global buffers
char ssid[32];
char password[32];

// Save WiFi credentials to EEPROM
void saveCredentials(const char* newSSID, const char* newPassword) {
  Serial.println("Saving WiFi credentials to EEPROM...");
  for (int i = 0; i < 32; i++) {
    EEPROM.write(SSID_ADDR + i, newSSID[i]);
    EEPROM.write(PASS_ADDR + i, newPassword[i]);
  }
  EEPROM.commit();

  Serial.print("Saved SSID: ");
  Serial.println(newSSID);
}

// Load WiFi credentials from EEPROM
void loadCredentials() {
  for (int i = 0; i < 32; i++) {
    ssid[i] = EEPROM.read(SSID_ADDR + i);
    password[i] = EEPROM.read(PASS_ADDR + i);
  }
  ssid[31] = '\0';
  password[31] = '\0';
}

// Clear WiFi credentials
void clearCredentials() {
  for (int i = 0; i < 64; i++) {
    EEPROM.write(SSID_ADDR + i, 0xFF);
  }
  EEPROM.commit();
  Serial.print("Cleared from EEPROM");
}

// Start SoftAP for provisioning
void startProvisioning() {
  delay(200);
  String apSSID = "OPULANCE-" + WiFi.softAPmacAddress();
  WiFi.softAP(apSSID.c_str());
  Serial.println("Started SoftAP: ");Serial.print(apSSID);
  Serial.println(WiFi.softAPIP());

  // Endpoint: provision WiFi via app
  server.on("/provision", HTTP_POST, []() {
    String body = server.arg("plain");  // raw JSON from React Native
    StaticJsonDocument<200> doc;
    DeserializationError err = deserializeJson(doc, body);

    if (err) {
      server.send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
      return;
    }

    String newSSID = doc["ssid"];
    String newPASS = doc["password"];

    saveCredentials(newSSID.c_str(), newPASS.c_str());
    server.send(200, "application/json", "{\"status\":\"ok\"}");
    delay(2000);
    ESP.restart();
  });

  // Endpoint: reset WiFi credentials
  server.on("/reset", HTTP_GET, []() {
    clearCredentials();
    server.send(200, "application/json", "{\"status\":\"reset\"}");
    delay(2000);
    ESP.restart();
  });
  server.begin();
}

//save schedule into specific EEPROM slot
void saveSchedule(ScheduleData &data){
  if(data.id < 1 || data.id > MAX_SCHEDULES) return;
  int addr = EEPROM_timer + (data.id - 1) * SIZE_SCHEDULE;
  EEPROM.put(addr,data);
  EEPROM.commit();
  Serial.printf("schedule saved to slot: %d\n", data.id);
}

//load schedule from a specific EEPROM slot
bool loadSchedule(uint8_t id, ScheduleData &data){
  if(id < 1 || id > MAX_SCHEDULES) return false;
  int addr = EEPROM_timer + (id - 1) * SIZE_SCHEDULE;
  EEPROM.get(addr, data);
  if(data.id != id || data.valveName[0] == 0xff || data.valveName[0] == '\0') return false;
  return true;
}

//find first empty slot and store new schedule of timer
void storeNewSchedule(ScheduleData &data){
  for(int i = 0; i < MAX_SCHEDULES; i++){
    ScheduleData temp;
    if(!loadSchedule(i,temp)){
      //if empty slot  available
      saveSchedule(data);
      return;
    }
  }
  Serial.println("No free slot available for new Schedule");
}

void deleteSchedule(uint8_t id){
  if(id < 1 || id > MAX_SCHEDULES) return;
  int addr = EEPROM_timer + (id -1) * SIZE_SCHEDULE;
  ScheduleData empty;
  memset(&empty, 0XFF, SIZE_SCHEDULE);
  EEPROM.put(addr, empty);
  EEPROM.commit();
  Serial.printf("Deleted Schedule id : %d\n",id);
}

// FUNCTION for valve on and off (for valves upto 12)
void setValveState(int valveNumber, bool state){
  // pcf8574 is usually active loW for relays
  //if State == true (ON), write LOW
  //if state == false (OFF), write HIGH

  int writeState = state ? HIGH : LOW;

  if (valveNumber >= 1 && valveNumber <= 6){
    // use chip A (0x20)  for 1-6 valves
    int pin = valveNumber - 1;
    if(pcfReady_A) pcf_A.digitalWrite(pin, writeState);
    Serial.printf("Valve %d (Chip A, Pin %d) -> %s\n", valveNumber, pin, state ? "ON" : "OFF");
  } else if (valveNumber >= 7 && valveNumber <= 12){
    //use Chip B (0x21)  for 7-12 valves
    int pin = valveNumber - 7;
    if(pcfReady_B) pcf_B.digitalWrite(pin, writeState);
    Serial.printf("Valve %d (Chip B, Pin %d) -> %s\n", valveNumber, pin, state ? "ON" : "OFF");
  }
}

//MQTT Task (on core 0)
void mqttFunction (void *parameters){
  for(;;){
    if(WiFi.status() == WL_CONNECTED){
      if(!client.connected()){
        Serial.print("Attempting MQTT connection...");
        String clientId = "esp32-" + macAddress;
        if(client.connect(clientId.c_str(), statusTopic.c_str(), 1, true, lwtMessage.c_str())){
          Serial.print("connected to MQTT");
          client.publish(statusTopic.c_str(), "online", true);
          client.subscribe(("project/irrigation/"+ macAddress +"/#").c_str());
          // publish device info after first connection
          if(!firstPublishDone){
            StaticJsonDocument<256> doc;
            doc["mac"] = macAddress;
            doc["ip"] = WiFi.localIP().toString();
            doc["fw_version"] = "1.0.0";

            char payload[256];
            serializeJson(doc, payload);
            client.publish(
              ("project/irrigation/" + macAddress + "/register").c_str(),
                payload
              );

              Serial.print("Published MAC info: ");
              Serial.println(payload);
              firstPublishDone = true;
            
            if (!SD.begin(chipSelect)) {
              Serial.println("SD card initialization failed!");
              sdReady = false;
            }else{
              Serial.print("SDCARD is ready");
              sdReady = true;
            }

            client.subscribe(("project/irrigation/"+ macAddress +"/time").c_str());
            client.subscribe(("project/irrigation/"+ macAddress +"/valve_1").c_str());
            client.subscribe(("project/irrigation/"+ macAddress +"/valve_2").c_str());
            client.subscribe(("project/irrigation/"+ macAddress +"/motor_1").c_str());

            client.subscribe(("project/irrigation/"+ macAddress +"/timer").c_str());
            client.subscribe(("project/irrigation/"+ macAddress +"/delete").c_str());
          }
        }else{
        Serial.print("Failed, rc=");
        Serial.print(client.state());
        Serial.println(" retrying ...");
        vTaskDelay(500 / portTICK_PERIOD_MS); 
        continue;
       }
      }
      client.loop();
      vTaskDelay(10 / portTICK_PERIOD_MS); // 10 ms
    }else {
      vTaskDelay(1000 / portTICK_PERIOD_MS); // 1 sec
    }
  }
}

void callback(char* topic, byte* payload, unsigned int length){
  String value ="";
  for(int i =0 ;i < length; i++){
    value += (char)payload[i];
  }

  if(strcmp(topic,("project/irrigation/"+ macAddress +"/time").c_str()) == 0){
    Serial.print("Received Server Time: ");
    Serial.println(value);  // e.g. "2025-09-29T12:45:30.000Z"

   if(rtcReady){
     // Parse date & time from ISO 8601
    int year   = value.substring(0, 4).toInt();
    int month  = value.substring(5, 7).toInt();
    int day    = value.substring(8, 10).toInt();
    int hour   = value.substring(11, 13).toInt();
    int minute = value.substring(14, 16).toInt();
    int second = value.substring(17, 19).toInt();

    // Create a DateTime object (UTC)
    DateTime utc(year, month, day, hour, minute, second);

    // Convert to IST by adding 5 hours 30 minutes in seconds
    uint32_t ist_converted = utc.unixtime() + 5*3600 + 30*60;  // 5*3600 + 30*60 = 19800 sec
    DateTime ist(ist_converted);

    // Set RTC to IST
    rtc.adjust(ist);

    Serial.printf("RTC updated to IST: %04d-%02d-%02d %02d:%02d:%02d\n", ist.year(), ist.month(), ist.day(), ist.hour(), ist.minute(), ist.second());
   }
  }
  /*if(strcmp(topic, ("project/irrigation/"+ macAddress +"/valve_1").c_str())== 0){
    // JSON is 1 or 0
    manualOverride_1 = true;
    if(pcfReady){
      pcf.digitalWrite(P0, value == "1");
      Serial.print("P0 is working");
    }
  }
  if(strcmp(topic,("project/irrigation/"+ macAddress +"/valve_2").c_str())== 0){
    // JSON is 1 or 0
    manualOverride_2 = true;
    if(pcfReady) pcf.digitalWrite(P1, value == "1");
  }
  if(strcmp(topic,("project/irrigation/"+ macAddress +"/motor_1").c_str())== 0){
    // JSON is 1 or 0
    manualOverride_3 = true;
    if(pcfReady) pcf.digitalWrite(P2, value == "1");
  }*/

  //manual control
  if(String(topic).indexOf("/valve_") > 0){
    String t = String(topic);
    int lastSlash = t.lastIndexOf('_');
    String numstr = t.substring(lastSlash + 1);
    int vNum = numstr.toInt();

    if (vNum >= 1 && vNum <= 12) {
      bool state = (value == "1");
      setValveState(vNum, state);

      manualOverride[vNum] = true;
      Serial.printf("Manual override: Valve %d -> %d \n", vNum, state);
    }
  } 

  if(strcmp(topic,("project/irrigation/"+ macAddress +"/timer").c_str())== 0){
    // JSON is 1/08:00/09:00/valve_1/1/Mon,Tue,Wed
    ScheduleData data;

    // create a copy of string
    char payloadCopy[length + 1];
    strncpy(payloadCopy, (char*)payload, length);
    payloadCopy[length] = '\0';
    // split payload into tokens 
    char* token = strtok(payloadCopy, "/");
    Serial.print(payloadCopy);
    //Extract Time interval
    if(token != NULL){
      data.id = atoi(token);
      Serial.print(data.id);
      token = strtok(NULL, "/");
    }
    if(token != NULL) {
      strcpy(data.StartTime, token);
      token = strtok(NULL, "/");
    }
    if(token != NULL){
      strcpy(data.EndTime, token);
      token = strtok(NULL, "/");
    }
    //Extract valve name
    if(token != NULL){
      strcpy(data.valveName, token);
      token = strtok(NULL, "/");
    }
    //Extract valve status
    if(token != NULL){
      data.valveStatus = atoi(token);
      token = strtok(NULL, "/");
    }
    //Extract day
    if(token != NULL){
      strcpy(data.day, token);
    }
    storeNewSchedule(data);
    
   String vName = String(data.valveName);
   vName.replace("valve", ""); vName.replace("_", "");
   int vNum = vName.toInt();
   manualOverride[vNum] = false;
  }
  if(strcmp(topic,("project/irrigation/"+ macAddress +"/delete").c_str()) == 0){
    int id = value.toInt();
    deleteSchedule(id);
  }
  if(strcmp(topic,("project/irrigation/"+ macAddress +"/calibration").c_str()) == 0){
    
  }
}

//timer Function
void timerOn(const char* StartTime,const char*  EndTime,String valveName,uint8_t valveStatus){
  DateTime now = rtc.now();
  char currentTime[9];
  sprintf(currentTime, "%02d:%02d:%02d", now.hour(),now.minute(),now.second());

  bool inTime = strcmp(currentTime, StartTime)>= 0 && strcmp(currentTime, EndTime) < 0;
  
  // Remove valve or valve_ prefix only the valve number needed
  valveName.replace("valve", "");
  valveName.replace("_", "");
  int valveNum = valveName.toInt();

  //Only if in Time
  // If the Timer is active, we force Manual Mode OFF (Timer takes priority)
  if(inTime){
    Serial.print("TImer function is reached");
    //if timer starts , clear manual override so timer takes full control
    manualOverride[valveNum] = false;
    setValveState(valveNum, (valveStatus == 1)); // Turns ON
  }else{
    //if not in time, we check manual mode is on or not , if ON we prefer it
    if(manualOverride[valveNum] ==  true) return;

    //if no manual override, ensure valve is off
    setValveState(valveNum, false); //Turns OFF
  } 
}
void setup() {
  // keep the main relay board off immediately
  //gpio_set_level((gpio_num_t)Master_power_pin, 1);
 // pinMode(Master_power_pin, OUTPUT);
  //digitalWrite(Master_power_pin, HIGH);

  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Disable Brownout Detector
  Serial.begin(115200);
  delay(1000);

  EEPROM.begin(EEPROM_SIZE);
  Serial.println(rtc_get_reset_reason(0));
  //pins
  pinMode(RESET_BUTTON, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(DHTPIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(AOUT1, ADC_11db); // for 0-3.6v range
  analogSetPinAttenuation(AOUT2, ADC_11db);
  //IO expander
  Wire.begin();

  //  CHECK PCF8574 A (0 x20) - valves 1-6
  if (pcf_A.begin(0x38)) { 
    Serial.println("PCF8574 A Found");
    pcfReady_A = true;
    for(int i = 0; i < 8; i++){
      pcf_A.pinMode(i, OUTPUT);
      pcf_A.digitalWrite(i, LOW); // START OFF (LOW for relay)
    }
  } else {
    Serial.println("PCF8574 A Missing - Valves Disabled");
    pcfReady_A = false;
  }

  // CHECK PCF8574 B (0x21)  valves 7-12
  if(pcf_B.begin(0x21)){
    pcfReady_B = true;
    Serial.println("PCF8574 B Found");
    for(int i = 0; i < 8 ; i++){
      pcf_B.pinMode(i, OUTPUT);
      pcf_B.digitalWrite(i, LOW); //start OFF (LOW for relay)
    } 
    
  }else{
      Serial.println("PCF8574 B missing");
      pcfReady_B = false;
  }
  
  //digitalWrite(Master_power_pin, LOW);
  // 3. CHECK RTC
  if(rtc.begin()) {
    Serial.println("RTC Found");
    rtcReady = true;
    if (rtc.lostPower()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  } else {
    Serial.println("RTC Missing - Timers Disabled");
    rtcReady = false;
  }
  /*if (!pcf.begin(0x38)) {  // replace 0x20 with your detected address
    Serial.println("PCF8574 not found!");
    while (1);
  }
  Serial.println("PCF8574 ready");
  pcf.pinMode(P0,OUTPUT);
  pcf.pinMode(P1,OUTPUT);
  pcf.pinMode(P2,OUTPUT);
  pcf.digitalWrite(P0,LOW);
  pcf.digitalWrite(P1,LOW);
  pcf.digitalWrite(P2,LOW);*/

  // --- 1. Initialize PCF8574 (IO Expander) ---
  // We now know for sure it is at 0x38
  /*if (!pcf.begin(0x38)) { 
    Serial.println("PCF8574 Error! Check wiring.");
    // We do NOT use while(1) so the code keeps running, 
    // but the valves won't work.
  } else {
    Serial.println("PCF8574 Ready at 0x38");
    // Only set pins if the device was found
    pcf.pinMode(P0, OUTPUT);
    pcf.pinMode(P1, OUTPUT);
    pcf.pinMode(P2, OUTPUT);
    pcf.digitalWrite(P0, LOW);
    pcf.digitalWrite(P1, LOW);
    pcf.digitalWrite(P2, LOW);
  }

  // --- 2. Initialize RTC (Real Time Clock) ---
  // We know it is at 0x68
  if (!rtc.begin()) {
    Serial.println("Couldn't find RTC! Check wiring.");
  } else {
    Serial.println("RTC Found at 0x68");
    
    // Check if the RTC lost power and needs resetting
    if (rtc.lostPower()) {
      Serial.println("RTC lost power, setting time!");
      // This sets the RTC to the date & time this sketch was compiled
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
  }
  */
  //sensors
  sensors.begin();
  dht.begin();
  //rtc.begin();

  // Load WiFi credentials
  loadCredentials();
  Serial.print("Loaded SSID: "); Serial.println(ssid);

  // If no credentials → start provisioning
  if (strlen(ssid) == 0 || ssid[0] == (char)0xFF) {
    startProvisioning();
  } else {
    WiFi.begin(ssid, password);
    Serial.println("Connecting to WiFi...");
    unsigned long startAttemptTime = millis();

    while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < 20000) {
      Serial.print(".");
      delay(500);
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.println("\nConnected!");
      Serial.print("IP Address: "); Serial.println(WiFi.localIP());
      macAddress = WiFi.macAddress();
      digitalWrite(LED_BUILTIN, HIGH);

      // Connect to MQTT
      client.setServer(mqtt_server, mqtt_port);
      client.setCallback(callback);

      //MQTT task on core 0
      xTaskCreatePinnedToCore(
        mqttFunction,//function
        "mqttTask", // name
        8192,// stack size
        NULL,// parameter
        1,// priority
        &mqttTask,//task handle
        0 //core
        );

    } else {
      digitalWrite(LED_BUILTIN, LOW);
      Serial.println("\nFailed WiFi. Starting provisioning...");
      startProvisioning();
    }
  }

  //soil moisture sensor
  for (int i = 0; i < numReadings; i++){
    readings1[i] = 0;
    readings2[i] = 0;
  }

  //RTC
  DateTime now = rtc.now();
  String time = String(now.hour())+":"+String(now.minute())+":"+String(now.second());
}

//function to save data into SD card
void logSd(float avgSensor1, float avgSensor2, float humidity, float dhtTemp, float ds18b20Temp){
  if(!sdReady || !rtcReady) return;

  DateTime now = rtc.now();
  String time = String(now.hour())+":"+String(now.minute());

  String soil1file = "S1("+String(now.day())+String(now.month())+String(now.year()).substring(2)+").txt";
  String soil2file = "S2("+String(now.day())+String(now.month())+String(now.year()).substring(2)+").txt";
  String dhthumidity = "HUM("+String(now.day())+String(now.month())+String(now.year()).substring(2)+").txt";
  String dhttemperature = "TEMP("+String(now.day())+String(now.month())+String(now.year()).substring(2)+").txt";
  String ds18b20temperature = "ds18b20("+String(now.day())+String(now.month())+String(now.year()).substring(2)+").txt";

  File file;
  
  file = SD.open(soil1file, FILE_WRITE);
  if(file){
    file.println(time);file.print("->");file.print(avgSensor1);
    file.close();
  }
  file = SD.open(soil2file, FILE_WRITE);
  if(file){
    file.println(time);file.print("->");file.print(avgSensor2);
    file.close();
  }

  file = SD.open(dhthumidity, FILE_WRITE);
  if(file){
    file.println(time);file.print("->");file.print(humidity);
    file.close();
  }
  file = SD.open(dhttemperature, FILE_WRITE);
  if(file){
    file.println(time);file.print("->");file.print(dhtTemp);
    file.close();
  }

  file = SD.open(ds18b20temperature, FILE_WRITE);
  if(file){
    file.println(time);file.print("->");file.print(ds18b20Temp);
    file.close();
  }
}

void loop() {
  if (WiFi.getMode() == WIFI_AP) {
    server.handleClient();  // Handle provisioning requests from app
    return;
  }

  // Reset button handling
  if(digitalRead(RESET_BUTTON) == LOW){
    delay(50); //debounce delay
    if (digitalRead(RESET_BUTTON) == LOW ){
      Serial.print("Reset Button pressed. Clearing saved credentials..");
      clearCredentials();
      firstPublishDone = false;
      delay(500);
      ESP.restart();
    }
  }

// sensor loop (every 3s)
  unsigned long currentMillis_1 = millis();
  if( currentMillis_1 - previousMillis_1 >= 3000){
  previousMillis_1 = currentMillis_1;
  
  //soil moisture sensor
  int rawValue1 = analogRead(AOUT1);
  int rawValue2 = analogRead(AOUT2);
  
   total1 = total1 - readings1[currentIndex];
   readings1[currentIndex] = rawValue1;
   total1 = total1 + readings1[currentIndex];

   total2 = total2 - readings2[currentIndex];
   readings2[currentIndex] = rawValue2;
   total2 = total2 + readings2[currentIndex];

   currentIndex = (currentIndex + 1) %numReadings; // update currentIndex
   //Average values of soil moisture sensor
   avgSensor1 = total1 / numReadings;
   avgSensor2 = total2 / numReadings;

   static int count = 0;
   if(count < numReadings){
     count++;
   }else{
    if(client.connected()){
    String soilValue1 = String(avgSensor1, 2);
    String soilValue2 = String(avgSensor2, 2);
    client.publish(("project/irrigation/"+ macAddress +"/soilsensor1").c_str(), soilValue1.c_str());
    client.publish(("project/irrigation/"+ macAddress +"/soilsensor2").c_str(), soilValue2.c_str());
    Serial.print("Soil moisture 1 = ");Serial.println(soilValue1);
    Serial.print("Soil moisture 2 = ");Serial.println(soilValue2);
    }
  }

  //Read  humidity and tempereature from DHT22
  humidity = dht.readHumidity();
  dhtTemp = dht.readTemperature();
  if(client.connected()){
    String humValue = String(humidity, 2);
    String dhtTempValue = String(dhtTemp, 2);
    client.publish(("project/irrigation/"+ macAddress +"/dhthum").c_str(), humValue.c_str());
    client.publish(("project/irrigation/"+ macAddress +"/dhttemp").c_str(), dhtTempValue.c_str());
    Serial.print("Humidity: ");Serial.println(humValue);
    Serial.print("dhtTemp: ");Serial.println(dhtTempValue);
  }

  //DS18B20 temperature
  //noInterrupts();   // disable interrupts temporarily
  sensors.requestTemperatures();
  ds18b20Temp = sensors.getTempCByIndex(0);
  //interrupts();     // enable interrupts back

  if( ds18b20Temp == -127.00 || ds18b20Temp == DEVICE_DISCONNECTED_C ){
    Serial.print("DS18B20 not responding...");
  }else{
    if(client.connected()){
      String ds18b20value = String(ds18b20Temp, 2);
      client.publish(("project/irrigation/"+ macAddress +"/ds18b20").c_str(), ds18b20value.c_str());
      Serial.print("DS18B20 Temperature");Serial.println(ds18b20value);
    }
  }

  //EEPROM.put(EEPROM_soilSensor1, avgSensor1);
  //EEPROM.put(EEPROM_soilSensor2, avgSensor2);
  //EEPROM.put(EEPROM_dht22, humidity);
  //EEPROM.put(EEPROM_dht22 + sizeof (float), dhtTemp);
  //EEPROM.put(EEPROM_ds18b20, ds18b20Temp);
  //EEPROM.commit();
  }

// save to SD card  (every 60 s)
  unsigned long currentMillis_2 = millis();
  if(currentMillis_2 - previousMillis_2  >= 60000){
    previousMillis_2 = currentMillis_2;
    //save sensor values to SD card at every 1 minute gap
   logSd(avgSensor1, avgSensor2, humidity, dhtTemp, ds18b20Temp);
  }

  //Timer (every 1 s)
  unsigned long currentMillis_4 = millis();
  if(currentMillis_4 - previousMillis_4 >= 1000){
    previousMillis_4 = currentMillis_4;
  
    DateTime now = rtc.now();
    char currentTime[9];
    sprintf(currentTime, "%02d:%02d:%02d", now.hour(),now.minute(),now.second());

    String daysOfWeek[] = {"Sun","Mon","Tue","Wed","Thu","Fri","Sat"};
    String today = daysOfWeek[now.dayOfTheWeek()];
    Serial.print(currentTime);
    Serial.println(today);

    for(int i = 0; i < MAX_SCHEDULES; i++){
      ScheduleData data;
      if (loadSchedule(i, data)){
        //Serial.println("entered 1st loop");
        if (String(data.day).indexOf(today) >= 0){
          //Serial.println("entered 2nd loop");
          /*String valve = String(data.valveName);
          valve.trim();
          valve.toLowerCase();
          Serial.println("Valve name cleaned: [");
          Serial.print(valve);
          Serial.println("]");
          //Serial.println(data.EndTime);
          if(strcmp(currentTime, data.StartTime) >= 0 && strcmp(currentTime, data.EndTime) <= 0){
            Serial.println("entered 3rd loop");
            if(valve == "valve1" || valve == "valve_1"){
              pcf.digitalWrite(P0, data.valveStatus ? HIGH : LOW);
              Serial.println("P0 activated");
            } else if(valve == "valve2" || valve == "valve_2"){
              pcf.digitalWrite(P1, data.valveStatus ? HIGH : LOW);
              Serial.println("P1 activated");
            }else if(valve == "motor1" || valve == "motor_1"){
              pcf.digitalWrite(P2, data.valveStatus ? HIGH : LOW);
              Serial.println("P2 activated");
            }
          }else {
            if(valve == "valve1") pcf.digitalWrite(P0, LOW);
            if(valve == "valve2") pcf.digitalWrite(P1, LOW);
            if(valve == "motor1") pcf.digitalWrite(P2, LOW);
          }*/

          String valve = String(data.valveName);
          valve.trim();
          valve.toLowerCase();
          Serial.println("Valve name cleaned: [");
          Serial.print(valve);
          Serial.println("]");
          timerOn(data.StartTime,data.EndTime,valve,data.valveStatus);
        }
      }
    }
  }
}