/******************  ALEXA INTEGRATION LIBRARIES *************************************/
#include "fauxmoESP.h"            //https://bitbucket.org/xoseperez/fauxmoesp/downloads/
#include <ESP8266mDNS.h>          //if you get an error here you need to install the ESP8266 board manager
/******************  WIFI MANAGER LIBRARIES *************************************/
#include <FS.h>  
#include <DNSServer.h>
#include <ESP8266WebServer.h>
#include <WiFiManager.h>          //https://github.com/tzapu/WiFiManager
#include <ArduinoJson.h>          //https://github.com/bblanchon/ArduinoJson //this needs to be first, or it all crashes and burns...
/******************  SKETCH SPECIFIC LIBRARIES *************************************/
#include <AH_EasyDriver.h>        //http://www.alhin.de/arduino/downloads/AH_EasyDriver_20120512.zip

/******************  BASIC PACKAGE LIBRARIES *************************************/
#include <SimpleTimer.h>          //https://github.com/thehookup/Simple-Timer-Library
#include <PubSubClient.h>         //https://github.com/knolleary/pubsubclient
#include <ESP8266WiFi.h>          //if you get an error here you need to install the ESP8266 board manager 
#include <ESP8266mDNS.h>          //if you get an error here you need to install the ESP8266 board manager 
#include <ArduinoOTA.h>           //ArduinoOTA is now included with the ArduinoIDE
#include <ESP8266HTTPClient.h>

/*****************  START USER CONFIG SECTION *********************************/
/*****************  START USER CONFIG SECTION *********************************/
/*****************  START USER CONFIG SECTION *********************************/
/*****************  START USER CONFIG SECTION *********************************/

//define your default values here, if there are different values in config.json, they are overwritten.
char alexa_id[20];
char rotations[6] = "18";
char current_position[6] = "0";
char slave_ip[16] = "";

#define STEPPER_SPEED             35                  //Defines the speed in RPM for your stepper motor
#define STEPPER_STEPS_PER_REV     1028                //Defines the number of pulses that is required for the stepper to rotate 360 degrees
#define STEPPER_MICROSTEPPING     0                   //Defines microstepping 0 = no microstepping, 1 = 1/2 stepping, 2 = 1/4 stepping 
#define DRIVER_INVERTED_SLEEP     1                   //Defines sleep while pin high.  If your motor will not rotate freely when on boot, comment this line out.


#define STEPPER_DIR_PIN           D6
#define STEPPER_STEP_PIN          D7
#define STEPPER_SLEEP_PIN         D5
#define STEPPER_MICROSTEP_1_PIN   14
#define STEPPER_MICROSTEP_2_PIN   12
#define STEPPER_POWER             D8

const char* MASTER_DEVICE_NAME = "blinds";
const char* SLAVE_DEVICE_NAME = "bedroom blinds";
const char* SLAVE_MDNS_NAME = "bedroom-blinds";
const char* MASTER_MDNS_NAME = "blinds-master";
 
/*****************  END USER CONFIG SECTION *********************************/
/*****************  END USER CONFIG SECTION *********************************/
/*****************  END USER CONFIG SECTION *********************************/
/*****************  END USER CONFIG SECTION *********************************/
/*****************  END USER CONFIG SECTION *********************************/

WiFiClient espClient;
PubSubClient client(espClient);
SimpleTimer timer;
AH_EasyDriver shadeStepper(STEPPER_STEPS_PER_REV, STEPPER_DIR_PIN ,STEPPER_STEP_PIN,STEPPER_MICROSTEP_1_PIN,STEPPER_MICROSTEP_2_PIN,STEPPER_SLEEP_PIN);
fauxmoESP fauxmo;

//Global Variables
bool shouldSaveConfig = false;
bool boot = true;
bool otaInProgress = false;
int currentPosition = 0;
int newPosition = 0;
bool moving = false;
char positionPublish[50];
int bedroomCurrentPosition = 0; // nothing done with this currently, but way to get state from secondary blind
unsigned char bedroomTargetValue = 0;
IPAddress slaveResolvedIp;
unsigned long lastSlaveResolveMs = 0;
unsigned long slaveBackoffMs = 10000;
bool slaveReachable = true;
bool pendingSlaveSend = false;
bool pendingSlaveState = false;
unsigned char pendingSlaveValue = 0;

#define SLAVE_HTTP_TIMEOUT_MS   1000
#define SLAVE_RESOLVE_INTERVAL  10000
#define SLAVE_BACKOFF_MAX       60000

bool resolveSlaveIp(IPAddress &out) {
  if (strlen(slave_ip) > 0) {
    return out.fromString(slave_ip);
  }

  unsigned long now = millis();
  if (now - lastSlaveResolveMs > slaveBackoffMs) {
    lastSlaveResolveMs = now;
    IPAddress ip;
    String host = String(SLAVE_MDNS_NAME) + ".local";
    if (WiFi.hostByName(host.c_str(), ip, 1000)) {
      slaveResolvedIp = ip;
      slaveBackoffMs = SLAVE_RESOLVE_INTERVAL;
    }
  }

  if (slaveResolvedIp != INADDR_NONE) {
    out = slaveResolvedIp;
    return true;
  }

  return false;
}

void markSlaveUnreachable() {
  slaveReachable = false;
  slaveResolvedIp = INADDR_NONE;
  slaveBackoffMs = min(slaveBackoffMs * 2, (unsigned long)SLAVE_BACKOFF_MAX);
  Serial.print("slave unreachable, backoff ");
  Serial.print(slaveBackoffMs);
  Serial.println("ms");
}

void markSlaveReachable() {
  slaveReachable = true;
  slaveBackoffMs = SLAVE_RESOLVE_INTERVAL;
}

void sendSlaveTarget(bool state, unsigned char value) {
  IPAddress targetIp;
  if (!resolveSlaveIp(targetIp)) {
    Serial.println("slave not found (set slave_ip or use mDNS)");
    return;
  }

  WiFiClient wifiClient;
  wifiClient.setTimeout(SLAVE_HTTP_TIMEOUT_MS);
  HTTPClient http;
  http.setTimeout(SLAVE_HTTP_TIMEOUT_MS);
  String url = String("http://") + targetIp.toString() + "/target";

  if (!http.begin(wifiClient, url)) {
    Serial.println("failed to start HTTP client for slave");
    return;
  }

  http.addHeader("Content-Type", "application/json");
  DynamicJsonDocument doc(256);
  doc["state"] = state;
  doc["value"] = value;
  String body;
  serializeJson(doc, body);
  int code = http.POST(body);
  if (code <= 0) {
    Serial.print("slave target HTTP error: ");
    Serial.println(code);
    markSlaveUnreachable();
  } else {
    markSlaveReachable();
  }
  http.end();

  bedroomTargetValue = state ? value : 0;
}

void processPendingSlaveTarget() {
  if (!pendingSlaveSend) {
    return;
  }
  if (moving) return;

  pendingSlaveSend = false;
  sendSlaveTarget(pendingSlaveState, pendingSlaveValue);
}

void pollSlaveState() {
  if (moving) return;

  IPAddress targetIp;
  if (!resolveSlaveIp(targetIp)) {
    return;
  }

  WiFiClient wifiClient;
  wifiClient.setTimeout(SLAVE_HTTP_TIMEOUT_MS);
  HTTPClient http;
  http.setTimeout(SLAVE_HTTP_TIMEOUT_MS);
  String url = String("http://") + targetIp.toString() + "/state";
  if (!http.begin(wifiClient, url)) {
    return;
  }

  int code = http.GET();
  if (code == HTTP_CODE_OK) {
    String payload = http.getString();
    DynamicJsonDocument doc(256);
    DeserializationError error = deserializeJson(doc, payload);
    if (!error) {
      bedroomCurrentPosition = doc["current_position"] | bedroomCurrentPosition;
    }
    markSlaveReachable();
  } else if (code <= 0) {
    markSlaveUnreachable();
  }
  http.end();
}

//callback notifying us of the need to save config
void saveConfigCallback () {
  Serial.println("Should save config");
  shouldSaveConfig = true;
}

void configPortal()
{
  
  Serial.println("mounting FS...");
  if (SPIFFS.begin()) 
  {
    Serial.println("mounted file system");
    if (SPIFFS.exists("/storedPosition.json"))
    {
      File storedFile = SPIFFS.open("/storedPosition.json", "r");
      if (storedFile) 
      {
        Serial.println("opened config file");
        size_t size = storedFile.size();
        // Allocate a buffer to store contents of the file.
        std::unique_ptr<char[]> buf(new char[size]);
        storedFile.readBytes(buf.get(), size);
        // DynamicJsonBuffer jsonBuffer;
        DynamicJsonDocument doc(1024); // Adjust size as necessary
        // JsonObject& json = jsonBuffer.parseObject(buf.get());
        DeserializationError error = deserializeJson(doc, buf.get());
        
        // if (error) {
        //   Serial.print(F("deserializeJson() failed: "));
        //   Serial.println(error.c_str());
        //   return;
        // }

        // json.printTo(Serial);
        //if (json.success())
        if (!error) 
        {
          Serial.println("\nparsed json");
          JsonObject json = doc.as<JsonObject>();
          serializeJson(json, Serial); // for debugging
          strcpy(current_position, json["current_position"]);
          String tempPos = String((char *)current_position);
          currentPosition = tempPos.toInt();
          newPosition = tempPos.toInt();
          boot = false;
         } 
        else 
        {
          Serial.println("failed to load json config");
        }
      }
    }
    if (SPIFFS.exists("/config.json")) 
    {
      //file exists, reading and loading
      Serial.println("reading config file");
      File configFile = SPIFFS.open("/config.json", "r");
      if (configFile) 
      {
        Serial.println("opened config file");
        size_t size = configFile.size();
        // Allocate a buffer to store contents of the file.
        std::unique_ptr<char[]> buf(new char[size]);
        configFile.readBytes(buf.get(), size);
        // DynamicJsonBuffer jsonBuffer;
        // JsonObject& json = jsonBuffer.parseObject(buf.get());
        // Assuming 'input' is a String containing your JSON data
        //DynamicJsonDocument doc2(size); // Increase size if your JSON is larger
        DynamicJsonDocument doc2(1024); // Increase size if your JSON is larger
        DeserializationError error = deserializeJson(doc2, buf.get());
        if (!error) {
          //JsonObject root = doc.as<JsonObject>();
          JsonObject json = doc2.as<JsonObject>();
          serializeJson(json, Serial);
          strcpy(alexa_id, json["alexa_id"]);
          strcpy(rotations, json["rotations"]);  
          if (json.containsKey("slave_ip")) {
            strcpy(slave_ip, json["slave_ip"]);
          }
        } else {
          Serial.println("failed to load json config");
        }
        configFile.close();
      }
    }
  } 
  else 
  {
    Serial.println("failed to mount FS");
  }
  //end read



  // The extra parameters to be configured (can be either global or just in the setup)
  // After connecting, parameter.getValue() will get you the configured value
  // id/name placeholder/prompt default length
  WiFiManagerParameter custom_alexa_id("ID", "Unique Alexa ID", alexa_id, 20);
  WiFiManagerParameter custom_rotations("rotations", "Rotations (12 recommended)", rotations, 6);
  WiFiManagerParameter custom_slave_ip("slave_ip", "Slave IP (bedroom)", slave_ip, 16);

  //WiFiManager
  //Local intialization. Once its business is done, there is no need to keep it around
  WiFiManager wifiManager;

  //set config save notify callback
  wifiManager.setSaveConfigCallback(saveConfigCallback);
  
  //add all your parameters here
  wifiManager.addParameter(&custom_alexa_id);
  wifiManager.addParameter(&custom_rotations);
  wifiManager.addParameter(&custom_slave_ip);

  //reset settings - for testing
  if(digitalRead(D1) == LOW)
  {
    wifiManager.resetSettings();
  }

  //set minimu quality of signal so it ignores AP's under that quality
  //defaults to 8%
  //wifiManager.setMinimumSignalQuality();
  
  wifiManager.setConnectTimeout(15);

  // If we already have saved WiFi creds, keep the portal timeout short
  // so a cold-boot failure retries quickly.  If no creds are stored
  // (first-time setup / after wifiManager.resetSettings()) leave the
  // portal open long enough to get your phone out and configure it.
  if (WiFi.SSID().length() > 0) {
    wifiManager.setConfigPortalTimeout(30);
  } else {
    wifiManager.setConfigPortalTimeout(180);
  }

  if (!wifiManager.autoConnect("Blinds_Setup")) {
    Serial.println("failed to connect - resetting to retry");
    delay(1000);
    ESP.reset();
    delay(5000);
  }

  //if you get here you have connected to the WiFi
  Serial.println("connected...");

  //read updated parameters
  strcpy(alexa_id, custom_alexa_id.getValue());
  strcpy(rotations, custom_rotations.getValue());
  strcpy(slave_ip, custom_slave_ip.getValue());

  //save the custom parameters to FS
  if (shouldSaveConfig) {
    Serial.println("saving config");
    saveConfig(alexa_id, rotations);
  }
}

void saveConfig(char alexaId[], char rots[]){
  DynamicJsonDocument doc3(1024);
  JsonObject json = doc3.to<JsonObject>();
  json["alexa_id"] = alexaId;
  json["rotations"] = rots;
  json["slave_ip"] = slave_ip;

  File configFile = SPIFFS.open("/config.json", "w");
  if (configFile) {
      serializeJson(json, Serial);
      serializeJson(json, configFile);
      configFile.close();
  } else {
      Serial.println("failed to open config file for writing");
  }
}

void processStepper()
{
  if (newPosition > currentPosition)
  {
    digitalWrite(STEPPER_POWER, HIGH);
    #if DRIVER_INVERTED_SLEEP == 1
    Serial.println("\nprocessStepper -> new > current -> sleepON()");
    shadeStepper.sleepON();
    #endif
    #if DRIVER_INVERTED_SLEEP == 0
    Serial.println("\nprocessStepper -> new > current -> sleepOFF()");
    shadeStepper.sleepOFF();
    #endif
    shadeStepper.move(80, FORWARD);
    currentPosition++;
    moving = true;
  }
  if (newPosition < currentPosition)
  {
    digitalWrite(STEPPER_POWER, HIGH);
    #if DRIVER_INVERTED_SLEEP == 1
    Serial.println("\nprocessStepper -> new < current -> sleepON()");
    shadeStepper.sleepON();
    #endif
    #if DRIVER_INVERTED_SLEEP == 0
    Serial.println("\nprocessStepper -> new < current -> sleepOFF()");
    shadeStepper.sleepOFF();
    #endif
    shadeStepper.move(80, BACKWARD);
    currentPosition--;
    moving = true;
  }
  if (newPosition == currentPosition && moving == true)
  {
    #if DRIVER_INVERTED_SLEEP == 1
    Serial.println("\nprocessStepper -> new == current -> sleepOFF()");
    shadeStepper.sleepOFF();
    #endif
    #if DRIVER_INVERTED_SLEEP == 0
    Serial.println("\nprocessStepper -> new == current -> sleepON()");
    shadeStepper.sleepON();
    #endif
    digitalWrite(STEPPER_POWER, LOW);
    savePosition(currentPosition);
    moving = false;
  }
  // Serial.println(currentPosition);
  // Serial.println(newPosition);
  // Serial.print(currentPosition);
  // Serial.print(" -> ");
  // Serial.print(newPosition);
}

void savePosition(int pos){
  String temp_str = String(pos);
  temp_str.toCharArray(positionPublish, temp_str.length() + 1);
  Serial.print("saving position as ");
  Serial.println(positionPublish);
  DynamicJsonDocument doc4(1024);
  JsonObject json = doc4.to<JsonObject>();
  json["current_position"] = positionPublish;

  File storedFile = SPIFFS.open("/storedPosition.json", "w");
  if (storedFile) {
      serializeJson(json, Serial);
      serializeJson(json, storedFile);
      storedFile.close();
  } else {
      Serial.println("failed to open config file for writing");
  }
}

//Run once setup
void setup() {
  pinMode(STEPPER_POWER, OUTPUT);

  // Safe-boot pin states to avoid brownout/boot-strap issues on power restore.
  digitalWrite(STEPPER_POWER, LOW); // GPIO15 (D8) must be LOW at boot
  pinMode(STEPPER_SLEEP_PIN, OUTPUT);
  #if DRIVER_INVERTED_SLEEP == 1
  shadeStepper.sleepOFF(); // keep driver disabled during boot
  #endif
  #if DRIVER_INVERTED_SLEEP == 0
  shadeStepper.sleepON(); // keep driver disabled during boot
  #endif

  pinMode(D1, INPUT_PULLUP);
  Serial.begin(115200);

  // On cold power-on the WiFi radio often fails to connect, but a
  // physical RST press always works.  Instead of resetting the whole
  // chip, power-cycle just the radio: kill it, wait, wake it, clear
  // any stale SDK connection state, then let WiFiManager connect fresh.
  WiFi.mode(WIFI_OFF);
  WiFi.forceSleepBegin();
  delay(2000);
  WiFi.forceSleepWake();
  delay(1000);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  delay(500);

  configPortal();

  // Verify we actually got an IP - if not, hard-restart and try again.
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not connected after configPortal - restarting");
    delay(1000);
    ESP.reset();
  }
  //
  // char rots[6];
  // String(16).toCharArray(rots, sizeof(rots));
  // saveConfig(alexa_id, rots);
  //
  shadeStepper.setMicrostepping(STEPPER_MICROSTEPPING);            // 0 -> Full Step                                
  shadeStepper.setSpeedRPM(STEPPER_SPEED);     // set speed in RPM, rotations per minute
  #if DRIVER_INVERTED_SLEEP == 1
  shadeStepper.sleepOFF();
  #endif
  #if DRIVER_INVERTED_SLEEP == 0
  shadeStepper.sleepON();
  #endif
  WiFi.mode(WIFI_STA);
  ArduinoOTA.setHostname(alexa_id);
  ArduinoOTA.onStart([]() {
    otaInProgress = true;
    fauxmo.enable(false);
    Serial.println("OTA start - stepper & fauxmo paused");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("OTA done");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("OTA error [%u] - restarting\n", error);
    delay(500);
    ESP.restart();
  });
  ArduinoOTA.begin(); 
  if (!MDNS.begin(MASTER_MDNS_NAME)) {
    Serial.println("mDNS failed");
  } else {
    MDNS.addService("http", "tcp", 80);
  }
  delay(10);
  if (strcmp(alexa_id, "Echo Control ID") != 0)
  {
    fauxmo.createServer(true); // not needed, this is the default value
    fauxmo.setPort(80); // This is required for gen3 devices
    fauxmo.enable(true);
    fauxmo.addDevice(MASTER_DEVICE_NAME);
    fauxmo.addDevice(SLAVE_DEVICE_NAME);
    fauxmo.onSetState([](unsigned char device_id, const char * device_name, bool state, unsigned char value) 
    {
      Serial.println("onSetState called:");
      Serial.println("device_id = ");
      Serial.println(device_id);
      Serial.println("device_name = ");
      Serial.println(device_name);
      Serial.println("device_name = ");
      Serial.println(device_name);
      Serial.println("state = ");
      Serial.println(state);
      Serial.println("value = ");
      Serial.println(value);
      
      if (strcmp(device_name, MASTER_DEVICE_NAME)==0) 
      {
            if(state)
            {
              int rots = strtoul(rotations, NULL, 10);

              Serial.println("rots = ");
              Serial.println(rots);

              newPosition = map(value, 0, 255, 0, rots);
            }
            else
            {
              newPosition = 0;
            }
      } 
      else if (strcmp(device_name, SLAVE_DEVICE_NAME)==0)
      {
        pendingSlaveState = state;
        pendingSlaveValue = value;
        pendingSlaveSend = true;
      }
    });
  }
  timer.setInterval(((1 << STEPPER_MICROSTEPPING)*5800)/STEPPER_SPEED, processStepper);   
  timer.setInterval(250, processPendingSlaveTarget);
  timer.setInterval(5000, pollSlaveState);
  Serial.print("Device Name is ");
  Serial.println(alexa_id); 

  // DynamicJsonDocument doc3(1024);
  // JsonObject json = doc3.to<JsonObject>();
  // json["alexa_id"] = alexa_id;
  // // rotations[0] = '2';
  // // rotations[1] = '4';
  // // rotations[2] = '\0';
  // json["rotations"] = rotations;
  // // Serial.print("assigned rotations in setup to ");
  // // Serial.println(rotations);

  // File configFile = SPIFFS.open("/config.json", "w");
  // if (configFile) {
  //     serializeJson(json, Serial);
  //     serializeJson(json, configFile);
  //     configFile.close();
  // } else {
  //     Serial.println("failed to open config file for writing");
  // }
} 

void loop() 
{
  ArduinoOTA.handle();
  if (otaInProgress) return;
  fauxmo.handle();
  timer.run();
  MDNS.update();
}

