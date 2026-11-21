#include <SPI.h>
#include <Ethernet.h>
#include <PubSubClient.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Adafruit_NeoPixel.h>

// =====================================================
// UPS COOLING CONTROLLER
// ESP32-C3 Super Mini + W5500 + DS18B20 + Relay + WS2812B
// =====================================================

// ---------------- PIN CONFIGURATION -------------------
const int PIN_DS18B20 = 1;
const int PIN_RELAY   = 2;
const int PIN_WS2812B = 0;

const int PIN_ETH_SCK  = 4;
const int PIN_ETH_MISO = 5;
const int PIN_ETH_MOSI = 6;
const int PIN_ETH_CS   = 7;

// Relay is active LOW
const int RELAY_ON  = LOW;
const int RELAY_OFF = HIGH;

// ---------------- TEMPERATURE -------------------------
const float FAN_ON_TEMP  = 30.0;
const float FAN_OFF_TEMP = 28.0;

// WS2812B settings
const int LED_COUNT = 1;
const uint8_t LED_BRIGHTNESS = 100;

// ---------------- NETWORK -----------------------------
byte mac[] = {0x02, 0xC3, 0x55, 0x00, 0x00, 0x82};

IPAddress MQTT_IP(10, 1, 1, 176);
const uint16_t MQTT_PORT = 1883;

const char* MQTT_USER = "-----------";
const char* MQTT_PASSWORD = "------------";
const char* MQTT_CLIENT_ID = "ups-cooling-controller";

// ---------------- MQTT TOPICS -------------------------
const char* TOPIC_TEMP =
    "ups_controller/temperature";

const char* TOPIC_FAN_STATE =
    "ups_controller/fan/state";

const char* TOPIC_FAN_SET =
    "ups_controller/fan/set";

const char* TOPIC_MODE =
    "ups_controller/mode/state";

const char* TOPIC_AVAIL =
    "ups_controller/status";

const char* TOPIC_HA_CONTROL =
    "ups_controller/ha_control/state";

const char* TOPIC_HA_HEART =
    "ups_controller/ha_heartbeat";

// ---------------- DISCOVERY TOPICS --------------------
const char* DISC_TEMP =
    "homeassistant/sensor/ups_cooling/temperature/config";

const char* DISC_FAN =
    "homeassistant/switch/ups_cooling/fan/config";

const char* DISC_MODE =
    "homeassistant/sensor/ups_cooling/mode/config";

const char* DISC_HA =
    "homeassistant/binary_sensor/ups_cooling/ha_control/config";

// ---------------- SENSOR / LED ------------------------
OneWire oneWire(PIN_DS18B20);
DallasTemperature sensors(&oneWire);

Adafruit_NeoPixel statusLed(
    LED_COUNT,
    PIN_WS2812B,
    NEO_GRB + NEO_KHZ800
);

// ---------------- ETHERNET / MQTT ---------------------
EthernetClient mqttNet;
PubSubClient mqtt(mqttNet);

// ---------------- CONTROLLER STATE --------------------
bool ethernetReady = false;
bool fanOn = true;
bool sensorValid = false;

float temperatureC = NAN;

bool haHeartbeatHealthy = false;
bool haControlActive = false;
bool haFanCommandReceived = false;
bool heartbeatSeen = false;

bool pendingFanCommand = false;
bool pendingFanState = true;
bool hasKnownFanState = false;
bool lastKnownFanState = true;

unsigned long lastHeartbeatMs = 0;
unsigned long lastTemperatureRead = 0;
unsigned long lastMqttAttempt = 0;
unsigned long lastEthernetAttempt = 0;

const unsigned long HEARTBEAT_TIMEOUT_MS = 30000;
const unsigned long TEMP_INTERVAL_MS = 2000;
const unsigned long MQTT_RETRY_MS = 3000;
const unsigned long ETHERNET_RETRY_MS = 10000;

// =====================================================
// MQTT PUBLISH HELPERS
// =====================================================

void publishText(const char* topic, const char* value) {
  if (mqtt.connected()) {
    mqtt.publish(topic, value, true);
  }
}

void publishFanState() {
  publishText(TOPIC_FAN_STATE, fanOn ? "ON" : "OFF");
}

void publishMode() {
  if (!mqtt.connected()) return;

  const char* mode;

  if (!haHeartbeatHealthy || !haControlActive) {
    mode = "Automatic";
  } else if (!haFanCommandReceived) {
    mode = "HA - waiting for command";
  } else {
    mode = "Home Assistant";
  }

  publishText(TOPIC_MODE, mode);

  publishText(
    TOPIC_HA_CONTROL,
    (haHeartbeatHealthy && mqtt.connected())
      ? "connected"
      : "disconnected"
  );
}

// =====================================================
// RELAY CONTROL
// =====================================================

void setFan(bool on) {
  // Sensor failure must never allow the fans to turn OFF.
  if (!on && !sensorValid) {
    on = true;
  }

  digitalWrite(PIN_RELAY, on ? RELAY_ON : RELAY_OFF);

  if (fanOn != on) {
    fanOn = on;

    Serial.print("Fans: ");
    Serial.println(fanOn ? "ON" : "OFF");

    publishFanState();
  }
}

// =====================================================
// WS2812B TEMPERATURE INDICATOR
//
// <= 30 C: Green
// 30-35 C: Smooth green-to-red gradient
// >= 35 C: Red
// Sensor failure: Red
// =====================================================

void updateTemperatureLed() {
  uint8_t red;
  uint8_t green;

  if (!sensorValid || isnan(temperatureC)) {
    red = 255;
    green = 0;
  } else if (temperatureC <= FAN_OFF_TEMP) {
    red = 0;
    green = 255;
  } else if (temperatureC >= FAN_ON_TEMP) {
    red = 255;
    green = 0;
  } else {
    float fraction =
        (temperatureC - FAN_OFF_TEMP) /
        (FAN_ON_TEMP - FAN_OFF_TEMP);

    red = (uint8_t)(255.0f * fraction);
    green = (uint8_t)(255.0f * (1.0f - fraction));
  }

  statusLed.setPixelColor(
    0,
    statusLed.Color(red, green, 0)
  );

  statusLed.show();
}

// =====================================================
// TEMPERATURE READING
// =====================================================

void readTemperature() {
  sensors.requestTemperatures();

  float t = sensors.getTempCByIndex(0);

  if (sensors.getDeviceCount() == 0 ||
      t == DEVICE_DISCONNECTED_C ||
      t < -55.0 || t > 125.0) {

    sensorValid = false;
    temperatureC = NAN;

    Serial.println("ERROR: DS18B20 sensor failure!");

    updateTemperatureLed();
    setFan(true);

    if (mqtt.connected()) {
      mqtt.publish(TOPIC_TEMP, "unavailable", true);
    }

    return;
  }

  sensorValid = true;
  temperatureC = t;

  updateTemperatureLed();

  Serial.print("Temperature: ");
  Serial.print(temperatureC, 2);
  Serial.println(" C");

  if (mqtt.connected()) {
    char tempString[16];

    snprintf(
      tempString,
      sizeof(tempString),
      "%.2f",
      temperatureC
    );

    mqtt.publish(TOPIC_TEMP, tempString, true);
  }
}

// =====================================================
// LOCAL AUTONOMOUS TEMPERATURE CONTROL
// =====================================================

void runAutomaticControl() {
  if (!sensorValid) {
    setFan(true);
    return;
  }

  if (temperatureC >= FAN_ON_TEMP) {
    setFan(true);
  } else if (temperatureC <= FAN_OFF_TEMP) {
    setFan(false);
  }

  // Between 30 and 35 C, retain the previous fan state.
}

// =====================================================
// SWITCH TO LOCAL AUTOMATIC CONTROL
// =====================================================

void switchToAutomatic(const char* reason) {
  bool wasInHAControl =
      haControlActive || haHeartbeatHealthy;

  haHeartbeatHealthy = false;
  haControlActive = false;
  haFanCommandReceived = false;
  heartbeatSeen = false;
  lastHeartbeatMs = 0;

  pendingFanCommand = hasKnownFanState;
  pendingFanState = lastKnownFanState;

  if (wasInHAControl) {
    Serial.print("Switching to local automatic control: ");
    Serial.println(reason);
  }

  runAutomaticControl();
  publishMode();
}

// =====================================================
// MQTT HEARTBEAT HANDLING
// =====================================================

void handleHeartbeat(const char* message) {
  if (strcmp(message, "online") != 0) {
    return;
  }

  lastHeartbeatMs = millis();
  heartbeatSeen = true;
  haHeartbeatHealthy = true;

  Serial.println("Home Assistant heartbeat received.");

  if (!haControlActive && mqtt.connected()) {
    haControlActive = true;

    Serial.println(
      "Home Assistant control activated immediately."
    );

    if (pendingFanCommand) {
      haFanCommandReceived = true;

      lastKnownFanState = pendingFanState;
      hasKnownFanState = true;

      setFan(pendingFanState);
      pendingFanCommand = false;

      Serial.println(
        "Applied Home Assistant fan button state."
      );

    } else if (hasKnownFanState) {
      haFanCommandReceived = true;

      setFan(lastKnownFanState);

      Serial.println(
        "Restored the last known Home Assistant fan state."
      );

    } else {
      Serial.println(
        "Waiting for Home Assistant fan command/state."
      );
    }
  }

  publishMode();
}

// =====================================================
// MQTT CALLBACK
// =====================================================

void mqttCallback(
  char* topic,
  byte* payload,
  unsigned int length
) {
  // Home Assistant heartbeat
  if (strcmp(topic, TOPIC_HA_HEART) == 0) {
    char message[16];

    unsigned int n = length;

    if (n >= sizeof(message)) {
      n = sizeof(message) - 1;
    }

    memcpy(message, payload, n);
    message[n] = '\0';

    handleHeartbeat(message);
    return;
  }

  // Fan commands from Home Assistant
  if (strcmp(topic, TOPIC_FAN_SET) != 0) {
    return;
  }

  char message[16];

  unsigned int n = length;

  if (n >= sizeof(message)) {
    n = sizeof(message) - 1;
  }

  memcpy(message, payload, n);
  message[n] = '\0';

  bool requestedState;

  if (strcmp(message, "ON") == 0) {
    requestedState = true;
  } else if (strcmp(message, "OFF") == 0) {
    requestedState = false;
  } else {
    Serial.print("Ignoring unknown fan command: ");
    Serial.println(message);
    return;
  }

  Serial.print("MQTT fan command: ");
  Serial.println(message);

  hasKnownFanState = true;
  lastKnownFanState = requestedState;

  pendingFanCommand = true;
  pendingFanState = requestedState;

  if (mqtt.connected() &&
      haHeartbeatHealthy &&
      haControlActive &&
      heartbeatSeen &&
      millis() - lastHeartbeatMs < HEARTBEAT_TIMEOUT_MS) {

    haFanCommandReceived = true;

    setFan(requestedState);

    pendingFanCommand = false;

    publishMode();

  } else {
    Serial.println(
      "Saved fan command; waiting for HA heartbeat."
    );
  }
}

// =====================================================
// HOME ASSISTANT MQTT DISCOVERY
// =====================================================

void publishDiscovery() {
  const char* tempConfig = R"json({
    "name":"UPS Temperature",
    "unique_id":"ups_cooling_temperature",
    "state_topic":"ups_controller/temperature",
    "unit_of_measurement":"°C",
    "device_class":"temperature",
    "state_class":"measurement",
    "availability_topic":"ups_controller/status",
    "payload_available":"online",
    "payload_not_available":"offline",
    "device":{
      "identifiers":["ups_cooling_controller"],
      "name":"UPS Cooling Controller",
      "manufacturer":"DIY",
      "model":"ESP32-C3 + W5500"
    }
  })json";

  const char* fanConfig = R"json({
    "name":"UPS Cooling Fans",
    "unique_id":"ups_cooling_fan",
    "command_topic":"ups_controller/fan/set",
    "state_topic":"ups_controller/fan/state",
    "payload_on":"ON",
    "payload_off":"OFF",
    "state_on":"ON",
    "state_off":"OFF",
    "retain":true,
    "optimistic":false,
    "availability_topic":"ups_controller/status",
    "payload_available":"online",
    "payload_not_available":"offline",
    "device":{
      "identifiers":["ups_cooling_controller"],
      "name":"UPS Cooling Controller",
      "manufacturer":"DIY",
      "model":"ESP32-C3 + W5500"
    }
  })json";

  const char* modeConfig = R"json({
    "name":"UPS Cooling Mode",
    "unique_id":"ups_cooling_mode",
    "state_topic":"ups_controller/mode/state",
    "availability_topic":"ups_controller/status",
    "payload_available":"online",
    "payload_not_available":"offline",
    "entity_category":"diagnostic",
    "device":{
      "identifiers":["ups_cooling_controller"],
      "name":"UPS Cooling Controller",
      "manufacturer":"DIY",
      "model":"ESP32-C3 + W5500"
    }
  })json";

  const char* haConfig = R"json({
    "name":"Home Assistant Control",
    "unique_id":"ups_cooling_ha_control",
    "state_topic":"ups_controller/ha_control/state",
    "payload_on":"connected",
    "payload_off":"disconnected",
    "device_class":"connectivity",
    "entity_category":"diagnostic",
    "availability_topic":"ups_controller/status",
    "payload_available":"online",
    "payload_not_available":"offline",
    "device":{
      "identifiers":["ups_cooling_controller"],
      "name":"UPS Cooling Controller",
      "manufacturer":"DIY",
      "model":"ESP32-C3 + W5500"
    }
  })json";

  mqtt.publish(DISC_TEMP, tempConfig, true);
  mqtt.publish(DISC_FAN, fanConfig, true);
  mqtt.publish(DISC_MODE, modeConfig, true);
  mqtt.publish(DISC_HA, haConfig, true);

  Serial.println("Home Assistant discovery published.");
}

// =====================================================
// MQTT CONNECTION
// =====================================================

bool connectMqtt() {
  Serial.println("Connecting to MQTT...");

  if (mqtt.connect(
        MQTT_CLIENT_ID,
        MQTT_USER,
        MQTT_PASSWORD,
        TOPIC_AVAIL,
        0,
        true,
        "offline"
      )) {

    Serial.println("MQTT CONNECTED!");

    mqtt.publish(TOPIC_AVAIL, "online", true);

    mqtt.subscribe(TOPIC_HA_HEART);
    mqtt.subscribe(TOPIC_FAN_SET);

    haHeartbeatHealthy = false;
    haControlActive = false;
    haFanCommandReceived = false;
    heartbeatSeen = false;
    lastHeartbeatMs = 0;

    pendingFanCommand = false;
    hasKnownFanState = false;

    publishFanState();
    publishDiscovery();
    publishMode();

    return true;
  }

  Serial.print("MQTT connection failed, state=");
  Serial.println(mqtt.state());

  return false;
}

// =====================================================
// ETHERNET DHCP WITH BOUNDED WAIT
// =====================================================

bool attemptEthernetDHCP() {
  Serial.println(
    "Trying DHCP (maximum wait about 5 seconds)..."
  );

  int result = Ethernet.begin(mac, 5000, 1000);

  if (result != 0) {
    Serial.print("ESP32 IP: ");
    Serial.println(Ethernet.localIP());

    Serial.print("Gateway: ");
    Serial.println(Ethernet.gatewayIP());

    Serial.println("Ethernet is ready.");
    return true;
  }

  Serial.println(
    "DHCP failed or Ethernet cable is disconnected."
  );

  Serial.println(
    "Continuing with local automatic fan control."
  );

  return false;
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("UPS Cooling Controller starting...");

  // Start with fans ON for safety.
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, RELAY_ON);
  fanOn = true;

  // Initialize the WS2812B.
  statusLed.begin();
  statusLed.setBrightness(LED_BRIGHTNESS);
  statusLed.setPixelColor(
    0,
    statusLed.Color(255, 0, 0)
  );
  statusLed.show();

  // Initialize temperature sensor.
  sensors.begin();
  sensors.setResolution(10);

  Serial.print("DS18B20 sensors detected: ");
  Serial.println(sensors.getDeviceCount());

  // Initialize W5500.
  SPI.begin(
    PIN_ETH_SCK,
    PIN_ETH_MISO,
    PIN_ETH_MOSI,
    PIN_ETH_CS
  );

  Ethernet.init(PIN_ETH_CS);

  Serial.println("Requesting Ethernet IP via DHCP...");

  ethernetReady = attemptEthernetDHCP();
  lastEthernetAttempt = millis();

  mqtt.setServer(MQTT_IP, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(1024);
  mqtt.setKeepAlive(15);
  mqtt.setSocketTimeout(2);

  readTemperature();

  if (ethernetReady) {
    connectMqtt();
  }

  lastTemperatureRead = millis();
  lastMqttAttempt = millis();

  Serial.println("Startup complete.");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  if (ethernetReady) {
    Ethernet.maintain();
  }

  // Retry Ethernet if DHCP was unavailable at startup.
  if (!ethernetReady &&
      millis() - lastEthernetAttempt >= ETHERNET_RETRY_MS) {

    lastEthernetAttempt = millis();

    ethernetReady = attemptEthernetDHCP();

    if (ethernetReady) {
      lastMqttAttempt = millis() - MQTT_RETRY_MS;
    }
  }

  // Reconnect MQTT periodically.
  if (ethernetReady &&
      !mqtt.connected() &&
      millis() - lastMqttAttempt >= MQTT_RETRY_MS) {

    lastMqttAttempt = millis();

    if (connectMqtt()) {
      Serial.println(
        "MQTT reconnected. Waiting for HA heartbeat and retained fan state."
      );
    }
  }

  if (mqtt.connected()) {
    mqtt.loop();
  } else {
    if (haControlActive || haHeartbeatHealthy) {
      switchToAutomatic("MQTT disconnected");
    } else {
      runAutomaticControl();
    }
  }

  // Read temperature every two seconds.
  if (millis() - lastTemperatureRead >= TEMP_INTERVAL_MS) {
    lastTemperatureRead = millis();

    readTemperature();

    if (!haControlActive) {
      runAutomaticControl();
    }
  }

  // If Home Assistant heartbeats stop, use local control.
  if (heartbeatSeen &&
      millis() - lastHeartbeatMs >= HEARTBEAT_TIMEOUT_MS) {

    switchToAutomatic("MQTT heartbeat timed out");
  }

  if (!haControlActive) {
    runAutomaticControl();
  }

  // Sensor failure always forces fans ON.
  if (!sensorValid) {
    setFan(true);
  }

  delay(5);
}
