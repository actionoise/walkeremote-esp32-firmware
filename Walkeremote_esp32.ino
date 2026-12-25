/*
  WalkeremoteBoard ESP32
  Wi-Fi/MQTT, configurazione web, aggiornamenti OTA e telemetria batteria.

  Collegamenti:
  - ESC destro: G26.
  - ESC sinistro: G27.
  - ULN2003 stepper: IN1=G25, IN2=G33, IN3=G32, IN4=G14.
  - Relè principale: G15.
      3305 + keycommand: HIGH per 2 secondi, poi LOW.
      339  + keycommand: HIGH per 1 secondo, poi LOW.
      9903 + keycommand: LOW immediato.
  - Secondo relè: G18.
      3395 + keycommand: HIGH, rimane acceso.
      9983 + keycommand: LOW.
  - LED integrato: G2, acceso con broker MQTT connesso,
    spento quando viene rilevata la disconnessione.
  - Misura batteria: G34, esclusivamente tramite partitore.
  - Pulsante reset Wi-Fi: G23 verso GND, premuto per 5 secondi.

  Controllo:
  - STOP prioritario: 398554 + keycommand.
  - ESC e stepper si fermano dopo 500 ms senza i rispettivi comandi.
  - Monitor seriale: 115200 baud, stato broker e messaggi MQTT ricevuti.

  Comunicazione tramite Wi-Fi/MQTT, non BLE.
  MCP23017, ADS1115, DHT11 e funzioni email rimossi.
  Bus I2C non utilizzato: G21 e G22 liberi.

  Collegare i relè tramite transistor/driver.
  Vedere LEGGIMI_ESP32.md per configurazione, librerie e limiti.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <HTTPUpdate.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>


WiFiClient espClient;
PubSubClient client(espClient);
WebServer server(80);

Servo out13, out12, out14;
const int OUT13_PIN = 13;
const int OUT12_PIN = 27;  // ESC sinistro (nome logico io12 conservato)
const int OUT14_PIN = 26;  // ESC destro (nome logico io14 conservato)
const int BAT = 34;  // ADC1: solo tramite partitore, mai batteria diretta
const int resetButtonPin = 23; // Pulsante fra G23 e GND
const int blueLedPin = 2; // LED ESP32 attivo HIGH; modificare se diverso


const char *CONFIG_FILE = "/config.json";
const char *UPLOAD_FILE = "/uploaded.config";
const size_t JSON_DOC_SIZE = 20000;
const unsigned long RESET_WIFI_HOLD_MS = 5000;
const unsigned long CONFIG_SESSION_TIMEOUT_MS = 300000;
const unsigned long DRIVE_COMMAND_TIMEOUT_MS = 500;

String activeMqttClientId = "";
bool portalMode = false;
bool uploadFailed = false;
bool uploadInProgress = false;
String configImportError;
const size_t MAX_CONFIG_UPLOAD_BYTES = 32768;
bool configSessionActive = false;
unsigned long lastConfigAccessMillis = 0;
File uploadFile;

unsigned long resetButtonPressStart = 0;
bool resetButtonTriggered = false;

int go = 0;
unsigned long previousMillis = 0;
unsigned long lastDriveCommandMillis = 0;

float Tvoltage = 0.0;
float Vvalue = 0.0;
float Rvalue = 0.0;
float batteryPercentage = 0.0;

bool servoMode1Enabled = false;
bool servoMode2Enabled = false;
bool servoMode3Enabled = false;
bool specialJoy3Enabled = false;
int currentEsc3Us = 1500;
int currentSpecialJoySpeedLevel = 1;

bool rebootRequested = false;
unsigned long rebootRequestMillis = 0;

// ---------- Motori ESP32: uscite indipendenti dal loop di rete ----------
const int STEPPER_PINS[4] = {25, 33, 32, 14};
const int RELAY_PIN = 15;
const int RELAY2_PIN = 18;
const uint32_t RELAY_PULSE_MS = 1000;
const uint32_t STEPPER_INTERVAL_US = 3000;
const bool INVERTI_DESTRO = false;
const bool INVERTI_SINISTRO = false;

const uint8_t stepperSequence[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};

portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;
struct MotorState {
  int leftUs = 1500;
  int rightUs = 1500;
  int neutralUs = 1500;
  uint32_t driveAt = 0;
  bool driveActive = false;
  int8_t stepDirection = 0;
  uint32_t stepAt = 0;
  bool relayOn = false;
  bool relayTimed = false;
  uint32_t relayAt = 0;
  uint32_t relayDurationMs = 1000;
};
MotorState motorState;
TaskHandle_t motorTaskHandle = nullptr;
bool maintenanceMode = false;


enum SpecialJoyDirection { SJ_STOP = 0,
                           SJ_FORWARD,
                           SJ_BACKWARD,
                           SJ_RIGHT,
                           SJ_LEFT };
SpecialJoyDirection currentSpecialJoyDirection = SJ_STOP;

struct MotionPair {
  int out12;
  int out14;
};
struct MotionSpeed4 {
  MotionPair s1;
  MotionPair s2;
  MotionPair s3;
  MotionPair s4;
};
struct MotionTable {
  MotionPair stop;
  MotionSpeed4 forward;
  MotionSpeed4 backward;
  MotionSpeed4 right;
  MotionSpeed4 left;
};
struct BatteryCalibrationConfig {
  float batteryEmptyVoltage;
  float batteryFullVoltage;
  int adcRawAtFullBattery;
};

struct Config {
  String deviceName, apName, apPassword;
  String wifiSsid, wifiPassword;
  bool useStaticIp;
  String staticIp, staticGateway, staticSubnet, staticDns1, staticDns2;

  String keyCommands, topic, mqttBroker;
  int mqttPort;
  String mqttClientId;
  bool mqttRandomClientIdOnBoot;
  String mqttUsername, mqttPassword;
  bool mqttCleanSession;
  int mqttKeepAlive, mqttSubscribeQos;
  bool mqttRetainTelemetry, mqttRetainStatus;
  bool mqttWillEnabled;
  String mqttWillTopic, mqttWillOnlineMessage, mqttWillOfflineMessage;
  int mqttWillQos;
  bool mqttWillRetain;

  String webPassword;
  String otaUrl;
  String configOtaUrl;
  bool batteryCalibrationMode;
  float batteryMinVoltage, batteryMaxVoltage, ratioFactor;
  BatteryCalibrationConfig batteryCal;
  unsigned long autoRestartValue;
  String autoRestartUnit;

  String io13Mode, io12Mode, io14Mode;
  int escReverseUs, escStopUs, escForwardUs;
  int servoMinDeg, servoCenterDeg, servoMaxDeg;

  MotionTable joy3;
};

Config config;

// Dichiarazioni esplicite per compilazione C++.
void requestReboot();
void onboardLedOn();
void onboardLedOff();
void updateBrokerLed();
void enterOtaLedMode();
void exitOtaLedMode();
String modeLower(const String &mode);
bool isEscMode(const String &mode);
bool isServoMode(const String &mode);
bool isDisabledMode(const String &mode);
void markConfigActivity();
void updateConfigSessionState();
void sendNoCacheHeaders();
void setDefaultConfig();
void saveMotionPair(JsonDocument &doc, const char *base, const MotionPair &p);
void loadMotionPair(JsonDocument &doc, const char *base, MotionPair &p);
void fillConfigDoc(JsonDocument &doc);
bool applyConfigFromJsonDoc(JsonDocument &doc);
bool initLittleFS();
bool saveConfig();
bool loadConfig();
void ensureConfigFile();
String getConfigJson();
bool importConfigFromFile(const char *path);
bool requireAuth();
String getBatteryCalibrationJson();
void handleBatteryCalibrationRoute(bool auth);
void handleRootRoute(bool auth);
void handleGetConfigRoute(bool auth);
void handleDownloadRoute(bool auth);
void handleUploadDone(bool auth);
void handleConfigJsonUpload(bool auth);
bool portalRestartDue(unsigned long now, unsigned long timeoutMs);
void handleUploadStream(bool auth);
void handleRebootRoute(bool auth);
void handleEraseFlashRoute(bool auth);
void setupPortalRoutes();
void setupNormalRoutes();
void setupWebServer();
bool tryConnectWiFi(unsigned long timeoutMs);
void startInitialConfigPortal();
bool reconnectWiFiOnly(unsigned long timeoutMs);
void connectWiFiOrStartPortal();
void resetWiFiSettingsAndReboot();
void handleResetWiFiButton();
void updateRatioFactorFromCalibration();
int readBatteryRawAdc();
float readBatteryPercentage();
void publishBattery();
void attachConfiguredOutputs();
int mapInputToServoAngle(int v);
int mapInputToEscUs(int v);
void writeEscMicrosecondsByNumber(int n, int us);
void centerConfiguredOutputs();
void handleOutputByNumber(int n, int v);
void stopAllServoModes();
bool extractValue(const String &m, const String &p, const String &s, int &out, int minv, int maxv);
bool extractServoValue(const String &m, const String &p, const String &s, int &out);
bool extractEscUsValue(const String &m, const String &p, const String &s, int &out);
void stopSpecialJoyEsc();
void updateSpecialJoySpeedFromEscUs(int us);
MotionPair getSpecialJoyPair(SpecialJoyDirection d, int l);
void writeSpecialJoyPair(int a, int b);
void applySJ(SpecialJoyDirection d);
void applySpecialJoyForwardEsc();
void applySpecialJoyBackwardEsc();
void applySpecialJoyRightEsc();
void applySpecialJoyLeftEsc();
void applyCurrentSpecialJoyDirection();
bool handleServoMqttMessage(const String &m);
void requestDrive(int leftUs, int rightUs);
void requestSingleEsc(int n, int us);
void requestDriveStop();
void stopStepper();
void requestStepper(int8_t direction);
void setDirectRelay(bool on, bool timed, uint32_t durationMs);
void motorTask(void *unused);
void stopMotors();
void setMotorLeft();
void setMotorRight();
void setMotorBackward();
void setMotorForward();
void markDriveCommand();
void safeStopDrive();
String generateAlphaNumericCode(uint8_t len);
String buildRuntimeMqttClientId();
void refreshRuntimeMqttClientId();
void otaUpdate();
void configOtaUpdate();
void logMqttMessage(const char *topic, const String &message);
void callback(char *topic, byte *payload, unsigned int length);
void connectMQTT();
unsigned long getAutoRestartTimeoutMs();
void setup();
void loop();

String getBatteryCalibrationJson();
void otaUpdate();
void configOtaUpdate();
int readBatteryRawAdc();
float readBatteryPercentage();
void safeStopDrive();
void stopMotors();
void centerConfiguredOutputs();
void connectWiFiOrStartPortal();
void connectMQTT();
void setupWebServer();
void updateRatioFactorFromCalibration();

void requestReboot() {
  if (rebootRequested) return;
  safeStopDrive();
  rebootRequested = true;
  rebootRequestMillis = millis();
}

/* LED MANAGEMENT */
void onboardLedOn() {
  digitalWrite(blueLedPin, HIGH);
}  // LED integrato acceso
void onboardLedOff() {
  digitalWrite(blueLedPin, LOW);
}  // LED integrato spento


void updateBrokerLed() {
  bool connected = WiFi.status() == WL_CONNECTED && client.connected();
  static bool previousConnected = false;
  if (connected != previousConnected) {
    Serial.println(connected ? "MQTT: broker connesso" : "MQTT: broker disconnesso");
    previousConnected = connected;
  }
  if (connected) onboardLedOn();
  else onboardLedOff();
}

void enterOtaLedMode() {
  // Il LED indica solo MQTT, anche durante gli aggiornamenti.
  updateBrokerLed();
}

void exitOtaLedMode() {
  updateBrokerLed();
}

const char PAGE_INDEX[] PROGMEM = R"====(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>WalkerRemoteBoard Setup</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{margin:0;padding:18px;font-family:Arial,sans-serif;background:#f2f4f7;color:#1f2937}
.box{max-width:900px;margin:18px auto;background:#fff;padding:22px;border-radius:14px;box-shadow:0 4px 20px rgba(0,0,0,.12)}
h1{margin:0 0 8px;font-size:26px;color:#111827}.subtitle{margin-bottom:22px;color:#4b5563;font-size:14px}
.section{margin-top:24px;margin-bottom:12px;padding-bottom:6px;border-bottom:1px solid #e5e7eb;font-size:18px;font-weight:bold;color:#111827}
.row{margin-bottom:16px}.grid2{display:grid;grid-template-columns:1fr 1fr;gap:14px}.grid4{display:grid;grid-template-columns:1fr 1fr 1fr 1fr;gap:12px}
.card{border:1px solid #e5e7eb;border-radius:12px;padding:14px;background:#fafafa;margin-bottom:14px}
label{display:block;margin-bottom:6px;font-weight:bold;font-size:14px;color:#111827}
input{width:100%;box-sizing:border-box;padding:12px;font-size:15px;border:1px solid #cfd6dd;border-radius:8px;background:#fff;color:#111827}
.buttons{display:flex;gap:12px;flex-wrap:wrap;margin-top:18px}
button{padding:12px 18px;border:none;border-radius:8px;font-size:15px;font-weight:bold;cursor:pointer}
.importBtn{background:#059669;color:white}.downloadBtn{background:#7c3aed;color:white}.rebootBtn{background:#dc2626;color:white}.eraseBtn{background:#991b1b;color:white}.scanBtn{background:#0f766e;color:white}
#status{margin-top:18px;font-weight:bold;color:#065f46;background:#d1fae5;padding:10px 12px;border-radius:8px;display:inline-block}
.note{color:#6b7280;font-size:12px;margin-top:6px;line-height:1.35}.reading{background:#eef2ff;border:1px solid #c7d2fe;border-radius:10px;padding:12px;margin-top:12px}
.reading p{margin:8px 0}.hidden{display:none}.rawValue{font-size:22px;font-weight:bold;color:#111827}
@media(max-width:700px){.grid2,.grid4{grid-template-columns:1fr}body{padding:10px}.box{padding:16px}}
</style>
</head>
<body>
<div class="box">
<h1>WalkerRemoteBoard Setup</h1>
<div class="subtitle">Minimal setup page: import/export .conf, reboot, OTA from config, optional calibration display.</div>
<div class="section">Import / Export Configuration</div>
<div class="row"><label for="cfgFile">Load config file (.conf, .config or .json)</label><input id="cfgFile" type="file" accept=".conf,.config,.json,application/json"></div>
<div class="buttons"><button class="importBtn" onclick="uploadCfg()">Import Config File</button><button class="downloadBtn" onclick="downloadCfg()">Download Current Config</button><button class="rebootBtn" onclick="rebootEsp()">Reboot ESP</button><button class="eraseBtn" onclick="eraseFlashEsp()">Erase Flash Config</button></div>
<div class="note">Set <b>batteryCalibrationMode</b> to <b>true</b> in the .conf to show battery calibration values.</div>
<div id="batteryCalibrationBox" class="hidden"><div class="section">Battery Calibration Values</div><div class="note">Use these values to calibrate <b>batteryCal_adcRawAtFullBattery</b>, <b>batteryCal_emptyVoltage</b> and <b>batteryCal_fullVoltage</b> in your .conf.</div><div class="card"><div class="grid4"><div><label>ADC RAW</label><div class="reading"><span class="rawValue" id="batteryRaw">-</span></div></div><div><label>ADC Voltage</label><div class="reading"><span class="rawValue" id="batteryAdcVoltage">-</span> V</div></div><div><label>Battery Voltage</label><div class="reading"><span class="rawValue" id="batteryVoltage">-</span> V</div></div><div><label>Battery Percent</label><div class="reading"><span class="rawValue" id="batteryPercent">-</span>%</div></div></div><p class="note">Current ratioFactor: <span id="batteryRatioFactor">-</span></p></div><div class="buttons"><button class="scanBtn" onclick="readBatteryCalibration()">Refresh Battery Values</button></div></div>
<p id="status">Ready</p>
</div>
<script>
const statusEl=document.getElementById('status');let batteryCalibrationMode=false;
async function loadCfg(){try{const r=await fetch('/getConfig?t='+Date.now(),{method:'GET',cache:'no-store'});const c=await r.json();batteryCalibrationMode=!!c.batteryCalibrationMode;document.getElementById('batteryCalibrationBox').classList.toggle('hidden',!batteryCalibrationMode);statusEl.innerText='Configuration loaded';if(batteryCalibrationMode) readBatteryCalibration();}catch(e){statusEl.innerText='Load config error';}}
async function uploadCfg(){
 const input=document.getElementById('cfgFile');
 if(!input.files.length){statusEl.innerText='Select a .conf file first';return;}
 let raw;
 try{
  raw=(await input.files[0].text()).replace(/^\uFEFF/,'');
  const parsed=JSON.parse(raw);
  if(!parsed || typeof parsed!=='object' || Array.isArray(parsed)) throw new Error('Expected a JSON object');
 }catch(e){statusEl.innerText='Invalid config file: '+e.message;return;}
 if(new TextEncoder().encode(raw).length>32768){statusEl.innerText='Config exceeds 32 KiB';return;}
 statusEl.innerText='Uploading configuration...';
 const control=new AbortController();
 const timer=setTimeout(()=>control.abort(),20000);
 try{
  const response=await fetch('/uploadConfigJson?t='+Date.now(),{
   method:'POST',headers:{'Content-Type':'text/plain;charset=UTF-8'},
   body:raw,cache:'no-store',signal:control.signal
  });
  const message=await response.text();
  statusEl.innerText=response.ok?message:'HTTP '+response.status+': '+message;
 }catch(e){
  statusEl.innerText='Connection interrupted: '+e.message+'. Stay connected to ESP Wi-Fi, reload the page and retry. Check Serial Monitor.';
 }finally{clearTimeout(timer);}
}
function downloadCfg(){window.location.href='/downloadConfig?t='+Date.now();}
async function rebootEsp(){try{const r=await fetch('/reboot?t='+Date.now(),{method:'POST',cache:'no-store'});statusEl.innerText=await r.text();}catch(e){statusEl.innerText='Reboot error';}}
async function eraseFlashEsp(){if(!confirm('ATTENZIONE: cancella config.json e formatta LittleFS. Il firmware resta installato. Continuare?')) return; if(!confirm('Conferma finale: dopo il riavvio la board tornera in modalita setup/AP se non trova una config valida.')) return; try{const r=await fetch('/eraseFlash?t='+Date.now(),{method:'POST',cache:'no-store'});statusEl.innerText=await r.text();}catch(e){statusEl.innerText='Erase flash error';}}
async function readBatteryCalibration(){statusEl.innerText='Reading battery calibration values...';try{const d=await (await fetch('/readBatteryCalibration?t='+Date.now(),{method:'GET',cache:'no-store'})).json();document.getElementById('batteryRaw').innerText=d.raw;document.getElementById('batteryAdcVoltage').innerText=Number(d.adcVoltage).toFixed(3);document.getElementById('batteryVoltage').innerText=Number(d.batteryVoltage).toFixed(2);document.getElementById('batteryPercent').innerText=Number(d.percent).toFixed(1);document.getElementById('batteryRatioFactor').innerText=Number(d.ratioFactor).toFixed(3);statusEl.innerText='Battery values updated';}catch(e){statusEl.innerText='Battery read error';}}
loadCfg();setInterval(function(){if(batteryCalibrationMode) readBatteryCalibration();},5000);
</script>
</body>
</html>
)====";

String modeLower(const String &mode) {
  String m = mode;
  m.trim();
  m.toLowerCase();
  return m;
}
bool isEscMode(const String &mode) {
  return modeLower(mode) == "esc";
}
bool isServoMode(const String &mode) {
  return modeLower(mode) == "servo";
}
bool isDisabledMode(const String &mode) {
  return modeLower(mode) == "disabled";
}
void markConfigActivity() {
  configSessionActive = true;
  lastConfigAccessMillis = millis();
}
void updateConfigSessionState() {
  if (configSessionActive && millis() - lastConfigAccessMillis > CONFIG_SESSION_TIMEOUT_MS) configSessionActive = false;
}
void sendNoCacheHeaders() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
}

void setDefaultConfig() {
  config.deviceName = "WalkeremoteBoard-ESP32";
  config.apName = config.deviceName;
  config.apPassword = "";
  config.wifiSsid = "";
  config.wifiPassword = "";
  config.useStaticIp = false;
  config.staticIp = "192.168.1.80";
  config.staticGateway = "192.168.1.1";
  config.staticSubnet = "255.255.255.0";
  config.staticDns1 = "8.8.8.8";
  config.staticDns2 = "1.1.1.1";
  config.keyCommands = "6a0de54bc5367f439948f702";
  config.topic = "walkeremote/board1";
  config.mqttBroker = "broker.emqx.io";
  config.mqttPort = 1883;
  config.mqttClientId = "WalkeremoteBoard";
  config.mqttRandomClientIdOnBoot = true;
  config.mqttUsername = "";
  config.mqttPassword = "";
  config.mqttCleanSession = true;
  config.mqttKeepAlive = 60;
  config.mqttSubscribeQos = 0;
  config.mqttRetainTelemetry = true;
  config.mqttRetainStatus = true;
  config.mqttWillEnabled = true;
  config.mqttWillTopic = "";
  config.mqttWillOnlineMessage = "online";
  config.mqttWillOfflineMessage = "offline";
  config.mqttWillQos = 0;
  config.mqttWillRetain = true;
  config.webPassword = "password";
  config.otaUrl = "";
  config.configOtaUrl = "";
  config.batteryCalibrationMode = false;
  config.batteryMinVoltage = 4.42;
  config.batteryMaxVoltage = 7.88;
  config.ratioFactor = 5.714;
  config.batteryCal.batteryEmptyVoltage = 4.42;
  config.batteryCal.batteryFullVoltage = 7.88;
  config.batteryCal.adcRawAtFullBattery = 0; // Ricalibrare per ADC ESP32
  config.autoRestartValue = 3;
  config.autoRestartUnit = "minutes";
  config.io13Mode = "disabled";
  config.io12Mode = "esc";
  config.io14Mode = "esc";
  config.escReverseUs = 1400;
  config.escStopUs = 1500;
  config.escForwardUs = 1600;
  config.servoMinDeg = 0;
  config.servoCenterDeg = 90;
  config.servoMaxDeg = 180;
  config.joy3.stop = { 1500, 1500 };
  config.joy3.forward.s1 = { 1600, 1600 };
  config.joy3.forward.s2 = { 1700, 1700 };
  config.joy3.forward.s3 = { 1800, 1800 };
  config.joy3.forward.s4 = { 1900, 1900 };
  config.joy3.backward.s1 = { 1400, 1400 };
  config.joy3.backward.s2 = { 1300, 1300 };
  config.joy3.backward.s3 = { 1200, 1200 };
  config.joy3.backward.s4 = { 1100, 1100 };
  config.joy3.right.s1 = { 1600, 1400 };
  config.joy3.right.s2 = { 1700, 1300 };
  config.joy3.right.s3 = { 1800, 1200 };
  config.joy3.right.s4 = { 1900, 1100 };
  config.joy3.left.s1 = { 1400, 1600 };
  config.joy3.left.s2 = { 1300, 1700 };
  config.joy3.left.s3 = { 1200, 1800 };
  config.joy3.left.s4 = { 1100, 1900 };
}

void saveMotionPair(JsonDocument &doc, const char *base, const MotionPair &p) {
  doc[String(base) + "_out12"] = p.out12;
  doc[String(base) + "_out14"] = p.out14;
}
void loadMotionPair(JsonDocument &doc, const char *base, MotionPair &p) {
  p.out12 = doc[String(base) + "_out12"] | p.out12;
  p.out14 = doc[String(base) + "_out14"] | p.out14;
}

void fillConfigDoc(JsonDocument &doc) {
  doc["platform"] = "esp32";
  doc["deviceName"] = config.deviceName;
  doc["apName"] = config.apName;
  doc["apPassword"] = config.apPassword;
  doc["wifiSsid"] = config.wifiSsid;
  doc["wifiPassword"] = config.wifiPassword;
  doc["useStaticIp"] = config.useStaticIp;
  doc["staticIp"] = config.staticIp;
  doc["staticGateway"] = config.staticGateway;
  doc["staticSubnet"] = config.staticSubnet;
  doc["staticDns1"] = config.staticDns1;
  doc["staticDns2"] = config.staticDns2;
  doc["keyCommands"] = config.keyCommands;
  doc["topic"] = config.topic;
  doc["mqttBroker"] = config.mqttBroker;
  doc["mqttPort"] = config.mqttPort;
  doc["mqttClientId"] = config.mqttClientId;
  doc["activeMqttClientId"] = activeMqttClientId;
  doc["mqttRandomClientIdOnBoot"] = config.mqttRandomClientIdOnBoot;
  doc["mqttUsername"] = config.mqttUsername;
  doc["mqttPassword"] = config.mqttPassword;
  doc["mqttCleanSession"] = config.mqttCleanSession;
  doc["mqttKeepAlive"] = config.mqttKeepAlive;
  doc["mqttSubscribeQos"] = config.mqttSubscribeQos;
  doc["mqttRetainTelemetry"] = config.mqttRetainTelemetry;
  doc["mqttRetainStatus"] = config.mqttRetainStatus;
  doc["mqttWillEnabled"] = config.mqttWillEnabled;
  doc["mqttWillTopic"] = config.mqttWillTopic;
  doc["mqttWillOnlineMessage"] = config.mqttWillOnlineMessage;
  doc["mqttWillOfflineMessage"] = config.mqttWillOfflineMessage;
  doc["mqttWillQos"] = config.mqttWillQos;
  doc["mqttWillRetain"] = config.mqttWillRetain;
  doc["webPassword"] = config.webPassword;
  doc["otaUrl"] = config.otaUrl;
  doc["configOtaUrl"] = config.configOtaUrl;
  doc["batteryCalibrationMode"] = config.batteryCalibrationMode;
  doc["batteryMinVoltage"] = config.batteryMinVoltage;
  doc["batteryMaxVoltage"] = config.batteryMaxVoltage;
  doc["ratioFactor"] = config.ratioFactor;
  doc["batteryCal_emptyVoltage"] = config.batteryCal.batteryEmptyVoltage;
  doc["batteryCal_fullVoltage"] = config.batteryCal.batteryFullVoltage;
  doc["batteryCal_adcRawAtFullBattery"] = config.batteryCal.adcRawAtFullBattery;
  doc["autoRestartValue"] = config.autoRestartValue;
  doc["autoRestartUnit"] = config.autoRestartUnit;
  doc["io13Mode"] = config.io13Mode;
  doc["io12Mode"] = config.io12Mode;
  doc["io14Mode"] = config.io14Mode;
  doc["escReverseUs"] = config.escReverseUs;
  doc["escStopUs"] = config.escStopUs;
  doc["escForwardUs"] = config.escForwardUs;
  doc["servoMinDeg"] = config.servoMinDeg;
  doc["servoCenterDeg"] = config.servoCenterDeg;
  doc["servoMaxDeg"] = config.servoMaxDeg;
  saveMotionPair(doc, "joy3_stop", config.joy3.stop);
  saveMotionPair(doc, "joy3_forward1", config.joy3.forward.s1);
  saveMotionPair(doc, "joy3_forward2", config.joy3.forward.s2);
  saveMotionPair(doc, "joy3_forward3", config.joy3.forward.s3);
  saveMotionPair(doc, "joy3_forward4", config.joy3.forward.s4);
  saveMotionPair(doc, "joy3_backward1", config.joy3.backward.s1);
  saveMotionPair(doc, "joy3_backward2", config.joy3.backward.s2);
  saveMotionPair(doc, "joy3_backward3", config.joy3.backward.s3);
  saveMotionPair(doc, "joy3_backward4", config.joy3.backward.s4);
  saveMotionPair(doc, "joy3_right1", config.joy3.right.s1);
  saveMotionPair(doc, "joy3_right2", config.joy3.right.s2);
  saveMotionPair(doc, "joy3_right3", config.joy3.right.s3);
  saveMotionPair(doc, "joy3_right4", config.joy3.right.s4);
  saveMotionPair(doc, "joy3_left1", config.joy3.left.s1);
  saveMotionPair(doc, "joy3_left2", config.joy3.left.s2);
  saveMotionPair(doc, "joy3_left3", config.joy3.left.s3);
  saveMotionPair(doc, "joy3_left4", config.joy3.left.s4);
}

bool applyConfigFromJsonDoc(JsonDocument &doc) {
  config.deviceName = doc["deviceName"] | config.deviceName;
  config.apName = doc["apName"] | config.apName;
  config.apPassword = doc["apPassword"] | config.apPassword;
  if (config.apName.length() == 0 && config.deviceName.length() > 0) config.apName = config.deviceName;
  config.wifiSsid = doc["wifiSsid"] | config.wifiSsid;
  config.wifiPassword = doc["wifiPassword"] | config.wifiPassword;
  config.useStaticIp = doc["useStaticIp"] | config.useStaticIp;
  config.staticIp = doc["staticIp"] | config.staticIp;
  config.staticGateway = doc["staticGateway"] | config.staticGateway;
  config.staticSubnet = doc["staticSubnet"] | config.staticSubnet;
  config.staticDns1 = doc["staticDns1"] | config.staticDns1;
  config.staticDns2 = doc["staticDns2"] | config.staticDns2;
  config.keyCommands = doc["keyCommands"] | config.keyCommands;
  config.topic = doc["topic"] | config.topic;
  config.mqttBroker = doc["mqttBroker"] | config.mqttBroker;
  config.mqttPort = doc["mqttPort"] | config.mqttPort;
  config.mqttClientId = doc["mqttClientId"] | config.mqttClientId;
  config.mqttRandomClientIdOnBoot = doc["mqttRandomClientIdOnBoot"] | config.mqttRandomClientIdOnBoot;
  config.mqttUsername = doc["mqttUsername"] | config.mqttUsername;
  config.mqttPassword = doc["mqttPassword"] | config.mqttPassword;
  config.mqttCleanSession = doc["mqttCleanSession"] | config.mqttCleanSession;
  config.mqttKeepAlive = constrain((int)(doc["mqttKeepAlive"] | config.mqttKeepAlive), 15, 600);
  config.mqttSubscribeQos = constrain((int)(doc["mqttSubscribeQos"] | config.mqttSubscribeQos), 0, 1);
  config.mqttRetainTelemetry = doc["mqttRetainTelemetry"] | config.mqttRetainTelemetry;
  config.mqttRetainStatus = doc["mqttRetainStatus"] | config.mqttRetainStatus;
  config.mqttWillEnabled = doc["mqttWillEnabled"] | config.mqttWillEnabled;
  config.mqttWillTopic = doc["mqttWillTopic"] | config.mqttWillTopic;
  config.mqttWillOnlineMessage = doc["mqttWillOnlineMessage"] | config.mqttWillOnlineMessage;
  config.mqttWillOfflineMessage = doc["mqttWillOfflineMessage"] | config.mqttWillOfflineMessage;
  config.mqttWillQos = constrain((int)(doc["mqttWillQos"] | config.mqttWillQos), 0, 1);
  config.mqttWillRetain = doc["mqttWillRetain"] | config.mqttWillRetain;
  config.webPassword = doc["webPassword"] | config.webPassword;
  config.otaUrl = doc["otaUrl"] | config.otaUrl;
  config.configOtaUrl = doc["configOtaUrl"] | config.configOtaUrl;
  config.batteryCalibrationMode = doc["batteryCalibrationMode"] | config.batteryCalibrationMode;
  config.batteryMinVoltage = doc["batteryMinVoltage"] | config.batteryMinVoltage;
  config.batteryMaxVoltage = doc["batteryMaxVoltage"] | config.batteryMaxVoltage;
  config.ratioFactor = doc["ratioFactor"] | config.ratioFactor;
  config.batteryCal.batteryEmptyVoltage = doc["batteryCal_emptyVoltage"] | config.batteryCal.batteryEmptyVoltage;
  config.batteryCal.batteryFullVoltage = doc["batteryCal_fullVoltage"] | config.batteryCal.batteryFullVoltage;
  if (doc.containsKey("batteryCal_adcRawAtFullBattery")) {
    String platform = doc["platform"] | "";
    config.batteryCal.adcRawAtFullBattery =
      platform == "esp32" ? (int)(doc["batteryCal_adcRawAtFullBattery"] | 0) : 0;
  }
  config.autoRestartValue = doc["autoRestartValue"] | config.autoRestartValue;
  config.autoRestartUnit = doc["autoRestartUnit"] | config.autoRestartUnit;
  config.io13Mode = doc["io13Mode"] | config.io13Mode;
  config.io12Mode = "esc"; // G27 riservato al cingolo sinistro
  config.io14Mode = "esc"; // G26 riservato al cingolo destro
  config.escReverseUs = doc["escReverseUs"] | config.escReverseUs;
  config.escStopUs = doc["escStopUs"] | config.escStopUs;
  config.escForwardUs = doc["escForwardUs"] | config.escForwardUs;
  config.servoMinDeg = doc["servoMinDeg"] | config.servoMinDeg;
  config.servoCenterDeg = doc["servoCenterDeg"] | config.servoCenterDeg;
  config.servoMaxDeg = doc["servoMaxDeg"] | config.servoMaxDeg;
  loadMotionPair(doc, "joy3_stop", config.joy3.stop);
  loadMotionPair(doc, "joy3_forward1", config.joy3.forward.s1);
  loadMotionPair(doc, "joy3_forward2", config.joy3.forward.s2);
  loadMotionPair(doc, "joy3_forward3", config.joy3.forward.s3);
  loadMotionPair(doc, "joy3_forward4", config.joy3.forward.s4);
  loadMotionPair(doc, "joy3_backward1", config.joy3.backward.s1);
  loadMotionPair(doc, "joy3_backward2", config.joy3.backward.s2);
  loadMotionPair(doc, "joy3_backward3", config.joy3.backward.s3);
  loadMotionPair(doc, "joy3_backward4", config.joy3.backward.s4);
  loadMotionPair(doc, "joy3_right1", config.joy3.right.s1);
  loadMotionPair(doc, "joy3_right2", config.joy3.right.s2);
  loadMotionPair(doc, "joy3_right3", config.joy3.right.s3);
  loadMotionPair(doc, "joy3_right4", config.joy3.right.s4);
  loadMotionPair(doc, "joy3_left1", config.joy3.left.s1);
  loadMotionPair(doc, "joy3_left2", config.joy3.left.s2);
  loadMotionPair(doc, "joy3_left3", config.joy3.left.s3);
  loadMotionPair(doc, "joy3_left4", config.joy3.left.s4);
  return true;
}

bool initLittleFS() {
  if (LittleFS.begin()) return true;
  Serial.println("LittleFS mount failed, formatting...");
  if (!LittleFS.format()) return false;
  return LittleFS.begin();
}
bool saveConfig() {
  DynamicJsonDocument doc(JSON_DOC_SIZE);
  fillConfigDoc(doc);
  const char *temporary = "/config.new";
  File f = LittleFS.open(temporary, "w");
  if (!f) return false;
  size_t expected = measureJsonPretty(doc);
  size_t written = serializeJsonPretty(doc, f);
  f.flush();
  f.close();
  if (written != expected || !LittleFS.rename(temporary, CONFIG_FILE)) {
    LittleFS.remove(temporary);
    return false;
  }
  return true;
}
bool loadConfig() {
  if (!LittleFS.exists(CONFIG_FILE)) {
    setDefaultConfig();
    return saveConfig();
  }
  File f = LittleFS.open(CONFIG_FILE, "r");
  if (!f) return false;
  DynamicJsonDocument doc(JSON_DOC_SIZE);
  DeserializationError e = deserializeJson(doc, f);
  f.close();
  if (e) {
    Serial.println(e.c_str());
    setDefaultConfig();
    return false;
  }
  setDefaultConfig();
  applyConfigFromJsonDoc(doc);
  return true;
}
void ensureConfigFile() {
  if (!LittleFS.exists(CONFIG_FILE)) {
    setDefaultConfig();
    saveConfig();
  }
}
String getConfigJson() {
  DynamicJsonDocument doc(JSON_DOC_SIZE);
  fillConfigDoc(doc);
  String out;
  serializeJson(doc, out);
  return out;
}
bool importConfigFromFile(const char *path) {
  configImportError = "";
  File f = LittleFS.open(path, "r");
  if (!f) {
    configImportError = "Cannot open uploaded file in LittleFS";
    return false;
  }
  // Accetta anche file UTF-8 con BOM prodotti da alcuni editor Windows.
  if (f.size() >= 3) {
    bool bom = f.read() == 0xEF && f.read() == 0xBB && f.read() == 0xBF;
    if (!bom) f.seek(0);
  }
  DynamicJsonDocument doc(JSON_DOC_SIZE);
  DeserializationError e = deserializeJson(doc, f);
  f.close();
  if (e || !doc.is<JsonObject>()) {
    configImportError = e ? String("Invalid JSON: ") + e.c_str()
                          : String("Configuration must be a JSON object");
    Serial.println(configImportError);
    return false;
  }
  Config previous = config;
  setDefaultConfig();
  applyConfigFromJsonDoc(doc);
  if (!saveConfig()) {
    config = previous;
    configImportError = "Cannot save config.json: check LittleFS partition/free space";
    Serial.println(configImportError);
    return false;
  }
  return true;
}

bool requireAuth() {
  if (portalMode) return true;
  if (config.webPassword.length() == 0) return true;
  if (!server.authenticate("admin", config.webPassword.c_str())) {
    server.requestAuthentication(BASIC_AUTH, "WalkerRemote", "Enter admin user and password");
    return false;
  }
  return true;
}

String getBatteryCalibrationJson() {
  StaticJsonDocument<384> doc;
  int raw = readBatteryRawAdc();
  float adcVoltage = (raw / 4095.0f) * 3.3f;
  float batteryVoltage = adcVoltage * config.ratioFactor;
  float pct = 0.0f;
  if (config.batteryMaxVoltage != config.batteryMinVoltage) pct = ((batteryVoltage - config.batteryMinVoltage) / (config.batteryMaxVoltage - config.batteryMinVoltage)) * 100.0f;
  pct = constrain(pct, 0.0f, 100.0f);
  doc["raw"] = raw;
  doc["adcVoltage"] = adcVoltage;
  doc["batteryVoltage"] = batteryVoltage;
  doc["percent"] = pct;
  doc["ratioFactor"] = config.ratioFactor;
  doc["batteryMinVoltage"] = config.batteryMinVoltage;
  doc["batteryMaxVoltage"] = config.batteryMaxVoltage;
  String out;
  serializeJson(doc, out);
  return out;
}

void handleBatteryCalibrationRoute(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  sendNoCacheHeaders();
  server.send(200, "application/json", getBatteryCalibrationJson());
}
void handleRootRoute(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  sendNoCacheHeaders();
  server.send_P(200, "text/html", PAGE_INDEX);
}
void handleGetConfigRoute(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  sendNoCacheHeaders();
  server.send(200, "application/json", getConfigJson());
}
void handleDownloadRoute(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  if (!LittleFS.exists(CONFIG_FILE)) {
    server.send(404, "text/plain", "config.json not found");
    return;
  }
  File f = LittleFS.open(CONFIG_FILE, "r");
  if (!f) {
    server.send(500, "text/plain", "Cannot open config.json");
    return;
  }
  sendNoCacheHeaders();
  server.sendHeader("Content-Type", "application/octet-stream");
  server.sendHeader("Content-Disposition", "attachment; filename=\"walkeremoteboard.conf\"");
  server.streamFile(f, "application/octet-stream");
  f.close();
}
void handleUploadDone(bool auth) {
  markConfigActivity();
  uploadInProgress = false;
  if (auth && !requireAuth()) return;
  sendNoCacheHeaders();
  if (uploadFailed) {
    uploadFailed = false;
    Serial.println("CONFIG upload failed while writing temporary file");
    server.send(400, "text/plain", "Upload failed: check LittleFS/free space and retry");
    return;
  }
  if (!LittleFS.exists(UPLOAD_FILE)) {
    server.send(400, "text/plain", "No uploaded file found");
    return;
  }
  if (!importConfigFromFile(UPLOAD_FILE)) {
    LittleFS.remove(UPLOAD_FILE);
    server.send(400, "text/plain", configImportError);
    return;
  }
  LittleFS.remove(UPLOAD_FILE);
  Serial.println("CONFIG saved. Waiting for manual reboot.");
  server.send(200, "text/plain", "Configuration saved. Press Reboot ESP to apply Wi-Fi/MQTT settings.");
}

// La pagina usa testo JSON diretto: niente dipendenza dal parser multipart.
void handleConfigJsonUpload(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  safeStopDrive();
  uploadInProgress = true;
  uploadFailed = false;
  String body = server.arg("plain");
  Serial.printf("CONFIG JSON received: %u bytes\n", (unsigned)body.length());
  if (body.length() == 0 || body.length() > MAX_CONFIG_UPLOAD_BYTES) {
    uploadInProgress = false;
    server.send(400, "text/plain", "Configuration empty or larger than 32 KiB");
    return;
  }
  File f = LittleFS.open(UPLOAD_FILE, "w");
  if (!f) {
    uploadInProgress = false;
    server.send(500, "text/plain", "Cannot create upload file: LittleFS unavailable/full");
    return;
  }
  size_t expected = body.length();
  size_t written = f.print(body);
  f.flush();
  f.close();
  body = "";
  if (written != expected) uploadFailed = true;
  // Autenticazione gia verificata prima di cambiare configurazione/password.
  handleUploadDone(false);
}

void handleUploadStream(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  HTTPUpload &u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    uploadFailed = false;
    uploadInProgress = true;
    safeStopDrive();
    Serial.println("CONFIG multipart upload started");
    if (LittleFS.exists(UPLOAD_FILE)) LittleFS.remove(UPLOAD_FILE);
    uploadFile = LittleFS.open(UPLOAD_FILE, "w");
    if (!uploadFile) uploadFailed = true;
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (!uploadFailed && uploadFile) {
      if (uploadFile.write(u.buf, u.currentSize) != u.currentSize) uploadFailed = true;
    }
  } else if (u.status == UPLOAD_FILE_END) {
    if (uploadFile) uploadFile.close();
    uploadInProgress = false;
    Serial.printf("CONFIG multipart complete: %u bytes\n", (unsigned)u.totalSize);
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    uploadInProgress = false;
    uploadFailed = true;
    Serial.println("CONFIG multipart aborted");
    if (uploadFile) uploadFile.close();
    if (LittleFS.exists(UPLOAD_FILE)) LittleFS.remove(UPLOAD_FILE);
  }
}
void handleRebootRoute(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;
  server.send(200, "text/plain", "Rebooting...");
  requestReboot();
}

void handleEraseFlashRoute(bool auth) {
  markConfigActivity();
  if (auth && !requireAuth()) return;

  safeStopDrive();
  centerConfiguredOutputs();

  sendNoCacheHeaders();
  server.send(200, "text/plain", "Formatting LittleFS and clearing WiFi config. Rebooting...");
  delay(800);

  if (uploadFile) uploadFile.close();

  LittleFS.remove(UPLOAD_FILE);
  LittleFS.remove(CONFIG_FILE);

  // Cancella tutta la partizione LittleFS/config. Non cancella il firmware.
  LittleFS.format();

  // Cancella anche le vecchie credenziali WiFi salvate dal core ESP32.
  // ESP32: cancella le credenziali Wi-Fi dalla NVS.
  WiFi.disconnect(true, true);
  WiFi.disconnect(true);

  delay(500);
  ESP.restart();
}

void setupPortalRoutes() {
  server.on("/uploadConfigJson", HTTP_POST, []() { handleConfigJsonUpload(false); });
  server.on("/", HTTP_GET, []() {
    handleRootRoute(false);
  });
  server.on("/getConfig", HTTP_GET, []() {
    handleGetConfigRoute(false);
  });
  server.on("/readBatteryCalibration", HTTP_GET, []() {
    handleBatteryCalibrationRoute(false);
  });
  server.on("/downloadConfig", HTTP_GET, []() {
    handleDownloadRoute(false);
  });
  server.on(
    "/uploadConfig", HTTP_POST, []() {
      handleUploadDone(false);
    },
    []() {
      handleUploadStream(false);
    });
  server.on("/reboot", HTTP_POST, []() {
    handleRebootRoute(false);
  });
  server.on("/eraseFlash", HTTP_POST, []() {
    handleEraseFlashRoute(false);
  });
}
void setupNormalRoutes() {
  server.on("/uploadConfigJson", HTTP_POST, []() { handleConfigJsonUpload(true); });
  server.on("/", HTTP_GET, []() {
    handleRootRoute(true);
  });
  server.on("/getConfig", HTTP_GET, []() {
    handleGetConfigRoute(true);
  });
  server.on("/readBatteryCalibration", HTTP_GET, []() {
    handleBatteryCalibrationRoute(true);
  });
  server.on("/downloadConfig", HTTP_GET, []() {
    handleDownloadRoute(true);
  });
  server.on(
    "/uploadConfig", HTTP_POST, []() {
      handleUploadDone(true);
    },
    []() {
      handleUploadStream(true);
    });
  server.on("/reboot", HTTP_POST, []() {
    handleRebootRoute(true);
  });
  server.on("/eraseFlash", HTTP_POST, []() {
    handleEraseFlashRoute(true);
  });
}
void setupWebServer() {
  server.stop();
  delay(100);
  if (portalMode) setupPortalRoutes();
  else setupNormalRoutes();
  server.begin();
}

bool tryConnectWiFi(unsigned long timeoutMs) {
  if (config.wifiSsid.length() == 0) return false;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  delay(200);
  if (config.useStaticIp) {
    IPAddress ip, gw, sn, d1, d2;
    bool ok = ip.fromString(config.staticIp) && gw.fromString(config.staticGateway) && sn.fromString(config.staticSubnet);
    d1.fromString(config.staticDns1);
    d2.fromString(config.staticDns2);
    if (ok) WiFi.config(ip, gw, sn, d1, d2);
    else WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  } else {
    WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  }
  WiFi.begin(config.wifiSsid.c_str(), config.wifiPassword.c_str());
  unsigned long start = millis();
  Serial.print("WiFi connecting");
  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());
    return true;
  }
  Serial.println("WiFi connection failed");
  return false;
}
void startInitialConfigPortal() {
  portalMode = true;
  WiFi.disconnect();
  delay(200);
  WiFi.mode(WIFI_AP_STA);
  String ap = config.apName.length() ? config.apName : config.deviceName;
  if (ap.length() == 0) ap = "WalkeremoteBoard-V5";
  if (config.apPassword.length() >= 8) WiFi.softAP(ap.c_str(), config.apPassword.c_str());
  else WiFi.softAP(ap.c_str());
  delay(300);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
  setupWebServer();
}

bool reconnectWiFiOnly(unsigned long timeoutMs) {
  if (config.wifiSsid.length() == 0) return false;

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);

  if (config.useStaticIp) {
    IPAddress ip, gw, sn, d1, d2;

    bool ok = ip.fromString(config.staticIp) && gw.fromString(config.staticGateway) && sn.fromString(config.staticSubnet);

    d1.fromString(config.staticDns1);
    d2.fromString(config.staticDns2);

    if (ok) WiFi.config(ip, gw, sn, d1, d2);
    else WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  } else {
    WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  }

  WiFi.begin(config.wifiSsid.c_str(), config.wifiPassword.c_str());

  unsigned long start = millis();

  Serial.print("WiFi reconnecting");

  while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi reconnected. IP: ");
    Serial.println(WiFi.localIP());

    portalMode = false;
    setupWebServer();

    return true;
  }

  Serial.println("WiFi reconnect failed, will retry later");
  return false;
}

void connectWiFiOrStartPortal() {
  if (tryConnectWiFi(15000)) {
    portalMode = false;
    WiFi.mode(WIFI_STA);
    setupWebServer();
    return;
  }
  startInitialConfigPortal();
}
void resetWiFiSettingsAndReboot() {
  config.wifiSsid = "";
  config.wifiPassword = "";
  saveConfig();
  WiFi.disconnect(true);
  delay(500);
  ESP.restart();
}
void handleResetWiFiButton() {
  if (digitalRead(resetButtonPin) == LOW) {
    if (resetButtonPressStart == 0) resetButtonPressStart = millis();
    if (!resetButtonTriggered && millis() - resetButtonPressStart >= RESET_WIFI_HOLD_MS) {
      resetButtonTriggered = true;
      resetWiFiSettingsAndReboot();
    }
  } else {
    resetButtonPressStart = 0;
    resetButtonTriggered = false;
  }
}

void updateRatioFactorFromCalibration() {
  if (config.batteryCal.adcRawAtFullBattery <= 0 || config.batteryCal.batteryFullVoltage <= 0) return;
  float adcV = (config.batteryCal.adcRawAtFullBattery / 4095.0f) * 3.3f;
  if (adcV <= 0) return;
  config.ratioFactor = config.batteryCal.batteryFullVoltage / adcV;
  config.batteryMinVoltage = config.batteryCal.batteryEmptyVoltage;
  config.batteryMaxVoltage = config.batteryCal.batteryFullVoltage;
}
int readBatteryRawAdc() {
  long t = 0;
  for (int i = 0; i < 10; i++) {
    t += analogRead(BAT);
    delay(5);
  }
  return t / 10;
}
float readBatteryPercentage() {
  int raw = readBatteryRawAdc();
  Vvalue = raw;
  Rvalue = (Vvalue / 4095.0) * 3.3;
  Tvoltage = Rvalue * config.ratioFactor;
  if (config.batteryMaxVoltage == config.batteryMinVoltage) return 0.0f;
  float pct = ((Tvoltage - config.batteryMinVoltage) / (config.batteryMaxVoltage - config.batteryMinVoltage)) * 100.0;
  return constrain(pct, 0.0f, 100.0f);
}
void publishBattery() {
  batteryPercentage = readBatteryPercentage();
  if (client.connected() && config.topic.length() > 0) {
    String m = "voltage" + String(batteryPercentage, 1);
    client.publish(config.topic.c_str(), m.c_str(), config.mqttRetainTelemetry);
  }
}

void attachConfiguredOutputs() {
  if (isEscMode(config.io13Mode) || isServoMode(config.io13Mode)) {
    out13.setPeriodHertz(50);
    out13.attach(OUT13_PIN, 1000, 2000);
  }
  out12.setPeriodHertz(50);
  out14.setPeriodHertz(50);
  out12.attach(OUT12_PIN, 1000, 2000);
  out14.attach(OUT14_PIN, 1000, 2000);
  out12.writeMicroseconds(config.escStopUs);
  out14.writeMicroseconds(config.escStopUs);
  portENTER_CRITICAL(&motionMux);
  motorState.neutralUs = constrain(config.escStopUs, 1000, 2000);
  motorState.leftUs = motorState.neutralUs;
  motorState.rightUs = motorState.neutralUs;
  portEXIT_CRITICAL(&motionMux);
}

int mapInputToServoAngle(int v) {
  v = constrain(v, 0, 180);
  return v <= 90 ? map(v, 0, 90, config.servoMinDeg, config.servoCenterDeg) : map(v, 90, 180, config.servoCenterDeg, config.servoMaxDeg);
}
int mapInputToEscUs(int v) {
  v = constrain(v, 0, 180);
  return v <= 90 ? map(v, 0, 90, config.escReverseUs, config.escStopUs) : map(v, 90, 180, config.escStopUs, config.escForwardUs);
}
void writeEscMicrosecondsByNumber(int n, int us) {
  us = constrain(us, 1000, 2000);
  if (n == 1 && isEscMode(config.io13Mode)) out13.writeMicroseconds(us);
  if (n == 2 && isEscMode(config.io12Mode)) requestSingleEsc(2, us);
  if (n == 3 && isEscMode(config.io14Mode)) requestSingleEsc(3, us);
}
void centerConfiguredOutputs() {
  if (isEscMode(config.io13Mode)) out13.writeMicroseconds(config.escStopUs);
  else if (isServoMode(config.io13Mode)) out13.write(config.servoCenterDeg);
  requestDriveStop();
}

void handleOutputByNumber(int n, int v) {
  v = constrain(v, 0, 180);
  if (n == 1) {
    if (isEscMode(config.io13Mode)) out13.writeMicroseconds(mapInputToEscUs(v));
    else if (isServoMode(config.io13Mode)) out13.write(mapInputToServoAngle(v));
  }
  if (n == 2) {
    if (isEscMode(config.io12Mode)) requestSingleEsc(2, mapInputToEscUs(v));
    else if (isServoMode(config.io12Mode)) out12.write(mapInputToServoAngle(v));
  }
  if (n == 3) {
    if (isEscMode(config.io14Mode)) requestSingleEsc(3, mapInputToEscUs(v));
    else if (isServoMode(config.io14Mode)) out14.write(mapInputToServoAngle(v));
  }
}
void stopAllServoModes() {
  servoMode1Enabled = false;
  servoMode2Enabled = false;
  servoMode3Enabled = false;
  specialJoy3Enabled = false;
  currentEsc3Us = config.escStopUs;
  currentSpecialJoySpeedLevel = 1;
  currentSpecialJoyDirection = SJ_STOP;
}
bool extractValue(const String &m, const String &p, const String &s, int &out, int minv, int maxv) {
  if (!m.startsWith(p) || !m.endsWith(s)) return false;
  int a = p.length();
  int b = m.length() - s.length();
  if (b <= a) return false;
  String v = m.substring(a, b);
  for (uint16_t i = 0; i < v.length(); i++) {
    if (!isDigit(v[i])) return false;
  }
  out = constrain(v.toInt(), minv, maxv);
  return true;
}
bool extractServoValue(const String &m, const String &p, const String &s, int &out) {
  return extractValue(m, p, s, out, 0, 180);
}
bool extractEscUsValue(const String &m, const String &p, const String &s, int &out) {
  return extractValue(m, p, s, out, 1000, 2000);
}

void stopSpecialJoyEsc() {
  writeEscMicrosecondsByNumber(2, config.joy3.stop.out12);
  writeEscMicrosecondsByNumber(3, config.joy3.stop.out14);
  currentSpecialJoyDirection = SJ_STOP;
}
void updateSpecialJoySpeedFromEscUs(int us) {
  currentEsc3Us = constrain(us, min(config.escStopUs, config.escForwardUs), max(config.escStopUs, config.escForwardUs));
  int r1 = config.escStopUs + (config.escForwardUs - config.escStopUs) / 4;
  int r2 = config.escStopUs + (config.escForwardUs - config.escStopUs) * 2 / 4;
  int r3 = config.escStopUs + (config.escForwardUs - config.escStopUs) * 3 / 4;
  int r4 = config.escForwardUs;
  int d1 = abs(currentEsc3Us - r1), d2 = abs(currentEsc3Us - r2), d3 = abs(currentEsc3Us - r3), d4 = abs(currentEsc3Us - r4);
  currentSpecialJoySpeedLevel = 1;
  int best = d1;
  if (d2 < best) {
    best = d2;
    currentSpecialJoySpeedLevel = 2;
  }
  if (d3 < best) {
    best = d3;
    currentSpecialJoySpeedLevel = 3;
  }
  if (d4 < best) currentSpecialJoySpeedLevel = 4;
}
MotionPair getSpecialJoyPair(SpecialJoyDirection d, int l) {
  l = constrain(l, 1, 4);
  if (d == SJ_FORWARD) return l == 1 ? config.joy3.forward.s1 : l == 2 ? config.joy3.forward.s2
                                                              : l == 3 ? config.joy3.forward.s3
                                                                       : config.joy3.forward.s4;
  if (d == SJ_BACKWARD) return l == 1 ? config.joy3.backward.s1 : l == 2 ? config.joy3.backward.s2
                                                                : l == 3 ? config.joy3.backward.s3
                                                                         : config.joy3.backward.s4;
  if (d == SJ_RIGHT) return l == 1 ? config.joy3.right.s1 : l == 2 ? config.joy3.right.s2
                                                          : l == 3 ? config.joy3.right.s3
                                                                   : config.joy3.right.s4;
  if (d == SJ_LEFT) return l == 1 ? config.joy3.left.s1 : l == 2 ? config.joy3.left.s2
                                                        : l == 3 ? config.joy3.left.s3
                                                                 : config.joy3.left.s4;
  return config.joy3.stop;
}
void writeSpecialJoyPair(int a, int b) {
  requestDrive(a, b);
}

void applySJ(SpecialJoyDirection d) {
  MotionPair p = getSpecialJoyPair(d, currentSpecialJoySpeedLevel);
  writeSpecialJoyPair(p.out12, p.out14);
  currentSpecialJoyDirection = d;
}
void applySpecialJoyForwardEsc() {
  applySJ(SJ_FORWARD);
}
void applySpecialJoyBackwardEsc() {
  applySJ(SJ_BACKWARD);
}
void applySpecialJoyRightEsc() {
  applySJ(SJ_RIGHT);
}
void applySpecialJoyLeftEsc() {
  applySJ(SJ_LEFT);
}
void applyCurrentSpecialJoyDirection() {
  if (specialJoy3Enabled) applySJ(currentSpecialJoyDirection);
}

bool handleServoMqttMessage(const String &m) {
  int v = 0, us = 0;
  if (m == "SERVOMODEON" + config.keyCommands) {
    servoMode1Enabled = true;
    return true;
  }
  if (m == "SERVOMODEOFF" + config.keyCommands) {
    servoMode1Enabled = false;
    return true;
  }
  if (m == "SERVOMODE2ON" + config.keyCommands) {
    servoMode2Enabled = true;
    return true;
  }
  if (m == "SERVOMODE2OFF" + config.keyCommands) {
    if (!specialJoy3Enabled) servoMode2Enabled = false;
    return true;
  }
  if (m == "SERVOMODE3ON" + config.keyCommands) {
    servoMode3Enabled = true;
    return true;
  }
  if (m == "SERVOMODE3OFF" + config.keyCommands) {
    servoMode3Enabled = false;
    specialJoy3Enabled = false;
    safeStopDrive();
    return true;
  }
  if (m == "SPECIALJOY3ON" + config.keyCommands) {
    specialJoy3Enabled = true;
    servoMode2Enabled = true;
    servoMode3Enabled = true;
    updateSpecialJoySpeedFromEscUs(currentEsc3Us);
    applyCurrentSpecialJoyDirection();
    return true;
  }
  if (m == "SPECIALJOY3OFF" + config.keyCommands) {
    specialJoy3Enabled = false;
    stopSpecialJoyEsc();
    return true;
  }
  if (m == "SPECIALJOY3CENTER" + config.keyCommands) {
    if (specialJoy3Enabled) stopSpecialJoyEsc();
    return true;
  }
  if (extractServoValue(m, "SERVO1", config.keyCommands, v)) {
    if (servoMode1Enabled) handleOutputByNumber(1, v);
    return true;
  }
  if (extractServoValue(m, "SERVO2", config.keyCommands, v)) {
    if (!specialJoy3Enabled && servoMode2Enabled) handleOutputByNumber(2, v);
    return true;
  }
  if (extractServoValue(m, "SERVO3", config.keyCommands, v)) {
    if (!specialJoy3Enabled && servoMode3Enabled) handleOutputByNumber(3, v);
    return true;
  }
  if (extractEscUsValue(m, "ESC3", config.keyCommands, us)) {
    if (!servoMode3Enabled) return true;
    currentEsc3Us = us;
    if (specialJoy3Enabled) {
      updateSpecialJoySpeedFromEscUs(us);
      applyCurrentSpecialJoyDirection();
    } else writeEscMicrosecondsByNumber(3, us);
    return true;
  }
  return false;
}

// ---------- Pilotaggio diretto ESP32 ----------
void requestDrive(int leftUs, int rightUs) {
  uint32_t now = millis();
  portENTER_CRITICAL(&motionMux);
  motorState.leftUs = constrain(leftUs, 1000, 2000);
  motorState.rightUs = constrain(rightUs, 1000, 2000);
  motorState.driveAt = now;
  motorState.driveActive = !maintenanceMode;
  portEXIT_CRITICAL(&motionMux);
}

void requestSingleEsc(int n, int us) {
  uint32_t now = millis();
  portENTER_CRITICAL(&motionMux);
  if (n == 2) motorState.leftUs = constrain(us, 1000, 2000);
  if (n == 3) motorState.rightUs = constrain(us, 1000, 2000);
  motorState.driveAt = now;
  motorState.driveActive = !maintenanceMode;
  portEXIT_CRITICAL(&motionMux);
}

void requestDriveStop() {
  portENTER_CRITICAL(&motionMux);
  motorState.driveActive = false;
  motorState.leftUs = motorState.neutralUs;
  motorState.rightUs = motorState.neutralUs;
  portEXIT_CRITICAL(&motionMux);
}

void stopStepper() {
  portENTER_CRITICAL(&motionMux);
  motorState.stepDirection = 0;
  portEXIT_CRITICAL(&motionMux);
}

void requestStepper(int8_t direction) {
  uint32_t now = millis();
  portENTER_CRITICAL(&motionMux);
  motorState.stepDirection = maintenanceMode ? 0 : direction;
  motorState.stepAt = now;
  portEXIT_CRITICAL(&motionMux);
}

void setDirectRelay(bool on, bool timed, uint32_t durationMs) {
  uint32_t now = millis();
  portENTER_CRITICAL(&motionMux);
  motorState.relayOn = on;
  motorState.relayTimed = timed;
  motorState.relayAt = now;
  motorState.relayDurationMs = durationMs;
  portEXIT_CRITICAL(&motionMux);
}

// Task dedicato: timeout e stepper continuano anche durante HTTP,
// HTTP e tentativi di riconnessione.
void motorTask(void *unused) {
  int phase = -1;
  uint32_t previousStepUs = micros();
  int oldLeft = -1, oldRight = -1;
  bool stepPowered = false;
  for (;;) {
    MotorState state;
    uint32_t now = millis();
    portENTER_CRITICAL(&motionMux);
    if (motorState.driveActive &&
        now - motorState.driveAt >= DRIVE_COMMAND_TIMEOUT_MS) {
      motorState.driveActive = false;
    }
    if (motorState.stepDirection != 0 &&
        now - motorState.stepAt >= DRIVE_COMMAND_TIMEOUT_MS) {
      motorState.stepDirection = 0;
    }
    if (motorState.relayOn && motorState.relayTimed &&
        now - motorState.relayAt >= motorState.relayDurationMs) {
      motorState.relayOn = false;
    }
    state = motorState;
    portEXIT_CRITICAL(&motionMux);

    int left = state.driveActive ? state.leftUs : state.neutralUs;
    int right = state.driveActive ? state.rightUs : state.neutralUs;
    if (INVERTI_SINISTRO) left = 2 * state.neutralUs - left;
    if (INVERTI_DESTRO) right = 2 * state.neutralUs - right;
    left = constrain(left, 1000, 2000);
    right = constrain(right, 1000, 2000);
    if (left != oldLeft) {
      out12.writeMicroseconds(left);
      oldLeft = left;
    }
    if (right != oldRight) {
      out14.writeMicroseconds(right);
      oldRight = right;
    }
    digitalWrite(RELAY_PIN, state.relayOn ? HIGH : LOW);

    uint32_t nowUs = micros();
    if (state.stepDirection != 0 &&
        nowUs - previousStepUs >= STEPPER_INTERVAL_US) {
      previousStepUs = nowUs;
      if (phase < 0) phase = state.stepDirection > 0 ? 0 : 7;
      else phase = (phase + state.stepDirection + 8) % 8;
      for (int i = 0; i < 4; i++) {
        digitalWrite(STEPPER_PINS[i], stepperSequence[phase][i]);
      }
      stepPowered = true;
    } else if (state.stepDirection == 0 && stepPowered) {
      for (int i = 0; i < 4; i++) digitalWrite(STEPPER_PINS[i], LOW);
      stepPowered = false;
    }
    vTaskDelay(1);
  }
}

void stopMotors() {
  requestDriveStop();
  stopStepper();

}
void setMotorLeft() {
  requestDrive(config.escReverseUs, config.escForwardUs);

}
void setMotorRight() {
  requestDrive(config.escForwardUs, config.escReverseUs);

}
void setMotorBackward() {
  requestDrive(config.escReverseUs, config.escReverseUs);

}
void setMotorForward() {
  requestDrive(config.escForwardUs, config.escForwardUs);

}
void markDriveCommand() {
  lastDriveCommandMillis = millis();
  previousMillis = lastDriveCommandMillis;
}
void safeStopDrive() {
  // Arresto diretto: nessuna coda locale da attraversare.
  stopMotors();
  go = 0;
  currentSpecialJoyDirection = SJ_STOP;
  if (isEscMode(config.io13Mode)) out13.writeMicroseconds(config.escStopUs);
  previousMillis = millis();
}

String generateAlphaNumericCode(uint8_t len) {
  const char chars[] = "0123456789abcdef";
  String c = "";
  for (uint8_t i = 0; i < len; i++) c += chars[random(0, sizeof(chars) - 1)];
  return c;
}
String buildRuntimeMqttClientId() {
  String base = config.mqttClientId;
  base.trim();
  if (base.length() == 0) base = config.deviceName;
  if (base.length() == 0) base = "WalkeremoteBoard";
  return config.mqttRandomClientIdOnBoot ? base + "-" + generateAlphaNumericCode(8) : base;
}
void refreshRuntimeMqttClientId() {
  activeMqttClientId = buildRuntimeMqttClientId();
  Serial.print("MQTT active Client ID: ");
  Serial.println(activeMqttClientId);
}

void otaUpdate() {
  Serial.println("\n========== OTA UPDATE START ==========");
  config.otaUrl.trim();
  if (config.otaUrl.length() == 0) {
    Serial.println("OTA URL empty. Add otaUrl in config .conf");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "OTA_URL_EMPTY", config.mqttRetainTelemetry);
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not connected, OTA aborted");
    if (client.connected() && config.topic.length() > 0)
      client.publish(config.topic.c_str(), "OTA_WIFI_NOT_CONNECTED", config.mqttRetainTelemetry);
    return;
  }

  Serial.print("OTA URL: ");
  Serial.println(config.otaUrl);
  if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "OTA_START", false);

  safeStopDrive();
  enterOtaLedMode();

  stopMotors();
  centerConfiguredOutputs();
  if (isEscMode(config.io13Mode) || isServoMode(config.io13Mode)) out13.detach();


  if (client.connected()) {
    client.disconnect();
    onboardLedOff();
    delay(500);
  }
  server.stop();
  delay(500);
  WiFi.setSleep(false);
  delay(300);
  Serial.print("Free heap before OTA: ");
  Serial.println(ESP.getFreeHeap());
  httpUpdate.rebootOnUpdate(true);
  httpUpdate.onProgress([](int current, int total) {
    if (total > 0) Serial.printf("OTA Progress: %d%%\n", (current * 100) / total);
  });

  t_httpUpdate_return ret;
  if (config.otaUrl.startsWith("http://")) {
    WiFiClient otaClient;
    otaClient.setTimeout(30000);
    ret = httpUpdate.update(otaClient, config.otaUrl);
  } else if (config.otaUrl.startsWith("https://")) {
    WiFiClientSecure otaClient;
    otaClient.setInsecure();

    otaClient.setTimeout(30000);
    ret = httpUpdate.update(otaClient, config.otaUrl);
  } else {
    Serial.println("Invalid OTA URL. Must start with http:// or https://");
    delay(1000);
    ESP.restart();
    return;
  }

  switch (ret) {
    case HTTP_UPDATE_FAILED:
      Serial.printf("OTA failed. Error (%d): %s\n", httpUpdate.getLastError(), httpUpdate.getLastErrorString().c_str());
      delay(2000);
      ESP.restart();
      break;
    case HTTP_UPDATE_NO_UPDATES:
      Serial.println("OTA no update available");
      delay(2000);
      ESP.restart();
      break;
    case HTTP_UPDATE_OK:
      Serial.println("OTA update OK. Updater will reboot automatically.");
      break;
  }
  Serial.println("========== OTA UPDATE END ==========");
}

void configOtaUpdate() {
  Serial.println("\n========== CONFIG OTA PATCH UPDATE START ==========");
  config.configOtaUrl.trim();

  if (config.configOtaUrl.length() == 0) {
    Serial.println("Config OTA URL empty. Add configOtaUrl in config .conf");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_URL_EMPTY", false);
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi not connected, config OTA aborted");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_WIFI_NOT_CONNECTED", false);
    return;
  }

  Serial.print("Config OTA patch URL: ");
  Serial.println(config.configOtaUrl);
  if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_PATCH_START", false);

  safeStopDrive();
  enterOtaLedMode();

  HTTPClient http;
  WiFiClient normalClient;
  WiFiClientSecure secureClient;
  bool began = false;

  if (config.configOtaUrl.startsWith("https://")) {
    secureClient.setInsecure();

    secureClient.setTimeout(30000);
    began = http.begin(secureClient, config.configOtaUrl);
  } else if (config.configOtaUrl.startsWith("http://")) {
    normalClient.setTimeout(30000);
    began = http.begin(normalClient, config.configOtaUrl);
  } else {
    Serial.println("Invalid config OTA URL. Must start with http:// or https://");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_INVALID_URL", false);
    exitOtaLedMode();
    return;
  }

  if (!began) {
    Serial.println("HTTP begin failed");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_BEGIN_FAILED", false);
    exitOtaLedMode();
    return;
  }

  int httpCode = http.GET();
  if (httpCode != HTTP_CODE_OK) {
    Serial.print("Config patch download failed. HTTP code: ");
    Serial.println(httpCode);
    http.end();
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_DOWNLOAD_FAILED", false);
    exitOtaLedMode();
    return;
  }

  String payload = http.getString();
  http.end();

  if (payload.length() < 2) {
    Serial.println("Downloaded config patch too small");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_EMPTY_FILE", false);
    exitOtaLedMode();
    return;
  }

  DynamicJsonDocument doc(JSON_DOC_SIZE);
  DeserializationError e = deserializeJson(doc, payload);
  if (e) {
    Serial.print("Invalid downloaded config patch JSON: ");
    Serial.println(e.c_str());
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_INVALID_JSON", false);
    exitOtaLedMode();
    return;
  }

  // PATCH CONFIG: niente setDefaultConfig(), cambia solo i campi presenti nel JSON remoto.
  applyConfigFromJsonDoc(doc);
  updateRatioFactorFromCalibration();

  if (!saveConfig()) {
    Serial.println("Failed to save downloaded config patch");
    if (client.connected() && config.topic.length() > 0) client.publish(config.topic.c_str(), "CONFIG_OTA_SAVE_FAILED", false);
    exitOtaLedMode();
    return;
  }

  Serial.println("Config OTA patch OK. Rebooting...");
  if (client.connected() && config.topic.length() > 0) {
    client.publish(config.topic.c_str(), "CONFIG_OTA_PATCH_OK_REBOOTING", false);
    delay(300);
  }
  requestReboot();
}




void logMqttMessage(const char *topic, const String &message) {
  Serial.print("[");
  Serial.print(millis());
  Serial.print(" ms] MQTT topic: ");
  Serial.print(topic);
  Serial.print(" | RX: ");
  Serial.println(message);
}

void callback(char *topic, byte *payload, unsigned int length) {
  String m;
  m.reserve(length);
  for (unsigned int i = 0; i < length; i++) m += (char)payload[i];

  // STOP prima di log, sensori, servo e operazioni di rete.
  if (m == "398554" + config.keyCommands) {
    safeStopDrive();
    logMqttMessage(topic, m);
    Serial.println(">>> STOP ricevuto: ESC e stepper fermi");
    return;
  }
  logMqttMessage(topic, m);
  if (maintenanceMode || rebootRequested) return;

  // Movimento diretto: ultimo comando sostituisce subito il precedente.
  if (m == "332001" + config.keyCommands) {
    go = 1; markDriveCommand();
    if (servoMode3Enabled && specialJoy3Enabled) applySpecialJoyForwardEsc();
    else setMotorForward();
    return;
  }
  if (m == "957231" + config.keyCommands) {
    go = 1; markDriveCommand();
    if (servoMode3Enabled && specialJoy3Enabled) applySpecialJoyBackwardEsc();
    else setMotorBackward();
    return;
  }
  if (m == "88732" + config.keyCommands) {
    go = 1; markDriveCommand();
    if (servoMode3Enabled && specialJoy3Enabled) applySpecialJoyRightEsc();
    else setMotorRight();
    return;
  }
  if (m == "79452" + config.keyCommands) {
    go = 1; markDriveCommand();
    if (servoMode3Enabled && specialJoy3Enabled) applySpecialJoyLeftEsc();
    else setMotorLeft();
    return;
  }
  if (m == "3398725" + config.keyCommands) {
    requestStepper(+1);
    previousMillis = millis();
    return;
  }
  if (m == "954887" + config.keyCommands) {
    requestStepper(-1);
    previousMillis = millis();
    return;
  }
  if (m == "339" + config.keyCommands) {
    setDirectRelay(true, true, RELAY_PULSE_MS);
    return;
  }
  // 3305: impulso di 2 secondi. 9903: spegnimento immediato.
  if (m == "3305" + config.keyCommands) {
    setDirectRelay(true, true, 2000);
    Serial.println(">>> Rele G15 HIGH per 2 secondi");
    return;
  }
  if (m == "9903" + config.keyCommands) {
    setDirectRelay(false, false, 0);
    return;
  }

  if (m == "3395" + config.keyCommands) {
    digitalWrite(RELAY2_PIN, HIGH);
    Serial.println(">>> Rele G18 ON");
    return;
  }
  if (m == "9983" + config.keyCommands) {
    digitalWrite(RELAY2_PIN, LOW);
    Serial.println(">>> Rele G18 OFF");
    return;
  }

  if (handleServoMqttMessage(m)) return;

  if (m == "reboot" + config.keyCommands) {
    safeStopDrive();

    requestReboot();
    return;
  }
  if (m == "otaupdate" + config.keyCommands || m == "ota_update" + config.keyCommands) {
    otaUpdate();
    return;
  }
  if (m == "configupdate" + config.keyCommands || m == "config_update" + config.keyCommands) {
    configOtaUpdate();
    return;
  }

}

void connectMQTT() {
  updateBrokerLed();
  if (config.mqttBroker.length() == 0 || config.mqttPort <= 0 || config.topic.length() == 0) return;
  if (WiFi.status() != WL_CONNECTED) return;
  if (activeMqttClientId.length() == 0) refreshRuntimeMqttClientId();

  client.setServer(config.mqttBroker.c_str(), config.mqttPort);
  client.setCallback(callback);
  client.setKeepAlive(constrain(config.mqttKeepAlive, 15, 600));

  if (client.connected()) return;
  Serial.print("MQTT: connessione a ");
  Serial.print(config.mqttBroker);
  Serial.print(":");
  Serial.println(config.mqttPort);

  String willTopic = config.mqttWillTopic.length() ? config.mqttWillTopic : config.topic;
  String on = config.mqttWillOnlineMessage + config.keyCommands;
  String off = config.mqttWillOfflineMessage + config.keyCommands;
  bool auth = config.mqttUsername.length() > 0;
  bool ok = false;

  if (config.mqttWillEnabled) {
    ok = client.connect(
      activeMqttClientId.c_str(),
      auth ? config.mqttUsername.c_str() : nullptr,
      auth ? config.mqttPassword.c_str() : nullptr,
      willTopic.c_str(),
      config.mqttWillQos,
      config.mqttWillRetain,
      off.c_str(),
      config.mqttCleanSession
    );
  } else {
    ok = auth
      ? client.connect(activeMqttClientId.c_str(), config.mqttUsername.c_str(), config.mqttPassword.c_str())
      : client.connect(activeMqttClientId.c_str());
  }

  if (ok) {
    updateBrokerLed();


    client.publish(willTopic.c_str(), on.c_str(), config.mqttRetainStatus);
    bool subscribed = client.subscribe(config.topic.c_str(), config.mqttSubscribeQos);
    Serial.print("MQTT: subscribe ");
    Serial.print(config.topic);
    Serial.println(subscribed ? " OK (richiesta inviata)" : " FALLITA");
    publishBattery();
  } else {


    stopMotors();
    onboardLedOff();
    Serial.print("MQTT: connessione fallita, codice ");
    Serial.println(client.state());
    delay(500);
  }
}

unsigned long getAutoRestartTimeoutMs() {
  if (config.autoRestartUnit == "disabled") return 0;
  unsigned long v = config.autoRestartValue;
  if (config.autoRestartUnit == "seconds") return v * 1000UL;
  if (config.autoRestartUnit == "minutes") return v * 60UL * 1000UL;
  if (config.autoRestartUnit == "hours") return v * 60UL * 60UL * 1000UL;
  return 0;
}

void setup() {
  digitalWrite(RELAY2_PIN, LOW);
  pinMode(RELAY2_PIN, OUTPUT);
  Serial.begin(115200);
  delay(200);
  Serial.println("\nWalkeremote ConfigOnly Lite boot - Reboot Fixed + Config OTA PATCH + LED OTA MODE");

  rebootRequested = false;
  rebootRequestMillis = 0;

  pinMode(resetButtonPin, INPUT_PULLUP);
  pinMode(blueLedPin, OUTPUT);
  onboardLedOff();

  WiFi.persistent(false);
  WiFi.setSleep(false);

  initLittleFS();
  ensureConfigFile();
  loadConfig();
  lastConfigAccessMillis = millis();
  updateRatioFactorFromCalibration();

  randomSeed(micros() ^ (uint32_t)ESP.getEfuseMac());
  refreshRuntimeMqttClientId();

  analogReadResolution(12);
  analogSetPinAttenuation(BAT, ADC_11db);
  attachConfiguredOutputs();
  stopAllServoModes();
  centerConfiguredOutputs();


  stopMotors();


  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, LOW);
  for (int i = 0; i < 4; i++) {
    pinMode(STEPPER_PINS[i], OUTPUT);
    digitalWrite(STEPPER_PINS[i], LOW);
  }
  if (xTaskCreatePinnedToCore(motorTask, "motorTask", 4096, nullptr,
                            2, &motorTaskHandle, 1) != pdPASS) {
    Serial.println("ERRORE: impossibile avviare task motori");
    while (true) delay(1000);
  }
  delay(3000); // ESC al neutro prima di accettare comandi.

  unsigned long boot = millis();
  while (millis() - boot < RESET_WIFI_HOLD_MS) {
    if (digitalRead(resetButtonPin) != LOW) break;
    delay(10);
  }

  if (digitalRead(resetButtonPin) == LOW && millis() - boot >= RESET_WIFI_HOLD_MS) {
    resetWiFiSettingsAndReboot();
  }

  connectWiFiOrStartPortal();
  if (!portalMode) connectMQTT();

  Serial.print("Free heap: ");
  Serial.println(ESP.getFreeHeap());
}

bool portalRestartDue(unsigned long now, unsigned long timeoutMs) {
  return timeoutMs > 0 && !uploadInProgress &&
         now - lastConfigAccessMillis > timeoutMs;
}

void loop() {
  updateBrokerLed();
  server.handleClient();
  updateBrokerLed();

  if (rebootRequested && millis() - rebootRequestMillis > 2000) {
    Serial.println("Restart requested. Rebooting now...");
    delay(100);
    ESP.restart();
  }

  handleResetWiFiButton();
  updateConfigSessionState();

  unsigned long now = millis();
  unsigned long art = getAutoRestartTimeoutMs();

  // In AP non passare mai al codice di riconnessione Wi-Fi/MQTT.
  // Prima attende davvero il timeout di inattivita, anche al primo avvio.
  if (portalMode) {
    if (portalRestartDue(now, art)) requestReboot();
    delay(2);
    return;
  }

  if (!portalMode && !configSessionActive && art > 0 && now - previousMillis > art) {
    requestReboot();
  }

 if (WiFi.status() != WL_CONNECTED) {
  onboardLedOff();
  safeStopDrive();

  reconnectWiFiOnly(10000);

  delay(1000);
  return;
}

  if (!client.connected()) {
  onboardLedOff();
  safeStopDrive();

  connectMQTT();
}

  client.loop();
  updateBrokerLed();

  // I timeout indipendenti sono gestiti dal task motori.
}
