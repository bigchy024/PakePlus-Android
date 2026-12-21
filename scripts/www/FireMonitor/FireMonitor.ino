/*
 * ESP32 智慧楼宇消防监测 —— MQ-2 + FC-01 + DHT11 + DC01-PM25 + OLED
 * 功能：WiFiManager 配网 + 固定IP + MQTT上报 + 微信火警推送 + CSV存储 + 网页下载/清空 + 网页阈值下发
 *
 * 配网：首次启动创建热点 "FireMonitor-AP"，手机连接后访问 192.168.4.1 配置WiFi
 * 固定IP：192.168.0.151（可改）
 * 网页：http://192.168.0.151/download  下载CSV
 *       http://192.168.0.151/clear     清空CSV
 *
 * MSGROOM 控制消息格式：
 *   空字符串      -> 恢复默认：温度>35, 烟雾>1800, PM2.5>150, 火焰=1
 *   40            -> 只改温度阈值
 *   40,2000       -> 温度40，烟雾2000
 *   40,2000,200   -> 温度40，烟雾2000，PM2.5 200
 *   40,2000,200,1 -> 再指定火焰使能(1=启用火焰触发火警)
 */

#include <driver/i2s.h>
#include <math.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <WiFiManager.h>
#include <SPIFFS.h>
#include <WebServer.h>
#include <time.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>

// ==================== 引脚定义 ====================
#define MQ2_PIN     34        // MQ-2 模拟输出（ADC1，仅输入）
#define PM25_PIN    35        // DC01-PM25 模拟输出（ADC1）
#define FLAME_PIN   27        // FC-01 数字输出（检测到火焰时低电平）
#define DHT_PIN     26        // DHT11 数据脚
#define DHT_TYPE    DHT11
#define BUZZER_PIN  25        // 蜂鸣器
#define LED_RED     33        // 红色火警灯
#define LED_YEL     32        // 黄色预警灯
#define RELAY_PIN   23        // 继电器：排风扇/联动

// ==================== OLED ====================
#define OLED_W 128
#define OLED_H 64
Adafruit_SSD1306 display(OLED_W, OLED_H, &Wire, -1);
DHT dht(DHT_PIN, DHT_TYPE);

// ==================== 巴法云配置 ====================
String uid = "19436a6750cb4431a189836b6d986179";
String device = "MSGBOX";
String ApiUrl = "http://apis.bemfa.com/vb/wechat/v1/wechatAlertJson";

const char* mqtt_server = "bemfa.com";
const int mqtt_port = 9501;
const char* mqtt_client_id = "19436a6750cb4431a189836b6d986179";
const char* mqtt_topic = "IoaAReikU004";

WiFiClient mqttNetClient;
WiFiClient httpNetClient;
PubSubClient mqttClient(mqttNetClient);
HTTPClient http;

// ==================== 固定 IP ====================
IPAddress staticIP(192, 168, 0, 151);
IPAddress gateway(192, 168, 0, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns1(192, 168, 0, 1);

// ==================== Web ====================
WebServer server(80);
const char* CSV_PATH = "/fire.csv";

// ==================== 阈值（可被 MSGROOM 动态覆盖） ====================
float alertTempThreshold = 35.0;      // ℃
int   alertSmokeThreshold = 1800;     // MQ-2 ADC 原始值
int   alertPm25Threshold = 150;       // PM2.5 阈值（按 DC01 标定后可调）
bool  flameAlertEnabled = true;       // 火焰传感器是否参与火警判定

const float DEFAULT_TEMP_THRESHOLD = 35.0;
const int   DEFAULT_SMOKE_THRESHOLD = 1800;
const int   DEFAULT_PM25_THRESHOLD = 150;
const bool  DEFAULT_FLAME_ENABLED = true;

// ==================== 采样周期 ====================
const unsigned long REPORT_PERIOD_MS = 30000;
const unsigned long SAMPLE_INTERVAL_MS = 1000;
unsigned long periodStartTime = 0;
unsigned long lastSampleTime = 0;

// ==================== 统计变量 ====================
int   smokeRaw = 0, smokeMax = 0, smokeMin = 4095;
int   pm25Raw = 0, pm25Max = 0, pm25Min = 4095;
float tempC = 0.0, tempMax = -99.0, tempMin = 999.0;
float humiPct = 0.0;
bool  flameDetected = false;
int   flameCount = 0;                 // 本周期火焰触发次数
int   warnCount = 0;                  // 本周期预警次数
int   fireCount = 0;                  // 本周期火警次数
bool  fireActive = false;             // 当前是否处于火警状态

// 全局累计
int   totalFireEvents = 0;
int   totalWarnEvents = 0;

// ==================== 微信冷却 ====================
unsigned long lastWechatPushTime = 0;
const unsigned long WECHAT_COOLDOWN_MS = 300000;

// ==================== SPIFFS ====================
void initSPIFFS() {
  if (!SPIFFS.begin(true)) { Serial.println("[SPIFFS] 挂载失败"); return; }
  if (!SPIFFS.exists(CSV_PATH)) {
    File f = SPIFFS.open(CSV_PATH, FILE_WRITE);
    if (f) {
      f.println("timestamp,temp_c,humi_pct,smoke_raw,pm25_raw,flame,warn_cnt,fire_cnt,fire_total,warn_total");
      f.close();
      Serial.println("[SPIFFS] CSV 已创建");
    }
  }
}

void appendCSV() {
  File f = SPIFFS.open(CSV_PATH, FILE_APPEND);
  if (!f) { Serial.println("[SPIFFS] 打开CSV失败"); return; }
  struct tm timeinfo;
  char timeStr[20];
  if (getLocalTime(&timeinfo)) {
    strftime(timeStr, sizeof(timeStr), "%Y-%m-%d %H:%M:%S", &timeinfo);
  } else {
    snprintf(timeStr, sizeof(timeStr), "boot_%lu", millis() / 1000);
  }
  f.printf("%s,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d\n",
           timeStr, tempC, humiPct, smokeRaw, pm25Raw,
           flameDetected ? 1 : 0, warnCount, fireCount,
           totalFireEvents, totalWarnEvents);
  f.close();
}

// ==================== Web 路由 ====================
void setupWebServer() {
  server.on("/download", []() {
    if (!SPIFFS.exists(CSV_PATH)) { server.send(404, "text/plain", "CSV not found"); return; }
    File f = SPIFFS.open(CSV_PATH, FILE_READ);
    server.streamFile(f, "text/csv");
    f.close();
  });
  server.on("/clear", []() {
    SPIFFS.remove(CSV_PATH);
    File f = SPIFFS.open(CSV_PATH, FILE_WRITE);
    if (f) {
      f.println("timestamp,temp_c,humi_pct,smoke_raw,pm25_raw,flame,warn_cnt,fire_cnt,fire_total,warn_total");
      f.close();
    }
    server.send(200, "text/plain", "CSV cleared. <a href='/download'>Download</a>");
  });
  server.on("/", []() {
    server.send(200, "text/html",
      "<h2>Fire Monitor</h2>"
      "<p><a href='/download'>Download CSV</a></p>"
      "<p><a href='/clear'>Clear CSV</a></p>");
  });
  server.begin();
  Serial.println("[Web] 服务器已启动");
}

// ==================== MQTT 回调：阈值下发 ====================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (String(topic) != "MSGROOM") return;
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();
  Serial.printf("[MSGROOM] 收到: '%s'\n", msg.c_str());

  if (msg.length() == 0) {
    alertTempThreshold = DEFAULT_TEMP_THRESHOLD;
    alertSmokeThreshold = DEFAULT_SMOKE_THRESHOLD;
    alertPm25Threshold = DEFAULT_PM25_THRESHOLD;
    flameAlertEnabled = DEFAULT_FLAME_ENABLED;
    Serial.println("[阈值] 已恢复默认");
    return;
  }

  // 逗号分隔，依次：温度,烟雾,PM2.5,火焰使能
  int idx[4] = {0, 0, 0, 0};
  int cnt = 0;
  String parts[4];
  int start = 0;
  for (int i = 0; i <= msg.length() && cnt < 4; i++) {
    if (i == msg.length() || msg[i] == ',') {
      parts[cnt++] = msg.substring(start, i);
      start = i + 1;
    }
  }

  if (cnt >= 1 && parts[0].length() > 0) {
    float v = parts[0].toFloat();
    if (v >= 20 && v <= 120) alertTempThreshold = v;
    else Serial.println("[阈值] 温度无效");
  }
  if (cnt >= 2 && parts[1].length() > 0) {
    int v = parts[1].toInt();
    if (v >= 100 && v <= 4000) alertSmokeThreshold = v;
    else Serial.println("[阈值] 烟雾无效");
  }
  if (cnt >= 3 && parts[2].length() > 0) {
    int v = parts[2].toInt();
    if (v >= 10 && v <= 1000) alertPm25Threshold = v;
    else Serial.println("[阈值] PM2.5无效");
  }
  if (cnt >= 4 && parts[3].length() > 0) {
    int v = parts[3].toInt();
    if (v == 0 || v == 1) flameAlertEnabled = (v == 1);
  }
  Serial.printf("[阈值] 温度>%.1f 烟雾>%d PM2.5>%d 火焰=%d\n",
                alertTempThreshold, alertSmokeThreshold,
                alertPm25Threshold, flameAlertEnabled ? 1 : 0);
}

// ==================== MQTT 重连 ====================
void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;
  Serial.print("[MQTT] 连接中...");
  if (mqttClient.connect(mqtt_client_id)) {
    Serial.println("已连接");
    mqttClient.subscribe("MSGROOM");
  } else {
    Serial.printf("失败 rc=%d\n", mqttClient.state());
  }
}

// ==================== 微信推送 ====================
void sendWechatAlert(String msg) {
  if (WiFi.status() != WL_CONNECTED) { Serial.println("[微信] WiFi未连接"); return; }
  String postData = "{\"uid\":\"" + uid + "\",\"device\":\"" + device + "\",\"message\":\"" + msg + "\"}";
  http.begin(httpNetClient, ApiUrl);
  http.addHeader("Content-Type", "application/json; charset=utf-8");
  http.setTimeout(10000);
  int code = http.POST(postData);
  Serial.printf("[微信] HTTP=%d\n", code);
  http.end();
}

// ==================== 传感器读取 ====================
void readSensors() {
  smokeRaw = analogRead(MQ2_PIN);
  pm25Raw  = analogRead(PM25_PIN);
  flameDetected = (digitalRead(FLAME_PIN) == LOW);   // FC-01 低电平有效

  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (!isnan(t)) tempC = t;
  if (!isnan(h)) humiPct = h;

  if (smokeRaw > smokeMax) smokeMax = smokeRaw;
  if (smokeRaw < smokeMin) smokeMin = smokeRaw;
  if (pm25Raw > pm25Max) pm25Max = pm25Raw;
  if (pm25Raw < pm25Min) pm25Min = pm25Raw;
  if (tempC > tempMax) tempMax = tempC;
  if (tempC < tempMin) tempMin = tempC;

  if (flameDetected) flameCount++;
}

// ==================== 报警判定与联动 ====================
void evaluateAlarm() {
  bool tempExceed  = (tempC > alertTempThreshold);
  bool smokeExceed = (smokeRaw > alertSmokeThreshold);
  bool pm25Exceed  = (pm25Raw > alertPm25Threshold);
  bool flameNow    = flameAlertEnabled && flameDetected;

  int abnormalCount = (tempExceed ? 1 : 0) + (smokeExceed ? 1 : 0) +
                      (pm25Exceed ? 1 : 0) + (flameNow ? 1 : 0);

  // 火警：火焰触发，或两项及以上同时超限
  bool fireNow = flameNow || (abnormalCount >= 2);
  // 预警：单项超限
  bool warnNow = (!fireNow && abnormalCount >= 1);

  if (fireNow) {
    fireCount++;
    totalFireEvents++;
    fireActive = true;
    digitalWrite(BUZZER_PIN, HIGH);
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_YEL, LOW);
    digitalWrite(RELAY_PIN, HIGH);          // 启动排风/联动
  } else if (warnNow) {
    warnCount++;
    totalWarnEvents++;
    fireActive = false;
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_YEL, HIGH);
    digitalWrite(RELAY_PIN, LOW);
  } else {
    fireActive = false;
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_YEL, LOW);
    digitalWrite(RELAY_PIN, LOW);
  }
}

// ==================== OLED 显示 ====================
void updateOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("T:"); display.print(tempC, 1); display.print("C H:"); display.print(humiPct, 0); display.print("%");
  display.setCursor(0, 12);
  display.print("Smoke:"); display.print(smokeRaw);
  display.setCursor(0, 24);
  display.print("PM2.5:"); display.print(pm25Raw);
  display.setCursor(0, 36);
  display.print("Flame:"); display.print(flameDetected ? "YES" : "NO");
  display.setCursor(0, 48);
  if (fireActive) display.print("!! FIRE ALARM !!");
  else if (warnCount > 0) display.print("WARNING");
  else display.print("NORMAL");
  display.display();
}

// ==================== MQTT 发布 ====================
void publishMqtt() {
  if (!mqttClient.connected()) return;
  // 格式：#温度#湿度#烟雾#PM25#火焰#预警#火警#累计火警#累计预警#温度阈值#烟雾阈值#PM25阈值#火焰使能#
  String data = "#" + String(tempC, 1) + "#" + String(humiPct, 1) + "#" +
                String(smokeRaw) + "#" + String(pm25Raw) + "#" +
                String(flameDetected ? 1 : 0) + "#" +
                String(warnCount) + "#" + String(fireCount) + "#" +
                String(totalFireEvents) + "#" + String(totalWarnEvents) + "#" +
                String(alertTempThreshold, 1) + "#" +
                String(alertSmokeThreshold) + "#" +
                String(alertPm25Threshold) + "#" +
                String(flameAlertEnabled ? 1 : 0) + "#";
  mqttClient.publish(mqtt_topic, data.c_str());
  Serial.printf("[MQTT] 发布: %s\n", data.c_str());
}

// ==================== 30秒汇总 ====================
void printAndResetPeriod() {
  Serial.println("---------- 30秒汇总 ----------");
  Serial.printf("[环境] T=%.1fC(%.1f~%.1f) H=%.1f%%\n", tempC, tempMin, tempMax, humiPct);
  Serial.printf("[烟雾] 当前=%d 最大=%d 最小=%d\n", smokeRaw, smokeMax, smokeMin);
  Serial.printf("[PM2.5] 当前=%d 最大=%d 最小=%d\n", pm25Raw, pm25Max, pm25Min);
  Serial.printf("[火焰] 触发次数=%d\n", flameCount);
  Serial.printf("[统计] 预警=%d 火警=%d 累计火警=%d\n", warnCount, fireCount, totalFireEvents);

  appendCSV();
  publishMqtt();

  bool cooldown = (millis() - lastWechatPushTime < WECHAT_COOLDOWN_MS);
  if ((fireCount > 0 || warnCount > 0) && !cooldown) {
    String msg = fireCount > 0
      ? "🔥火警: T=" + String(tempC, 1) + "C 烟雾=" + String(smokeRaw) +
        " PM2.5=" + String(pm25Raw) + " 火焰=" + String(flameDetected ? 1 : 0)
      : "⚠️预警: T=" + String(tempC, 1) + "C 烟雾=" + String(smokeRaw);
    sendWechatAlert(msg);
    lastWechatPushTime = millis();
    Serial.println("[微信] 已推送，进入冷却");
  } else if ((fireCount > 0 || warnCount > 0) && cooldown) {
    Serial.println("[微信] 冷却中，跳过");
  }

  // 周期统计清零（累计量不清）
  smokeMax = 0; smokeMin = 4095;
  pm25Max = 0;  pm25Min = 4095;
  tempMax = -99.0; tempMin = 999.0;
  flameCount = 0; warnCount = 0; fireCount = 0;
}

// ==================== 串口指令 ====================
void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd == "STATUS") {
    Serial.printf("WiFi=%d MQTT=%d IP=%s\n", WiFi.status(),
                  mqttClient.connected(), WiFi.localIP().toString().c_str());
  } else if (cmd == "RESET") {
    totalFireEvents = 0; totalWarnEvents = 0;
    lastWechatPushTime = 0;
    Serial.println("[RESET] 已重置");
  } else if (cmd == "TESTMSG") {
    sendWechatAlert("消防测试消息");
  } else if (cmd == "TESTMQTT") {
    publishMqtt();
  } else if (cmd == "FORMAT") {
    SPIFFS.remove(CSV_PATH); initSPIFFS();
    Serial.println("[SPIFFS] CSV已格式化");
  } else if (cmd == "RESETWIFI") {
    WiFiManager wm; wm.resetSettings();
    delay(1000); ESP.restart();
  }
}

// ==================== setup ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n===== Fire Monitor Boot =====");

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_YEL, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(FLAME_PIN, INPUT_PULLUP);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_RED, LOW);
  digitalWrite(LED_YEL, LOW);
  digitalWrite(RELAY_PIN, LOW);

  Wire.begin();
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("[OLED] 初始化失败");
  } else {
    display.clearDisplay(); display.display();
  }
  dht.begin();

  // WiFiManager 配网 + 固定 IP
  WiFiManager wm;
  wm.setConfigPortalTimeout(180);
  wm.setSTAStaticIPConfig(staticIP, gateway, subnet);
  if (!wm.autoConnect("FireMonitor-AP")) {
    Serial.println("[WiFi] 配网失败，重启");
    ESP.restart();
  }
  WiFi.config(staticIP, gateway, subnet, dns1);
  Serial.print("[WiFi] IP: "); Serial.println(WiFi.localIP());

  configTime(8 * 3600, 0, "ntp.aliyun.com", "pool.ntp.org");
  struct tm timeinfo;
  int retry = 0;
  while (!getLocalTime(&timeinfo) && retry < 20) { delay(500); retry++; }
  Serial.println(retry >= 20 ? "[NTP] 失败" : "[NTP] 成功");

  initSPIFFS();
  setupWebServer();

  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);

  periodStartTime = millis();
  lastSampleTime = millis();
  Serial.println("[系统] 就绪");
}

// ==================== loop ====================
void loop() {
  server.handleClient();

  if (WiFi.status() == WL_CONNECTED && !mqttClient.connected()) {
    static unsigned long lastRetry = 0;
    if (millis() - lastRetry > 5000) { lastRetry = millis(); reconnectMQTT(); }
  }
  if (mqttClient.connected()) mqttClient.loop();

  handleSerial();

  unsigned long now = millis();
  if (now - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = now;
    readSensors();
    evaluateAlarm();
    updateOLED();
  }

  if (now - periodStartTime >= REPORT_PERIOD_MS) {
    periodStartTime = now;
    printAndResetPeriod();
  }

  delay(10);
}
