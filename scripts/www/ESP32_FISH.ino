#include <HX711.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>

#define HX711_DT 19
#define HX711_SCK 18

const char* ssid = "ESP32_Scale";
const char* password = "12345678";

HX711 scale;
AsyncWebServer server(80);
AsyncEventSource events("/events");
Preferences prefs;

// CORS 中间件：放在全局，供所有路由使用
static AsyncCorsMiddleware cors;

float calibrationFactor = 420.0;
float currentWeight = 0.0;

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset='UTF-8'>
<meta name='viewport' content='width=device-width, initial-scale=1.0'>
<title>ESP32 称重</title>
<style>
body{font-family:Arial;text-align:center;margin:20px;background:#f0f0f0;}
.card{background:white;border-radius:10px;padding:20px;margin:15px auto;max-width:400px;box-shadow:0 2px 5px rgba(0,0,0,0.1);}
.weight{font-size:48px;color:#2196F3;font-weight:bold;}
button{background:#4CAF50;color:white;border:none;padding:12px 24px;margin:5px;border-radius:5px;font-size:16px;cursor:pointer;}
button:hover{background:#45a049;}
input{padding:8px;font-size:16px;width:120px;border:1px solid #ccc;border-radius:5px;}
.live{color:#4CAF50;font-size:12px;}
</style></head><body>
<div class='card'><h2>实时重量 <span class='live' id='status'>●</span></h2>
<div class='weight' id='weight'>-- g</div></div>
<div class='card'><h3>操作</h3>
<button onclick='tare()'>去皮 (归零)</button></div>
<div class='card'><h3>校准</h3>
<p>当前系数: <span id='calVal'>%CAL%</span></p>
<input type='number' id='calInput' step='0.1' value='%CAL%'>
<button onclick='saveCal()'>保存校准系数</button></div>
<script>
const src = new EventSource('/events');
src.addEventListener('weight', function(e) {
  document.getElementById('weight').innerText = parseFloat(e.data).toFixed(1) + ' g';
  document.getElementById('status').style.color = '#4CAF50';
});
src.onopen = function() { document.getElementById('status').style.color = '#4CAF50'; };
src.onerror = function() { document.getElementById('status').style.color = '#f44336'; };
function tare() { fetch('/tare').then(() => alert('已去皮')); }
function saveCal() {
  var v = document.getElementById('calInput').value;
  fetch('/setcal?value=' + v).then(r => r.text()).then(t => {
    document.getElementById('calVal').innerText = t;
    alert('校准系数已保存');
  });
}
</script></body></html>
)rawliteral";

void setup() {
  Serial.begin(115200);

  prefs.begin("scale", true);
  calibrationFactor = prefs.getFloat("calFactor", 420.0);
  prefs.end();
  Serial.print("校准系数: ");
  Serial.println(calibrationFactor);

  scale.begin(HX711_DT, HX711_SCK);
  delay(500);
  scale.set_scale(calibrationFactor);
  scale.tare();

  WiFi.softAP(ssid, password);
  Serial.print("热点 IP: ");
  Serial.println(WiFi.softAPIP());

  // ===== CORS 中间件配置 =====
  // 允许任意来源（本地 file:// 页面 Origin 为 "null"，通配符 * 可覆盖）
  cors.setOrigin("*");
  cors.setMethods("GET, POST, OPTIONS");
  cors.setHeaders("Content-Type");
  cors.setMaxAge(86400);
  server.addMiddleware(&cors);
  // ===========================

  events.onConnect([](AsyncEventSourceClient *client) {
    client->send("connected", NULL, millis(), 1000);
  });
  server.addHandler(&events);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    String html = FPSTR(index_html);
    html.replace("%CAL%", String(calibrationFactor, 2));
    request->send(200, "text/html", html);
  });

  server.on("/tare", HTTP_GET, [](AsyncWebServerRequest *request) {
    scale.tare();
    request->send(200, "text/plain", "OK");
  });

  server.on("/setcal", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (request->hasParam("value")) {
      float newCal = request->getParam("value")->value().toFloat();
      if (newCal != 0) {
        calibrationFactor = newCal;
        scale.set_scale(calibrationFactor);
        prefs.begin("scale", false);
        prefs.putFloat("calFactor", calibrationFactor);
        prefs.end();
      }
    }
    request->send(200, "text/plain", String(calibrationFactor, 2));
  });

  server.begin();
}

void loop() {
  static unsigned long lastRead = 0;
  if (millis() - lastRead > 100) {
    lastRead = millis();
    if (scale.is_ready()) {
      currentWeight = scale.get_units(3);
      if (currentWeight < 0.05 && currentWeight > -0.05) currentWeight = 0;
      events.send(String(currentWeight, 1).c_str(), "weight", millis());
    }
  }
}