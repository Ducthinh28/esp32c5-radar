#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include "esp_wifi.h"
#include <NimBLEDevice.h>

WebServer server(80);
NimBLEScan* pBLEScan;

const uint8_t scanChannels[] = {1, 6, 11, 36, 40, 44, 48, 149, 153, 157, 161, 165};
const int numChannels = sizeof(scanChannels) / sizeof(scanChannels[0]);
int currentChannelIndex = 0;

struct DroneTarget {
  String id;
  double lat;
  double lon;
  float alt;
  int rssi;
  String proto;
  unsigned long lastSeen;
};

#define MAX_DRONES 12
DroneTarget drones[MAX_DRONES];

void updateDrone(String id, double lat, double lon, float alt, int rssi, String proto) {
  if (lat == 0.0 && lon == 0.0) return;
  if (id == "") id = "UAV-" + String((uint32_t)(abs(lat * 10000)), HEX);
  int slot = -1;
  for (int i = 0; i < MAX_DRONES; i++) {
    if (drones[i].id == id) {
      drones[i] = {id, lat, lon, alt, rssi, proto, millis()};
      return;
    }
    if (slot == -1 && (drones[i].id == "" || millis() - drones[i].lastSeen > 20000)) {
      slot = i;
    }
  }
  if (slot != -1) {
    drones[slot] = {id, lat, lon, alt, rssi, proto, millis()};
  }
}

// Bộ giải mã trực tiếp chuẩn ASTM F3411 (25 byte mỗi bản tin)
void parseASTMMessage(const uint8_t* data, int len, int rssi, String proto) {
  static String lastId = "";
  double lat = 0.0, lon = 0.0;
  float alt = 0.0;
  bool hasLoc = false;

  // Duyệt qua từng khối bản tin 25 byte (hỗ trợ cả Single Message và Message Pack)
  for (int offset = 0; offset + 25 <= len; offset += 25) {
    const uint8_t* msg = data + offset;
    uint8_t msgType = (msg[0] >> 4) & 0x0F;

    if (msgType == 0x0) { // Basic ID Message (Lấy số sê-ri / ID Drone)
      char idBuf[21] = {0};
      memcpy(idBuf, msg + 2, 20);
      String parsedId = String(idBuf);
      parsedId.trim();
      if (parsedId.length() > 0) lastId = parsedId;
    } 
    else if (msgType == 0x1) { // Location / Vector Message (Lấy GPS & Độ cao)
      int32_t rawLat = (int32_t)(msg[5] | (msg[6] << 8) | (msg[7] << 16) | (msg[8] << 24));
      int32_t rawLon = (int32_t)(msg[9] | (msg[10] << 8) | (msg[11] << 16) | (msg[12] << 24));
      uint16_t rawAlt = (uint16_t)(msg[17] | (msg[18] << 8)); // Height AGL

      lat = rawLat / 10000000.0;
      lon = rawLon / 10000000.0;
      alt = (rawAlt * 0.5f) - 1000.0f;
      if (lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0) {
        hasLoc = true;
      }
    }
  }

  if (hasLoc) {
    updateDrone(lastId, lat, lon, alt, rssi, proto);
  }
}

void wifiSnifferCallback(void* buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t* pkt = (wifi_promiscuous_pkt_t*)buf;
  const uint8_t* payload = pkt->payload;
  int len = pkt->rx_ctrl.sig_len;

  if (len > 36 && payload[0] == 0x80) {
    int pos = 36;
    while (pos < len - 2) {
      uint8_t tagId = payload[pos];
      uint8_t tagLen = payload[pos + 1];
      if (pos + 2 + tagLen > len) break;

      if (tagId == 0xDD && tagLen >= 30 &&
          payload[pos + 2] == 0xFA && payload[pos + 3] == 0x0B && 
          payload[pos + 4] == 0xBC && payload[pos + 5] == 0x0D) {
        
        // Nếu là Message Pack (0xF) thì bỏ qua 3 byte header pack, nếu là bản tin đơn thì bỏ qua 1 byte counter
        const uint8_t* odidStart = &payload[pos + 7];
        int odidLen = tagLen - 5;
        if (((odidStart[0] >> 4) & 0x0F) == 0xF && odidLen > 3) {
          odidStart += 3;
          odidLen -= 3;
        }
        parseASTMMessage(odidStart, odidLen, pkt->rx_ctrl.rssi, "Wi-Fi");
        break;
      }
      pos += 2 + tagLen;
    }
  }
}

class MyScanCallbacks: public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
    NimBLEUUID odidUUID((uint16_t)0xFFFA);
    if (advertisedDevice->haveServiceData() && advertisedDevice->getServiceDataUUID() == odidUUID) {
      std::string rawStr = advertisedDevice->getServiceData(odidUUID);
      if (rawStr.length() >= 26) {
        parseASTMMessage((const uint8_t*)(rawStr.data() + 1), rawStr.length() - 1, advertisedDevice->getRSSI(), "BLE");
      }
    }
  }
};

void handleRoot() {
  String html = "<!DOCTYPE html><html><head><meta charset='UTF-8'>";
  html += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  html += "<title>ESP32-C5 Radar</title>";
  html += "<link rel='stylesheet' href='https://unpkg.com>";
  html += "<script src='https://unpkg.com'></script>";
  html += "<style>body{margin:0;background:#0b110e;color:#0f6;font-family:monospace;display:flex;flex-direction:column;height:100vh}";
  html += "#hd{padding:10px;background:#071911;border-bottom:1px solid #0f6;display:flex;justify-content:space-between}";
  html += "#mc{position:relative;flex:1;background:#050f0a;overflow:hidden}#map{width:100%;height:100%;z-index:1}";
  html += "#ro{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);width:280px;height:280px;border:2px solid rgba(0,255,102,0.5);border-radius:50%;pointer-events:none;z-index:500}";
  html += "#pn{height:150px;overflow-y:auto;background:#071911;border-top:1px solid #0f6;padding:8px;font-size:12px}";
  html += ".cd{background:#0f291e;border-left:3px solid #f33;padding:6px;margin-bottom:6px}</style></head><body>";
  html += "<div id='hd'><b>RADAR ESP32-C5</b><span id='gs'>Dinh vi...</span></div>";
  html += "<div id='mc'><div id='map'></div><div id='ro'></div></div>";
  html += "<div id='pn'>Dang quet 2.4G & 5.8G...</div><script>";
  html += "let mLat=21.5942,mLon=105.8482,map=null,uM=null,dM={};";
  html += "if(typeof L!=='undefined'){map=L.map('map',{zoomControl:false}).setView([mLat,mLon],15);";
  html += "L.tileLayer('https://{s}about:sanitized{z}/{x}/{y}{r}.png',{maxZoom:19}).addTo(map);";
  html += "uM=L.circleMarker([mLat,mLon],{color:'#0f6',radius:6}).addTo(map);}";
  html += "if(navigator.geolocation){navigator.geolocation.watchPosition(p=>{mLat=p.coords.latitude;mLon=p.coords.longitude;";
  html += "document.getElementById('gs').innerText=mLat.toFixed(4)+','+mLon.toFixed(4);";
  html += "if(map&&uM){uM.setLatLng([mLat,mLon]);map.panTo([mLat,mLon]);}});}";
  html += "function dist(a,b,c,d){const R=6371e3,p1=a*Math.PI/180,p2=c*Math.PI/180,dp=(c-a)*Math.PI/180,dl=(d-b)*Math.PI/180;";
  html += "const x=Math.sin(dp/2)**2+Math.cos(p1)*Math.cos(p2)*Math.sin(dl/2)**2;return Math.round(R*2*Math.atan2(Math.sqrt(x),Math.sqrt(1-x)));}";
  html += "setInterval(()=>{fetch('/api/targets').then(r=>r.json()).then(l=>{let h=l.length==0?'Khong co muc tieu':'',ids=[];";
  html += "l.forEach(d=>{ids.push(d.id);let dt=dist(mLat,mLon,d.lat,d.lon);";
  html += "h+='<div class=\"cd\"><b>['+d.id+']</b> ('+d.proto+') | Cach: <b>'+dt+'m</b> | Cao: <b>'+d.alt+'m</b> | '+d.rssi+'dBm</div>';";
  html += "if(map){if(dM[d.id])dM[d.id].setLatLng([d.lat,d.lon]);else dM[d.id]=L.circleMarker([d.lat,d.lon],{color:'#f33',fillColor:'#f00',fillOpacity:0.8,radius:8}).addTo(map);}});";
  html += "if(map)for(let k in dM)if(!ids.includes(k)){map.removeLayer(dM[k]);delete dM[k];}";
  html += "document.getElementById('pn').innerHTML=h;}).catch(()=>{});},1200);</script></body></html>";
  server.send(200, "text/html", html);
}

void handleApiTargets() {
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < MAX_DRONES; i++) {
    if (drones[i].id != "" && (millis() - drones[i].lastSeen <= 20000)) {
      JsonObject o = arr.createNestedObject();
      o["id"] = drones[i].id;
      o["lat"] = drones[i].lat;
      o["lon"] = drones[i].lon;
      o["alt"] = drones[i].alt;
      o["rssi"] = drones[i].rssi;
      o["proto"] = drones[i].proto;
    }
  }
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("Drone-Radar-C5", "12345678", 6);

  esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&wifiSnifferCallback);

  server.on("/", handleRoot);
  server.on("/api/targets", handleApiTargets);
  server.begin();

  NimBLEDevice::init("");
  pBLEScan = NimBLEDevice::getScan();
  pBLEScan->setScanCallbacks(new MyScanCallbacks());
  pBLEScan->setActiveScan(false);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
}

void loop() {
  unsigned long now = millis();
  if (now % 1000 < 500) {
    static unsigned long lastHop = 0;
    if (now - lastHop >= 80) {
      lastHop = now;
      esp_wifi_set_channel(scanChannels[currentChannelIndex], WIFI_SECOND_CHAN_NONE);
      currentChannelIndex = (currentChannelIndex + 1) % numChannels;
    }
  } else {
    esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);
    server.handleClient();

    static unsigned long lastBle = 0;
    if (now - lastBle > 2000) {
      lastBle = now;
      pBLEScan->start(1000, false);
    }
  }
}
