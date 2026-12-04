#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include "esp_wifi.h"
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

extern "C" {
  #include "opendroneid.h"
}

WebServer server(80);
BLEScan* pBLEScan;
ODID_UAS_Data uasData;

// Danh sách kênh quét (2.4GHz và 5.8GHz)
const uint8_t scanChannels[] = {1, 6, 11, 36, 40, 44, 48, 149, 153, 157, 161, 165};
const int numChannels = sizeof(scanChannels) / sizeof(scanChannels[0]);
int currentChannelIndex = 0;

// Cấu trúc lưu danh sách Drone phát hiện được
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

// 1. Callback bắt gói tin Wi-Fi (2.4GHz & 5.8GHz)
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

      if (tagId == 0xDD && tagLen >= 6 &&
          payload[pos + 2] == 0xFA && payload[pos + 3] == 0x0B && 
          payload[pos + 4] == 0xBC && payload[pos + 5] == 0x0D) {
        
        memset(&uasData, 0, sizeof(ODID_UAS_Data));
        if (odid_message_process_pack(&uasData, (uint8_t*)(&payload[pos + 7]), tagLen - 5) == 0) {
          if (uasData.LocationValid) {
            String droneId = uasData.BasicIDValid[0] ? String(uasData.BasicID[0].UASID) : "WIFI-UAV";
            updateDrone(droneId, uasData.Location.Latitude, uasData.Location.Longitude, 
                        uasData.Location.Height, pkt->rx_ctrl.rssi, "Wi-Fi");
          }
        }
        break;
      }
      pos += 2 + tagLen;
    }
  }
}

// 2. Callback bắt gói tin Bluetooth BLE
class MyAdvertisedDeviceCallbacks: public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    if (advertisedDevice.haveServiceData()) {
      BLEUUID odidUUID((uint16_t)0xFFFA);
      if (advertisedDevice.isAdvertisingService(odidUUID)) {
        String rawStr = advertisedDevice.getServiceData(odidUUID);
        if (rawStr.length() >= 26) {
          memset(&uasData, 0, sizeof(ODID_UAS_Data));
          decodeOpenDroneIDMessage(&uasData, (uint8_t*)(rawStr.c_str() + 1));
          if (uasData.LocationValid) {
            String droneId = uasData.BasicIDValid[0] ? String(uasData.BasicID[0].UASID) : advertisedDevice.getAddress().toString().c_str();
            updateDrone(droneId, uasData.Location.Latitude, uasData.Location.Longitude, 
                        uasData.Location.Height, advertisedDevice.getRSSI(), "BLE");
          }
        }
      }
    }
  }
};

// 3. Giao diện Web Bản đồ kết hợp Radar
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>ESP32-C5 Single-Chip Radar</title>
  <link rel="stylesheet" href="https://unpkg.com" />
  <script src="https://unpkg.com"></script>
  <style>
    body { margin: 0; background: #0b110e; color: #00ff66; font-family: monospace; display: flex; flex-direction: column; height: 100vh; }
    #header { padding: 10px; background: #071911; border-bottom: 1px solid #00ff66; display: flex; justify-content: space-between; font-size: 13px; }
    #map-container { position: relative; flex: 1; background: radial-gradient(circle, #0d2b1d 0%, #050f0a 100%); overflow: hidden; }
    #map { width: 100%; height: 100%; z-index: 1; opacity: 0.85; }
    #radar-overlay { position: absolute; top: 50%; left: 50%; transform: translate(-50%, -50%); width: 300px; height: 300px; border: 2px solid rgba(0, 255, 102, 0.5); border-radius: 50%; pointer-events: none; z-index: 500; }
    #radar-overlay::before { content: ''; position: absolute; top: 25%; left: 25%; width: 50%; height: 50%; border: 1px dashed rgba(0, 255, 102, 0.4); border-radius: 50%; }
    #panel { height: 150px; overflow-y: auto; background: #071911; border-top: 1px solid #00ff66; padding: 8px; font-size: 12px; }
    .drone-card { background: #0f291e; border-left: 3px solid #ff3333; padding: 6px 8px; margin-bottom: 6px; }
  </style>
</head>
<body>
  <div id="header">
    <b>RADAR ESP32-C5</b>
    <span id="gps-stat">Đang định vị...</span>
  </div>
  <div id="map-container">
    <div id="map"></div>
    <div id="radar-overlay"></div>
  </div>
  <div id="panel">Đang quét 2.4GHz & 5.8GHz...</div>

<script>
  let myLat = 21.5942, myLon = 105.8482;
  let map = null, userMarker = null, droneMarkers = {};

  if (typeof L !== 'undefined') {
    map = L.map('map', { zoomControl: false }).setView([myLat, myLon], 15);
    L.tileLayer('https://{s}://{z}/{x}/{y}{r}.png', { maxZoom: 19 }).addTo(map);
    userMarker = L.circleMarker([myLat, myLon], { color: '#00ff66', radius: 6 }).addTo(map);
  }

  if (navigator.geolocation) {
    navigator.geolocation.watchPosition(pos => {
      myLat = pos.coords.latitude;
      myLon = pos.coords.longitude;
      document.getElementById('gps-stat').innerText = `${myLat.toFixed(4)}, ${myLon.toFixed(4)}`;
      if (map && userMarker) { userMarker.setLatLng([myLat, myLon]); map.panTo([myLat, myLon]); }
    });
  }

  function getDistance(lat1, lon1, lat2, lon2) {
    const R = 6371e3;
    const p1 = lat1 * Math.PI/180, p2 = lat2 * Math.PI/180;
    const dp = (lat2-lat1) * Math.PI/180, dl = (lon2-lon1) * Math.PI/180;
    const a = Math.sin(dp/2)**2 + Math.cos(p1)*Math.cos(p2)*Math.sin(dl/2)**2;
    return Math.round(R * 2 * Math.atan2(Math.sqrt(a), Math.sqrt(1-a)));
  }

  setInterval(() => {
    fetch('/api/targets').then(r => r.json()).then(list => {
      let html = list.length === 0 ? '<div style="color:#5c8a72">Không có mục tiêu trong vùng quét.</div>' : '';
      let activeIds = [];

      list.forEach(d => {
        activeIds.push(d.id);
        let dist = getDistance(myLat, myLon, d.lat, d.lon);
        html += `<div class="drone-card"><b>[${d.id}]</b> (${d.proto}) | Cách: <b>${dist}m</b> | Cao: <b>${d.alt}m</b> | ${d.rssi}dBm</div>`;

        if (map) {
          if (droneMarkers[d.id]) {
            droneMarkers[d.id].setLatLng([d.lat, d.lon]);
          } else {
            droneMarkers[d.id] = L.circleMarker([d.lat, d.lon], {
              color: '#ff3333', fillColor: '#ff0000', fillOpacity: 0.8, radius: 8
            }).addTo(map).bindTooltip(d.id, { permanent: true, direction: 'right' });
          }
        }
      });

      if (map) {
        for (let id in droneMarkers) {
          if (!activeIds.includes(id)) { map.removeLayer(droneMarkers[id]); delete droneMarkers[id]; }
        }
      }
      document.getElementById('panel').innerHTML = html;
    }).catch(() => {});
  }, 1200);
</script>
</body>
</html>
)rawliteral";

void handleApiTargets() {
  StaticJsonDocument<2048> doc;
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

  // Chạy song song AP (phát Wi-Fi cho điện thoại ở kênh 6) và STA (quét gói tin)
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("Drone-Radar-C5", "12345678", 6); // Khóa cố định AP ở kênh 6

  esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&wifiSnifferCallback);

  server.on("/", []() { server.send(200, "text/html", index_html); });
  server.on("/api/targets", handleApiTargets);
  server.begin();

  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  pBLEScan->setActiveScan(false);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
}

void loop() {
  unsigned long now = millis();
  // Chia chu kỳ 1000ms làm 2 pha để không làm rớt Wi-Fi điện thoại:
  // Pha 1 (0 - 500ms): Nhảy kênh quét Wi-Fi 2.4G và 5.8G
  // Pha 2 (500 - 1000ms): Quay về kênh 6 phục vụ Web Server & quét BLE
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
      pBLEScan->start(1, false);
      pBLEScan->clearResults();
    }
  }
}
