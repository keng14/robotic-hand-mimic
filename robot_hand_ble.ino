/* Robotic Hand Mimic: รับท่ามือจากเว็บผ่าน Bluetooth แล้วขับเซอร์โว 5 ตัว
   บอร์ด: ESP32 รุ่นที่มี BLE (ผังขาด้านล่างสำหรับ ESP32 DevKit รุ่นแรก)
   ไลบรารี: ESP32Servo (ติดตั้งจาก Library Manager), BLE มากับ ESP32 core แล้ว

   ต่อสาย
   - สัญญาณเซอร์โว โป้ง ชี้ กลาง นาง ก้อย -> GPIO 13 14 25 26 27
   - ไฟเซอร์โวใช้แหล่งจ่าย 5V 5A แยกต่างหาก ผ่านฟิวส์ 5A และปุ่มตัดไฟ
   - บอร์ดใช้ไฟจาก USB เท่านั้น ห้ามต่อ 5V ของเซอร์โวเข้าขาใดของบอร์ด
   - ต่อ GND ของแหล่งจ่ายกับ GND ของ ESP32 เข้าด้วยกัน

   ข้อมูลที่รับ: 5 ไบต์ โป้ง->ก้อย ค่า 0 (เหยียด) ถึง 100 (งอสุด)
   ใครอยู่ในระยะบลูทูธก็เชื่อมต่อได้ ไม่มีรหัสผ่าน */
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <ESP32Servo.h>

const int PINS[5] = {13, 14, 25, 26, 27};

// โป้ง ชี้ กลาง นาง ก้อย (ไมโครวินาที)
// โป้งกับชี้ดึงเอ็นทางซ้ายของรอก อีกสามนิ้วทางขวา จึงหมุนกลับทางกัน
// ใส่รอกขณะเซอร์โวค้างที่ OPEN_US แล้วขยับ CLOSED_US ออกห่างครั้งละ 50
// หยุดเมื่อนิ้วกำสุดหรือเซอร์โวเริ่มคราง แล้วถอยกลับ 50  ถ้านิ้วไหนหมุนกลับทาง ให้สลับค่าของนิ้วนั้นก่อนใส่รอก
const int OPEN_US[5]   = {700, 700, 2300, 2300, 2300};
const int CLOSED_US[5] = {1000, 1000, 2000, 2000, 2000};

const int STEP_US = 25;                 // ขยับสูงสุดต่อ 20 ms กันกระชากและไฟตก
const unsigned long TIMEOUT_MS = 2000;  // ไม่ได้รับข้อมูลนานเท่านี้ให้แบมือ

Servo servos[5];
int positionUs[5];
volatile uint8_t targetPct[5] = {0, 0, 0, 0, 0};
volatile unsigned long lastPacket = 0;

class HandWrite : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    if (c->getLength() != 5) return;
    const uint8_t *d = c->getData();
    for (int i = 0; i < 5; i++) targetPct[i] = d[i] > 100 ? 100 : d[i];
    lastPacket = millis();
  }
};
class Link : public BLEServerCallbacks {
  void onDisconnect(BLEServer *) override { BLEDevice::startAdvertising(); }
};

void setup() {
  for (int i = 0; i < 5; i++) {
    servos[i].setPeriodHertz(50);
    positionUs[i] = OPEN_US[i];
    servos[i].attach(PINS[i], 500, 2500);
    servos[i].writeMicroseconds(positionUs[i]);
  }
  const char *SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
  BLEDevice::init("RobotHand");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new Link());
  BLEService *service = server->createService(SERVICE);
  service->createCharacteristic("6e400002-b5a3-f393-e0a9-e50e24dcca9e",
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR)->setCallbacks(new HandWrite());
  service->start();
  BLEDevice::getAdvertising()->addServiceUUID(SERVICE);
  BLEDevice::startAdvertising();
}

void loop() {
  bool lost = millis() - lastPacket > TIMEOUT_MS;
  for (int i = 0; i < 5; i++) {
    int pct = lost ? 0 : targetPct[i];
    int goal = OPEN_US[i] + (CLOSED_US[i] - OPEN_US[i]) * pct / 100;
    positionUs[i] += constrain(goal - positionUs[i], -STEP_US, STEP_US);
    servos[i].writeMicroseconds(positionUs[i]);
  }
  delay(20);
}
