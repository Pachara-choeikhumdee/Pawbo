# Pawbo V1 — Round Eyes + Alarm

โปรเจกต์ Arduino IDE แบบแยกโฟลเดอร์นี้รวมเฟิร์มแวร์ Pawbo V1 ทั้งชุด: Wi-Fi setup portal, MQTT/web control, Servo/PCA9685, จอ TFT สองจอ, ตากลมเคลื่อนไหว, นาฬิกา และนาฬิกาปลุก

## เปิดใน Arduino IDE

เปิดไฟล์ `PawboV1RoundEyesAlarm.ino` ในโฟลเดอร์นี้โดยตรง ชื่อไฟล์หลักตรงกับชื่อโฟลเดอร์แล้ว และไฟล์ `.cpp` / `.h` ของ V1 อยู่ข้างกันเพื่อให้ IDE รวบรวมเป็นสเก็ตช์เดียว

ใช้ ESP32 Arduino core **3.3.10** และติดตั้ง **Adafruit GFX**, **Adafruit ST7735 and ST7789**, **Adafruit PWM Servo Driver**, **ArduinoJson v7** และ **DFRobotDFPlayerMini** ส่วน QR setup ใช้ `qrcode.h` / ESP QR component ตามที่เฟิร์มแวร์เรียก

ก่อนอัปโหลด ตรวจค่าบัญชี MQTT ใน `MqttCredentials.h` และใบรับรองใน `BrokerCA.h` ให้ตรงกับ broker ของคุณ หากมี `MqttCredentials.local.h` ให้เก็บไว้ในโฟลเดอร์นี้ด้วย ไฟล์นี้ใช้แทนค่าบัญชีหลักและไม่รวมในชุดที่คัดลอกมา

เลือกบอร์ด ESP32 และพอร์ตให้ถูกต้อง เปิด Serial Monitor ที่ **115200 baud** อัปโหลดแล้วตั้ง Wi-Fi ผ่าน AP `Pawbo-…` และหน้า `http://192.168.4.1/` จากนั้นเปิด `web/index.html` บนอุปกรณ์ที่ต่ออินเทอร์เน็ตเพื่อใช้แผงควบคุม MQTT

## ตาและนาฬิกาปลุก

- Touch 1 (`OUT → GPIO35`) แตะเพื่อวนแบบตา ปกติ → ตาหวาน → ตาโกรธ → ร้องไห้ → เศร้า
- Touch 2 (`OUT → GPIO34`) แตะเพื่อวนหน้า ตา → นาฬิกา → ตั้งปลุก
- ในหน้าตั้งปลุก แตะ Touch 2 ค้างเพื่อเข้าโหมดแก้ไขหรือบันทึก แตะสั้นเพื่อเลือกช่องขณะแก้ไข และใช้ปุ่มซ้าย/ขวาปรับค่า
- ขณะปลุกดัง แตะเซนเซอร์ตัวใดก็ได้เพื่อหยุดเสียง
- หน้านาฬิกาและหน้าตั้งปลุกยังอยู่ใน `TouchPages.cpp` ค่าเวลาและสถานะปลุกบันทึกใน NVS
- ท่าหุ่นยนต์ยังส่ง cue ปิดตาไปยังจอได้

## ไฟล์ในโปรเจกต์

- `PawboV1RoundEyesAlarm.ino` — เริ่มระบบ V1, Wi-Fi, captive portal, MQTT และจอ TFT
- `TouchPages.cpp` / `TouchPages.h` — ตา, Touch, หน้านาฬิกา, นาฬิกาปลุก และการเลื่อนหน้า
- `RobotMqtt.cpp` / `RobotMqtt.h` — MQTT commands และสถานะที่ส่งให้เว็บ
- `ServoControl.cpp` / `ServoControl.h` — API Servo, motion, calibration และ safety watchdog
- `Calibrate.h` / `LiveMotion.h` — ลำดับท่าและ calibration ที่ ServoControl เรียกใช้
- `web/` — หน้าเว็บและไฟล์ควบคุม
- `PIN-WIRING.md` — ผังขาและไฟเลี้ยงของ Pawbo V1

## ขาหลัก

จอขวาใช้ GPIO16/17, PCA9685 ใช้ I²C GPIO21/22, Touch 1 ใช้ GPIO35, Touch 2 ใช้ GPIO34, ปุ่มใช้ GPIO25/27 และ DFPlayer ใช้ GPIO13/14 ดูการต่อทั้งหมดที่ [PIN-WIRING.md](PIN-WIRING.md)

PCA9685 ต้องใช้แหล่งจ่าย Servo แยกและกราวด์ร่วมกับ ESP32 ก่อนสั่งขยับจริงให้รองรับตัวหุ่นยนต์และเตรียมตัดไฟ Servo ไว้ใกล้มือ

Wiring diagram: [WIRING-DIAGRAM.md](WIRING-DIAGRAM.md)
