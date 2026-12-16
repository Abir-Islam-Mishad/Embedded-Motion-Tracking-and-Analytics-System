/*
  Embedded Motion Tracking and Analytics System
  CS1121 - Abir Islam Mishad and Farhadul Islam Shanto
  Arduino Nano (ATmega328P), MPU6050, SSD1306 128x64 I2C
  Library: U8g2 (install through Arduino Library Manager)
  Serial Monitor: 115200 baud, Newline

  Motion estimates are IMU dead reckoning, not ground-truth velocity.
  Keep the ball still during calibration. Use short experiments.
*/
#include <Wire.h>
#include <U8g2lib.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const uint8_t MPU_ADDRESS = 0x68; // 0x69 if AD0 is high
const uint8_t OLED_ADDRESS = 0x3C; // change to 0x3D if necessary
const uint8_t BUTTON_PIN = 2;
const uint8_t CAPACITY = 48;
const uint8_t NONE = 255;
const uint8_t SESSION_CAPACITY = 4;
const uint8_t UNDO_CAPACITY = 6;
const uint16_t READ_INTERVAL = 25;   // target milliseconds
const uint16_t STORE_INTERVAL = 400; // approximately 19 s maximum
const float G = 9.80665f;

// Page-buffer mode: 128 display-buffer bytes instead of 1024.
U8G2_SSD1306_128X64_NONAME_1_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
// For a SH1106 display, replace the line above with:
// U8G2_SH1106_128X64_NONAME_1_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);

struct Vec3 { float x, y, z; };
struct Measurement {
  uint16_t timeMs;
  uint16_t speed;       // cm/s
  uint16_t acceleration; // cm/s^2 (magnitude)
  uint8_t next;         // linked-list index, NONE = null
};
struct Session {
  uint16_t id, timeMs, minV, maxV, maxA, avgA;
  uint8_t count;
};
struct UndoAction { bool wasEnqueue; Session item; };

enum Screen { READY, CALIBRATING, MEASURING, RESULTS, GRAPH, ERROR_SCREEN };
Screen screen = READY;

// Explicit declarations also avoid Arduino's auto-prototype issues.
Vec3 add(Vec3 a, Vec3 b);
Vec3 sub(Vec3 a, Vec3 b);
Vec3 scale(Vec3 a, float k);
Vec3 cross(Vec3 a, Vec3 b);
float dot(Vec3 a, Vec3 b);
float magnitude(Vec3 a);
Vec3 rotateBody(Vec3 v, Vec3 omega, float dt);
bool readIMU(Vec3 &a, Vec3 &w);
void pushUndo(bool wasEnqueue, Session item);
bool enqueueSession(Session s);
bool dequeueSession(Session &s);
void printSession(const Session &s);

// 1. ARRAY + 2. LINKED LIST: fixed pool of linked nodes.
// No malloc/new on a board with only 2 KB SRAM.
Measurement records[CAPACITY];
uint8_t order[CAPACITY]; // array of record indexes, sorted on demand
uint8_t heap[CAPACITY];  // max heap of indexes, sorted by acceleration
uint8_t count = 0, head = NONE, tail = NONE, heapSize = 0;

// 7. QUEUE: circular FIFO of completed session summaries.
Session sessions[SESSION_CAPACITY];
uint8_t queueHead = 0, queueSize = 0;
uint16_t nextID = 1;

// 8. STACK: last-in, first-out undo history for queue operations.
UndoAction undoStack[UNDO_CAPACITY];
uint8_t undoSize = 0;
Session latest = {};
bool haveLatest = false;
bool sortedByAccel = false;
bool sortedValid = false;

Vec3 gravity = {0, 0, G};
Vec3 gyroBias = {0, 0, 0};
Vec3 velocity = {0, 0, 0}; // vector expressed in current sensor frame
uint32_t startMs = 0, lastReadMs = 0, lastStoreMs = 0, lastDrawMs = 0;
uint16_t currentV = 0, currentA = 0, minV = 0, maxV = 0, maxA = 0;
float accelTimeSum = 0, measuredSeconds = 0;
uint16_t stationaryMs = 0;
bool lastRawButton = HIGH, stableButton = HIGH;
uint32_t buttonChangeMs = 0;
char command[40];
uint8_t commandLength = 0;
bool commandOverflow = false;

// ---------------- Vector math and sensor ----------------
Vec3 add(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
Vec3 sub(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
Vec3 scale(Vec3 a, float k) { return {a.x*k, a.y*k, a.z*k}; }
Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
float dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
float magnitude(Vec3 a) { return sqrtf(dot(a,a)); }

// Rotate a world-fixed vector into the new moving sensor frame.
// Rodrigues rotation with negative gyro angle.
Vec3 rotateBody(Vec3 v, Vec3 omega, float dt) {
  float rate = magnitude(omega);
  if (rate < 0.00001f) return v;
  Vec3 axis = scale(omega, 1.0f/rate);
  float theta = -rate*dt;
  float c = cosf(theta), s = sinf(theta);
  return add(add(scale(v,c), scale(cross(axis,v),s)),
             scale(axis,dot(axis,v)*(1.0f-c)));
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
int16_t readWord() {
  uint16_t high = (uint8_t)Wire.read();
  uint16_t low = (uint8_t)Wire.read();
  return (int16_t)((high << 8) | low);
}
bool readIMU(Vec3 &a, Vec3 &w) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDRESS, (uint8_t)14) != 14) return false;
  int16_t ax = readWord(), ay = readWord(), az = readWord();
  readWord(); // temperature, not used
  int16_t gx = readWord(), gy = readWord(), gz = readWord();
  // +/-8g accelerometer and +/-2000 deg/s gyroscope.
  const float as = G / 4096.0f;
  const float gs = 0.01745329252f / 16.4f;
  a = {ax*as, ay*as, az*as};
  w = {gx*gs, gy*gs, gz*gs};
  return true;
}
bool initIMU() {
  if (!writeReg(0x6B, 0x01)) return false; // wake, PLL clock
  delay(80);
  return writeReg(0x1A, 0x03) && // low-pass filter
         writeReg(0x19, 0x04) && // 200 Hz internal sample rate
         writeReg(0x1B, 0x18) && // +/-2000 deg/s
         writeReg(0x1C, 0x10);   // +/-8g
}
bool calibrate() {
  Vec3 sumA = {0,0,0}, sumW = {0,0,0}, a, w;
  for (uint8_t i = 0; i < 60; ++i) {
    if (!readIMU(a,w)) return false;
    // Reject obvious movement during stationary calibration.
    if (fabsf(magnitude(a)-G) > 1.5f || magnitude(w) > 0.35f) return false;
    sumA = add(sumA,a); sumW = add(sumW,w);
    delay(10);
  }
  gyroBias = scale(sumW,1.0f/60.0f);
  float norm = magnitude(sumA);
  if (norm < 1.0f) return false;
  gravity = scale(sumA,G/norm);
  return true;
}
uint16_t toFixed(float value) {
  if (!(value > 0)) return 0;
  if (value >= 655.35f) return 65535;
  return (uint16_t)(value*100.0f+0.5f);
}

// ---------------- Linked list and arrays ----------------
void resetRecords() {
  count = heapSize = 0; head = tail = NONE;
  sortedValid = false;
}
bool appendRecord(uint16_t t, uint16_t v, uint16_t a) {
  if (count >= CAPACITY) return false;
  uint8_t index = count++;
  records[index] = {t,v,a,NONE};
  if (tail != NONE) records[tail].next = index;
  else head = index;
  tail = index;
  sortedValid = false;
  return true;
}
uint16_t key(uint8_t i, bool byAccel) {
  return byAccel ? records[i].acceleration : records[i].speed;
}

// 3. SORTING: insertion sort, ascending, O(n^2) worst case.
// Sort indexes, NOT the original time-ordered linked list.
void sortRecords(bool byAccel) {
  uint8_t n = 0;
  for (uint8_t p=head; p!=NONE; p=records[p].next) order[n++] = p;
  for (uint8_t i=1; i<n; ++i) {
    uint8_t item = order[i], j = i;
    while (j>0 && key(order[j-1],byAccel)>key(item,byAccel)) {
      order[j]=order[j-1]; --j;
    }
    order[j]=item;
  }
  sortedByAccel=byAccel; sortedValid=true;
}

// 4. LINEAR SEARCH: exact fixed-point match, O(n).
int linearSearch(uint16_t target, bool byAccel) {
  for (uint8_t p=head; p!=NONE; p=records[p].next)
    if (key(p,byAccel)==target) return p;
  return -1;
}
// 5. BINARY SEARCH: exact match in sorted index array, O(log n).
int binarySearch(uint16_t target, bool byAccel) {
  if (!sortedValid || sortedByAccel!=byAccel) sortRecords(byAccel);
  int lo=0, hi=(int)count-1;
  while (lo<=hi) {
    int mid=lo+(hi-lo)/2;
    uint16_t k=key(order[mid],byAccel);
    if (k==target) return order[mid];
    if (k<target) lo=mid+1; else hi=mid-1;
  }
  return -1;
}

// Timestamp search: the node pool is already in chronological order.
int searchTime(uint16_t target, bool binary) {
  if (!binary) {
    for (uint8_t p=head; p!=NONE; p=records[p].next)
      if (records[p].timeMs==target) return p;
    return -1;
  }
  int lo=0, hi=(int)count-1;
  while (lo<=hi) {
    int mid=lo+(hi-lo)/2;
    if (records[mid].timeMs==target) return mid;
    if (records[mid].timeMs<target) lo=mid+1; else hi=mid-1;
  }
  return -1;
}

// 6. MAX HEAP / PRIORITY QUEUE: largest sampled acceleration at root.
void heapPush(uint8_t index) {
  if (heapSize>=CAPACITY) return;
  uint8_t i=heapSize++;
  heap[i]=index;
  while (i>0) {
    uint8_t p=(i-1)/2;
    if (key(heap[p],true)>=key(heap[i],true)) break;
    uint8_t tmp=heap[p]; heap[p]=heap[i]; heap[i]=tmp; i=p;
  }
}
int heapPop() {
  if (!heapSize) return -1;
  uint8_t top=heap[0];
  heap[0]=heap[--heapSize];
  uint8_t i=0;
  while (true) {
    uint8_t l=2*i+1, r=l+1, biggest=i;
    if (l<heapSize && key(heap[l],true)>key(heap[biggest],true)) biggest=l;
    if (r<heapSize && key(heap[r],true)>key(heap[biggest],true)) biggest=r;
    if (biggest==i) break;
    uint8_t tmp=heap[i]; heap[i]=heap[biggest]; heap[biggest]=tmp; i=biggest;
  }
  return top;
}
void buildHeap() {
  heapSize=0;
  for (uint8_t p=head; p!=NONE; p=records[p].next) heapPush(p);
}

// ---------------- FIFO queue and LIFO undo stack ----------------
void pushUndo(bool wasEnqueue, Session item) {
  if (undoSize==UNDO_CAPACITY) {
    for (uint8_t i=1;i<UNDO_CAPACITY;++i) undoStack[i-1]=undoStack[i];
    --undoSize; // discard oldest undo action
  }
  undoStack[undoSize++]={wasEnqueue,item};
}
bool enqueueSession(Session s) {
  if (queueSize==SESSION_CAPACITY) return false;
  sessions[(queueHead+queueSize)%SESSION_CAPACITY]=s;
  ++queueSize; pushUndo(true,s); return true;
}
bool dequeueSession(Session &s) {
  if (!queueSize) return false;
  s=sessions[queueHead];
  queueHead=(queueHead+1)%SESSION_CAPACITY;
  --queueSize; pushUndo(false,s); return true;
}
bool undoLast() {
  if (!undoSize) return false;
  UndoAction a=undoStack[undoSize-1];
  if (a.wasEnqueue) {
    if (!queueSize) return false;
    uint8_t last=(queueHead+queueSize-1)%SESSION_CAPACITY;
    if (sessions[last].id!=a.item.id) return false;
    --queueSize;
    if (haveLatest && latest.id==a.item.id) {
      haveLatest=false; resetRecords(); screen=READY;
    }
  } else {
    if (queueSize==SESSION_CAPACITY) return false;
    queueHead=(queueHead+SESSION_CAPACITY-1)%SESSION_CAPACITY;
    sessions[queueHead]=a.item; ++queueSize;
  }
  --undoSize; return true;
}

// ---------------- OLED display ----------------
void oledLine(uint8_t y, const __FlashStringHelper *label) {
  oled.setCursor(0,y); oled.print(label);
}
void drawScreen() {
  oled.firstPage();
  do {
    oled.setFont(u8g2_font_6x10_tf);
    if (screen==READY) {
      oledLine(10,F("Ready"));
      oledLine(30,F("Press button")); oledLine(42,F("to START"));
      if (queueSize==SESSION_CAPACITY) oledLine(58,F("Queue full: use d"));
    } else if (screen==CALIBRATING) {
      oledLine(12,F("Calibrating...")); oledLine(32,F("Keep ball still"));
    } else if (screen==MEASURING) {
      oledLine(10,F("MEASURING"));
      oledLine(22,F("T: ")); oled.print((lastReadMs-startMs)/1000.0f,1); oled.print(F(" s"));
      oledLine(34,F("V: ")); oled.print(currentV/100.0f,2); oled.print(F(" m/s"));
      oledLine(46,F("A: ")); oled.print(currentA/100.0f,2); oled.print(F(" m/s2"));
      oledLine(60,F("Press to stop"));
    } else if (screen==RESULTS && haveLatest) {
      oledLine(9,F("RESULTS"));
      oledLine(19,F("Time: ")); oled.print(latest.timeMs/1000.0f,2); oled.print(F("s"));
      oledLine(29,F("MinV: ")); oled.print(latest.minV/100.0f,2); oled.print(F("m/s"));
      oledLine(39,F("MaxV: ")); oled.print(latest.maxV/100.0f,2); oled.print(F("m/s"));
      oledLine(49,F("MaxA: ")); oled.print(latest.maxA/100.0f,2); oled.print(F("m/s2"));
      oledLine(59,F("AvgA: ")); oled.print(latest.avgA/100.0f,2); oled.print(F("m/s2"));
    } else if (screen==GRAPH && haveLatest) {
      oledLine(9,F("Velocity Graph"));
      oled.setCursor(0,19); oled.print(F("Max: ")); oled.print(latest.maxV/100.0f,2); oled.print(F(" m/s"));
      oled.drawHLine(1,61,126); oled.drawVLine(1,23,39);
      uint16_t duration=latest.timeMs ? latest.timeMs : 1;
      uint16_t maximum=latest.maxV ? latest.maxV : 1;
      uint8_t prevX=2, prevY=61;
      for (uint8_t p=head; p!=NONE; p=records[p].next) {
        uint8_t x=2+(uint32_t)records[p].timeMs*123/duration;
        uint8_t y=61-(uint32_t)records[p].speed*38/maximum;
        oled.drawLine(prevX,prevY,x,y); prevX=x; prevY=y;
      }
    } else if (screen==ERROR_SCREEN) {
      oledLine(12,F("Sensor/calib error")); oledLine(32,F("Check I2C / keep"));
      oledLine(42,F("ball still")); oledLine(58,F("Press to retry"));
    }
  } while (oled.nextPage());
}

// ---------------- Measurement workflow ----------------
void printSession(const Session &s) {
  Serial.print(F("Session #")); Serial.println(s.id);
  Serial.print(F("Time (s): ")); Serial.println(s.timeMs/1000.0f,2);
  Serial.print(F("Min V (m/s): ")); Serial.println(s.minV/100.0f,2);
  Serial.print(F("Max V (m/s): ")); Serial.println(s.maxV/100.0f,2);
  Serial.print(F("Max A (m/s2): ")); Serial.println(s.maxA/100.0f,2);
  Serial.print(F("Avg A (m/s2): ")); Serial.println(s.avgA/100.0f,2);
  Serial.print(F("Stored records: ")); Serial.println(s.count);
}
void startRecording() {
  if (queueSize==SESSION_CAPACITY) {
    Serial.println(F("Queue full; use d to dequeue a session.")); drawScreen(); return;
  }
  screen=CALIBRATING; drawScreen();
  if (!initIMU() || !calibrate()) { screen=ERROR_SCREEN; drawScreen(); return; }
  resetRecords(); haveLatest=false;
  velocity={0,0,0}; currentV=currentA=minV=maxV=maxA=0;
  stationaryMs=0; accelTimeSum=measuredSeconds=0;
  startMs=lastReadMs=lastStoreMs=lastDrawMs=millis();
  appendRecord(0,0,0);
  screen=MEASURING; drawScreen();
  Serial.println(F("Recording started."));
}
void finishRecording() {
  uint16_t elapsed=(uint16_t)(lastReadMs-startMs);
  if (tail!=NONE && records[tail].timeMs!=elapsed && count<CAPACITY)
    appendRecord(elapsed,currentV,currentA);
  latest={nextID++,elapsed,minV,maxV,maxA,
          toFixed(measuredSeconds>0 ? accelTimeSum/measuredSeconds : 0),count};
  haveLatest=true;
  buildHeap(); sortRecords(false);
  if (!enqueueSession(latest)) Serial.println(F("Summary queue full."));
  screen=RESULTS; drawScreen(); printSession(latest);
}
void updateMeasurement() {
  uint32_t now=millis();
  uint32_t delta=now-lastReadMs;
  if (delta<READ_INTERVAL) return;
  // Do not integrate across a long missing interval.
  if (delta>250) {
    Serial.println(F("Timing gap; finishing with valid samples.")); finishRecording(); return;
  }
  Vec3 a,w;
  if (!readIMU(a,w)) {
    Serial.println(F("IMU read error; finishing with valid samples.")); finishRecording(); return;
  }
  float dt=delta/1000.0f;
  lastReadMs=now;
  w=sub(w,gyroBias);
  gravity=rotateBody(gravity,w,dt);
  velocity=rotateBody(velocity,w,dt);
  Vec3 linear=sub(a,gravity);
  float linearMag=magnitude(linear);
  // Gentle correction only when the IMU appears nearly stationary.
  bool quiet=(fabsf(magnitude(a)-G)<0.30f && magnitude(w)<0.10f && linearMag<0.40f);
  if (quiet) {
    stationaryMs=(uint16_t)min(1000UL,(unsigned long)stationaryMs+delta);
    gravity=add(scale(gravity,0.98f),scale(a,0.02f));
    float norm=magnitude(gravity);
    if (norm>0.1f) gravity=scale(gravity,G/norm);
    linear=sub(a,gravity); linearMag=magnitude(linear);
  } else stationaryMs=0;
  // Noise threshold + heuristic zero-velocity update.
  // Cannot distinguish constant-velocity motion from rest using IMU alone.
  if (linearMag<0.12f) { linear={0,0,0}; linearMag=0; }
  velocity=add(velocity,scale(linear,dt));
  if (stationaryMs>=350) velocity={0,0,0};
  currentV=toFixed(magnitude(velocity)); currentA=toFixed(linearMag);
  if (currentV<minV) minV=currentV;
  if (currentV>maxV) maxV=currentV;
  if (currentA>maxA) maxA=currentA;
  accelTimeSum+=linearMag*dt; measuredSeconds+=dt;
  if (now-lastStoreMs>=STORE_INTERVAL) {
    appendRecord((uint16_t)(now-startMs),currentV,currentA);
    lastStoreMs=now;
  }
  // Automatic stop before the fixed-size pool can overflow.
  if (count>=CAPACITY || now-startMs>=20000UL) { finishRecording(); return; }
  if (now-lastDrawMs>=250) { lastDrawMs=now; drawScreen(); }
}

// ---------------- Button control ----------------
bool buttonPressed() {
  bool raw=digitalRead(BUTTON_PIN);
  uint32_t now=millis();
  if (raw!=lastRawButton) { lastRawButton=raw; buttonChangeMs=now; }
  if (raw!=stableButton && now-buttonChangeMs>=35) {
    stableButton=raw;
    return stableButton==LOW;
  }
  return false;
}
void handleButton() {
  if (screen==READY) startRecording();
  else if (screen==MEASURING) finishRecording();
  else if (screen==RESULTS) { screen=GRAPH; drawScreen(); }
  else if (screen==GRAPH || screen==ERROR_SCREEN) { screen=READY; drawScreen(); }
}

// ---------------- Serial interface ----------------
void printRecord(int index) {
  if (index<0) { Serial.println(F("No exact match.")); return; }
  const Measurement &r=records[index];
  Serial.print(r.timeMs/1000.0f,3); Serial.print(',');
  Serial.print(r.speed/100.0f,2); Serial.print(',');
  Serial.println(r.acceleration/100.0f,2);
}
void printHeader() { Serial.println(F("time_s,speed_m_s,accel_m_s2")); }
void help() {
  Serial.println(F("Commands (Newline):"));
  Serial.println(F("h help | r button action | p raw records"));
  Serial.println(F("v sort speed | a sort acceleration | t top 5 accel"));
  Serial.println(F("l v 0.00 / l a 0.00 : linear search"));
  Serial.println(F("b v 0.00 / b a 0.00 : binary search"));
  Serial.println(F("l t 0.400 / b t 0.400 : timestamp search"));
  Serial.println(F("q session queue | d dequeue | u undo | s summary"));
}
void executeCommand(char *cmd) {
  if (!cmd[0]) return;
  if (cmd[0]=='r' && !cmd[1]) { handleButton(); return; }
  if (screen==MEASURING || screen==CALIBRATING) {
    return; // ignore analytics commands while recording
  }
  switch(cmd[0]) {
    case 'h': help(); break;
    case 'p':
      printHeader();
      for (uint8_t p=head;p!=NONE;p=records[p].next) printRecord(p);
      break;
    case 'v': case 'a':
      sortRecords(cmd[0]=='a'); printHeader();
      for (uint8_t i=0;i<count;++i) printRecord(order[i]);
      break;
    case 'l': case 'b': {
      // Syntax: l v 1.25 or b a 2.50 (exact 0.01-unit value).
      if (strlen(cmd)<5 || cmd[1]!=' ' || (cmd[2]!='v' && cmd[2]!='a' && cmd[2]!='t') || cmd[3]!=' ') {
        Serial.println(F("Use: l v 1.25 or b a 2.50")); break;
      }
      char *end;
      double target=strtod(cmd+4,&end);
      if (end==cmd+4 || *end || !isfinite(target) || target<0 || target>(cmd[2]=='t'?65.535:655.35)) {
        Serial.println(F("Invalid value.")); break;
      }
      bool byAccel=cmd[2]=='a';
      int found;
      if (cmd[2]=='t') found=searchTime((uint16_t)(target*1000.0+0.5),cmd[0]=='b');
      else found=(cmd[0]=='l')?linearSearch(toFixed(target),byAccel):binarySearch(toFixed(target),byAccel);
      printHeader(); printRecord(found); break;
    }
    case 't':
      buildHeap(); printHeader();
      for (uint8_t i=0;i<5 && heapSize;++i) printRecord(heapPop());
      buildHeap(); // preserve original priority queue for repeated queries
      break;
    case 'q':
      Serial.print(F("Queued sessions: ")); Serial.println(queueSize);
      for (uint8_t i=0;i<queueSize;++i) printSession(sessions[(queueHead+i)%SESSION_CAPACITY]);
      break;
    case 'd': {
      Session removed;
      if (dequeueSession(removed)) { Serial.print(F("Dequeued #")); Serial.println(removed.id); }
      else Serial.println(F("Queue empty."));
      drawScreen(); break;
    }
    case 'u':
      Serial.println(undoLast()?F("Undo complete."):F("Nothing to undo.")); drawScreen(); break;
    case 's':
      if (haveLatest) printSession(latest); else Serial.println(F("No latest session."));
      break;
    default: help(); break;
  }
}
void readSerial() {
  // Bounded work per loop; no blocking readString or dynamic String.
  for (uint8_t i=0;i<16 && Serial.available();++i) {
    char c=Serial.read();
    if (c=='\r' || c=='\n') {
      if (commandOverflow) Serial.println(F("Command too long."));
      else if (commandLength) { command[commandLength]='\0'; executeCommand(command); }
      commandLength=0; commandOverflow=false;
    } else if (!commandOverflow) {
      if (commandLength<sizeof(command)-1) command[commandLength++]=c;
      else commandOverflow=true;
    }
  }
}

void setup() {
  pinMode(BUTTON_PIN,INPUT_PULLUP);
  Serial.begin(115200);
  Wire.begin();
  oled.setI2CAddress(OLED_ADDRESS*2);
  oled.setBusClock(400000UL);
  oled.begin(); Wire.setClock(400000UL);
  if (!initIMU()) screen=ERROR_SCREEN;
  drawScreen(); help();
}
void loop() {
  if (buttonPressed()) handleButton();
  if (screen==MEASURING) updateMeasurement();
  readSerial();
}
