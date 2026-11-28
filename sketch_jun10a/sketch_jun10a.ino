// =======================
// L298N 腳位
// =======================
const int ENA = 10;
const int IN1 = 9;
const int IN2 = 8;
const int IN3 = 7;
const int IN4 = 6;
const int ENB = 5;

// =======================
// HC-SR04 腳位
// =======================
const int TRIG_PIN = 12;
const int ECHO_PIN = 11;

// =======================
// 速度設定
// =======================
const int searchSpeed  = 120;   // SEARCH 搜尋速度
const int turnSpeed    = 120;   // LEFT / RIGHT 修正速度
const int forwardSpeed = 150;  // FORWARD 前進速度
const int popSpeed     = 120;   // POP 低速戳破速度

// 左右輪速度校正
// 如果直走往右偏，通常左輪太快，可以讓 leftOffset 更小
// 如果直走往左偏，通常右輪太快，可以讓 rightOffset 更小
int leftOffset = -10;
int rightOffset = 10;

// =======================
// 狀態紀錄
// =======================
char currentState = 'S'; // S = Stop

// =======================
// Serial 指令 buffer
// =======================
String inputLine = "";

// =======================
// 動作時間控制
// =======================
bool motionActive = false;
unsigned long motionStartTime = 0;
unsigned long motionDuration = 0;

// 最大單次動作時間，避免收到錯誤指令暴衝
const unsigned long maxMotionDuration = 600; // ms

// =======================
// HC-SR04 回傳頻率
// =======================
unsigned long lastDistanceTime = 0;
const unsigned long distanceInterval = 100; // 每 100 ms 回傳一次距離

// =======================
// 指令 timeout 安全機制
// 如果很久沒有收到 Pi 指令，就停車
// =======================
unsigned long lastCommandTime = 0;
const unsigned long commandTimeout = 2000; // 2 秒沒收到指令就停車

void setup() {
  // 馬達腳位
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // 超音波腳位
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  Serial.begin(9600);

  stopCar();

  lastCommandTime = millis();

  // 正式跑 ROS2 時，如果干擾解析，可以註解掉
  Serial.println("Arduino Ready");
}

void loop() {
  // 1. 讀取 Raspberry Pi 傳來的 Serial 指令
  readSerialCommand();

  // 2. 檢查動作時間是否到了
  updateMotion();

  // 3. 如果太久沒收到指令，自動停車
  checkCommandTimeout();

  // 4. 定期回傳 HC-SR04 距離
  sendDistancePeriodically();
}

// ============================================================
// 讀 Serial 指令，例如 F:400
// ============================================================
void readSerialCommand() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (inputLine.length() > 0) {
        handleCommandLine(inputLine);
        inputLine = "";
      }
    } else {
      inputLine += c;

      // 避免異常資料讓 String 太長
      if (inputLine.length() > 20) {
        inputLine = "";
      }
    }
  }
}

// ============================================================
// 解析一整行指令
// 格式：F:400
// ============================================================
void handleCommandLine(String line) {
  line.trim();

  if (line.length() == 0) {
    return;
  }

  char cmd = toupper(line.charAt(0));
  unsigned long duration = 0;

  int colonIndex = line.indexOf(':');

  if (colonIndex >= 0) {
    duration = line.substring(colonIndex + 1).toInt();
  } else {
    // 如果只收到 F 這種舊格式，就給一個保守預設
    duration = 200;
  }

  // duration 安全限制
  if (duration > maxMotionDuration) {
    duration = maxMotionDuration;
  }

  lastCommandTime = millis();

  handleCommand(cmd, duration);
}

// ============================================================
// 根據指令執行動作
// ============================================================
void handleCommand(char cmd, unsigned long duration) {
  switch (cmd) {
    case 'A':   // SEARCH
      search();
      startMotion('A', duration);
      break;

    case 'F':   // FORWARD
      forward();
      startMotion('F', duration);
      break;

    case 'L':   // LEFT
      turnLeft();
      startMotion('L', duration);
      break;

    case 'R':   // RIGHT
      turnRight();
      startMotion('R', duration);
      break;

    case 'S':   // STOP
      currentState = 'S';
      motionActive = false;
      stopCar();
      break;

    case 'P':   // POP：低速往前戳
      popBalloon();
      startMotion('P', duration);
      break;

    default:
      currentState = 'S';
      motionActive = false;
      stopCar();
      break;
  }
}

// ============================================================
// 開始一個限時動作
// ============================================================
void startMotion(char state, unsigned long duration) {
  currentState = state;

  if (duration == 0) {
    motionActive = false;
    stopCar();
    currentState = 'S';
    return;
  }

  motionStartTime = millis();
  motionDuration = duration;
  motionActive = true;
}

// ============================================================
// 檢查限時動作是否結束
// ============================================================
void updateMotion() {
  if (motionActive && millis() - motionStartTime >= motionDuration) {
    motionActive = false;
    currentState = 'S';
    stopCar();
  }
}

// ============================================================
// 指令 timeout 安全機制
// ============================================================
void checkCommandTimeout() {
  if (millis() - lastCommandTime > commandTimeout) {
    if (currentState != 'S') {
      motionActive = false;
      currentState = 'S';
      stopCar();
    }
  }
}

// ============================================================
// 定期回傳距離
// ============================================================
void sendDistancePeriodically() {
  if (millis() - lastDistanceTime >= distanceInterval) {
    float distance = readUltrasonicCM();

    Serial.print("D:");
    Serial.println(distance);

    lastDistanceTime = millis();
  }
}

// ============================================================
// HC-SR04 讀取距離 cm
// ============================================================
float readUltrasonicCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // timeout 30ms，避免卡太久
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    return -1.0;
  }

  float distance = duration * 0.0343 / 2.0;
  return distance;
}

// ============================================================
// 馬達速度套用
// ============================================================
void applySpeed(int baseSpeed) {
  int leftSpeed = constrain(baseSpeed + leftOffset, 0, 255);
  int rightSpeed = constrain(baseSpeed + rightOffset, 0, 255);

  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}

// ============================================================
// 小車動作
// ============================================================
void forward() {
  applySpeed(forwardSpeed);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void backward() {
  applySpeed(forwardSpeed);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnLeft() {
  applySpeed(turnSpeed);

  // 左輪停，右輪前進
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void turnRight() {
  applySpeed(turnSpeed);

  // 右輪停，左輪前進
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void search() {
  applySpeed(searchSpeed);

  // 慢慢右轉搜尋
  // 左輪前進，右輪停止
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void stopCar() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void popBalloon() {
  applySpeed(popSpeed);

  // 沒有額外戳破機構，所以 POP = 低速往前戳
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}