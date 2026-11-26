// sensor_test.ino : 어떤 센서가 어느 핀에 꽂혀 있는지 몰라도 모든 핀 값을 출력하는 진단용 스케치
// Serial Monitor / Serial Plotter 둘 다 115200 baud 로 보면 된다

const long BAUD = 115200;            // 시리얼 통신 속도 (IDE 모니터의 baud 와 같아야 함)
const unsigned long PERIOD_MS = 500; // 값을 출력하는 주기 (0.5초)

const int ANALOG_PINS[] = {A0, A1, A2, A3, A4, A5};          // 아날로그 핀 목록 (Uno/Nano 공통)
const int N_ANALOG = sizeof(ANALOG_PINS) / sizeof(ANALOG_PINS[0]); // 아날로그 핀 개수 계산
const int FIRST_DIGITAL = 2;         // 0,1번은 USB 시리얼(TX/RX)이라 2번부터 읽음
const int LAST_DIGITAL = 12;         // 13번은 보드 LED 핀이라 제외

void setup() {                       // 전원이 켜지거나 리셋될 때 한 번 실행
  Serial.begin(BAUD);                // 시리얼 통신 시작
  for (int p = FIRST_DIGITAL; p <= LAST_DIGITAL; p++) { // 디지털 핀 2~12 반복
    pinMode(p, INPUT);               // 모두 입력 모드로 설정 (센서 값을 읽기만 함)
  }
  pinMode(LED_BUILTIN, OUTPUT);      // 보드 내장 LED(13번)를 출력으로 설정
  Serial.println("# sensor_test start"); // 시작 메시지 ('#'은 플로터가 무시하는 주석 줄)
}

void loop() {                        // setup 이후 계속 반복 실행
  for (int i = 0; i < N_ANALOG; i++) {   // 아날로그 핀을 하나씩 돌면서
    Serial.print("A");               // 라벨 앞부분 "A"
    Serial.print(i);                 // 핀 번호 → "A0", "A1" ...
    Serial.print(":");               // 플로터용 "라벨:값" 구분자
    Serial.print(analogRead(ANALOG_PINS[i])); // 0~1023 값 (0V~5V)
    Serial.print(" ");               // 항목 사이 공백
  }
  for (int p = FIRST_DIGITAL; p <= LAST_DIGITAL; p++) { // 디지털 핀 2~12
    Serial.print("D");               // 라벨 앞부분 "D"
    Serial.print(p);                 // 핀 번호 → "D2", "D3" ...
    Serial.print(":");               // 플로터용 "라벨:값" 구분자
    Serial.print(digitalRead(p));    // 0(LOW) 또는 1(HIGH)
    Serial.print(" ");               // 항목 사이 공백
  }
  Serial.println();                  // 한 줄 끝 (줄바꿈)

  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); // 출력할 때마다 L LED 토글 → 살아있는지 눈으로 확인
  delay(PERIOD_MS);                  // 다음 출력까지 대기
}
