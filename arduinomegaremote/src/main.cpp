#include <Arduino.h>

// --- DEFINIRE PINI BUTOANE ---
#define BTN_AUTO        2
#define BTN_MANUAL      3
#define BTN_SPEED_UP    5
#define BTN_SPEED_DOWN  4
#define BTN_ARGB_MODE   6

// --- VARIABILE PENTRU DEBOUNCING ---
unsigned long lastPressTime = 0;
const unsigned long debounceDelay = 250;

// --- VARIABILE PENTRU COMUNICATIE ESP-01S ---
bool esp_ready = false;

// Citeste tot ce primeste de la ESP-01S intr-un interval de timp
// Printeaza fiecare caracter direct pe Serial (monitor PC) pentru debug
String readESPResponse(unsigned long timeoutMs) {
  String buffer = "";
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (Serial1.available()) {
      char c = Serial1.read();
      Serial.write(c);      // Afisam LIVE ce transmite ESP-01S
      buffer += c;
    }
  }
  return buffer;
}

bool waitForResponse(const char* target, unsigned long timeoutMs) {
  String buffer = readESPResponse(timeoutMs);
  return (buffer.indexOf(target) != -1);
}

void initESP01S() {
  Serial.println("\n========================================");
  Serial.println("=         DIAGNOSTIC ESP-01S           =");
  Serial.println("========================================\n");

  Serial.println("[1] Astept 3 secunde ca modulul sa porneasca...");
  delay(3000);

  // Golim bufferul hardware in caz ca sunt date vechi
  while (Serial1.available()) Serial1.read();

  Serial.println("[2] Trimitem 'AT' si ascultam 3 secunde...");
  Serial1.println("AT");
  String resp = readESPResponse(3000);

  Serial.println("\n--- REZULTAT TEST 'AT' ---");
  if (resp.indexOf("OK") != -1) {
    Serial.println("[OK] Modulul raspunde la comanda AT.");
  } else {
    Serial.println("[ESUAT] Modulul NU raspunde la AT. Verifica cablajul si alimentarea.");
    return;
  }

  // Verificam versiunea firmware
  Serial.println("\n[3] Verificam versiunea firmware (AT+GMR)...");
  Serial1.println("AT+GMR");
  readESPResponse(3000);
  Serial.println("\n[OK] Versiunea firmware este afisata mai sus.");

  // Setam mod Station
  Serial.println("\n[4] Setam mod Station (AT+CWMODE=1)...");
  Serial1.println("AT+CWMODE=1");
  if (!waitForResponse("OK", 2000)) {
    Serial.println("[ESUAT] CWMODE.");
    return;
  }
  Serial.println("[OK] Mod Station activat.");

  // Ne conectam la Access Point-ul ESP32-S3
  Serial.println("\n[5] Ne conectam la reteaua FanController (AT+CWJAP)...");
  Serial1.println("AT+CWJAP=\"FanController\",\"\"");
  if (!waitForResponse("OK", 15000)) {
    Serial.println("[ESUAT] CWJAP. Verifica daca ESP32-S3 (Controller) este pornit si emite SSID 'FanController'.");
    return;
  }
  Serial.println("[OK] Conectat la FanController.");

  // Verificam daca am primit IP
  Serial.println("\n[6] Verificam IP-ul primit (AT+CIFSR)...");
  Serial1.println("AT+CIFSR");
  readESPResponse(3000);
  Serial.println("\n[OK] Informatiile IP sunt afisate mai sus.");

  // Inchidem orice conexiune veche ramasa deschisa
  Serial.println("\n[7] Inchidem orice conexiune veche (AT+CIPCLOSE)...");
  Serial1.println("AT+CIPCLOSE");
  waitForResponse("OK", 2000); // Ignoram eroarea daca nu era nimic deschis
  Serial.println("[OK] Conexiuni vechi inchise (sau nu existau).");

  // Setam mod single connection
  Serial.println("\n[8] Setam mod single connection (AT+CIPMUX=0)...");
  Serial1.println("AT+CIPMUX=0");
  if (!waitForResponse("OK", 2000)) {
    Serial.println("[ESUAT] CIPMUX.");
    return;
  }
  Serial.println("[OK] Single connection setat.");

  // INCERCAM SINTAXA EXTINSA (UDP cu port local si mode 0)
  // Aceasta sintaxa functioneaza pe firmware-urile AT mai vechi (comune pe ESP-01S)
  Serial.println("\n[9] Deschidem socket UDP - Sintaxa EXTINSA...");
  Serial.println("Comanda: AT+CIPSTART=\"UDP\",\"192.168.4.1\",4210,4210,0");
  Serial1.println("AT+CIPSTART=\"UDP\",\"192.168.4.1\",4210,4210,0");
  if (waitForResponse("OK", 5000)) {
    Serial.println("\n[OK] Socket UDP deschis cu SINTAXA EXTINSA.");
    esp_ready = true;
  } else {
    Serial.println("\n[ESUAT] Sintaxa extinsa a esuat. Incercam sintaxa scurta...");

    // INCERCAM SINTAXA SCURTA
    Serial.println("Comanda: AT+CIPSTART=\"UDP\",\"192.168.4.1\",4210");
    Serial1.println("AT+CIPSTART=\"UDP\",\"192.168.4.1\",4210");
    if (waitForResponse("OK", 5000)) {
      Serial.println("\n[OK] Socket UDP deschis cu SINTAXA SCURTA.");
      esp_ready = true;
    } else {
      Serial.println("\n[ESUAT] Nici sintaxa scurta nu a functionat.");
      Serial.println("Verifica:");
      Serial.println("  - Daca controllerul ESP32-S3 are AP-ul pornit (SSID: FanController)");
      Serial.println("  - Daca controllerul are serverul UDP pe portul 4210");
      Serial.println("  - Versiunea firmware de pe ESP-01S (vezi AT+GMR mai sus)");
      return;
    }
  }

  Serial.println("\n========================================");
  Serial.println("=    ESP-01S PREGATIT! CANAL ACTIV.    =");
  Serial.println("========================================\n");
}

void sendUDP(const char* command) {
  if (!esp_ready) {
    Serial.println("\n[!] Buton apasat, dar ESP-01S nu este initializat corect.");
    return;
  }

  int len = strlen(command);

  // Trimitem comanda CIPSEND
  Serial1.print("AT+CIPSEND=");
  Serial1.println(len);

  // Asteptam prompt-ul '>'
  if (!waitForResponse(">", 2000)) {
    Serial.println("[ESUAT] Nu s-a primit promptul '>' pentru CIPSEND.");
    return;
  }

  // Trimitem payload-ul efectiv (fara \r\n la final, exact cat am declarat)
  Serial1.print(command);

  // Asteptam confirmarea SEND OK
  if (waitForResponse("SEND OK", 3000)) {
    Serial.print("[TRIMIS] Comanda: ");
    Serial.println(command);
  } else {
    Serial.println("[ESUAT] Trimiterea UDP nu a fost confirmata (SEND OK).");
  }
}

void sendCommand(const char* command) {
  sendUDP(command);
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);

  pinMode(BTN_AUTO, INPUT_PULLUP);
  pinMode(BTN_MANUAL, INPUT_PULLUP);
  pinMode(BTN_SPEED_UP, INPUT_PULLUP);
  pinMode(BTN_SPEED_DOWN, INPUT_PULLUP);
  pinMode(BTN_ARGB_MODE, INPUT_PULLUP);

  Serial.println("Sistem Telecomanda Pornit!");

  initESP01S();
}

void loop() {
  unsigned long currentTime = millis();

  if (currentTime - lastPressTime >= debounceDelay) {
    if (digitalRead(BTN_AUTO) == LOW) {
      sendCommand("MODE_AUTO");
      lastPressTime = currentTime;
    }
    else if (digitalRead(BTN_MANUAL) == LOW) {
      sendCommand("MODE_MANUAL");
      lastPressTime = currentTime;
    }
    else if (digitalRead(BTN_SPEED_UP) == LOW) {
      sendCommand("SPEED_UP");
      lastPressTime = currentTime;
    }
    else if (digitalRead(BTN_SPEED_DOWN) == LOW) {
      sendCommand("SPEED_DOWN");
      lastPressTime = currentTime;
    }
    else if (digitalRead(BTN_ARGB_MODE) == LOW) {
      sendCommand("TOGGLE_ARGB");
      lastPressTime = currentTime;
    }
  }

  // Orice text suplimentar de la ESP-01S este afisat pe monitor
  while (Serial1.available()) {
    Serial.write(Serial1.read());
  }
}