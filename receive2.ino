//receiver esp32-c3-mini-1 
#include <SPI.h>
#include <mcp2515.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// Chân MCP2515
#define SPI_SCK  6
#define SPI_MOSI 7
#define SPI_MISO 5
#define SPI_CS   19

// Chân L298N 
#define IN1 2 
#define IN2 3 
#define ENA 4 
#define IN3 8 
#define IN4 9 
#define ENB 18 

// Chân OLED
#define OLED_SDA 0
#define OLED_SCL 1
#define OLED_RESET -1

SPIClass *spiAcc = nullptr;

// OLED
Adafruit_SSD1306 display(128, 64, &Wire, OLED_RESET);

// CAN
struct can_frame canMsg;
MCP2515 mcp2515(SPI_CS);

// RTOS - Tạo 2 queue riêng biệt
QueueHandle_t motorQueue;
QueueHandle_t displayQueue;
SemaphoreHandle_t canMutex;
SemaphoreHandle_t displayMutex;

// Biến chia sẻ để lưu trạng thái hiện tại
volatile uint8_t currentDistance = 0;
volatile bool motorRunning = false;
SemaphoreHandle_t statusMutex;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== ESP32-C3 CAN Receiver Starting ===");

  // Khởi tạo chân L298N
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  // Tắt động cơ khi khởi động
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 0);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 0);
  Serial.println("Motor pins initialized");

  // Khởi tạo SPI cho MCP2515
  spiAcc = new SPIClass(FSPI);
  spiAcc->begin(SPI_SCK, SPI_MISO, SPI_MOSI, SPI_CS);
  Serial.println("SPI initialized");

  // Khởi tạo MCP2515
  mcp2515.reset();
  delay(100);
  
  if (mcp2515.setBitrate(CAN_125KBPS, MCP_8MHZ) != MCP2515::ERROR_OK) {
    Serial.println("ERROR: MCP2515 bitrate configuration failed!");
    while (1) {
      delay(1000);
      Serial.println("Stuck in MCP2515 error loop");
    }
  }
  
  if (mcp2515.setNormalMode() != MCP2515::ERROR_OK) {
    Serial.println("ERROR: MCP2515 normal mode failed!");
    while (1) {
      delay(1000);
      Serial.println("Stuck in MCP2515 mode error loop");
    }
  }
  
  Serial.println("MCP2515 initialized successfully!");

  // Khởi tạo OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("ERROR: OLED initialization failed!");
  } else {
    Serial.println("OLED initialized successfully!");
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("ESP32-C3 Ready");
    display.println("Waiting for CAN...");
    display.display();
  }

  // Khởi tạo RTOS objects - Tạo 2 queue riêng biệt
  motorQueue = xQueueCreate(5, sizeof(uint8_t));
  displayQueue = xQueueCreate(5, sizeof(uint8_t));
  canMutex = xSemaphoreCreateMutex();
  displayMutex = xSemaphoreCreateMutex();
  statusMutex = xSemaphoreCreateMutex();

  if (motorQueue == NULL || displayQueue == NULL || canMutex == NULL || 
      displayMutex == NULL || statusMutex == NULL) {
    Serial.println("ERROR: RTOS objects creation failed!");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("RTOS objects created successfully!");

  // Khởi tạo tasks
  BaseType_t result1 = xTaskCreate(canReceiveTask, "CanReceiveTask", 4096, NULL, 3, NULL);
  BaseType_t result2 = xTaskCreate(motorControlTask, "MotorControlTask", 2048, NULL, 2, NULL);
  BaseType_t result3 = xTaskCreate(displayTask, "DisplayTask", 3072, NULL, 1, NULL);

  if (result1 != pdPASS || result2 != pdPASS || result3 != pdPASS) {
    Serial.println("ERROR: Task creation failed!");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("All tasks created successfully!");
  Serial.println("=== System Ready ===");
}

// Task nhận CAN - Gửi dữ liệu đến cả 2 queue
void canReceiveTask(void *pvParameters) {
  Serial.println("CAN Receive Task started");
  
  for (;;) {
    if (xSemaphoreTake(canMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      MCP2515::ERROR result = mcp2515.readMessage(&canMsg);
      if (result == MCP2515::ERROR_OK) {
        uint8_t distance = canMsg.data[0];
        Serial.print("CAN received - Distance: ");
        Serial.println(distance);
        
        // Cập nhật biến chia sẻ
        if (xSemaphoreTake(statusMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
          currentDistance = distance;
          xSemaphoreGive(statusMutex);
        }
        
        // Gửi đến cả 2 queue
        xQueueSend(motorQueue, &distance, 0);
        xQueueSend(displayQueue, &distance, 0);
      } else if (result != MCP2515::ERROR_NOMSG) {
        Serial.print("CAN read error: ");
        Serial.println(result);
      }
      xSemaphoreGive(canMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// Task điều khiển động cơ - Chỉ đọc từ motorQueue
void motorControlTask(void *pvParameters) {
  Serial.println("Motor Control Task started");
  uint8_t distance;
  
  for (;;) {
    if (xQueueReceive(motorQueue, &distance, pdMS_TO_TICKS(1000))) {
      Serial.print("Motor control - Distance: ");
      Serial.println(distance);
      
      bool newMotorState;
      if (distance < 30) {
        // Dừng động cơ
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, LOW);
        analogWrite(ENA, 0);
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, LOW);
        analogWrite(ENB, 0);
        newMotorState = false;
        Serial.println("Status: DANGER - Motors STOPPED");
      } else {
        // Chạy động cơ
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
        analogWrite(ENA, 100);
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
        analogWrite(ENB, 100);
        newMotorState = true;
        Serial.println("Status: SAFE - Motors RUNNING");
      }
      
      // Cập nhật trạng thái motor
      if (xSemaphoreTake(statusMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        motorRunning = newMotorState;
        xSemaphoreGive(statusMutex);
      }
    } else {
      Serial.println("Motor task: No data received in 1 second");
      // Cập nhật trạng thái khi không có dữ liệu
      if (xSemaphoreTake(statusMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        motorRunning = false;
        xSemaphoreGive(statusMutex);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// Task hiển thị OLED - Đọc từ displayQueue và biến chia sẻ
void displayTask(void *pvParameters) {
  Serial.println("Display Task started");
  uint8_t distance = 0;
  bool hasData = false;
  bool motorState = false;
  unsigned long lastUpdate = 0;
  
  for (;;) {
    // Cố gắng lấy dữ liệu mới từ queue riêng
    if (xQueueReceive(displayQueue, &distance, pdMS_TO_TICKS(50))) {
      hasData = true;
      lastUpdate = millis();
    }
    
    // Lấy trạng thái motor hiện tại
    if (xSemaphoreTake(statusMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      if (!hasData) {
        distance = currentDistance;
        hasData = (currentDistance > 0);
      }
      motorState = motorRunning;
      xSemaphoreGive(statusMutex);
    }
    
    // Cập nhật display
    if (xSemaphoreTake(displayMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      display.clearDisplay();
      display.setTextSize(1);
      display.setCursor(0, 0);
      
      if (hasData && (millis() - lastUpdate < 2000)) {
        display.print("Distance: ");
        display.print(distance);
        display.println(" cm");
        display.println();
        
        if (distance >= 30) {
          display.println("Status: SAFE");
          display.print("Motors: ");
          display.println(motorState ? "ON" : "OFF");
        } else {
          display.println("Status: DANGER");
          display.println("Motors: OFF");
        }
        
        // Hiển thị thời gian cập nhật cuối
        display.println();
        display.print("Updated: ");
        display.print((millis() - lastUpdate) / 1000);
        display.println("s ago");
      } else {
        display.println("ESP32-C3 Ready");
        display.println("Waiting for CAN...");
        display.println();
        display.println("Check STM32");
        display.println("transmitter");
      }
      
      display.display();
      xSemaphoreGive(displayMutex);
    }
    
    vTaskDelay(pdMS_TO_TICKS(200)); // Cập nhật display thường xuyên hơn
  }
}

void loop() {
  // Empty - all work done in tasks
}