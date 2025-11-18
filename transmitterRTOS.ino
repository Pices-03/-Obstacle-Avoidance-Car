// Transmitter STM32F103C8T6
#include <SPI.h>
#include <mcp2515.h>
#include <MapleFreeRTOS900.h>

#define TRIG_PIN PA0
#define ECHO_PIN PA1  
#define SPI_CS PA4

MCP2515* mcp2515;
struct can_frame canMsg;

// Struct lưu dữ liệu cảm biến
struct SensorData {
  int distance;
  uint32_t timestamp;
};

// FreeRTOS handles
SemaphoreHandle_t spiMutex;
QueueHandle_t sensorQueue;
SemaphoreHandle_t dataReadySemaphore;

// Task đọc cảm biến siêu âm
void taskReadSensor(void* parameters) {
  SensorData newData;
  
  for (;;) {
    // Đo khoảng cách
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    long duration = pulseIn(ECHO_PIN, HIGH, 30000);
    long distance = (duration == 0) ? 999 : (duration * 0.034 / 2);

    // Chuẩn bị dữ liệu
    newData.distance = (int)distance;
    newData.timestamp = xTaskGetTickCount();
    
    // Gửi vào queue
    if (xQueueSend(sensorQueue, &newData, 0) == pdPASS) {
      // Báo hiệu có dữ liệu mới
      xSemaphoreGive(dataReadySemaphore);
    }
    
    vTaskDelay(pdMS_TO_TICKS(100)); // Đọc mỗi 100ms
  }
}

// Task gửi CAN
void taskSendCAN(void* parameters) {
  SensorData receivedData;
  
  for (;;) {
    // Chờ semaphore báo hiệu có dữ liệu mới
    if (xSemaphoreTake(dataReadySemaphore, portMAX_DELAY) == pdTRUE) {
      
      // Lấy dữ liệu từ queue
      if (xQueueReceive(sensorQueue, &receivedData, pdMS_TO_TICKS(100)) == pdPASS) {
        
        // Bảo vệ SPI bus với mutex
        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(300)) == pdTRUE) {
          
          // Chuẩn bị CAN message
          canMsg.can_id = 0x100;
          canMsg.can_dlc = 8;
          canMsg.data[0] = receivedData.distance & 0xFF;
          canMsg.data[1] = (receivedData.distance >> 8) & 0xFF;
          canMsg.data[2] = (receivedData.timestamp >> 0) & 0xFF;
          canMsg.data[3] = (receivedData.timestamp >> 8) & 0xFF;
          canMsg.data[4] = (receivedData.timestamp >> 16) & 0xFF;
          canMsg.data[5] = (receivedData.timestamp >> 24) & 0xFF;
          canMsg.data[6] = 0x00;
          canMsg.data[7] = 0x00;

          // Gửi CAN message
          mcp2515->sendMessage(&canMsg);
          
          // Giải phóng mutex
          xSemaphoreGive(spiMutex);
        }
      }
    }
  }
}

void setup() {
  Serial.begin(9600);
  delay(1000);

  // Khởi tạo GPIO
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  // Khởi tạo SPI và MCP2515
  SPI.begin();
  mcp2515 = new MCP2515(SPI_CS);
  mcp2515->reset();
  mcp2515->setBitrate(CAN_125KBPS, MCP_8MHZ);
  mcp2515->setNormalMode();

  // Tạo mutex bảo vệ SPI
  spiMutex = xSemaphoreCreateMutex();
  
  // Tạo queue cho 3 phần tử
  sensorQueue = xQueueCreate(3, sizeof(SensorData));
  
  // Tạo binary semaphore
  dataReadySemaphore = xSemaphoreCreateBinary();

  // Kiểm tra việc tạo thành công
  if (spiMutex == NULL || sensorQueue == NULL || dataReadySemaphore == NULL) {
    // Lỗi tạo - dừng hệ thống
    while(1);
  }

  // Tạo các task
  xTaskCreate(taskReadSensor, "Sensor", 150, NULL, 2, NULL);
  xTaskCreate(taskSendCAN, "CAN", 150, NULL, 1, NULL);

  // Bắt đầu FreeRTOS
  vTaskStartScheduler();
}

// Không làm gì ở loop, FreeRTOS chạy task
void loop() {}