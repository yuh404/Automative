#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>

#define RXp2 16
#define TXp2 17
#define LED_PIN 2

rcl_subscription_t subscriber;
rcl_publisher_t odom_publisher;

geometry_msgs__msg__Twist msg_sub;
nav_msgs__msg__Odometry msg_odom;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

float current_vx = 0.0;
float current_wz = 0.0;
uint32_t last_uart_send_time = 0;
uint8_t send_counter = 0;

// Nếu lỗi sẽ nháy LED liên tục
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop(){
  while(1){
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100); 
  }
}

// Hàm nhận lệnh từ ROS 2 phát xuống
void subscription_callback(const void * msgin) {  
 const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
  
  float new_vx = msg->linear.x;
  float new_wz = msg->angular.z;

  // PHẢN HỒI TỨC THÌ: Gửi ngay lập tức khi bạn vừa bấm phím mới (ví dụ phím 'k')
  if (new_vx != current_vx || new_wz != current_wz) {
    Serial2.printf("(%.3f;%.3f)\n", new_vx, new_wz);
    
    // Cập nhật trạng thái và reset lại đồng hồ đếm thời gian
    current_vx = new_vx;
    current_wz = new_wz;
    last_uart_send_time = millis(); 
  }
}

// Hàm xử lý Odom từ STM32 đẩy lên
void parse_stm32_odom(String data) {
  if(!data.startsWith("ODOM")) return;
  int idx1 = data.indexOf('|');
  int idx2 = data.indexOf('|', idx1 + 1);
  int idx3 = data.indexOf('|', idx2 + 1);

  if(idx1 != -1 && idx2 != -1 && idx3 != -1) {
    float x = data.substring(idx1 + 1, idx2).toFloat();
    float y = data.substring(idx2 + 1, idx3).toFloat();
    float th = data.substring(idx3 + 1).toFloat();

    msg_odom.header.stamp.sec = millis() / 1000;
    msg_odom.header.stamp.nanosec = (millis() % 1000) * 1000000;
    msg_odom.pose.pose.position.x = x;
    msg_odom.pose.pose.position.y = y;
    msg_odom.pose.pose.orientation.z = sin(th / 2.0);
    msg_odom.pose.pose.orientation.w = cos(th / 2.0);

    RCSOFTCHECK(rcl_publish(&odom_publisher, &msg_odom, NULL));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW); // Tắt LED khi mới khởi động
  
  // CHỈ KHỞI TẠO UART CHO STM32 (Tuyệt đối không dùng Serial.begin)
  Serial2.begin(115200, SERIAL_8N1, RXp2, TXp2);
  
  // KHỞI TẠO GIAO TIẾP QUA CÁP USB
  set_microros_wifi_transports("Hieu Nguyen", "12141618", "192.168.1.17", 8888);
  delay(2000);

  allocator = rcl_get_default_allocator();

  // Khởi tạo các cấu hình hỗ trợ micro-ROS 
  // (Nếu ESP32 chưa tìm thấy Agent trên PC, nó sẽ kẹt ở đây và báo lỗi nháy đèn)
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_agv_node", "", &support));

  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel"));

  RCCHECK(rclc_publisher_init_default(
    &odom_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "odom"));

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &msg_sub, &subscription_callback, ON_NEW_DATA));

  msg_odom.header.frame_id.data = (char*)"odom";
  msg_odom.header.frame_id.size = strlen(msg_odom.header.frame_id.data);
  msg_odom.child_frame_id.data = (char*)"base_link";
  msg_odom.child_frame_id.size = strlen(msg_odom.child_frame_id.data);

  // KẾT NỐI THÀNH CÔNG VỚI UBUNTU -> ĐÈN LED SẼ SÁNG SUỐT KHÔNG NHÁY
  digitalWrite(LED_PIN, HIGH);
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
  
  // CƠ CHẾ GỬI ĐỊNH KỲ (HEARTBEAT): Cứ mỗi 2 giây (2000ms) sẽ nhắc lại lệnh 1 lần
  // Nếu lệnh 'k' trước đó bị STM32 bỏ lỡ, lần nhắc lại này sẽ ép nó phải dừng.
  if (millis() - last_uart_send_time >= 100) {
    Serial2.printf("(%.3f;%.3f)\n", current_vx, current_wz);
    last_uart_send_time = millis();
  }
  
  // Đọc dữ liệu từ STM32 gửi lên
  if (Serial2.available() > 0) {
    String line = Serial2.readStringUntil('\n');
    if(line.startsWith("ODOM")) {
      parse_stm32_odom(line);
    }
  }
}