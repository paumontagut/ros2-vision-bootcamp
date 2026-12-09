# ROS 2 en C++ (rclcpp) · chuleta

Por si el ejercicio es en C++. La lógica, los topics y los mensajes son los mismos que en Python. Nodo completo y comentado en [`bootcamp_cpp/src/color_detector.cpp`](../pipeline_ws/src/bootcamp_cpp/src/color_detector.cpp), con su [`CMakeLists.txt`](../pipeline_ws/src/bootcamp_cpp/CMakeLists.txt) y [`package.xml`](../pipeline_ws/src/bootcamp_cpp/package.xml).

```bash
ros2 pkg create --build-type ament_cmake mi_pkg --dependencies rclcpp sensor_msgs geometry_msgs cv_bridge
colcon build --packages-select mi_pkg && source install/setup.bash
ros2 launch bootcamp_cpp cpp_detector.launch.py     # el ejemplo de este repo
```

## Plantilla de nodo

```cpp
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class MyNode : public rclcpp::Node
{
public:
  MyNode() : Node("my_node")
  {
    declare_parameter("gain", 1.0);
    pub_ = create_publisher<std_msgs::msg::String>("out", 10);
    sub_ = create_subscription<std_msgs::msg::String>(
      "in", 10, std::bind(&MyNode::on_msg, this, std::placeholders::_1));
    timer_ = create_wall_timer(100ms, std::bind(&MyNode::on_timer, this));
  }

private:
  void on_msg(const std_msgs::msg::String::ConstSharedPtr & msg) { last_ = msg->data; }

  void on_timer()
  {
    std_msgs::msg::String out;
    out.data = last_ + " x" + std::to_string(get_parameter("gain").as_double());
    pub_->publish(out);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "published %s", out.data.c_str());
  }

  std::string last_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MyNode>());
  rclcpp::shutdown();
  return 0;
}
```

## Equivalencias Python ↔ C++

| Python (rclpy) | C++ (rclcpp) |
| --- | --- |
| `from sensor_msgs.msg import Image` | `#include <sensor_msgs/msg/image.hpp>` (snake_case) y `sensor_msgs::msg::Image` |
| `self.create_publisher(T, "t", 10)` | `create_publisher<T>("t", 10)` |
| `self.create_subscription(T, "t", cb, 10)` | `create_subscription<T>("t", 10, std::bind(&C::cb, this, _1))` o una lambda |
| `qos_profile_sensor_data` | `rclcpp::SensorDataQoS()` |
| `self.create_timer(0.1, cb)` | `create_wall_timer(100ms, std::bind(&C::cb, this))` |
| `self.declare_parameter("k", 1.0)` | `declare_parameter("k", 1.0)` |
| `self.get_parameter("k").value` | `get_parameter("k").as_double()` (`.as_int()`, `.as_string()`, `.as_bool()`) |
| `self.get_logger().info(f"...")` | `RCLCPP_INFO(get_logger(), "x=%f", x)` (formato printf) |
| `self.get_clock().now()` | `now()` |
| `msg.header.stamp` | `msg->header.stamp` (los callbacks reciben punteros) |
| `rclpy.spin(node)` | `rclcpp::spin(std::make_shared<C>())` |

## cv_bridge en C++

```cpp
#include <cv_bridge/cv_bridge.h>     // Humble. Desde Jazzy: cv_bridge/cv_bridge.hpp
cv_bridge::CvImagePtr cv = cv_bridge::toCvCopy(msg, "bgr8");        // copia: se puede dibujar
cv_bridge::CvImageConstPtr ro = cv_bridge::toCvShare(msg, "bgr8");  // sin copia: solo lectura
cv::Mat & img = cv->image;
auto out = cv_bridge::CvImage(msg->header, "bgr8", img).toImageMsg();   // OpenCV → ROS
pub_->publish(*out);
```

Envuélvelo en `try { ... } catch (const cv_bridge::Exception & e)`. Si el encoding no cuadra, lanza una excepción.

## Servicio, acción y TF en C++ (lo mínimo)

```cpp
// Servicio (servidor)
srv_ = create_service<std_srvs::srv::Trigger>("reset",
  [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> res) { res->success = true; res->message = "ok"; });

// TF: escuchar y transformar
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
try {
  auto p_base = tf_buffer_->transform(p_cam, "base_link", tf2::durationFromSec(0.1));
} catch (const tf2::TransformException & e) {
  RCLCPP_WARN(get_logger(), "%s", e.what());
}
```

Para acciones en C++ (`rclcpp_action`), el patrón es el mismo que en Python: `async_send_goal` con `SendGoalOptions` (callbacks de respuesta, feedback y resultado). Si te piden acciones en C++, mira el tutorial oficial "Writing an action server and client (C++)".

## `CMakeLists.txt` mínimo comentado

```cmake
cmake_minimum_required(VERSION 3.8)
project(mi_pkg)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(nodo src/nodo.cpp)
target_compile_features(nodo PUBLIC cxx_std_17)
ament_target_dependencies(nodo rclcpp sensor_msgs cv_bridge)   # paquetes ROS
target_link_libraries(nodo ${OpenCV_LIBS})                     # librerías no ROS

install(TARGETS nodo DESTINATION lib/${PROJECT_NAME})          # sin esto, ros2 run no lo ve
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
```

Cada dependencia aparece en **tres sitios**: `<depend>` en `package.xml`, `find_package` y `ament_target_dependencies`.

## Errores de compilación típicos

| Error | Causa | Solución |
| --- | --- | --- |
| `fatal error: xxx.hpp: No such file or directory` | Falta `find_package` o `ament_target_dependencies`, o el include está mal escrito | Las cabeceras de mensajes son snake_case: `point_stamped.hpp` |
| `undefined reference to cv::...` | No se enlaza OpenCV | `target_link_libraries(nodo ${OpenCV_LIBS})` |
| `No executable found` al hacer `ros2 run` | Falta `install(TARGETS ...)` | Añadirlo y recompilar |
| `Could not find a package configuration file provided by "X"` | Paquete no instalado o falta `source` | `sudo apt install ros-$ROS_DISTRO-x`, `source /opt/ros/$ROS_DISTRO/setup.bash` |
| Error enorme de plantillas en `create_subscription` | La firma del callback no cuadra con el tipo | El callback recibe `const T::ConstSharedPtr &` (o `T::SharedPtr`) del mismo tipo del topic |
| `cv_bridge.h` deprecated (Jazzy) | Cambio de cabecera | `cv_bridge.hpp`. El ejemplo usa `__has_include` para las dos |
