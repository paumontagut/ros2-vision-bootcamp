// Detector de color en C++ (rclcpp + cv_bridge + OpenCV). La misma idea que el detector de Python.
//
// Se suscribe a:  /camera/image_raw     (sensor_msgs/Image)
// Publica:        /cpp/centroid         (geometry_msgs/PointStamped, en píxeles: x = u, y = v, z = área)
//                 /cpp/debug_image      (sensor_msgs/Image, con el blob dibujado)
// Parámetros:     h_min h_max s_min s_max v_min v_max (int, rango HSV de OpenCV), min_area (double)
//
// Compilar (desde pipeline_ws/):
//   colcon build --packages-select bootcamp_cpp     compila solo este paquete
//   source install/setup.bash                        para que ros2 run lo encuentre
//   En C++ --symlink-install no evita recompilar: cualquier cambio en el .cpp exige colcon build.
// Ejecutar:
//   ros2 run bootcamp_cpp color_detector --ros-args -p h_min:=90 -p h_max:=130
//     --ros-args           lo que sigue es para ROS (rclcpp::init lo procesa)
//     -p nombre:=valor     fija un parámetro al arrancar (90 y 130 son int, como los declara el nodo)
//   ros2 param set /color_detector h_min 100        se lee en cada imagen, así que se aplica en vivo
//
// FLUJO: main() crea el nodo y llama a rclcpp::spin(). El constructor solo declara parámetros y crea
// la suscripción y los publicadores. Cada imagen que llega hace que spin() llame a on_image(), que
// segmenta por color, busca el contorno más grande y publica su centroide y la imagen de debug.
//
// Diferencias con Python que conviene tener presentes:
//   - Las suscripciones, publicadores y timers DEBEN guardarse en miembros de la clase (sub_, pub_...).
//     Son std::shared_ptr: si solo existieran en una variable local, se destruirían al acabar el
//     constructor y el callback no se llamaría nunca (sin error, simplemente no pasa nada).
//     En rclpy no hace falta porque el nodo guarda la referencia.
//   - Los tipos de mensaje se escriben paquete::msg::Tipo y el include es paquete/msg/tipo.hpp
//     (minúsculas y _ antes de cada mayúscula interna: PointStamped -> point_stamped.hpp).

#include <algorithm>   // std::max_element
#include <memory>      // std::shared_ptr, std::make_shared
#include <vector>      // std::vector

// [EXTRA] __has_include (C++17) comprueba si existe una cabecera. cv_bridge cambió el nombre de su
// cabecera de .h a .hpp en versiones nuevas. Así el mismo código compila en Humble y en Jazzy.
// En un proyecto solo para Humble bastaría con #include <cv_bridge/cv_bridge.h>.
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>   // Jazzy y posteriores
#else
#include <cv_bridge/cv_bridge.h>     // Humble
#endif
#include <geometry_msgs/msg/point_stamped.hpp>   // [TÍPICO] geometry_msgs::msg::PointStamped
#include <opencv2/imgproc.hpp>                   // cvtColor, inRange, morphologyEx, findContours, moments...
#include <rclcpp/rclcpp.hpp>                     // [BASE] la librería de ROS 2 para C++
#include <sensor_msgs/msg/image.hpp>             // [TÍPICO] sensor_msgs::msg::Image

// [BASE] El nodo es una clase que hereda de rclcpp::Node. "public" hace que los métodos públicos de Node
// (create_publisher, get_logger...) sigan siendo públicos en ColorDetector.
// Alternativa sin clase (ejemplos cortos): auto node = rclcpp::Node::make_shared("color_detector");
// y luego node->create_subscription(...) con lambdas. Funciona, pero el estado acaba en variables sueltas.
class ColorDetector : public rclcpp::Node
{
public:
  // [BASE] Constructor. ": Node("color_detector")" es la lista de inicialización: llama al constructor de
  // la clase padre con el nombre del nodo (el que se ve en `ros2 node list`). Equivale al
  // super().__init__("color_detector") de Python.
  ColorDetector()
  : Node("color_detector")
  {
    // [TÍPICO] declare_parameter(nombre, valor por defecto). El tipo del valor fija el del parámetro:
    // 0 es int (int64 en ROS), 300.0 es double. Pasar -p h_min:=90.0 daría error de tipo.
    // Por defecto: rango bajo del rojo. El rojo también vive en H 170-179, ver 03_vision_chuleta.md.
    // En OpenCV H va de 0 a 179 (la mitad de 360) y S y V de 0 a 255.
    declare_parameter("h_min", 0);
    declare_parameter("h_max", 10);
    declare_parameter("s_min", 120);
    declare_parameter("s_max", 255);
    declare_parameter("v_min", 70);
    declare_parameter("v_max", 255);
    declare_parameter("min_area", 300.0);

    // [TÍPICO] create_subscription<Tipo>(topic, qos, callback).
    //   <sensor_msgs::msg::Image>  argumento de plantilla: el tipo del mensaje. Hay que escribirlo porque
    //                              el compilador no lo puede deducir del callback.
    //   rclcpp::SensorDataQoS()    [BUENA] best effort con historial 5. Recibe tanto de publicadores best
    //                              effort como reliable. Es el equivalente de qos_profile_sensor_data.
    //   std::bind(...)             crea un objeto "llamable" a partir de un método de la clase:
    //     &ColorDetector::on_image   puntero al método (los métodos necesitan un objeto para ejecutarse)
    //     this                       el objeto sobre el que se llamará (este nodo)
    //     std::placeholders::_1      hueco para el primer argumento que pase ROS al llamar (el mensaje)
    //   Resultado: cuando llega un mensaje, ROS llama a this->on_image(msg).
    //   Alternativa moderna con lambda, igual de válida y cada vez más usada:
    //     [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {on_image(msg);}
    //   Se usa std::bind porque es lo que traen los tutoriales oficiales de Humble.
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&ColorDetector::on_image, this, std::placeholders::_1));
    // [TÍPICO] create_publisher<Tipo>(topic, 10). El 10 se convierte en QoS reliable con cola de 10.
    // Devuelve un SharedPtr (puntero compartido) que se guarda en el miembro pub_.
    pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/cpp/centroid", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>("/cpp/debug_image", 10);  // [BUENA]
    // [TÍPICO] RCLCPP_INFO(logger, formato estilo printf, valores...). Es una macro, no una función.
    // Hay también RCLCPP_WARN, RCLCPP_ERROR y versiones _THROTTLE para limitar la frecuencia.
    RCLCPP_INFO(get_logger(), "color_detector ready");
  }

private:
  // [TÍPICO] Callback de la suscripción.
  // ConstSharedPtr es std::shared_ptr<const sensor_msgs::msg::Image>: un puntero compartido a un mensaje
  // que no se puede modificar. Recibir por "const &" evita copiar el puntero (y tocar su contador de
  // referencias). Es una de las firmas que acepta rclcpp. Otras válidas: (const Image & msg) o
  // (Image::SharedPtr msg). Con ConstSharedPtr ROS puede entregar el mensaje sin copiarlo.
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    // CvImagePtr es un puntero compartido a cv_bridge::CvImage, que contiene header, encoding e image (cv::Mat).
    cv_bridge::CvImagePtr cv;
    try {
      // toCvCopy(msg, encoding) copia los datos y convierte a "bgr8" si hace falta.
      // Copia porque vamos a dibujar encima. toCvShare evitaría la copia pero da una imagen de solo lectura.
      cv = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {   // [BUENA] encoding no convertible, por ejemplo una profundidad 16UC1
      RCLCPP_ERROR(get_logger(), "cv_bridge: %s", e.what());  // %s se sustituye por el texto del error
      return;
    }

    cv::Mat hsv, mask;   // cv::Mat es la matriz/imagen de OpenCV (equivale al array de NumPy)
    // cvtColor(origen, destino, conversión). En C++ OpenCV escribe el resultado en un argumento de salida.
    cv::cvtColor(cv->image, hsv, cv::COLOR_BGR2HSV);
    // inRange(imagen, mínimo, máximo, máscara): máscara = 255 donde los tres canales están dentro del rango, 0 fuera.
    // cv::Scalar(h, s, v) agrupa los tres límites. Los parámetros se leen en cada imagen para que
    // `ros2 param set` tenga efecto al momento. as_int() devuelve int64_t, Scalar lo convierte a double.
    cv::inRange(
      hsv,
      cv::Scalar(get_parameter("h_min").as_int(), get_parameter("s_min").as_int(), get_parameter("v_min").as_int()),
      cv::Scalar(get_parameter("h_max").as_int(), get_parameter("s_max").as_int(), get_parameter("v_max").as_int()),
      mask);
    // Núcleo 5x5 de unos, tipo CV_8U (8 bits sin signo). Define el tamaño de la limpieza morfológica.
    cv::Mat kernel = cv::Mat::ones(5, 5, CV_8U);
    // morphologyEx(origen, destino, operación, núcleo). Origen y destino pueden ser la misma Mat.
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);    // apertura: quita puntitos sueltos de ruido
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);   // cierre: tapa agujeritos dentro del objeto

    // Cada contorno es una lista de puntos, así que la lista de contornos es un vector de vectores.
    std::vector<std::vector<cv::Point>> contours;
    // findContours(máscara, contornos de salida, modo, aproximación)
    //   RETR_EXTERNAL        solo los contornos exteriores (ignora agujeros dentro de un objeto)
    //   CHAIN_APPROX_SIMPLE  guarda solo los extremos de los tramos rectos (un rectángulo queda en 4 puntos)
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    const double min_area = get_parameter("min_area").as_double();

    // El contorno más grande. std::max_element(inicio, fin, comparador) devuelve un iterador al mayor,
    // o contours.end() si el vector está vacío. El comparador es una lambda: [] no captura nada,
    // "const auto &" deja que el compilador deduzca el tipo (lambda genérica, C++14), y devuelve
    // true si a es "menor" que b, aquí por área.
    auto best = std::max_element(
      contours.begin(), contours.end(),
      [](const auto & a, const auto & b) {return cv::contourArea(a) < cv::contourArea(b);});
    // *best desreferencia el iterador: da el contorno en sí.
    if (best != contours.end() && cv::contourArea(*best) >= min_area) {
      // Momentos de la forma. m00 es el área, m10/m00 y m01/m00 son el centroide (x, y).
      const cv::Moments m = cv::moments(*best);
      if (m.m00 > 0) {     // evita dividir entre cero con contornos degenerados
        const double cx = m.m10 / m.m00, cy = m.m01 / m.m00;
        geometry_msgs::msg::PointStamped out;   // mensaje en la pila, todos los campos a cero
        out.header = msg->header;               // [BUENA] stamp y frame de la imagen. msg es puntero, por eso ->
        out.point.x = cx;
        out.point.y = cy;
        out.point.z = cv::contourArea(*best);   // truco: el área va en z
        pub_->publish(out);                     // [TÍPICO] pub_ es un puntero, se usa ->

        // rectangle(img, rectángulo, color BGR, grosor 2 px). boundingRect da la caja alineada a los ejes.
        cv::rectangle(cv->image, cv::boundingRect(*best), cv::Scalar(0, 255, 0), 2);
        // circle(img, centro, radio 4 px, rojo, grosor -1 = relleno). static_cast<int> convierte double a int
        // de forma explícita (cv::Point usa enteros).
        cv::circle(cv->image, cv::Point(static_cast<int>(cx), static_cast<int>(cy)), 4, cv::Scalar(0, 0, 255), -1);
      }
    }
    // toImageMsg() crea un sensor_msgs::msg::Image (devuelve un SharedPtr) con el header que trajo toCvCopy.
    // El * delante lo desreferencia para pasar el mensaje en sí a publish().
    debug_pub_->publish(*cv->toImageMsg());
  }

  // [BASE en C++] Miembros que mantienen vivos suscriptor y publicadores mientras viva el nodo.
  // Tipo::SharedPtr es un alias de std::shared_ptr<Tipo>. El _ final es la convención de ROS para miembros.
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

// [BASE] Punto de entrada. argc y argv son los argumentos de la línea de comandos.
int main(int argc, char ** argv)
{
  // [BASE] Arranca ROS 2 en el proceso y procesa los argumentos --ros-args (parámetros, remapeos...).
  rclcpp::init(argc, argv);
  // [BASE] std::make_shared<ColorDetector>() crea el nodo dentro de un std::shared_ptr (rclcpp lo necesita
  // así internamente). rclcpp::spin() bloquea atendiendo callbacks hasta Ctrl+C.
  // Alternativa habitual en dos líneas: auto node = std::make_shared<ColorDetector>(); rclcpp::spin(node);
  rclcpp::spin(std::make_shared<ColorDetector>());
  rclcpp::shutdown();   // [BASE] cierra ROS 2 limpiamente al salir de spin
  return 0;
}
