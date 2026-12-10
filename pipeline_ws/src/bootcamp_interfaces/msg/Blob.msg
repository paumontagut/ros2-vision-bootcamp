# Un objeto detectado, en coordenadas de imagen (píxeles).
#
# Formato de un .msg: una línea por campo, "tipo nombre". Los comentarios empiezan por #.
# Tipos básicos: bool, int8..int64, uint8..uint64, float32, float64, string. También otros mensajes
# (por ejemplo std_msgs/Header) y listas con [] (Blob[] es una lista de longitud variable).
# Los nombres de campo van en minúsculas con _ (snake_case). El nombre del archivo, en CamelCase,
# es el nombre del tipo: este genera bootcamp_interfaces/msg/Blob.
#
# Al compilar, rosidl genera el código de este mensaje para Python y C++:
#   Python:  from bootcamp_interfaces.msg import Blob     ->  Blob(label="red", cx=1.0, ...)
#   C++:     #include "bootcamp_interfaces/msg/blob.hpp"  ->  bootcamp_interfaces::msg::Blob
#            (el include va en minúsculas y con _ antes de cada mayúscula interna)
# Ver la definición instalada: ros2 interface show bootcamp_interfaces/msg/Blob
#
# Por qué float32 y no float64: basta para píxeles y ocupa la mitad. En Python ambos son float.
# Valores por defecto: si no se rellenan, los números valen 0 y el string "".
string label        # nombre del color o de la clase, por ejemplo "red"
float32 cx          # x del centroide en píxeles (columna, crece hacia la derecha)
float32 cy          # y del centroide en píxeles (fila, crece hacia abajo)
float32 area        # área del contorno en píxeles cuadrados
float32 angle       # orientación en grados, tal como la devuelve cv2.minAreaRect
