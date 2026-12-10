# Todos los blobs encontrados en una imagen.
#
# Patrón habitual en ROS: un mensaje "XArray" con un header y una lista de X. Así se publica un único
# mensaje por imagen (y no uno por objeto), y quien lo recibe sabe que la lista vacía significa
# "no hay nada en esta imagen".
#
# std_msgs/Header lleva stamp (hora) y frame_id. Se copia de la imagen de origen para saber de qué
# instante y de qué cámara son las detecciones. Por eso CMakeLists.txt declara DEPENDENCIES std_msgs.
# Dentro del mismo paquete se escribe solo Blob, sin prefijo. De otro paquete sería paquete/Tipo.
std_msgs/Header header
Blob[] blobs        # lista de longitud variable (en Python una list, en C++ un std::vector)
