"""TF estáticas de la cámara: base_link -> camera_link -> camera_optical_frame.

camera_link sigue la convención del robot (x hacia delante, y a la izquierda, z hacia arriba).
camera_optical_frame sigue la convención de la imagen (z hacia delante, x a la derecha, y hacia abajo).
La rotación fija entre ellas es roll = -pi/2, yaw = -pi/2. Olvidarla es la razón habitual de poses
que salen giradas 90 grados. Se usan dos frames porque así la posición de la cámara se ajusta en
camera_link con ángulos intuitivos (pitch hacia abajo, por ejemplo) y la parte "rara" queda fija.

Lo incluyen pipeline, aruco y rgbd. Suelto:
    ros2 launch bootcamp_pipeline camera_tf.launch.py cam_x:=0.1 cam_z:=0.5 cam_pitch:=0.3
Comprobar:
    ros2 run tf2_ros tf2_echo base_link camera_optical_frame    # imprime la transformación entre dos frames
    ros2 run tf2_tools view_frames                              # genera frames.pdf con el árbol TF

Una TF "estática" se publica una vez en /tf_static (QoS transient local: quien se suscriba más tarde
la recibe igual). Es lo correcto para piezas atornilladas. Lo que se mueve va en /tf a ritmo continuo.
En un robot real esto suele salir del URDF con robot_state_publisher en lugar de estos nodos sueltos.
"""

from launch import LaunchDescription             # [BASE]
from launch.actions import DeclareLaunchArgument  # [TÍPICO]
from launch.substitutions import LaunchConfiguration  # [TÍPICO]
from launch_ros.actions import Node              # [BASE]


def generate_launch_description():               # [BASE] la función que llama ros2 launch
    # Seis argumentos con su valor por defecto (texto). Un diccionario evita repetir seis DeclareLaunchArgument.
    args = {"cam_x": "0.1", "cam_y": "0.0", "cam_z": "0.5", "cam_roll": "0.0", "cam_pitch": "0.0", "cam_yaw": "0.0"}
    c = {k: LaunchConfiguration(k) for k in args}  # marcador de cada argumento, se resuelve al ejecutar
    return LaunchDescription(
        # Una lista de DeclareLaunchArgument creada con una comprensión de listas, más (+) la lista de nodos
        [DeclareLaunchArgument(k, default_value=v, description="camera pose in base_link (m, rad)") for k, v in args.items()]
        + [
            # [TÍPICO] static_transform_publisher es un ejecutable del paquete tf2_ros. Sus opciones con nombre
            # (--x, --y, --z en metros, --roll, --pitch, --yaw en radianes, --frame-id padre, --child-frame-id hijo)
            # existen desde Humble. La forma antigua, que verás en muchos tutoriales, es posicional:
            #   arguments=["0.1", "0", "0.5", "0", "0", "0", "base_link", "camera_link"]
            #   con el orden x y z YAW PITCH ROLL padre hijo (ojo, al revés que roll pitch yaw).
            # En Humble la forma posicional sigue funcionando pero avisa de que está obsoleta.
            # arguments acepta sustituciones (c["cam_x"]) mezcladas con texto fijo.
            Node(package="tf2_ros", executable="static_transform_publisher", name="tf_base_to_camera",
                 arguments=["--x", c["cam_x"], "--y", c["cam_y"], "--z", c["cam_z"],
                            "--roll", c["cam_roll"], "--pitch", c["cam_pitch"], "--yaw", c["cam_yaw"],
                            "--frame-id", "base_link", "--child-frame-id", "camera_link"]),
            # [TÍPICO] Rotación fija de convención robot a convención óptica (REP 103). -1.5707963 es -pi/2.
            # Las opciones que no se pasan (x, y, z, pitch) valen 0.
            Node(package="tf2_ros", executable="static_transform_publisher", name="tf_camera_to_optical",
                 arguments=["--roll", "-1.5707963", "--yaw", "-1.5707963",
                            "--frame-id", "camera_link", "--child-frame-id", "camera_optical_frame"]),
        ]
    )
