# One box measured from above by box_measurer.
# pose: center of the top face, in the frame of the BoxMeasurementArray header
# (the camera optical frame). Orientation: rotation of the long side about the optical z axis.
uint32 id
geometry_msgs/Pose pose
float64 length      # m, long side of the top face
float64 width       # m, short side of the top face
float64 height      # m, floor depth minus top face depth
