# Evidência de uma captura: a foto que sabe onde foi tirada (porte de iod_msgs/CaptureEvent).
std_msgs/Header header       # stamp = instante do disparo
string mission_id
string uav_id
string image_id
int32 waypoint_id
geometry_msgs/Pose pose      # pose da câmera no frame do header
float32 fx                   # intrínsecos, em pixels
float32 fy
float32 cx
float32 cy
int32 width
int32 height
string camera_model          # ex.: PINHOLE
float32 battery_pct
string image_path            # arquivo gravado em disco
