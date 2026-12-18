idf_component_register(
    SRCS "robot_control.c" "robot_wifi.c" "main.c" "robot_joint_calibration.c"
         "robot_leg_motion.c" "robot_gait.c"
         "robot_kinematics.c"
    EMBED_TXTFILES "index.html"
    INCLUDE_DIRS "."
    REQUIRES BSP
    PRIV_REQUIRES esp_wifi esp_http_server esp_netif
                  nvs_flash esp_event)
