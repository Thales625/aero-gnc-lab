idf_component_register(
    SRCS
        flight_logic.c
        control/controller.c
        navigation/kalman.c
    INCLUDE_DIRS
        .
        control
        navigation
    REQUIRES math_helper
)