cmake_minimum_required(VERSION 3.16)
project(arm_joint_rc C)

add_library(arm_joint_rc STATIC
    src/arm_model.c src/arm_validate.c src/arm_math.c
    src/arm_kinematics.c src/arm_dynamics.c src/arm_collision.c
    src/arm_io.c src/arm_rc.c)
target_compile_features(arm_joint_rc PUBLIC c_std_11)
target_include_directories(arm_joint_rc PUBLIC include)
if(NOT MSVC)
    target_link_libraries(arm_joint_rc PUBLIC m)
endif()
