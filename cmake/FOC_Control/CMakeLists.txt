cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
set(FOC_SOURCES        #源文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/FOC_Drive/Foccontrol.c
)
set(FOC_INCLUDE_DIRS      #头文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/FOC_Drive
)
add_library(FOC_Control STATIC ${FOC_SOURCES})   #生成静态库
target_include_directories(FOC_Control PUBLIC ${FOC_INCLUDE_DIRS})   #添加头文件路径
target_link_libraries(FOC_Control PUBLIC stm32cubemx)   #将STM32cubemx库链接到FOC_Control
target_link_libraries(FOC_Control PUBLIC Pid_Control)   #将Pid_Control库链接到FOC_Control
target_link_libraries(FOC_Control PUBLIC AS5600)   #将AS5600库链接到FOC_Control
target_link_libraries(FOC_Control PUBLIC Vofa)    #将VOFA库链接到FOC_Control
target_link_libraries(${CMAKE_PROJECT_NAME} FOC_Control)    #将FOC_Control库链接到主项目