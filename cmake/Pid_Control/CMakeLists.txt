cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
set(Pid_SOURCES        #源文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/Pid_Control/pid.c
)
set(Pid_INCLUDE_DIRS      #头文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/Pid_Control
)
add_library(Pid_Control STATIC ${Pid_SOURCES})   #生成静态库
target_include_directories(Pid_Control PUBLIC ${Pid_INCLUDE_DIRS})   #添加头文件路径
target_link_libraries(Pid_Control PUBLIC stm32cubemx)   #将Pid_Control库链接到stm32cubemx
target_link_libraries(Pid_Control PUBLIC FOC_Control)   #将FOC_Control库链接到Pid_Control
target_link_libraries(${CMAKE_PROJECT_NAME} Pid_Control)    #将Pid_Control库链接到主项目