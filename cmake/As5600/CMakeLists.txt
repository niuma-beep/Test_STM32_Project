cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
set(AS5600_SOURCES        #源文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/AS5600/As5600.c
)
set(AS5600_INCLUDE_DIRS      #头文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/AS5600
)
add_library(AS5600 STATIC ${AS5600_SOURCES})   #生成静态库
target_include_directories(AS5600 PUBLIC ${AS5600_INCLUDE_DIRS})   #添加头文件路径

target_link_libraries(AS5600 PUBLIC stm32cubemx)   #将AS5600库链接到stm32cubemx
target_link_libraries(${CMAKE_PROJECT_NAME} AS5600)    #将AS5600库链接到主项目