cmake_minimum_required(VERSION 3.22)
# Enable CMake support for ASM and C languages
enable_language(C ASM)
set(VOFA_SOURCES        #源文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/Vofa_SoftWare/vofa.c
)
set(vofa_INCLUDE_DIRS      #头文件路径
    ${CMAKE_CURRENT_SOURCE_DIR}/../../User_Software/Vofa_SoftWare
)
add_library(Vofa STATIC ${VOFA_SOURCES})   #生成静态库
target_include_directories(Vofa PUBLIC ${vofa_INCLUDE_DIRS})   #添加头文件路径

target_link_libraries(Vofa PUBLIC stm32cubemx)   #将Vofa库链接到stm32cubemx
target_link_libraries(${CMAKE_PROJECT_NAME} Vofa)    #将vofa库链接到主项目
