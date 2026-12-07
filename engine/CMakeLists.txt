cmake_minimum_required(VERSION 3.25)
project(engine)
add_library(engine STATIC 
"helpers.h" 
"Debug.h" 
"Debug.cpp" 
"timer.h" 
"timer.cpp" 
"TimerRegistry.h" 
"RandomGen.h" 
"RandomGen.cpp"
"PlanetManager.h"
"PlanetManager.cpp"
)
target_include_directories(engine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${IMGUI_INC_DIR})
target_link_libraries(engine PRIVATE cyclone raylib imgui rlImGui)
install (TARGETS engine DESTINATION lib)