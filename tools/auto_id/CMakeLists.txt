if(ENABLE_AUTO_ID)
    target_sources(${PROJECT_NAME} PRIVATE auto_id.cpp runtime.cpp)
    target_include_directories(${PROJECT_NAME} PRIVATE "${CMAKE_CURRENT_LIST_DIR}")
endif()
