if(ENABLE_ACQUISITION)
    target_sources(${PROJECT_NAME} PRIVATE acquisition.cpp)
    target_include_directories(${PROJECT_NAME} PRIVATE "${CMAKE_CURRENT_LIST_DIR}")
endif()
