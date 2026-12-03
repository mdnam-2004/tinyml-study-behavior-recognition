cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Build only main and the components it depends on
idf_build_set_property(MINIMAL_BUILD ON)

project(study_dashboard_server)
