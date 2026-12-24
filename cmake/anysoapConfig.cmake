include(CMakeFindDependencyMacro)
find_dependency(SoapySDR CONFIG)
find_dependency(Threads)
include("${CMAKE_CURRENT_LIST_DIR}/anysoapTargets.cmake")
