# Numeric inputs extracted from checksum-verified upstream wheels by run.py.
set(native "${PROJECT_SOURCE_DIR}/live_native/core")
set(mj "${SO101_NUMERIC}/mujoco")
set(blas "${SO101_NUMERIC}/numpy.libs/libscipy_openblas64_-4b78795a.so")
set(random "${SO101_NUMERIC}/numpy/random/lib/libnpyrandom.a")
set(engine "${mj}/libmujoco.so.4.2.0")
foreach(library IN ITEMS "${engine}" "${blas}" "${random}")
  if(NOT EXISTS "${library}")
    message(FATAL_ERROR "Missing verified numeric input ${library}")
  endif()
endforeach()
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
include_directories("${native}" "${native}/feedback")
include_directories(SYSTEM "${mj}/include" "${SO101_NUMERIC}/numpy/_core/include" "${SO101_INPUTS}/include")
add_executable(compile_scene compile.cpp)
target_link_libraries(compile_scene PRIVATE "${engine}")
set(sim_sources
  driver/main.cpp control/control.cpp control/packets.c control/pick.cpp
  control/wave.cpp control/still.cpp control/speed.cpp
  feedback/trace.cpp feedback/so101_feedback.c
  plan/kinematics.cpp plan/plan.cpp plan/solver.c plan/active_ik.cpp plan/shown.cpp
  washer/sensor.cpp washer/washer.cpp sim/world.cpp probe/plant.cpp
  contact/bridge.c contact/contact.c plant/bridge.c plant/servo.c)
list(TRANSFORM sim_sources PREPEND "${native}/")
add_executable(so101_sim ${sim_sources} profile.c)
target_compile_definitions(so101_sim PRIVATE WITH_WASHER WITH_STILL)
target_link_libraries(so101_sim PRIVATE "${blas}" "${engine}" "${random}" ZLIB::ZLIB m)
