# Only the single precision island stepper, LCP and required math.
add_library(ode05 OBJECT
    ode/src/step.cpp
    ode/src/lcp.cpp
    ode/src/util.cpp
    ode/src/mass.cpp
    ode/src/rotation.cpp
    ode/src/odemath.cpp
    ode/src/matrix.cpp
    ode/src/error.cpp
    ode/src/fastdot.cpp
    ode/src/fastldlt.cpp
    ode/src/fastlsolve.cpp
    ode/src/fastltsolve.cpp
)
target_include_directories(ode05 PUBLIC include ode/src)
if(MSVC)
    target_compile_definitions(ode05 PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(ode05 PRIVATE -fno-strict-aliasing)
endif()
