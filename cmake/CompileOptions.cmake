#-----------------------------------------------------------------------------
# CompileOptions.cmake — compile flags shared across all mscal targets.
#
# Defines:
#   - mscal_options (INTERFACE library): standard warnings.
#   - mscal_werror  (INTERFACE library): warnings-as-errors, opt-in.
#
# Targets should link against mscal_options (and mscal_werror in CI).
#-----------------------------------------------------------------------------

if(TARGET mscal_options)
  return()
endif()

option(MSCAL_WARNINGS_AS_ERRORS "Treat warnings as errors" OFF)
option(MSCAL_ENABLE_ASAN        "Enable AddressSanitizer in this build"        OFF)
option(MSCAL_ENABLE_UBSAN       "Enable UndefinedBehaviorSanitizer"            OFF)

add_library(mscal_options INTERFACE)
add_library(mscal::options ALIAS mscal_options)

add_library(mscal_werror INTERFACE)
add_library(mscal::werror ALIAS mscal_werror)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(mscal_options INTERFACE
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wnon-virtual-dtor
    -Wold-style-cast
    -Wcast-align
    -Wunused
    -Woverloaded-virtual
    -Wconversion
    -Wsign-conversion
    -Wnull-dereference
    -Wdouble-promotion
    -Wformat=2
  )
  target_compile_options(mscal_werror INTERFACE -Werror)
elseif(MSVC)
  target_compile_options(mscal_options INTERFACE /W4 /permissive-)
  target_compile_options(mscal_werror  INTERFACE /WX)
endif()

if(MSCAL_WARNINGS_AS_ERRORS)
  target_link_libraries(mscal_options INTERFACE mscal::werror)
endif()

if(MSCAL_ENABLE_ASAN)
  target_compile_options(mscal_options INTERFACE -fsanitize=address -fno-omit-frame-pointer)
  target_link_options   (mscal_options INTERFACE -fsanitize=address)
endif()

if(MSCAL_ENABLE_UBSAN)
  target_compile_options(mscal_options INTERFACE -fsanitize=undefined -fno-omit-frame-pointer)
  target_link_options   (mscal_options INTERFACE -fsanitize=undefined)
endif()
