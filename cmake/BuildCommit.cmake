# Writes OUT, a source file with the commit of this build (apps/build_info), and only when it changed:
#   "4922a9b", "4922a9b, modified" (a tracked file differs from the commit) or "unknown commit" (no git, a source archive).
#   cmake -DSOURCE=<source folder> -DGIVEN=<commit or empty> -DGIT=<git or empty> -DOUT=<file> -P BuildCommit.cmake
cmake_minimum_required(VERSION 3.22)
set(commit "${GIVEN}")
if(commit STREQUAL "" AND GIT)
  # An archive unpacked inside another repository must not take that one's commit.
  execute_process(COMMAND ${GIT} -C ${SOURCE} rev-parse --show-toplevel OUTPUT_VARIABLE top OUTPUT_STRIP_TRAILING_WHITESPACE
                  RESULT_VARIABLE rc ERROR_QUIET)
  get_filename_component(source_real "${SOURCE}" REALPATH)
  if(rc EQUAL 0 AND top STREQUAL source_real)
    execute_process(COMMAND ${GIT} -C ${SOURCE} rev-parse --short HEAD OUTPUT_VARIABLE head OUTPUT_STRIP_TRAILING_WHITESPACE
                    RESULT_VARIABLE rc ERROR_QUIET)
    execute_process(COMMAND ${GIT} --no-optional-locks -C ${SOURCE} status --porcelain --untracked-files=no OUTPUT_VARIABLE changes
                    RESULT_VARIABLE rc_status ERROR_QUIET)
    if(rc EQUAL 0 AND rc_status EQUAL 0)
      set(commit "${head}")
      if(changes)
        string(APPEND commit ", modified")
      endif()
    endif()
  endif()
endif()
if(commit STREQUAL "")
  set(commit "unknown commit")
endif()
set(text "#include \"build_info.hpp\"\n\nnamespace mscal {\nconst char* build_commit() { return \"${commit}\"; }\n}  // namespace mscal\n")
set(old "")
if(EXISTS "${OUT}")
  file(READ "${OUT}" old)
endif()
if(NOT old STREQUAL text)
  file(WRITE "${OUT}" "${text}")
endif()
