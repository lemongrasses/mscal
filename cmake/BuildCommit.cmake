# Writes OUT, a source file with the commit of this build (apps/build_info), and only when it changed:
#   "4922a9b", "4922a9b, modified" (a tracked file differs from the commit) or "unknown commit" (no git, a source archive).
# And OUT_PACKAGE, what the Debian version has after the project's (cmake/PackageVersion.cmake): "+20261222.1450.4922a9b", the
# commit's own time in UTC, ".modified" behind it when so; empty for an unknown commit.
#   cmake -DSOURCE=<source folder> -DGIVEN=<commit or empty> -DGIVEN_TIME=<its time> -DGIT=<git or empty>
#         -DOUT=<file> -DOUT_PACKAGE=<file> -P BuildCommit.cmake
cmake_minimum_required(VERSION 3.22)
set(commit "${GIVEN}")
set(time "${GIVEN_TIME}")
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
    execute_process(COMMAND ${CMAKE_COMMAND} -E env TZ=UTC0 ${GIT} -C ${SOURCE} show -s --format=%cd --date=format-local:%Y%m%d.%H%M HEAD
                    OUTPUT_VARIABLE time OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE rc_time ERROR_QUIET)
    if(rc EQUAL 0 AND rc_status EQUAL 0 AND rc_time EQUAL 0)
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
set(package "")
if(NOT commit STREQUAL "unknown commit" AND NOT time STREQUAL "")
  string(REPLACE ", modified" ".modified" package "+${time}.${commit}")
endif()

function(write_changed file text)
  set(old "")
  if(EXISTS "${file}")
    file(READ "${file}" old)
  endif()
  if(NOT EXISTS "${file}" OR NOT old STREQUAL text)
    file(WRITE "${file}" "${text}")
  endif()
endfunction()
write_changed("${OUT}" "${text}")
write_changed("${OUT_PACKAGE}" "${package}")
