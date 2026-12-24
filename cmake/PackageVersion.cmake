# Read by cpack when it packs (CPACK_PROJECT_CONFIG_FILE): the Debian version names the commit the programs were built from,
# as written at their build (cmake/BuildCommit.cmake). 0.2.0~rc1+20261224.0100.1234567 is newer than 0.2.0~rc1 and
# than every package of an older commit with that version, and older than 0.2.0.
if(EXISTS "${CPACK_MSCAL_PACKAGE_COMMIT}")
  file(READ "${CPACK_MSCAL_PACKAGE_COMMIT}" commit)
  string(APPEND CPACK_PACKAGE_VERSION "${commit}")
endif()
