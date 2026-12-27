# Sets SSE2NEON_INCLUDE_DIR to a folder with sse2neon.h, or leaves it empty when the header cannot be downloaded.
#
# Not with cpmaddpackage: there a failed download stops the configuration, and ROS build farms and conda build
# without network. Such builds can pass -DSSE2NEON_INCLUDE_DIR=<folder with sse2neon.h>. Only that folder or the
# pinned release is used, never a system package of an unknown version.
function(find_or_download_sse2neon)
  set(SSE2NEON_INCLUDE_DIR "" CACHE PATH "Folder with sse2neon.h (empty: download the pinned release)")
  if(SSE2NEON_INCLUDE_DIR)
    if(NOT EXISTS "${SSE2NEON_INCLUDE_DIR}/sse2neon.h")
      message(FATAL_ERROR "SSE2NEON_INCLUDE_DIR has no sse2neon.h: ${SSE2NEON_INCLUDE_DIR}")
    endif()
    return()
  endif()

  set(version 1.9.1)
  set(sha256 78632498a57bf7e080e84cb8d74c47ce93b204cece77eab79de2908eb8bc92ed)
  if(CPM_SOURCE_CACHE)
    set(dir "${CPM_SOURCE_CACHE}/sse2neon/${version}")
  else()
    set(dir "${CMAKE_CURRENT_BINARY_DIR}/_deps/sse2neon-${version}")
  endif()
  set(header "${dir}/sse2neon.h")

  set(actual "")
  if(EXISTS "${header}")
    file(SHA256 "${header}" actual)
  endif()
  if(NOT actual STREQUAL sha256)
    message(STATUS "Downloading sse2neon ${version}")
    file(DOWNLOAD "https://raw.githubusercontent.com/DLTcollab/sse2neon/v${version}/sse2neon.h" "${header}"
      TIMEOUT 60 STATUS status)
    if(EXISTS "${header}")
      file(SHA256 "${header}" actual)
    endif()
    if(NOT actual STREQUAL sha256)
      file(REMOVE "${header}")
      message(WARNING "Could not download sse2neon ${version} (${status}): building the slower scalar code. "
        "Pass -DSSE2NEON_INCLUDE_DIR=<folder with sse2neon.h> to build without network.")
      return()
    endif()
  endif()
  set(SSE2NEON_INCLUDE_DIR "${dir}" PARENT_SCOPE)
endfunction()
