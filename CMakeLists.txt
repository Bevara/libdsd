cmake_minimum_required(VERSION 3.7)
project(Filters)

include(filters.cmake)

add_definitions(-fpic)

SET(LIBDSD_SRC
        ${CMAKE_CURRENT_SOURCE_DIR}/dec_dsd.c
        ${CMAKE_CURRENT_SOURCE_DIR}/dsd_decode.c
)

SET(LIBDSD_LIBS
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libdsd2pcm.a
)

SET(LIBDSD_INC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/include/dsd2pcm
)

add_filter(libdsd
        "${LIBDSD_SRC}"
        "${LIBDSD_LIBS}"
        []
        ""
        "${LIBDSD_INC}"
        ""
        "1")
