get_filename_component(_TEST_NAME ${CMAKE_CURRENT_LIST_DIR} NAME)
add_executable(${_TEST_NAME}_tests 
	${_TEST_NAME}_tests.cpp
	test_data.cpp
	test_data.hpp
	test_extrusion_entity.cpp
	test_fill.cpp
	test_flow.cpp
	test_gcode.cpp
	test_gcodewriter.cpp
	test_model.cpp
	test_print.cpp
	test_printgcode.cpp
	test_z_contour.cpp
	test_printobject.cpp
	test_skirt_brim.cpp
	test_support_material.cpp
	test_trianglemesh.cpp
	)
target_link_libraries(${_TEST_NAME}_tests test_common libslic3r)
set_property(TARGET ${_TEST_NAME}_tests PROPERTY FOLDER "tests")

if (WIN32)
    bambuslicer_copy_dlls(${_TEST_NAME}_tests)
endif()

# catch_discover_tests(${_TEST_NAME}_tests TEST_PREFIX "${_TEST_NAME}: ")
add_test(${_TEST_NAME}_tests ${_TEST_NAME}_tests ${CATCH_EXTRA_ARGS})

# Keep current validation regressions independent of the legacy slicing helpers.
add_executable(fins_validation_tests
    fff_print_tests.cpp
    test_fins_validation.cpp
    )
target_link_libraries(fins_validation_tests test_common libslic3r)
set_property(TARGET fins_validation_tests PROPERTY FOLDER "tests")
if (WIN32)
    foreach(_config IN ITEMS Debug Release RelWithDebInfo)
        bambustudio_copy_dlls(fins_validation_tests "${_config}" "" fins_validation_dlls)
    endforeach()
endif()
add_test(NAME fins_validation_tests COMMAND fins_validation_tests ${CATCH_EXTRA_ARGS})
