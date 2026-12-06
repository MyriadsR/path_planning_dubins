# Force a late failure after several trajectory files have been replaced.
# The fixture owns this isolated build directory.
file(WRITE "output0.txt" "previous output\n")
file(MAKE_DIRECTORY "rrt_elongation1.txt")
execute_process(COMMAND "${program}" "${obstacles}" 12345
                RESULT_VARIABLE status ERROR_VARIABLE diagnostic OUTPUT_QUIET TIMEOUT 60)
if(status EQUAL 0 OR NOT diagnostic MATCHES "Failed to publish verified outputs")
    message(FATAL_ERROR "Expected a publication failure, got ${status}: ${diagnostic}")
endif()
file(READ "output0.txt" previous)
if(NOT previous STREQUAL "previous output\n" OR EXISTS "output1.txt" OR EXISTS "rrt_elongation0.txt")
    message(FATAL_ERROR "Failed run replaced earlier output")
endif()
file(GLOB pending ".collaboration-*")
if(pending)
    message(FATAL_ERROR "Staging files left after rollback: ${pending}")
endif()
