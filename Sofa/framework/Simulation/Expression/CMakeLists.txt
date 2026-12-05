cmake_minimum_required(VERSION 3.22)
project(Sofa.Simulation.Expression LANGUAGES CXX)

# Expressions over the mapping graph: their derivatives, their evaluation by calls of the
# components, and the solution of linear systems. See README.md.

set(SOFASIMULATIONEXPRESSION_SRC "src/sofa/simulation/expression")

set(HEADER_FILES
    ${SOFASIMULATIONEXPRESSION_SRC}/config.h.in
    ${SOFASIMULATIONEXPRESSION_SRC}/init.h
    # public API
    ${SOFASIMULATIONEXPRESSION_SRC}/Expressions.h
    ${SOFASIMULATIONEXPRESSION_SRC}/Expression.h
    ${SOFASIMULATIONEXPRESSION_SRC}/Context.h
    ${SOFASIMULATIONEXPRESSION_SRC}/Differentiation.h
    ${SOFASIMULATIONEXPRESSION_SRC}/Statement.h
    ${SOFASIMULATIONEXPRESSION_SRC}/Program.h
    ${SOFASIMULATIONEXPRESSION_SRC}/LinearSystem.h
    # printing of expressions and plans
    ${SOFASIMULATIONEXPRESSION_SRC}/inspection/Formula.h
    ${SOFASIMULATIONEXPRESSION_SRC}/inspection/PlanText.h
    # implementation, not meant to be included by users
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Graph.h
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Rules.h
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Plan.h
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Compiler.h
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Dependencies.h
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/VectorStore.h
)

set(SOURCE_FILES
    ${SOFASIMULATIONEXPRESSION_SRC}/init.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/Expression.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/Context.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/Differentiation.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/Statement.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/Program.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/LinearSystem.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/inspection/Formula.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/inspection/PlanText.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Graph.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Rules.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Plan.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Compiler.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/Dependencies.cpp
    ${SOFASIMULATIONEXPRESSION_SRC}/impl/VectorStore.cpp
)

sofa_find_package(Sofa.Simulation.Core REQUIRED)

add_library(${PROJECT_NAME} SHARED ${HEADER_FILES} ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} PUBLIC Sofa.Simulation.Core)

set_target_properties(${PROJECT_NAME} PROPERTIES FOLDER Sofa.Framework) # IDE folder

sofa_create_package_with_targets(
    PACKAGE_NAME ${PROJECT_NAME}
    PACKAGE_VERSION ${Sofa_VERSION}
    TARGETS ${PROJECT_NAME} AUTO_SET_TARGET_PROPERTIES
    INCLUDE_SOURCE_DIR "src"
    INCLUDE_INSTALL_DIR "${PROJECT_NAME}"
)

# Tests
# If SOFA_BUILD_TESTS exists and is OFF, then these tests will be auto-disabled
cmake_dependent_option(SOFA_SIMULATION_EXPRESSION_BUILD_TESTS "Compile the automatic tests" ON "SOFA_BUILD_TESTS OR NOT DEFINED SOFA_BUILD_TESTS" OFF)
if(SOFA_SIMULATION_EXPRESSION_BUILD_TESTS)
    add_subdirectory(test)
endif()
