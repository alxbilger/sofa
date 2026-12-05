cmake_minimum_required(VERSION 3.22)

project(Sofa.Simulation.Expression_test)

set(SOURCE_FILES
    ExpressionBasics_test.cpp
    Expression_test.cpp
    Tutorial_test.cpp
)

add_executable(${PROJECT_NAME} ${SOURCE_FILES})
target_link_libraries(${PROJECT_NAME} Sofa.Testing Sofa.Simulation.Expression
    Sofa.Component.StateContainer
    Sofa.Component.Mapping.NonLinear
)

add_test(NAME ${PROJECT_NAME} COMMAND ${PROJECT_NAME})
