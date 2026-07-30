# Injected into third-party configure runs via CMAKE_PROJECT_INCLUDE (which runs
# after project() has detected the compiler — CMAKE_PROJECT_INCLUDE_BEFORE is too
# early, CMAKE_LIBRARY_ARCHITECTURE is unset there and the arch-specific cmake
# directory holding assimpConfig.cmake is not searched), and
# included by this project's own CMakeLists for the same reason.
#
# coal's exported config calls find_dependency() for Eigen3, Boost and octomap
# but not for assimp. That goes unnoticed while coal is shared — the dependency
# is resolved inside libcoal.so and never reaches the link interface. Built
# static, coal exports "$<LINK_ONLY:assimp::assimp>" instead, and anything that
# does find_package(coal) then fails at configure time with
#
#     The link interface of target "coal::coal" contains: assimp::assimp
#     but the target was not found.
#
# Defining the target up front is enough; Ubuntu ships assimpConfig.cmake.
find_package(assimp QUIET)
