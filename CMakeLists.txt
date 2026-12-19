cmake_minimum_required(VERSION 3.8)
project(cmeresearch_simulation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# ── Python package (robot table, Webots ground-truth plugin) ──────────────────
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # ament_copyright knows only GPL-3.0-or-later headers; our files carry
  # SPDX-License-Identifier: GPL-3.0-only, checked by the CI workflow.
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robots test/test_robots.py)
  ament_add_pytest_test(test_sim_motion test/test_sim_motion.py)
endif()

# ── Scripts ───────────────────────────────────────────────────────────────────
install(PROGRAMS
  scripts/joint_states_to_wheel_feedback.py
  DESTINATION lib/${PROJECT_NAME}
)

# ── Maps ──────────────────────────────────────────────────────────────────────
install(DIRECTORY
  maps/
  DESTINATION share/${PROJECT_NAME}/maps
)

# ── Webots worlds ─────────────────────────────────────────────────────────────
install(DIRECTORY
  worlds/cmexaiii/
  DESTINATION share/${PROJECT_NAME}/worlds/cmexaiii
)
install(DIRECTORY
  worlds/cmexamini/
  DESTINATION share/${PROJECT_NAME}/worlds/cmexamini
)

# ── Webots robot driver URDF ──────────────────────────────────────────────────
install(DIRECTORY
  resource/
  DESTINATION share/${PROJECT_NAME}/resource
)

# ── Simulation configs ────────────────────────────────────────────────────────
install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

# ── Launch files ──────────────────────────────────────────────────────────────
install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
