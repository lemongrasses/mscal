# Layering (lower may not depend on higher):
#   core -> model -> store -> data / targets -> devices -> algorithms -> engine
# apps/ (cli, gui) depend on engine only. No GUI framework below apps/.
add_subdirectory(core)
add_subdirectory(model)
add_subdirectory(store)
add_subdirectory(data)
add_subdirectory(targets)
add_subdirectory(devices)
add_subdirectory(algorithms)
add_subdirectory(engine)
