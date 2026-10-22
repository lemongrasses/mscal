# Layering (lower may not depend on higher):
#   core -> model -> store -> data / targets -> algorithms -> engine
# apps/ (cli, gui) depend on engine only. No GUI framework below apps/.
add_subdirectory(core)
