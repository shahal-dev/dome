# Copies the control screen (software/ui/index.html) into data/ so `pio run -t uploadfs` puts it on the board.
import os, shutil
Import("env")  # noqa: F821  (PlatformIO)
here = env.subst("$PROJECT_DIR")  # noqa: F821
src = os.path.join(here, "..", "..", "ui", "index.html")
os.makedirs(os.path.join(here, "data"), exist_ok=True)
shutil.copyfile(src, os.path.join(here, "data", "index.html"))
