# Rende scripts/ un pacchetto Python vero. Senza questo file, con il workspace del robot caricato (robot_env.sh o la shell del
# container) `import scripts` prendeva il pacchetto `scripts` di lbr_moveit (ROS2_workspace/build/lbr_moveit/scripts/) e falliva
# `from scripts.test_clip_sim import ...` (stadio simulate, test). Un pacchetto con __init__.py vince su una cartella senza; fra due
# pacchetti vince il primo nel PYTHONPATH, e il progetto vi sta prima del workspace.
