"""Real surgical pick-and-place pipeline: KUKA LBR iiwa 7 + RealSense RGB-D + SAM 3 + Qwen (Ollama) + GraspGen.

Stages are independent modules, each runnable with ``python -m`` (entry point: run_pipeline_real.py):

    pipeline.plan                      LLM task planner (Qwen via Ollama)
    pipeline.real.capture              RGB-D from the live camera (ROS 2), a recorded clip or files
    pipeline.real.segment              SAM 3 on the captured image
    pipeline.real.refine               Qwen reviews the mask and keeps the grasp zone
    pipeline.real.deproject            mask + depth -> 3D cloud in the robot base frame
    pipeline.grasp                     GraspGen (remote GPU server) grasp poses
    pipeline.real.simulation_preview   IK + collision check of the whole pick-and-place in PyBullet (pipeline.sim.*)
    pipeline.real.fri_stream           stream the checked joint path to the real robot (lbr-stack FRI 1.16)
    pipeline.real.checks               connectivity / calibration / services checks before a session

Importing this package is intentionally side-effect free (no heavy dependencies).
"""
