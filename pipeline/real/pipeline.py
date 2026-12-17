"""Real-image pipeline: plan -> capture -> segment -> refine -> deproject -> grasp -> optional simulation/video.

Run:  python run_pipeline_real.py --image data/inputs/surgical_scene.jpg          (from files)
      python run_pipeline_real.py --source ros2 --ee-frame lbr_link_ee         (live camera + TF)
"""

from __future__ import annotations

import argparse
import logging
from pathlib import Path
from typing import List, Optional

from pipeline import grasp, plan
from pipeline.common import paths
from pipeline.common.cli import setup_logging
from pipeline.common.report import StageError, StageReport
from pipeline.common.vision import REAL_MIN_CONFIDENCE, SAM3_MODEL_ID, Sam3Segmenter
from pipeline.orchestrate import Step, execute
from pipeline.real import calibration, capture, deproject, fri_stream, refine, segment

STAGES = ["plan", "capture", "segment", "refine", "deproject", "grasp", "simulate", "robot", "video"]
log = logging.getLogger("pipeline.real")


def check_plan(report: StageReport, *, require_llm: bool, expected_keyword: Optional[str]) -> StageReport:
    if require_llm and report.data.get("planner_backend") != "ollama":
        raise StageError("plan", "Ollama is required; stored plan is not from Ollama")
    if expected_keyword and str(report.data.get("target_keyword", "")).casefold() != expected_keyword.strip().casefold():
        raise StageError("plan", f"target keyword {report.data.get('target_keyword')!r} does not match "
                                 f"expected {expected_keyword!r}; check the LLM plan")
    return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--instruction", default=plan.DEFAULT_INSTRUCTION, help="Clinical command for the LLM planner")
    parser.add_argument("--require-llm", action="store_true", help="Fail if Ollama is unavailable; do not use fallback")
    parser.add_argument("--llm-model", default=None,
                        help=f"Ollama model for the plan and, unless --refine-model is given, the segmentation review "
                             f"(plan default {plan.DEFAULT_MODEL}; review default {refine.DEFAULT_MODEL})")
    parser.add_argument("--ollama-url", default=None, help="Chat Completions URL of Ollama (default: auto-detect)")
    parser.add_argument("--llm-timeout", type=float, default=plan.REQUEST_TIMEOUT_S,
                        help="seconds the plan waits for the LLM (a cold 9B model needs ~15-60 s; default %(default)s)")
    parser.add_argument("--expected-keyword", default=None, help="Reject a plan whose target keyword differs")
    parser.add_argument("--image", default=None, help="Real photo of the tray with all instruments (--source file)")
    parser.add_argument("--depth", default=None, help="Metric depth aligned with --image: .npy (m) or 16-bit PNG (mm). "
                        "Without it a nominal constant plane is used and the grasp is NOT cleared for robot motion")
    parser.add_argument("--intrinsics", type=float, nargs=4, metavar=("FX", "FY", "CX", "CY"), default=None,
                        help="Calibrated camera intrinsics in pixels of --image")
    capture.add_source_arguments(parser)
    parser.add_argument("--min-confidence", type=float, default=REAL_MIN_CONFIDENCE,
                        help="SAM 3 acceptance threshold (default %(default)s)")
    review = parser.add_argument_group("LLM review of the SAM 3 mask (stage refine)")
    review.add_argument("--no-refine", action="store_true",
                        help="skip the LLM review: GraspGen then gets the WHOLE mask (blade and handle included)")
    review.add_argument("--refine-model", default=None, help="Ollama model for the review (default: --llm-model)")
    review.add_argument("--refine-rules", default=None, help=f"Markdown rules for the model (default {refine.DEFAULT_RULES.name})")
    review.add_argument("--refine-no-image", action="store_true", help="send only the numeric profile, no image (text-only models)")
    review.add_argument("--refine-votes", type=int, choices=(1, 2), default=refine.VOTES,
                        help="2 (default): also ask with the axis flipped and sum the slice votes; 1: ask once (faster)")
    review.add_argument("--refine-thinking", action="store_true", help="let a thinking model reason before answering")
    review.add_argument("--refine-timeout", type=float, default=refine.DEFAULT_TIMEOUT_S, help="seconds per LLM answer")
    parser.add_argument("--sam3-model", default=SAM3_MODEL_ID, help="Hugging Face model ID or local checkpoint directory")
    parser.add_argument("--sam3-device", choices=("cpu", "cuda"), default="cpu", help="SAM 3 inference device")
    parser.add_argument("--config", default=None)
    parser.add_argument("--out-dir", default=None)
    parser.add_argument("--simulate-deposit", action="store_true",
                        help="after GraspGen, plan and execute an idealized deposit in PyBullet only")
    parser.add_argument("--sim-omit-return", action="store_true",
                        help="finish after the checked retreat instead of returning to the optional park pose")
    parser.add_argument("--sim-video", action="store_true", help="render the PyBullet preview to MP4 (requires ffmpeg)")
    parser.add_argument("--evidence-video", action="store_true",
                        help="after clip simulation, render prompts, SAM 3/refine, all GraspGen proposals and motion; implies --sim-video")
    parser.add_argument("--sim-grasp-attempts", type=int, default=3,
                        help="maximum independent GraspGen batches if candidates are rejected (default 3)")
    robot = parser.add_argument_group("real KUKA iiwa (stage robot; needs --simulate-deposit and the driver, see docs/robot-reale-fri.md)")
    robot.add_argument("--execute-robot", action="store_true",
                       help="after the PyBullet simulation, stream its validated joint path to the REAL robot through lbr-stack "
                            "(FRI). Asks you to type MOVE at the terminal; there is no --yes")
    robot.add_argument("--robot-dry-run", action="store_true", help="with --execute-robot: show the plan and the checks, move nothing")
    robot.add_argument("--robot-vmax", type=float, default=fri_stream.VMAX_DEFAULT,
                       help="max joint speed [rad/s], at most %s (default %%(default)s)" % fri_stream.VMAX_CEILING)
    robot.add_argument("--robot-aut", action="store_true", help="allow motion in AUT (no enabling switch): typed OK + 3 s countdown")
    robot.add_argument("--robot-mock-hardware", action="store_true",
                       help="lbr-stack mock.launch.py (no /lbr/state): run without FRI session/mode checks")
    parser.add_argument("--from-stage", choices=STAGES, default=None)
    parser.add_argument("--stop-after", choices=STAGES, default=None)
    parser.add_argument("-v", "--verbose", action="store_true")
    grasp.add_backend_arguments(parser)
    parser.set_defaults(grasp_backend="graspgen")
    return parser


def simulated_joint_path(out) -> Path:
    """The joint path the PyBullet simulation validated, for the batch of GraspGen candidates it finally used."""
    preview = StageReport.load(out / "real_simulation_preview.json", expect_stage="real_simulation_preview")
    batch = int(preview.data.get("selected_batch") or 1)
    run_dir = out if batch == 1 else out / "simulation_attempts" / f"attempt_{batch:02d}"
    path = run_dir / "simulation" / "graspgen_sim_joint_path.npz"
    if not path.is_file():
        raise StageError("robot", f"the validated joint path is missing: {path} (run the simulate stage first)")
    return path


def build_steps(args: argparse.Namespace) -> List[Step]:
    common = dict(out_dir=args.out_dir)
    cfg = dict(config_path=args.config, **common)
    out = paths.output_dir(args.out_dir)

    def run_plan():
        extra = {"model": args.llm_model} if args.llm_model else {}
        return check_plan(plan.run(args.instruction, require_llm=args.require_llm, ollama_url=args.ollama_url, timeout_s=args.llm_timeout, **extra, **cfg),
                          require_llm=args.require_llm, expected_keyword=args.expected_keyword)

    def run_capture():
        if args.require_llm or args.expected_keyword:
            check_plan(StageReport.load(out / paths.PLAN, expect_stage="plan"),
                       require_llm=args.require_llm, expected_keyword=args.expected_keyword)
        return capture.run(image=args.image, depth=args.depth, intrinsics=args.intrinsics,
                           **capture.source_kwargs(args), **cfg)

    def run_grasp():
        description = None
        if args.grasp_backend == "graspgen":
            from pipeline.real import robot_profile
            description = robot_profile.run(config_path=args.config, graspgen_config=args.graspgen_config,
                                            out_dir=str(out)).data["robot_description"]
        return grasp.run(deprojection_path=str(out / paths.REAL_DEPROJECTION),
                         robot_description=description, **grasp.backend_kwargs(args), **cfg)

    steps = [
        Step("plan", run_plan),
        Step("capture", run_capture),
        Step("segment", lambda: segment.run(min_confidence=args.min_confidence,
                                            segmenter=Sam3Segmenter(args.sam3_model, args.sam3_device), **common)),
        Step("deproject", lambda: deproject.run(
            refinement_path=None if args.no_refine else str(out / refine.REAL_REFINEMENT), **cfg)),
        Step("grasp", run_grasp),
    ]
    if not args.no_refine:
        steps.insert(3, Step("refine", lambda: refine.run(
            rules_path=args.refine_rules, model=args.refine_model or args.llm_model or refine.DEFAULT_MODEL,
            ollama_url=args.ollama_url, timeout_s=args.refine_timeout, use_image=not args.refine_no_image,
            thinking=args.refine_thinking, votes_n=args.refine_votes, **common)))
    if args.simulate_deposit:
        from pipeline.real import simulation_preview
        steps.append(Step("simulate", lambda: simulation_preview.run(
            out_dir=str(out), clip_dir=args.clip_dir, source=args.source, config_path=args.config,
            omit_return=args.sim_omit_return, video=args.sim_video, max_attempts=args.sim_grasp_attempts,
            grasp_kwargs=grasp.backend_kwargs(args))))
    if args.execute_robot:
        steps.append(Step("robot", lambda: fri_stream.run(
            path=str(simulated_joint_path(out)), vmax=args.robot_vmax, dry_run=args.robot_dry_run, aut=args.robot_aut,
            mock_hardware=args.robot_mock_hardware, out_dir=str(out))))
    if args.evidence_video:
        from pipeline.real import evidence_video
        steps.append(Step("video", lambda: evidence_video.run(out_dir=str(out))))
    return steps


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    setup_logging(args.verbose)
    try:
        expected_calibration = calibration.load(args.source, args.intrinsics_yaml, args.handeye_yaml)
        if args.evidence_video:
            if not args.simulate_deposit or args.source != "clip" or args.no_refine or args.refine_votes != 2:
                raise StageError("pipeline", "--evidence-video requires --source clip --simulate-deposit and two refine votes")
            args.sim_video = True
        if "video" in (args.from_stage, args.stop_after) and not args.evidence_video:
            raise StageError("pipeline", "video stage requires --evidence-video")
        if args.no_refine and "refine" in (args.from_stage, args.stop_after):
            raise StageError("pipeline", "--no-refine contradicts --from-stage/--stop-after refine")
        if (args.from_stage == "simulate" or args.stop_after == "simulate") and not args.simulate_deposit:
            raise StageError("pipeline", "simulation stage requires --simulate-deposit")
        if args.simulate_deposit:
            # This full chain must not silently substitute the deterministic parser for the LLM.
            args.require_llm = True
            if args.source not in ("clip", "ros2"):
                raise StageError("pipeline", "--simulate-deposit requires --source clip or --source ros2")
            if args.source == "clip" and args.config:
                raise StageError("pipeline", "clip preview currently requires the default cell configuration")
        if args.execute_robot and not args.simulate_deposit:
            raise StageError("pipeline", "--execute-robot streams the path validated by the simulation: add --simulate-deposit")
        if (args.from_stage == "robot" or args.stop_after == "robot") and not args.execute_robot:
            raise StageError("pipeline", "the robot stage requires --execute-robot")
        if args.simulate_deposit and args.grasp_backend != "graspgen":
            raise StageError("pipeline", "--simulate-deposit requires --grasp-backend graspgen")
        if args.simulate_deposit and not 1 <= args.sim_grasp_attempts <= 10:
            raise StageError("pipeline", "--sim-grasp-attempts must be between 1 and 10")
        if args.simulate_deposit and args.graspgen_config is None:
            args.graspgen_config = str(paths.project_root() / "config/graspgen_simulation.yaml")
        if (args.source == "clip" or args.simulate_deposit or expected_calibration is not None) and args.from_stage in (None, "plan"):
            output = paths.output_dir(args.out_dir, create=False)
            if output.exists() and any(output.iterdir()):
                raise StageError("pipeline", f"output directory is not empty: {output}; choose a new --out-dir")
        if args.from_stage not in (None, "plan", "capture") and (args.require_llm or args.expected_keyword):
            saved = StageReport.load(paths.output_dir(args.out_dir) / paths.PLAN, expect_stage="plan")
            check_plan(saved, require_llm=args.require_llm, expected_keyword=args.expected_keyword)
        if expected_calibration is not None and args.from_stage not in (None, "plan", "capture"):
            output = paths.output_dir(args.out_dir)
            report_names = [paths.REAL_CAPTURE]
            if args.from_stage in ("grasp", "simulate", "robot", "video"):
                report_names.append(paths.REAL_DEPROJECTION)
            for name in report_names:
                if StageReport.load(output / name).data.get("calibration") != expected_calibration:
                    raise StageError("pipeline", f"{name} used a different calibration; run again from capture")
        execute(build_steps(args), start_at=args.from_stage, stop_after=args.stop_after)
    except StageError as exc:
        log.error("%s", exc)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
