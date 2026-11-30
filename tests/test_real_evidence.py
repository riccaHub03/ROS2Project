"""Audit evidence must match requests and survive model refusal."""
import base64
import io
import json
import tempfile
import unittest
import shutil
import subprocess
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image

from pipeline import plan
from pipeline.common.ply import write_ply
from pipeline.common.report import StageError, StageReport, file_sha256, write_json
from pipeline.real import evidence_video, pipeline, refine


class RequestEvidenceTests(unittest.TestCase):
    def test_saved_planner_request_is_the_request_sent_to_ollama(self):
        task = {'action': 'pick_and_place', 'target_instrument': 'surgical scissors',
                'target_keyword': 'scissors', 'source_tray': 'tray_2', 'destination_tray': 'tray_1'}
        reply = {'choices': [{'message': {'content': json.dumps(task)}}]}
        with tempfile.TemporaryDirectory() as folder:
            with patch('urllib.request.urlopen', return_value=io.BytesIO(json.dumps(reply).encode())) as post:
                result = plan.run('Pick the scissors from tray 2 to tray 1', require_llm=True,
                                  ollama_url='http://localhost:11434/v1/chat/completions', out_dir=folder)
            sent = json.loads(post.call_args.args[0].data)
            saved = json.loads(Path(result.artifacts['prompt_json']).read_text())
            self.assertEqual(sent, saved)
            self.assertEqual(result.data['planner_backend'], 'ollama')
            responses = json.loads(Path(result.artifacts['responses_json']).read_text())
            self.assertEqual(json.loads(responses[0]['raw_text']), task)

    def test_refine_saves_exact_images_and_requests_before_model_refusal(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            rgb = np.full((100, 300, 3), 100, dtype=np.uint8)
            mask = np.zeros((100, 300), dtype=np.uint8)
            mask[40:60, 20:280] = 255
            Image.fromarray(rgb).save(out/'rgb.png')
            Image.fromarray(mask).save(out/'mask.png')
            StageReport('plan', data={'instruction': 'Pick the scissors', 'target_instrument': 'surgical scissors'}).save(out/'plan.json')
            StageReport('real_capture', artifacts={'rgb_png': str(out/'rgb.png')}).save(out/'real_capture.json')
            StageReport('real_segmentation', data={'confidence_score': .9, 'num_instances': 1},
                        artifacts={'mask_png': str(out/'mask.png')}).save(out/'real_segmentation.json')
            calls = []

            def refuse(messages, urls, model, timeout, thinking, schema):
                number = len(calls)+1
                saved = json.loads((out/f'real_refine_prompt_{number:02d}.json').read_text())
                self.assertEqual(saved, refine.ollama_payload(messages, model, thinking, schema))
                picture = Image.open(io.BytesIO(base64.b64decode(saved['messages'][1]['images'][0])))
                np.testing.assert_array_equal(picture, Image.open(out/f'real_refine_view_{number:02d}.png'))
                calls.append(saved)
                answer = {'segmentation_ok': False, 'issues': 'wrong instrument', 'observations': '', 'confidence': 'low'}
                return answer, urls[0], json.dumps(answer)

            with self.assertRaisesRegex(StageError, 'rejected the segmentation'):
                refine.run(out_dir=folder, ask=refuse)
            report = StageReport.load(out/'real_refinement.json', require_completed=False)
            self.assertEqual(report.status, 'FAILED')
            self.assertEqual(len(calls), 2)
            self.assertIn('prompt_02_json', report.artifacts)
            self.assertIn('response_02_json', report.artifacts)
            self.assertFalse((out/'real_refined_mask.png').exists())

    def test_evidence_cli_does_not_silently_skip_refine_or_simulation(self):
        for args in (['--evidence-video'],
                     ['--evidence-video', '--simulate-deposit', '--source', 'clip', '--no-refine'],
                     ['--evidence-video', '--simulate-deposit', '--source', 'clip', '--refine-votes', '1']):
            with self.subTest(args=args), patch('pipeline.plan.run') as run:
                self.assertEqual(pipeline.main(args), 1)
                run.assert_not_called()


@unittest.skipUnless(shutil.which('ffmpeg') and shutil.which('ffprobe'), 'ffmpeg/ffprobe required')
class VideoEvidenceTests(unittest.TestCase):
    def test_all_candidates_keep_their_real_verdict_and_motion_keeps_every_frame(self):
        # Synthetic fixture only: test the evidence renderer, never an inference result.
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            sim = root/'simulation'; sim.mkdir()
            rgb = root/'image.png'
            Image.new('RGB', (300, 100), '#607080').save(rgb)
            cloud = root/'real_deprojection_cloud.ply'
            write_ply(cloud, np.array([[0, 0, 0], [.03, 0, 0], [0, .01, .01]]))
            sim_cloud = sim/'clip_cloud_in_simulation.ply'; sim_cloud.write_bytes(cloud.read_bytes())
            clip = {'index': 300, 'color': str(rgb), 'depth': str(rgb), 'camera_yaml': str(rgb),
                    'depth_scale_m_per_unit_assumed': .001, 'crop_xywh': None}
            task = {'instruction': 'Fixture', 'planner_model': 'fixture', 'target_instrument': 'fixture',
                    'source_tray': 'tray_2', 'destination_tray': 'tray_1', 'planner_backend': 'ollama'}
            StageReport('plan', data=task).save(root/'plan.json')
            StageReport('real_capture', data={'clip': clip}, artifacts={'rgb_png': str(rgb)}).save(root/'real_capture.json')
            StageReport('real_segmentation', data={}, artifacts={'overlay_png': str(rgb)}).save(root/'real_segmentation.json')
            review = {'votes': [{'raw_text': '{}'}, {'raw_text': '{}'}], 'pixels_before': 100, 'pixels_after': 40,
                      'applied_keep_from': .3, 'applied_keep_to': .7, 'fit': {'mismatch': 0}}
            StageReport('real_refinement', data=review, artifacts={'overlay_png': str(rgb)}).save(root/'real_refinement.json')
            StageReport('real_deprojection').save(root/'real_deprojection.json')
            payload = {'model': 'fixture', 'messages': [{'role': 'user', 'content': 'Fixture prompt'}]}
            for name in ('plan_prompt.json', 'real_refine_prompt_01.json', 'real_refine_prompt_02.json'):
                write_json(root/name, payload)
            for number in (1, 2):
                (root/f'real_refine_view_{number:02d}.png').write_bytes(rgb.read_bytes())
            candidates = [{'server_index': idx, 'score': score, 'T_base_gripper': np.eye(4).tolist()}
                          for idx, score in ((7, .9), (3, .8), (11, .7))]
            grasp = {'candidates': candidates, 'input_pointcloud': {'source_ply': str(cloud), 'sha256': file_sha256(cloud)}}
            StageReport('grasp', data=grasp).save(root/'grasp_graspgen.json')
            validation = {'attempts': [{'server_index': 7, 'reason': 'Fixture collision'}], 'selected_server_index': 3}
            validation_file = sim/'graspgen_sim_motion_validation.json'
            StageReport('graspgen_sim_motion_validation', data=validation).save(validation_file)
            selected = {**candidates[1], 'geometric_refinement': {'upward_m': .005, 'closing_axis_shift_m': 0}}
            write_json(sim/'transformed_grasp_report.json', {'candidates': candidates, 'simulation_selected': selected})
            for name in ('clip_simulation_manifest.json', 'clip_simulation_result.json'):
                write_json(sim/name, {})
            np.savez(sim/'graspgen_sim_joint_path.npz', phase_0=np.zeros((2, 7)))
            movie = sim/'clip_simulation.mp4'
            subprocess.run(['ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', 'color=s=640x480:r=10:d=0.2',
                            '-threads', '1', '-pix_fmt', 'yuv420p', str(movie)], check=True)
            preview = {'attempts': [{'batch': 1, 'grasp_report': str(root/'grasp_graspgen.json'),
                                    'validation': str(validation_file)}], 'selected_batch': 1,
                       'selected_server_index': 3, 'simulation_status': 'COMPLETED', 'tool_settled_on_destination': True}
            StageReport('real_simulation_preview', data=preview, artifacts={'video': str(movie)}).save(root/'real_simulation_preview.json')

            class NoEncode:
                def __init__(self, path):
                    self.frames = 0; self.chapters = []; path.write_bytes(b'fixture')
                def chapter(self, name):
                    self.chapters.append({'title': name, 'start_s': self.frames/10})
                def frame(self, image, seconds=None):
                    self.frames += round(seconds*10) if seconds else 1
                def close(self):
                    pass

            with patch.object(evidence_video, 'Writer', NoEncode):
                output = evidence_video.render(root)
            manifest = json.loads(output.with_suffix('.json').read_text())
            self.assertEqual([r['server_index'] for r in manifest['candidate_timeline']], [7, 3, 11])
            self.assertEqual([r['verdict'] for r in manifest['candidate_timeline']], ['SCARTATO', 'SCELTO', 'NON VERIFICATO'])
            self.assertEqual(manifest['motion_frames'], 2)
            self.assertFalse(manifest['physical_grasp_validated'])
            self.assertTrue(all(p['sha256'] == file_sha256(p['path']) for p in manifest['source_files']))


if __name__ == '__main__':
    unittest.main()
